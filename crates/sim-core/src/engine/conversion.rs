//! Changes of an engine's architecture: cylinder count and arrangement, fuel, fuel system (architecture §37).
//!
//! Each change gives a complete engine: what depends on it is sized again from the engine itself, with the
//! proportions of the presets. A change that this engine cannot take is refused with the reason, and leaves the
//! configuration as it was.

use super::config::{Arrangement, CombustionKind, EngineConfig, place_cylinders};
use super::ducts::{DuctLink, DuctSystem};
use super::ducts::draft::{DuctDraft, Kit};
use super::ducts::edit::Joint;
use super::ducts::resize::{Cylinders, port_key};
use crate::ecu::sensor::{IntakeTap, intake_tap};
use crate::ecu::{EcuConfig, LoadAxis, convert_to_injection};
use crate::fuel::{Carburettor, FuelSystem, FuelSystemKind, Injector, QuantityControl};
use crate::head::chamber::{PistonCrown, RoofShape};
use crate::kinematics::SliderCrank;
use crate::network::Throttle;
use crate::thermo::mixture::{FuelSpec, GasModel};
use crate::units::{Angle, Length};
use crate::{t, tf};
use std::f64::consts::{PI, TAU};

const RPM: f64 = TAU / 60.0;
/// Most cylinders of an engine (as in the presets).
pub const MAX_CYLINDERS: usize = 32;

/// Even firing order, 1-based: down one half of the crankshaft and back for a single bank (1-3-4-2, 1-3-5-6-4-2;
/// the usual 1-5-3-6-2-4 for six and 1-6-2-5-8-3-7-4 for eight), one bank after the other for two banks (numbering
/// order, as in the V presets).
pub fn firing_order(arrangement: Arrangement, n: usize) -> Vec<usize> {
    match (arrangement, n) {
        (Arrangement::Inline, 5) => vec![1, 2, 4, 5, 3],
        (Arrangement::Inline, 6) => vec![1, 5, 3, 6, 2, 4],
        (Arrangement::Inline, 8) => vec![1, 6, 2, 5, 8, 3, 7, 4],
        (Arrangement::Inline, _) => (1..=n).step_by(2).chain((1..=n / 2).rev().map(|k| 2 * k)).collect(),
        _ => (1..=n).collect(),
    }
}

/// Short name of an architecture: I4, V8, F6.
fn short_name(a: Arrangement, n: usize) -> String {
    let c = match a {
        Arrangement::Inline => 'I',
        Arrangement::V { .. } => 'V',
        Arrangement::Flat => 'F',
    };
    format!("{c}{n}")
}

/// Marks a changed engine in its name: "… → V6 · ethanol".
fn rename(cfg: &mut EngineConfig) {
    let base = cfg.name.split(" → ").next().unwrap_or_default().to_string();
    cfg.name = format!("{base} → {} · {}", short_name(cfg.arrangement, cfg.cylinders.len()), cfg.fuel.name);
}

/// Ducted singles the network of an engine without ducts comes from.
const DUCTED: [&str; 2] = [include_str!("../../../../presets/single_cylinder_4t_si_ducts.toml"), include_str!("../../../../presets/single_cylinder_2t_125_gp.toml")];

/// Gives an engine whose valves open onto reservoirs a complete intake and exhaust, sized for it: those of a ducted
/// single of the same cycle, scaled to its bore and stroke, then given its cylinders. A diesel gets no throttle.
pub fn create_ducts(cfg: &mut EngineConfig) -> Result<(), String> {
    if cfg.ducts.is_some() {
        return Err(t!("the engine already has ducts").into());
    }
    cfg.fuel_system.injector_pipes.clear();
    let source = EngineConfig::from_toml(DUCTED[usize::from(cfg.two_stroke.is_some())]).map_err(|e| e.to_string())?;
    let mut d = source.ducts.clone().expect("ducted preset");
    super::create::scale_ducts(&mut d, cfg.kin.bore.si() / source.kin.bore.si(), cfg.kin.stroke.si() / source.kin.stroke.si());
    let n = cfg.cylinders.len();
    if n > 1 {
        let share = if cfg.two_stroke.is_some() { [0.5; 2] } else { [cfg.intake_law.duration.si(), cfg.exhaust_law.duration.si()].map(|a| a / cfg.cycle_angle()) };
        let to = Cylinders { old: &source.cylinders, new: &cfg.cylinders, displacement: cfg.kin.displacement(), open_share: share, two_stroke: cfg.two_stroke.is_some() };
        d = d.with_cylinders(&to).map_err(|e| e.to_string())?.ducts;
    }
    if cfg.combustion == CombustionKind::Diesel {
        let throttles: Vec<_> = d.links.iter().filter_map(|l| if let DuctLink::Throttle { a, .. } = l { Some(d.pipes[a.pipe].name.clone()) } else { None }).collect();
        for name in throttles {
            let p = d.links.iter().find_map(|l| match l {
                DuctLink::Throttle { a, .. } if d.pipes[a.pipe].name == name => Some(*a),
                _ => None,
            });
            if let Some(p) = p {
                d.set_joint(p, Joint::Plain, n).map_err(|e| e.to_string())?;
            }
        }
    }
    let mut c = cfg.clone();
    c.ducts = Some(d);
    c.duct_places.clear();
    if c.idle_throttle <= 0.0 && c.combustion != CombustionKind::Diesel {
        c.idle_throttle = source.idle_throttle;
    }
    estimate_maps(&mut c);
    *cfg = c;
    Ok(())
}

/// Turbocharged preset the parts of an added turbocharger come from.
const TURBO_PRESET: &str = include_str!("../../../../presets/inline4_4t_si_turbo.toml");

/// Fits one turbocharger to all the cylinders, or two, one per bank.
pub fn add_turbos(cfg: &mut EngineConfig, count: usize) -> Result<(), String> {
    if cfg.two_stroke.is_some() {
        return Err(t!("the turbocharger model is made for four-stroke engines").into());
    }
    if matches!(cfg.fuel_system.kind, FuelSystemKind::Carburettor(_)) {
        return Err(t!("the carburettor model is not made for a turbocharged engine").into());
    }
    let n = cfg.cylinders.len().min(64);
    let groups: Vec<u64> = match count {
        1 => vec![(0..n).fold(0, |m, c| m | 1 << c)],
        _ => [0, 1].map(|bank| (0..n).filter(|&c| cfg.cylinders[c].bank == bank).fold(0, |m, c| m | 1 << c)).to_vec(),
    };
    if groups.contains(&0) {
        return Err(t!("two turbochargers need two banks of cylinders").into());
    }
    let template = EngineConfig::from_toml(TURBO_PRESET).map_err(|e| e.to_string())?;
    let parts = template.ducts.as_ref().expect("ducted preset");
    let swept = template.kin.displacement() * template.cylinders.len() as f64;
    let mut c = cfg.clone();
    let mut d = c.ducts.clone().ok_or(t!("the engine has no ducts"))?;
    d.add_turbos(&groups, cfg.kin.displacement(), parts, swept, n).map_err(|e| e.to_string())?;
    c.set_ducts(d).map_err(|e| e.to_string())?;
    supercharged(cfg, &mut c);
    *cfg = c;
    Ok(())
}

/// What an edit of the ducts needs to know of the engine: its cylinders, the pipes of the carburettors that are not one
/// node, what fuel system it can take, and the parts of a turbocharger for all of it.
pub fn duct_kit(cfg: &EngineConfig) -> Kit {
    let kept = match (&cfg.fuel_system.kind, &cfg.ducts) {
        (FuelSystemKind::Carburettor(list), Some(d)) => {
            let bodies = DuctDraft::of_engine(cfg).map_or(Vec::new(), |x| x.carburettors());
            let loose = list.iter().filter(|k| !bodies.iter().any(|b| b.1[0] == k.venturi.pipe));
            loose.flat_map(|k| [k.venturi, k.inlet, k.idle_port]).map(|p| d.pipes[p.pipe].name.clone()).collect()
        }
        _ => Vec::new(),
    };
    let fuel = if cfg.combustion == CombustionKind::Diesel {
        Some(t!("a diesel engine needs direct injection"))
    } else if !crate::ecu::has_ignition(cfg) {
        Some(t!("the engine is not fired"))
    } else {
        None
    };
    let turbo = || {
        if cfg.two_stroke.is_some() {
            return Err(t!("the turbocharger model is made for four-stroke engines").to_string());
        }
        let template = EngineConfig::from_toml(TURBO_PRESET).map_err(|e| e.to_string())?;
        let d = template.ducts.as_ref().expect("ducted preset");
        let k = cfg.kin.displacement() * cfg.cylinders.len() as f64 / (template.kin.displacement() * template.cylinders.len() as f64);
        let mut turbo = d.turbos[0].clone();
        super::ducts::turbo::scale_turbo(&mut turbo, k);
        let valve = |blow_off: bool| {
            let mut l = d.links.iter().find(|l| matches!(l, DuctLink::Valve { reference, .. } if reference.is_some() == blow_off)).expect("template link").clone();
            if let DuctLink::Valve { diameter, .. } = &mut l {
                *diameter *= k.sqrt();
            }
            l
        };
        Ok((turbo, valve(false), valve(true)))
    };
    Kit { cylinders: cfg.cylinders.len(), kept, fuel, turbo: turbo() }
}

/// What came with a network taken from the editor.
#[derive(Debug, Clone, PartialEq)]
pub struct Adopted {
    /// The maps of the control unit were estimated again.
    pub redone: bool,
    /// New keys of the nodes whose name follows their pipes.
    pub renamed: Vec<(String, String)>,
}

/// Gives the engine the network finished in the editor. Fuel system, boost, idle stop and maps follow as with the
/// ready-made changes ([`set_fuel_system`], [`add_turbos`], [`set_throttle_layout`]).
pub fn adopt_ducts(cfg: &mut EngineConfig, draft: DuctDraft) -> Result<Adopted, String> {
    let n = cfg.cylinders.len();
    let (bodies, injectors) = (draft.carburettors(), draft.injector_pipes(n));
    let (new, renamed) = draft.finish();
    new.validate(n).map_err(|e| e.to_string())?;
    let old = cfg.ducts.clone().ok_or(t!("the engine has no ducts"))?;
    let throttles = |d: &DuctSystem| d.links.iter().filter(|l| matches!(l, DuctLink::Throttle { .. })).count();
    let mut c = cfg.clone();
    if !bodies.is_empty() {
        keep_carburettors(cfg, &mut c, new, &bodies)?;
    } else if !injectors.is_empty() {
        if !matches!(cfg.fuel_system.kind, FuelSystemKind::PortInjection) {
            c.fuel_system = FuelSystem::premixed(cfg.fuel_system.fuel_temperature);
            c.set_ducts(new).map_err(|e| e.to_string())?;
            convert_to_injection(&mut c).map_err(|_| t!("port injection needs a fired engine with intake ducts"))?;
            fitted(cfg, &mut c);
        } else {
            c.set_ducts(new).map_err(|e| e.to_string())?;
        }
        // Said only when they are not all at the ports.
        let d = c.ducts.as_ref().expect("just set");
        let at_port = |(k, name): &(usize, String)| d.valve_port(*k, crate::flow::valve::ValveKind::Intake).is_some_and(|p| d.pipes[p.pipe].name == *name);
        c.fuel_system.injector_pipes = if injectors.iter().all(at_port) { Vec::new() } else { injectors.into_iter().map(|i| i.1).collect() };
    } else {
        c.set_ducts(new).map_err(|e| e.to_string())?;
    }
    let d = c.ducts.as_ref().expect("just set");
    let (before, after) = (throttles(&old), throttles(d));
    if before != after && before > 0 && after > 0 && cfg.idle_throttle > 0.0 {
        c.idle_throttle = idle_for(d, throttle_area(&old, cfg.idle_throttle));
    }
    let redo = if (boost(&c) - boost(cfg)).abs() > 1e-9 && old.turbos.len() != c.ducts.as_ref().map_or(0, |d| d.turbos.len()) {
        supercharged(cfg, &mut c);
        true
    } else {
        let d = c.ducts.as_ref().expect("just set");
        let moved = std::mem::discriminant(&intake_tap(&old)) != std::mem::discriminant(&intake_tap(d)) || (before == 0) != (after == 0);
        if moved {
            estimate_maps(&mut c);
        }
        moved
    };
    let refuelled = fuel_system_index(&cfg.fuel_system.kind) != fuel_system_index(&c.fuel_system.kind);
    *cfg = c;
    Ok(Adopted { redone: (redo || refuelled) && crate::ecu::has_ignition(cfg), renamed })
}

/// The carburettors of `bodies` (throttle and cones in `new`): those the engine had keep their jets, the others are
/// sized for the cylinders they feed. A test run sets the main jets when there is a new one or when one feeds other
/// cylinders than before.
fn keep_carburettors(cfg: &EngineConfig, c: &mut EngineConfig, new: DuctSystem, bodies: &[(usize, [usize; 2])]) -> Result<(), String> {
    use crate::engine::ducts::PortRef;
    use crate::flow::face::End;
    let n = cfg.cylinders.len();
    let mut d = new;
    if !d.turbos.is_empty() {
        return Err(t!("the carburettor model is not made for a turbocharged engine").into());
    }
    let had: Vec<(String, u64, Carburettor)> = match (&cfg.fuel_system.kind, &cfg.ducts) {
        (FuelSystemKind::Carburettor(list), Some(o)) => {
            let service = o.throttle_service(n);
            let fed = |k: &Carburettor| service.iter().find(|s| matches!(o.links[s.0], DuctLink::Throttle { b, .. } if b == k.idle_port)).map_or(0, |s| s.1);
            list.iter().map(|k| (o.pipes[k.venturi.pipe].name.clone(), fed(k), k.clone())).collect()
        }
        _ => Vec::new(),
    };
    let service = d.throttle_service(n);
    let (mut list, mut retune) = (Vec::new(), false);
    for &(link, [inlet, outlet]) in bodies {
        let DuctLink::Throttle { bore, b, .. } = d.links[link] else { continue };
        let fed = service.iter().find(|s| s.0 == link).map_or(0, |s| s.1);
        let (venturi, entry) = (PortRef { pipe: inlet, end: End::Right }, PortRef { pipe: inlet, end: End::Left });
        if let Some((_, before, k)) = had.iter().find(|h| h.0 == d.pipes[inlet].name) {
            retune |= *before != fed;
            list.push(Carburettor { venturi, inlet: entry, idle_port: b, ..k.clone() });
            continue;
        }
        let count = (fed.count_ones() as usize).max(1);
        let throat = bore * venturi_ratio(cfg, count, bore);
        (d.pipes[inlet].d_right, d.pipes[outlet].d_left) = (throat, throat);
        list.push(sized_carburettor(cfg, count, throat, [venturi, entry, b]));
        retune = true;
    }
    if had.is_empty() {
        c.fuel_system = FuelSystem::premixed(cfg.fuel_system.fuel_temperature);
        fitted(cfg, c);
    }
    c.fuel_system.kind = FuelSystemKind::Carburettor(list);
    c.ecu.sensor_pipes.retain(|p| d.pipes.iter().any(|q| q.name == *p));
    c.ducts = Some(d);
    c.duct_draft = None;
    if retune { tune_main_jet(c) } else { Ok(()) }
}

/// Runs the engine for a moment: a network can be whole and still beyond the solver (a wide pipe on a very narrow one),
/// whose state then stops being physical.
pub fn try_ducts(cfg: &EngineConfig) -> Result<(), String> {
    let trial = || -> Result<bool, String> {
        let mut e = super::Engine::new(cfg.clone(), 300.0).map_err(|e| e.to_string())?;
        for _ in 0..5000 {
            e.step().map_err(|e| e.to_string())?;
        }
        Ok(e.snapshot().pipes.iter().flatten().all(|x| x.p.is_finite() && x.p > 0.0 && x.p < 1e8))
    };
    match std::panic::catch_unwind(trial) {
        Ok(Ok(true)) => Ok(()),
        Ok(Err(e)) => Err(e),
        _ => Err(t!("this duct network cannot be computed: look for a wide pipe joined to a very narrow one").into()),
    }
}

/// Opening of the throttles of `d` that lets the air of `target` m² through.
fn idle_for(d: &DuctSystem, target: f64) -> f64 {
    let (mut lo, mut hi) = (0.0, 1.0);
    for _ in 0..40 {
        let mid = 0.5 * (lo + hi);
        if throttle_area(d, mid) < target { lo = mid } else { hi = mid }
    }
    0.5 * (lo + hi)
}

/// Takes the turbochargers off.
pub fn remove_turbos(cfg: &mut EngineConfig) -> Result<(), String> {
    let mut c = cfg.clone();
    let mut d = c.ducts.clone().ok_or(t!("the engine has no ducts"))?;
    d.remove_turbos(c.cylinders.len()).map_err(|e| e.to_string())?;
    c.set_ducts(d).map_err(|e| e.to_string())?;
    supercharged(cfg, &mut c);
    *cfg = c;
    Ok(())
}

/// Fuel and maps of an engine whose boost changed from that of `before`. The compression ratio stays: a turbocharged
/// engine may knock (the interface says so).
fn supercharged(before: &EngineConfig, cfg: &mut EngineConfig) {
    let more = boost(cfg) / boost(before);
    cfg.fuel_system.injector.static_flow *= more;
    if let Some(q) = &mut cfg.fuel_system.quantity {
        q.full_load *= more;
    }
    estimate_maps(cfg);
}

/// Effective air area of all the throttles at the plate opening `x` (0 closed, 1 wide open), m².
pub fn throttle_area(d: &DuctSystem, x: f64) -> f64 {
    d.links
        .iter()
        .filter_map(|l| {
            let DuctLink::Throttle { bore, shaft_diameter, closed_angle, .. } = l else { return None };
            let t = Throttle { bore: *bore, shaft_diameter: *shaft_diameter, closed_angle: *closed_angle };
            let opening = t.closed_angle + x * (PI / 2.0 - t.closed_angle);
            Some(t.cd(opening) * t.area(opening))
        })
        .sum()
}

/// Gives the engine one throttle per cylinder (`per_cylinder`) or a single one before the plenum. The idle stop
/// keeps the same air. Returns whether the maps of the control unit had to be estimated again (the intake pressure
/// is no longer read at the same kind of place).
pub fn set_throttle_layout(cfg: &mut EngineConfig, per_cylinder: bool) -> Result<bool, String> {
    let n = cfg.cylinders.len();
    let old = cfg.ducts.as_ref().ok_or(t!("the engine has no ducts"))?;
    if !old.links.iter().any(|l| matches!(l, DuctLink::Throttle { .. })) {
        return Err(t!("the engine has no throttle").into());
    }
    // Carburettors follow their throttles: off before, one ahead of each new throttle after.
    let carburetted = matches!(cfg.fuel_system.kind, FuelSystemKind::Carburettor(_));
    let mut bare = cfg.clone();
    remove_carburettors(&mut bare)?;
    let old = bare.ducts.as_ref().ok_or(t!("the engine has no ducts"))?;
    let mut d = old.clone();
    if per_cylinder { d.throttle_per_cylinder(n) } else { d.single_throttle(n) }.map_err(|e| e.to_string())?;
    let idle = idle_for(&d, throttle_area(old, cfg.idle_throttle));
    let tapped = std::mem::discriminant(&intake_tap(old));
    let redo = tapped != std::mem::discriminant(&intake_tap(&d));
    let mut c = bare.clone();
    c.idle_throttle = if c.idle_throttle > 0.0 { idle } else { 0.0 };
    if carburetted {
        c.fuel_system = FuelSystem::premixed(c.fuel_system.fuel_temperature);
    }
    c.set_ducts(d).map_err(|e| e.to_string())?;
    if redo {
        estimate_maps(&mut c);
    }
    if carburetted {
        c.fuel_system = cfg.fuel_system.clone();
        carburettor(&mut c)?;
    }
    *cfg = c;
    Ok(redo)
}

/// Fresh maps for a changed intake: the throttle on their axis without a plenum, the pressure with one.
pub(crate) fn estimate_maps(cfg: &mut EngineConfig) {
    if !crate::ecu::has_ignition(cfg) {
        return;
    }
    let plenum = cfg.ducts.as_ref().is_none_or(|d| !matches!(intake_tap(d), IntakeTap::Pipes(_)));
    let (enabled, sensor_pipes) = (cfg.ecu.enabled, std::mem::take(&mut cfg.ecu.sensor_pipes));
    cfg.ecu = EcuConfig::estimate(cfg, if plenum { LoadAxis::Pressure } else { LoadAxis::Throttle });
    (cfg.ecu.enabled, cfg.ecu.sensor_pipes) = (enabled, sensor_pipes);
}

/// Changes the number of cylinders, their arrangement, or both; the cylinders fire at even intervals.
pub fn set_cylinders(cfg: &mut EngineConfig, n: usize, arrangement: Arrangement) -> Result<(), String> {
    if !(1..=MAX_CYLINDERS).contains(&n) {
        return Err(tf!("between 1 and {MAX_CYLINDERS} cylinders"));
    }
    let n0 = cfg.cylinders.len();
    if n == n0 && arrangement == cfg.arrangement {
        return Ok(());
    }
    // Two banks need pairs.
    if n % 2 == 1 && n == n0 && arrangement != Arrangement::Inline {
        return Err(t!("two banks need an even number of cylinders").into());
    }
    let arrangement = if n % 2 == 1 { Arrangement::Inline } else { arrangement };
    let old = &cfg.cylinders;
    let pitch = match (cfg.arrangement, n0) {
        (_, 1) => 1.15 * cfg.kin.bore.si(),
        (Arrangement::Inline, _) => old[1].axial - old[0].axial,
        _ => 2.0 * (old[1].axial - old[0].axial),
    };
    // Same banks (the angle of a V changed): the firing order of the engine stays.
    let same = n == n0 && matches!((cfg.arrangement, arrangement), (Arrangement::V { .. } | Arrangement::Flat, Arrangement::V { .. } | Arrangement::Flat));
    let firing: Vec<f64> = if same {
        old.iter().map(|c| c.firing_angle).collect()
    } else {
        let mut f = vec![0.0; n];
        for (k, c) in firing_order(arrangement, n).into_iter().enumerate() {
            f[c - 1] = k as f64 * cfg.cycle_angle() / n as f64;
        }
        f
    };
    let new = place_cylinders(&firing, arrangement, pitch);
    let mut c = cfg.clone();
    // Several carburettors are fitted again to the new engine.
    // That of a two-stroke too: its tract has no airbox to cut the ducts at.
    let refit = !same && matches!(&c.fuel_system.kind, FuelSystemKind::Carburettor(list) if list.len() > 1 || cfg.two_stroke.is_some());
    if refit {
        // The venturis stay in the ducts, copied with them: the new carburettors are built around them.
        c.fuel_system.kind = FuelSystemKind::Premixed;
    }
    if !same && let Some(d) = &c.ducts.clone() {
        // Two-stroke ports open for about half a turn; only the shared parts depend on it.
        let share = if cfg.two_stroke.is_some() { [0.5; 2] } else { [cfg.intake_law.duration.si(), cfg.exhaust_law.duration.si()].map(|a| a / cfg.cycle_angle()) };
        let r = d
            .with_cylinders(&Cylinders { old, new: &new, displacement: cfg.kin.displacement(), open_share: share, two_stroke: cfg.two_stroke.is_some() })
            .map_err(|e| e.to_string())?;
        if let FuelSystemKind::Carburettor(list) = &mut c.fuel_system.kind {
            for k in list {
                for p in [&mut k.venturi, &mut k.inlet, &mut k.idle_port] {
                    *p = *r.ports.get(&port_key(*p)).ok_or(t!("the carburettor cannot follow this number of cylinders"))?;
                }
                // Jets in proportion to the venturi, then on a test run; pump to the engine.
                let (area, count) = r.scale[k.venturi.pipe];
                for d in [&mut k.main_jet, &mut k.idle_jet, &mut k.idle_screw, &mut k.progression.1] {
                    *d *= area.sqrt();
                }
                k.pump_volume *= count;
            }
        }
        c.ecu.sensor_pipes.retain(|p| r.ducts.pipes.iter().any(|q| q.name == *p));
        c.ducts = Some(r.ducts);
        c.duct_draft = None;
        // Another network: drawn afresh.
        c.duct_places.clear();
    }
    let k = n as f64 / n0 as f64;
    c.crank.j0 *= k;
    // One cylinder in compression already needs most of the cranking torque: never less than before.
    c.starter.stall_torque *= k.max(1.0);
    c.cylinders = new;
    c.arrangement = arrangement;
    if refit {
        carburettor(&mut c)?;
    } else if !same && matches!(c.fuel_system.kind, FuelSystemKind::Carburettor(_)) {
        tune_main_jet(&mut c)?;
    }
    rename(&mut c);
    *cfg = c;
    Ok(())
}

/// Fuel system types in the order of the settings.
pub fn fuel_system_index(kind: &FuelSystemKind) -> usize {
    match kind {
        FuelSystemKind::Premixed => 0,
        FuelSystemKind::PortInjection => 1,
        FuelSystemKind::DirectInjection => 2,
        FuelSystemKind::Carburettor(_) => 3,
    }
}

/// Changes how the fuel is delivered (0 premixed, 1 port injection, 2 direct injection, 3 carburettor) and sizes
/// the new parts for this engine.
pub fn set_fuel_system(cfg: &mut EngineConfig, kind: usize) -> Result<(), String> {
    if fuel_system_index(&cfg.fuel_system.kind) == kind {
        return Ok(());
    }
    if cfg.combustion == CombustionKind::Diesel {
        return Err(t!("a diesel engine needs direct injection").into());
    }
    let mut c = cfg.clone();
    remove_carburettors(&mut c)?;
    c.fuel_system = FuelSystem::premixed(cfg.fuel_system.fuel_temperature);
    match kind {
        0 => {}
        1 => convert_to_injection(&mut c).map_err(|_| t!("port injection needs a fired engine with intake ducts"))?,
        2 => direct_injection(&mut c)?,
        3 => carburettor(&mut c)?,
        _ => return Err(t!("unknown fuel system").into()),
    }
    if kind != 0 {
        fitted(cfg, &mut c);
    }
    // Placed afresh for the new delivery (kept only when it was a direct injection already).
    c.layout.injector = None;
    c.fit_injector();
    // What was being drawn had the former fuel system.
    c.duct_draft = None;
    *cfg = c;
    Ok(())
}

/// What a new fuel system keeps of that of `before`.
fn fitted(before: &EngineConfig, c: &mut EngineConfig) {
    if !c.fuel_system.fuel_cut_speed.is_finite() {
        c.fuel_system.fuel_cut_speed = 1500.0 * RPM;
    }
    c.fuel_system.film = before.fuel_system.film;
    c.fuel_system.fuel_temperature = before.fuel_system.fuel_temperature;
    c.layout.injector = None;
    c.fit_injector();
}

/// Air of a full cylinder at the highest manifold pressure the engine knows, kg.
fn full_air(cfg: &EngineConfig, gas: &GasModel) -> f64 {
    1.1 * cfg.ambient_pressure * boost(cfg) * cfg.kin.displacement() / (gas.r(&[1.0, 0.0, 0.0]) * cfg.ambient_temperature)
}

/// Highest manifold pressure over the ambient one, from the wastegate.
fn boost(cfg: &EngineConfig) -> f64 {
    let Some(d) = cfg.ducts.as_ref().filter(|d| !d.turbos.is_empty()) else { return 1.0 };
    1.0 + d.links.iter().filter_map(|l| if let DuctLink::Valve { threshold, reference: None, .. } = l { Some(*threshold) } else { None }).fold(0.0, f64::max) / cfg.ambient_pressure
}

/// Spark-ignition direct injection at 100 bar during the intake stroke (homogeneous charge); the injector delivers
/// a full cylinder within half a turn at the rev limiter **[S]**.
fn direct_injection(cfg: &mut EngineConfig) -> Result<(), String> {
    if !crate::ecu::has_ignition(cfg) {
        return Err(t!("the engine is not fired").into());
    }
    if cfg.two_stroke.is_some() {
        // The quantity would follow the inducted air, a large part of which leaves with the scavenging: far too rich.
        return Err(t!("direct injection is not modelled on two-stroke engines").into());
    }
    let gas = GasModel::new(cfg.fuel.clone());
    let top = if cfg.rev_limit.is_finite() { cfg.rev_limit } else { 8000.0 * RPM };
    let (dp, dead_time) = (100e5, 0.3e-3);
    let open = (PI / top - dead_time).max(5e-4);
    let fs = &mut cfg.fuel_system;
    fs.kind = FuelSystemKind::DirectInjection;
    fs.rail_pressure = dp;
    fs.start_of_injection = 420f64.to_radians();
    fs.fuel_cut = true;
    fs.fuel_cut_speed = 1500.0 * RPM;
    cfg.fuel_system.injector = Injector { static_flow: cfg.phi.max(1.15) * full_air(cfg, &gas) / gas.afr_st / open, dp_rated: dp, dead_time };
    Ok(())
}

/// Takes the carburettors off the ducts, leaving the fuel system as it is (the caller replaces it).
pub(super) fn remove_carburettors(cfg: &mut EngineConfig) -> Result<(), String> {
    let FuelSystemKind::Carburettor(list) = &cfg.fuel_system.kind else { return Ok(()) };
    let throats: Vec<_> = list.iter().map(|k| k.venturi).collect();
    if let Some(d) = &mut cfg.ducts {
        d.remove_venturis(&throats).map_err(|e| e.to_string())?;
    }
    cfg.fuel_system.kind = FuelSystemKind::Premixed;
    Ok(())
}

/// A fixed-venturi carburettor ahead of each throttle: venturi sized for 100 m/s at the rev limiter while a
/// cylinder it feeds draws (0.5 to 0.85 bore) **[S]**, float level, jet length and idle circuit of the carburettor
/// preset, the latter in proportion to the displacement fed. The main jets are then set on a test run
/// ([`tune_main_jet`]).
pub(super) fn carburettor(cfg: &mut EngineConfig) -> Result<(), String> {
    let n = cfg.cylinders.len();
    let d = cfg.ducts.as_ref().ok_or(t!("a carburettor needs intake ducts"))?;
    if !d.turbos.is_empty() {
        return Err(t!("the carburettor model is not made for a turbocharged engine").into());
    }
    let mut d = d.clone();
    let mut list = Vec::new();
    for (link, fed) in d.throttle_service(n) {
        let fed = fed.count_ones() as usize;
        if fed == 0 {
            continue;
        }
        let DuctLink::Throttle { bore, .. } = d.links[link] else { continue };
        let ends = match d.venturi_ahead(link) {
            Some(there) => there,
            None => d.insert_venturi(link, venturi_ratio(cfg, fed, bore), n).map_err(|e| e.to_string())?,
        };
        list.push(sized_carburettor(cfg, fed, d.pipes[ends[0].pipe].d_right, ends));
    }
    if list.is_empty() {
        return Err(t!("a carburettor needs a throttle").into());
    }
    cfg.ducts = Some(d);
    cfg.fuel_system.kind = FuelSystemKind::Carburettor(list);
    tune_main_jet(cfg)
}

/// Venturi over throttle bore of a carburettor that feeds `fed` cylinders ([`carburettor`]).
fn venturi_ratio(cfg: &EngineConfig, fed: usize, bore: f64) -> f64 {
    // A two-stroke takes a large carburettor: the proportion of the 125 preset [S].
    if cfg.two_stroke.is_some() {
        return 0.85;
    }
    let cycle = cfg.cycle_angle();
    let top = if cfg.rev_limit.is_finite() { cfg.rev_limit } else { 8000.0 * RPM };
    let share = (fed as f64 * cfg.intake_law.duration.si() / cycle).min(1.0);
    let volume_flow = fed as f64 * cfg.kin.displacement() * top / cycle;
    ((4.0 / PI * volume_flow / share / 100.0).sqrt() / bore).clamp(0.5, 0.85)
}

/// Jets of a carburettor of venturi `throat` m that feeds `fed` cylinders. Ends: venturi, inlet, downstream of the plate.
fn sized_carburettor(cfg: &EngineConfig, fed: usize, throat: f64, [venturi, inlet, idle_port]: [super::ducts::PortRef; 3]) -> Carburettor {
    let gas = GasModel::new(cfg.fuel.clone());
    // First guess, `C_j A_j √ρ_f = φ/AFR · A_v √ρ_a` (Heywood 1988 §7.2).
    let rho_air = cfg.ambient_pressure / (gas.r(&[1.0, 0.0, 0.0]) * cfg.ambient_temperature);
    let jet_cd = 0.61;
    let main_jet = throat * (cfg.phi / gas.afr_st / jet_cd).sqrt() * (rho_air / cfg.fuel.rho_liquid).powf(0.25);
    // Reference: 0.5 L, gasoline.
    let size = cfg.kin.displacement() * fed as f64 / 0.4996e-3;
    let idle = (size * jet_ratio(&FuelSpec::isooctane(), &cfg.fuel)).sqrt();
    // A richer idle circuit for a two-stroke to start on its weak crankcase depression: the 125 preset [S].
    let idle_more = if cfg.two_stroke.is_some() { [1.75, 2.9] } else { [1.0, 1.0] };
    Carburettor {
        venturi,
        inlet,
        idle_port,
        main_jet,
        idle_jet: 0.40e-3 * idle * idle_more[0],
        idle_screw: 0.11e-3 * idle * idle_more[1],
        progression: (4, 0.22e-3 * idle, 0.05, 0.25),
        jet_cd,
        float_head: 2e-3,
        jet_length: 0.03,
        pump_volume: 0.5e-6 * size,
    }
}

/// Sets each main jet for the wanted equivalence ratio on short runs, wide open at half the rev limiter, as a
/// carburettor is jetted on a dynamometer. The depression at the throat depends on the intake pulses and on the
/// evaporation, which no simple formula gives.
fn tune_main_jet(cfg: &mut EngineConfig) -> Result<(), String> {
    let top = if cfg.rev_limit.is_finite() { cfg.rev_limit } else { 8000.0 * RPM };
    let omega = 0.5 * top;
    // The mixture of a two-stroke, part of which goes back and forth through its short intake, takes some thirty
    // cycles to settle, and keeps the resolution of the engine: at half of it, a twin does not converge.
    let settle = if cfg.two_stroke.is_some() { 32 } else { 5 };
    for _ in 0..3 {
        let mut trial = cfg.clone();
        if trial.two_stroke.is_none() {
            trial.rate_multiplier = 1.0;
        }
        trial.throttle = 1.0;
        trial.cyclic_variability = 0.0;
        trial.ecu.enabled = false;
        let mut e = super::Engine::new(trial, omega).map_err(|e| e.to_string())?;
        e.load = crate::load::Load::ImposedSpeed { omega };
        let cycle = (cfg.cycle_angle() / omega / e.dt()).ceil() as usize;
        let run = |e: &mut super::Engine, cycles: usize| (0..cycles * cycle).try_for_each(|_| e.step().map(|_| ())).map_err(|e| e.to_string());
        let carburettors = e.jet_flows().len();
        let fed: Vec<u64> = e.geometry().carburettors.iter().map(|k| k.cylinders).collect();
        run(&mut e, settle)?;
        let fuel0: Vec<f64> = (0..carburettors).map(|k| e.carburettor_fuel(k)).collect();
        run(&mut e, 2)?;
        let mut done = true;
        let mut ratios = Vec::new();
        for (k, mask) in fed.iter().enumerate() {
            let fuel = 0.5 * (e.carburettor_fuel(k) - fuel0[k]);
            let air: f64 = (0..cfg.cylinders.len()).filter(|c| mask >> c & 1 == 1).map(|c| e.cylinder_air(c)).sum();
            let phi = fuel / air.max(1e-12) * e.gas.afr_st;
            if !phi.is_finite() || phi <= 0.0 {
                return Err(t!("the main jet cannot be set: the engine draws no fuel").into());
            }
            done &= (phi / cfg.phi - 1.0).abs() < 0.03;
            ratios.push((cfg.phi / phi).sqrt().clamp(0.5, 2.0));
        }
        if done {
            break;
        }
        if let FuelSystemKind::Carburettor(list) = &mut cfg.fuel_system.kind {
            for (k, r) in list.iter_mut().zip(ratios) {
                k.main_jet *= r;
            }
        }
    }
    Ok(())
}

/// Jet area needed by fuel `b` over that needed by fuel `a`, for the same air: mass flow over `√ρ`.
fn jet_ratio(a: &FuelSpec, b: &FuelSpec) -> f64 {
    let afr = |f: &FuelSpec| GasModel::new(f.clone()).afr_st;
    afr(a) / afr(b) * (a.rho_liquid / b.rho_liquid).sqrt()
}

/// Changes the fuel. Injectors and jets are resized for the same equivalence ratio, and the octane number becomes
/// that of the fuel. Diesel fuel turns the engine into a compression-ignition one, and any other fuel turns a
/// diesel into a spark-ignition one.
pub fn set_fuel(cfg: &mut EngineConfig, index: usize) -> Result<(), String> {
    let fuel = FuelSpec::KEYS.get(index).and_then(|k| FuelSpec::by_key(k)).ok_or(t!("unknown fuel"))?;
    if fuel.name == cfg.fuel.name {
        return Ok(());
    }
    let mut c = cfg.clone();
    if fuel.name == FuelSpec::ndodecane().name {
        to_diesel(&mut c, fuel)?;
    } else if cfg.combustion == CombustionKind::Diesel {
        to_spark_ignition(&mut c, fuel)?;
    } else {
        let mass = GasModel::new(cfg.fuel.clone()).afr_st / GasModel::new(fuel.clone()).afr_st;
        c.fuel_system.injector.static_flow *= mass;
        if let FuelSystemKind::Carburettor(list) = &mut c.fuel_system.kind {
            let s = jet_ratio(&cfg.fuel, &fuel).sqrt();
            for k in list {
                for d in [&mut k.main_jet, &mut k.idle_jet, &mut k.idle_screw, &mut k.progression.1] {
                    *d *= s;
                }
            }
        }
        c.octane = fuel.octane;
        c.fuel = fuel;
        if matches!(c.fuel_system.kind, FuelSystemKind::Carburettor(_)) {
            tune_main_jet(&mut c)?;
        }
    }
    rename(&mut c);
    *cfg = c;
    Ok(())
}

fn with_ratio(cfg: &EngineConfig, ratio: f64) -> Result<SliderCrank, String> {
    let k = &cfg.kin;
    SliderCrank::new(k.bore, k.stroke, k.rod_length, k.pin_offset, ratio).map_err(|e| e.to_string())
}

/// Direct-injection diesel with the proportions of the diesel preset: ratio 18, flat head, bowl piston, no plug,
/// injected quantity in proportion to the displacement (and to the boost).
fn to_diesel(c: &mut EngineConfig, fuel: FuelSpec) -> Result<(), String> {
    if c.two_stroke.is_some() {
        return Err(t!("the diesel combustion model is made for four-stroke engines").into());
    }
    if matches!(c.fuel_system.kind, FuelSystemKind::Carburettor(_)) {
        set_fuel_system(c, 0)?;
    }
    c.kin = with_ratio(c, 18.0)?;
    // Bowl of the preset: 0.52 bore wide, holding 81 % of the clearance volume.
    let d = 45.0 / 86.0 * c.kin.bore.si();
    let depth = 0.81 * c.kin.clearance_volume() / (PI / 4.0 * d * d);
    c.chamber.roof = RoofShape::Flat;
    c.chamber.crown = PistonCrown::Bowl { diameter: Length::new(d), depth: Length::new(depth) };
    *c = c.with_counts(c.layout.intake_valves().count(), c.layout.exhaust_valves().count(), 0).map_err(|e| e.to_string())?;
    c.combustion = CombustionKind::Diesel;
    c.knock = false;
    c.fuel = fuel;
    let k = c.kin.displacement() / 0.4996e-3;
    let mut fs = FuelSystem::premixed(c.fuel_system.fuel_temperature);
    fs.kind = FuelSystemKind::DirectInjection;
    fs.injector = Injector { static_flow: 600e-6 / 60.0 * k * boost(c) * c.fuel.rho_liquid, dp_rated: 100e5, dead_time: 0.3e-3 };
    fs.rail_pressure = 800e5;
    fs.start_of_injection = 717f64.to_radians();
    fs.quantity = Some(QuantityControl {
        full_load: 24e-6 * k * boost(c),
        smoke_lambda: 1.4,
        idle_speed: 850.0 * RPM,
        rated_speed: 3600.0 * RPM,
        high_idle_speed: 3900.0 * RPM,
        idle_gain: 3.0,
    });
    c.fuel_system = fs;
    // The injector of the diesel sits near the axis: placed afresh.
    c.layout.injector = None;
    c.fit_injector();
    Ok(())
}

/// Spark-ignition engine with the proportions of the gasoline presets: ratio 10.5 (less if the clearance volume
/// cannot hold the roof), 18° pent roof, one plug, port injection, throttle.
fn to_spark_ignition(c: &mut EngineConfig, fuel: FuelSpec) -> Result<(), String> {
    c.chamber.crown = PistonCrown::Flat;
    c.chamber.roof = RoofShape::pent(Angle::new(18f64.to_radians()));
    let mut ratio = 10.5;
    loop {
        c.kin = with_ratio(c, ratio)?;
        if c.chamber.gap_for_volume(c.kin.clearance_volume()).is_some_and(|g| g > 0.5e-3) {
            break;
        }
        ratio -= 0.5;
        if ratio < 8.0 {
            c.chamber.roof = RoofShape::Flat;
            c.kin = with_ratio(c, 10.5)?;
            break;
        }
    }
    let (ni, ne) = (c.layout.intake_valves().count(), c.layout.exhaust_valves().count());
    // The plug takes some room: valves smaller by steps of 3 % if needed.
    let mut fitted = c.with_counts(ni, ne, 1);
    for _ in 0..8 {
        if fitted.is_ok() {
            break;
        }
        for v in &mut c.layout.valves {
            v.head_diameter = v.head_diameter * 0.97;
        }
        fitted = c.with_counts(ni, ne, 1);
    }
    *c = fitted.map_err(|e| e.to_string())?;
    c.combustion = CombustionKind::Flame;
    c.knock = true;
    c.octane = fuel.octane;
    c.fuel = fuel;
    // Values of the gasoline presets, unless the engine ran on a spark before.
    let first = c.advance <= 0.0;
    if first {
        c.advance = 26f64.to_radians();
    }
    if !c.rev_limit.is_finite() {
        c.rev_limit = 6800.0 * RPM;
    }
    if c.idle_throttle <= 0.0 {
        c.idle_throttle = 0.06;
    }
    let n = c.cylinders.len();
    if let Some(d) = &mut c.ducts {
        d.insert_throttle(n).map_err(|e| e.to_string())?;
    }
    c.fuel_system = FuelSystem::premixed(c.fuel_system.fuel_temperature);
    if first {
        let axis = if c.ecu.load_axis == LoadAxis::Throttle { LoadAxis::Throttle } else { LoadAxis::Pressure };
        c.ecu = EcuConfig::estimate(c, axis);
    }
    if c.ducts.is_some() {
        convert_to_injection(c).map_err(|_| t!("port injection cannot be fitted"))?;
    }
    c.fit_injector();
    Ok(())
}
