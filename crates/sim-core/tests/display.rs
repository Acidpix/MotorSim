//! What the 3D view reads of the engine: motion of the charge, flow through the valves, injector openings.

use sim_core::engine::{Engine, EngineConfig};

fn engine(path: &str, rpm: f64) -> Engine {
    Engine::new(EngineConfig::load(format!("{}/../../{path}", env!("CARGO_MANIFEST_DIR"))).unwrap(), rpm * std::f64::consts::TAU / 60.0).unwrap()
}

/// The openings shown hold all the fuel delivered, last as long as the pulses, and the pilot is one of them.
#[test]
fn shown_injections_are_the_delivered_ones() {
    for (path, pilot) in [("presets/single_cylinder_4t_diesel.toml", true), ("presets/single_cylinder_4t_diesel.toml", false), ("validation/epa_inline4_2.0l_di/engine.toml", false), ("presets/inline4_4t_si.toml", false)] {
        let mut cfg = EngineConfig::load(format!("{}/../../{path}", env!("CARGO_MANIFEST_DIR"))).unwrap();
        if pilot {
            cfg.fuel_system.pilot = Some((0.3, 1.5e-6));
        }
        let mut e = Engine::new(cfg, 200.0).unwrap();
        while e.cycles < 1 {
            e.step().unwrap();
        }
        let n = e.geometry().cylinders.len();
        // Openings by start time: the ring keeps the last four, read often enough to see them all.
        let mut seen = std::collections::BTreeMap::new();
        let before = e.fuel_delivered();
        let t0 = e.time();
        let read = |e: &Engine, seen: &mut std::collections::BTreeMap<(usize, u64), (f64, f64)>| {
            for c in 0..n {
                for s in e.cylinder_sample(c).sprays.iter().filter(|s| s.mass > 0.0) {
                    seen.insert((c, s.start.to_bits()), (s.mass, s.end - s.start));
                }
            }
        };
        read(&e, &mut seen);
        let old: f64 = seen.values().map(|v| v.0).sum();
        while e.cycles < 3 {
            for _ in 0..50 {
                e.step().unwrap();
            }
            read(&e, &mut seen);
        }
        let shown = seen.values().map(|v| v.0).sum::<f64>() - old;
        let delivered = e.fuel_delivered() - before;
        assert!(delivered > 0.0 && (shown / delivered - 1.0).abs() < 1e-9, "{path}: {shown} shown, {delivered} delivered");
        let of_first = seen.keys().filter(|k| k.0 == 0 && f64::from_bits(k.1) > t0).count();
        assert!((if pilot { 4 } else { 2 }..=if pilot { 6 } else { 3 }).contains(&of_first), "{path}: {of_first} openings");
        if !pilot {
            let width = e.injection_width(0) - e.cfg.fuel_system.injector.dead_time;
            let last = seen.iter().rfind(|k| k.0.0 == 0).unwrap().1.1;
            assert!((last / width - 1.0).abs() < 0.02, "{path}: open {last} s, pulse {width} s");
        }
    }
}

/// Gas goes in through the open intake valves and out through the exhaust ones; the vortices are those of the model.
#[test]
fn shown_flow_has_the_sign_of_the_stroke() {
    let mut e = engine("presets/inline4_4t_si.toml", 3000.0);
    while e.cycles < 2 {
        e.step().unwrap();
    }
    let (mut intake, mut exhaust) = (0.0f64, 0.0f64);
    while e.cycles < 3 {
        e.step().unwrap();
        let s = e.cylinder_sample(0);
        if (-280.0..-250.0).contains(&s.angle_atdc_deg) {
            intake = intake.max(s.valve_jets[0]);
            assert_eq!(s.valve_jets[1], 0.0, "exhaust valves are closed");
        }
        if (200.0..300.0).contains(&s.angle_atdc_deg) {
            exhaust = exhaust.min(s.valve_jets[1]);
        }
        let [swirl, ..] = e.charge_motion_of(0);
        assert!((s.swirl - swirl * e.omega()).abs() <= 1e-9 * s.swirl.abs().max(1.0));
        assert!(s.u_prime > 0.0 && s.nu_t > 0.0);
        if s.angle_atdc_deg.abs() > 100.0 && s.angle_atdc_deg < -100.0 {
            assert!(s.tumble >= 0.0, "the intake jets go to the exhaust side");
        }
    }
    assert!((20.0..400.0).contains(&intake), "{intake} m/s");
    assert!((-700.0..-20.0).contains(&exhaust), "{exhaust} m/s");
}

/// Sparks of every cylinder over some cycles: `(cylinder, number, time, angle, lit)` in the order of their times.
fn sparks(e: &mut Engine, cycles: usize) -> Vec<(usize, u32, f64, f64, bool)> {
    let mut seen = std::collections::BTreeMap::new();
    let end = e.cycles + cycles;
    while e.cycles < end {
        for _ in 0..20 {
            e.step().unwrap();
        }
        for c in 0..e.n_cylinders() {
            for s in e.cylinder_sample(c).sparks.iter().filter(|s| s.number > 0) {
                seen.insert((c, s.number), (s.time, s.angle_deg, s.lit));
            }
        }
    }
    let mut v: Vec<_> = seen.into_iter().map(|((c, n), (t, a, l))| (c, n, t, a, l)).collect();
    v.sort_by(|a, b| a.2.total_cmp(&b.2));
    v
}

/// The spark shown is the simulated one: at its advance, in the firing order, at the time when the crankshaft is there;
/// the flame starts with it. More advance moves it earlier by as much.
#[test]
fn shown_sparks_follow_the_advance() {
    let path = format!("{}/../../presets/inline4_4t_si.toml", env!("CARGO_MANIFEST_DIR"));
    let mut angles = Vec::new();
    for more in [0.0f64, 10.0] {
        let mut cfg = EngineConfig::load(&path).unwrap();
        cfg.ecu.enabled = false;
        cfg.advance += more.to_radians();
        // Above the end of the advance curve.
        let mut e = Engine::new(cfg.clone(), 1.2 * cfg.advance_full_speed).unwrap();
        // Flame and spark of the first cylinder: when the two zones appear.
        let (mut before, mut lit_at, mut step) = (false, None, 0.0);
        while lit_at.is_none() {
            let theta = e.theta();
            e.step().unwrap();
            step = (e.theta() - theta).to_degrees();
            let s = e.cylinder_sample(0);
            if s.burning && !before {
                lit_at = Some((e.time(), s.sparks.iter().map(|s| s.time).fold(0.0, f64::max), s.angle_atdc_deg));
            }
            before = s.burning;
        }
        let (now, spark, angle) = lit_at.unwrap();
        assert!(now - spark >= 0.0 && now - spark <= e.dt() * 1.001, "flame {now}, spark {spark}");
        let advance = cfg.advance.to_degrees();
        // The sample is that of the end of the step in which the plug fired.
        let turned = step * (now - spark) / e.dt();
        assert!((angle + advance - turned).abs() < 0.02, "flame at {angle}, advance {advance}, {turned} since the spark");
        let all = sparks(&mut e, 3);
        // The first charge of a cylinder may have come before any fuel.
        assert!(all.len() >= 12 && all.iter().all(|s| (s.4 || s.1 == 1) && (s.3 + advance).abs() < 1e-9), "{all:?}");
        // One after the other, evenly, as the cylinders fire.
        let mut order: Vec<_> = cfg.cylinders.iter().enumerate().map(|(i, c)| (c.firing_angle, i)).collect();
        order.sort_by(|a, b| a.0.total_cmp(&b.0));
        let first = order.iter().position(|o| o.1 == all[0].0).unwrap();
        for (k, s) in all.iter().enumerate() {
            assert_eq!(s.0, order[(first + k) % order.len()].1, "firing order: {all:?}");
        }
        angles.push(all[0].3);
    }
    assert!((angles[1] - angles[0] + 10.0).abs() < 1e-9, "{angles:?}");
}

/// With the control unit the spark is where the map puts it. Nothing is shown without ignition or in a diesel, and a
/// charge that cannot burn still has its spark.
#[test]
fn shown_sparks_exist_only_where_plugs_fire() {
    let load = |p: &str| EngineConfig::load(format!("{}/../../presets/{p}.toml", env!("CARGO_MANIFEST_DIR"))).unwrap();
    let mut cfg = load("inline4_4t_si");
    cfg.ecu.enabled = true;
    let mut e = Engine::new(cfg, 300.0).unwrap();
    let all = sparks(&mut e, 2);
    let shown = e.snapshot().advance_deg;
    assert!(!all.is_empty() && (all.last().unwrap().3 + shown).abs() < 1.0, "{all:?}, map {shown}");

    let mut off = Engine::new(load("single_cylinder_4t_si_ducts"), 300.0).unwrap();
    off.ignition = false;
    assert!(sparks(&mut off, 2).is_empty());
    let mut diesel = Engine::new(load("single_cylinder_4t_diesel"), 200.0).unwrap();
    assert!(sparks(&mut diesel, 2).is_empty());

    let mut lean = load("single_cylinder_4t_si_ducts");
    lean.misfire = true;
    lean.phi = 0.25;
    let mut lean = Engine::new(lean, 300.0).unwrap();
    let all = sparks(&mut lean, 3);
    assert!(all.iter().any(|s| !s.4), "{all:?}");
}

/// The way of the gas is the integral of its velocity; behind shut valves the last cell comes back to where it was.
#[test]
fn the_way_of_the_gas_is_the_integral_of_its_speed() {
    let mut e = engine("presets/single_cylinder_4t_si_ducts.toml", 3000.0);
    while e.cycles < 2 {
        e.step().unwrap();
    }
    let at = |e: &Engine| e.snapshot().pipes.concat();
    let (first, dt) = (at(&e), e.dt());
    let mut sum = vec![0.0; first.len()];
    let (mut closed, mut late) = (0, 0);
    for _ in 0..4000 {
        e.step().unwrap();
        sum.iter_mut().zip(at(&e)).for_each(|(s, c)| *s += c.u * dt);
        let c = e.cylinder_sample(0);
        for (s, kind) in c.shut.iter().zip([sim_core::flow::valve::ValveKind::Intake, sim_core::flow::valve::ValveKind::Exhaust]) {
            let lift = c.valve_lifts.iter().zip(&e.cfg.layout.valves).filter(|v| v.1.kind == kind).map(|v| *v.0).fold(0.0, f64::max);
            // The flow of a step is that of the lift at its start.
            late += usize::from(!*s && lift == 0.0);
            assert!(!*s || lift < 1e-4, "shut with a lift of {lift} m");
            closed += usize::from(*s);
        }
    }
    assert!(closed > 1000 && late <= 10, "{closed} shut, {late} late");
    for ((s, a), b) in sum.iter().zip(&first).zip(at(&e)) {
        assert!((b.way - a.way - s).abs() < 1e-9, "{} {s}", b.way - a.way);
    }
}

/// The masses shown at the ports of a two-stroke are those the crankcase and the cylinder won and lost.
#[test]
fn shown_port_flows_are_the_simulated_ones() {
    let mut e = engine("presets/single_cylinder_2t_125_gp.toml", 9000.0);
    let state = |e: &Engine| (e.crankcase_state(0).0, e.cylinder_state(0).mass(), e.cylinder_sample(0).crankcase.unwrap().passed);
    let (cc0, cy0, p0) = state(&e);
    let mut back = false;
    let mut last = p0;
    while e.cycles < 3 {
        for _ in 0..40 {
            e.step().unwrap();
        }
        let p = state(&e).2;
        // The tuned pipe sends gas back into the cylinder.
        back |= p[2] < last[2] - 1e-9;
        last = p;
    }
    let (cc1, cy1, p1) = state(&e);
    let [intake, transfer, exhaust] = [0, 1, 2].map(|i| p1[i] - p0[i]);
    assert!(transfer > 0.0 && exhaust > 0.0 && back, "{intake} {transfer} {exhaust} {back}");
    let scale = transfer.max(intake);
    assert!((cc1 - cc0 - (intake - transfer)).abs() < 1e-9 * scale, "crankcase: {} against {}", cc1 - cc0, intake - transfer);
    assert!((cy1 - cy0 - (transfer - exhaust)).abs() < 1e-9 * scale, "cylinder: {} against {}", cy1 - cy0, transfer - exhaust);
}

/// The gas shown at the exhaust port of a two-stroke is the burned gas of the cylinder until the transfers open.
#[test]
fn shown_exhaust_gas_is_what_the_cylinder_loses() {
    let mut e = engine("presets/single_cylinder_2t_125_gp.toml", 4000.0);
    // The first turns do not fire.
    while e.theta() < 8.0 * std::f64::consts::TAU {
        e.step().unwrap();
    }
    let from = e.theta();
    let mut passed = e.cylinder_sample(0).crankcase.unwrap().passed;
    let mut blowdown = 0;
    while e.theta() < from + std::f64::consts::PI {
        e.step().unwrap();
        let c = e.cylinder_sample(0);
        let cc = c.crankcase.unwrap();
        let out = cc.passed[2] - passed[2];
        if out > 0.0 && cc.passed[1] == passed[1] {
            blowdown += 1;
            assert!(c.y_burned > 0.9, "no combustion");
            assert!((cc.leaving[1] - c.y_burned).abs() < 0.02, "{} at the port, {} in the cylinder", cc.leaving[1], c.y_burned);
        }
        passed = cc.passed;
    }
    assert!(blowdown > 50, "{blowdown} steps");
}
