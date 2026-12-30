//! A whole duct plan from a few choices, for the wizard (architecture §40).
//!
//! A complete network is the one [`conversion::create_ducts`] makes for this engine. A new plan takes all of it,
//! a replacement its intake or its exhaust only.

use super::config::{CombustionKind, EngineConfig};
use super::conversion;
use super::ducts::{DuctLink, DuctSystem, PortRef};
use crate::ecu::sensor::intake_tap;
use crate::ecu::{EcuConfig, LoadAxis};
use crate::flow::face::End;
use crate::flow::valve::ValveKind;
use crate::fuel::{FuelSystem, FuelSystemKind};
use crate::{params, t};

/// Length of the tubes of an empty plan, m.
const OPEN_LENGTH: f64 = 0.1;

/// What a plan replaces.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Extent {
    /// Intake and exhaust.
    All,
    /// The exhaust; the intake stays.
    Exhaust,
    /// The intake; the exhaust stays.
    Intake,
}

/// Architecture of the intake.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Layout {
    /// One throttle before a plenum.
    Single,
    /// The same, with one injector ahead of the throttle for all the cylinders.
    SinglePoint,
    /// One throttle for each cylinder.
    PerCylinder,
    /// A short open tube for each cylinder, without throttle, plenum or filter.
    Open,
}

/// A main dimension of a plan.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Dim {
    /// Pipe from the plenum to the intake port.
    RunnerLength,
    /// Its mean diameter.
    RunnerDiameter,
    /// Bore of every throttle.
    ThrottleBore,
    /// Plenum, or the air box when each cylinder has its throttle.
    Plenum,
    /// Pipe after the exhaust port.
    PrimaryLength,
    /// Its mean diameter.
    PrimaryDiameter,
}

impl Dim {
    /// Values accepted, SI: those of the settings it writes.
    pub fn range(self) -> (f64, f64) {
        match self {
            Dim::RunnerLength | Dim::PrimaryLength => (10e-3, 3.0),
            Dim::RunnerDiameter | Dim::PrimaryDiameter => (5e-3, 200e-3),
            Dim::ThrottleBore => (10e-3, 150e-3),
            Dim::Plenum => (0.05e-3, 100e-3),
        }
    }
}

/// A duct plan.
#[derive(Debug, Clone, PartialEq)]
pub struct DuctPlan {
    /// What it replaces.
    pub extent: Extent,
    /// Architecture of the intake; unused when the intake stays.
    pub layout: Layout,
    /// Dimensions that differ from the suggested ones, SI.
    pub dims: Vec<(Dim, f64)>,
}

fn carburetted(cfg: &EngineConfig) -> bool {
    matches!(cfg.fuel_system.kind, FuelSystemKind::Carburettor(_))
}

fn turbocharged(cfg: &EngineConfig) -> bool {
    cfg.ducts.as_ref().is_some_and(|d| !d.turbos.is_empty())
}

fn throttled(d: &DuctSystem) -> bool {
    d.links.iter().any(|l| matches!(l, DuctLink::Throttle { .. }))
}

/// Why this engine cannot take an extent, whatever the layout.
pub fn extent_refusal(cfg: &EngineConfig, extent: Extent) -> Option<&'static str> {
    match extent {
        Extent::Exhaust | Extent::Intake if cfg.ducts.is_none() => Some(t!("the engine has no ducts yet")),
        Extent::All | Extent::Exhaust if turbocharged(cfg) => Some(t!("it would remove the turbocharger")),
        Extent::All | Extent::Exhaust if cfg.two_stroke.is_some() && cfg.ducts.is_some() => Some(t!("it would replace the tuned exhaust of the two-stroke")),
        _ => None,
    }
}

/// Why this engine cannot take a layout.
pub fn layout_refusal(cfg: &EngineConfig, layout: Layout) -> Option<&'static str> {
    match layout {
        Layout::Single | Layout::SinglePoint | Layout::PerCylinder if cfg.combustion == CombustionKind::Diesel => Some(t!("a diesel has no throttle")),
        Layout::SinglePoint if !matches!(cfg.fuel_system.kind, FuelSystemKind::PortInjection) => Some(t!("the engine has no port injection")),
        Layout::Open if turbocharged(cfg) => Some(t!("it would remove the turbocharger")),
        Layout::Open if carburetted(cfg) => Some(t!("a carburettor needs a throttle")),
        _ => None,
    }
}

/// The pipe upstream of the intake port of the first cylinder, or the one downstream of its exhaust port. An intake
/// with nothing joined to its port is that pipe itself.
fn beside_port(d: &DuctSystem, kind: ValveKind) -> Option<PortRef> {
    let port = d.links.iter().find_map(|l| match l {
        DuctLink::Valves { cylinder: 0, kind: k, port } if *k == kind => Some(*port),
        _ => None,
    })?;
    let next = d.joined(PortRef { pipe: port.pipe, end: if port.end == End::Left { End::Right } else { End::Left } });
    next.or((kind == ValveKind::Intake).then_some(port))
}

/// Parameters that carry a dimension, for every cylinder.
fn ids(cfg: &EngineConfig, dim: Dim) -> Vec<String> {
    let Some(d) = &cfg.ducts else { return Vec::new() };
    let n = cfg.cylinders.len();
    let pipes = |kind, field: &str| beside_port(d, kind).map_or(Vec::new(), |p| d.siblings(p.pipe, n).into_iter().map(|i| format!("pipe.{}.{field}", d.pipes[i].name)).collect());
    match dim {
        Dim::RunnerLength => pipes(ValveKind::Intake, "length"),
        Dim::RunnerDiameter => pipes(ValveKind::Intake, "diameter"),
        Dim::PrimaryLength => pipes(ValveKind::Exhaust, "length"),
        Dim::PrimaryDiameter => pipes(ValveKind::Exhaust, "diameter"),
        Dim::ThrottleBore => d.links.iter().filter_map(|l| if let DuctLink::Throttle { a, .. } = l { Some(format!("throttle.{}.bore", d.pipes[a.pipe].name)) } else { None }).collect(),
        Dim::Plenum => {
            let mut found: Vec<usize> = (0..n).filter_map(|c| {
                let port = d.links.iter().find_map(|l| match l {
                    DuctLink::Valves { cylinder, kind: ValveKind::Intake, port } if *cylinder == c => Some(*port),
                    _ => None,
                })?;
                d.volume_beyond(PortRef { pipe: port.pipe, end: if port.end == End::Left { End::Right } else { End::Left } })
            }).collect();
            found.sort_unstable();
            found.dedup();
            found.into_iter().map(|v| format!("volume.{}.volume", d.volumes[v].name)).collect()
        }
    }
}

/// A dimension of the engine as it is, SI.
pub fn dimension(cfg: &EngineConfig, dim: Dim) -> Option<f64> {
    params::get(cfg, ids(cfg, dim).first()?)
}

impl DuctPlan {
    /// The dimensions this plan can set, with the values proposed for this engine: those of a complete network sized
    /// for it, or, for a replacement, those the engine already has.
    pub fn suggest(cfg: &EngineConfig, extent: Extent, layout: Layout) -> Result<Vec<(Dim, f64)>, String> {
        let built = DuctPlan { extent, layout, dims: Vec::new() }.build(cfg)?;
        // Not on a two-stroke: what follows its port is a cone of the tuned pipe.
        let exhaust: &[Dim] = if extent != Extent::Intake && cfg.two_stroke.is_none() { &[Dim::PrimaryLength, Dim::PrimaryDiameter] } else { &[] };
        let intake: &[Dim] = if extent == Extent::Exhaust { &[] } else { &[Dim::RunnerLength, Dim::RunnerDiameter, Dim::ThrottleBore, Dim::Plenum] };
        Ok(intake
            .iter()
            .chain(exhaust)
            .filter_map(|&dim| {
                let proposed = dimension(&built, dim)?;
                // The empty plan is short tubes by definition. A throttle or a plenum keeps its size only if there are as
                // many throttles as before: otherwise it feeds another number of cylinders.
                let count = |c: &EngineConfig| c.ducts.as_ref().map_or(0, |d| d.links.iter().filter(|l| matches!(l, DuctLink::Throttle { .. })).count());
                let same = matches!(dim, Dim::RunnerLength | Dim::RunnerDiameter) || count(cfg) == count(&built);
                let stays = match extent {
                    Extent::All => false,
                    Extent::Exhaust => true,
                    Extent::Intake => layout != Layout::Open && same,
                };
                let kept = stays.then(|| dimension(cfg, dim)).flatten();
                Some((dim, kept.unwrap_or(proposed)))
            })
            .collect())
    }

    /// The engine with this plan. `cfg` is left alone; a refusal says why.
    pub fn build(&self, cfg: &EngineConfig) -> Result<EngineConfig, String> {
        let layout = (self.extent != Extent::Exhaust).then(|| layout_refusal(cfg, self.layout)).flatten();
        if let Some(why) = extent_refusal(cfg, self.extent).or(layout) {
            return Err(why.into());
        }
        if self.extent == Extent::Exhaust {
            return self.build_exhaust(cfg);
        }
        let n = cfg.cylinders.len();
        let text = |e: crate::preset::PresetError| e.to_string();
        let mut c = cfg.clone();
        // Carburettors come off the pipes and are fitted again to the new ones.
        let carb = carburetted(cfg);
        if carb {
            conversion::remove_carburettors(&mut c)?;
            c.fuel_system = FuelSystem::premixed(cfg.fuel_system.fuel_temperature);
        }
        // Stop screw proposed for a throttle the engine did not have.
        let mut idle = c.idle_throttle;
        if turbocharged(cfg) {
            // The compressor and its line stay: only the throttles move.
            conversion::set_throttle_layout(&mut c, self.layout == Layout::PerCylinder)?;
        } else {
            let mut fresh = c.clone();
            fresh.ducts = None;
            conversion::create_ducts(&mut fresh)?;
            if self.layout != Layout::Open {
                // The network of a two-stroke comes without a throttle: one is fitted.
                let d = fresh.ducts.as_mut().expect("created");
                if !throttled(d) {
                    d.throttle_per_cylinder(n).map_err(text)?;
                    // Stop screw of the converted engines (conversion to spark ignition).
                    fresh.idle_throttle = if fresh.idle_throttle > 0.0 { fresh.idle_throttle } else { 0.06 };
                }
                conversion::set_throttle_layout(&mut fresh, self.layout == Layout::PerCylinder)?;
            }
            idle = fresh.idle_throttle;
            let fresh = fresh.ducts.expect("created");
            let mut d = match (self.extent, &c.ducts) {
                (Extent::Intake, Some(old)) => {
                    let mut d = old.clone();
                    d.replace_side(&fresh, ValveKind::Intake, n).map_err(text)?;
                    d
                }
                _ => fresh.clone(),
            };
            if self.layout == Layout::Open {
                let mouth = fresh.links.iter().find(|l| matches!(l, DuctLink::Open { track, .. } if track == "intake")).ok_or_else(|| t!("a pipe end is open").to_string())?;
                d.open_intake(OPEN_LENGTH, mouth, n).map_err(text)?;
            }
            c.set_ducts(d).map_err(text)?;
        }
        self.apply_dims(&mut c)?;
        finish(cfg, &mut c, idle);
        // The new intake has its injectors at the ports, or a single one.
        c.fuel_system.injector_pipes = Vec::new();
        if self.layout == Layout::SinglePoint
            && let Some(d) = &c.ducts
        {
            let pipe = d.common_intake(n).ok_or_else(|| t!("no tube is common to all the cylinders").to_string())?;
            c.fuel_system.injector_pipes = vec![d.pipes[pipe].name.clone(); n];
        }
        if carb {
            c.fuel_system = cfg.fuel_system.clone();
            conversion::carburettor(&mut c)?;
        }
        c.ducts.as_ref().expect("planned").validate(n).map_err(text)?;
        Ok(c)
    }
}

impl DuctPlan {
    fn apply_dims(&self, c: &mut EngineConfig) -> Result<(), String> {
        for &(dim, v) in &self.dims {
            for id in ids(c, dim) {
                params::set(c, &id, v)?;
            }
        }
        Ok(())
    }

    /// A new exhaust: the intake, its throttles, its carburettors and the control unit stay as they are.
    fn build_exhaust(&self, cfg: &EngineConfig) -> Result<EngineConfig, String> {
        let n = cfg.cylinders.len();
        let text = |e: crate::preset::PresetError| e.to_string();
        let mut fresh = cfg.clone();
        fresh.ducts = None;
        // A carburettor comes with its pipes: the network is made without it.
        fresh.fuel_system = FuelSystem::premixed(cfg.fuel_system.fuel_temperature);
        conversion::create_ducts(&mut fresh)?;
        let mut c = cfg.clone();
        let mut d = cfg.ducts.clone().ok_or_else(|| t!("the engine has no ducts yet").to_string())?;
        d.replace_side(&fresh.ducts.expect("created"), ValveKind::Exhaust, n).map_err(text)?;
        c.ecu.sensor_pipes.retain(|p| d.pipes.iter().any(|q| q.name == *p));
        c.set_ducts(d).map_err(text)?;
        self.apply_dims(&mut c)?;
        c.ducts.as_ref().expect("planned").validate(n).map_err(text)?;
        Ok(c)
    }
}

/// Idle stop and maps of the control unit for the new intake.
fn finish(old: &EngineConfig, c: &mut EngineConfig, idle: f64) {
    let Some(d) = &c.ducts else { return };
    // The released throttles let the same air through as before.
    if let Some(before) = old.ducts.as_ref().filter(|b| throttled(b) && throttled(d) && old.idle_throttle > 0.0) {
        let target = conversion::throttle_area(before, old.idle_throttle);
        let (mut lo, mut hi) = (0.0, 1.0);
        for _ in 0..40 {
            let mid = 0.5 * (lo + hi);
            if conversion::throttle_area(d, mid) < target { lo = mid } else { hi = mid }
        }
        c.idle_throttle = 0.5 * (lo + hi);
    } else if old.ducts.is_some() {
        c.idle_throttle = if old.idle_throttle > 0.0 { old.idle_throttle } else { idle };
    }
    if !crate::ecu::has_ignition(c) {
        return;
    }
    let same = old.ducts.as_ref().is_some_and(|b| std::mem::discriminant(&intake_tap(b)) == std::mem::discriminant(&intake_tap(d)) && throttled(b) == throttled(d));
    if same {
        c.ecu = old.ecu.clone();
        c.ecu.sensor_pipes.retain(|p| d.pipes.iter().any(|q| q.name == *p));
    } else if !throttled(d) {
        // Without a throttle only the pressure tells the load.
        let (enabled, sensors) = (c.ecu.enabled, std::mem::take(&mut c.ecu.sensor_pipes));
        c.ecu = EcuConfig::estimate(c, LoadAxis::Pressure);
        (c.ecu.enabled, c.ecu.sensor_pipes) = (enabled, sensors);
    } else {
        conversion::estimate_maps(c);
    }
}
