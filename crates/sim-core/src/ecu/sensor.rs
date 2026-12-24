//! What the control unit senses: intake pressure and temperature, and the exhaust gas of its lambda
//! sensors, read in the cells of the 1D ducts. Finding a place for them in any duct network is done
//! here from the graph of its links.

use crate::engine::ducts::{DuctLink, DuctSystem, PortRef};
use crate::flow::face::End;
use crate::flow::valve::ValveKind;
use crate::thermo::mixture::{AIR, BURNED, Composition, FUEL};
use std::collections::{HashMap, HashSet, VecDeque};

/// Largest λ reported (no fuel at all in the gas).
pub const LAMBDA_MAX: f64 = 10.0;

/// λ of a gas, burned or not: the air it was made from over the air its fuel needs. The burned lump is a
/// stoichiometric product (see [`crate::thermo::mixture`]), so this is exact. A real sensor reads a
/// little leaner after a misfire, when oxygen and fuel arrive together and do not burn completely on its
/// electrode **[S]**.
pub fn gas_lambda(y: &Composition, afr_st: f64) -> f64 {
    let air = y[AIR] + y[BURNED] * afr_st / (1.0 + afr_st);
    let fuel = y[FUEL] + y[BURNED] / (1.0 + afr_st);
    if fuel * afr_st * LAMBDA_MAX <= air { LAMBDA_MAX } else { air / (fuel * afr_st) }
}

/// Voltage of a switching (zirconia) sensor: about 0.9 V rich, 0.1 V lean, steep at λ = 1. Shape of the
/// usual characteristic curve, not a measured one **[S]**.
pub fn switching_voltage(lambda: f64) -> f64 {
    0.1 + 0.8 / (1.0 + ((lambda - 1.0) / 0.004).clamp(-50.0, 50.0).exp())
}

/// Where the intake pressure and temperature are taken.
#[derive(Debug, Clone, PartialEq)]
pub enum IntakeTap {
    /// No ducts: the intake reservoir.
    Reservoir,
    /// Mean of these volumes (plenums).
    Volumes(Vec<usize>),
    /// Mean of these pipes, at their middle (no plenum behind the throttle).
    Pipes(Vec<usize>),
}

/// Place of a lambda sensor.
#[derive(Debug, Clone, PartialEq)]
pub struct ExhaustTap {
    /// Pipe.
    pub pipe: usize,
    /// End its gas comes from.
    pub from: End,
    /// Cylinders whose gas reaches it.
    pub cylinders: Vec<usize>,
    /// Volume of the ducts between the valves and the sensor, m³ (transport delay).
    pub volume: f64,
}

/// Distance of the sensor from the upstream end of its pipe, m.
const SENSOR_DEPTH: f64 = 0.12;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
enum Node {
    Pipe(usize),
    Volume(usize),
}

/// Links between nodes; `cross` tells which links are followed.
fn edges(sys: &DuctSystem, cross: impl Fn(&DuctLink) -> bool) -> HashMap<Node, Vec<(Node, usize)>> {
    let mut e: HashMap<Node, Vec<(Node, usize)>> = HashMap::new();
    for (k, l) in sys.links.iter().enumerate() {
        let mut nodes: Vec<Node> = DuctSystem::link_ports(l).iter().map(|p: &PortRef| Node::Pipe(p.pipe)).collect();
        if let DuctLink::Volume { volume, .. } = l {
            nodes.push(Node::Volume(*volume));
        }
        if !cross(l) || nodes.len() < 2 {
            continue;
        }
        for (i, a) in nodes.iter().enumerate() {
            for (j, b) in nodes.iter().enumerate() {
                if i != j {
                    e.entry(*a).or_default().push((*b, k));
                }
            }
        }
    }
    e
}

/// Nodes reached from `start` without entering `wall`, with their distance.
fn reach(e: &HashMap<Node, Vec<(Node, usize)>>, start: Node, wall: Option<Node>) -> HashMap<Node, usize> {
    let mut seen = HashMap::from([(start, 0)]);
    let mut queue = VecDeque::from([start]);
    while let Some(n) = queue.pop_front() {
        let d = seen[&n];
        for &(m, _) in e.get(&n).into_iter().flatten() {
            if Some(m) != wall && !seen.contains_key(&m) {
                seen.insert(m, d + 1);
                queue.push_back(m);
            }
        }
    }
    seen
}

fn valve_pipes(sys: &DuctSystem, side: ValveKind) -> Vec<(usize, usize)> {
    sys.links.iter().filter_map(|l| if let DuctLink::Valves { cylinder, kind, port } = l { (*kind == side).then_some((*cylinder, port.pipe)) } else { None }).collect()
}

/// Intake tap of a duct system: the volume nearest to the valves behind the throttle (the plenum), or the
/// intake pipes themselves.
pub fn intake_tap(sys: &DuctSystem) -> IntakeTap {
    let e = edges(sys, |l| !matches!(l, DuctLink::Throttle { .. } | DuctLink::Filter { .. } | DuctLink::Compressor { .. } | DuctLink::Valve { .. }));
    let pipes = valve_pipes(sys, ValveKind::Intake);
    let mut volumes: Vec<usize> = Vec::new();
    for &(_, p) in &pipes {
        let near = reach(&e, Node::Pipe(p), None).into_iter().filter_map(|(n, d)| if let Node::Volume(v) = n { Some((d, v)) } else { None }).min();
        match near {
            Some((_, v)) => volumes.push(v),
            None => {
                let mut p: Vec<usize> = pipes.iter().map(|p| p.1).collect();
                p.sort_unstable();
                p.dedup();
                return if p.is_empty() { IntakeTap::Reservoir } else { IntakeTap::Pipes(p) };
            }
        }
    }
    volumes.sort_unstable();
    volumes.dedup();
    if volumes.is_empty() { IntakeTap::Reservoir } else { IntakeTap::Volumes(volumes) }
}

/// Lambda sensors of a duct system: one per separate exhaust line, in the first pipe that all the gas of
/// its cylinders must go through, behind the turbine if there is one. `wanted`: names of pipes to use
/// instead in their line.
pub fn exhaust_taps(sys: &DuctSystem, wanted: &[String]) -> Vec<ExhaustTap> {
    let e = edges(sys, |_| true);
    let mut left: Vec<(usize, usize)> = valve_pipes(sys, ValveKind::Exhaust);
    let open: HashSet<usize> = sys.links.iter().filter_map(|l| if let DuctLink::Open { port, .. } = l { Some(port.pipe) } else { None }).collect();
    let mut taps = Vec::new();
    while let Some(&(_, first)) = left.first() {
        let line = reach(&e, Node::Pipe(first), None);
        let (mine, others): (Vec<_>, Vec<_>) = left.into_iter().partition(|&(_, p)| line.contains_key(&Node::Pipe(p)));
        left = others;
        let far: Vec<HashMap<Node, usize>> = mine.iter().map(|&(_, p)| reach(&e, Node::Pipe(p), None)).collect();
        let distance = |n: Node| far.iter().map(|r| r[&n]).max().unwrap_or(0);
        // Pipes that no gas can avoid on its way out.
        let single = |p: usize| {
            let wall = Some(Node::Pipe(p));
            mine.iter().all(|&(_, s)| s == p || !reach(&e, Node::Pipe(s), wall).keys().any(|n| matches!(n, Node::Pipe(q) if open.contains(q))))
        };
        let mut candidates: Vec<(usize, usize)> = line.keys().filter_map(|n| if let Node::Pipe(p) = n { Some(*p) } else { None }).filter(|&p| single(p)).map(|p| (distance(Node::Pipe(p)), p)).collect();
        candidates.sort_unstable();
        let turbine = sys.links.iter().filter_map(|l| if let DuctLink::Turbine { a, .. } = l { line.contains_key(&Node::Pipe(a.pipe)).then(|| distance(Node::Pipe(a.pipe))) } else { None }).max();
        let after = |d: usize| d >= 1 && turbine.is_none_or(|t| d > t);
        let named = line.keys().filter_map(|n| if let Node::Pipe(p) = n { Some(*p) } else { None }).filter(|&p| wanted.contains(&sys.pipes[p].name)).min();
        let Some(pipe) = named.or_else(|| candidates.iter().find(|c| after(c.0)).or(candidates.last()).map(|c| c.1)) else { continue };
        // Upstream part of the line: reached from the valves without entering the sensor's pipe.
        let mut up: HashSet<Node> = HashSet::new();
        let mut cylinders = Vec::new();
        for &(c, s) in &mine {
            cylinders.push(c);
            if s != pipe {
                up.extend(reach(&e, Node::Pipe(s), Some(Node::Pipe(pipe))).into_keys());
            }
        }
        let bore = |p: usize| { let q = &sys.pipes[p]; std::f64::consts::PI / 12.0 * (q.d_left * q.d_left + q.d_left * q.d_right + q.d_right * q.d_right) * q.length };
        let volume = up.iter().map(|n| match n { Node::Pipe(p) => bore(*p), Node::Volume(v) => sys.volumes[*v].volume }).sum::<f64>() + 0.3 * bore(pipe);
        // Its upstream end: the one linked to a pipe or volume of that part, or to the valves.
        let from = sys
            .links
            .iter()
            .find_map(|l| {
                let ports = DuctSystem::link_ports(l);
                let own = ports.iter().find(|p| p.pipe == pipe)?;
                let upstream = matches!(l, DuctLink::Valves { .. })
                    || ports.iter().any(|p| p.pipe != pipe && up.contains(&Node::Pipe(p.pipe)))
                    || matches!(l, DuctLink::Volume { volume, .. } if up.contains(&Node::Volume(*volume)));
                upstream.then_some(own.end)
            })
            .unwrap_or(End::Left);
        cylinders.sort_unstable();
        cylinders.dedup();
        taps.push(ExhaustTap { pipe, from, cylinders, volume });
    }
    taps.sort_by_key(|t| t.cylinders.first().copied());
    taps
}

/// Cell of a tap in a pipe of `n` cells of length `dx`.
pub fn tap_cell(t: &ExhaustTap, n: usize, dx: f64) -> usize {
    let k = ((SENSOR_DEPTH / dx) as usize).min(n / 2);
    if t.from == End::Left { k } else { n - 1 - k }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::engine::EngineConfig;

    #[test]
    fn lambda_does_not_depend_on_how_much_has_burned() {
        let gas = crate::thermo::mixture::GasModel::new(crate::thermo::mixture::FuelSpec::isooctane());
        for l in [0.8, 0.95, 1.0, 1.1, 1.3] {
            let y = gas.fresh_mixture(1.0 / l, 0.0);
            assert!((gas_lambda(&y, gas.afr_st) - l).abs() < 1e-12);
            let b = gas.burn(&y);
            let m: f64 = b.iter().sum();
            assert!((gas_lambda(&b.map(|v| v / m), gas.afr_st) - l).abs() < 1e-12, "burned at {l}");
        }
        assert_eq!(gas_lambda(&[1.0, 0.0, 0.0], gas.afr_st), LAMBDA_MAX);
        assert!(switching_voltage(0.98) > 0.88 && switching_voltage(1.02) < 0.12 && (switching_voltage(1.0) - 0.5).abs() < 1e-12);
    }

    #[test]
    fn sensors_find_their_place_on_every_preset() {
        for f in std::fs::read_dir(concat!(env!("CARGO_MANIFEST_DIR"), "/../../presets")).unwrap() {
            let path = f.unwrap().path();
            let name = path.file_stem().unwrap().to_string_lossy().into_owned();
            let cfg = EngineConfig::load(&path).unwrap();
            let Some(d) = &cfg.ducts else { continue };
            let taps = exhaust_taps(d, &[]);
            let mut all: Vec<usize> = taps.iter().flat_map(|t| t.cylinders.clone()).collect();
            all.sort_unstable();
            assert_eq!(all, (0..cfg.cylinders.len()).collect::<Vec<_>>(), "{name}: every cylinder has one sensor");
            println!("{name}: {:?} {:?}", intake_tap(d), taps.iter().map(|t| (&d.pipes[t.pipe].name, t.cylinders.len(), (t.volume * 1e3 * 100.0).round() / 100.0)).collect::<Vec<_>>());
            if name == "inline4_4t_si_turbo" {
                assert_eq!(d.pipes[taps[0].pipe].name, "front_pipe", "behind the turbine and the wastegate");
            }
            if name == "v8_4t_si" {
                assert_eq!(taps.len(), 2, "one per bank");
            }
            if name.starts_with("inline4") {
                let IntakeTap::Volumes(v) = intake_tap(d) else { panic!("{name}: no plenum") };
                assert_eq!(v.iter().map(|&v| d.volumes[v].name.as_str()).collect::<Vec<_>>(), ["plenum"]);
            }
        }
    }
}
