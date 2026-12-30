//! Fitting and removing turbochargers (architecture §40).
//!
//! The parts are those of the turbocharged preset (compressor, intercooler, blow-off valve, turbine, wastegate and
//! their pipes), scaled to the displacement each turbocharger serves. The places are found from the network: the
//! turbine where the gas of its cylinders has come together, the compressor on the way of all the air, upstream of
//! the throttles.

use super::{DuctLink, DuctPipe, DuctSystem, DuctVolume, End, PortRef, Sense, ValveKind, invalid, reach};
use crate::preset::PresetError;
use crate::{t, tf};

/// Names of the pipes fitted with a turbocharger, which go away with it.
const FITTED: [&str; 7] = ["turbo_inlet", "charge_pipe", "ic_in", "ic_out", "turbine_feed", "downpipe", "turbo_stub"];

fn refused(msg: impl Into<String>) -> PresetError {
    invalid("turbo", msg)
}

fn across(p: PortRef) -> PortRef {
    PortRef { pipe: p.pipe, end: if p.end == End::Left { End::Right } else { End::Left } }
}

/// Turbocharger of flow `k` times that of `src` at the same tip speeds: areas follow the flow, speeds fall as
/// `1/s`, the inertia grows as `s⁵` and the bearing friction coefficient as `s⁴`, with `s = √k`.
pub fn scale_turbo(t: &mut crate::network::Turbocharger, k: f64) {
    let s = k.sqrt();
    t.compressor.tip_diameter *= s;
    t.compressor.exit_width *= s;
    t.compressor.inducer_diameter *= s;
    t.turbine.tip_diameter *= s;
    t.turbine.nozzle_area *= k;
    t.inertia *= s.powi(5);
    t.bearing *= s.powi(4);
    t.initial_speed /= s;
}

impl DuctSystem {
    /// Cylinders that no longer reach the atmosphere once pipe end `p` is taken out of its link, and the pipes
    /// each still reaches.
    fn cut(&self, p: PortRef, kind: ValveKind, cylinders: usize) -> (u64, Vec<Vec<usize>>) {
        let mut s = self.clone();
        if let Some(i) = s.link_of(p) {
            match &mut s.links[i] {
                DuctLink::Junction { ports } => ports.retain(|q| *q != p),
                _ => {
                    s.links.remove(i);
                }
            }
        }
        let flow = s.adjacency(false);
        let mouths: Vec<usize> = s.links.iter().filter_map(|l| if let DuctLink::Open { port, .. } = l { Some(port.pipe) } else { None }).collect();
        let paths: Vec<Vec<usize>> = (0..cylinders.min(64)).map(|c| self.valve_port(c, kind).map_or(Vec::new(), |v| reach(&flow, v.pipe))).collect();
        let cut = paths.iter().enumerate().filter(|(_, path)| !path.iter().any(|n| mouths.contains(n))).fold(0, |m, (c, _)| m | 1 << c);
        (cut, paths)
    }

    /// Pipe end nearest to the valves through which all the gas of exactly the cylinders `mask` passes, on their
    /// side of it; for the intake, upstream of every throttle.
    fn narrowest(&self, mask: u64, kind: ValveKind, cylinders: usize) -> Option<PortRef> {
        let flow = self.adjacency(false);
        let mut depth = vec![usize::MAX; flow.len()];
        for c in 0..cylinders {
            if let Some(v) = self.valve_port(c, kind).filter(|_| mask >> c & 1 == 1) {
                for (d, n) in reach(&flow, v.pipe).into_iter().enumerate() {
                    depth[n] = depth[n].min(d);
                }
            }
        }
        let mut best: Option<((bool, usize, usize), PortRef)> = None;
        for pipe in 0..self.pipes.len() {
            for end in [End::Left, End::Right] {
                let p = PortRef { pipe, end };
                let open = self.link_of(p).is_some_and(|i| !matches!(self.links[i], DuctLink::Valves { .. } | DuctLink::Turbine { .. } | DuctLink::Compressor { .. } | DuctLink::Closed { .. }));
                if !open || depth[pipe] == usize::MAX {
                    continue;
                }
                let (cut, paths) = self.cut(p, kind, cylinders);
                let mine = |n: usize| paths.iter().enumerate().any(|(c, path)| mask >> c & 1 == 1 && path.contains(&n));
                if cut != mask || !mine(pipe) {
                    continue;
                }
                let throttles = |l: &DuctLink| !matches!(l, DuctLink::Throttle { a, b, .. } if !(mine(a.pipe) && mine(b.pipe)));
                if kind == ValveKind::Intake && !self.links.iter().all(throttles) {
                    continue;
                }
                // Out of the cylinder head when possible.
                let key = (self.pipes[pipe].head_port.is_some(), depth[pipe], pipe);
                if best.as_ref().is_none_or(|b| key < b.0) {
                    best = Some((key, p));
                }
            }
        }
        best.map(|b| b.1)
    }

    /// Makes sure pipe end `p` has a plain joint, on a stub added there otherwise. Returns the pipes of both sides.
    fn plain_joint(&mut self, p: PortRef, cylinders: usize) -> Result<[(String, End); 2], PresetError> {
        if !matches!(self.joint_at(p), Some((super::edit::Joint::Plain, _))) {
            let n = self.insert_tube(p, cylinders)?;
            self.pipes[n].name = self.free_name("turbo_stub");
        }
        let q = self.joint_at(p).ok_or_else(|| refused(t!("a pipe end is open")))?.1;
        Ok([p, q].map(|x| (self.pipes[x.pipe].name.clone(), x.end)))
    }

    fn named(&self, (name, end): &(String, End)) -> PortRef {
        PortRef { pipe: self.pipes.iter().position(|p| p.name == *name).expect("kept pipe"), end: *end }
    }

    /// Where the blow-off valve reads the manifold pressure: the volume behind a throttle, or the pipe itself.
    /// `None` without a throttle: there is nothing to blow off.
    pub(super) fn manifold(&self) -> Option<Sense> {
        let b = self.links.iter().find_map(|l| if let DuctLink::Throttle { b, .. } = l { Some(*b) } else { None })?;
        let flow = self.adjacency(false);
        let toward = self.from_intake_valves(b.pipe);
        let np = self.pipes.len();
        let volume = reach(&flow, b.pipe).into_iter().find(|&n| n >= np && self.links.iter().any(|l| matches!(l, DuctLink::Volume { volume, port, .. } if *volume == n - np && self.from_intake_valves(port.pipe) < toward)));
        Some(volume.map_or(Sense::Port(b), |n| Sense::Volume(n - np)))
    }

    /// Adds a turbocharger for each group of cylinders in `groups` (one bit per cylinder), with the parts of
    /// `template` (the turbocharged preset) scaled from its `template_swept` m³ to the `swept` m³ of a cylinder.
    pub fn add_turbos(&mut self, groups: &[u64], swept: f64, template: &DuctSystem, template_swept: f64, cylinders: usize) -> Result<(), PresetError> {
        if !self.turbos.is_empty() {
            return Err(refused(t!("the engine already has a turbocharger")));
        }
        let mut s = self.clone();
        let all = groups.iter().fold(0, |m, g| m | g);
        // Exhaust: one place per turbine.
        let mut exhaust = Vec::new();
        for &g in groups {
            let none = || refused(t!("the exhaust of these cylinders never comes together: join them in a collector, or fit two turbochargers on separate banks"));
            let p = s.narrowest(g, ValveKind::Exhaust, cylinders).ok_or_else(none)?;
            exhaust.push(s.plain_joint(p, cylinders)?);
        }
        // Intake: one way for all the air, or one per group.
        let none = || refused(t!("the air of these cylinders has no common way upstream of the throttles: join the intakes first"));
        let intake: Vec<[(String, End); 2]> = match s.narrowest(all, ValveKind::Intake, cylinders) {
            Some(p) => vec![s.plain_joint(p, cylinders)?],
            None if groups.len() > 1 => {
                let mut v = Vec::new();
                for &g in groups {
                    let p = s.narrowest(g, ValveKind::Intake, cylinders).ok_or_else(none)?;
                    v.push(s.plain_joint(p, cylinders)?);
                }
                v
            }
            None => return Err(none()),
        };
        let manifold = s.manifold();
        let part = |name: &str| -> DuctPipe { template.pipes.iter().find(|p| p.name == name).expect("template pipe").clone() };
        let find = |f: &dyn Fn(&DuctLink) -> bool| template.links.iter().find(|l| f(l)).expect("template link").clone();
        let wastegate = find(&|l| matches!(l, DuctLink::Valve { reference: None, .. }));
        let blow_off = find(&|l| matches!(l, DuctLink::Valve { reference: Some(_), .. }));
        let vent = find(&|l| matches!(l, DuctLink::Open { port, .. } if template.pipes[port.pipe].name == "bov_vent"));
        let cooler = template.volumes.iter().find(|v| v.heat_conductance > 0.0).expect("template intercooler").clone();
        let parallel = intake.len() < groups.len();
        let (mut inlets, mut outlets) = (Vec::new(), Vec::new());
        for (i, &g) in groups.iter().enumerate() {
            let k = f64::from(g.count_ones()) * swept / template_swept;
            let d = k.sqrt();
            let add = |s: &mut DuctSystem, mut p: DuctPipe, name: &str| {
                p.name = s.free_name(name);
                (p.d_left, p.d_right, p.cylinder) = (p.d_left * d, p.d_right * d, 0);
                s.pipes.push(p);
                s.pipes.len() - 1
            };
            let left = |pipe: usize| PortRef { pipe, end: End::Left };
            let right = |pipe: usize| PortRef { pipe, end: End::Right };
            let turbo = s.turbos.len();
            let mut t = template.turbos[0].clone();
            t.name = format!("t{}", i + 1);
            scale_turbo(&mut t, k);
            s.turbos.push(t);
            // Compressor, charge pipe, intercooler.
            let way = &intake[if parallel { 0 } else { i }];
            let (down, up) = (s.named(&way[0]), s.named(&way[1]));
            let charge = add(&mut s, part("charge_pipe"), "charge_pipe");
            let ic_in = add(&mut s, part("ic_in"), "ic_in");
            let ic_out = add(&mut s, part("ic_out"), "ic_out");
            let inlet = if parallel {
                let n = add(&mut s, part("ic_out"), "turbo_inlet");
                inlets.push(left(n));
                right(n)
            } else {
                up
            };
            if !parallel || i == 0 {
                s.links.retain(|l| !matches!(l, DuctLink::Junction { ports } if ports.contains(&down)));
            }
            s.links.push(DuctLink::Compressor { a: inlet, b: left(charge), turbo });
            let volume = s.volumes.len();
            let name = s.free_name("intercooler");
            s.volumes.push(DuctVolume { name, volume: cooler.volume * k, heat_conductance: cooler.heat_conductance * k, ..cooler.clone() });
            s.links.push(DuctLink::Volume { volume, port: right(ic_in), loss: 0.5 });
            s.links.push(DuctLink::Volume { volume, port: left(ic_out), loss: 0.5 });
            let mut junction = vec![right(charge), left(ic_in)];
            if let Some(manifold) = manifold {
                let bov = add(&mut s, part("bov_pipe"), "bov_pipe");
                let out = add(&mut s, part("bov_vent"), "bov_vent");
                junction.push(left(bov));
                let mut valve = blow_off.clone();
                if let DuctLink::Valve { a, b, diameter, sense, reference, .. } = &mut valve {
                    (*a, *b, *diameter, *sense, *reference) = (right(bov), left(out), *diameter * d, Sense::Port(left(bov)), Some(manifold));
                }
                s.links.push(valve);
                let mut mouth = vent.clone();
                if let DuctLink::Open { port, .. } = &mut mouth {
                    *port = right(out);
                }
                s.links.push(mouth);
            }
            s.links.push(DuctLink::Junction { ports: junction });
            if parallel {
                outlets.push(right(ic_out));
            } else {
                s.links.push(DuctLink::Junction { ports: vec![right(ic_out), down] });
            }
            // Turbine and wastegate.
            let (upstream, downstream) = (s.named(&exhaust[i][0]), s.named(&exhaust[i][1]));
            let feed = add(&mut s, part("turbine_feed"), "turbine_feed");
            let bypass = add(&mut s, part("wg_pipe"), "wg_pipe");
            let out = add(&mut s, part("downpipe"), "downpipe");
            let back = add(&mut s, part("wg_out"), "wg_out");
            s.links.retain(|l| !matches!(l, DuctLink::Junction { ports } if ports.contains(&upstream)));
            s.links.push(DuctLink::Junction { ports: vec![upstream, left(feed), left(bypass)] });
            s.links.push(DuctLink::Turbine { a: right(feed), b: left(out), turbo });
            let mut gate = wastegate.clone();
            if let DuctLink::Valve { a, b, diameter, sense, .. } = &mut gate {
                (*a, *b, *diameter, *sense) = (right(bypass), left(back), *diameter * d, Sense::Port(right(ic_out)));
            }
            s.links.push(gate);
            s.links.push(DuctLink::Junction { ports: vec![right(out), right(back), downstream] });
        }
        if parallel {
            let (down, up) = (s.named(&intake[0][0]), s.named(&intake[0][1]));
            inlets.insert(0, up);
            outlets.push(down);
            s.links.push(DuctLink::Junction { ports: inlets });
            s.links.push(DuctLink::Junction { ports: outlets });
        }
        s.validate(cylinders)?;
        *self = s;
        Ok(())
    }

    /// Takes the turbochargers off with everything fitted with them: compressors, intercoolers, blow-off valves,
    /// turbines, wastegates.
    pub fn remove_turbos(&mut self, cylinders: usize) -> Result<(), PresetError> {
        if self.turbos.is_empty() {
            return Err(refused(t!("the engine has no turbocharger")));
        }
        let mut s = self.clone();
        let links_of = |f: &dyn Fn(&DuctLink) -> Option<(PortRef, PortRef)>| self.links.iter().filter_map(f).collect::<Vec<_>>();
        let compressors = links_of(&|l| if let DuctLink::Compressor { a, b, .. } = l { Some((*a, *b)) } else { None });
        let turbines = links_of(&|l| if let DuctLink::Turbine { a, b, .. } = l { Some((*a, *b)) } else { None });
        // Ports meeting the other end of the pipe of `p`.
        let beside = |p: PortRef| self.link_of(across(p)).map(|i| Self::link_ports(&self.links[i])).unwrap_or_default();
        // Valves that bypass a turbine, and those that blow off behind a compressor.
        let mut gone = Vec::new();
        for l in &self.links {
            let DuctLink::Valve { a, reference, .. } = l else { continue };
            let found = match reference {
                None => turbines.iter().any(|t| beside(t.0).contains(&across(*a))),
                Some(_) => compressors.iter().any(|c| beside(across(c.1)).is_empty() || self.link_of(across(c.1)).is_some_and(|i| Self::link_ports(&self.links[i]).contains(&across(*a)))),
            };
            if found {
                gone.push(l.clone());
            }
        }
        // Their pipes, and the mouths of the blow-off valves.
        let mut dead = vec![false; s.pipes.len()];
        for l in &gone {
            Self::link_ports(l).iter().for_each(|p| dead[p.pipe] = true);
        }
        s.links.retain(|l| !gone.contains(l) && !matches!(l, DuctLink::Open { port, .. } if dead[port.pipe]));
        for l in &mut s.links {
            if let DuctLink::Junction { ports } = l {
                ports.retain(|p| !dead[p.pipe]);
            }
        }
        // Intercoolers: their two pipes joined again.
        for v in 0..s.volumes.len() {
            if s.volumes[v].heat_conductance <= 0.0 {
                continue;
            }
            let ports: Vec<PortRef> = s.links.iter().filter_map(|l| if let DuctLink::Volume { volume, port, .. } = l { (*volume == v).then_some(*port) } else { None }).collect();
            if ports.len() == 2 {
                s.links.retain(|l| !matches!(l, DuctLink::Volume { volume, .. } if *volume == v));
                s.links.push(DuctLink::Junction { ports });
            }
        }
        // Turbines and compressors become plain joints; a compressor beside another one goes with its whole branch.
        let mut inlets: Vec<usize> = Vec::new();
        for l in std::mem::take(&mut s.links) {
            match l {
                DuctLink::Turbine { a, b, .. } => s.links.push(DuctLink::Junction { ports: vec![a, b] }),
                DuctLink::Compressor { a, b, .. } => {
                    let way = compressors.iter().position(|c| beside(c.0).contains(&across(a)));
                    if way.is_none_or(|w| !inlets.contains(&w)) {
                        inlets.extend(way);
                        s.links.push(DuctLink::Junction { ports: vec![a, b] });
                    }
                }
                l => s.links.push(l),
            }
        }
        s.turbos.clear();
        s.prune(dead);
        // The pipes that were fitted with them.
        let fitted: Vec<String> = s.pipes.iter().map(|p| p.name.clone()).filter(|n| FITTED.iter().any(|f| n.starts_with(f))).collect();
        for name in fitted {
            if let Some(i) = s.pipes.iter().position(|p| p.name == name) {
                // Kept where the network would not hold without it.
                let mut t = s.clone();
                if t.remove_pipe(i).is_ok() && t.check_structure(cylinders).is_ok() {
                    s = t;
                }
            }
        }
        s.validate(cylinders).map_err(|e| refused(tf!("the turbocharger cannot be removed: {e}")))?;
        *self = s;
        Ok(())
    }

    /// Removes the pipes marked in `dead` and every pipe left with a free end, with the volumes nothing uses.
    fn prune(&mut self, mut dead: Vec<bool>) {
        loop {
            self.links.retain(|l| !matches!(l, DuctLink::Junction { ports } if ports.len() < 2));
            let mut changed = false;
            for (i, gone) in dead.iter_mut().enumerate() {
                let mine = |p: &PortRef| p.pipe == i;
                let linked = [End::Left, End::Right].iter().all(|&end| self.link_of(PortRef { pipe: i, end }).is_some());
                if !linked {
                    changed |= !*gone;
                    *gone = true;
                }
                if *gone && self.links.iter().any(|l| Self::link_ports(l).iter().any(mine)) {
                    for l in &mut self.links {
                        if let DuctLink::Junction { ports } = l {
                            ports.retain(|p| !mine(p));
                        }
                    }
                    self.links.retain(|l| matches!(l, DuctLink::Junction { .. }) || !Self::link_ports(l).iter().any(mine));
                    changed = true;
                }
            }
            if !changed {
                break;
            }
        }
        let used = |v: usize| self.links.iter().any(|l| matches!(l, DuctLink::Volume { volume, .. } if *volume == v)) || self.perforates.iter().any(|f| f.target == super::PerforateTarget::Volume(v));
        let dead_vol: Vec<bool> = (0..self.volumes.len()).map(|v| !used(v)).collect();
        self.compact(&dead, &dead_vol);
    }
}
