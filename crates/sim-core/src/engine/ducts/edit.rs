//! Editing a duct network one element at a time (architecture §40).
//!
//! The network is pipes and volumes joined by links. Between two pipe ends stands a *joint*: a plain one, or an
//! element ([`Joint`]). Tubes are added and removed beside a joint; the element of a joint is changed in place.
//! Every operation works on a copy and keeps it only if the whole network is still valid: all or nothing.

use super::{DuctLink, DuctOwner, DuctPipe, DuctSystem, DuctVolume, End, PortRef, Sense, ValveKind, invalid, reach};
use crate::network::AirFilter;
use crate::preset::PresetError;
use crate::{t, tf};

/// Length of an added tube, m.
pub(super) const TUBE: f64 = 0.1;
/// Volume of an added chamber, m³.
pub(super) const CHAMBER: f64 = 1.0e-3;

/// What stands between two pipe ends.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Joint {
    /// The two pipes joined end to end.
    Plain,
    /// Butterfly throttle.
    Throttle,
    /// Air filter element.
    Filter,
    /// Fixed restriction.
    Restriction,
    /// Volume the two pipes open into.
    Chamber,
}

/// What closes the far end of a branch.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Ending {
    /// Open to the atmosphere (inlet or outlet).
    Mouth,
    /// Closed.
    Plug,
}

fn refused(msg: impl Into<String>) -> PresetError {
    invalid("link", msg)
}

fn other(end: End) -> End {
    if end == End::Left { End::Right } else { End::Left }
}

impl DuctSystem {
    /// Whether the exhaust gas of a cylinder reaches pipe `pipe`.
    pub fn is_exhaust(&self, pipe: usize) -> bool {
        let flow = self.adjacency(false);
        self.links.iter().any(|l| matches!(l, DuctLink::Valves { kind: ValveKind::Exhaust, port, .. } if reach(&flow, port.pipe).contains(&pipe)))
    }

    /// Elements between the nearest intake valves and pipe `pipe`, along the gas.
    pub fn from_intake_valves(&self, pipe: usize) -> usize {
        let flow = self.adjacency(false);
        let mut depth = vec![usize::MAX; flow.len()];
        let mut front: Vec<usize> = self.links.iter().filter_map(|l| if let DuctLink::Valves { kind: ValveKind::Intake, port, .. } = l { Some(port.pipe) } else { None }).collect();
        front.iter().for_each(|&n| depth[n] = 0);
        let mut i = 0;
        while i < front.len() {
            for &m in &flow[front[i]] {
                if depth[m] == usize::MAX {
                    depth[m] = depth[front[i]] + 1;
                    front.push(m);
                }
            }
            i += 1;
        }
        depth[pipe]
    }

    /// Diameter of a pipe end, m.
    pub fn diameter(&self, p: PortRef) -> f64 {
        let q = &self.pipes[p.pipe];
        if p.end == End::Left { q.d_left } else { q.d_right }
    }

    /// Index of the link using pipe end `p`.
    pub fn link_of(&self, p: PortRef) -> Option<usize> {
        self.links.iter().position(|l| Self::link_ports(l).contains(&p))
    }

    /// The joint at pipe end `p`: what it is, and the pipe end on its other side. `None` where pipe end `p` does
    /// not meet exactly one other pipe end (mouth, valves, branching, turbocharger…).
    pub fn joint_at(&self, p: PortRef) -> Option<(Joint, PortRef)> {
        let pick = |a: PortRef, b: PortRef| if a == p { b } else { a };
        match &self.links[self.link_of(p)?] {
            DuctLink::Junction { ports } if ports.len() == 2 => Some((Joint::Plain, pick(ports[0], ports[1]))),
            DuctLink::Throttle { a, b, .. } => Some((Joint::Throttle, pick(*a, *b))),
            DuctLink::Filter { a, b, .. } => Some((Joint::Filter, pick(*a, *b))),
            DuctLink::Orifice { a, b, .. } => Some((Joint::Restriction, pick(*a, *b))),
            DuctLink::Volume { volume, .. } => {
                let ports: Vec<PortRef> = self.links.iter().filter_map(|l| if let DuctLink::Volume { volume: v, port, .. } = l { (v == volume).then_some(*port) } else { None }).collect();
                let holds = self.perforates.iter().any(|f| f.target == super::PerforateTarget::Volume(*volume))
                    || self.links.iter().any(|l| matches!(l, DuctLink::Valve { sense, reference, .. } if *sense == Sense::Volume(*volume) || *reference == Some(Sense::Volume(*volume))));
                (ports.len() == 2 && !holds).then(|| (Joint::Chamber, pick(ports[0], ports[1])))
            }
            _ => None,
        }
    }

    /// Runs `f` on a copy and keeps it only if the network is still valid.
    fn edit<T>(&mut self, cylinders: usize, f: impl FnOnce(&mut Self) -> Result<T, PresetError>) -> Result<T, PresetError> {
        let mut s = self.clone();
        let out = f(&mut s)?;
        s.validate(cylinders)?;
        *self = s;
        Ok(out)
    }

    /// Changes the element of the joint at `p`: adds it (plain joint before), removes it ([`Joint::Plain`]) or
    /// replaces it. A chamber stays upstream of nothing: it simply takes the place of the joint.
    pub fn set_joint(&mut self, p: PortRef, to: Joint, cylinders: usize) -> Result<(), PresetError> {
        self.edit(cylinders, |s| {
            let (from, q) = s.joint_at(p).ok_or_else(|| refused(tf!("'{}' does not meet a single other pipe there: nothing can stand between them", s.pipes[p.pipe].name)))?;
            if from == to {
                return Ok(());
            }
            if matches!(to, Joint::Throttle | Joint::Filter) && s.is_exhaust(p.pipe) {
                return Err(refused(t!("a throttle or an air filter belongs to the intake, not to the exhaust")));
            }
            // Upstream first, as the link was written.
            let (mut a, mut b) = (p, q);
            let li = s.link_of(p).expect("joint");
            if let DuctLink::Throttle { a: x, b: y, .. } | DuctLink::Filter { a: x, b: y, .. } | DuctLink::Orifice { a: x, b: y, .. } = &s.links[li] {
                (a, b) = (*x, *y);
            }
            if let DuctLink::Volume { volume, .. } = s.links[li] {
                s.links.retain(|l| !matches!(l, DuctLink::Volume { volume: v, .. } if *v == volume));
                s.remove_volume(volume);
            } else {
                s.links.remove(li);
            }
            // A throttle and a filter are written from the upstream side, the one farther from the intake valves.
            if matches!(to, Joint::Throttle | Joint::Filter) && s.from_intake_valves(a.pipe) < s.from_intake_valves(b.pipe) {
                (a, b) = (b, a);
            }
            let d = s.diameter(a).min(s.diameter(b));
            match to {
                Joint::Plain => s.links.push(DuctLink::Junction { ports: vec![a, b] }),
                // Proportions of the presets: 8 mm shaft in a 40 mm bore; 5 to 10° closed (Heywood 1988 §7.2.1).
                Joint::Throttle => s.links.push(DuctLink::Throttle { a, b, bore: d, shaft_diameter: 0.2 * d, closed_angle: 8f64.to_radians() }),
                // Panel filter of the presets.
                Joint::Filter => s.links.push(DuctLink::Filter { a, b, filter: AirFilter { area: 0.03, rated_flow: 0.1, rated_dp: 2500.0, linear_share: 0.5, enabled: true } }),
                Joint::Restriction => s.links.push(DuctLink::Orifice { a, b, diameter: 0.7 * d, cd: 0.61 }),
                Joint::Chamber => {
                    let name = s.free_name("chamber");
                    let temperature = s.pipes[a.pipe].initial_temperature;
                    let v = s.volumes.len();
                    s.volumes.push(DuctVolume { name, volume: CHAMBER, initial_temperature: temperature, heat_conductance: 0.0 });
                    s.links.push(DuctLink::Volume { volume: v, port: a, loss: 0.0 });
                    s.links.push(DuctLink::Volume { volume: v, port: b, loss: 0.0 });
                }
            }
            Ok(())
        })
    }

    /// A tube like the one of pipe end `p`, straight, at the diameter of that end.
    pub(super) fn new_tube(&mut self, p: PortRef) -> usize {
        let src = self.pipes[p.pipe].clone();
        let d = self.diameter(p);
        let name = self.free_name("tube");
        // At least four cells: a two-cell pipe is unstable under boost.
        self.pipes.push(DuctPipe { name, length: TUBE, d_left: d, d_right: d, dx: src.dx.min(TUBE / 4.0), head_port: None, ..src });
        self.pipes.len() - 1
    }

    /// Puts a straight tube at pipe end `p`, between it and whatever it met. Returns its index.
    pub fn insert_tube(&mut self, p: PortRef, cylinders: usize) -> Result<usize, PresetError> {
        self.edit(cylinders, |s| {
            let li = s.link_of(p).ok_or_else(|| refused(t!("a pipe end is open")))?;
            if matches!(s.links[li], DuctLink::Valves { .. }) {
                return Err(refused(tf!("nothing goes between the valves and '{}'", s.pipes[p.pipe].name)));
            }
            let n = s.new_tube(p);
            let far = PortRef { pipe: n, end: other(p.end) };
            for q in Self::link_ports_mut(&mut s.links[li]) {
                if *q == p {
                    *q = far;
                }
            }
            s.links.push(DuctLink::Junction { ports: vec![p, PortRef { pipe: n, end: p.end }] });
            Ok(n)
        })
    }

    /// Removes a tube that has a plain joint on one side at least; its neighbour takes its place.
    pub fn remove_tube(&mut self, pipe: usize, cylinders: usize) -> Result<(), PresetError> {
        self.edit(cylinders, |s| {
            let p = &s.pipes[pipe];
            let name = p.name.clone();
            if p.head_port.is_some() {
                return Err(refused(tf!("'{name}' is a port of the cylinder head: it cannot be removed")));
            }
            if s.perforates.iter().any(|f| f.pipe == pipe || f.target == super::PerforateTarget::Pipe(pipe)) {
                return Err(refused(tf!("'{name}' is a silencer: remove it with the silencer tools")));
            }
            s.remove_pipe(pipe)
        })
    }

    /// Changes what closes a pipe end that is a mouth or a plug.
    pub fn set_ending(&mut self, p: PortRef, to: Ending, cylinders: usize) -> Result<(), PresetError> {
        self.edit(cylinders, |s| {
            let li = s.link_of(p).filter(|&i| matches!(s.links[i], DuctLink::Open { .. } | DuctLink::Closed { .. }));
            let li = li.ok_or_else(|| refused(tf!("'{}' has neither an inlet, an outlet nor a plug there", s.pipes[p.pipe].name)))?;
            s.links[li] = s.ending(p, to);
            Ok(())
        })
    }

    pub(super) fn ending(&self, port: PortRef, what: Ending) -> DuctLink {
        match what {
            Ending::Plug => DuctLink::Closed { port },
            Ending::Mouth => {
                let exhaust = self.is_exhaust(port.pipe);
                // Beside another mouth of the same side, so that it is heard from a sensible place.
                let position = self.links.iter().find_map(|l| if let DuctLink::Open { port, position, .. } = l { (self.is_exhaust(port.pipe) == exhaust).then_some(*position) } else { None });
                DuctLink::Open { port, end_correction: true, track: if exhaust { "exhaust" } else { "intake" }.into(), position: position.unwrap_or([if exhaust { -1.0 } else { 0.5 }, 0.0, 0.3]), outside: Default::default() }
            }
        }
    }

    /// Adds a side branch at pipe end `p` (a joint, a branching or a volume): a tube ending in a mouth or a plug.
    pub fn add_branch(&mut self, p: PortRef, what: Ending, cylinders: usize) -> Result<usize, PresetError> {
        self.edit(cylinders, |s| {
            let li = s.link_of(p).ok_or_else(|| refused(t!("a pipe end is open")))?;
            if !matches!(s.links[li], DuctLink::Junction { .. } | DuctLink::Volume { .. }) {
                return Err(refused(t!("a branch can only start from a joint or a volume")));
            }
            let n = s.new_tube(p);
            let start = PortRef { pipe: n, end: End::Left };
            match &mut s.links[li] {
                DuctLink::Junction { ports } => ports.push(start),
                DuctLink::Volume { volume, .. } => {
                    let volume = *volume;
                    s.links.push(DuctLink::Volume { volume, port: start, loss: 0.0 });
                }
                _ => unreachable!("checked above"),
            }
            let end = s.ending(PortRef { pipe: n, end: End::Right }, what);
            s.links.push(end);
            Ok(n)
        })
    }

    /// Moves pipe end `p` to the joint, branching or volume at pipe end `to`.
    pub fn reconnect(&mut self, p: PortRef, to: PortRef, cylinders: usize) -> Result<(), PresetError> {
        self.edit(cylinders, |s| {
            let (from, at) = (s.link_of(p), s.link_of(to));
            let (Some(from), Some(at)) = (from, at) else { return Err(refused(t!("a pipe end is open"))) };
            if from == at {
                return Err(refused(t!("these two ends are already connected")));
            }
            if !matches!(s.links[at], DuctLink::Junction { .. } | DuctLink::Volume { .. }) {
                return Err(refused(t!("a pipe can only be connected to a joint or a volume")));
            }
            match &mut s.links[at] {
                DuctLink::Junction { ports } => ports.push(p),
                DuctLink::Volume { volume, .. } => {
                    let volume = *volume;
                    s.links.push(DuctLink::Volume { volume, port: p, loss: 0.0 });
                }
                _ => unreachable!("checked above"),
            }
            // Leaves what it was connected to.
            match &mut s.links[from] {
                DuctLink::Junction { ports } if ports.len() > 2 => ports.retain(|q| *q != p),
                DuctLink::Volume { .. } | DuctLink::Open { .. } | DuctLink::Closed { .. } => {
                    s.links.remove(from);
                }
                _ => return Err(refused(tf!("disconnecting '{}' would leave the other pipe free", s.pipes[p.pipe].name))),
            }
            Ok(())
        })
    }

    /// Pipes playing the same part as `pipe` for the other cylinders, itself first ([`DuctSystem::ownership`]).
    pub fn siblings(&self, pipe: usize, cylinders: usize) -> Vec<usize> {
        let own = self.ownership(cylinders);
        let mut out = vec![pipe];
        if let DuctOwner::Cylinder { role, .. } = own.pipes[pipe] {
            out.extend((0..self.pipes.len()).filter(|&i| i != pipe && matches!(own.pipes[i], DuctOwner::Cylinder { role: r, .. } if r == role)));
        }
        out
    }

    /// Applies an edit at pipe end `p`, or with `all` at the matching end of every cylinder's pipe. All or none.
    pub fn for_each_cylinder(&mut self, p: PortRef, all: bool, cylinders: usize, f: impl Fn(&mut Self, PortRef) -> Result<(), PresetError>) -> Result<(), PresetError> {
        // Named before anything changes: indices and roles move with the edits.
        let pipes = if all { self.siblings(p.pipe, cylinders) } else { vec![p.pipe] };
        let names: Vec<String> = pipes.iter().map(|&i| self.pipes[i].name.clone()).collect();
        let mut s = self.clone();
        for name in names {
            // A pipe already gone with an earlier edit needs nothing.
            if let Some(pipe) = s.pipes.iter().position(|q| q.name == name) {
                f(&mut s, PortRef { pipe, end: p.end })?;
            }
        }
        *self = s;
        Ok(())
    }
}

impl DuctSystem {
    /// The cylinders each throttle feeds (link, one bit each): those whose intake reaches its downstream side
    /// without crossing another throttle.
    pub fn throttle_service(&self, cylinders: usize) -> Vec<(usize, u64)> {
        let mut open = self.clone();
        open.links.retain(|l| !matches!(l, DuctLink::Throttle { .. }));
        let flow = open.adjacency(false);
        let ports: Vec<Vec<usize>> = (0..cylinders.min(64)).map(|c| self.valve_port(c, ValveKind::Intake).map_or(Vec::new(), |p| reach(&flow, p.pipe))).collect();
        self.links
            .iter()
            .enumerate()
            .filter_map(|(i, l)| {
                let DuctLink::Throttle { b, .. } = l else { return None };
                Some((i, ports.iter().enumerate().filter(|(_, r)| r.contains(&b.pipe)).fold(0, |m, (c, _)| m | 1 << c)))
            })
            .collect()
    }

    /// Every throttle back to a plain joint.
    fn open_throttles(&mut self) {
        for l in &mut self.links {
            if let DuctLink::Throttle { a, b, .. } = *l {
                *l = DuctLink::Junction { ports: vec![a, b] };
            }
        }
    }

    /// The end of the pipe at the other side of `p`.
    fn across(p: PortRef) -> PortRef {
        PortRef { pipe: p.pipe, end: other(p.end) }
    }

    /// Puts a throttle at pipe end `p`, on a tube added there if nothing can stand at it.
    fn throttle_at(&mut self, p: PortRef, cylinders: usize) -> Result<(), PresetError> {
        if !matches!(self.joint_at(p), Some((Joint::Plain, _))) {
            self.insert_tube(p, cylinders)?;
        }
        self.set_joint(p, Joint::Throttle, cylinders)
    }

    /// One throttle for each cylinder, just upstream of its port, in place of those there are.
    pub fn throttle_per_cylinder(&mut self, cylinders: usize) -> Result<(), PresetError> {
        self.edit(cylinders, |s| {
            s.open_throttles();
            let own = s.ownership(cylinders);
            let mine = |pipe: usize, c: usize| matches!(own.pipes[pipe], DuctOwner::Cylinder { cylinder, .. } if cylinder == c);
            let mut places = Vec::new();
            for c in 0..cylinders {
                // Out of the head along the pipes of this cylinder alone.
                let mut at = Self::across(s.valve_port(c, ValveKind::Intake).ok_or_else(|| refused(t!("a pipe end is open")))?);
                while s.pipes[at.pipe].head_port.is_some() {
                    match s.joint_at(at) {
                        Some((Joint::Plain, next)) if mine(next.pipe, c) => at = Self::across(next),
                        _ => break,
                    }
                }
                places.push(s.pipes[at.pipe].name.clone());
                // Kept by name: indices move with the tubes added.
                places.push(if at.end == End::Left { "left".into() } else { "right".into() });
            }
            for place in places.chunks(2) {
                let pipe = s.pipes.iter().position(|p| p.name == place[0]).expect("kept pipe");
                let end = if place[1] == "left" { End::Left } else { End::Right };
                s.throttle_at(PortRef { pipe, end }, cylinders)?;
            }
            Ok(())
        })
    }

    /// One throttle upstream of what the cylinders share (the plenum), in place of those there are. Cylinders
    /// that share separate intakes (one per bank) get one each.
    pub fn single_throttle(&mut self, cylinders: usize) -> Result<(), PresetError> {
        if cylinders == 1 {
            return if self.links.iter().any(|l| matches!(l, DuctLink::Throttle { .. })) { Ok(()) } else { self.throttle_per_cylinder(1) };
        }
        self.edit(cylinders, |s| {
            s.open_throttles();
            let own = s.ownership(cylinders);
            let shared_pipe = |i: usize| own.pipes[i] == DuctOwner::Shared;
            // Pipes by which the gas enters what is shared, by name.
            let mut inlets: Vec<(String, End)> = Vec::new();
            for c in 0..cylinders {
                let mut at = Self::across(s.valve_port(c, ValveKind::Intake).ok_or_else(|| refused(t!("a pipe end is open")))?);
                let none = || refused(t!("the cylinders share no intake where a single throttle could go: connect them to a plenum first"));
                let entry = loop {
                    if shared_pipe(at.pipe) {
                        break vec![at];
                    }
                    let li = s.link_of(at).ok_or_else(none)?;
                    match &s.links[li] {
                        DuctLink::Junction { ports } => {
                            let next = *ports.iter().find(|q| **q != at && ports.len() == 2).or_else(|| ports.iter().find(|q| shared_pipe(q.pipe))).ok_or_else(none)?;
                            at = Self::across(next);
                        }
                        DuctLink::Filter { a, b, .. } => at = Self::across(if *a == at { *b } else { *a }),
                        DuctLink::Volume { volume, .. } => {
                            let others: Vec<PortRef> = s.links.iter().filter_map(|l| if let DuctLink::Volume { volume: v, port, .. } = l { (v == volume && *port != at).then_some(*port) } else { None }).collect();
                            if own.volumes[*volume] == DuctOwner::Shared {
                                // The inlets of the plenum: the pipes that lead to no cylinder.
                                break others.into_iter().filter(|p| shared_pipe(p.pipe)).map(Self::across).collect();
                            }
                            match others.as_slice() {
                                [one] => at = Self::across(*one),
                                _ => return Err(none()),
                            }
                        }
                        _ => return Err(none()),
                    }
                };
                for p in entry {
                    // `p` is the far end of the shared pipe: the throttle goes there.
                    let place = (s.pipes[p.pipe].name.clone(), p.end);
                    if !inlets.contains(&place) {
                        inlets.push(place);
                    }
                }
            }
            for (name, end) in inlets {
                let pipe = s.pipes.iter().position(|p| p.name == name).expect("kept pipe");
                s.throttle_at(PortRef { pipe, end }, cylinders)?;
            }
            Ok(())
        })
    }
}
