//! Duct network of the same engine with another number of cylinders (architecture §37.1).
//!
//! Every new cylinder gets a copy of the ducts that serve one cylinder only ([`DuctSystem::ownership`]); the
//! shared ones (plenum, collector, silencer…) stay and are resized for the cylinders they now serve. The ducts of
//! a single-cylinder engine are first cut into a cylinder part and a shared part, joined by a plenum and a
//! collector.

use crate::{t, tf};
use super::{DuctLink, DuctOwner, DuctPipe, DuctSystem, DuctVolume, End, PerforateTarget, PortRef, Sense, ValveKind, invalid};
use crate::engine::config::CylinderPlacement;
use crate::preset::PresetError;
use std::collections::{BTreeSet, HashMap};

/// Collector volume per cylinder: the four-cylinder presets have 0.15 L for four, m³ **[S]**.
const COLLECTOR_PER_CYLINDER: f64 = 0.15e-3 / 4.0;
/// Plenum volume over the displacement (inline-4 preset; common for naturally aspirated engines) **[S]**.
const PLENUM_RATIO: f64 = 1.5;
/// Length of the pipe added between a throttle and a new plenum, m (inline-4 preset).
const PLENUM_INLET: f64 = 0.06;

/// What the resizing needs to know about the engine.
pub struct Cylinders<'a> {
    /// Present cylinders.
    pub old: &'a [CylinderPlacement],
    /// Wanted cylinders.
    pub new: &'a [CylinderPlacement],
    /// Swept volume of one cylinder, m³.
    pub displacement: f64,
    /// Share of the cycle during which the intake and the exhaust of a cylinder are open.
    pub open_share: [f64; 2],
    /// Two-stroke: a single keeps its tuned pipes and is copied whole.
    pub two_stroke: bool,
}

/// Result of a resizing.
pub struct Resized {
    /// The new network.
    pub ducts: DuctSystem,
    /// New place of the shared pipe ends.
    pub ports: HashMap<(usize, bool), PortRef>,
    /// Flow area factor and cylinder count factor of each new pipe.
    pub scale: Vec<(f64, f64)>,
}

/// Which cylinder each pipe and volume belongs to (`None`: shared).
struct Owners {
    pipes: Vec<Option<usize>>,
    volumes: Vec<Option<usize>>,
}

/// Number of cylinders whose gas passes through an element, and whether it is on the exhaust side.
type Served = (u32, bool);
/// Shared elements the exhaust of a cylinder opens into: volumes (`true`) and pipes, by index.
type Branch = BTreeSet<(bool, usize)>;

fn far(p: PortRef) -> PortRef {
    PortRef { pipe: p.pipe, end: if p.end == End::Left { End::Right } else { End::Left } }
}

/// Key of a pipe end in [`Resized::ports`].
pub fn port_key(p: PortRef) -> (usize, bool) {
    (p.pipe, p.end == End::Right)
}

fn unsupported(what: &str) -> PresetError {
    invalid("engine.cylinders", tf!("the duct network cannot follow the number of cylinders: {what}"))
}

impl DuctSystem {
    pub(crate) fn valve_port(&self, cylinder: usize, kind: ValveKind) -> Option<PortRef> {
        self.links.iter().find_map(|l| match l {
            DuctLink::Valves { cylinder: c, kind: k, port } if *c == cylinder && *k == kind => Some(*port),
            _ => None,
        })
    }

    fn link_at(&self, p: PortRef) -> Option<usize> {
        self.links.iter().position(|l| Self::link_ports(l).contains(&p))
    }

    /// Cuts the ducts of a single cylinder into its own part (intake ports and runner, exhaust port and first pipe)
    /// and the part that several cylinders can share, joined by a volume. Returns the owners and the pipe ends that
    /// moved.
    fn split_single(&mut self, displacement: f64) -> Result<(Owners, Vec<(PortRef, PortRef)>), PresetError> {
        let mut own: BTreeSet<usize> = BTreeSet::new();
        let mut moved = Vec::new();
        for kind in [ValveKind::Intake, ValveKind::Exhaust] {
            let intake = kind == ValveKind::Intake;
            let mut at = far(self.valve_port(0, kind).ok_or_else(|| unsupported(t!("no valve port")))?);
            own.insert(at.pipe);
            let mut li;
            loop {
                li = self.link_at(at).ok_or_else(|| unsupported(t!("a pipe end is open")))?;
                // The exhaust keeps its first pipe outside the head, the intake its pipes up to the first element.
                if !intake && self.pipes[at.pipe].head_port.is_none() {
                    break;
                }
                let DuctLink::Junction { ports } = &self.links[li] else { break };
                let Some(next) = ports.iter().find(|p| **p != at).copied().filter(|_| ports.len() == 2) else { break };
                if self.perforates.iter().any(|f| f.pipe == next.pipe) || !own.insert(next.pipe) {
                    break;
                }
                at = far(next);
            }
            if matches!(self.links[li], DuctLink::Volume { .. }) {
                continue;
            }
            let (volume, base) = if intake { (PLENUM_RATIO * displacement, "plenum") } else { (COLLECTOR_PER_CYLINDER, "collector") };
            let v = self.volumes.len();
            let name = self.free_name(base);
            self.volumes.push(DuctVolume { name, volume, initial_temperature: self.pipes[at.pipe].initial_temperature, heat_conductance: 0.0 });
            // Bell-mouthed runner entry (Idelchik §3), as in the presets.
            self.links.push(DuctLink::Volume { volume: v, port: at, loss: if intake { 0.05 } else { 0.0 } });
            if let DuctLink::Junction { ports } = self.links[li].clone() {
                // Cut at a joint: the other pipes open into the volume.
                self.links.remove(li);
                self.links.extend(ports.into_iter().filter(|p| *p != at).map(|port| DuctLink::Volume { volume: v, port, loss: 0.0 }));
            } else {
                // Cut at an element (throttle, open end): a short shared pipe takes its place.
                let src = &self.pipes[at.pipe];
                let d = if at.end == End::Right { src.d_right } else { src.d_left };
                let stub = DuctPipe {
                    name: self.free_name(if intake { "plenum_inlet" } else { "collector_pipe" }),
                    length: if intake { PLENUM_INLET } else { src.length },
                    d_left: d,
                    d_right: d,
                    head_port: None,
                    ..src.clone()
                };
                let i = self.pipes.len();
                self.pipes.push(stub);
                let end = PortRef { pipe: i, end: End::Left };
                for p in Self::link_ports_mut(&mut self.links[li]) {
                    if *p == at {
                        *p = end;
                    }
                }
                moved.push((at, end));
                self.links.push(DuctLink::Volume { volume: v, port: far(end), loss: 0.0 });
            }
        }
        let pipes: Vec<Option<usize>> = (0..self.pipes.len()).map(|i| own.contains(&i).then_some(0)).collect();
        let mut volumes = vec![None; self.volumes.len()];
        for f in self.perforates.iter().filter(|f| pipes[f.pipe].is_some()) {
            if let PerforateTarget::Volume(v) = f.target {
                volumes[v] = Some(0);
            }
        }
        Ok((Owners { pipes, volumes }, moved))
    }

    /// Cylinders whose gas passes through each pipe and volume, following the network away from the valves.
    fn served(&self, cylinders: usize) -> (Vec<Served>, Vec<Served>) {
        let np = self.pipes.len();
        let total = np + self.volumes.len();
        let mut adj: Vec<BTreeSet<usize>> = vec![BTreeSet::new(); total];
        let mut join = |a: usize, b: usize| {
            if a != b {
                adj[a].insert(b);
                adj[b].insert(a);
            }
        };
        for l in &self.links {
            if let DuctLink::Volume { volume, port, .. } = l {
                join(np + volume, port.pipe);
            } else {
                let p = Self::link_ports(l);
                for (k, a) in p.iter().enumerate() {
                    p[k + 1..].iter().for_each(|b| join(a.pipe, b.pipe));
                }
            }
        }
        for f in &self.perforates {
            join(f.pipe, match f.target { PerforateTarget::Volume(v) => np + v, PerforateTarget::Pipe(q) => q });
        }
        let mut out: Vec<(u32, bool)> = vec![(0, false); total];
        for kind in [ValveKind::Intake, ValveKind::Exhaust] {
            let mut depth = vec![usize::MAX; total];
            let mut set = vec![0u32; total];
            let mut front: Vec<usize> = Vec::new();
            for c in 0..cylinders {
                if let Some(p) = self.valve_port(c, kind) {
                    set[p.pipe] |= 1 << c;
                    depth[p.pipe] = 0;
                    front.push(p.pipe);
                }
            }
            let mut d = 0;
            while !front.is_empty() {
                let mut next = Vec::new();
                for &n in &front {
                    for &m in &adj[n] {
                        if depth[m] == usize::MAX {
                            depth[m] = d + 1;
                            next.push(m);
                        }
                        if depth[m] == d + 1 {
                            set[m] |= set[n];
                        }
                    }
                }
                front = next;
                d += 1;
            }
            for (o, s) in out.iter_mut().zip(&set) {
                if s.count_ones() > o.0 {
                    *o = (s.count_ones(), kind == ValveKind::Exhaust);
                }
            }
        }
        let vols = out.split_off(np);
        (out, vols)
    }

    /// Cylinder each new cylinder copies its ducts from. Cylinders that share an exhaust branch are kept evenly
    /// spaced in the firing order (1-4 and 2-3 of an inline-4, 1-2-3 and 4-5-6 of an inline-6), bank by bank.
    fn templates(&self, own: &Owners, c: &Cylinders) -> Vec<usize> {
        // Shared elements the exhaust of a cylinder opens into.
        let branch = |cyl: usize| -> Branch {
            let mine = |p: &PortRef| own.pipes[p.pipe] == Some(cyl);
            self.links
                .iter()
                .filter(|l| Self::link_ports(l).iter().any(mine))
                .flat_map(|l| match l {
                    DuctLink::Volume { volume, .. } if own.volumes[*volume].is_none() => vec![(true, *volume)],
                    _ => Self::link_ports(l).iter().filter(|p| own.pipes[p.pipe].is_none()).map(|p| (false, p.pipe)).collect(),
                })
                .collect()
        };
        let by_firing = |of: &[CylinderPlacement], pick: &dyn Fn(usize) -> bool| {
            let mut v: Vec<usize> = (0..of.len()).filter(|&i| pick(i)).collect();
            v.sort_by(|a, b| of[*a].firing_angle.total_cmp(&of[*b].firing_angle));
            v
        };
        let mut out = vec![0; c.new.len()];
        for bank in 0..2 {
            let mine = by_firing(c.new, &|i| c.new[i].bank == bank);
            let same_bank = c.old.iter().any(|o| o.bank == 1) && c.new.iter().any(|n| n.bank == 1);
            let from = by_firing(c.old, &|i| !same_bank || c.old[i].bank == bank);
            let mut groups: Vec<(Branch, Vec<usize>)> = Vec::new();
            for cyl in from {
                let b = branch(cyl);
                match groups.iter_mut().find(|g| g.0 == b) {
                    Some(g) => g.1.push(cyl),
                    None => groups.push((b, vec![cyl])),
                }
            }
            for (k, &cyl) in mine.iter().enumerate() {
                let g = &groups[k % groups.len()].1;
                out[cyl] = if g.contains(&cyl) { cyl } else { g[(k / groups.len()) % g.len()] };
            }
        }
        out
    }

    /// The network for the cylinders `c.new` in place of `c.old`.
    pub fn with_cylinders(&self, c: &Cylinders) -> Result<Resized, PresetError> {
        let (n_old, n_new) = (c.old.len(), c.new.len());
        let mut base = self.clone();
        let mut moved = Vec::new();
        let own = if n_old > 1 {
            let o = base.ownership(n_old);
            let of = |v: Vec<DuctOwner>| v.into_iter().map(|o| if let DuctOwner::Cylinder { cylinder, .. } = o { Some(cylinder) } else { None }).collect();
            Owners { pipes: of(o.pipes), volumes: of(o.volumes) }
        } else if c.two_stroke {
            Owners { pipes: vec![Some(0); base.pipes.len()], volumes: vec![Some(0); base.volumes.len()] }
        } else {
            let (o, m) = base.split_single(c.displacement)?;
            moved = m;
            o
        };
        let template = base.templates(&own, c);
        let copies = |t: usize| (0..n_new).filter(|&k| template[k] == t).collect::<Vec<_>>();

        // --- Pipes and volumes ---
        let mut taken: BTreeSet<String> = BTreeSet::new();
        let all: Vec<&str> = base.pipes.iter().map(|p| p.name.as_str()).chain(base.volumes.iter().map(|v| v.name.as_str())).collect();
        for (n, o) in all.iter().zip(own.pipes.iter().chain(&own.volumes)) {
            if o.is_none() {
                taken.insert(n.to_string());
            }
        }
        // `runner3` of cylinder 3 becomes `runner7`; a name without the cylinder number gets it appended.
        let mut rename = |name: &str, from: usize, to: usize| {
            let stem = name.trim_end_matches(|x: char| x.is_ascii_digit());
            let numbered = !stem.is_empty() && name[stem.len()..] == (from + 1).to_string();
            let family = n_old == 1 && all.iter().filter(|o| o.trim_end_matches(|x: char| x.is_ascii_digit()) == stem).count() > 1;
            let digit = name.ends_with(|x: char| x.is_ascii_digit());
            let mut new = match (numbered && !family, n_new == 1) {
                (true, _) => format!("{stem}{}", to + 1),
                (false, true) => name.to_string(),
                (false, false) => format!("{name}{}{}", if digit { "_" } else { "" }, to + 1),
            };
            while !taken.insert(new.clone()) {
                new.push('b');
            }
            new
        };
        let mut out = DuctSystem { turbos: base.turbos.clone(), ..DuctSystem::default() };
        let mut pipe_at: HashMap<(usize, usize), usize> = HashMap::new();
        let mut vol_at: HashMap<(usize, usize), usize> = HashMap::new();
        // Shared elements are registered for every cylinder.
        for (i, p) in base.pipes.iter().enumerate() {
            let Some(t) = own.pipes[i] else {
                pipe_at.extend((0..n_new).map(|k| ((i, k), out.pipes.len())));
                out.pipes.push(p.clone());
                continue;
            };
            for k in copies(t) {
                pipe_at.insert((i, k), out.pipes.len());
                out.pipes.push(DuctPipe { name: rename(&p.name, t, k), cylinder: k, ..p.clone() });
            }
        }
        for (i, v) in base.volumes.iter().enumerate() {
            let Some(t) = own.volumes[i] else {
                vol_at.extend((0..n_new).map(|k| ((i, k), out.volumes.len())));
                out.volumes.push(v.clone());
                continue;
            };
            for k in copies(t) {
                vol_at.insert((i, k), out.volumes.len());
                out.volumes.push(DuctVolume { name: rename(&v.name, t, k), ..v.clone() });
            }
        }
        let port = |p: PortRef, k: usize| pipe_at.get(&(p.pipe, k)).map(|&pipe| PortRef { pipe, end: p.end });

        // --- Links ---
        let refs = |s: &DuctSystem, v: usize| {
            s.links.iter().filter(|l| matches!(l, DuctLink::Volume { volume, .. } if *volume == v)).count() + s.perforates.iter().filter(|f| f.target == PerforateTarget::Volume(v)).count()
        };
        // Copies of a link: for the new cylinders of the only owner of its pipes, or once when it is shared.
        for l in &base.links {
            let ports = Self::link_ports(l);
            let mut owners: BTreeSet<Option<usize>> = ports.iter().map(|p| own.pipes[p.pipe]).collect();
            if let DuctLink::Volume { volume, .. } = l {
                // A copied pipe opens into its own volume or into the shared one.
                if own.volumes[*volume].is_some() {
                    owners.insert(own.volumes[*volume]);
                }
            }
            let cyls: Vec<usize> = owners.iter().flatten().copied().collect();
            if let DuctLink::Junction { ports } = l {
                if cyls.len() > 1 || (cyls.len() == 1 && owners.contains(&None)) {
                    // Cylinders meeting at a joint: one joint for all of them.
                    let mut all: Vec<PortRef> = Vec::new();
                    for p in ports {
                        match own.pipes[p.pipe] {
                            None => all.extend(port(*p, 0)),
                            Some(t) => all.extend(copies(t).into_iter().filter_map(|k| port(*p, k))),
                        }
                    }
                    out.links.push(DuctLink::Junction { ports: all });
                    continue;
                }
            }
            let to: Vec<usize> = match cyls.as_slice() {
                [] => vec![0],
                [t] => copies(*t),
                _ => return Err(unsupported(t!("two cylinders are joined by a single element"))),
            };
            let shared_end = owners.contains(&None) && !matches!(l, DuctLink::Volume { port, .. } if own.pipes[port.pipe].is_some());
            if !cyls.is_empty() && shared_end && to.len() > 1 {
                return Err(unsupported(t!("a shared pipe is fed by one cylinder through an element that has two ends")));
            }
            for k in to {
                let mut n = l.clone();
                for p in Self::link_ports_mut(&mut n) {
                    *p = port(*p, k).ok_or_else(|| unsupported(t!("a pipe is missing")))?;
                }
                match &mut n {
                    DuctLink::Valves { cylinder, .. } => *cylinder = k,
                    DuctLink::Volume { volume, .. } => *volume = *vol_at.get(&(*volume, k)).ok_or_else(|| unsupported(t!("a volume is missing")))?,
                    DuctLink::Open { position, .. } => {
                        if let [t] = cyls.as_slice() {
                            position[0] += c.new[k].axial - c.old[*t].axial;
                        }
                    }
                    DuctLink::Valve { sense, reference, .. } => {
                        for s in std::iter::once(sense).chain(reference.as_mut()) {
                            let first = |f: &dyn Fn(usize) -> Option<Sense>| f(k).or_else(|| (0..n_new).find_map(f));
                            *s = match *s {
                                Sense::Port(p) => first(&|k| port(p, k).map(Sense::Port)),
                                Sense::Volume(v) => first(&|k| vol_at.get(&(v, k)).map(|&v| Sense::Volume(v))),
                            }
                            .ok_or_else(|| unsupported(t!("a valve reads the pressure of a removed duct")))?;
                        }
                    }
                    DuctLink::Compressor { .. } | DuctLink::Turbine { .. } if k > 0 && !cyls.is_empty() => return Err(unsupported(t!("each cylinder has its own turbocharger"))),
                    _ => {}
                }
                out.links.push(n);
            }
        }
        for f in &base.perforates {
            for k in own.pipes[f.pipe].map_or(vec![0], copies) {
                let missing = || unsupported(t!("a silencer is shared in an unexpected way"));
                out.perforates.push(super::DuctPerforate {
                    pipe: *pipe_at.get(&(f.pipe, k)).ok_or_else(missing)?,
                    target: match f.target {
                        PerforateTarget::Volume(v) => PerforateTarget::Volume(*vol_at.get(&(v, k)).ok_or_else(missing)?),
                        PerforateTarget::Pipe(q) => PerforateTarget::Pipe(*pipe_at.get(&(q, k)).ok_or_else(missing)?),
                    },
                    ..f.clone()
                });
            }
        }

        // --- Branches that no longer lead to any cylinder ---
        let before: Vec<usize> = (0..base.volumes.len()).filter(|&v| own.volumes[v].is_none()).map(|v| refs(&base, v)).collect();
        let shared_vols: Vec<usize> = (0..base.volumes.len()).filter(|&v| own.volumes[v].is_none()).map(|v| vol_at[&(v, 0)]).collect();
        let mut dead_pipe = vec![false; out.pipes.len()];
        let mut dead_vol = vec![false; out.volumes.len()];
        loop {
            let mut changed = false;
            for (&v, &n0) in shared_vols.iter().zip(&before) {
                let n = refs(&out, v);
                if !dead_vol[v] && n < n0 && n <= 1 {
                    dead_vol[v] = true;
                    out.links.retain(|l| !matches!(l, DuctLink::Volume { volume, .. } if *volume == v));
                    changed = true;
                }
            }
            out.links.retain(|l| !matches!(l, DuctLink::Junction { ports } if ports.len() < 2));
            for (i, dead) in dead_pipe.iter_mut().enumerate() {
                let ends = [End::Left, End::Right].map(|end| out.link_at(PortRef { pipe: i, end }).is_some());
                if *dead || ends == [true, true] {
                    continue;
                }
                *dead = true;
                changed = true;
                let mine = |p: &PortRef| p.pipe == i;
                out.perforates.retain(|f| f.pipe != i);
                for l in &mut out.links {
                    if let DuctLink::Junction { ports } = l {
                        ports.retain(|p| !mine(p));
                    }
                }
                if out.links.iter().any(|l| matches!(l, DuctLink::Compressor { .. } | DuctLink::Turbine { .. }) && Self::link_ports(l).iter().any(mine)) {
                    return Err(unsupported(t!("a turbocharger would lose its cylinders")));
                }
                out.links.retain(|l| !Self::link_ports(l).iter().any(mine));
            }
            if !changed {
                break;
            }
        }
        let gone = |s: &Sense| match s {
            Sense::Port(p) => dead_pipe[p.pipe],
            Sense::Volume(v) => dead_vol[*v],
        };
        if out.links.iter().any(|l| matches!(l, DuctLink::Valve { sense, reference, .. } if gone(sense) || reference.as_ref().is_some_and(gone))) {
            return Err(unsupported(t!("a valve reads the pressure of a removed duct")));
        }
        let kept = out.compact(&dead_pipe, &dead_vol);
        out.validate(n_new)?;

        // --- Shared elements resized for the cylinders they serve ---
        let (op, ov) = base.served(n_old);
        let (np, nv) = out.served(n_new);
        let overlap = |n: u32, exhaust: bool| (n as f64 * c.open_share[exhaust as usize]).max(1.0);
        // (area factor, cylinder factor)
        let factor = |old: (u32, bool), new: (u32, bool)| if old.0 == 0 || new.0 == 0 { (1.0, 1.0) } else { (overlap(new.0, new.1) / overlap(old.0, old.1), new.0 as f64 / old.0 as f64) };
        let mut scale = vec![(1.0, 1.0); out.pipes.len()];
        let mut ports = HashMap::new();
        for i in (0..base.pipes.len()).filter(|&i| own.pipes[i].is_none()) {
            let Some(j) = kept.0[pipe_at[&(i, 0)]] else { continue };
            scale[j] = factor(op[i], np[j]);
            out.pipes[j].d_left *= scale[j].0.sqrt();
            out.pipes[j].d_right *= scale[j].0.sqrt();
            for end in [End::Left, End::Right] {
                ports.insert(port_key(PortRef { pipe: i, end }), PortRef { pipe: j, end });
            }
        }
        for (from, to) in moved {
            if let Some(p) = ports.get(&port_key(to)).copied() {
                ports.insert(port_key(from), p);
            }
        }
        let shells: BTreeSet<usize> = out.perforates.iter().filter_map(|f| if let PerforateTarget::Volume(v) = f.target { Some(v) } else { None }).collect();
        for i in (0..base.volumes.len()).filter(|&i| own.volumes[i].is_none()) {
            let Some(j) = kept.1[vol_at[&(i, 0)]] else { continue };
            let (area, count) = factor(ov[i], nv[j]);
            // A silencer keeps its proportions, a buffer volume its ratio to the displacement.
            out.volumes[j].volume *= if shells.contains(&j) { area } else { count };
            out.volumes[j].heat_conductance *= count;
        }
        let DuctSystem { links, turbos, .. } = &mut out;
        for l in links {
            match l {
                DuctLink::Throttle { a, bore, shaft_diameter, .. } => {
                    let k = scale[a.pipe].0.sqrt();
                    *bore *= k;
                    *shaft_diameter *= k;
                }
                DuctLink::Orifice { a, diameter, .. } | DuctLink::Valve { a, diameter, .. } => *diameter *= scale[a.pipe].0.sqrt(),
                DuctLink::Filter { a, filter, .. } => {
                    filter.area *= scale[a.pipe].1;
                    filter.rated_flow *= scale[a.pipe].1;
                }
                DuctLink::Turbine { a, turbo, .. } => {
                    super::turbo::scale_turbo(&mut turbos[*turbo], scale[a.pipe].1);
                }
                _ => {}
            }
        }
        Ok(Resized { ducts: out, ports, scale })
    }

    /// Removes the marked elements, already without links, and renumbers the others. Returns their new places.
    pub(super) fn compact(&mut self, dead_pipe: &[bool], dead_vol: &[bool]) -> (Vec<Option<usize>>, Vec<Option<usize>>) {
        let places = |dead: &[bool]| {
            let mut n = 0;
            dead.iter().map(|d| if *d { None } else { n += 1; Some(n - 1) }).collect::<Vec<Option<usize>>>()
        };
        let (pp, vp) = (places(dead_pipe), places(dead_vol));
        let mut k = 0;
        self.pipes.retain(|_| { k += 1; !dead_pipe[k - 1] });
        k = 0;
        self.volumes.retain(|_| { k += 1; !dead_vol[k - 1] });
        let pipe = |i: &mut usize| *i = pp[*i].expect("live pipe");
        let vol = |i: &mut usize| *i = vp[*i].expect("live volume");
        for l in &mut self.links {
            Self::link_ports_mut(l).into_iter().for_each(|p| pipe(&mut p.pipe));
            match l {
                DuctLink::Volume { volume, .. } => vol(volume),
                DuctLink::Valve { sense, reference, .. } => {
                    for s in std::iter::once(sense).chain(reference.as_mut()) {
                        match s {
                            Sense::Port(p) => pipe(&mut p.pipe),
                            Sense::Volume(v) => vol(v),
                        }
                    }
                }
                _ => {}
            }
        }
        for f in &mut self.perforates {
            pipe(&mut f.pipe);
            match &mut f.target {
                PerforateTarget::Volume(v) => vol(v),
                PerforateTarget::Pipe(q) => pipe(q),
            }
        }
        (pp, vp)
    }

    /// Puts a carburettor body (two 50 mm cones around a venturi) just upstream of the throttle of link
    /// `throttle`, `ratio` times its bore. Returns the ends (venturi throat, inlet, downstream of the plate).
    pub fn insert_venturi(&mut self, throttle: usize, ratio: f64, cylinders: usize) -> Result<[PortRef; 3], PresetError> {
        let Some(&DuctLink::Throttle { a, b, .. }) = self.links.get(throttle) else {
            return Err(invalid("fuel_system.type", crate::t!("a carburettor needs a throttle")));
        };
        let src = self.pipes[a.pipe].clone();
        let d = if a.end == End::Right { src.d_right } else { src.d_left };
        let n = self.pipes.len();
        for (base, l, r) in [(VENTURI_IN, d, ratio * d), (VENTURI_OUT, ratio * d, d)] {
            let name = self.free_name(base);
            self.pipes.push(DuctPipe { name, length: 0.05, d_left: l, d_right: r, dx: 0.0125, head_port: None, ..src.clone() });
        }
        let at = |k: usize, end: End| PortRef { pipe: n + k, end };
        if let DuctLink::Throttle { a, .. } = &mut self.links[throttle] {
            *a = at(1, End::Right);
        }
        self.links.push(DuctLink::Junction { ports: vec![a, at(0, End::Left)] });
        self.links.push(DuctLink::Junction { ports: vec![at(0, End::Right), at(1, End::Left)] });
        self.validate(cylinders)?;
        Ok([at(0, End::Right), at(0, End::Left), b])
    }

    /// The venturi already standing just ahead of the throttle `throttle`, as [`DuctSystem::insert_venturi`]
    /// returns it: a converging pipe joined to a diverging one that ends at the throttle.
    pub fn venturi_ahead(&self, throttle: usize) -> Option<[PortRef; 3]> {
        let &DuctLink::Throttle { a, b, .. } = self.links.get(throttle)? else { return None };
        let out = self.pipes.get(a.pipe)?;
        if a.end != End::Right || out.d_left >= out.d_right {
            return None;
        }
        let ends = Self::link_ports(&self.links[self.link_at(PortRef { pipe: a.pipe, end: End::Left })?]);
        let &[x, y] = ends.as_slice() else { return None };
        let throat = if x.pipe == a.pipe { y } else { x };
        let inlet = self.pipes.get(throat.pipe)?;
        let fits = throat.end == End::Right && inlet.d_right < inlet.d_left && (inlet.d_right - out.d_left).abs() < 1e-6;
        fits.then_some([throat, PortRef { pipe: throat.pipe, end: End::Left }, b])
    }

    /// Removes the venturis whose throats are the pipe ends `throats`: the bodies added by
    /// [`DuctSystem::insert_venturi`] go away, those of a preset become straight tubes.
    pub fn remove_venturis(&mut self, throats: &[PortRef]) -> Result<(), PresetError> {
        // Named before anything goes: indices move with the pipes removed.
        let mut added = Vec::new();
        for &throat in throats {
            let ends = self.link_at(throat).map(|l| Self::link_ports(&self.links[l])).unwrap_or_default();
            if self.pipes[throat.pipe].name.starts_with(VENTURI_IN) {
                added.extend(ends.iter().filter(|p| p.pipe != throat.pipe).map(|p| self.pipes[p.pipe].name.clone()));
                added.push(self.pipes[throat.pipe].name.clone());
            } else {
                for p in ends {
                    let q = &mut self.pipes[p.pipe];
                    if p.end == End::Right { q.d_right = q.d_left } else { q.d_left = q.d_right }
                }
            }
        }
        for name in added {
            if let Some(i) = self.pipes.iter().position(|p| p.name == name) {
                self.remove_pipe(i)?;
            }
        }
        Ok(())
    }

    /// Puts a throttle at the joint of the intake farthest from the valves (one per cylinder if the joints are).
    pub fn insert_throttle(&mut self, cylinders: usize) -> Result<(), PresetError> {
        if self.links.iter().any(|l| matches!(l, DuctLink::Throttle { .. })) {
            return Ok(());
        }
        // Joints met from each intake port, with the side the gas leaves by.
        let mut best: Vec<(usize, usize, PortRef)> = Vec::new();
        for c in 0..cylinders {
            let mut at = self.valve_port(c, ValveKind::Intake).map(far);
            let mut seen = BTreeSet::new();
            let mut last = None;
            let mut depth = 0;
            while let Some(p) = at.filter(|p| seen.insert(p.pipe)) {
                depth += 1;
                let Some(li) = self.link_at(p) else { break };
                at = match &self.links[li] {
                    DuctLink::Junction { ports } if ports.len() == 2 => {
                        let up = ports.iter().find(|q| **q != p).copied();
                        if self.pipes[p.pipe].head_port.is_none() {
                            last = Some((depth, li, p));
                        }
                        up.map(far)
                    }
                    DuctLink::Volume { volume, .. } => {
                        // On through the volume by its only pipe that leads no further towards a cylinder.
                        let v = *volume;
                        let mut on = self.links.iter().filter_map(|l| match l {
                            DuctLink::Volume { volume: w, port, .. } if *w == v && *port != p && !matches!(self.link_at(far(*port)).map(|i| &self.links[i]), Some(DuctLink::Valves { .. })) => Some(*port),
                            _ => None,
                        });
                        on.next().map(far)
                    }
                    DuctLink::Filter { a, b, .. } => Some(far(if *a == p { *b } else { *a })),
                    _ => None,
                };
            }
            best.extend(last.filter(|l| !best.iter().any(|b| b.1 == l.1)));
        }
        if best.is_empty() {
            return Err(invalid("mixture.fuel", crate::t!("the intake has no joint where a throttle could go")));
        }
        for (_, li, down) in best {
            let DuctLink::Junction { ports } = &self.links[li] else { continue };
            let up = *ports.iter().find(|p| **p != down).expect("two ends");
            let d = |p: PortRef| if p.end == End::Right { self.pipes[p.pipe].d_right } else { self.pipes[p.pipe].d_left };
            let bore = d(up).min(d(down));
            // Proportions of the presets: 8 mm shaft in a 40 mm bore; 5 to 10° closed (Heywood 1988 §7.2.1).
            self.links[li] = DuctLink::Throttle { a: up, b: down, bore, shaft_diameter: 0.2 * bore, closed_angle: 8f64.to_radians() };
        }
        self.validate(cylinders)
    }
}

pub(super) const VENTURI_IN: &str = "carburettor_in";
pub(super) const VENTURI_OUT: &str = "carburettor_out";
