//! A duct network being drawn (architecture §40.8): the nodes and wires of the editor.
//!
//! A [`DuctSystem`] whose links may have free sockets ([`FREE`]). Unlike the network of an engine it may be incomplete:
//! nothing is refused because something else is still missing, [`DuctDraft::problems`] says what is. A network that was
//! not edited comes back exactly as it was.
//!
//! Nodes are named by keys that outlive the edits: `p:<pipe>`, `v:<volume>`, `e:<tag>` for what stands between pipes,
//! `c:<cylinder>`, `i:<cylinder>` for its injector. A carburettor is one node: its throttle with the two cones of its
//! venturi. Two pipes joined end to end are a wire, unless their joint has a tag of its own.

use std::collections::BTreeMap;

use super::edit::Ending;
use super::{DuctLink, DuctOwner, DuctPerforate, DuctPipe, DuctSystem, DuctVolume, End, PerforateTarget, PortRef, SILENCER_CORE, Sense, ValveKind, reach};
use crate::engine::config::EngineConfig;
use crate::fuel::FuelSystemKind;
use crate::network::{AirFilter, Turbocharger};
use crate::{t, tf};

/// Pipe index of a free socket.
pub const FREE: usize = u32::MAX as usize;
const NOWHERE: PortRef = PortRef { pipe: FREE, end: End::Left };

/// Where the nodes are drawn, by key.
pub type Places = BTreeMap<String, [f32; 2]>;

/// A network that may be incomplete.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct DuctDraft {
    net: DuctSystem,
    /// Name of each link that is a node; empty for the others (wires, volumes, valves).
    tags: Vec<String>,
    /// Pipes added and not yet on a side: they take the material and the heat law of the side they are wired to.
    #[serde(default)]
    fresh: Vec<String>,
    /// Carburettors: names of the inlet cone and of the cone between the venturi and the throttle.
    #[serde(default)]
    bodies: Vec<[String; 2]>,
    /// Port injectors.
    #[serde(default)]
    injectors: Vec<Nozzle>,
    /// The engine has fuel from injectors or carburettors: it cannot be left without.
    #[serde(default)]
    fuelled: bool,
}

/// "Cylinder" of the single injector that feeds them all.
pub const ALL_CYLINDERS: usize = usize::MAX;

/// The port injector of a cylinder, or the single one of them all.
#[derive(Debug, Clone, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
struct Nozzle {
    cylinder: usize,
    /// Pipe it sprays into, empty while it is on none.
    pipe: String,
}

/// A node, by its place in the network.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum NodeRef {
    /// Pipe, silencer included.
    Pipe(usize),
    /// Volume.
    Volume(usize),
    /// What stands between pipes, or at the end of one.
    Link(usize),
    /// Cylinder with its valves: intake on its left, exhaust on its right.
    Cylinder(usize),
    /// Port injector of a cylinder.
    Injector(usize),
}

/// Where a wire is plugged. Volumes, junctions, mouths and plugs have one socket, whatever the side.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Socket {
    /// Key of the node.
    pub node: String,
    /// Side: left is upstream for the elements.
    pub side: End,
}

/// A connection. `a` is a pipe end, or an injector on the pipe `b`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Wire {
    /// Pipe end.
    pub a: Socket,
    /// What it meets.
    pub b: Socket,
}

impl Wire {
    /// Whether it is an injector on its pipe, not a way of the gas.
    pub fn is_spray(&self) -> bool {
        self.a.node.starts_with("i:")
    }
}

/// What is wrong with a network, and where.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Problem {
    /// Key of the node, empty when it is not one node.
    pub node: String,
    /// What to do.
    pub text: String,
}

/// Kinds of nodes that can be added.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[allow(missing_docs)]
pub enum Part {
    Tube,
    Chamber,
    Junction,
    Restriction,
    Mouth,
    Plug,
    Throttle,
    Filter,
    Compressor,
    BlowOff,
    Silencer,
    Turbine,
    Wastegate,
    Carburettor,
    Injector,
    /// One injector on a common tube, for all the cylinders.
    SingleInjector,
}

impl Part {
    /// All of them, those of both sides first, then intake, exhaust and fuel.
    pub const ALL: [Part; 16] = [
        Part::Tube, Part::Chamber, Part::Junction, Part::Restriction, Part::Mouth, Part::Plug, //
        Part::Throttle, Part::Filter, Part::Compressor, Part::BlowOff, //
        Part::Silencer, Part::Turbine, Part::Wastegate, //
        Part::Carburettor, Part::Injector, Part::SingleInjector,
    ];

    /// The side it belongs to, if one only.
    pub fn side(self) -> Option<ValveKind> {
        match self {
            Part::Throttle | Part::Filter | Part::Compressor | Part::BlowOff | Part::Carburettor | Part::Injector | Part::SingleInjector => Some(ValveKind::Intake),
            Part::Silencer | Part::Turbine | Part::Wastegate => Some(ValveKind::Exhaust),
            _ => None,
        }
    }

    /// Whether gas goes through it from one socket to another.
    pub fn is_through(self) -> bool {
        !matches!(self, Part::Mouth | Part::Plug | Part::Injector | Part::SingleInjector)
    }
}

/// What the engine brings to an edit.
#[derive(Debug, Clone)]
pub struct Kit {
    /// Cylinders of the engine.
    pub cylinders: usize,
    /// Pipes of the carburettors that are not drawn as one node: they stay as they are.
    pub kept: Vec<String>,
    /// Why the engine takes neither carburettors nor port injectors.
    pub fuel: Option<&'static str>,
    /// Turbocharger, wastegate and blow-off valve sized for the engine, or why it takes none.
    pub turbo: Result<(Turbocharger, DuctLink, DuctLink), String>,
}

/// Where a wire ends, once room was made for it.
#[derive(Clone, Copy)]
enum Spot {
    Pipe(PortRef),
    Slot(usize, usize),
    Volume(usize),
    Junction(usize),
}

fn other(end: End) -> End {
    if end == End::Left { End::Right } else { End::Left }
}

fn live(p: &PortRef) -> bool {
    p.pipe != FREE
}

impl DuctDraft {
    /// The nodes and wires of a network. A plain joint of two pipes is a node if it has a place.
    pub fn from_ducts(net: &DuctSystem, places: &Places) -> Self {
        let tags = (0..net.links.len())
            .map(|i| match &net.links[i] {
                DuctLink::Valves { .. } | DuctLink::Volume { .. } => String::new(),
                DuctLink::Junction { ports } if ports.len() == 2 && !places.contains_key(&format!("e:{}", Self::lasting_tag(net, i))) => String::new(),
                _ => Self::lasting_tag(net, i),
            })
            .collect();
        DuctDraft { net: net.clone(), tags, fresh: Vec::new(), bodies: Vec::new(), injectors: Vec::new(), fuelled: false }
    }

    /// The nodes and wires of the ducts of an engine, its carburettors and port injectors among them.
    pub fn of_engine(cfg: &EngineConfig) -> Option<Self> {
        let net = cfg.ducts.as_ref()?;
        let mut d = Self::from_ducts(net, &cfg.duct_places);
        match &cfg.fuel_system.kind {
            FuelSystemKind::Carburettor(list) => {
                d.fuelled = true;
                let across = |p: PortRef| net.joined(p).map(|q| q.pipe);
                d.bodies = list.iter().filter_map(|k| Some([net.pipes[k.venturi.pipe].name.clone(), net.pipes[across(k.venturi)?].name.clone()])).collect();
                // Only those built as usual are one node.
                let whole: Vec<bool> = (0..d.bodies.len()).map(|b| d.throttle_of(b).is_some()).collect();
                let mut k = 0;
                d.bodies.retain(|_| {
                    k += 1;
                    whole[k - 1]
                });
            }
            FuelSystemKind::PortInjection => {
                d.fuelled = true;
                d.injectors = (0..cfg.cylinders.len())
                    .filter_map(|c| Some(Nozzle { cylinder: c, pipe: net.pipes[cfg.fuel_system.injector_port(net, c)?.pipe].name.clone() }))
                    .collect();
                // All on one tube that leads to them all: one injector.
                let n = cfg.cylinders.len();
                if n > 1
                    && let Some(first) = d.injectors.first().map(|i| i.pipe.clone())
                    && d.injectors.len() == n
                    && d.injectors.iter().all(|i| i.pipe == first)
                    && (0..n).all(|c| net.feeds(&first, c, n))
                {
                    d.injectors = vec![Nozzle { cylinder: ALL_CYLINDERS, pipe: first }];
                }
            }
            _ => {}
        }
        Some(d)
    }

    fn pipe(&self, name: &str) -> Option<usize> {
        self.net.pipes.iter().position(|p| p.name == name)
    }

    /// The throttle of a carburettor, if its parts are where they belong.
    fn throttle_of(&self, body: usize) -> Option<usize> {
        let [inlet, outlet] = &self.bodies[body];
        let (inlet, outlet) = (self.pipe(inlet)?, self.pipe(outlet)?);
        let throat = [PortRef { pipe: inlet, end: End::Right }, PortRef { pipe: outlet, end: End::Left }];
        let joined = self.net.links.iter().any(|l| matches!(l, DuctLink::Junction { ports } if ports.len() == 2 && throat.iter().all(|p| ports.contains(p))));
        self.net.links.iter().position(|l| matches!(l, DuctLink::Throttle { a, .. } if *a == PortRef { pipe: outlet, end: End::Right })).filter(|_| joined)
    }

    /// The two cones of the carburettor whose throttle is link `link`.
    pub fn carburettor(&self, link: usize) -> Option<[usize; 2]> {
        let b = (0..self.bodies.len()).find(|&b| self.throttle_of(b) == Some(link))?;
        Some([self.pipe(&self.bodies[b][0])?, self.pipe(&self.bodies[b][1])?])
    }

    /// The throttle a pipe is part of, as a cone of its carburettor.
    fn cone_of(&self, pipe: usize) -> Option<usize> {
        let name = &self.net.pipes[pipe].name;
        self.throttle_of(self.bodies.iter().position(|b| b.contains(name))?)
    }

    /// Carburettors, in their order: throttle and cones.
    pub fn carburettors(&self) -> Vec<(usize, [usize; 2])> {
        (0..self.bodies.len()).filter_map(|b| self.throttle_of(b)).filter_map(|l| Some((l, self.carburettor(l)?))).collect()
    }

    /// Pipe each of the `cylinders` is injected into, by its own injector or the single one; empty without any.
    pub fn injector_pipes(&self, cylinders: usize) -> Vec<(usize, String)> {
        let of = |c: usize| self.injectors.iter().find(|i| i.cylinder == c || i.cylinder == ALL_CYLINDERS);
        (0..cylinders).filter_map(|c| Some((c, of(c)?.pipe.clone()))).collect()
    }

    /// Name of a link after the first pipe end it uses: the same whenever the network is opened again.
    fn lasting_tag(net: &DuctSystem, i: usize) -> String {
        DuctSystem::link_ports(&net.links[i]).iter().find(|p| live(p)).map_or(String::new(), |p| format!("{}:{}", net.pipes[p.pipe].name, if p.end == End::Left { 'L' } else { 'R' }))
    }

    /// The network, whatever its state. Free sockets are [`FREE`].
    pub fn net(&self) -> &DuctSystem {
        &self.net
    }

    /// Whether every index leads somewhere (a file may have been edited by hand).
    pub fn is_sound(&self) -> bool {
        let (np, nv) = (self.net.pipes.len(), self.net.volumes.len());
        let port = |p: &PortRef| !live(p) || p.pipe < np;
        let sense = |s: &Sense| match s {
            Sense::Port(p) => port(p),
            Sense::Volume(v) => *v < nv,
        };
        np > 0
            && self.tags.len() == self.net.links.len()
            && self.net.links.iter().all(|l| {
                DuctSystem::link_ports(l).iter().all(port)
                    && match l {
                        DuctLink::Volume { volume, port, .. } => *volume < nv && live(port),
                        DuctLink::Valves { port, .. } => live(port),
                        DuctLink::Junction { ports } => ports.iter().all(live),
                        DuctLink::Compressor { turbo, .. } | DuctLink::Turbine { turbo, .. } => *turbo < self.net.turbos.len(),
                        DuctLink::Valve { sense: s, reference, .. } => sense(s) && reference.as_ref().is_none_or(sense),
                        _ => true,
                    }
            })
            && self.net.perforates.iter().all(|f| {
                f.pipe < np
                    && match f.target {
                        PerforateTarget::Volume(v) => v < nv,
                        PerforateTarget::Pipe(q) => q < np,
                    }
            })
    }

    /// The finished network, and the new keys of the nodes whose name follows their pipes.
    pub fn finish(self) -> (DuctSystem, Vec<(String, String)>) {
        let renamed = (0..self.tags.len())
            .filter(|&i| !self.tags[i].is_empty())
            .map(|i| (format!("e:{}", self.tags[i]), format!("e:{}", Self::lasting_tag(&self.net, i))))
            .filter(|(a, b)| a != b)
            .collect();
        (self.net, renamed)
    }

    // --- Nodes, wires, sides -------------------------------------------------------------------------

    /// Key of a node.
    pub fn key(&self, n: NodeRef) -> String {
        match n {
            NodeRef::Pipe(i) => format!("p:{}", self.net.pipes[i].name),
            NodeRef::Volume(i) => format!("v:{}", self.net.volumes[i].name),
            NodeRef::Link(i) => format!("e:{}", self.tags[i]),
            NodeRef::Cylinder(c) => format!("c:{c}"),
            NodeRef::Injector(c) => format!("i:{c}"),
        }
    }

    /// The node of a key.
    pub fn node(&self, key: &str) -> Option<NodeRef> {
        let (kind, name) = key.split_once(':')?;
        match kind {
            "p" => self.pipe(name).filter(|&i| self.cone_of(i).is_none()).map(NodeRef::Pipe),
            "i" => name.parse().ok().filter(|c| self.injectors.iter().any(|i| i.cylinder == *c)).map(NodeRef::Injector),
            "v" => self.net.volumes.iter().position(|v| v.name == name).map(NodeRef::Volume),
            "e" => self.tags.iter().position(|t| !t.is_empty() && t == name).map(NodeRef::Link),
            "c" => name.parse().ok().filter(|c| self.net.links.iter().any(|l| matches!(l, DuctLink::Valves { cylinder, .. } if cylinder == c))).map(NodeRef::Cylinder),
            _ => None,
        }
    }

    /// The perforated part of a pipe: it is drawn as a silencer.
    pub fn silencer(&self, pipe: usize) -> Option<&DuctPerforate> {
        self.net.perforates.iter().find(|f| f.pipe == pipe)
    }

    /// A shell that only its silencer opens into: part of that node.
    fn is_shell(&self, v: usize) -> bool {
        self.net.perforates.iter().any(|f| f.target == PerforateTarget::Volume(v)) && !self.net.links.iter().any(|l| matches!(l, DuctLink::Volume { volume, .. } if *volume == v))
    }

    /// Every node.
    pub fn nodes(&self) -> Vec<NodeRef> {
        let mut cylinders: Vec<usize> = self.net.links.iter().filter_map(|l| if let DuctLink::Valves { cylinder, .. } = l { Some(*cylinder) } else { None }).collect();
        cylinders.sort_unstable();
        cylinders.dedup();
        (0..self.net.pipes.len())
            .filter(|&i| self.cone_of(i).is_none())
            .map(NodeRef::Pipe)
            .chain((0..self.net.volumes.len()).filter(|&v| !self.is_shell(v)).map(NodeRef::Volume))
            .chain((0..self.net.links.len()).filter(|&i| !self.tags[i].is_empty()).map(NodeRef::Link))
            .chain(cylinders.into_iter().map(NodeRef::Cylinder))
            .chain(self.injectors.iter().map(|i| NodeRef::Injector(i.cylinder)))
            .collect()
    }

    /// The socket of a pipe end; none inside a carburettor.
    fn end_of(&self, p: PortRef) -> Option<Socket> {
        let node = match self.cone_of(p.pipe) {
            Some(l) if self.carburettor(l).is_some_and(|c| p == PortRef { pipe: c[0], end: End::Left }) => NodeRef::Link(l),
            Some(_) => return None,
            None => NodeRef::Pipe(p.pipe),
        };
        Some(Socket { node: self.key(node), side: p.end })
    }

    /// Every connection.
    pub fn wires(&self) -> Vec<Wire> {
        let mut out = Vec::new();
        for (i, l) in self.net.links.iter().enumerate() {
            let mut add = |p: &PortRef, b: Socket| {
                if let Some(a) = Some(*p).filter(live).and_then(|p| self.end_of(p)) {
                    out.push(Wire { a, b });
                }
            };
            match l {
                DuctLink::Junction { ports } if self.tags[i].is_empty() => {
                    if let Some(b) = self.end_of(ports[1]) {
                        add(&ports[0], b);
                    }
                }
                DuctLink::Volume { volume, port, .. } => add(port, Socket { node: self.key(NodeRef::Volume(*volume)), side: other(port.end) }),
                DuctLink::Valves { cylinder, kind, port } => add(port, Socket { node: format!("c:{cylinder}"), side: if *kind == ValveKind::Intake { End::Left } else { End::Right } }),
                _ => {
                    let single = matches!(l, DuctLink::Junction { .. } | DuctLink::Open { .. } | DuctLink::Closed { .. });
                    for (k, p) in DuctSystem::link_ports(l).iter().enumerate() {
                        let side = if single { other(p.end) } else if k == 0 { End::Left } else { End::Right };
                        add(p, Socket { node: self.key(NodeRef::Link(i)), side });
                    }
                }
            }
        }
        for i in self.injectors.iter().filter(|i| !i.pipe.is_empty()) {
            out.push(Wire { a: Socket { node: self.key(NodeRef::Injector(i.cylinder)), side: End::Right }, b: Socket { node: format!("p:{}", i.pipe), side: End::Left } });
        }
        out
    }

    /// The pipe end a socket is, or the one plugged into it.
    fn port(&self, s: &Socket) -> Option<PortRef> {
        match self.node(&s.node)? {
            NodeRef::Pipe(pipe) => Some(PortRef { pipe, end: s.side }),
            // The inlet of a carburettor is that of its first cone.
            NodeRef::Link(i) if s.side == End::Left && self.carburettor(i).is_some() => self.carburettor(i).map(|c| PortRef { pipe: c[0], end: End::Left }),
            NodeRef::Link(i) => match &self.net.links[i] {
                DuctLink::Junction { .. } => None,
                l => DuctSystem::link_ports(l).get(self.slot(i, s.side)).copied().filter(live),
            },
            NodeRef::Cylinder(c) => self.net.valve_port(c, if s.side == End::Left { ValveKind::Intake } else { ValveKind::Exhaust }),
            NodeRef::Volume(_) | NodeRef::Injector(_) => None,
        }
    }

    /// Whether a wire is already plugged into a socket that takes one only.
    pub fn is_taken(&self, s: &Socket) -> bool {
        self.port(s).is_some_and(|p| self.net.link_of(p).is_some())
    }

    /// Whether a node takes one wire in all (mouth, plug).
    pub fn is_single(&self, n: NodeRef) -> bool {
        matches!(n, NodeRef::Link(i) if matches!(self.net.links[i], DuctLink::Open { .. } | DuctLink::Closed { .. }))
    }

    fn slot(&self, link: usize, side: End) -> usize {
        (side == End::Right && DuctSystem::link_ports(&self.net.links[link]).len() > 1) as usize
    }

    /// The network with a pipe of its own on every free socket, so that whatever reads a network can read this one.
    /// The pipes, volumes and links keep their numbers.
    pub fn padded(&self) -> DuctSystem {
        let mut d = self.net.clone();
        let Some(like) = d.pipes.first().cloned() else { return d };
        let mut pads = 0;
        let mut pad = |p: &mut PortRef| {
            if !live(p) {
                *p = PortRef { pipe: self.net.pipes.len() + pads, end: End::Right };
                pads += 1;
            }
        };
        for l in &mut d.links {
            DuctSystem::link_ports_mut(l).into_iter().for_each(&mut pad);
            if let DuctLink::Valve { sense, reference, .. } = l {
                for s in std::iter::once(sense).chain(reference.as_mut()) {
                    if let Sense::Port(p) = s {
                        pad(p);
                    }
                }
            }
        }
        d.pipes.extend((0..pads).map(|k| DuctPipe { name: format!("~{k}"), head_port: None, ..like.clone() }));
        d
    }

    /// Takes back a network given by [`DuctDraft::padded`] whose settings changed.
    pub fn absorb(&mut self, mut d: DuctSystem) {
        let np = self.net.pipes.len();
        let strip = |p: &mut PortRef| {
            if p.pipe >= np {
                *p = NOWHERE;
            }
        };
        for l in &mut d.links {
            DuctSystem::link_ports_mut(l).into_iter().for_each(strip);
            if let DuctLink::Valve { sense, reference, .. } = l {
                for s in std::iter::once(sense).chain(reference.as_mut()) {
                    if let Sense::Port(p) = s {
                        strip(p);
                    }
                }
            }
        }
        d.pipes.truncate(np);
        self.net = d;
    }

    /// Names of the settings of a node, valid for [`DuctDraft::padded`].
    pub fn settings(&self, key: &str) -> Vec<String> {
        let d = self.padded();
        let list = |kind: &str, name: &str, fields: &[&str]| fields.iter().map(|f| format!("{kind}.{name}.{f}")).collect::<Vec<_>>();
        match self.node(key) {
            Some(NodeRef::Pipe(i)) => {
                let name = &d.pipes[i].name;
                let mut out = list("pipe", name, &["length", "diameter_left", "diameter_right"]);
                if let Some(f) = self.silencer(i) {
                    if let PerforateTarget::Volume(v) = f.target {
                        out.push(format!("volume.{}.volume", d.volumes[v].name));
                    }
                    out.extend(list("silencer", name, &["porosity", "fibre", "resistivity", "thickness"]));
                }
                out
            }
            Some(NodeRef::Volume(v)) => list("volume", &d.volumes[v].name, &["volume"]),
            // The jets of one carburettor, or of this one among several.
            Some(NodeRef::Link(i)) if self.carburettor(i).is_some() => {
                let k = self.carburettors().iter().position(|c| c.0 == i).unwrap_or(0) + 1;
                let jets = ["main_jet", "idle_jet", "idle_screw"];
                let mut out = if self.bodies.len() > 1 { jets.map(|j| format!("carburettor.{k}.{j}")).to_vec() } else { jets.map(|j| format!("fuel_system.{j}")).to_vec() };
                out.extend(["float_head", "pump_volume"].map(|j| format!("fuel_system.{j}")));
                if let DuctLink::Throttle { a, .. } = &d.links[i] {
                    out.extend(list("throttle", &d.pipes[a.pipe].name, &["bore", "shaft"]));
                }
                out
            }
            Some(NodeRef::Injector(_)) => ["injector_flow", "injector_distance", "rail_pressure", "start_of_injection", "dead_time"].map(|f| format!("fuel_system.{f}")).to_vec(),
            Some(NodeRef::Link(i)) => match &d.links[i] {
                DuctLink::Throttle { a, .. } => list("throttle", &d.pipes[a.pipe].name, &["bore", "shaft"]),
                DuctLink::Filter { a, .. } => list("filter", &d.pipes[a.pipe].name, &["area", "loss"]),
                DuctLink::Orifice { a, .. } => list("orifice", &d.pipes[a.pipe].name, &["diameter"]),
                DuctLink::Valve { a, .. } => list("valve", &d.pipes[a.pipe].name, &["threshold", "discharge"]),
                DuctLink::Compressor { turbo, .. } | DuctLink::Turbine { turbo, .. } => list("turbo", &d.turbos[*turbo].name, &["size"]),
                _ => Vec::new(),
            },
            _ => Vec::new(),
        }
    }

    /// Pipes and volumes (after the pipes) in one piece with `start`, in a padded network.
    fn piece(d: &DuctSystem, start: usize) -> Vec<usize> {
        reach(&d.adjacency(true), start)
    }

    fn start(d: &DuctSystem, n: NodeRef) -> Option<usize> {
        match n {
            NodeRef::Pipe(i) => Some(i),
            NodeRef::Volume(v) => Some(d.pipes.len() + v),
            NodeRef::Link(i) => DuctSystem::link_ports(&d.links[i]).first().map(|p| p.pipe),
            NodeRef::Cylinder(_) | NodeRef::Injector(_) => None,
        }
    }

    /// Which side of the engine a node is on: that of the valves it reaches, or of an element that belongs to one
    /// side. `None` for loose parts that fit both.
    pub fn side_of(&self, s: &Socket) -> Option<ValveKind> {
        let n = self.node(&s.node)?;
        if let NodeRef::Cylinder(_) = n {
            return Some(if s.side == End::Left { ValveKind::Intake } else { ValveKind::Exhaust });
        }
        if let NodeRef::Injector(_) = n {
            return Some(ValveKind::Intake);
        }
        let d = self.padded();
        let piece = Self::piece(&d, Self::start(&d, n)?);
        Self::side(&d, &piece)
    }

    fn side(d: &DuctSystem, piece: &[usize]) -> Option<ValveKind> {
        let on = |l: &DuctLink| DuctSystem::link_ports(l).iter().any(|p| piece.contains(&p.pipe));
        let valves = d.links.iter().find_map(|l| if let DuctLink::Valves { kind, port, .. } = l { piece.contains(&port.pipe).then_some(*kind) } else { None });
        let element = || {
            d.links.iter().filter(|l| on(l)).find_map(|l| match l {
                DuctLink::Throttle { .. } | DuctLink::Filter { .. } | DuctLink::Compressor { .. } | DuctLink::Valve { reference: Some(_), .. } => Some(ValveKind::Intake),
                DuctLink::Turbine { .. } | DuctLink::Valve { reference: None, .. } => Some(ValveKind::Exhaust),
                _ => None,
            })
        };
        valves.or_else(element).or_else(|| d.perforates.iter().any(|f| piece.contains(&f.pipe)).then_some(ValveKind::Exhaust))
    }

    // --- Wiring --------------------------------------------------------------------------------------

    /// Whether the wire at pipe end `p` holds a carburettor together.
    fn holds_carburettor(&self, p: PortRef, kept: &[String]) -> bool {
        let is_kept = |p: &PortRef| live(p) && kept.contains(&self.net.pipes[p.pipe].name);
        let Some(l) = self.net.link_of(p).map(|i| &self.net.links[i]) else { return false };
        match l {
            DuctLink::Throttle { a, b, .. } => is_kept(a) || is_kept(b),
            DuctLink::Junction { ports } => ports.len() == 2 && ports.iter().all(is_kept),
            _ => false,
        }
    }

    fn carburettor_refusal() -> String {
        t!("this part belongs to the carburettor: change the fuel system first").into()
    }

    /// Whether a wire can go from `a` to `b`, or why not.
    pub fn can_connect(&self, a: &Socket, b: &Socket, kit: &Kit) -> Result<(), String> {
        let gone = || t!("this element no longer exists").to_string();
        let (na, nb) = (self.node(&a.node).ok_or_else(gone)?, self.node(&b.node).ok_or_else(gone)?);
        if na == nb {
            return Err(t!("an element cannot be connected to itself").into());
        }
        if matches!(na, NodeRef::Cylinder(_)) || matches!(nb, NodeRef::Cylinder(_)) {
            return Err(t!("only the ports of the cylinder head open onto the valves").into());
        }
        if let (NodeRef::Injector(c), x) | (x, NodeRef::Injector(c)) = (na, nb) {
            let NodeRef::Pipe(i) = x else { return Err(t!("an injector goes on a tube or on a port of the cylinder head").into()) };
            if self.side_of(&Socket { node: self.key(x), side: End::Left }) == Some(ValveKind::Exhaust) {
                return Err(t!("an injector goes on the intake").into());
            }
            if self.injectors.iter().any(|n| n.cylinder == c && n.pipe == self.net.pipes[i].name) {
                return Err(t!("these two ends are already connected").into());
            }
            return Ok(());
        }
        for s in [a, b] {
            if self.net.links.iter().any(|l| matches!(l, DuctLink::Valves { port, .. } if Some(*port) == self.port(s))) {
                return Err(t!("this end of the port is at the valves: use the other one").into());
            }
        }
        if let (Some(x), Some(y)) = (self.side_of(a), self.side_of(b))
            && x != y
        {
            return Err(t!("the intake and the exhaust only meet in the cylinders").into());
        }
        let same = |x: &Socket, y: &Socket| x.node == y.node && (x.side == y.side || !matches!(self.node(&x.node), Some(NodeRef::Pipe(_))));
        if self.wires().iter().any(|w| (same(&w.a, a) && same(&w.b, b)) || (same(&w.a, b) && same(&w.b, a))) {
            return Err(t!("these two ends are already connected").into());
        }
        if [a, b].iter().any(|s| self.is_taken(s) && self.port(s).is_some_and(|p| self.holds_carburettor(p, &kit.kept))) {
            return Err(Self::carburettor_refusal());
        }
        Ok(())
    }

    /// Runs a wire from `a` to `b`. A socket already in use gets a junction; two elements without a pipe between them
    /// get a short tube, which the computation needs.
    pub fn connect(&mut self, a: &Socket, b: &Socket, kit: &Kit) -> Result<(), String> {
        self.can_connect(a, b, kit)?;
        if let (Some(NodeRef::Injector(c)), Some(NodeRef::Pipe(i))) | (Some(NodeRef::Pipe(i)), Some(NodeRef::Injector(c))) = (self.node(&a.node), self.node(&b.node)) {
            let name = self.net.pipes[i].name.clone();
            self.injectors.iter_mut().filter(|n| n.cylinder == c).for_each(|n| n.pipe = name.clone());
            return Ok(());
        }
        let mut s = self.clone();
        let (sa, sb) = (s.side_of(a), s.side_of(b));
        let (x, y) = (s.spot(a)?, s.spot(b)?);
        s.join(x, y, sa.or(sb));
        s.settle(kit);
        *self = s;
        Ok(())
    }

    fn new_tag(&self) -> String {
        (1..).map(|k| format!("#{k}")).find(|t| !self.tags.contains(t)).unwrap_or_default()
    }

    fn push(&mut self, l: DuctLink, node: bool) -> usize {
        let tag = if node { self.new_tag() } else { String::new() };
        self.net.links.push(l);
        self.tags.push(tag);
        self.net.links.len() - 1
    }

    fn drop_link(&mut self, i: usize) {
        self.net.links.remove(i);
        self.tags.remove(i);
    }

    /// Room for one more wire at a socket.
    fn spot(&mut self, s: &Socket) -> Result<Spot, String> {
        let gone = || t!("this element no longer exists").to_string();
        match self.node(&s.node).ok_or_else(gone)? {
            NodeRef::Volume(v) => return Ok(Spot::Volume(v)),
            NodeRef::Link(i) if matches!(self.net.links[i], DuctLink::Junction { .. }) => return Ok(Spot::Junction(i)),
            NodeRef::Link(i) if self.port(s).is_none() => return Ok(Spot::Slot(i, self.slot(i, s.side))),
            _ => {}
        }
        let p = self.port(s).ok_or_else(gone)?;
        let Some(i) = self.net.link_of(p) else { return Ok(Spot::Pipe(p)) };
        match &self.net.links[i] {
            DuctLink::Volume { volume, .. } => Ok(Spot::Volume(*volume)),
            DuctLink::Junction { .. } => {
                if self.tags[i].is_empty() {
                    self.tags[i] = self.new_tag();
                }
                Ok(Spot::Junction(i))
            }
            DuctLink::Valves { .. } => Err(t!("this end of the port is at the valves: use the other one").into()),
            _ => {
                // Between the junction and the element, a tube.
                let n = self.net.new_tube(p);
                for q in DuctSystem::link_ports_mut(&mut self.net.links[i]) {
                    if *q == p {
                        *q = PortRef { pipe: n, end: p.end };
                    }
                }
                Ok(Spot::Junction(self.push(DuctLink::Junction { ports: vec![p, PortRef { pipe: n, end: other(p.end) }] }, true)))
            }
        }
    }

    fn join(&mut self, a: Spot, b: Spot, side: Option<ValveKind>) {
        match (a, b) {
            (Spot::Pipe(p), Spot::Pipe(q)) => {
                self.push(DuctLink::Junction { ports: vec![p, q] }, false);
            }
            (Spot::Pipe(p), Spot::Slot(i, k)) | (Spot::Slot(i, k), Spot::Pipe(p)) => {
                if let Some(q) = DuctSystem::link_ports_mut(&mut self.net.links[i]).into_iter().nth(k) {
                    *q = p;
                }
            }
            (Spot::Pipe(port), Spot::Volume(volume)) | (Spot::Volume(volume), Spot::Pipe(port)) => {
                self.push(DuctLink::Volume { volume, port, loss: 0.0 }, false);
            }
            (Spot::Pipe(p), Spot::Junction(i)) | (Spot::Junction(i), Spot::Pipe(p)) => {
                if let DuctLink::Junction { ports } = &mut self.net.links[i] {
                    ports.push(p);
                }
            }
            _ => {
                let beside = |s: &Self, x: Spot| match x {
                    Spot::Slot(i, _) => DuctSystem::link_ports(&s.net.links[i]).into_iter().find(live),
                    Spot::Junction(i) => DuctSystem::link_ports(&s.net.links[i]).first().copied(),
                    Spot::Volume(v) => s.net.links.iter().find_map(|l| if let DuctLink::Volume { volume, port, .. } = l { (*volume == v).then_some(*port) } else { None }),
                    Spot::Pipe(p) => Some(p),
                };
                let like = beside(self, a).or_else(|| beside(self, b));
                let n = match like {
                    Some(p) => self.net.new_tube(p),
                    None => self.loose_tube(side),
                };
                // The gas leaves an element by its right side and enters the next by its left one.
                let first = matches!(a, Spot::Slot(_, 1)) || !(matches!(a, Spot::Slot(i, 0) if self.is_through(i)) || matches!(b, Spot::Slot(_, 1)));
                let (u, d) = if first { (a, b) } else { (b, a) };
                self.join(u, Spot::Pipe(PortRef { pipe: n, end: End::Left }), side);
                self.join(d, Spot::Pipe(PortRef { pipe: n, end: End::Right }), side);
            }
        }
    }

    fn is_through(&self, link: usize) -> bool {
        DuctSystem::link_ports(&self.net.links[link]).len() > 1
    }

    /// A pipe of the side whose wall and laws a new one takes: the first outside the cylinder head.
    fn model(&self, side: ValveKind) -> usize {
        let d = self.padded();
        let on = |i: &usize| Self::side(&d, &Self::piece(&d, *i)) == Some(side);
        let all: Vec<usize> = (0..self.net.pipes.len()).filter(|&i| !self.fresh.contains(&self.net.pipes[i].name)).filter(on).collect();
        all.iter().copied().find(|&i| self.net.pipes[i].head_port.is_none()).or(all.first().copied()).unwrap_or(0)
    }

    /// A tube wired to nothing.
    fn loose_tube(&mut self, side: Option<ValveKind>) -> usize {
        let from = self.model(side.unwrap_or(ValveKind::Intake));
        // As wide as the port of the cylinder head on that side.
        let port = self.net.valve_port(0, side.unwrap_or(ValveKind::Intake)).unwrap_or(PortRef { pipe: from, end: End::Left });
        let d = self.net.diameter(PortRef { pipe: port.pipe, end: other(port.end) });
        let n = self.net.new_tube(PortRef { pipe: from, end: End::Left });
        (self.net.pipes[n].d_left, self.net.pipes[n].d_right) = (d, d);
        if side.is_none() {
            self.fresh.push(self.net.pipes[n].name.clone());
        }
        n
    }

    /// What follows from the wiring: new pipes take after their side, mouths sound on their side, valves read the
    /// pressure they are meant for.
    fn settle(&mut self, kit: &Kit) {
        let d = self.padded();
        let side = |pipe: usize| Self::side(&d, &Self::piece(&d, pipe));
        for name in self.fresh.clone() {
            let Some(i) = self.net.pipes.iter().position(|p| p.name == name) else { continue };
            let Some(s) = side(i) else { continue };
            let m = self.net.pipes[self.model(s)].clone();
            self.fresh.retain(|n| *n != name);
            let p = &mut self.net.pipes[i];
            *p = DuctPipe { name, length: p.length, d_left: p.d_left, d_right: p.d_right, dx: m.dx.min(p.length / 4.0), head_port: None, ..m };
        }
        for i in 0..self.net.links.len() {
            if let DuctLink::Open { port, track, .. } = &self.net.links[i]
                && live(port)
                && let Some(s) = side(port.pipe)
                && matches!((s, track.as_str()), (ValveKind::Intake, "exhaust") | (ValveKind::Exhaust, "intake"))
            {
                self.net.links[i] = d.ending(*port, Ending::Mouth);
            }
        }
        let compressor = self.net.links.iter().find_map(|l| if let DuctLink::Compressor { b, .. } = l { Some(*b).filter(live) } else { None });
        // Only a network whose intake is whole has a manifold to read.
        let whole = (0..kit.cylinders).all(|c| d.valve_port(c, ValveKind::Intake).is_some());
        let manifold = if whole { d.manifold() } else { None }.filter(|s| !matches!(s, Sense::Port(p) if p.pipe >= self.net.pipes.len()));
        for l in &mut self.net.links {
            let DuctLink::Valve { a, sense, reference, .. } = l else { continue };
            let lost = |s: &Sense| matches!(s, Sense::Port(p) if !live(p));
            if lost(sense) {
                // A blow-off valve reads the pressure under it, a wastegate the boost.
                if let Some(p) = if reference.is_some() { Some(*a).filter(live) } else { compressor } {
                    *sense = Sense::Port(p);
                }
            }
            if let Some(r) = reference.as_mut().filter(|r| lost(r))
                && let Some(m) = manifold
            {
                *r = m;
            }
        }
    }

    fn free(&mut self, p: PortRef) {
        let Some(i) = self.net.link_of(p) else { return };
        match &mut self.net.links[i] {
            DuctLink::Valves { .. } => {}
            DuctLink::Volume { .. } => self.drop_link(i),
            DuctLink::Junction { ports } => {
                ports.retain(|q| *q != p);
                if self.tags[i].is_empty() {
                    self.drop_link(i);
                }
            }
            l => DuctSystem::link_ports_mut(l).into_iter().filter(|q| **q == p).for_each(|q| *q = NOWHERE),
        }
    }

    /// Unplugs the wire at `s`, a pipe end or a socket that takes one wire.
    pub fn disconnect(&mut self, s: &Socket, kit: &Kit) -> Result<(), String> {
        if let Some(NodeRef::Injector(c)) = self.node(&s.node) {
            self.injectors.iter_mut().filter(|n| n.cylinder == c).for_each(|n| n.pipe.clear());
            return Ok(());
        }
        let p = self.port(s).ok_or_else(|| t!("nothing is connected there").to_string())?;
        if self.net.links.iter().any(|l| matches!(l, DuctLink::Valves { port, .. } if *port == p)) {
            return Err(t!("the ports of the cylinder head stay at their valves").into());
        }
        if self.holds_carburettor(p, &kit.kept) {
            return Err(Self::carburettor_refusal());
        }
        self.free(p);
        self.settle(kit);
        Ok(())
    }

    // --- Nodes ---------------------------------------------------------------------------------------

    /// Why a node cannot be removed.
    pub fn removal_refusal(&self, key: &str, kit: &Kit) -> Option<String> {
        match self.node(key)? {
            NodeRef::Cylinder(_) => Some(t!("the cylinders are set in the architecture of the engine").into()),
            NodeRef::Pipe(i) if self.net.pipes[i].head_port.is_some() || self.at_valves(i) => Some(t!("the ports of the cylinder head stay at their valves").into()),
            NodeRef::Pipe(i) if kit.kept.contains(&self.net.pipes[i].name) => Some(Self::carburettor_refusal()),
            NodeRef::Link(i) => DuctSystem::link_ports(&self.net.links[i]).into_iter().filter(live).any(|p| self.holds_carburettor(p, &kit.kept)).then(Self::carburettor_refusal),
            _ => None,
        }
    }

    fn at_valves(&self, pipe: usize) -> bool {
        self.net.links.iter().any(|l| matches!(l, DuctLink::Valves { port, .. } if port.pipe == pipe))
    }

    /// Pipe ends plugged into a node, or the ends of a pipe: what must come loose to free it.
    fn ends(&self, n: NodeRef) -> Vec<PortRef> {
        match n {
            NodeRef::Pipe(pipe) => vec![PortRef { pipe, end: End::Left }, PortRef { pipe, end: End::Right }],
            NodeRef::Volume(v) => self.net.links.iter().filter_map(|l| if let DuctLink::Volume { volume, port, .. } = l { (*volume == v).then_some(*port) } else { None }).collect(),
            NodeRef::Link(i) => match (self.carburettor(i), &self.net.links[i]) {
                (Some(c), DuctLink::Throttle { b, .. }) => [PortRef { pipe: c[0], end: End::Left }, *b].into_iter().filter(live).collect(),
                (_, l) => DuctSystem::link_ports(l).into_iter().filter(live).collect(),
            },
            NodeRef::Cylinder(_) | NodeRef::Injector(_) => Vec::new(),
        }
    }

    /// Unplugs every wire of the nodes. What the cylinder head or a carburettor needs stays.
    pub fn detach(&mut self, keys: &[String], kit: &Kit) {
        for key in keys {
            let Some(n) = self.node(key) else { continue };
            if let NodeRef::Injector(c) = n {
                self.injectors.iter_mut().filter(|n| n.cylinder == c).for_each(|n| n.pipe.clear());
            }
            if let NodeRef::Pipe(i) = n {
                let name = &self.net.pipes[i].name;
                self.injectors.iter_mut().filter(|n| n.pipe == *name).for_each(|n| n.pipe.clear());
            }
            for p in self.ends(n) {
                if !self.holds_carburettor(p, &kit.kept) {
                    self.free(p);
                }
            }
        }
        self.settle(kit);
    }

    /// Removes the nodes. Their neighbours are left with free ends: nothing is joined again by itself.
    pub fn remove(&mut self, keys: &[String], kit: &Kit) -> Result<(), String> {
        if let Some(why) = keys.iter().find_map(|k| self.removal_refusal(k, kit)) {
            return Err(why);
        }
        let mut s = self.clone();
        let (mut pipes, mut volumes) = (vec![false; s.net.pipes.len()], vec![false; s.net.volumes.len()]);
        for key in keys {
            let Some(n) = s.node(key) else { continue };
            s.ends(n).into_iter().for_each(|p| s.free(p));
            match n {
                NodeRef::Pipe(i) => {
                    pipes[i] = true;
                    if let Some(PerforateTarget::Volume(v)) = s.silencer(i).map(|f| f.target)
                        && s.is_shell(v)
                    {
                        volumes[v] = true;
                    }
                }
                NodeRef::Volume(v) => volumes[v] = true,
                // Freeing its ends may have moved it.
                NodeRef::Link(_) => {
                    if let Some(NodeRef::Link(i)) = s.node(key) {
                        if let Some(cones) = s.carburettor(i) {
                            cones.iter().for_each(|&c| pipes[c] = true);
                            s.free(PortRef { pipe: cones[0], end: End::Right });
                            let name = s.net.pipes[cones[0]].name.clone();
                            s.bodies.retain(|b| b[0] != name);
                        }
                        if let Some(NodeRef::Link(i)) = s.node(key) {
                            s.drop_link(i);
                        }
                    }
                }
                NodeRef::Injector(c) => s.injectors.retain(|n| n.cylinder != c),
                NodeRef::Cylinder(_) => {}
            }
        }
        s.sweep(&pipes, &volumes);
        s.settle(kit);
        *self = s;
        Ok(())
    }

    /// Takes the marked elements off and renumbers the others. What read or surrounded them reads nothing.
    fn sweep(&mut self, dead_pipe: &[bool], dead_vol: &[bool]) {
        for l in &mut self.net.links {
            if let DuctLink::Valve { sense, reference, .. } = l {
                for s in std::iter::once(sense).chain(reference.as_mut()) {
                    let gone = match s {
                        Sense::Port(p) => live(p) && dead_pipe[p.pipe],
                        Sense::Volume(v) => dead_vol[*v],
                    };
                    if gone {
                        *s = Sense::Port(NOWHERE);
                    }
                }
            }
        }
        self.net.perforates.retain(|f| {
            !dead_pipe[f.pipe]
                && match f.target {
                    PerforateTarget::Volume(v) => !dead_vol[v],
                    PerforateTarget::Pipe(q) => !dead_pipe[q],
                }
        });
        // Free sockets have no number to follow: numbered past the end for the time of the sweep.
        let pads = self.padded();
        let mut dead = dead_pipe.to_vec();
        dead.resize(pads.pipes.len(), false);
        let real = self.net.pipes.len() - dead_pipe.iter().filter(|d| **d).count();
        self.net = pads;
        self.net.compact(&dead, dead_vol);
        let padded = std::mem::take(&mut self.net);
        self.net.pipes = padded.pipes[..real].to_vec();
        self.absorb(padded);
        // Turbochargers without a wheel left.
        let used = |links: &[DuctLink], k: usize| links.iter().any(|l| matches!(l, DuctLink::Compressor { turbo, .. } | DuctLink::Turbine { turbo, .. } if *turbo == k));
        for k in (0..self.net.turbos.len()).rev() {
            if !used(&self.net.links, k) {
                self.net.turbos.remove(k);
                for l in &mut self.net.links {
                    if let DuctLink::Compressor { turbo, .. } | DuctLink::Turbine { turbo, .. } = l {
                        *turbo -= (*turbo > k) as usize;
                    }
                }
            }
        }
        self.fresh.retain(|n| self.net.pipes.iter().any(|p| p.name == *n));
        // An injector whose tube is gone waits for another.
        self.injectors.iter_mut().filter(|n| !self.net.pipes.iter().any(|p| p.name == n.pipe)).for_each(|n| n.pipe.clear());
    }

    fn add_volume(&mut self, base: &str, volume: f64, temperature: f64) -> usize {
        let name = self.net.free_name(base);
        self.net.volumes.push(DuctVolume { name, volume, initial_temperature: temperature, heat_conductance: 0.0 });
        self.net.volumes.len() - 1
    }

    /// Why a kind of node cannot be added.
    pub fn part_refusal(&self, part: Part, kit: &Kit) -> Option<String> {
        let blown = matches!(part, Part::Compressor | Part::Turbine | Part::Wastegate | Part::BlowOff);
        match part {
            _ if blown && !self.bodies.is_empty() => Some(t!("the carburettor model is not made for a turbocharged engine").into()),
            _ if blown => kit.turbo.as_ref().err().cloned(),
            Part::Carburettor if !self.net.turbos.is_empty() => Some(t!("the carburettor model is not made for a turbocharged engine").into()),
            Part::Carburettor | Part::Injector if kit.fuel.is_some() => kit.fuel.map(Into::into),
            Part::SingleInjector if kit.fuel.is_some() => kit.fuel.map(Into::into),
            Part::Injector | Part::SingleInjector if self.injectors.iter().any(|i| i.cylinder == ALL_CYLINDERS) => Some(t!("one injector already feeds all the cylinders").into()),
            Part::SingleInjector if !self.injectors.is_empty() => Some(t!("remove the injectors of the cylinders first").into()),
            Part::Injector if self.injectors.len() >= kit.cylinders => Some(t!("each cylinder already has its injector").into()),
            _ => None,
        }
    }

    /// Adds a node wired to nothing; an injector goes on the intake port of the first cylinder without one. Returns its
    /// key.
    pub fn add(&mut self, part: Part, kit: &Kit) -> Result<String, String> {
        if let Some(why) = self.part_refusal(part, kit) {
            return Err(why);
        }
        let bore = self.net.valve_port(0, ValveKind::Intake).map_or(0.04, |p| self.net.diameter(PortRef { pipe: p.pipe, end: other(p.end) }));
        let (a, b) = (NOWHERE, NOWHERE);
        let link = match part {
            Part::Tube => {
                let n = self.loose_tube(None);
                return Ok(self.key(NodeRef::Pipe(n)));
            }
            Part::Silencer => {
                let n = self.loose_tube(Some(ValveKind::Exhaust));
                let m = &self.net.pipes[self.model(ValveKind::Exhaust)];
                let d = m.d_left.max(m.d_right);
                let name = self.net.free_name("silencieux");
                let p = &mut self.net.pipes[n];
                (p.name, p.length, p.d_left, p.d_right) = (name, SILENCER_CORE, d, d);
                self.net.wrap_pipe(n);
                return Ok(self.key(NodeRef::Pipe(n)));
            }
            Part::Chamber => {
                let v = self.add_volume("chamber", super::edit::CHAMBER, self.net.pipes[self.model(ValveKind::Intake)].initial_temperature);
                return Ok(self.key(NodeRef::Volume(v)));
            }
            Part::Injector => {
                let cylinder = (0..kit.cylinders).find(|c| !self.injectors.iter().any(|n| n.cylinder == *c)).unwrap_or(0);
                let pipe = self.net.valve_port(cylinder, ValveKind::Intake).map_or(String::new(), |p| self.net.pipes[p.pipe].name.clone());
                self.injectors.push(Nozzle { cylinder, pipe });
                self.injectors.sort_by_key(|n| n.cylinder);
                return Ok(self.key(NodeRef::Injector(cylinder)));
            }
            Part::SingleInjector => {
                let d = self.padded();
                let pipe = d.common_intake(kit.cylinders).filter(|&i| i < self.net.pipes.len()).map_or(String::new(), |i| self.net.pipes[i].name.clone());
                self.injectors.push(Nozzle { cylinder: ALL_CYLINDERS, pipe });
                return Ok(self.key(NodeRef::Injector(ALL_CYLINDERS)));
            }
            Part::Carburettor => {
                // Two cones of 50 mm around the venturi, as with a ready-made one; sized when the engine takes it.
                let ends = [super::resize::VENTURI_IN, super::resize::VENTURI_OUT].map(|base| {
                    let n = self.loose_tube(Some(ValveKind::Intake));
                    let name = self.net.free_name(base);
                    let p = &mut self.net.pipes[n];
                    (p.length, p.dx) = (0.05, 0.0125);
                    p.name = name;
                    n
                });
                (self.net.pipes[ends[0]].d_right, self.net.pipes[ends[1]].d_left) = (0.7 * bore, 0.7 * bore);
                self.push(DuctLink::Junction { ports: vec![PortRef { pipe: ends[0], end: End::Right }, PortRef { pipe: ends[1], end: End::Left }] }, false);
                self.bodies.push(ends.map(|n| self.net.pipes[n].name.clone()));
                DuctLink::Throttle { a: PortRef { pipe: ends[1], end: End::Right }, b, bore, shaft_diameter: 0.2 * bore, closed_angle: 8f64.to_radians() }
            }
            Part::Junction => DuctLink::Junction { ports: Vec::new() },
            Part::Restriction => DuctLink::Orifice { a, b, diameter: 0.7 * bore, cd: 0.61 },
            Part::Mouth => match self.padded().ending(PortRef { pipe: 0, end: End::Left }, Ending::Mouth) {
                DuctLink::Open { end_correction, track, position, outside, .. } => DuctLink::Open { port: NOWHERE, end_correction, track, position, outside },
                l => l,
            },
            Part::Plug => DuctLink::Closed { port: NOWHERE },
            Part::Throttle => DuctLink::Throttle { a, b, bore, shaft_diameter: 0.2 * bore, closed_angle: 8f64.to_radians() },
            Part::Filter => DuctLink::Filter { a, b, filter: AirFilter { area: 0.03, rated_flow: 0.1, rated_dp: 2500.0, linear_share: 0.5, enabled: true } },
            Part::Compressor | Part::Turbine => {
                let (turbocharger, _, _) = kit.turbo.clone()?;
                let has = |k: usize, compressor: bool| self.net.links.iter().any(|l| match l {
                    DuctLink::Compressor { turbo, .. } => compressor && *turbo == k,
                    DuctLink::Turbine { turbo, .. } => !compressor && *turbo == k,
                    _ => false,
                });
                // The other wheel of a turbocharger that has one only, or a new turbocharger.
                let turbo = (0..self.net.turbos.len()).find(|&k| !has(k, part == Part::Compressor)).unwrap_or(self.net.turbos.len());
                if turbo == self.net.turbos.len() {
                    let name = (1..).map(|k| format!("t{k}")).find(|n| !self.net.turbos.iter().any(|t| t.name == *n)).unwrap_or_default();
                    self.net.turbos.push(Turbocharger { name, ..turbocharger });
                }
                if part == Part::Compressor { DuctLink::Compressor { a, b, turbo } } else { DuctLink::Turbine { a, b, turbo } }
            }
            Part::Wastegate | Part::BlowOff => {
                let (_, wastegate, blow_off) = kit.turbo.clone()?;
                let mut l = if part == Part::Wastegate { wastegate } else { blow_off };
                if let DuctLink::Valve { a, b, sense, reference, .. } = &mut l {
                    (*a, *b, *sense) = (NOWHERE, NOWHERE, Sense::Port(NOWHERE));
                    *reference = reference.map(|_| Sense::Port(NOWHERE));
                }
                l
            }
        };
        let i = self.push(link, true);
        self.settle(kit);
        Ok(self.key(NodeRef::Link(i)))
    }

    /// Adds a node on the wire at pipe end `at`: between what it joined, or as a branch for a mouth or a plug.
    pub fn insert(&mut self, at: &Wire, part: Part, kit: &Kit) -> Result<String, String> {
        let mut s = self.clone();
        let key = s.add(part, kit)?;
        if part.is_through() {
            s.splice(&key, at, kit)?;
        } else {
            s.connect(&at.a, &Socket { node: key.clone(), side: End::Left }, kit)?;
        }
        *self = s;
        Ok(key)
    }

    /// Whether a node can be dropped onto a wire: gas goes through it and nothing is plugged on it yet.
    pub fn can_splice(&self, key: &str) -> bool {
        let through = match self.node(key) {
            Some(NodeRef::Pipe(i)) => self.net.pipes[i].head_port.is_none(),
            Some(NodeRef::Volume(_)) => true,
            Some(NodeRef::Link(i)) => !matches!(self.net.links[i], DuctLink::Open { .. } | DuctLink::Closed { .. } | DuctLink::Junction { .. } | DuctLink::Valves { .. }),
            _ => false,
        };
        through && !self.wires().iter().any(|w| w.a.node == key || w.b.node == key)
    }

    /// Puts a free node between the two ends of wire `at`.
    pub fn splice(&mut self, key: &str, at: &Wire, kit: &Kit) -> Result<(), String> {
        let mut s = self.clone();
        let new = |side| Socket { node: key.to_string(), side };
        // The end the gas comes from: the right side of what is drawn on the left.
        let (up, down) = if at.a.side == End::Right { (&at.a, &at.b) } else { (&at.b, &at.a) };
        s.disconnect(&at.a, kit)?;
        s.connect(up, &new(End::Left), kit)?;
        s.connect(&new(End::Right), down, kit)?;
        *self = s;
        Ok(())
    }

    /// The wires that play the same part as `w` for the other cylinders, `w` among them.
    pub fn peer_wires(&self, w: &Wire, cylinders: usize) -> Vec<Wire> {
        let (a, b) = (self.siblings(&w.a.node, cylinders), self.siblings(&w.b.node, cylinders));
        self.wires().into_iter().filter(|x| x.a.side == w.a.side && x.b.side == w.b.side && a.contains(&x.a.node) && b.contains(&x.b.node)).collect()
    }

    fn copy_carburettor(&mut self, link: usize) -> String {
        let mut l = self.net.links[link].clone();
        let cones = self.carburettor(link).unwrap_or_default().map(|i| {
            let p = self.net.pipes[i].clone();
            let name = self.net.free_name(p.name.trim_end_matches(|c: char| c.is_ascii_digit()));
            self.net.pipes.push(DuctPipe { name, ..p });
            self.net.pipes.len() - 1
        });
        self.push(DuctLink::Junction { ports: vec![PortRef { pipe: cones[0], end: End::Right }, PortRef { pipe: cones[1], end: End::Left }] }, false);
        self.bodies.push(cones.map(|n| self.net.pipes[n].name.clone()));
        if let DuctLink::Throttle { a, b, .. } = &mut l {
            (*a, *b) = (PortRef { pipe: cones[1], end: End::Right }, NOWHERE);
        }
        let n = self.push(l, true);
        self.key(NodeRef::Link(n))
    }

    /// Copies nodes with the wires between them. Returns the keys of the copies.
    pub fn duplicate(&mut self, keys: &[String], kit: &Kit) -> Result<Vec<(String, String)>, String> {
        let mut s = self.clone();
        let mut out: Vec<(String, String)> = Vec::new();
        for key in keys {
            let copy = match s.node(key) {
                None => continue,
                Some(NodeRef::Cylinder(_)) => return Err(t!("the cylinders are set in the architecture of the engine").into()),
                Some(NodeRef::Injector(_)) => return Err(t!("each cylinder already has its injector").into()),
                Some(NodeRef::Link(i)) if s.carburettor(i).is_some() => s.copy_carburettor(i),
                Some(NodeRef::Pipe(i)) => {
                    let p = s.net.pipes[i].clone();
                    let name = s.net.free_name(p.name.trim_end_matches(|c: char| c.is_ascii_digit()));
                    s.net.pipes.push(DuctPipe { name, head_port: None, ..p });
                    let n = s.net.pipes.len() - 1;
                    if let Some(f) = s.silencer(i).cloned()
                        && let PerforateTarget::Volume(v) = f.target
                    {
                        let shell = s.net.volumes[v].clone();
                        let base = format!("{}_enveloppe", s.net.pipes[n].name);
                        let v = s.add_volume(&base, shell.volume, shell.initial_temperature);
                        s.net.perforates.push(DuctPerforate { pipe: n, target: PerforateTarget::Volume(v), ..f });
                    }
                    s.key(NodeRef::Pipe(n))
                }
                Some(NodeRef::Volume(v)) => {
                    let from = s.net.volumes[v].clone();
                    let n = s.add_volume(from.name.trim_end_matches(|c: char| c.is_ascii_digit()), from.volume, from.initial_temperature);
                    s.net.volumes[n].heat_conductance = from.heat_conductance;
                    s.key(NodeRef::Volume(n))
                }
                Some(NodeRef::Link(i)) => {
                    let mut l = s.net.links[i].clone();
                    match &mut l {
                        DuctLink::Compressor { .. } | DuctLink::Turbine { .. } => return Err(t!("add another compressor or turbine instead: each belongs to its turbocharger").into()),
                        DuctLink::Junction { ports } => ports.clear(),
                        l => DuctSystem::link_ports_mut(l).into_iter().for_each(|p| *p = NOWHERE),
                    }
                    let n = s.push(l, true);
                    s.key(NodeRef::Link(n))
                }
            };
            out.push((key.clone(), copy));
        }
        let copy = |x: &Socket| out.iter().find(|c| c.0 == x.node).map(|c| Socket { node: c.1.clone(), side: x.side });
        for w in self.wires() {
            if let (Some(a), Some(b)) = (copy(&w.a), copy(&w.b)) {
                s.connect(&a, &b, kit)?;
            }
        }
        s.settle(kit);
        *self = s;
        Ok(out)
    }

    /// Whether a pipe can become a silencer: any pipe outside the cylinder head that is not on the intake.
    pub fn can_silence(&self, key: &str) -> bool {
        let Some(NodeRef::Pipe(i)) = self.node(key) else { return false };
        let used = self.net.perforates.iter().any(|f| f.pipe == i || f.target == PerforateTarget::Pipe(i));
        !used && self.net.pipes[i].head_port.is_none() && self.side_of(&Socket { node: key.into(), side: End::Left }) != Some(ValveKind::Intake)
    }

    /// Makes a pipe a silencer (`on`) or a silencer a plain pipe.
    pub fn set_silencer(&mut self, key: &str, on: bool) {
        let Some(NodeRef::Pipe(i)) = self.node(key) else { return };
        if on && self.can_silence(key) {
            self.net.wrap_pipe(i);
        } else if !on && let Some(f) = self.silencer(i).cloned() {
            self.net.perforates.retain(|g| g.pipe != i);
            if let PerforateTarget::Volume(v) = f.target
                && !self.net.links.iter().any(|l| matches!(l, DuctLink::Volume { volume, .. } if *volume == v))
                && !self.is_shell(v)
            {
                let mut dead = vec![false; self.net.volumes.len()];
                dead[v] = true;
                self.sweep(&vec![false; self.net.pipes.len()], &dead);
            }
        }
    }

    /// The nodes that play the same part for the other cylinders, `key` first.
    pub fn siblings(&self, key: &str, cylinders: usize) -> Vec<String> {
        let mut out = vec![key.to_string()];
        let Some(n) = self.node(key) else { return out };
        let d = self.padded();
        let own = d.ownership(cylinders);
        let mut add = |k: String| {
            if !out.contains(&k) {
                out.push(k);
            }
        };
        match n {
            NodeRef::Pipe(i) => d.siblings(i, cylinders).into_iter().filter(|&q| q < self.net.pipes.len()).for_each(|q| add(self.key(NodeRef::Pipe(q)))),
            NodeRef::Volume(v) => {
                if let DuctOwner::Cylinder { role, .. } = own.volumes[v] {
                    (0..own.volumes.len()).filter(|&w| matches!(own.volumes[w], DuctOwner::Cylinder { role: r, .. } if r == role)).for_each(|w| add(self.key(NodeRef::Volume(w))));
                }
            }
            NodeRef::Link(i) => {
                let ports: Vec<PortRef> = DuctSystem::link_ports(&self.net.links[i]).into_iter().filter(live).collect();
                let cylinder = |p: &PortRef| if let DuctOwner::Cylinder { cylinder, .. } = own.pipes[p.pipe] { Some(cylinder) } else { None };
                // An element that several cylinders share has no counterpart.
                let first = ports.first().and_then(cylinder);
                if first.is_some() && ports.iter().all(|p| cylinder(p) == first) {
                    let kind = std::mem::discriminant(&self.net.links[i]);
                    for pipe in d.siblings(ports[0].pipe, cylinders) {
                        if let Some(j) = self.net.link_of(PortRef { pipe, end: ports[0].end }).filter(|&j| !self.tags[j].is_empty() && std::mem::discriminant(&self.net.links[j]) == kind) {
                            add(self.key(NodeRef::Link(j)));
                        }
                    }
                }
            }
            NodeRef::Injector(_) => self.injectors.iter().for_each(|n| add(self.key(NodeRef::Injector(n.cylinder)))),
            NodeRef::Cylinder(_) => {}
        }
        out
    }

    // --- What is missing -----------------------------------------------------------------------------

    /// Everything that keeps the network from being that of an engine. Empty: it can be used.
    pub fn problems(&self, cylinders: usize) -> Vec<Problem> {
        let d = self.padded();
        let np = self.net.pipes.len();
        let mut out = Vec::new();
        let mut done = vec![false; d.pipes.len() + d.volumes.len()];
        let valves: Vec<usize> = d.links.iter().filter_map(|l| if let DuctLink::Valves { port, .. } = l { Some(port.pipe) } else { None }).collect();
        // One line for each loose piece, whatever is free in it.
        let mut loose = vec![false; done.len()];
        for i in 0..done.len() {
            if done[i] {
                continue;
            }
            let piece = Self::piece(&d, i);
            piece.iter().for_each(|&n| done[n] = true);
            if piece.iter().any(|n| valves.contains(n)) {
                continue;
            }
            piece.iter().for_each(|&n| loose[n] = true);
            let named = piece.iter().copied().filter(|&n| n < np || n >= d.pipes.len()).min();
            if let Some(n) = named {
                let (node, name) = if n >= np {
                    (NodeRef::Volume(n - d.pipes.len()), d.volumes[n - d.pipes.len()].name.as_str())
                } else if let Some(l) = self.cone_of(n) {
                    (NodeRef::Link(l), t!("Carburettor"))
                } else {
                    (NodeRef::Pipe(n), d.pipes[n].name.as_str())
                };
                out.push(Problem { node: self.key(node), text: tf!("'{name}' is connected to no cylinder: connect it to the circuit or remove it") });
            }
        }
        for (i, p) in self.net.pipes.iter().enumerate().filter(|(i, _)| !loose[*i]) {
            for end in [End::Left, End::Right] {
                if self.net.link_of(PortRef { pipe: i, end }).is_none() {
                    if let Some(l) = self.cone_of(i) {
                        let name = t!("Carburettor");
                        out.push(Problem { node: self.key(NodeRef::Link(l)), text: tf!("'{name}' has a free side: connect it or remove it") });
                        continue;
                    }
                    let (name, end) = (&p.name, if end == End::Left { t!("left") } else { t!("right") });
                    out.push(Problem { node: self.key(NodeRef::Pipe(i)), text: tf!("the {end} end of '{name}' is free: connect it to another element or to an inlet or outlet, or close it") });
                }
            }
        }
        for (i, l) in self.net.links.iter().enumerate().filter(|(i, _)| !self.tags[*i].is_empty()) {
            let mut say = |text: String| out.push(Problem { node: self.key(NodeRef::Link(i)), text });
            let name = if self.carburettor(i).is_some() { t!("Carburettor") } else { link_name(l) };
            let ports = DuctSystem::link_ports(l);
            let wired = ports.iter().filter(|p| live(p)).count();
            if let DuctLink::Junction { ports } = l {
                if ports.len() < 2 {
                    say(t!("a junction joins at least two pipes: connect it or remove it").into());
                }
            } else if wired < ports.len() {
                // In a loose piece with pipes, the line of the piece is enough.
                if wired == 0 || !loose[ports.iter().find(|p| live(p)).map_or(0, |p| p.pipe)] {
                    say(tf!("'{name}' has a free side: connect it or remove it"));
                }
            }
            if let DuctLink::Valve { sense, reference, .. } = l
                && std::iter::once(sense).chain(reference.as_ref()).any(|s| matches!(s, Sense::Port(p) if !live(p)))
                && wired == ports.len()
            {
                say(tf!("'{name}' has no pressure to read: it needs a compressor and, for a blow-off valve, a throttle"));
            }
        }
        for (k, turbo) in self.net.turbos.iter().enumerate() {
            let wheels: Vec<usize> = (0..self.net.links.len()).filter(|&i| matches!(&self.net.links[i], DuctLink::Compressor { turbo, .. } | DuctLink::Turbine { turbo, .. } if *turbo == k)).collect();
            if let [one] = wheels[..] {
                let name = &turbo.name;
                let text = if matches!(self.net.links[one], DuctLink::Compressor { .. }) { tf!("the compressor of '{name}' has no turbine: add one to the exhaust") } else { tf!("the turbine of '{name}' has no compressor: add one to the intake") };
                out.push(Problem { node: self.key(NodeRef::Link(one)), text });
            }
        }
        self.fuel_problems(&d, cylinders, &mut out);
        // The rules of the engine have the last word.
        if out.is_empty()
            && let Err(e) = self.net.validate(cylinders)
        {
            out.push(Problem { node: String::new(), text: e.to_string() });
        }
        out
    }
}

impl DuctDraft {
    /// Fuel for every cylinder, from injectors or from carburettors.
    fn fuel_problems(&self, d: &DuctSystem, cylinders: usize, out: &mut Vec<Problem>) {
        let mut say = |node: String, text: String| out.push(Problem { node, text });
        let node = |i: &Nozzle| self.key(NodeRef::Injector(i.cylinder));
        if !self.bodies.is_empty() && let Some(i) = self.injectors.first() {
            say(node(i), t!("the engine has carburettors and injectors: keep one or the other").into());
            return;
        }
        if self.bodies.is_empty() && self.injectors.is_empty() {
            if self.fuelled {
                say(String::new(), t!("the cylinders get no fuel: add a carburettor or injectors").into());
            }
            return;
        }
        let single = self.injectors.iter().any(|i| i.cylinder == ALL_CYLINDERS);
        for i in &self.injectors {
            if i.cylinder == ALL_CYLINDERS {
                let name = &i.pipe;
                if name.is_empty() {
                    say(node(i), t!("the injector is on no tube: draw a wire from it to an intake tube").into());
                } else if !(0..cylinders).all(|c| d.feeds(name, c, cylinders)) {
                    say(node(i), tf!("the injector is on '{name}', which does not lead to every cylinder: put it on a common tube"));
                }
                continue;
            }
            let k = i.cylinder + 1;
            if i.pipe.is_empty() {
                say(node(i), tf!("injector {k} is on no tube: draw a wire from it to an intake tube"));
            } else if !d.feeds(&i.pipe, i.cylinder, cylinders) {
                let name = &i.pipe;
                say(node(i), tf!("injector {k} is on '{name}', which does not lead to cylinder {k}: put it on another tube"));
            }
        }
        let fed = d.throttle_service(cylinders).into_iter().filter(|s| self.carburettor(s.0).is_some()).fold(0, |m, s| m | s.1);
        // Its slide is a throttle: with another one after it, neither would meter the air.
        let doubled = |c: usize| self.carburettors().into_iter().find(|b| matches!(&d.links[b.0], DuctLink::Throttle { b: after, .. } if d.toward_valves(after.pipe, c).is_some()));
        if let Some(b) = (0..cylinders).filter(|c| fed >> (*c).min(63) & 1 == 0).find_map(doubled) {
            say(self.key(NodeRef::Link(b.0)), t!("a carburettor has its own throttle: remove the one between it and the cylinders").into());
            return;
        }
        for c in 0..cylinders {
            let k = c + 1;
            if !single && !self.injectors.is_empty() && !self.injectors.iter().any(|i| i.cylinder == c) {
                say(format!("c:{c}"), tf!("cylinder {k} has no injector: add one"));
            } else if !self.bodies.is_empty() && fed >> c.min(63) & 1 == 0 {
                say(format!("c:{c}"), tf!("cylinder {k} gets no fuel: put a carburettor on its intake"));
            }
        }
    }
}

impl DuctSystem {
    /// The end of pipe `pipe` nearest the intake valves of cylinder `cylinder`, along the gas.
    pub fn toward_valves(&self, pipe: usize, cylinder: usize) -> Option<End> {
        self.intake_walk(cylinder).into_iter().find(|p| p.pipe == pipe).map(|p| p.end)
    }

    /// Where a single injector goes: just ahead of the throttle if it is the only way in of every cylinder, else the
    /// common pipe nearest to them.
    pub fn common_intake(&self, cylinders: usize) -> Option<usize> {
        let all = |i: usize| (0..cylinders).all(|c| self.feeds(&self.pipes[i].name, c, cylinders));
        let ahead = self.links.iter().find_map(|l| match l {
            DuctLink::Throttle { a, .. } if live(a) && all(a.pipe) => Some(a.pipe),
            _ => None,
        });
        ahead.or_else(|| self.intake_walk(0).into_iter().map(|p| p.pipe).find(|&i| all(i)))
    }

    /// The pipes met from the intake valves of cylinder `cylinder` against the gas, nearest first, each with its end
    /// on the side of the valves.
    fn intake_walk(&self, cylinder: usize) -> Vec<PortRef> {
        let mut out = Vec::new();
        let Some(start) = self.valve_port(cylinder, ValveKind::Intake) else { return out };
        let mut seen = vec![false; self.pipes.len()];
        let mut front = std::collections::VecDeque::from([start]);
        while let Some(p) = front.pop_front() {
            if std::mem::replace(&mut seen[p.pipe], true) {
                continue;
            }
            out.push(p);
            let far = PortRef { pipe: p.pipe, end: other(p.end) };
            for l in self.links.iter().filter(|l| Self::link_ports(l).contains(&far)) {
                match l {
                    DuctLink::Valve { .. } | DuctLink::Valves { .. } => {}
                    DuctLink::Volume { volume, .. } => front.extend(self.links.iter().filter_map(|m| match m {
                        DuctLink::Volume { volume: v, port, .. } if v == volume && *port != far => Some(*port),
                        _ => None,
                    })),
                    _ => front.extend(Self::link_ports(l).into_iter().filter(|q| *q != far)),
                }
            }
        }
        out
    }

    /// Whether what enters pipe `name` can go to a cylinder: it reaches it, and is not the pipe of another one.
    fn feeds(&self, name: &str, cylinder: usize, cylinders: usize) -> bool {
        let Some(i) = self.pipes.iter().position(|p| p.name == name) else { return false };
        let own = !matches!(self.ownership(cylinders).pipes[i], DuctOwner::Cylinder { cylinder: c, .. } if c != cylinder);
        own && self.toward_valves(i, cylinder).is_some()
    }
}

/// Name of what stands between pipes, for the user.
pub fn link_name(l: &DuctLink) -> &'static str {
    match l {
        DuctLink::Valves { .. } => t!("Valves"),
        // The gas leaves a pipe by its right end, on the intake too (blow-off valve).
        DuctLink::Open { track, port, .. } if track == "exhaust" || (live(port) && port.end == End::Right) => t!("Outlet"),
        DuctLink::Open { .. } => t!("Air inlet"),
        DuctLink::Closed { .. } => t!("Plug (duct end)"),
        DuctLink::Junction { .. } => t!("Junction"),
        DuctLink::Volume { .. } => t!("Chamber"),
        DuctLink::Throttle { .. } => t!("Throttle"),
        DuctLink::Orifice { .. } => t!("Restriction"),
        DuctLink::Filter { .. } => t!("Air filter"),
        DuctLink::Compressor { .. } => t!("Compressor"),
        DuctLink::Turbine { .. } => t!("Turbine"),
        DuctLink::Valve { reference: Some(_), .. } => t!("Blow-off valve"),
        DuctLink::Valve { .. } => t!("Wastegate"),
    }
}
