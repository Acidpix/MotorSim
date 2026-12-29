//! Layout of the duct graph in 3D. The simulation is one-dimensional: it knows the length and the
//! diameters of every pipe, the volumes and how everything connects, not the shapes. The layout
//! keeps the lengths, diameters and volumes and invents the bends and the places **[S]**.
//!
//! 1. The graph is reduced to *hubs* (head flanges, volumes, branchings, turbochargers, open ends)
//!    joined by *chains* of pipes; throttles, filters and orifices sit on a chain.
//! 2. Hubs are placed outwards from the head, exhaust first. Each takes the cheapest of many
//!    candidate poses: clear of the engine and of what is already placed, compact, within reach
//!    of the pipes still to come.
//! 3. Chains are relaxed together as inextensible elastic rods (position-based dynamics,
//!    M. Müller et al., "Position based dynamics", J. Vis. Commun. Image R. 18, 2007): bending
//!    energy gives natural tube bends, contacts keep them apart, the length stays the simulated one.

use glam::{Mat4, Quat, Vec3};
use sim_core::engine::snapshot::{EngineGeometry, LinkGeom};
use std::collections::HashMap;
use std::f32::consts::{PI, TAU};

/// A pipe placed in space.
#[derive(Debug, Clone, PartialEq)]
pub struct RoutedPipe {
    /// Centre line from the left end to the right end of the pipe (the simulation's cell order).
    pub path: Vec<Vec3>,
    /// Arc-length fraction of every point, 0 at the left end, 1 at the right end.
    pub s: Vec<f32>,
    /// Inner diameter at the left and right ends, m.
    pub d: [f32; 2],
    /// Exhaust side.
    pub exhaust: bool,
    /// Port cast in the head.
    pub head_port: bool,
    /// Drawn length over simulated length, minus one.
    pub length_error: f32,
}

/// What an element is.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum ElementKind {
    /// Throttle body (butterfly) around its pipes.
    Throttle,
    /// Air filter housing around its pipes.
    Filter,
    /// Fixed orifice or pressure-actuated valve.
    Orifice,
    /// Turbocharger.
    Turbo {
        /// Turbocharger index.
        turbo: usize,
        /// Clocking of the compressor housing about the shaft, rad.
        clocking: f32,
    },
    /// Silencer shell around a perforated pipe.
    Silencer {
        /// Volume index.
        volume: usize,
    },
    /// 0D volume, or a branching (`volume` is `None`).
    Vessel {
        /// Volume index.
        volume: Option<usize>,
        /// Shape.
        shape: Shape,
    },
}

/// Shape of a vessel; the frame's z axis is its long axis.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Shape {
    /// Collector: cone from the radius of the arriving bundle to that of the outlet.
    Merge {
        /// Inner radius at −z.
        r0: f32,
        /// Inner radius at +z.
        r1: f32,
    },
    /// Long capsule feeding runners (plenum).
    Plenum,
    /// Cylindrical canister.
    Can,
    /// Rounded box (airbox).
    Box,
    /// Finned heat-exchanger core between two tanks.
    Cooler,
}

/// Connection of a pipe to an element.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Port {
    /// Centre of the opening.
    pub pos: Vec3,
    /// Unit direction out of the element, into the pipe.
    pub out: Vec3,
    /// Inner diameter, m.
    pub d: f32,
    /// Pipe wall thickness, m.
    pub wall: f32,
}

/// An element placed in space.
#[derive(Debug, Clone, PartialEq)]
pub struct Element {
    /// Kind.
    pub kind: ElementKind,
    /// Local to world; z is the axis.
    pub frame: Mat4,
    /// Half extents of the inside, m (radius, radius, half length for round shapes).
    pub half: Vec3,
    /// Exhaust side.
    pub exhaust: bool,
    /// Connected pipe ends (a turbocharger: turbine in, turbine out, compressor in, compressor out).
    pub ports: Vec<Port>,
}

/// Placed duct system.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Layout {
    /// One entry per pipe of the geometry (`None` if unreachable from the head).
    pub pipes: Vec<Option<RoutedPipe>>,
    /// Elements.
    pub elements: Vec<Element>,
    /// Open ends: position, outward direction, diameter.
    pub mouths: Vec<(Vec3, Vec3, f32)>,
}

/// Where the gas of one side of a cylinder leaves the engine.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PortSite {
    /// Start of the port at the valves and its direction, for ports cast in the head.
    pub seat: (Vec3, Vec3),
    /// Centre of the flange face and the outward direction.
    pub flange: (Vec3, Vec3),
}

/// A box the ducts must avoid.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Obstacle {
    /// World to local.
    pub inv: Mat4,
    /// Local corners.
    pub lo: Vec3,
    /// Local corners.
    pub hi: Vec3,
}

impl Obstacle {
    /// Distance to the box (negative inside) and the outward unit direction.
    fn distance(&self, p: Vec3) -> (f32, Vec3) {
        let q = self.inv.transform_point3(p);
        let (c, h) = ((self.lo + self.hi) * 0.5, (self.hi - self.lo) * 0.5);
        let v = q - c;
        let e = v.abs() - h;
        let (d, n) = if e.max_element() > 0.0 {
            let o = e.max(Vec3::ZERO) * v.signum();
            (o.length(), o.normalize_or(Vec3::Z))
        } else {
            let k = if e.x >= e.y && e.x >= e.z { Vec3::X } else if e.y >= e.z { Vec3::Y } else { Vec3::Z };
            (e.max_element(), k * v.signum())
        };
        (d, self.inv.inverse().transform_vector3(n).normalize_or(Vec3::Z))
    }
}

/// The engine as the ducts see it.
pub struct Site<'a> {
    /// Port of a cylinder: `port(cylinder, exhaust)`.
    pub port: &'a (dyn Fn(usize, bool) -> PortSite + Sync),
    /// Housings.
    pub obstacles: Vec<Obstacle>,
    /// Bounds of the engine.
    pub bounds: (Vec3, Vec3),
}

type End = (usize, bool);

/// Edge radius of a silencer can of inner radius `r` and half length `h` around a core `core`.
pub fn silencer_edge(r: f32, core: f32, h: f32) -> f32 {
    (0.18 * h).min(0.8 * (r - core)).max(0.0)
}

/// Inner radius of a can with rounded edges holding `volume` around a core of radius `core`.
pub fn silencer_radius(volume: f32, core: f32, h: f32) -> f32 {
    let (mut lo, mut hi) = (core, core + 1.0);
    for _ in 0..40 {
        let r = 0.5 * (lo + hi);
        let c = silencer_edge(r, core, h);
        // Each rounded edge removes a ring of section (1 − π/4)c², centroid 0.2234 c from the rim.
        let edges = 2.0 * (1.0 - PI / 4.0) * c * c * TAU * (r - 0.2234 * c);
        if PI * (r * r - core * core) * 2.0 * h - edges < volume { lo = r } else { hi = r }
    }
    hi
}

/// Smallest centre-line bend radius over the outer diameter (tight mandrel bends: 1.5) **[S]**.
const BEND: f32 = 1.5;
/// Clearance between ducts and to the engine, m **[S]**.
const GAP: f32 = 0.006;

#[derive(Debug, Clone, Copy, PartialEq)]
enum HubKind {
    Flange { cylinder: usize, exhaust: bool },
    Volume(usize),
    Junction,
    Turbo(usize),
    Open,
    Closed,
}

#[derive(Debug, Clone)]
struct Hub {
    kind: HubKind,
    /// `(chain, at its end b)`.
    ends: Vec<(usize, bool)>,
    exhaust: bool,
    depth: usize,
    /// Pose of every end, once placed.
    ports: Option<Vec<(Vec3, Vec3)>>,
    /// Body as spheres, for contacts.
    body: Vec<(Vec3, f32)>,
    /// Index of its element, for a vessel or a turbocharger.
    element: Option<usize>,
}

#[derive(Debug, Clone, Default)]
struct Chain {
    /// Pipes in order from hub `a` to hub `b`; `true` if run from the right end to the left one.
    pipes: Vec<(usize, bool)>,
    /// Elements on the way: kind, arc position, diameter, half length.
    inline: Vec<(ElementKind, f32, f32, f32)>,
    /// Arc intervals that stay straight.
    straight: Vec<(f32, f32)>,
    /// Arc interval of a carburettor, that stays level for the fuel in its bowl.
    level: Option<(f32, f32)>,
    len: f32,
    /// Outer radius at arc positions.
    radii: Vec<(f32, f32)>,
    hubs: [Option<usize>; 2],
    /// Turbocharger role at each end (0 turbine in, 1 turbine out, 2 compressor in, 3 out).
    role: [usize; 2],
    path: Option<Vec<Vec3>>,
}

impl Chain {
    fn radius(&self, s: f32) -> f32 {
        let i = self.radii.partition_point(|r| r.0 < s).clamp(1, self.radii.len().max(2) - 1);
        let (Some(a), Some(b)) = (self.radii.get(i - 1), self.radii.get(i)) else { return 0.01 };
        a.1 + (b.1 - a.1) * ((s - a.0) / (b.0 - a.0).max(1e-9)).clamp(0.0, 1.0)
    }
    /// 1 for a pipe too short to bend, 0 from eight diameters on.
    fn stiffness(&self) -> f32 {
        (1.0 - self.len / (16.0 * self.radius(0.5 * self.len))).clamp(0.0, 1.0)
    }
    fn is_straight(&self, s: f32) -> bool {
        self.straight.iter().any(|&(a, b)| s > a && s < b)
    }
}

/// Length of a polyline.
pub fn length(path: &[Vec3]) -> f32 {
    path.windows(2).map(|w| w[0].distance(w[1])).sum()
}

/// Normalised arc length of a polyline.
pub fn arc_fractions(path: &[Vec3]) -> Vec<f32> {
    let mut s = vec![0.0f32; path.len()];
    for i in 1..path.len() {
        s[i] = s[i - 1] + path[i].distance(path[i - 1]);
    }
    let total = s.last().copied().unwrap_or(0.0).max(1e-9);
    s.iter().map(|x| x / total).collect()
}

/// Point at the arc fraction `x` of a polyline.
fn at(path: &[Vec3], s: &[f32], x: f32) -> Vec3 {
    let i = s.partition_point(|&v| v < x).clamp(1, path.len() - 1);
    let f = ((x - s[i - 1]) / (s[i] - s[i - 1]).max(1e-9)).clamp(0.0, 1.0);
    path[i - 1].lerp(path[i], f)
}

/// Resamples a polyline to `n` points at equal arc steps.
fn resample(path: &[Vec3], n: usize) -> Vec<Vec3> {
    let s = arc_fractions(path);
    (0..n).map(|k| at(path, &s, k as f32 / (n - 1) as f32)).collect()
}

/// Cubic Hermite curve from `p0` (direction `t0`) to `p1` (direction of travel `t1`) whose
/// tangent magnitude is chosen to give the length `len` (or the closest it can reach).
pub(crate) fn hermite(p0: Vec3, t0: Vec3, p1: Vec3, t1: Vec3, len: f32, n: usize) -> Vec<Vec3> {
    let curve = |m: f32| -> Vec<Vec3> {
        (0..=n)
            .map(|k| {
                let t = k as f32 / n as f32;
                let (t2, t3) = (t * t, t * t * t);
                p0 * (2.0 * t3 - 3.0 * t2 + 1.0) + t0 * m * (t3 - 2.0 * t2 + t) + p1 * (3.0 * t2 - 2.0 * t3) + t1 * m * (t3 - t2)
            })
            .collect()
    };
    let chord = p0.distance(p1).max(1e-4);
    let (mut a, mut b) = (0.3 * chord, 0.3 * chord);
    while length(&curve(b)) < len && b < 60.0 * len {
        b *= 1.5;
    }
    for _ in 0..24 {
        let m = 0.5 * (a + b);
        if length(&curve(m)) < len { a = m } else { b = m }
    }
    curve(b)
}

/// Path of a chain from `p`, turning towards `g1`, then towards `g2` from the arc position `split`.
fn trace(c: &Chain, p: Vec3, dir: Vec3, g1: Vec3, g2: Vec3, split: f32) -> Vec<Vec3> {
    let n = ((c.len / 0.012).ceil() as usize).clamp(8, 400);
    let ds = c.len / n as f32;
    let (mut h, mut q) = (dir, p);
    let mut pts = vec![p];
    for k in 0..n {
        let s = (k as f32 + 0.5) * ds;
        let g = if s < split { g1 } else { g2 };
        let ang = h.angle_between(g);
        if ang > 1e-4 && !c.is_straight(s) {
            let ax = h.cross(g);
            let ax = if ax.length_squared() > 1e-8 { ax.normalize() } else { h.any_orthonormal_vector() };
            h = (Quat::from_axis_angle(ax, ang.min(ds / (2.0 * BEND * c.radius(s) * 1.15))) * h).normalize();
        }
        q += h * ds;
        pts.push(q);
    }
    pts
}

/// Frame with z along `z` and x as close as possible to `x`.
fn frame(origin: Vec3, z: Vec3, x: Vec3) -> Mat4 {
    let x = (x - z * x.dot(z)).try_normalize().unwrap_or_else(|| z.any_orthonormal_vector());
    Mat4::from_cols(x.extend(0.0), z.cross(x).extend(0.0), z.extend(0.0), origin.extend(1.0))
}

/// Inner volume of a box of half extents `h` with edges rounded at `r`.
pub fn rounded_box_volume(h: Vec3, r: f32) -> f32 {
    let a = h - Vec3::splat(r);
    8.0 * a.x * a.y * a.z + 8.0 * r * (a.x * a.y + a.y * a.z + a.z * a.x) + TAU * r * r * (a.x + a.y + a.z) + 4.0 / 3.0 * PI * r.powi(3)
}

/// Rounding of a box vessel relative to its smallest half extent.
pub const BOX_ROUND: f32 = 0.35;

/// Body of a hub before it is placed: shape, inner half extents and local ports.
#[derive(Debug, Clone)]
struct Body {
    shape: Shape,
    half: Vec3,
    /// Local pose of every end of the hub.
    ports: Vec<(Vec3, Vec3)>,
}

/// Local geometry of a turbocharger: ports in the order of the roles. The shaft is z, the turbine
/// at the origin; the wheels turn from x to y.
pub fn turbo_ports(g: &sim_core::engine::snapshot::TurboGeom, d: [f32; 4], clocking: f32) -> [(Vec3, Vec3); 4] {
    let (rt, rc) = (0.5 * g.turbine_tip as f32, 0.5 * g.compressor_tip as f32);
    let zc = turbo_spacing(g, d);
    let q = Quat::from_rotation_z(clocking);
    [
        (Vec3::new(1.25 * rt + 0.5 * d[0], -(1.5 * rt + 0.5 * d[0]), 0.0), -Vec3::Y),
        (Vec3::new(0.0, 0.0, -(0.5 * d[0] + 1.3 * rt)), -Vec3::Z),
        (Vec3::new(0.0, 0.0, zc + 0.5 * d[3] + 1.1 * rc), Vec3::Z),
        (q * Vec3::new(1.25 * rc + 0.5 * d[3], 1.6 * rc + 0.5 * d[3], 0.0) + Vec3::Z * zc, q * Vec3::Y),
    ]
}

/// Distance between the two volutes of a turbocharger, m **[S]**.
pub fn turbo_spacing(g: &sim_core::engine::snapshot::TurboGeom, d: [f32; 4]) -> f32 {
    0.5 * d[0] + 0.5 * d[3] + 0.55 * (g.turbine_tip + g.compressor_tip) as f32
}

/// Candidate place of a hub: cost, frame, world ports, paths of the arrivals.
type Pose = (f32, Mat4, Vec<(Vec3, Vec3)>, Vec<Vec<Vec3>>);

#[derive(Clone)]
struct Placer<'a> {
    geom: &'a EngineGeometry,
    site: &'a Site<'a>,
    hubs: Vec<Hub>,
    chains: Vec<Chain>,
    elements: Vec<Element>,
    mouths: Vec<(Vec3, Vec3, f32)>,
    centre: Vec3,
    /// Cap of the plenums that takes the inlets (`None`: whichever is cheaper there and then).
    cap: Option<usize>,
}

fn pipe_d(g: &EngineGeometry, e: End) -> f32 {
    let p = &g.pipes[e.0];
    ((if e.1 { p.d_right } else { p.d_left }) as f32).max(0.004)
}

/// Main directions and their diagonals.
fn directions() -> Vec<Vec3> {
    let mut v = Vec::new();
    for x in -1..=1i32 {
        for y in -1..=1i32 {
            for z in -1..=1i32 {
                let n = x.abs() + y.abs() + z.abs();
                if n == 1 || n == 2 {
                    v.push(Vec3::new(x as f32, y as f32, z as f32).normalize());
                }
            }
        }
    }
    v
}

impl Placer<'_> {
    /// Pipe end where a chain meets one of its hubs.
    fn chain_end(&self, c: usize, b: bool) -> Option<End> {
        let ch = &self.chains[c];
        if b { ch.pipes.last().map(|&(p, rev)| (p, !rev)) } else { ch.pipes.first().map(|&(p, rev)| (p, rev)) }
    }

    fn end_d(&self, (c, b): (usize, bool)) -> (f32, f32) {
        self.chain_end(c, b).map(|e| (pipe_d(self.geom, e), self.geom.pipes[e.0].wall_thickness.max(0.001) as f32)).unwrap_or((0.03, 0.0015))
    }

    /// Penetration of a sphere into the engine, or into placed bodies and chains other than those
    /// of the hubs in `skip`.
    fn clash(&self, p: Vec3, r: f32, engine: bool, placed: &[(Vec3, f32, usize)], skip: &[usize]) -> f32 {
        let mut pen = 0.0f32;
        if engine {
            for o in &self.site.obstacles {
                pen = pen.max(r + GAP - o.distance(p).0);
            }
        }
        for &(q, rq, h) in placed {
            if !skip.contains(&h) {
                pen = pen.max(r + rq + GAP - p.distance(q));
            }
        }
        pen
    }

    /// Spheres of everything placed, tagged with a hub index (chains: the nearest hub).
    fn placed(&self) -> Vec<(Vec3, f32, usize)> {
        let mut v = Vec::new();
        for (i, h) in self.hubs.iter().enumerate() {
            v.extend(h.body.iter().map(|&(p, r)| (p, r, i)));
        }
        for c in &self.chains {
            let Some(path) = &c.path else { continue };
            let n = ((c.len / (1.6 * c.radius(0.5 * c.len))).ceil() as usize).clamp(3, 60);
            for (k, p) in resample(path, n).into_iter().enumerate() {
                let s = c.len * k as f32 / (n - 1) as f32;
                let near = 5.0 * c.radius(s);
                let tag = if s < near { c.hubs[0] } else if s > c.len - near { c.hubs[1] } else { None };
                v.push((p, c.radius(s), tag.unwrap_or(usize::MAX)));
            }
        }
        v
    }

    fn path_cost(&self, c: &Chain, path: &[Vec3], placed: &[(Vec3, f32, usize)], ends_on_engine: [bool; 2]) -> f32 {
        let n = ((c.len / 0.025).ceil() as usize).clamp(6, 48);
        let skip: Vec<usize> = c.hubs.iter().flatten().copied().collect();
        let floor = self.site.bounds.0.z - 0.05;
        let rm = c.radii.iter().map(|r| r.1).fold(0.0, f32::max) + GAP;
        let (lo, hi) = path.iter().fold((path[0], path[0]), |(a, b), p| (a.min(*p), b.max(*p)));
        let near: Vec<(Vec3, f32, usize)> = placed.iter().filter(|q| !skip.contains(&q.2) && (q.0 - q.0.clamp(lo, hi)).length() < rm + q.1).copied().collect();
        let (mut worst, mut sum) = (0.0f32, 0.0f32);
        for (k, p) in resample(path, n).into_iter().enumerate() {
            let s = c.len * k as f32 / (n - 1) as f32;
            let r = c.radius(s);
            let engine = !(ends_on_engine[0] && s < r + 2.0 * GAP) && !(ends_on_engine[1] && c.len - s < r + 2.0 * GAP);
            // A pipe leaves its own hub straight away: past its first bend it keeps clear of it.
            let own = |k: usize, s: f32| -> f32 {
                let Some(h) = c.hubs[k].filter(|_| s > 3.0 * r) else { return 0.0 };
                self.hubs[h].body.iter().map(|&(q, rq)| r + rq + GAP - p.distance(q)).fold(0.0, f32::max)
            };
            let e = self.clash(p, r, engine, &near, &[]).max(own(0, s)).max(own(1, c.len - s)) + 0.7 * (floor - p.z).max(0.0);
            worst = worst.max(e);
            sum += e;
        }
        let tilt = c.level.map_or(0.0, |(a, b)| {
            let p = |s: f32| path[((s / c.len * (path.len() - 1) as f32) as usize).min(path.len() - 1)];
            (p(b) - p(a)).normalize_or_zero().z.abs()
        });
        25.0 * worst + 25.0 * sum / n as f32 + 6.0 * tilt
    }

    /// Shortest duct length from hub `h` to every placed hub through what is still to be placed.
    /// (end of `h`, hub, end of that hub, length).
    fn reach(&self, h: usize) -> Vec<(usize, usize, usize, f32)> {
        let mut out = Vec::new();
        for (e, &(c, b)) in self.hubs[h].ends.iter().enumerate() {
            let other = |c: usize, b: bool| self.chains[c].hubs[usize::from(!b)];
            let mut best: HashMap<usize, (usize, f32)> = HashMap::new();
            let mut stack = vec![(other(c, b), (c, !b), self.chains[c].len)];
            while let Some((g, via, l)) = stack.pop() {
                let Some(g) = g else { continue };
                if g == h || best.get(&g).is_some_and(|x| x.1 <= l) {
                    continue;
                }
                let k = self.hubs[g].ends.iter().position(|&e| e == via).unwrap_or(0);
                best.insert(g, (k, l));
                if self.hubs[g].ports.is_none() {
                    for &(c2, b2) in &self.hubs[g].ends {
                        stack.push((other(c2, b2), (c2, !b2), l + self.chains[c2].len));
                    }
                }
            }
            let mut v: Vec<(usize, usize, usize, f32)> = best.into_iter().filter(|(g, _)| self.hubs[*g].ports.is_some()).map(|(g, (k, l))| (e, g, k, l)).collect();
            v.sort_by_key(|x| x.1);
            out.extend(v);
        }
        out
    }

    fn reach_cost(&self, reach: &[(usize, usize, usize, f32)], ports: &[(Vec3, Vec3)]) -> f32 {
        let mut cost = 0.0;
        for &(e, g, k, l) in reach {
            let Some(gp) = &self.hubs[g].ports else { continue };
            let d = gp[k.min(gp.len() - 1)].0.distance(ports[e].0);
            cost += 60.0 * (d - 0.72 * l).max(0.0) + 0.15 * d;
        }
        cost
    }

    /// Body of a hub with `arrivals` (indices in its ends) on its −z side.
    fn body(&self, h: usize, arrivals: &[usize]) -> Body {
        let hub = &self.hubs[h];
        let d: Vec<(f32, f32)> = hub.ends.iter().map(|&e| self.end_d(e)).collect();
        let outer = |i: usize| d[i].0 + 2.0 * d[i].1;
        let dmax = (0..d.len()).map(outer).fold(0.0, f32::max);
        let (volume, cooler) = match hub.kind {
            HubKind::Volume(v) => (self.geom.volumes.get(v).map(|v| v.1 as f32).unwrap_or(1e-4).max(1e-6), self.geom.coolers.contains(&v)),
            _ => (0.0, false),
        };
        let to_flange = |i: &usize| {
            let (c, b) = hub.ends[*i];
            self.chains[c].hubs[usize::from(!b)].is_some_and(|g| matches!(self.hubs[g].kind, HubKind::Flange { .. }))
        };
        let runners: Vec<usize> = (0..d.len()).filter(to_flange).collect();
        let mut ports = vec![(Vec3::ZERO, Vec3::Z); d.len()];
        if !hub.exhaust && volume > 0.0 && runners.len() >= 2 {
            // Plenum: runners on the −x side at the axial places of their flanges, inlets on the caps.
            let xs: Vec<f32> = runners.iter().map(|&i| self.other_port(hub.ends[i]).map(|p| p.0.x).unwrap_or(0.0)).collect();
            let (a, b) = xs.iter().fold((f32::MAX, f32::MIN), |(a, b), &x| (a.min(x), b.max(x)));
            let mut len = b - a + 1.5 * dmax;
            // Capsule: V = πr²(L − 2r) + 4/3 πr³.
            let solve = |len: f32| {
                let (mut lo, mut hi) = (0.0f32, 0.5 * len);
                for _ in 0..40 {
                    let r = 0.5 * (lo + hi);
                    if PI * r * r * (len - 2.0 * r) + 4.0 / 3.0 * PI * r.powi(3) < volume { lo = r } else { hi = r }
                }
                hi
            };
            while solve(len) > 0.3 * len {
                len *= 1.05;
            }
            let r = solve(len);
            for (&i, &x) in runners.iter().zip(&xs) {
                ports[i] = (Vec3::new(-r, 0.0, x - 0.5 * (a + b)), -Vec3::X);
            }
            for (k, i) in (0..d.len()).filter(|i| !runners.contains(i)).enumerate() {
                ports[i] = match k {
                    0 => (Vec3::new(0.0, 0.0, 0.5 * len), Vec3::Z),
                    1 => (Vec3::new(0.0, 0.0, -0.5 * len), -Vec3::Z),
                    _ => (Vec3::new(r, 0.0, (k as f32 - 2.5) * dmax), Vec3::X),
                };
            }
            return Body { shape: Shape::Plenum, half: Vec3::new(r, r, 0.5 * len), ports };
        }
        // Two faces; branches much thinner than the main pipe leave sideways.
        let side: Vec<usize> = (0..d.len()).filter(|&i| d.len() > 2 && (hub.exhaust || volume <= 0.0) && outer(i) < 0.7 * dmax).collect();
        let mut faces = [(0..d.len()).filter(|i| arrivals.contains(i) && !side.contains(i)).collect::<Vec<_>>(), (0..d.len()).filter(|i| !arrivals.contains(i) && !side.contains(i)).collect::<Vec<_>>()];
        // Nothing left to come: the widest pipe goes through to the other face.
        if faces[1].is_empty() && faces[0].len() > 1 {
            let k = (0..faces[0].len()).max_by(|&a, &b| outer(faces[0][a]).total_cmp(&outer(faces[0][b]))).unwrap();
            let i = faces[0].remove(k);
            faces[1].push(i);
        }
        let ring = |f: &[usize]| -> (f32, f32) {
            let m = f.iter().map(|&i| outer(i)).fold(0.0, f32::max);
            if f.len() < 2 { (0.0, 0.5 * m) } else { let r = 0.53 * m / (PI / f.len() as f32).sin(); (r, r + 0.5 * m) }
        };
        let (a, b) = (ring(&faces[0]), ring(&faces[1]));
        let (ra, rb) = (if a.1 > 0.0 { a.1 } else { b.1 }, if b.1 > 0.0 { b.1 } else { a.1 });
        let slender = PI / 12.0 * (4.0 * ra * ra + 4.0 * ra * rb + 4.0 * rb * rb);
        let (shape, half) = if volume <= 0.0 || (hub.exhaust && volume / slender < 5.0 * ra.max(rb)) {
            let l = if volume > 0.0 { volume / slender } else { 0.0 }.max(0.9 * dmax);
            (Shape::Merge { r0: ra, r1: rb }, Vec3::new(ra.max(rb), ra.max(rb), 0.5 * l))
        } else if hub.exhaust {
            let r = (volume / (3.2 * PI)).cbrt().max(1.05 * ra.max(rb));
            (Shape::Can, Vec3::new(r, r, 0.5 * volume / (PI * r * r)))
        } else {
            // Proportions of a flat box (airbox) or of a cooler core [S], scaled to the volume.
            let mut p = if cooler { Vec3::new(1.0, 0.36, 1.5) } else { Vec3::new(1.0, 0.72, 1.35) };
            let solve = |p: Vec3| {
                let (mut lo, mut hi) = (0.0f32, 2.0f32);
                for _ in 0..40 {
                    let k = 0.5 * (lo + hi);
                    let h = p * k;
                    if rounded_box_volume(h, BOX_ROUND * h.min_element()) < volume { lo = k } else { hi = k }
                }
                hi
            };
            // Wide enough to face the pipes that arrive side by side.
            let from: Vec<Vec3> = faces[0].iter().filter_map(|&i| self.other_port(hub.ends[i])).map(|p| p.0).collect();
            let span = from.iter().flat_map(|a| from.iter().map(|b| a.distance(*b))).fold(0.0, f32::max);
            while p.x * solve(p) < 0.5 * span + 0.7 * dmax && span > 0.0 && p.x < 3.0 {
                p.x *= 1.08;
            }
            let hi = solve(p);
            (if cooler { Shape::Cooler } else { Shape::Box }, p * hi)
        };
        for (f, (list, z)) in faces.iter().zip([-1.0f32, 1.0]).enumerate() {
            let (rr, _) = if f == 0 { a } else { b };
            for (k, &i) in list.iter().enumerate() {
                let ang = TAU * (k as f32 + 0.5) / list.len() as f32;
                let off = match shape {
                    Shape::Box | Shape::Cooler if list.len() > 1 => Vec3::X * (2.0 * k as f32 / (list.len() - 1) as f32 - 1.0) * (half.x - 0.65 * dmax).max(0.3 * half.x),
                    _ => Vec3::new(ang.cos(), ang.sin(), 0.0) * rr,
                };
                ports[i] = (off + Vec3::Z * z * half.z, Vec3::Z * z);
            }
        }
        for (k, &i) in side.iter().enumerate() {
            let s = if k % 2 == 0 { 1.0 } else { -1.0 };
            ports[i] = (Vec3::X * s * (half.x + 0.25 * dmax), Vec3::X * s);
        }
        Body { shape, half, ports }
    }

    /// Pose at the far hub of the chain of an end, if placed.
    fn other_port(&self, (c, b): (usize, bool)) -> Option<(Vec3, Vec3)> {
        let g = self.chains[c].hubs[usize::from(!b)]?;
        let k = self.hubs[g].ends.iter().position(|&e| e == (c, !b))?;
        self.hubs[g].ports.as_ref().map(|p| p[k])
    }

    fn body_spheres(b: &Body, f: &Mat4) -> Vec<(Vec3, f32)> {
        let r = match b.shape {
            Shape::Box | Shape::Cooler => b.half.x.min(b.half.y),
            _ => b.half.x,
        } + 0.007;
        let nz = ((b.half.z / r).ceil() as i32).max(1);
        let nx = if matches!(b.shape, Shape::Box | Shape::Cooler) { ((b.half.x / r).ceil() as i32).max(1) } else { 1 };
        let mut v = Vec::new();
        for i in 0..nz {
            for j in 0..nx {
                let u = |k: i32, n: i32, h: f32| if n < 2 { 0.0 } else { (h - r).max(0.0) * (2.0 * k as f32 / (n - 1) as f32 - 1.0) };
                v.push((f.transform_point3(Vec3::new(u(j, nx, b.half.x), 0.0, u(i, nz, b.half.z))), r));
            }
        }
        if matches!(b.shape, Shape::Box | Shape::Cooler) {
            // Rounded edges and corners, outside the big spheres.
            let e = 1.3 * BOX_ROUND * b.half.min_element();
            let (h, n) = (b.half - Vec3::splat(e), 4);
            for i in 0..n {
                let t = 2.0 * i as f32 / (n - 1) as f32 - 1.0;
                for (s, q) in [(-1.0f32, -1.0f32), (-1.0, 1.0), (1.0, -1.0), (1.0, 1.0)] {
                    for p in [Vec3::new(t, s, q), Vec3::new(s, t, q), Vec3::new(s, q, t)] {
                        v.push((f.transform_point3(p * h), e));
                    }
                }
            }
        }
        v
    }

    /// Reorders the arrivals of a ring so that the pipes cross as little as possible.
    fn assign(&self, h: usize, arrivals: &[usize], ports: &mut [(Vec3, Vec3)]) {
        let slots: Vec<(Vec3, Vec3)> = arrivals.iter().map(|&i| ports[i]).collect();
        let n = arrivals.len();
        if n < 2 {
            return;
        }
        let c = slots.iter().map(|s| s.0).sum::<Vec3>() / n as f32;
        let from: Vec<(Vec3, Vec3)> = arrivals.iter().map(|&i| self.other_port(self.hubs[h].ends[i]).unwrap_or((Vec3::ZERO, Vec3::Z))).collect();
        let cost = |i: usize, s: usize| (from[i].0 + from[i].1 * 0.05).distance_squared(c + (slots[s].0 - c) * 3.0);
        let mut perm: Vec<usize> = (0..n).collect();
        // Pairwise exchanges: enough for the dozen pipes of a collector.
        for _ in 0..4 * n {
            let mut better = false;
            for i in 0..n {
                for j in i + 1..n {
                    if cost(i, perm[j]) + cost(j, perm[i]) + 1e-9 < cost(i, perm[i]) + cost(j, perm[j]) {
                        perm.swap(i, j);
                        better = true;
                    }
                }
            }
            if !better {
                break;
            }
        }
        for (k, &i) in arrivals.iter().enumerate() {
            ports[i] = slots[perm[k]];
        }
    }

    fn on_engine(&self, c: usize) -> [bool; 2] {
        self.chains[c].hubs.map(|h| h.is_some_and(|h| matches!(self.hubs[h].kind, HubKind::Flange { .. })))
    }

    fn place(&mut self, h: usize) {
        let arrivals: Vec<usize> = (0..self.hubs[h].ends.len()).filter(|&i| self.other_port(self.hubs[h].ends[i]).is_some()).collect();
        if arrivals.is_empty() {
            return;
        }
        match self.hubs[h].kind {
            HubKind::Flange { .. } => {}
            HubKind::Turbo(t) => self.place_turbo(h, t, &arrivals),
            HubKind::Volume(_) | HubKind::Junction if arrivals.len() > 1 => self.place_multi(h, &arrivals),
            _ => self.place_single(h, arrivals[0]),
        }
    }

    /// Paths of the chain of a hub's only placed end, cheapest first: `(cost, path)` from the
    /// placed hub outwards.
    fn traces(&self, h: usize, end: usize, keep: usize) -> Vec<(f32, Vec<Vec3>)> {
        let (c, b) = self.hubs[h].ends[end];
        let (p, dir) = self.other_port((c, b)).unwrap();
        let mut ch = self.chains[c].clone();
        if !b {
            reverse(&mut ch);
        }
        let mut on = self.on_engine(c);
        if !b {
            on.swap(0, 1);
        }
        let placed = self.placed();
        let tail = matches!(self.hubs[h].kind, HubKind::Open | HubKind::Closed);
        let exhaust = self.hubs[h].exhaust;
        let dirs = directions();
        let mut out: Vec<(f32, Vec<Vec3>)> = Vec::new();
        let mut consider = |g1: Vec3, g2: Vec3, split: f32| {
            let path = trace(&ch, p, dir, g1, g2, split);
            let (end_p, end_d) = (*path.last().unwrap(), (path[path.len() - 1] - path[path.len() - 2]).normalize_or(g2));
            let (lo, hi) = self.site.bounds;
            let away = (end_p - end_p.clamp(lo, hi)).length();
            let mut cost = self.path_cost(&ch, &path, &placed, on);
            // Bends cost a little; exhausts run low and leave to the rear, intakes stay close.
            cost += 0.02 * (dir.angle_between(g1) + g1.angle_between(g2));
            cost += match (exhaust, tail) {
                (true, true) => 1.2 * (1.0 + end_d.x) + 0.6 * (end_p.z - lo.z - 0.10).abs() + 0.5 * (end_p.y - p.y).abs() + 0.5 * (end_p.x - p.x).max(0.0),
                (true, false) => 0.6 * away + 0.2 * (end_p.z - lo.z - 0.1).max(0.0) + 0.3 * end_d.z.max(0.0) + 0.25 * (1.0 + end_d.x) + 0.5 * (end_p.y - p.y).abs() + 0.8 * (end_p.x - p.x).max(0.0),
                (false, true) => 0.15 * (1.0 - end_d.x) + 0.3 * away,
                (false, false) => 0.9 * away + 0.15 * (hi.z - 0.15 - end_p.z).max(0.0) + 0.6 * (self.centre.x - end_p.x).max(0.0) + if self.geom.bank_angle > 0.0 { 1.2 * (end_p.y - self.centre.y).abs() } else { 0.0 },
            };
            out.push((cost, path));
        };
        for &g1 in &dirs {
            consider(g1, g1, f32::MAX);
            for &g2 in &dirs {
                if g1 != g2 {
                    for f in [0.35, 0.6] {
                        consider(g1, g2, f * ch.len);
                    }
                }
            }
        }
        out.sort_by(|a, b| a.0.total_cmp(&b.0));
        out.truncate(keep);
        out
    }

    fn set_path(&mut self, (c, b): (usize, bool), mut path: Vec<Vec3>) {
        // `path` runs towards the end `(c, b)`.
        if !b {
            path.reverse();
        }
        self.chains[c].path = Some(path);
    }

    fn place_single(&mut self, h: usize, end: usize) {
        let e = self.hubs[h].ends[end];
        if matches!(self.hubs[h].kind, HubKind::Open | HubKind::Closed) {
            let (_, path) = self.traces(h, end, 1).remove(0);
            let n = path.len();
            let (p, d) = (path[n - 1], (path[n - 1] - path[n - 2]).normalize_or(Vec3::X));
            if self.hubs[h].kind == HubKind::Open {
                let dia = self.end_d(e).0;
                self.mouths.push((p, d, dia));
            }
            self.hubs[h].ports = Some(vec![(p, -d)]);
            self.set_path(e, path);
            return;
        }
        let body = self.body(h, &[end]);
        let reach = self.reach(h);
        let placed = self.placed();
        let mut best: Option<(f32, Mat4, Vec<Vec3>)> = None;
        for (cost, path) in self.traces(h, end, 60) {
            let n = path.len();
            let (q, u) = (path[n - 1], (path[n - 1] - path[n - 2]).normalize_or(Vec3::X));
            for roll in [Vec3::X, Vec3::Y, Vec3::Z, -Vec3::X, -Vec3::Y, -Vec3::Z] {
                if u.dot(roll).abs() > 0.9 {
                    continue;
                }
                let f = frame(Vec3::ZERO, u, roll);
                let f = frame(q - f.transform_vector3(body.ports[end].0), u, roll);
                let ports: Vec<(Vec3, Vec3)> = body.ports.iter().map(|p| (f.transform_point3(p.0), f.transform_vector3(p.1))).collect();
                let mut k = cost;
                for (p, r) in Self::body_spheres(&body, &f) {
                    k += 60.0 * self.clash(p, r, true, &placed, &[h]) + 8.0 * (self.site.bounds.0.z - 0.04 + r - p.z).max(0.0);
                    if body.shape == Shape::Cooler {
                        // In the air stream, not above the engine.
                        k += 0.4 * (p.z - self.centre.z).max(0.0);
                    }
                }
                for (i, p) in ports.iter().enumerate() {
                    if i != end {
                        k += 6.0 * self.clash(p.0 + p.1 * 0.05, 0.02, true, &placed, &[h]);
                    }
                }
                k += self.reach_cost(&reach, &ports);
                // Boxes lie square to the engine.
                if matches!(body.shape, Shape::Box | Shape::Cooler) {
                    k += 4.0 * (2.0 - f.y_axis.truncate().abs().max_element() - f.z_axis.truncate().abs().max_element());
                }
                if best.as_ref().is_none_or(|b| k < b.0) {
                    best = Some((k, f, path.clone()));
                }
            }
        }
        if let Some((_, f, path)) = best {
            self.commit(h, body, f, vec![(e, path)]);
        }
    }

    fn commit(&mut self, h: usize, body: Body, f: Mat4, paths: Vec<((usize, bool), Vec<Vec3>)>) {
        let ports: Vec<(Vec3, Vec3)> = body.ports.iter().map(|p| (f.transform_point3(p.0), f.transform_vector3(p.1).normalize())).collect();
        let volume = if let HubKind::Volume(v) = self.hubs[h].kind { Some(v) } else { None };
        let list = self.hubs[h].ends.iter().zip(&ports).map(|(&e, p)| { let (d, wall) = self.end_d(e); Port { pos: p.0, out: p.1, d, wall } }).collect();
        self.elements.push(Element { kind: ElementKind::Vessel { volume, shape: body.shape }, frame: f, half: body.half, exhaust: self.hubs[h].exhaust, ports: list });
        self.hubs[h].element = Some(self.elements.len() - 1);
        self.hubs[h].body = Self::body_spheres(&body, &f);
        self.hubs[h].ports = Some(ports);
        for (e, p) in paths {
            self.set_path(e, p);
        }
    }

    fn place_multi(&mut self, h: usize, arrivals: &[usize]) {
        let ends: Vec<(usize, bool)> = arrivals.iter().map(|&i| self.hubs[h].ends[i]).collect();
        let from: Vec<(Vec3, Vec3)> = ends.iter().map(|&e| self.other_port(e).unwrap()).collect();
        let lens: Vec<f32> = ends.iter().map(|&e| self.chains[e.0].len.max(1e-3)).collect();
        let n = arrivals.len() as f32;
        // Short pipes hold the hub closer.
        let mean = from.iter().zip(&lens).map(|(p, l)| p.0 / *l).sum::<Vec3>() / lens.iter().map(|l| 1.0 / l).sum::<f32>();
        let lat = from.iter().map(|p| p.1).sum::<Vec3>().normalize_or(Vec3::Z);
        let lmin = lens.iter().copied().fold(f32::MAX, f32::min);
        let spread = from.iter().map(|p| p.0.distance(mean)).fold(0.0, f32::max);
        let reachable = (lmin * lmin - (spread * spread).min(0.8 * lmin * lmin)).sqrt().max(0.15 * lmin) + if n < 3.0 { 0.3 * lmin } else { 0.0 };
        let body = self.body(h, arrivals);
        let exhaust = self.hubs[h].exhaust;
        let plenum = body.shape == Shape::Plenum;
        let mut bodies = vec![body.clone()];
        if plenum {
            // The same with the inlets on the other cap.
            let mut other = body.clone();
            for (i, p) in other.ports.iter_mut().enumerate() {
                if !arrivals.contains(&i) && p.1.z.abs() > 0.5 {
                    (p.0.z, p.1.z) = (-p.0.z, -p.1.z);
                }
            }
            bodies.push(other);
            if let Some(k) = self.cap {
                bodies = vec![bodies.swap_remove(k)];
            }
        }
        let stiff: Vec<f32> = ends.iter().map(|&e| self.chains[e.0].stiffness()).collect();
        let reach = self.reach(h);
        let placed = self.placed();
        let axes: Vec<Vec3> = if plenum { vec![Vec3::X] } else { directions() };
        let rolls: Vec<Vec3> = if plenum { directions().into_iter().filter(|d| d.x.abs() < 0.1).collect() } else { vec![Vec3::X, Vec3::Y] };
        let (lo, hi) = self.site.bounds;
        let square = matches!(body.shape, Shape::Box | Shape::Cooler);
        // Cost of a pose from the port positions alone, and the ports.
        let coarse = |body: &Body, f: &Mat4| -> (f32, Vec<(Vec3, Vec3)>) {
            let (c, u) = (f.w_axis.truncate(), f.z_axis.truncate());
            let mut ports = body.ports.clone();
            for p in &mut ports {
                *p = (f.transform_point3(p.0), f.transform_vector3(p.1));
            }
            if !plenum {
                let main: Vec<usize> = arrivals.iter().copied().filter(|&i| body.ports[i].1.z < -0.5).collect();
                self.assign(h, &main, &mut ports);
            }
            let mut cost = 0.0;
            for (k, &i) in arrivals.iter().enumerate() {
                let (q, o) = ports[i];
                let v = q - from[k].0;
                let ratio = v.length() / lens[k];
                let t = stiff[k];
                cost += 40.0 * (ratio - 0.86 - 0.13 * t).max(0.0) + (0.9 + 14.0 * t) * (0.82 + 0.14 * t - ratio).max(0.0).powi(2);
                let w = v.normalize_or(Vec3::Z);
                cost += ((0.12 + t) * (1.0 - w.dot(from[k].1)) + (0.16 + t) * (1.0 + w.dot(o))) / n.sqrt();
            }
            for (p, r) in Self::body_spheres(body, f) {
                cost += 40.0 * self.clash(p, r, true, &placed, &[h]) + 8.0 * (lo.z - 0.04 + r - p.z).max(0.0);
            }
            cost += self.reach_cost(&reach, &ports);
            if square {
                cost += 1.5 * (1.0 - u.abs().max_element());
            }
            if plenum {
                // Facing its cylinders.
                let dx = arrivals.iter().enumerate().map(|(k, &i)| ports[i].0.x - from[k].0.x).sum::<f32>() / n;
                cost += 12.0 * dx.abs();
                // Over its own bank, so that the runners of a V do not cross.
                if self.geom.bank_angle > 0.0 && from.iter().all(|p| p.0.y * from[0].0.y > 0.0) {
                    cost += 10.0 * (body.half.x + 0.01 - c.y * mean.y.signum()).max(0.0);
                }
            }
            cost += 0.5 * (c - c.clamp(lo, hi)).length();
            cost += if exhaust {
                0.45 * (1.0 + u.dot(Vec3::new(0.76, 0.0, 0.65))) + 0.4 * (c.z - mean.z).max(0.0) + if self.geom.bank_angle > 0.0 { 0.5 * (mean.y.signum() * (mean.y - c.y)).max(0.0) } else { 0.0 }
            } else {
                0.7 * (mean.z - c.z).max(0.0)
            };
            (cost, ports)
        };
        // The same with the real paths: contacts and length.
        let full = |body: &Body, f: &Mat4| -> (f32, Vec<(Vec3, Vec3)>, Vec<Vec<Vec3>>) {
            let (mut k, ports) = coarse(body, f);
            let spheres = Self::body_spheres(body, f);
            let mut paths = Vec::new();
            for (j, &i) in arrivals.iter().enumerate() {
                let (c, b) = ends[j];
                let path = hermite(from[j].0, from[j].1, ports[i].0, -ports[i].1, lens[j], 40);
                let mut ch = self.chains[c].clone();
                let mut on = self.on_engine(c);
                if !b {
                    reverse(&mut ch);
                    on.swap(0, 1);
                }
                k += self.path_cost(&ch, &path, &placed, on) / n;
                // The body being placed is not known to `path_cost`.
                let pts = resample(&path, 24);
                let inside = pts.iter().enumerate().map(|(q, p)| {
                    let s = lens[j] * q as f32 / 23.0;
                    let r = ch.radius(s);
                    if lens[j] - s < 3.0 * r { 0.0 } else { spheres.iter().map(|b| r + b.1 + GAP - p.distance(b.0)).fold(0.0, f32::max) }
                }).fold(0.0, f32::max);
                k += 25.0 * inside / n + 400.0 * (length(&path) / lens[j] - 1.002).max(0.0);
                paths.push(path);
            }
            (k, ports, paths)
        };
        let mut cands: Vec<(f32, usize, Mat4)> = Vec::new();
        for a in directions().into_iter().chain([Vec3::ZERO]) {
            for m in [0.3, 0.45, 0.6, 0.75, 0.9] {
                for &u in &axes {
                    for &v in &rolls {
                        if u.dot(v).abs() <= 0.9 {
                            // Room for the body itself behind its ports.
                            let c = mean + a * m * reachable + lat * 0.12 * reachable;
                            let f = frame(if plenum { c } else { c + u * body.half.z }, u, v);
                            cands.extend(bodies.iter().enumerate().map(|(i, b)| (coarse(b, &f).0, i, f)));
                        }
                    }
                }
            }
        }
        cands.sort_by(|a, b| a.0.total_cmp(&b.0));
        cands.truncate(30);
        let mut cands: Vec<(f32, usize, Mat4)> = cands.into_iter().map(|(_, i, f)| (full(&bodies[i], &f).0, i, f)).collect();
        cands.sort_by(|a, b| a.0.total_cmp(&b.0));
        cands.truncate(4);
        // Pattern search on the position around the best few.
        let mut best: Option<(usize, Pose)> = None;
        for (mut k, i, mut f) in cands {
            let body = &bodies[i];
            let mut step = 0.035f32;
            while step > 0.004 {
                let mut moved = false;
                let shifts = [Vec3::X, -Vec3::X, Vec3::Y, -Vec3::Y, Vec3::Z, -Vec3::Z].map(|a| (a * step, Quat::IDENTITY));
                let turns = [Vec3::X, -Vec3::X, Vec3::Y, -Vec3::Y, Vec3::Z, -Vec3::Z].map(|a| (Vec3::ZERO, Quat::from_axis_angle(a, 4.0 * step)));
                for (t, q) in shifts.into_iter().chain(turns.into_iter().filter(|_| !plenum)) {
                    let o = f.w_axis.truncate();
                    let g = Mat4::from_translation(o + t) * Mat4::from_quat(q) * Mat4::from_translation(-o) * f;
                    let c = full(body, &g).0;
                    if c < k - 1e-4 {
                        (k, f) = (c, g);
                        moved = true;
                    }
                }
                if !moved {
                    step *= 0.5;
                }
            }
            if best.as_ref().is_none_or(|b| k < b.1.0) {
                let (_, ports, paths) = full(body, &f);
                best = Some((i, (k, f, ports, paths)));
            }
        }
        if let Some((i, (_, f, ports, paths))) = best {
            let body = bodies.swap_remove(i);
            let inv = f.inverse();
            let local = ports.iter().map(|p| (inv.transform_point3(p.0), inv.transform_vector3(p.1))).collect();
            self.commit(h, Body { ports: local, ..body }, f, ends.into_iter().zip(paths).collect());
        }
    }

    fn place_turbo(&mut self, h: usize, t: usize, arrivals: &[usize]) {
        let Some(g) = self.geom.turbos.get(t).copied() else { return };
        let ends = self.hubs[h].ends.clone();
        let roles: Vec<usize> = ends.iter().map(|e| self.chains[e.0].role[usize::from(e.1)]).collect();
        let role = |i: usize| roles[i];
        let mut d = [0.04f32; 4];
        let mut walls = [0.002f32; 4];
        for (i, &e) in ends.iter().enumerate() {
            (d[role(i)], walls[role(i)]) = self.end_d(e);
        }
        // Start from the turbine inlet when it is there.
        let end = *arrivals.iter().min_by_key(|&&i| role(i)).unwrap();
        let start = role(end);
        let reach = self.reach(h);
        let placed = self.placed();
        let mut best: Option<(f32, Mat4, f32, Vec<Vec3>)> = None;
        for (cost, path) in self.traces(h, end, 40) {
            let n = path.len();
            let (q, u) = (path[n - 1], (path[n - 1] - path[n - 2]).normalize_or(Vec3::X));
            for k in 0..12 {
                let clocking = TAU * k as f32 / 12.0;
                let local = turbo_ports(&g, d, clocking);
                for v in directions() {
                    // The shaft is horizontal (bearing oil drains by gravity).
                    if v.z.abs() > 0.1 || (v.dot(u)).abs() > 0.8 && local[start].1.z == 0.0 {
                        continue;
                    }
                    // Rotation taking the start port's outward direction to −u and z near v.
                    let o = local[start].1;
                    let r = Quat::from_rotation_arc(o, -u);
                    let z = r * Vec3::Z;
                    let target = v - u * v.dot(u);
                    let roll = if o.z.abs() < 0.5 && target.length() > 1e-3 {
                        let t = target.normalize();
                        Quat::from_axis_angle(u, z.cross(t).dot(u).atan2(z.dot(t)))
                    } else {
                        Quat::IDENTITY
                    };
                    let rot = roll * r;
                    let f = Mat4::from_rotation_translation(rot, q - rot * local[start].0);
                    let mut k = cost + 0.4 * (rot * Vec3::Z).z.abs();
                    let zc = turbo_spacing(&g, d);
                    for (p, r) in [(Vec3::ZERO, 0.8 * g.turbine_tip as f32 + d[0]), (Vec3::Z * zc, 0.8 * g.compressor_tip as f32 + d[3])] {
                        let q = f.transform_point3(p);
                        k += 25.0 * self.clash(q, 0.85 * r, true, &placed, &[h]) + 8.0 * (self.site.bounds.0.z - 0.02 + r - q.z).max(0.0);
                    }
                    let ports: Vec<(Vec3, Vec3)> = (0..ends.len()).map(|i| { let p = local[role(i)]; (f.transform_point3(p.0), f.transform_vector3(p.1)) }).collect();
                    for (i, p) in ports.iter().enumerate() {
                        if i != end {
                            let r = 0.5 * d[role(i)];
                            for a in [2.0, 5.0] {
                                k += 10.0 * self.clash(p.0 + p.1 * a * r, r, true, &placed, &[h]);
                            }
                        }
                        // Delivery towards the intake side; turbine outlet to the rear.
                        match role(i) {
                            1 => k += 0.25 * (1.0 + p.1.x),
                            2 | 3 => k += 0.4 * (p.0 + p.1 * 0.15).distance(Vec3::new(self.site.bounds.1.x + 0.1, self.centre.y, self.centre.z)),
                            _ => {}
                        }
                    }
                    k += self.reach_cost(&reach, &ports);
                    if best.as_ref().is_none_or(|b| k < b.0) {
                        best = Some((k, f, clocking, path.clone()));
                    }
                }
            }
        }
        let Some((_, f, clocking, path)) = best else { return };
        let local = turbo_ports(&g, d, clocking);
        let world = |r: usize| (f.transform_point3(local[r].0), f.transform_vector3(local[r].1).normalize());
        let zc = turbo_spacing(&g, d);
        self.elements.push(Element {
            kind: ElementKind::Turbo { turbo: t, clocking },
            frame: f,
            half: Vec3::new(0.5 * g.turbine_tip as f32, 0.5 * g.compressor_tip as f32, zc),
            exhaust: true,
            ports: (0..4).map(|r| { let (pos, out) = world(r); Port { pos, out, d: d[r], wall: walls[r] } }).collect(),
        });
        self.hubs[h].element = Some(self.elements.len() - 1);
        self.hubs[h].body = vec![
            (f.transform_point3(Vec3::ZERO), 0.62 * g.turbine_tip as f32 + 0.8 * d[0]),
            (f.transform_point3(Vec3::Z * 0.5 * zc), 0.6 * g.turbine_tip as f32),
            (f.transform_point3(Vec3::Z * zc), 0.62 * g.compressor_tip as f32 + 0.8 * d[3]),
        ];
        self.hubs[h].ports = Some((0..ends.len()).map(|i| world(role(i))).collect());
        self.set_path(ends[end], path);
        // Chains from the turbocharger to hubs that were already there.
        for &i in arrivals {
            if i != end {
                let (p, o) = self.other_port(ends[i]).unwrap();
                let (q, oq) = world(role(i));
                let path = hermite(p, o, q, -oq, self.chains[ends[i].0].len, 40);
                self.set_path(ends[i], path);
            }
        }
    }
}

/// The same chain run the other way.
fn reverse(c: &mut Chain) {
    let l = c.len;
    c.pipes.reverse();
    for p in &mut c.pipes {
        p.1 = !p.1;
    }
    for s in &mut c.straight {
        *s = (l - s.1, l - s.0);
    }
    c.level = c.level.map(|s| (l - s.1, l - s.0));
    for r in &mut c.radii {
        r.0 = l - r.0;
    }
    c.radii.reverse();
    for i in &mut c.inline {
        i.1 = l - i.1;
    }
    c.hubs.swap(0, 1);
    c.role.swap(0, 1);
}

/// Smooth curve through `p` (uniform Catmull-Rom), `sub` points per interval.
fn smooth(p: &[Vec3], sub: usize) -> Vec<Vec3> {
    let n = p.len();
    let mut out = Vec::with_capacity((n - 1) * sub + 1);
    for i in 0..n - 1 {
        let (a, b, c, d) = (if i > 0 { p[i - 1] } else { 2.0 * p[0] - p[1] }, p[i], p[i + 1], if i + 2 < n { p[i + 2] } else { 2.0 * p[n - 1] - p[n - 2] });
        for k in 0..sub {
            let t = k as f32 / sub as f32;
            out.push(0.5 * (2.0 * b + (c - a) * t + (2.0 * a - 5.0 * b + 4.0 * c - d) * t * t + (3.0 * b - a - 3.0 * c + d) * t * t * t));
        }
    }
    out.push(p[n - 1]);
    out
}

/// Second look at the places of the vessels and turbochargers. The first pass puts each one down
/// before knowing the next; here each is adjusted in turn, by pattern search, with everything
/// around it: its pipes must reach at their length and meet its ports squarely, nothing may touch.
fn refine(pl: &mut Placer) {
    let movable: Vec<usize> = (0..pl.hubs.len()).filter(|&h| pl.hubs[h].element.is_some()).collect();
    let home: Vec<Vec3> = pl.hubs.iter().map(|h| h.element.map_or(Vec3::ZERO, |e| pl.elements[e].frame.w_axis.truncate())).collect();
    for round in 0..10 {
        let mut moved = false;
        for &h in &movable {
            let own: Vec<usize> = pl.hubs[h].ends.iter().map(|e| e.0).collect();
            // Everything else: bodies, and the chains that end elsewhere.
            let kept: Vec<Option<Vec<Vec3>>> = own.iter().map(|&c| pl.chains[c].path.take()).collect();
            let body = std::mem::take(&mut pl.hubs[h].body);
            let others = pl.placed();
            for (&c, p) in own.iter().zip(kept) {
                pl.chains[c].path = p;
            }
            pl.hubs[h].body = body;
            let element = pl.hubs[h].element.unwrap();
            let turbo = matches!(pl.hubs[h].kind, HubKind::Turbo(_));
            let plenum = matches!(pl.elements[element].kind, ElementKind::Vessel { shape: Shape::Plenum, .. });
            let start = pl.pose_cost(h, Mat4::IDENTITY, &others, home[h]);
            let (mut best, mut at) = (start.0, Mat4::IDENTITY);
            let origin = pl.elements[element].frame.w_axis.truncate();
            let turned = |at: Mat4, axis: Vec3, angle: f32| {
                let o = at.transform_point3(origin);
                Mat4::from_translation(o) * Mat4::from_axis_angle(axis, angle) * Mat4::from_translation(-o) * at
            };
            let axes = [Vec3::X, Vec3::Y, Vec3::Z];
            // Quarter turns first: the way round may be the problem.
            if round < 3 && !plenum && !turbo {
                for ax in axes {
                    for q in [0.5 * PI, -0.5 * PI, PI] {
                        let g = turned(Mat4::IDENTITY, ax, q);
                        let c = pl.pose_cost(h, g, &others, home[h]).0;
                        if c < best - 0.05 {
                            (best, at) = (c, g);
                        }
                    }
                }
            }
            // A short pipe leaves little choice: square in front of its other end, at every roll.
            if round < 3 && !plenum && !turbo && best > 0.8 {
                for (k, &(c, b)) in pl.hubs[h].ends.iter().enumerate() {
                    let ch = &pl.chains[c];
                    let Some((q, oq)) = pl.other_port((c, b)).filter(|_| ch.stiffness() > 0.0) else { continue };
                    let (p, o) = pl.hubs[h].ports.as_ref().unwrap()[k];
                    let turn = Mat4::from_quat(Quat::from_rotation_arc(o, -oq));
                    for roll in 0..12 {
                        let r = Mat4::from_axis_angle(oq, TAU * roll as f32 / 12.0) * turn;
                        let g = Mat4::from_translation(q + oq * 0.97 * ch.len) * r * Mat4::from_translation(-p);
                        let c = pl.pose_cost(h, g, &others, home[h]).0;
                        if c < best {
                            (best, at) = (c, g);
                        }
                    }
                }
            }
            let mut step = if round == 0 { 0.08f32 } else { 0.03 };
            while step > 0.002 {
                let mut better = false;
                for ax in axes {
                    for s in [step, -step] {
                        let mut tries = vec![Mat4::from_translation(ax * s) * at];
                        // A plenum stays along its cylinders and rolls; a turbocharger shaft stays level.
                        if !(plenum && ax != Vec3::X || turbo && ax != Vec3::Z) {
                            tries.push(turned(at, ax, 5.0 * s));
                        }
                        for g in tries {
                            let c = pl.pose_cost(h, g, &others, home[h]).0;
                            if c < best - 1e-4 {
                                (best, at) = (c, g);
                                better = true;
                            }
                        }
                    }
                }
                if !better {
                    step *= 0.5;
                }
            }
            if best < start.0 - 1e-3 {
                moved = true;
                let (_, ports, spheres, paths) = pl.pose_cost(h, at, &others, home[h]);
                pl.hubs[h].ports = Some(ports);
                pl.hubs[h].body = spheres;
                let e = &mut pl.elements[element];
                e.frame = at * e.frame;
                for p in &mut e.ports {
                    (p.pos, p.out) = (at.transform_point3(p.pos), at.transform_vector3(p.out).normalize());
                }
                for (c, p) in own.into_iter().zip(paths) {
                    if p.is_some() {
                        pl.chains[c].path = p;
                    }
                }
            }
        }
        if !moved {
            break;
        }
    }
    // The free ends find their way again from where the vessels now are.
    let open: Vec<usize> = (0..pl.hubs.len()).filter(|&h| matches!(pl.hubs[h].kind, HubKind::Open | HubKind::Closed) && !pl.hubs[h].ends.is_empty()).collect();
    for &h in &open {
        let c = pl.hubs[h].ends[0].0;
        (pl.chains[c].path, pl.hubs[h].ports) = (None, None);
    }
    for &h in &open {
        pl.place(h);
    }
}

/// Cost, ports, body and paths (in the order of its ends) of a hub moved by some transform.
type Moved = (f32, Vec<(Vec3, Vec3)>, Vec<(Vec3, f32)>, Vec<Option<Vec<Vec3>>>);

impl Placer<'_> {
    fn pose_cost(&self, h: usize, g: Mat4, others: &[(Vec3, f32, usize)], home: Vec3) -> Moved {
        let hub = &self.hubs[h];
        let e = &self.elements[hub.element.unwrap()];
        let ports: Vec<(Vec3, Vec3)> = hub.ports.iter().flatten().map(|p| (g.transform_point3(p.0), g.transform_vector3(p.1).normalize())).collect();
        let body: Vec<(Vec3, f32)> = hub.body.iter().map(|&(p, r)| (g.transform_point3(p), r)).collect();
        let frame = g * e.frame;
        let c = frame.w_axis.truncate();
        let mut cost = 0.25 * c.distance(home);
        let floor = self.site.bounds.0.z - 0.04;
        let mut touch = 0.0f32;
        for &(p, r) in &body {
            touch = touch.max(self.clash(p, r, true, others, &[]));
            cost += 4.0 * (floor + r - p.z).max(0.0);
        }
        cost += 90.0 * touch;
        if let ElementKind::Vessel { shape, .. } = e.kind {
            if matches!(shape, Shape::Box | Shape::Cooler) {
                cost += 1.5 * (2.0 - frame.y_axis.truncate().abs().max_element() - frame.z_axis.truncate().abs().max_element());
            }
            if shape == Shape::Cooler {
                cost += 1.0 * (c.z - self.centre.z).max(0.0);
            }
        }
        let mut paths: Vec<Option<Vec<Vec3>>> = Vec::new();
        for (&(ci, b), &(p, o)) in hub.ends.iter().zip(&ports) {
            let ch = &self.chains[ci];
            let far = ch.hubs[usize::from(!b)];
            let loose = far.is_none_or(|k| matches!(self.hubs[k].kind, HubKind::Open | HubKind::Closed));
            let on = self.on_engine(ci);
            if loose {
                // Traced again at the end: it needs a way out, to the rear for an exhaust.
                let r = 0.5 * self.end_d((ci, b)).0;
                for a in [3.0, 6.0, 10.0] {
                    cost += 8.0 * self.clash(p + o * a * r, r, true, others, &[]);
                }
                if hub.exhaust {
                    cost += 0.8 * (1.0 + o.x) + 0.6 * o.z.max(0.0);
                }
                paths.push(None);
                continue;
            }
            let Some((q, oq)) = self.other_port((ci, b)) else {
                paths.push(None);
                continue;
            };
            let v = q - p;
            let ratio = v.length() / ch.len;
            let w = v.normalize_or(Vec3::Z);
            let t = ch.stiffness();
            cost += 60.0 * (ratio - 0.88 - 0.115 * t).max(0.0) + (1.0 + 16.0 * t) * (0.80 + 0.17 * t - ratio).max(0.0).powi(2);
            cost += (0.10 + 1.2 * t) * (2.0 - w.dot(o) + w.dot(oq));
            let mut path = hermite(p, o, q, -oq, ch.len, 32);
            if b {
                path.reverse();
            }
            // Clear of the vessel itself, away from the port.
            let n = path.len() - 1;
            let own = path.iter().enumerate().step_by(2).map(|(k, x)| {
                let s = ch.len * k as f32 / n as f32;
                let r = ch.radius(s);
                if (if b { ch.len - s } else { s }) < 3.0 * r { 0.0 } else { body.iter().map(|m| r + m.1 + GAP - x.distance(m.0)).fold(0.0, f32::max) }
            }).fold(0.0, f32::max);
            cost += 40.0 * own + 2.0 * self.path_cost(ch, &path, others, on);
            paths.push(Some(path));
        }
        (cost, ports, body, paths)
    }
}

/// Elastic rods with contacts: every routed chain is relaxed at its exact length.
fn relax(pl: &mut Placer) {
    struct Rod {
        chain: usize,
        x: Vec<Vec3>,
        r: Vec<f32>,
        ds: f32,
        free_end: [bool; 2],
        on: [bool; 2],
    }
    let mut rods: Vec<Rod> = Vec::new();
    for (i, c) in pl.chains.iter().enumerate() {
        let Some(path) = &c.path else { continue };
        if c.len < 1e-3 {
            continue;
        }
        let n = ((c.len / (0.7 * c.radius(0.5 * c.len))).ceil() as usize).clamp(8, 90);
        let ds = c.len / (n - 1) as f32;
        let open = |h: Option<usize>| h.is_some_and(|h| matches!(pl.hubs[h].kind, HubKind::Open | HubKind::Closed));
        rods.push(Rod { chain: i, x: resample(path, n), r: (0..n).map(|k| c.radius(k as f32 * ds)).collect(), ds, free_end: c.hubs.map(open), on: pl.on_engine(i) });
    }
    let bodies: Vec<(Vec3, f32, usize)> = pl.hubs.iter().enumerate().flat_map(|(i, h)| h.body.iter().map(move |&(p, r)| (p, r, i))).collect();
    let rmax = rods.iter().flat_map(|r| r.r.iter().copied()).fold(0.01, f32::max);
    let cell = 2.0 * rmax + GAP;
    let key = |p: Vec3| (p / cell).floor().as_ivec3();
    let iters = 460;
    for it in 0..iters {
        let contacts = it < iters - 60;
        if contacts && it % 3 == 0 {
            let mut grid: HashMap<glam::IVec3, Vec<(u32, u32)>> = HashMap::new();
            for (a, r) in rods.iter().enumerate() {
                for (i, &p) in r.x.iter().enumerate() {
                    grid.entry(key(p)).or_default().push((a as u32, i as u32));
                }
            }
            let mut push: Vec<Vec<Vec3>> = rods.iter().map(|r| vec![Vec3::ZERO; r.x.len()]).collect();
            for (a, ra) in rods.iter().enumerate() {
                let ca = &pl.chains[ra.chain];
                let na = ra.x.len();
                for (i, &p) in ra.x.iter().enumerate() {
                    let s = i as f32 * ra.ds;
                    let mut v = Vec3::ZERO;
                    for k in 0..27 {
                        let q = key(p) + glam::IVec3::new(k % 3 - 1, k / 3 % 3 - 1, k / 9 - 1);
                        for &(b, j) in grid.get(&q).map(|v| v.as_slice()).unwrap_or(&[]) {
                            let (b, j) = (b as usize, j as usize);
                            let rb = &rods[b];
                            let need = ra.r[i] + rb.r[j] + GAP;
                            if a == b {
                                if (i.abs_diff(j) as f32) * ra.ds < 2.2 * need {
                                    continue;
                                }
                            } else {
                                // Pipes that meet at a hub touch there.
                                let cb = &pl.chains[rb.chain];
                                let sb = j as f32 * rb.ds;
                                let near = |c: &Chain, s: f32, r: f32, h: usize| c.hubs[0] == Some(h) && s < 3.5 * r || c.hubs[1] == Some(h) && c.len - s < 3.5 * r;
                                if ca.hubs.iter().flatten().any(|&h| near(ca, s, ra.r[i], h) && near(cb, sb, rb.r[j], h)) {
                                    continue;
                                }
                            }
                            let e = p - rb.x[j];
                            let d = e.length();
                            if d < need {
                                v += e.normalize_or(Vec3::Z) * (need - d) * 0.35;
                            }
                        }
                    }
                    for &(q, rq, h) in &bodies {
                        let own = ca.hubs[0] == Some(h) && s < 3.0 * ra.r[i] || ca.hubs[1] == Some(h) && ca.len - s < 3.0 * ra.r[i];
                        let need = ra.r[i] + rq + GAP;
                        let e = p - q;
                        if !own && e.length() < need {
                            v += e.normalize_or(Vec3::Z) * (need - e.length()) * 0.6;
                        }
                    }
                    let guard = ra.r[i] + 2.0 * GAP;
                    if !(ra.on[0] && s < guard || ra.on[1] && ca.len - s < guard) {
                        for o in &pl.site.obstacles {
                            let (d, n) = o.distance(p);
                            let need = ra.r[i] + GAP;
                            if d < need {
                                v += n * (need - d) * 0.6;
                            }
                        }
                    }
                    push[a][i] = v.clamp_length_max(0.3 * ra.r[i]);
                    let _ = na;
                }
            }
            for (r, v) in rods.iter_mut().zip(push) {
                for (x, v) in r.x.iter_mut().zip(v) {
                    *x += v;
                }
            }
        }
        for r in &mut rods {
            let c = &pl.chains[r.chain];
            let n = r.x.len();
            // Clamped ends: position and direction.
            let pose = |b: bool| -> Option<(Vec3, Vec3)> {
                let h = c.hubs[usize::from(b)]?;
                let k = pl.hubs[h].ends.iter().position(|&e| e == (r.chain, b))?;
                pl.hubs[h].ports.as_ref().map(|p| p[k])
            };
            let ends = [pose(false), pose(true)];
            // Bending: each point towards the cubic through its neighbours (biharmonic flow).
            for _ in 0..2 {
                let old = r.x.clone();
                for i in 2..n - 2 {
                    let t = (-old[i - 2] + 4.0 * old[i - 1] + 4.0 * old[i + 1] - old[i + 2]) / 6.0;
                    r.x[i] += 0.55 * (t - old[i]);
                }
            }
            for &(a, b) in &c.straight {
                let (i, j) = ((a / r.ds).floor().max(0.0) as usize, ((b / r.ds).ceil() as usize).min(n - 1));
                // Next to a hub: square to its face.
                if a <= 1e-4 && let (false, Some((p, o))) = (r.free_end[0], ends[0]) {
                    for (k, x) in r.x[..=j].iter_mut().enumerate() {
                        *x = x.lerp(p + o * r.ds * k as f32, 0.8);
                    }
                    continue;
                }
                if b >= c.len - 1e-4 && let (false, Some((p, o))) = (r.free_end[1], ends[1]) {
                    for (k, x) in r.x[i..].iter_mut().rev().enumerate() {
                        *x = x.lerp(p + o * r.ds * k as f32, 0.8);
                    }
                    continue;
                }
                if j > i + 1 {
                    let (p, q) = (r.x[i], r.x[j]);
                    for (k, x) in r.x[i + 1..j].iter_mut().enumerate() {
                        *x = x.lerp(p.lerp(q, (k + 1) as f32 / (j - i) as f32), 0.8);
                    }
                }
            }
            if let Some((a, b)) = c.level {
                let (i, j) = ((a / r.ds).floor().max(0.0) as usize, ((b / r.ds).ceil() as usize).min(n - 1));
                let mean = r.x[i..=j].iter().map(|x| x.z).sum::<f32>() / (j - i + 1) as f32;
                for x in &mut r.x[i..=j] {
                    x.z += 0.5 * (mean - x.z);
                }
            }
            for pass in 0..8 {
                if !r.free_end[0] && let Some((p, o)) = ends[0] {
                    r.x[0] = p;
                    r.x[1] = p + o * r.ds;
                }
                if !r.free_end[1] && let Some((p, o)) = ends[1] {
                    r.x[n - 1] = p;
                    r.x[n - 2] = p + o * r.ds;
                }
                for k in 0..n - 1 {
                    let i = if pass % 2 == 0 { k } else { n - 2 - k };
                    let v = r.x[i + 1] - r.x[i];
                    let l = v.length().max(1e-9);
                    let e = v * (0.5 * (l - r.ds) / l);
                    r.x[i] += e;
                    r.x[i + 1] -= e;
                }
            }
            if !r.free_end[0] && let Some((p, o)) = ends[0] {
                r.x[0] = p;
                r.x[1] = p + o * r.ds;
            }
            if !r.free_end[1] && let Some((p, o)) = ends[1] {
                r.x[n - 1] = p;
                r.x[n - 2] = p + o * r.ds;
            }
            // The smooth curve is a little longer than its chords: correct the step.
            if it > iters / 2 && it % 10 == 0 {
                let l = length(&smooth(&r.x, 6));
                r.ds *= (c.len / l).clamp(0.99, 1.01);
            }
        }
    }
    for r in rods {
        pl.chains[r.chain].path = Some(smooth(&r.x, 6));
        for (k, h) in pl.chains[r.chain].hubs.into_iter().enumerate() {
            // Free ends moved with their rod.
            if r.free_end[k] && let Some(h) = h {
                let n = r.x.len();
                let (p, q) = if k == 0 { (r.x[0], r.x[1]) } else { (r.x[n - 1], r.x[n - 2]) };
                pl.hubs[h].ports = Some(vec![(p, (q - p).normalize_or(Vec3::X))]);
            }
        }
    }
}

/// Places every hub, looks at them again and relaxes the pipes. Returns how badly it all fits.
fn settle(pl: &mut Placer) -> f32 {
    let centre = pl.centre;
    // Everything that branches comes before the free ends, which fit around it.
    while let Some(h) = (0..pl.hubs.len())
        .filter(|&h| pl.hubs[h].ports.is_none() && pl.hubs[h].ends.iter().any(|&e| pl.other_port(e).is_some()))
        .min_by_key(|&h| (matches!(pl.hubs[h].kind, HubKind::Open | HubKind::Closed), !pl.hubs[h].exhaust, pl.hubs[h].depth, h))
    {
        pl.place(h);
        if pl.hubs[h].ports.is_none() {
            // Nothing fits (degenerate input): leave it out.
            pl.hubs[h].ports = Some(vec![(centre, Vec3::X); pl.hubs[h].ends.len()]);
        }
    }
    refine(pl);
    relax(pl);
    // Lengths missed, and what the poses cost.
    let others = pl.placed();
    let missed: f32 = pl.chains.iter().filter_map(|c| c.path.as_ref().map(|p| (length(p) / c.len.max(1e-3) - 1.0).abs())).sum();
    let touch: f32 = (0..pl.hubs.len()).map(|h| pl.hubs[h].body.iter().map(|&(p, r)| pl.clash(p, r, true, &others, &[h])).fold(0.0, f32::max)).sum();
    100.0 * missed + 60.0 * touch + (0..pl.hubs.len()).filter(|&h| pl.hubs[h].element.is_some()).map(|h| pl.pose_cost(h, Mat4::IDENTITY, &[], pl.elements[pl.hubs[h].element.unwrap()].frame.w_axis.truncate()).0).sum::<f32>()
}

/// Places every pipe reachable from the cylinder head.
pub fn layout(geom: &EngineGeometry, site: &Site) -> Layout {
    let ports_of = |l: &LinkGeom| -> Vec<End> {
        match l {
            LinkGeom::Valves { port, .. } | LinkGeom::Open { port } | LinkGeom::Closed { port } | LinkGeom::Volume { port, .. } => vec![*port],
            LinkGeom::Junction { ports } => ports.clone(),
            LinkGeom::Throttle { a, b } | LinkGeom::Filter { a, b } | LinkGeom::Orifice { a, b } | LinkGeom::Turbo { a, b, .. } => vec![*a, *b],
        }
    };
    let mut link_of: HashMap<End, usize> = HashMap::new();
    for (i, l) in geom.links.iter().enumerate() {
        for e in ports_of(l) {
            link_of.insert(e, i);
        }
    }
    let exhaust = |p: usize| geom.pipes.get(p).is_some_and(|p| p.exhaust);
    let mut hubs: Vec<Hub> = Vec::new();
    let mut hub_of: Vec<Option<usize>> = vec![None; geom.links.len()];
    let add = |hubs: &mut Vec<Hub>, kind: HubKind, ex: bool| {
        hubs.push(Hub { kind, ends: Vec::new(), exhaust: ex, depth: usize::MAX, ports: None, body: Vec::new(), element: None });
        hubs.len() - 1
    };
    let mut pipes: Vec<Option<RoutedPipe>> = vec![None; geom.pipes.len()];
    let mut in_head = vec![false; geom.pipes.len()];
    // Head flanges, with the ports cast in the head.
    for (i, l) in geom.links.iter().enumerate() {
        let LinkGeom::Valves { cylinder, exhaust: ex, port: (p, right) } = l else { continue };
        let Some(pg) = geom.pipes.get(*p) else { continue };
        let site_p = (site.port)(*cylinder, *ex);
        let h = add(&mut hubs, HubKind::Flange { cylinder: *cylinder, exhaust: *ex }, *ex);
        hubs[h].depth = 0;
        hubs[h].ports = Some(Vec::new());
        let far = link_of.get(&(*p, !*right)).copied();
        let passes = far.is_some_and(|f| matches!(&geom.links[f], LinkGeom::Junction { ports } if ports.len() == 2));
        if pg.head_port && passes {
            in_head[*p] = true;
            let ((a, da), (b, db)) = (site_p.seat, site_p.flange);
            let len = pg.length as f32;
            let mut path = hermite(a, da, b, db, len, 48);
            if *right {
                path.reverse();
            }
            pipes[*p] = Some(RoutedPipe { s: arc_fractions(&path), length_error: length(&path) / len.max(1e-6) - 1.0, path, d: [pg.d_left as f32, pg.d_right as f32], exhaust: *ex, head_port: true });
            hub_of[far.unwrap()] = Some(h);
            hub_of[i] = Some(h);
        } else {
            hub_of[i] = Some(h);
        }
    }
    let mut volume_hub: HashMap<usize, usize> = HashMap::new();
    let mut turbo_hub: HashMap<usize, usize> = HashMap::new();
    for (i, l) in geom.links.iter().enumerate() {
        if hub_of[i].is_some() {
            continue;
        }
        let ex = ports_of(l).first().is_some_and(|e| exhaust(e.0));
        hub_of[i] = match l {
            LinkGeom::Volume { volume, .. } => Some(*volume_hub.entry(*volume).or_insert_with(|| add(&mut hubs, HubKind::Volume(*volume), ex))),
            LinkGeom::Turbo { turbo, .. } if geom.turbos.len() > *turbo => Some(*turbo_hub.entry(*turbo).or_insert_with(|| add(&mut hubs, HubKind::Turbo(*turbo), true))),
            LinkGeom::Open { .. } => Some(add(&mut hubs, HubKind::Open, ex)),
            LinkGeom::Closed { .. } => Some(add(&mut hubs, HubKind::Closed, ex)),
            LinkGeom::Junction { ports } if ports.len() != 2 => Some(add(&mut hubs, HubKind::Junction, ex)),
            _ => None,
        };
    }
    // Chains: walk every pipe end that sits on a hub.
    let mut chains: Vec<Chain> = Vec::new();
    let mut used = in_head.clone();
    for (i, l) in geom.links.iter().enumerate() {
        let Some(h0) = hub_of[i] else { continue };
        for (k0, start) in ports_of(l).into_iter().enumerate() {
            if start.0 >= geom.pipes.len() || used[start.0] {
                continue;
            }
            let role = |l: &LinkGeom, k: usize| if let LinkGeom::Turbo { turbine, .. } = l { if *turbine { k } else { 2 + k } } else { 0 };
            let mut c = Chain { hubs: [Some(h0), None], role: [role(l, k0), 0], ..Chain::default() };
            let mut e = start;
            // Places where something larger sits on the pipe.
            let mut bumps: Vec<(f32, f32, f32)> = Vec::new();
            loop {
                let p = &geom.pipes[e.0];
                used[e.0] = true;
                c.pipes.push(e);
                let wall = p.wall_thickness.max(0.001) as f32;
                let (d0, d1) = (pipe_d(geom, e), pipe_d(geom, (e.0, !e.1)));
                let s0 = c.len;
                c.radii.push((s0, 0.5 * d0 + wall));
                c.len += (p.length as f32).max(0.002);
                c.radii.push((c.len - 1e-5, 0.5 * d1 + wall));
                // Silencers: canisters around the perforated part of the straight core, with their
                // shell volume.
                let l = (p.length as f32).max(0.002);
                let r = 0.5 * d0.max(d1) + wall;
                let mut cans: Vec<(f32, f32, f32)> = Vec::new();
                for sil in geom.silencers.iter().filter(|q| q.pipe == e.0) {
                    let Some(v) = sil.shell else { continue };
                    let (a, b) = ((sil.range.0 as f32).clamp(0.0, l), (sil.range.1 as f32).clamp(0.0, l));
                    let (a, b) = if e.1 { (l - b, l - a) } else { (a, b) };
                    let h = 0.5 * (b - a).max(0.02);
                    let shell = silencer_radius(geom.volumes.get(v).map(|v| v.1 as f32).unwrap_or(1e-3), r, h);
                    c.straight.push((s0 + a, s0 + b));
                    c.inline.push((ElementKind::Silencer { volume: v }, s0 + 0.5 * (a + b), 2.0 * shell, h));
                    cans.push((a, b, shell));
                }
                if !cans.is_empty() {
                    cans.sort_by(|x, y| x.0.total_cmp(&y.0));
                    let last = c.radii.pop().unwrap();
                    for (a, b, shell) in cans {
                        c.radii.extend([(s0 + a, shell), (s0 + b, shell)]);
                    }
                    c.radii.push(last);
                }
                let far = (e.0, !e.1);
                let Some(&li) = link_of.get(&far) else { break };
                if let Some(h) = hub_of[li] {
                    let k = ports_of(&geom.links[li]).iter().position(|&q| q == far).unwrap_or(0);
                    c.hubs[1] = Some(h);
                    c.role[1] = role(&geom.links[li], k);
                    break;
                }
                let Some(&next) = ports_of(&geom.links[li]).iter().find(|&&q| q != far) else { break };
                if next.0 >= geom.pipes.len() || used[next.0] {
                    break;
                }
                let d = d1.max(pipe_d(geom, next));
                let item = match &geom.links[li] {
                    // Radius taken by each around the duct, beyond the bore.
                    // The slide of a carburettor is its throttle.
                    LinkGeom::Throttle { .. } if geom.carburettors.iter().any(|k| [e.0, next.0].contains(&k.outlet.0)) => None,
                    LinkGeom::Throttle { .. } => Some((ElementKind::Throttle, 0.45 * d)),
                    LinkGeom::Filter { .. } => Some((ElementKind::Filter, 0.55 * d)),
                    LinkGeom::Orifice { .. } => Some((ElementKind::Orifice, 0.5 * d)),
                    _ => None,
                };
                if let Some((kind, half)) = item {
                    // Room to the vessels before and after.
                    let after = geom.pipes[next.0].length as f32;
                    let next_far = link_of.get(&(next.0, !next.1)).is_some_and(|&i| hub_of[i].is_some());
                    let room = c.len.min(if next_far { after } else { f32::MAX });
                    let half = half.min((room - 0.012) / if matches!(kind, ElementKind::Filter) { 1.8 } else { 1.15 }).max(0.010);
                    // Straight through it, and all the way to a vessel close by.
                    let near = 1.6 * d + half;
                    let a = if c.len < near { 0.0 } else { c.len - 1.2 * half };
                    c.straight.push((a, c.len + if next_far && after < near { after } else { 1.2 * half }));
                    c.inline.push((kind, c.len, d, half));
                    let (reach, body) = match kind { ElementKind::Filter => (0.95 * d + 0.006, 1.75 * half), _ => (0.5 * d + 0.014, half) };
                    bumps.push((c.len - body, c.len + body, reach));
                }
                e = next;
            }
            for k in &geom.carburettors {
                let mut s = 0.0;
                let mut span: Option<(f32, f32)> = None;
                for &(p, _) in &c.pipes {
                    let l = (geom.pipes[p].length as f32).max(0.002);
                    if p == k.inlet.0 || p == k.outlet.0 {
                        span = Some((span.map_or(s, |x| x.0), s + l));
                    }
                    s += l;
                }
                if let Some((a, b)) = span {
                    // A stub too short to bend before the engine or the airbox.
                    let near = |rest: f32| if rest < 0.03 { rest } else { 0.008 };
                    c.straight.push((a - near(a), b + near(c.len - b)));
                    c.level = span;
                    bumps.push((a + 0.002, b - 0.002, 0.5 * geom.pipes[k.inlet.0].d_left.max(geom.pipes[k.inlet.0].d_right) as f32 + 0.020));
                }
            }
            for (a, b, r) in bumps {
                let old = c.clone();
                c.radii.retain(|x| x.0 < a || x.0 > b);
                c.radii.extend([(a - 1e-4, old.radius(a - 1e-4)), (a, r.max(old.radius(a))), (b, r.max(old.radius(b))), (b + 1e-4, old.radius(b + 1e-4))]);
                c.radii.sort_by(|x, y| x.0.total_cmp(&y.0));
            }
            let id = chains.len();
            for (b, h) in c.hubs.into_iter().enumerate() {
                if let Some(h) = h {
                    hubs[h].ends.push((id, b == 1));
                    if let (HubKind::Flange { cylinder, exhaust }, Some(ports)) = (hubs[h].kind, hubs[h].ports.as_mut()) {
                        ports.push((site.port)(cylinder, exhaust).flange);
                    }
                }
            }
            chains.push(c);
        }
    }
    // Distance to the head in chains.
    loop {
        let mut changed = false;
        for c in &chains {
            if let [Some(a), Some(b)] = c.hubs {
                for (a, b) in [(a, b), (b, a)] {
                    if hubs[a].depth != usize::MAX && hubs[a].depth + 1 < hubs[b].depth {
                        hubs[b].depth = hubs[a].depth + 1;
                        changed = true;
                    }
                }
            }
        }
        if !changed {
            break;
        }
    }
    let centre = (site.bounds.0 + site.bounds.1) * 0.5;
    // An intake with a plenum can go round the engine either way: worth trying both.
    let caps: &[Option<usize>] = if geom.cylinders.len() < 2 { &[None] } else { &[None, Some(0), Some(1)] };
    // The placement is a search of many small choices: when a pipe misses its length, a little more
    // room around the engine leads to other ones.
    let wider: Vec<Site> = [0.0f32, 0.004, 0.008, 0.013, 0.020, 0.030]
        .iter()
        .map(|&m| Site { port: site.port, obstacles: site.obstacles.iter().map(|o| Obstacle { inv: o.inv, lo: o.lo - Vec3::splat(m), hi: o.hi + Vec3::splat(m) }).collect(), bounds: site.bounds })
        .collect();
    let mut best: Option<(f32, Placer)> = None;
    for site in &wider {
        let ways: Vec<(f32, Placer)> = std::thread::scope(|s| {
            let runs: Vec<_> = caps
                .iter()
                .map(|&cap| {
                    let mut p = Placer { geom, site, hubs: hubs.clone(), chains: chains.clone(), elements: Vec::new(), mouths: Vec::new(), centre, cap };
                    s.spawn(move || (settle(&mut p), p))
                })
                .collect();
            runs.into_iter().filter_map(|r| r.join().ok()).collect()
        });
        for w in ways {
            if best.as_ref().is_none_or(|b| w.0 < b.0) {
                best = Some(w);
            }
        }
        let worst = best.iter().flat_map(|b| &b.1.chains).filter_map(|c| c.path.as_ref().map(|p| (length(p) / c.len.max(1e-3) - 1.0).abs())).fold(0.0, f32::max);
        if worst < 0.015 {
            break;
        }
    }
    let Some((_, pl)) = best else { return Layout::default() };
    let mut pl = pl;
    // Cut the chains back into pipes and put the elements that sit on them.
    let mut elements = std::mem::take(&mut pl.elements);
    for c in &pl.chains {
        let Some(path) = &c.path else { continue };
        let s = arc_fractions(path);
        let real = length(path);
        let mut a = 0.0f32;
        for &(p, rev) in &c.pipes {
            let g = &geom.pipes[p];
            let b = a + (g.length as f32).max(0.002) / c.len;
            let mut pts = vec![at(path, &s, a)];
            pts.extend(path.iter().zip(&s).filter(|x| *x.1 > a + 1e-4 && *x.1 < b - 1e-4).map(|x| *x.0));
            pts.push(at(path, &s, b.min(1.0)));
            if rev {
                pts.reverse();
            }
            pipes[p] = Some(RoutedPipe { s: arc_fractions(&pts), path: pts, d: [g.d_left as f32, g.d_right as f32], exhaust: g.exhaust, head_port: false, length_error: real / c.len - 1.0 });
            a = b;
        }
        for &(kind, x, d, half) in &c.inline {
            let f = x / c.len;
            let e = half / c.len;
            let u = (at(path, &s, (f + e).min(1.0)) - at(path, &s, (f - e).max(0.0))).normalize_or(Vec3::X);
            let up = if u.z.abs() > 0.8 { Vec3::X } else { Vec3::Z };
            elements.push(Element { kind, frame: frame(at(path, &s, f), u, up), half: Vec3::new(0.5 * d, 0.5 * d, half), exhaust: c.pipes.first().is_some_and(|p| exhaust(p.0)), ports: Vec::new() });
        }
    }
    let mut mouths = Vec::new();
    for h in &pl.hubs {
        if h.kind == HubKind::Open && let (Some(p), Some(&e)) = (&h.ports, h.ends.first()) {
            mouths.push((p[0].0, -p[0].1, pl.end_d(e).0));
        }
    }
    Layout { pipes, elements, mouths }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scene::EngineScene;
    use sim_core::engine::{Engine, EngineConfig};

    /// Turbochargers fitted to an atmospheric engine find their places.
    #[test]
    fn added_turbochargers_are_placed() {
        for (name, count) in [("inline4_4t_si", 1), ("v8_4t_si", 2)] {
            let path = format!("{}/../../presets/{name}.toml", env!("CARGO_MANIFEST_DIR"));
            let mut c = EngineConfig::load(&path).expect("preset");
            sim_core::engine::conversion::add_turbos(&mut c, count).expect("turbo");
            let g = Engine::new(c, 300.0).expect("engine").geometry();
            let s = EngineScene::new(&g);
            for (i, p) in s.layout.pipes.iter().enumerate() {
                let p = p.as_ref().unwrap_or_else(|| panic!("{name}: {} not placed", g.pipes[i].name));
                assert!(p.path.iter().all(|q| q.is_finite()) && p.length_error.abs() < 0.05, "{name}: {} is {:+.1} % long", g.pipes[i].name, 100.0 * p.length_error);
            }
        }
    }

    /// Layout checks on one preset: simulated lengths and volumes, clearances, clean meshes.
    fn check(name: &str) {
        let path = format!("{}/../../presets/{name}.toml", env!("CARGO_MANIFEST_DIR"));
        let e = Engine::new(EngineConfig::load(&path).expect("preset"), 300.0).expect("engine");
        let g = e.geometry();
        let s = EngineScene::new(&g);
        let l = &s.layout;
        for (i, p) in l.pipes.iter().enumerate() {
            let p = p.as_ref().unwrap_or_else(|| panic!("{name}: {} not placed", g.pipes[i].name));
            assert!(p.path.iter().all(|q| q.is_finite()));
            // The tightest one, a throttle body of the V24, is 2.3 % long since the cams follow the real lift law.
            assert!(p.length_error.abs() < 0.025, "{name}: {} is {:+.1} % long", g.pipes[i].name, 100.0 * p.length_error);
            let drawn = length(&p.path) / g.pipes[i].length as f32 - 1.0;
            assert!(drawn.abs() < 0.03, "{name}: {} drawn {:+.1} %", g.pipes[i].name, 100.0 * drawn);
        }
        for el in &l.elements {
            let h = el.half;
            let ElementKind::Vessel { volume: Some(v), shape } = el.kind else { continue };
            let drawn = match shape {
                Shape::Merge { r0, r1 } => PI / 3.0 * 2.0 * h.z * (r0 * r0 + r0 * r1 + r1 * r1),
                Shape::Can => PI * h.x * h.x * 2.0 * h.z,
                Shape::Plenum => PI * h.x * h.x * (2.0 * h.z - 2.0 * h.x) + 4.0 / 3.0 * PI * h.x.powi(3),
                Shape::Box | Shape::Cooler => rounded_box_volume(h, BOX_ROUND * h.min_element()),
            };
            let real = g.volumes[v].1 as f32;
            // A small collector is at least as long as its pipes are wide.
            assert!((drawn / real - 1.0).abs() < 0.01 || matches!(shape, Shape::Merge { .. }) && drawn > real, "{name}: volume {}: {drawn} vs {real}", g.volumes[v].0);
        }
        // A collector goes on from the end of each of its pipes: same section, same direction.
        for el in l.elements.iter().filter(|e| matches!(e.kind, ElementKind::Vessel { shape: Shape::Merge { .. }, .. })) {
            for q in &el.ports {
                let (r, (u, v)) = (0.5 * q.d + q.wall, q.out.any_orthonormal_pair());
                let near: Vec<Vec3> = s.duct_surfaces().flat_map(|m| &m.positions).copied().filter(|p| { let a = -(*p - q.pos).dot(q.out); a > 0.0005 && a < 0.007 && p.distance(q.pos) < 1.3 * r }).collect();
                let held = (0..24)
                    .filter(|&k| {
                        let a = std::f32::consts::TAU * k as f32 / 24.0;
                        let w = u * a.cos() + v * a.sin();
                        near.iter().any(|p| { let e = *p - q.pos; let e = e - q.out * e.dot(q.out); e.normalize_or_zero().dot(w) > 0.98 && (e.length() - r).abs() < 0.0012 })
                    })
                    .count();
                assert!(held >= 20, "{name}: collector open around a pipe of {:.0} mm: {held} of 24", q.d * 1000.0);
            }
        }
        // Pipes keep clear of one another away from their common ends.
        let mut worst = (0.0f32, 0, 0);
        let pts: Vec<Vec<(Vec3, f32)>> = l
            .pipes
            .iter()
            .map(|p| {
                let p = p.as_ref().unwrap();
                let n = 24;
                (0..n).map(|k| { let f = k as f32 / (n - 1) as f32; (at(&p.path, &p.s, f), 0.5 * (p.d[0] + (p.d[1] - p.d[0]) * f)) }).collect()
            })
            .collect();
        for i in 0..pts.len() {
            for j in i + 1..pts.len() {
                if g.pipes[i].head_port || g.pipes[j].head_port {
                    continue;
                }
                let ends = |k: usize| [pts[k][0].0, pts[k][23].0];
                let common = ends(i).into_iter().flat_map(|a| ends(j).map(|b| (a, a.distance(b)))).min_by(|a, b| a.1.total_cmp(&b.1)).unwrap();
                for &(p, r) in &pts[i] {
                    for &(q, t) in &pts[j] {
                        let near = common.1 < 3.0 * (r + t) && p.distance(common.0) < 4.5 * (r + t);
                        let pen = (r + t - p.distance(q)) / (r + t);
                        if !near && pen > worst.0 {
                            worst = (pen, i, j);
                        }
                    }
                }
            }
        }
        assert!(worst.0 < 0.15, "{name}: {} and {} overlap by {:.0} %", g.pipes[worst.1].name, g.pipes[worst.2].name, 100.0 * worst.0);
        for m in &s.meshes {
            assert!(m.normals.iter().all(|n| n.is_finite()) && m.positions.iter().all(|p| p.is_finite()));
            assert!(m.coords.is_empty() || m.coords.len() == m.positions.len());
        }
    }

    macro_rules! presets {
        ($($name:ident),*) => { $(#[test] fn $name() { check(stringify!($name)); })* };
    }
    presets!(inline2_4t_si, inline3_4t_si, inline6_4t_si, v2_4t_si, v6_4t_si, flat2_4t_si, flat4_4t_si, inline4_4t_si, inline4_4t_si_turbo, single_cylinder_2t_125_gp, single_cylinder_4t_diesel, single_cylinder_4t_si, single_cylinder_4t_si_carb, single_cylinder_4t_si_ducts, v8_4t_si, v12_4t_si, v24_4t_si);

    #[test]
    fn hermite_reaches_the_length_asked_for() {
        for len in [0.32f32, 0.45, 0.8] {
            let p = hermite(Vec3::ZERO, Vec3::X, Vec3::new(0.2, 0.2, 0.05), Vec3::Y, len, 200);
            assert!((length(&p) / len - 1.0).abs() < 1e-3);
        }
    }
}
