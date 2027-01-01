//! Castings around the timing drive: the block, the heads and their covers go on in front of the cylinders with the
//! sections they already have, around a tunnel for the belt, and a thin cover closes the front flush with their sides.
//! The shapes are illustrative **[S]**, after photographs of motorcycle engines.
//!
//! Outlines are drawn in the plane of the drive: (y, z) of the world.

use crate::engine_parts::{GAP, HeadPlan, bank};
use crate::mesh::Mesh;
use crate::scene::{Dims, bank_frame};
use crate::sdf::{Prim, Prism, Solid, outline_distance};
use crate::timing_parts::{self as tp, Layers};
use glam::{Mat4, Vec2, Vec3, Vec4};
use sim_core::engine::snapshot::EngineGeometry;
use std::sync::Arc;

/// A part that the tunnel goes through.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Part {
    /// Block, below the decks.
    Block,
    /// Head of a bank.
    Head(usize),
    /// Cover of a bank.
    Cover(usize),
}

/// Outline of a tunnel.
#[derive(Debug, Clone)]
pub struct Tunnel {
    /// Of its walls.
    pub outer: Arc<[Vec2]>,
    /// Of the room inside.
    pub inner: Arc<[Vec2]>,
}

/// The castings in front of the cylinders, places along the crankshaft in the world.
#[derive(Debug, Clone)]
pub struct Casing {
    /// Back wall, from the end of the crankcase to the tunnel.
    pub wall: [f32; 2],
    /// Joint with the front cover.
    pub joint: f32,
    /// Front face.
    pub front: f32,
    /// Tunnels.
    pub tunnels: Vec<Tunnel>,
    /// Screws of the front cover.
    pub bolts: Vec<Vec2>,
    /// Radius of their bosses.
    pub boss: f32,
    /// Radius of the crankshaft in the back wall, with its seal.
    pub crank: f32,
    /// The tunnel holds a chain in oil: it opens into the cam boxes.
    pub wet: bool,
    /// Radius of the opening of the front cover around the crankshaft.
    pub eye: f32,
    tilt: Vec<f32>,
    /// Lower end of the heads and of the covers.
    decks: [f32; 2],
    /// Scale of the parts.
    k: f32,
}

/// Leaves out the points of a closed outline that lie within `by` of the line through the others (Douglas and Peucker 1973).
fn simplified(l: &[Vec2], by: f32) -> Arc<[Vec2]> {
    fn run(l: &[Vec2], by: f32, out: &mut Vec<Vec2>) {
        let (a, b) = (l[0], l[l.len() - 1]);
        let u = (b - a).normalize_or_zero();
        let off = |p: Vec2| if u == Vec2::ZERO { p.distance(a) } else { (p - a).perp_dot(u).abs() };
        let far = (1..l.len() - 1).max_by(|&i, &j| off(l[i]).total_cmp(&off(l[j]))).filter(|&i| off(l[i]) > by);
        match far {
            Some(i) => {
                run(&l[..=i], by, out);
                run(&l[i..], by, out);
            }
            None => out.push(a),
        }
    }
    let mut closed = l.to_vec();
    closed.push(l[0]);
    let mut out = Vec::new();
    run(&closed, by, &mut out);
    out.into()
}

impl Casing {
    /// The castings around the timing drive of a head plan; `None` without one. `x1`: front of the crankcase; `crank`:
    /// radius of the crankshaft there.
    pub fn new(d: &Dims, plan: &HeadPlan, x1: f32, crank: f32) -> Option<Casing> {
        let (k, [plate, inside, front], edges, nose) = match (&plan.drive, &plan.chain) {
            (Some(t), _) => { let l = Layers::new(t); (t.k, [l.plate, l.inside, l.front], tp::edges(t, crank), tp::nose(t)) }
            (_, Some(c)) => { let l = c.layers(); (c.k, [l.plate, l.inside, l.front], c.edges(crank), c.nose()) }
            _ => return None,
        };
        let mut out = Casing {
            wall: [x1, x1 + plate],
            joint: x1 + inside,
            front: x1 + front,
            tunnels: Vec::new(),
            bolts: Vec::new(),
            boss: 0.0054 * k,
            crank: crank + tp::LIP * k,
            eye: nose + 0.0025 * k,
            wet: plan.chain.is_some(),
            tilt: d.tilt.clone(),
            decks: [d.deck + GAP, plan.rim],
            k,
        };
        for outer in edges {
            let inner = tp::inset(&outer, 0.0040 * k);
            out.tunnels.push(Tunnel { outer: simplified(&outer, 0.00002), inner: simplified(&inner, 0.00002) });
        }
        // The front wall of a chain is cast with the parts.
        if !out.wet {
            out.bolts = out.tunnels.iter().flat_map(|t| out.around(t)).collect();
        }
        Some(out)
    }

    /// Places of the screws around a tunnel, clear of the joints between the parts.
    fn around(&self, t: &Tunnel) -> Vec<Vec2> {
        let n = t.inner.len();
        let len: f32 = (0..n).map(|i| t.inner[i].distance(t.inner[(i + 1) % n])).sum();
        let step = len / (len / (0.085 * self.k)).round().max(6.0);
        let (mut run, mut next, mut out) = (0.0, 0.5 * step, Vec::<Vec2>::new());
        for i in 0..n {
            let (a, b) = (t.inner[i], t.inner[(i + 1) % n]);
            let l = a.distance(b);
            let side = -(b - a).normalize_or_zero().perp();
            let mut s = 0.0;
            while s < l {
                let p = a + (b - a) * (s / l) + side * 0.0046 * self.k;
                let free = self.tunnels.iter().chain([t]).all(|o| outline_distance(&o.inner, p) > 0.0042 * self.k) && out.iter().all(|o| o.distance(p) > 0.45 * step);
                if run + s >= next && free && self.joint_distance(p) > 1.35 * self.boss {
                    out.push(p);
                    next = run + s + step;
                }
                s += 0.001;
            }
            run += l;
        }
        out
    }

    /// A screw stands clear of the tunnels at the lateral place `x` and the height `z` of bank `k`.
    pub fn solid_at(&self, k: usize, x: f32, z: f32) -> bool {
        let across = Vec2::from_angle(self.tilt[k]);
        let p = across * x + across.perp() * z;
        self.tunnels.iter().all(|t| outline_distance(&t.outer, p) > 0.004 * self.k)
    }

    /// Distance to the nearest joint between two parts.
    fn joint_distance(&self, p: Vec2) -> f32 {
        let k = self.bank_of(p);
        let z = self.height(k, p);
        let valley = if self.tilt.len() > 1 && z > self.decks[0] { p.x.abs() } else { f32::MAX };
        self.decks.iter().map(|d| (z - d).abs()).fold(valley, f32::min)
    }

    /// Height over the crankshaft along the cylinders of bank `k`.
    fn height(&self, k: usize, p: Vec2) -> f32 {
        Vec2::new(-self.tilt[k].sin(), self.tilt[k].cos()).dot(p)
    }

    /// Bank on whose side of the engine a point is.
    fn bank_of(&self, p: Vec2) -> usize {
        (0..self.tilt.len()).max_by(|&a, &b| self.height(a, p).total_cmp(&self.height(b, p))).unwrap_or(0)
    }

    /// Part that holds a point of the plane.
    pub fn part_at(&self, p: Vec2) -> Part {
        let k = self.bank_of(p);
        match self.height(k, p) {
            z if z < self.decks[0] => Part::Block,
            z if z < self.decks[1] => Part::Head(k),
            _ => Part::Cover(k),
        }
    }

    /// Planes that bound a part, in the world.
    fn zone(&self, part: Part) -> Vec<Vec4> {
        let up = |k: usize| Vec3::new(0.0, -self.tilt[k].sin(), self.tilt[k].cos());
        let side = |k: usize| {
            // Up to the middle of the V, where the two banks meet.
            let s = -self.tilt[k].sin().signum();
            (self.tilt.len() > 1).then(|| Vec4::new(0.0, -s, 0.0, 0.0002))
        };
        let [head, cover] = self.decks;
        match part {
            Part::Block => (0..self.tilt.len()).map(|k| up(k).extend(GAP - head)).collect(),
            Part::Head(k) => [(-up(k)).extend(head), up(k).extend(-cover)].into_iter().chain(side(k)).collect(),
            Part::Cover(k) => [(-up(k)).extend(cover + 0.0008)].into_iter().chain(side(k)).collect(),
        }
    }

    /// World to the axes that a part is drawn in.
    fn frame(&self, part: Part) -> Mat4 {
        match part {
            Part::Block => Mat4::IDENTITY,
            Part::Head(k) | Part::Cover(k) => bank_frame(self.tilt[k], 0.0),
        }
    }

    /// Width of the shaft seals.
    pub fn lip(&self) -> f32 {
        tp::LIP * self.k
    }

    /// Place up to which the sections of the parts go on: in front of the front face, which is cut.
    pub fn reach(&self) -> f32 {
        self.front + 0.02
    }

    /// Adds the walls of the tunnels and the bosses of the screws to the solid of a part, and takes the room of the
    /// tunnels and what is in front of the joint away from it.
    pub fn open(&self, s: &mut Solid, part: Part) {
        let to = self.frame(part);
        let zone = self.zone(part);
        let back = to.inverse();
        for t in &self.tunnels {
            s.prisms.push(Prism { to, outline: t.outer.clone(), x: [self.wall[0] - 0.005 * self.k, self.reach()], clips: zone.clone() });
            s.pockets.push(Prism { to, outline: t.inner.clone(), x: [self.wall[1], self.reach() + 0.1], clips: Vec::new() });
        }
        for &p in self.bolts.iter().filter(|&&p| self.part_at(p) == part) {
            s.add.push(Prim::Cone { a: Vec3::new(self.wall[0], p.x, p.y), b: Vec3::new(self.reach(), p.x, p.y), ra: self.boss, rb: self.boss }.moved(back));
        }
        s.pockets.push(Prism { to, outline: everywhere(), x: [self.joint, 1e3], clips: Vec::new() });
    }

    /// Front walls that close what the solids `parts` leave open, from their outer shapes: that of the cover of a belt,
    /// in one piece, or that of the block and the heads, then those of the covers of the camshafts, for a chain.
    /// `bottom`: lower end of the block.
    pub fn fronts(&self, parts: &[(Part, &Solid)], bottom: f32, cell: f32) -> (Mesh, Vec<Mesh>) {
        if !self.wet {
            return (self.wall(parts, bottom, cell, None), Vec::new());
        }
        let (mut metal, mut covers) = (Mesh::default(), Vec::new());
        for p in parts {
            // Shaped with its neighbours: the front edge is rounded around the engine, not along the joints.
            let bank = |p: Part| match p { Part::Block => None, Part::Head(k) | Part::Cover(k) => Some(k) };
            let near: Vec<_> = parts.iter().filter(|o| bank(p.0).is_none() || bank(o.0).is_none() || bank(o.0) == bank(p.0)).copied().collect();
            let m = self.wall(&near, bottom, cell, Some(p.0));
            if matches!(p.0, Part::Cover(_)) { covers.push(m) } else { metal.append(&m) }
        }
        (metal, covers)
    }

    /// Front wall over `parts`, kept inside the planes of `only`.
    fn wall(&self, parts: &[(Part, &Solid)], bottom: f32, cell: f32, only: Option<Part>) -> Mesh {
        let mut s = Solid { blend: parts.iter().map(|p| p.1.blend).fold(0.0, f32::max), ..Default::default() };
        let (mut lo, mut hi) = (Vec3::MAX, Vec3::MIN);
        for (part, solid) in parts {
            let at = self.frame(*part);
            let reaches = |p: &&Prim| p.moved(at).bounds().1.x > self.joint + 0.001;
            s.add.extend(solid.add.iter().filter(reaches).map(|p| p.moved(at)));
            s.prisms.extend(solid.prisms.iter().map(|p| p.moved(at)));
        }
        for (a, b) in s.add.iter().map(Prim::bounds).chain(s.prisms.iter().map(Prism::bounds)) {
            (lo, hi) = (lo.min(a), hi.max(b));
        }
        let margin = Vec3::splat(0.5 * s.blend);
        s.within = Some(((lo - margin).with_x(self.joint - 0.001), (hi + margin).with_x(self.front + 0.002)));
        let cut = |x: [f32; 2], clips: Vec<Vec4>| Prism { to: Mat4::IDENTITY, outline: everywhere(), x, clips };
        s.pockets.push(cut([-1e3, self.joint + 0.0002], Vec::new()));
        s.pockets.push(cut([-1e3, 1e3], vec![Vec4::new(0.0, 0.0, 1.0, -bottom)]));
        for plane in only.into_iter().flat_map(|p| self.zone(p)) {
            s.pockets.push(cut([-1e3, 1e3], vec![-plane]));
        }
        // Front face, its edge rounded.
        let (c, h) = (0.5 * (lo + hi), 4.0 * (hi - lo));
        s.eased.push((Prim::Slab { inv: Mat4::from_translation(-Vec3::new(self.front + 1.0, c.y, c.z)), half: Vec3::new(1.0, h.y, h.z), round: 0.0 }, 0.013 * self.k));
        for &p in &self.bolts {
            s.plain.push(Prim::Cone { a: Vec3::new(self.joint + 0.0003, p.x, p.y), b: Vec3::new(self.front + 0.0003, p.x, p.y), ra: 0.9 * self.boss, rb: 0.9 * self.boss });
        }
        s.last.push(Prim::Cone { a: Vec3::X * (self.joint - 0.1), b: Vec3::X * (self.front + 0.1), ra: self.eye, rb: self.eye });
        s.mesh(cell, &[])
    }

    /// Strips of a gasket beside the tunnels, in the axes of bank `k`: `(lateral interval, x interval)`, `half` the half
    /// width of the joint about `e`.
    pub fn strips(&self, k: usize, z: f32, e: f32, half: f32) -> Vec<[f32; 2]> {
        let mut spans = vec![[e - half, e + half]];
        let across = Vec2::from_angle(self.tilt[k]);
        let up = across.perp();
        let cuts = |l: &[Vec2]| {
            let mut v: Vec<f32> = (0..l.len()).filter_map(|i| {
                let (a, b) = (l[i], l[(i + 1) % l.len()]);
                let (u, w) = (a.dot(up) - z, b.dot(up) - z);
                ((u < 0.0) != (w < 0.0)).then(|| a.lerp(b, u / (u - w)).dot(across))
            }).filter(|x| self.tilt.len() < 2 || self.bank_of(across * *x + up * z) == k).collect();
            v.sort_by(f32::total_cmp);
            v
        };
        for t in &self.tunnels {
            if let [a, .., b] = cuts(&t.outer)[..] {
                spans[0] = [spans[0][0].min(a), spans[0][1].max(b)];
            }
        }
        for t in &self.tunnels {
            if let [a, .., b] = cuts(&t.inner)[..] {
                spans = spans.into_iter().flat_map(|[u, v]| [[u, v.min(a)], [u.max(b), v]]).filter(|s| s[1] - s[0] > 0.001).collect();
            }
        }
        spans
    }
}

/// Outline around everything.
fn everywhere() -> Arc<[Vec2]> {
    const L: f32 = 1e2;
    [Vec2::new(-L, -L), Vec2::new(L, -L), Vec2::new(L, L), Vec2::new(-L, L)].into()
}

/// Front end of the sections of a bank along its −y axis: that of the castings, or of its own cylinders.
pub(crate) fn front_y(g: &EngineGeometry, k: usize, margin: f32, casing: Option<&Casing>) -> f32 {
    casing.map_or_else(|| -bank(g, k).2 - margin, |c| -c.reach())
}
