//! Shapes of a two-stroke engine: cylinder with its ports, transfer ducts and water jacket, crankcase split along the
//! crank axis, full-disc crankshaft, piston with a skirt that shuts the exhaust.
//!
//! Heights, widths, heights and corners of the ports are the simulated ones, so the piston uncovers them at the angles of the
//! calculation. Their places around the bore and every other shape are **[S]**, after photographs of water-cooled
//! reed-valve cylinders (square base, transfers wrapped around the liner and open at the foot, exhaust opposite the reeds).
//!
//! Frame of a cylinder: x lateral (exhaust towards `side`), z along the bore from the crank axis.

use crate::engine_parts::{EngineParts, FIT, GAP, HeadPlan, LINER, bank, bevelled, cone, plate, slab, split, split_ring, wells};
use crate::mesh::Mesh;
use crate::parts::{Detail, bolt, pose, ring};
use crate::scene::{Dims, bank_frame};
use crate::sdf::{Cavity, Jacket, Prim, Solid};
use glam::{Mat4, Vec2, Vec3};
use sim_core::engine::snapshot::{EngineGeometry, LinkGeom};
use sim_core::twostroke::PortKind;
use std::f32::consts::{PI, TAU};

/// Length of the intake passage from the liner to the face of the reed block, over the bore.
const STAND: f32 = 0.66;
/// Slope of the reed block: its duct comes down to the cylinder, rad.
const TILT: f32 = 0.36;
/// Slope of the exhaust passage, down and outwards, rad.
const FALL: f32 = 0.30;
/// Radial depth of a transfer duct, over the bore.
const DUCT: f32 = 0.16;
/// Metal between the liner and a transfer duct, over the bore.
const WEB: f32 = 0.045;
/// Half length of the chamber around the webs of a throw, over the bore.
const CHAMBER: f32 = 0.435;
/// Half width of the foot of the cylinder, over the bore.
const FOOT: f32 = 0.80;
/// Radius of the head and of the top of the cylinder, over the bore, beyond the liner.
const RIM: f32 = 0.40;
/// Places of the nuts of the foot along x and y, over the bore.
const STUD: f32 = 0.66;
/// Screws of the head, and their circle beyond the liner, over the bore.
const SCREWS: usize = 6;
const CIRCLE: f32 = 0.295;
/// Radius of these screws, m.
const SCREW: f32 = 0.0035;

/// An opening in the wall of the bore.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Window {
    /// What it feeds.
    pub kind: PortKind,
    /// Angle about the bore axis from the exhaust side, rad.
    pub angle: f32,
    /// Width (chord), m.
    pub width: f32,
    /// Lower and upper edges above the crank axis, m.
    pub z: [f32; 2],
    /// Radii of the lower and upper corners, m.
    pub round: [f32; 2],
}

impl Window {
    /// Shape of the opening between the radii `from` and `to`, in the frame `axis` of the bore.
    fn cut(&self, axis: Mat4, side: f32, from: f32, to: f32) -> [Prim; 3] {
        let f = axis * turn(side, self.angle);
        let h = 0.5 * self.width;
        let [lo, hi] = self.z;
        // One box for the corners of each edge, tall enough for them, and what is between.
        let [a, b] = self.round;
        [slab(f, Vec3::new(from, -h, lo), Vec3::new(to, h, lo + (2.11 * a).max(0.2 * (hi - lo))), a), slab(f, Vec3::new(from, -h, hi - (2.11 * b).max(0.2 * (hi - lo))), Vec3::new(to, h, hi), b), slab(f, Vec3::new(from, -h, lo + a), Vec3::new(to, h, hi - b), 0.0)]
    }
}

/// Rotation that takes +x to the angle `a` from the exhaust side.
fn turn(side: f32, a: f32) -> Mat4 {
    Mat4::from_rotation_z(if side < 0.0 { PI - a } else { a })
}

/// Height of the piston crown at top dead centre.
fn crown_tdc(d: &Dims) -> f32 {
    ((d.r + d.l).powi(2) - d.e * d.e).max(0.0).sqrt() + d.pin_to_crown
}

/// Depth under the crown from which the skirt is cut away on the intake side: it uncovers the inlet port at the simulated
/// place, and the port stays under the crown at bottom dead centre.
fn cutaway(g: &EngineGeometry, d: &Dims) -> Option<f32> {
    let p = g.two_stroke.as_ref()?.ports.iter().find(|p| p.kind == PortKind::Intake)?;
    Some((2.0 * d.r + p.height as f32 - p.open_at as f32).max(0.25 * d.b).min(d.pin_to_crown + d.skirt))
}

/// The openings of a cylinder, and what their widths were multiplied by to fit around the bore (1: they do).
pub fn windows(g: &EngineGeometry, d: &Dims) -> (Vec<Window>, f32) {
    let Some(t) = &g.two_stroke else { return (Vec::new(), 1.0) };
    let (rb, top) = (0.5 * d.b, crown_tdc(d));
    let list = |kind: PortKind| t.ports.iter().filter(move |p| p.kind == kind).flat_map(|p| std::iter::repeat_n(*p, p.count));
    let half = |w: f64, k: f32| (0.5 * w as f32 * k / rb).min(0.98).asin();
    // Bridges between two exhaust ports, beside the exhaust, between two transfers.
    let (rib, beside, between) = (0.07, 0.15, 0.13);
    let (exhaust, transfers): (Vec<_>, Vec<_>) = (list(PortKind::Exhaust).collect(), list(PortKind::Transfer).collect());
    let boost = (transfers.len() % 2 == 1).then(|| transfers[transfers.len() - 1]);
    let pairs: Vec<_> = transfers.chunks_exact(2).map(|p| p[0]).collect();
    let wide = |k: f32| exhaust.iter().map(|p| half(p.width, k)).sum::<f32>() + 0.5 * rib * exhaust.len().saturating_sub(1) as f32;
    let need = |k: f32| wide(k) + beside + pairs.iter().map(|p| 2.0 * half(p.width, k) + between).sum::<f32>() + boost.map_or(0.0, |p| half(p.width, k));
    let k = (0..60).map(|i| 1.0 - 0.015 * i as f32).find(|&k| need(k) <= PI).unwrap_or(0.1);
    let mut out = Vec::new();
    let mut put = |p: &sim_core::twostroke::Port, angle: f32| {
        let (h, lead, trail) = (p.height as f32, p.r_lead as f32, p.r_trail as f32);
        let (z, round) = match p.kind {
            PortKind::Intake => { let lo = top - p.open_at as f32 - cutaway(g, d).unwrap_or(0.0); ([lo, lo + h], [lead, trail]) }
            _ => { let hi = top - p.open_at as f32; ([hi - h, hi], [trail, lead]) }
        };
        let most = 0.47 * h.min(k * p.width as f32);
        out.push(Window { kind: p.kind, angle, width: k * p.width as f32, z, round: round.map(|r| r.clamp(0.0, most)) });
    };
    let mut row = |of: &[sim_core::twostroke::Port], middle: f32| {
        let all = of.iter().map(|p| 2.0 * half(p.width, k)).sum::<f32>() + rib * of.len().saturating_sub(1) as f32;
        let mut a = middle - 0.5 * all;
        for p in of {
            let h = half(p.width, k);
            put(p, a + h);
            a += 2.0 * h + rib;
        }
    };
    row(&exhaust, 0.0);
    row(&list(PortKind::Intake).collect::<Vec<_>>(), PI);
    let mut a = wide(k) + beside;
    for p in &pairs {
        let h = half(p.width, k);
        put(p, a + h);
        put(p, -a - h);
        a += 2.0 * h + between;
    }
    if let Some(p) = boost {
        put(&p, PI);
    }
    (out, k)
}

/// Height of the bosses of the screws of a head, over the bore.
const HEAD_BOSS: f32 = 0.26;
/// Thickness of the insert of a flat head, over the bore.
const INSERT: f32 = 0.05;

/// Joint between the crankcase and the cylinder, above the crank axis.
pub fn base(d: &Dims) -> f32 {
    case_radius(d) + 0.02 * d.b
}

/// Radius of the chamber in which the webs turn.
fn chamber_radius(d: &Dims) -> f32 {
    d.rc + 0.03 * d.b
}

fn case_radius(d: &Dims) -> f32 {
    chamber_radius(d) + 0.11 * d.b
}

/// Radius of the cylinder casting, around the transfer ducts.
fn outside(d: &Dims) -> f32 {
    0.5 * d.b + LINER + (WEB + DUCT + 0.075) * d.b
}

/// Radius of the top of the cylinder and of the head.
fn rim(d: &Dims) -> f32 {
    0.5 * d.b + LINER + RIM * d.b
}

/// Places of the screws of a head, from the bore axis: none over the exhaust.
fn head_screws(d: &Dims) -> impl Iterator<Item = Vec3> {
    let r = 0.5 * d.b + LINER + CIRCLE * d.b;
    (0..SCREWS).map(move |k| (Vec2::from_angle(TAU * (k as f32 + 0.5) / SCREWS as f32) * r).extend(0.0))
}

/// Side along y of the cylinder at `a` of bank `k` that has a side cover: opposite the water inlet, with no neighbour.
fn free_sides(g: &EngineGeometry, k: usize, a: f32) -> Vec<f32> {
    let of = bank(g, k).0;
    [-1.0f32].into_iter().filter(|y| !of.iter().any(|o| (o - a) * -y > 1e-4)).collect()
}

/// Lengths of a two-stroke: a piston longer than the stroke, for the exhaust to stay shut to the crankcase, webs that
/// fill the chamber under it, rolling bearings.
pub fn fit(g: &EngineGeometry, d: &mut Dims) {
    if g.two_stroke.is_none() {
        return;
    }
    let (b, r, l) = (d.b, d.r, d.l);
    let clear = d.deck - crown_tdc(d);
    (d.rp, d.rj, d.pl, d.tw) = (0.20 * b, 0.23 * b, 0.30 * b, 0.26 * b);
    let least = r + d.rp + 0.05 * b;
    d.skirt = (0.5 * b).min(l - r - least - 0.03 * b).max(0.2 * b);
    d.rc = (r + d.rp + 0.13 * b).min(l - r - d.skirt - 0.03 * b).max(least);
    d.pin_to_crown = (2.0 * r + 0.05 * b - d.skirt).max(0.30 * b);
    d.deck = crown_tdc(d) + clear;
    d.head_top = d.deck + d.roof_h + 0.55 * b;
    d.width = 2.0 * rim(d);
    let low = windows(g, d).0.iter().map(|w| w.z[0]).fold(f32::MAX, f32::min);
    d.bore_bottom = (((l - r).powi(2) - d.e * d.e).max(0.0).sqrt() - 0.15 * b).min(low - 0.05 * b).max(base(d) + 0.16 * b);
}

/// The engine with its cylinders far enough apart for their transfer ducts, their reed blocks and a sealed chamber each.
pub fn spread(g: &EngineGeometry) -> Option<EngineGeometry> {
    g.two_stroke.as_ref()?;
    let b = g.bore as f32;
    let bank = (2.0 * (0.5 + RIM) * b + 2.0 * LINER + 0.004).max(g.reed.as_ref().map_or(0.0, |r| 2.0 * crate::reed::outline(r).0 + 0.012));
    let mut k = 1.0f64;
    for (i, p) in g.cylinders.iter().enumerate() {
        for q in &g.cylinders[..i] {
            let gap = (p.axial - q.axial).abs();
            if gap > 1e-6 {
                k = k.max(f64::from(if p.bank == q.bank { bank } else { 1.24 * b }) / gap);
            }
        }
    }
    (k > 1.0).then(|| { let mut g = g.clone(); g.cylinders.iter_mut().for_each(|c| c.axial *= k); g })
}

/// Ends of the passage of one side of a cylinder: `(seat, axis, flange, outwards)`, as [`crate::engine_parts::port_ends`].
pub fn port_ends(g: &EngineGeometry, d: &Dims, side: f32, exhaust: bool) -> (Vec3, Vec3, Vec3, Vec3) {
    let lat = if exhaust { side } else { -side };
    let c = Vec3::X * d.e;
    if !exhaust && g.reed.is_some() {
        let (from, out) = intake_axis(g, d, side);
        return (c + from, out, c + from + out * (STAND * d.b + crate::reed::DEPTH), out);
    }
    let (from, out, l) = round_axis(g, d, lat, exhaust);
    (c + from, out, c + from + out * l, out)
}

/// Axis of the reed block, from the bore axis: where it meets the liner, and its direction, up and outwards.
fn intake_axis(g: &EngineGeometry, d: &Dims, side: f32) -> (Vec3, Vec3) {
    (Vec3::new(-side * (0.5 * d.b + LINER), 0.0, passage_height(g, d, false)), Vec3::new(-side * TILT.cos(), 0.0, TILT.sin()))
}

/// Frame of a duct along `out` from `from`: x along the crankshaft.
fn along(from: Vec3, out: Vec3) -> Mat4 {
    let x = Vec3::Y;
    Mat4::from_cols(x.extend(0.0), out.cross(x).extend(0.0), out.extend(0.0), from.extend(1.0))
}

/// Axis of a round passage towards `lat`, from the bore axis: where it meets the liner, its direction and its length to
/// its flange. That of the exhaust goes down.
fn round_axis(g: &EngineGeometry, d: &Dims, lat: f32, exhaust: bool) -> (Vec3, Vec3, f32) {
    let fall = if exhaust { FALL } else { 0.0 };
    let from = 0.5 * d.b + LINER;
    (Vec3::new(lat * from, 0.0, passage_height(g, d, exhaust)), Vec3::new(lat * fall.cos(), 0.0, -fall.sin()), (outside(d) + 0.14 * d.b - from) / fall.cos())
}

/// On an engine whose carburettors breathe each through pipes joined end to end, stands these straight in line with the
/// reed blocks, as on a racing engine. Other intakes keep their layout.
pub fn straighten_intake(layout: &mut crate::route::Layout, g: &EngineGeometry) {
    if g.two_stroke.is_none() || g.carburettors.is_empty() {
        return;
    }
    let ends = |layout: &crate::route::Layout, (p, right): (usize, bool)| layout.pipes[p].as_ref().map(|r| { let (a, b) = (r.path[0], r.path[r.path.len() - 1]); if right { (b, a) } else { (a, b) } });
    for l in &g.links {
        let LinkGeom::Valves { exhaust: false, port, .. } = l else { continue };
        // Pipes from the cylinder to the open end, each with its end nearest the cylinder.
        let (mut line, mut open) = (vec![*port], false);
        while line.len() <= g.pipes.len() {
            let (p, near) = line[line.len() - 1];
            let far = (p, !near);
            let next = g.links.iter().find_map(|l| match l {
                LinkGeom::Junction { ports } if ports.len() == 2 => (ports[0] == far).then_some(ports[1]).or((ports[1] == far).then_some(ports[0])),
                LinkGeom::Throttle { a, b } => (*a == far).then_some(*b).or((*b == far).then_some(*a)),
                LinkGeom::Open { port } if *port == far => { open = true; None }
                _ => None,
            });
            let Some(next) = next else { break };
            line.push(next);
        }
        if !open {
            continue;
        }
        let first = layout.pipes[line[0].0].as_ref().filter(|r| r.path.len() > 1).map(|r| if line[0].1 { r.path[r.path.len() - 2] } else { r.path[1] });
        let (Some((mut at, _)), Some((_, old)), Some(next)) = (ends(layout, line[0]), ends(layout, line[line.len() - 1]), first) else { continue };
        if line.iter().any(|&(p, _)| layout.pipes[p].is_none()) {
            continue;
        }
        let out = (next - at).normalize_or(Vec3::Z);
        for &(p, right) in &line {
            let Some(r) = layout.pipes[p].as_mut() else { continue };
            let len = g.pipes[p].length as f32;
            r.s = (0..24).map(|k| k as f32 / 23.0).collect();
            r.path = r.s.iter().map(|&s| at + out * len * if right { 1.0 - s } else { s }).collect();
            r.length_error = 0.0;
            at += out * len;
        }
        if let Some(m) = layout.mouths.iter_mut().find(|m| m.0.distance(old) < 0.01) {
            (m.0, m.1) = (at, out);
        }
    }
}

/// Height of the middle of the ports of a side.
fn passage_height(g: &EngineGeometry, d: &Dims, exhaust: bool) -> f32 {
    let kind = if exhaust { PortKind::Exhaust } else { PortKind::Intake };
    let (lo, hi) = windows(g, d).0.iter().filter(|w| w.kind == kind).fold((f32::MAX, f32::MIN), |(l, h), w| (l.min(w.z[0]), h.max(w.z[1])));
    if lo < hi {
        return 0.5 * (lo + hi);
    }
    // Reeds straight on the crankcase, without a port: under the liner.
    if exhaust { d.deck - 0.9 * d.r } else { d.bore_bottom + 0.35 * d.b }
}

/// Liner with its windows (local: bore axis, deck at z = 0, exhaust towards +x).
pub fn liner(g: &EngineGeometry, d: &Dims) -> Mesh {
    let (rb, foot) = (0.5 * d.b, d.bore_bottom - d.deck);
    let ro = rb + LINER;
    let mut s = Solid::default();
    s.add.push(Prim::Cone { a: Vec3::Z * foot, b: Vec3::ZERO, ra: ro, rb: ro });
    s.cut.push(Prim::Cone { a: Vec3::Z * (foot - 0.01), b: Vec3::Z * 0.01, ra: rb, rb });
    let axis = Mat4::from_translation(Vec3::Z * -d.deck);
    s.cut.extend(windows(g, d).0.iter().flat_map(|w| w.cut(axis, 1.0, 0.5 * rb, ro + 0.004)));
    s.mesh(0.0008, &[])
}

/// Radius of the pipe of a side of the cylinders.
fn pipe_radius(g: &EngineGeometry, d: &Dims, side: bool) -> f32 {
    g.links.iter().find_map(|l| match l {
        LinkGeom::Valves { exhaust, port, .. } if *exhaust == side => g.pipes.get(port.0).map(|p| 0.5 * p.d_left.max(p.d_right) as f32),
        _ => None,
    }).unwrap_or(0.3 * d.b)
}

/// Half width, half height and corner radius of the intake passage at the liner.
fn mouth(g: &EngineGeometry, d: &Dims) -> [f32; 3] {
    let all = windows(g, d).0;
    let of = || all.iter().filter(|w| w.kind == PortKind::Intake);
    if of().next().is_none() {
        return [0.36 * d.b, 0.10 * d.b, 0.05 * d.b];
    }
    let y = of().map(|w| 0.5 * d.b * w.angle.sin().abs() + 0.5 * w.width).fold(0.0, f32::max);
    let (h, r) = of().map(|w| (0.5 * (w.z[1] - w.z[0]), w.round[0].min(w.round[1]))).fold((0.0f32, f32::MAX), |a, b| (a.0.max(b.0), a.1.min(b.1)));
    [y, h, r.min(0.95 * h)]
}

/// Hollows of a cylinder whose bore has the frame `axis`: exhaust, intake, then one per transfer duct.
fn passages(g: &EngineGeometry, d: &Dims, axis: Mat4, side: f32) -> Vec<Cavity> {
    let b = d.b;
    let ro = 0.5 * b + LINER;
    let all = windows(g, d).0;
    let mut out = Vec::new();
    for exhaust in [true, false] {
        let lat = if exhaust { side } else { -side };
        let r = pipe_radius(g, d, exhaust);
        let mut parts = Vec::new();
        for w in all.iter().filter(|w| (w.kind == PortKind::Exhaust) == exhaust && w.kind != PortKind::Transfer) {
            let round = exhaust || g.reed.is_none();
            parts.extend(w.cut(axis, side, 0.4 * b, ro + 0.01 * b));
            if round {
                // From the window to the round duct.
                let f = axis * turn(side, w.angle);
                let (hw, hh) = (0.5 * w.width, 0.5 * (w.z[1] - w.z[0]));
                let small = hw.min(hh);
                let from = f.transform_point3(Vec3::new(ro - 0.03 * b, 0.0, 0.5 * (w.z[0] + w.z[1])));
                let (from_wall, dir, l) = round_axis(g, d, lat, exhaust);
                let to = axis.transform_point3(from_wall + dir * l);
                parts.push(Prim::Loft { inv: along(from, (to - from).normalize()).inverse(), len: from.distance(to) + 0.004, ends: [[hw, hh, w.round[0].min(w.round[1]).min(0.98 * small)], [r, r, r]] });
            }
        }
        if !exhaust && let Some(reed) = &g.reed {
            let (hx, hz) = crate::reed::inner(reed);
            let (from, dir) = intake_axis(g, d, side);
            let [w, h, round] = mouth(g, d);
            // Out of the window, then widening little by little to the cage.
            parts.push(Prim::Loft { inv: (axis * along(from - dir * 0.06 * b, dir)).inverse(), len: (STAND + 0.06) * b + 0.002, ends: [[w, h, round], [0.94 * hx, 0.85 * hz, 0.10 * b]] });
            if !all.iter().any(|w| w.kind == PortKind::Intake) {
                // Straight into the crankcase, under the liner.
                parts.push(slab(axis, Vec3::new((-side * 0.62 * b).min(0.0), -w, base(d) + 0.02 * b), Vec3::new((-side * 0.62 * b).max(0.0), w, d.bore_bottom - 0.01 * b), 0.03 * b));
            }
        }
        if !parts.is_empty() {
            out.push(Cavity { parts, blend: 0.05 * b, ..Default::default() });
        }
    }
    for w in all.iter().filter(|w| w.kind == PortKind::Transfer) {
        out.push(Cavity { parts: transfer(d, w, axis, side), blend: 0.035 * b, ..Default::default() });
    }
    out
}

/// A transfer duct: from the crankcase, under the liner, up along it and in through its window.
fn transfer(d: &Dims, w: &Window, axis: Mat4, side: f32) -> Vec<Prim> {
    let b = d.b;
    let f = axis * turn(side, w.angle);
    let (h, t) = (0.5 * w.width, DUCT * b);
    let r0 = 0.5 * b + LINER + WEB * b;
    let foot = base(d) - 0.08 * b;
    let mut parts = w.cut(axis, side, 0.4 * b, r0 + 0.6 * t).to_vec();
    parts.push(slab(f, Vec3::new(r0, -h, foot), Vec3::new(r0 + t, h, w.z[1] + 0.01 * b), 0.42 * t));
    parts.push(slab(f, Vec3::new(0.3 * b, -h, foot), Vec3::new(r0 + 0.6 * t, h, d.bore_bottom - 0.005 * b), 0.2 * t));
    parts
}

/// Way of the gas through a port, in the frame of the gas of a cylinder: bore axis at the deck, exhaust towards +x.
#[derive(Debug, Clone)]
pub struct Way {
    /// Centre line, the way the gas goes when the engine runs.
    pub line: Vec<Vec3>,
    /// Unit vector across the duct.
    pub across: Vec3,
    /// Half widths at each point of the line: along `across`, and at right angles, m.
    pub half: Vec<[f32; 2]>,
}

/// The ways of a cylinder: intake, transfers, exhaust.
pub fn ways(g: &EngineGeometry, d: &Dims) -> Vec<Way> {
    let b = d.b;
    let all = windows(g, d).0;
    // Free of the walls.
    let k = 0.86;
    let size = |exhaust: bool| {
        let of = all.iter().filter(|w| w.kind == if exhaust { PortKind::Exhaust } else { PortKind::Intake });
        let (y, h) = of.fold((0.0f32, 0.0f32), |(y, h), w| (y.max((0.5 * b * (w.angle.sin().abs())) + 0.5 * w.width), h.max(0.5 * (w.z[1] - w.z[0]))));
        if y > 0.0 { [k * y, k * h] } else { [k * 0.36 * b, k * 0.07 * b] }
    };
    let end = |exhaust: bool| {
        let r = k * pipe_radius(g, d, exhaust);
        [r, r]
    };
    let (zi, ze) = (passage_height(g, d, false) - d.deck, passage_height(g, d, true) - d.deck);
    let (wall, fall, l) = round_axis(g, d, 1.0, true);
    let fe = outside(d) + 0.14 * b;
    // Without a port, the reeds open under the liner.
    let low = if all.iter().any(|w| w.kind == PortKind::Intake) { zi } else { 0.5 * (base(d) + d.bore_bottom) - d.deck };
    let inside = [Vec3::new(-0.45 * b, 0.0, low), Vec3::new(-0.25 * b, 0.0, low)];
    let (line, half) = if let Some(reed) = &g.reed {
        let (hx, hz) = crate::reed::inner(reed);
        let (from, dir) = intake_axis(g, d, 1.0);
        let at = |l: f32| from + dir * l - Vec3::Z * d.deck;
        // Narrow through the petals.
        (vec![at(STAND * b + crate::reed::DEPTH), at(STAND * b + 0.7 * crate::reed::DEPTH), at(STAND * b), at(0.4 * STAND * b), at(0.02 * b), inside[0], inside[1]], vec![end(false), [0.75 * hx, 0.45 * hz], [0.8 * hx, 0.6 * hz], [0.55 * (size(false)[0] + 0.5 * hx), size(false)[1]], size(false), size(false), size(false)])
    } else {
        (vec![Vec3::new(-fe, 0.0, zi), Vec3::new(-0.5 * b - LINER, 0.0, 0.5 * (zi + low)), inside[0], inside[1]], vec![end(false), size(false), size(false), size(false)])
    };
    let mut out = vec![Way { line, across: Vec3::Y, half }];
    for w in all.iter().filter(|w| w.kind == PortKind::Transfer) {
        let f = Mat4::from_translation(Vec3::Z * -d.deck) * turn(1.0, w.angle);
        let r = 0.5 * b + LINER + (WEB + 0.5 * DUCT) * b;
        let (lo, mid) = (0.5 * (base(d) + d.bore_bottom), 0.5 * (w.z[0] + w.z[1]));
        let corners = [Vec3::new(0.40 * b, 0.0, lo), Vec3::new(r, 0.0, lo), Vec3::new(r, 0.0, mid), Vec3::new(0.47 * b, 0.0, mid)];
        let mut line = vec![corners[0]];
        for i in 1..3 {
            let (p, q, n) = (corners[i - 1], corners[i], corners[i + 1]);
            let bend = |o: Vec3| q + (o - q).normalize() * (0.10 * b).min(0.45 * o.distance(q));
            let (a, c) = (bend(p), bend(n));
            line.extend((0..=6).map(|k| { let t = k as f32 / 6.0; a.lerp(q, t).lerp(q.lerp(c, t), t) }));
        }
        line.push(corners[3]);
        let half = [k * 0.5 * w.width, k * 0.5 * (DUCT * b).min(w.z[1] - w.z[0])];
        out.push(Way { half: vec![half; line.len()], line: line.into_iter().map(|p| f.transform_point3(p)).collect(), across: f.transform_vector3(Vec3::Y) });
    }
    out.push(Way {
        line: vec![Vec3::new(0.44 * b, 0.0, ze), wall - Vec3::Z * d.deck, wall + fall * l - Vec3::Z * d.deck],
        across: Vec3::Y,
        half: vec![size(true), size(true), end(true)],
    });
    out
}

/// Middle of the water around the liner: distance from the bore axis.
fn water_radius(d: &Dims) -> f32 {
    0.5 * (0.5 * d.b + LINER + outside(d))
}

/// Foot of the water around a cylinder: over the transfers, between which only slits would be left.
fn water_floor(g: &EngineGeometry, d: &Dims) -> f32 {
    windows(g, d).0.iter().filter(|w| w.kind == PortKind::Transfer).map(|w| w.z[1]).fold(d.bore_bottom, f32::max) + 0.05 * d.b
}

/// Water connections, in the frame of a bank: `(inner end, outer end)` of the inlet of a cylinder, over its transfers, and
/// of the outlet of its head.
fn water_ends(g: &EngineGeometry, d: &Dims, side: f32, a: f32) -> [(Vec3, Vec3); 2] {
    let b = d.b;
    let z = (water_floor(g, d) + 0.15 * b).min(d.deck - 0.26 * b);
    let c = Vec3::new(d.e, -a, 0.0);
    let u = turn(side, 1.25).transform_vector3(Vec3::X);
    // The outlet of the head goes out and up, on the side of the exhaust.
    let v = turn(side, 0.5).transform_vector3(Vec3::X);
    let (zh, rise) = (d.deck + GAP + d.roof_h + 0.17 * b, 0.30 * b);
    [(c + u * water_radius(d) + Vec3::Z * z, c + u * (outside(d) + 0.09 * b) + Vec3::Z * z), (c + v * 0.62 * b + Vec3::Z * zh, c + v * 1.02 * b + Vec3::Z * (zh + rise))]
}

/// Holes of the water through the joint between a cylinder and its head.
fn water_holes(d: &Dims, a: f32) -> impl Iterator<Item = Vec3> {
    let (r, c) = (water_radius(d), Vec3::new(d.e, -a, d.deck));
    // Between the screws, by twos.
    (0..2 * SCREWS).map(move |k| c + (Vec2::from_angle(TAU * ((k / 2) as f32 + if k % 2 == 0 { -0.17 } else { 0.17 }) / SCREWS as f32) * r).extend(0.0))
}

/// The cylinder at the axial place `a` of a bank, in the frame of the bank.
fn barrel(g: &EngineGeometry, d: &Dims, side: f32, a: f32, free: &[f32]) -> Solid {
    let b = d.b;
    let c = Vec3::new(d.e, -a, 0.0);
    let axis = Mat4::from_translation(c);
    let (id, z0, ro) = (Mat4::IDENTITY, base(d) + GAP, outside(d));
    let up = |z: f32| c + Vec3::Z * z;
    let mut s = Solid { blend: 0.075 * b, ..Default::default() };
    // A smooth casting, wider at the head.
    s.add.push(cone(id, up(z0), up(d.deck), ro, if g.air_cooled { ro } else { rim(d) }));
    // Square foot and top.
    s.add.extend(square(axis, FOOT * b, z0, z0 + 0.13 * b, 0.18 * b));
    if !g.air_cooled {
        // Collar machined at the joint, and side covers of the water jacket.
        s.add.push(cone(id, up(d.deck - 0.10 * b), up(d.deck), rim(d), rim(d)));
        for &y in free {
            let (at, u) = side_cover(g, d, side, a, y);
            for p in cover_screws(d, y).into_iter().chain([Vec3::ZERO]) {
                let r = if p == Vec3::ZERO { 0.31 * b } else { 0.085 * b };
                s.add.push(Prim::Cone { a: at + p - u * 0.45 * b, b: at + p, ra: r, rb: r });
            }
        }
        // Holes of the screws of the head: the water keeps clear of them.
        s.last.extend(head_screws(d).map(|p| cone(id, up(d.deck - 0.40 * b) + p, up(d.deck + 0.1) + p, SCREW + FIT, SCREW + FIT)));
    }
    let ears = if g.air_cooled { STUD } else { 0.0 };
    for (x, y) in corners().filter(|_| ears > 0.0) {
        let at = Vec3::new(x * ears * b, y * ears * b, 0.0);
        s.add.push(cone(id, up(d.deck - 0.36 * b) + at, up(d.deck) + at, 0.09 * b, 0.13 * b));
    }
    // Bosses of the nuts of the foot, that run up into the casting.
    for (x, y) in corners() {
        let at = Vec3::new(x * STUD * b, y * STUD * b, 0.0);
        s.add.push(cone(id, up(z0) + at, up(z0 + 0.15 * b) + at, 0.13 * b, 0.12 * b));
    }
    // Flange of the exhaust and face of the reeds.
    let mut trims = Vec::new();
    let mut boss = |s: &mut Solid, lat: f32, exhaust: bool| {
        let r = pipe_radius(g, d, exhaust);
        let (from, dir, l) = round_axis(g, d, lat, exhaust);
        let f = axis * along(from, dir);
        s.add.push(cone(f, Vec3::Z * -0.1 * b, Vec3::Z * l, r + 0.10 * b, r + 0.08 * b));
    for y in [-1.0f32, 1.0] {
        s.add.push(cone(f, Vec3::new(y * (r + 0.12 * b), 0.0, l - 0.10 * b), Vec3::new(y * (r + 0.12 * b), 0.0, l), 0.08 * b, 0.08 * b));
        }
        trims.push(cone(f, Vec3::Z * l, Vec3::Z * (l + 0.4 * b), r + 0.205 * b, r + 0.205 * b));
    };
    boss(&mut s, side, true);
    let mut face = None;
    if let Some(reed) = &g.reed {
        // Funnel up to the face of the reed block, and its flange.
        let (ox, oz) = crate::reed::outline(reed);
        let (from, dir) = intake_axis(g, d, side);
        let [w, h, _] = mouth(g, d);
        let f = axis * along(from, dir);
        s.add.push(Prim::Loft { inv: (f * Mat4::from_translation(Vec3::Z * -0.15 * b)).inverse(), len: (STAND + 0.15) * b, ends: [[w + 0.09 * b, h + 0.09 * b, 0.10 * b], [ox - 0.003, oz - 0.003, 0.10 * b]] });
        s.add.push(slab(f, Vec3::new(-ox, -oz, (STAND - 0.10) * b), Vec3::new(ox, oz, STAND * b), 0.03 * b));
        face = Some(slab(f, Vec3::new(-ox - 0.004, -oz - 0.004, STAND * b), Vec3::new(ox + 0.004, oz + 0.001, 3.0 * b), 0.0));
    } else if g.two_stroke.as_ref().is_some_and(|t| t.ports.iter().any(|p| p.kind == PortKind::Intake)) {
        boss(&mut s, -side, false);
    }
    // Flats of the side covers.
    for &y in free.iter().filter(|_| !g.air_cooled) {
        let (at, _) = side_cover(g, d, side, a, y);
        let (y0, y1) = (at.y, at.y + y * b);
        s.last.push(slab(id, Vec3::new(at.x - b, y0.min(y1), at.z - 0.6 * b), Vec3::new(at.x + b, y0.max(y1), at.z + 0.5 * b), 0.0));
    }
    if g.air_cooled {
        let (from, to) = (z0 + 0.30 * b, d.deck - 0.02 * b);
        let n = ((to - from) / (0.115 * b).clamp(0.0065, 0.011)) as usize;
        for i in 0..n {
            let z = from + (to - from) * (i as f32 + 0.5) / n as f32;
            let h = b * (0.92 + 0.10 * i as f32 / n as f32);
            s.add.push(slab(axis, Vec3::new(-h, -h, z - 0.0012), Vec3::new(h, h, z + 0.0012), 0.001));
        }
        s.blend = 0.012 * b;
    }
    // Room of the liner, open to the crankcase under it.
    let rl = 0.5 * b + LINER + FIT;
    s.cut.push(cone(id, up(z0 - 0.1), up(d.deck + 0.1), rl, rl));
    s.hollow = passages(g, d, axis, side);
    // Joint faces machined flat.
    let far = 3.0 * b;
    s.last.push(slab(axis, Vec3::new(-far, -far, z0 - b), Vec3::new(far, far, z0), 0.0));
    s.last.push(slab(axis, Vec3::new(-far, -far, d.deck), Vec3::new(far, far, d.deck + b), 0.0));
    s.last.extend(face);
    s.last.extend(trims);
    if !g.air_cooled {
        let [(p, q), _] = water_ends(g, d, side, a);
        s.add.push(Prim::Cone { a: p, b: q, ra: 0.13 * b, rb: 0.115 * b });
        s.jacket = Some(Jacket { within: cone(id, up(water_floor(g, d)), up(d.deck - 0.065 * b), rim(d), rim(d)), wall: 0.062 * b, blend: 0.03 * b });
        s.drill.push(Prim::Cone { a: p, b: q + (q - p), ra: 0.062 * b, rb: 0.062 * b });
        s.drill.extend(water_holes(d, a).map(|p| Prim::Cone { a: p - Vec3::Z * 0.12 * b, b: p + Vec3::Z * 0.1 * b, ra: 0.042 * b, rb: 0.042 * b }));
    }
    s
}

/// Square plate of half width `h` between two heights, its corners rounded in plan.
fn square(axis: Mat4, h: f32, z0: f32, z1: f32, corner: f32) -> Vec<Prim> {
    let e = (0.2 * (z1 - z0)).min(0.0015);
    let mut v = vec![slab(axis, Vec3::new(-h, corner - h, z0), Vec3::new(h, h - corner, z1), e), slab(axis, Vec3::new(corner - h, -h, z0), Vec3::new(h - corner, h, z1), e)];
    v.extend(corners().map(|(x, y)| { let c = Vec3::new(x * (h - corner), y * (h - corner), 0.0); Prim::Disc { a: axis.transform_point3(c + Vec3::Z * z0), b: axis.transform_point3(c + Vec3::Z * z1), r: corner, round: e } }));
    v
}

/// Middle of the side cover of the water jacket towards `y` and its outward normal, in the frame of the bank.
fn side_cover(g: &EngineGeometry, d: &Dims, side: f32, a: f32, y: f32) -> (Vec3, Vec3) {
    let z = (water_floor(g, d) + 0.10 * d.b).min(d.deck - 0.45 * d.b);
    (Vec3::new(d.e + side * 0.06 * d.b, y * (rim(d) + 0.03 * d.b) - a, z), Vec3::Y * y)
}

/// Its screws, from its middle: a trefoil.
fn cover_screws(d: &Dims, y: f32) -> Vec<Vec3> {
    (0..3).map(|k| Vec2::from_angle(TAU * k as f32 / 3.0 + 0.5 * y) * 0.33 * d.b).map(|p| Vec3::new(p.x, 0.0, p.y)).collect()
}

fn corners() -> impl Iterator<Item = (f32, f32)> {
    [(-1.0, -1.0), (-1.0, 1.0), (1.0, 1.0), (1.0, -1.0)].into_iter()
}

/// The head of a cylinder, in the frame of its bank.
fn head(g: &EngineGeometry, d: &Dims, plan: &HeadPlan, side: f32, a: f32) -> Solid {
    let b = d.b;
    let c = Vec3::new(d.e, -a, 0.0);
    let axis = Mat4::from_translation(c);
    let z0 = d.deck + GAP;
    let top = z0 + d.roof_h + 0.48 * b;
    let id = Mat4::IDENTITY;
    let up = |z: f32| c + Vec3::Z * z;
    let mut s = Solid { blend: 0.05 * b, ..Default::default() };
    if g.air_cooled {
        s.add.push(cone(id, up(z0), up(top), 0.72 * b, 0.45 * b));
        let n = ((top - z0) / (0.115 * b).clamp(0.0065, 0.011)) as usize;
        for i in 0..n {
            let z = z0 + (top - z0) * (i as f32 + 0.6) / n as f32;
            s.add.push(slab(axis, Vec3::new(-1.02 * b, -1.02 * b, z - 0.0012), Vec3::new(1.02 * b, 1.02 * b, z + 0.0012), 0.001));
        }
        s.blend = 0.012 * b;
    } else {
        // Machined rim, cone up to the plug, a boss for each screw.
        let r = rim(d);
        s.add.push(cone(id, up(z0), up(z0 + 0.09 * b), r, r));
        s.add.push(cone(id, up(z0 + 0.03 * b), up(z0 + d.roof_h + 0.38 * b), r - 0.03 * b, 0.42 * b));
        s.add.push(cone(id, up(z0), up(top), 0.31 * b, 0.27 * b));
        s.add.extend(head_screws(d).map(|p| cone(id, up(z0) + p, up(z0 + HEAD_BOSS * b) + p, 0.115 * b, 0.105 * b)));
        s.last.extend(head_screws(d).map(|p| cone(id, up(z0 - 0.1) + p, up(z0 + b) + p, SCREW + FIT, SCREW + FIT)));
    }
    for (x, y) in corners().filter(|_| g.air_cooled) {
        let at = Vec3::new(x * STUD * b, y * STUD * b, 0.0);
        s.add.push(cone(id, up(z0) + at, up(z0 + 0.17 * b) + at, 0.13 * b, 0.12 * b));
    }
    // Under a flat roof, the seat of an insert that closes the chamber.
    s.cut.push(crate::engine_parts::chamber(g, d, up(d.deck), side).unwrap_or(cone(id, up(z0 - b), up(z0 + INSERT * b), 0.5 * b + FIT, 0.5 * b + FIT)));
    for w in wells(g, d, plan, side, a) {
        s.last.push(Prim::Cone { a: w.tip - w.axis * 0.003, b: w.tip + w.axis * (w.seat + 0.001), ra: w.nose + FIT, rb: w.nose + FIT });
        s.last.push(Prim::Cone { a: w.tip + w.axis * w.seat, b: w.tip + w.axis * 0.5, ra: w.r, rb: w.r });
    }
    s.last.push(slab(axis, Vec3::new(-2.0 * b, -2.0 * b, z0 - b), Vec3::new(2.0 * b, 2.0 * b, z0), 0.0));
    if !g.air_cooled {
        let [_, (p, q)] = water_ends(g, d, side, a);
        s.add.push(Prim::Cone { a: p, b: q, ra: 0.13 * b, rb: 0.115 * b });
        s.jacket = Some(Jacket { within: cone(id, up(z0), up(z0 + d.roof_h + 0.34 * b), b, b), wall: 0.06 * b, blend: 0.04 * b });
        s.drill.push(Prim::Cone { a: p, b: q + (q - p), ra: 0.066 * b, rb: 0.066 * b });
        s.drill.extend(water_holes(d, a).map(|p| Prim::Cone { a: p - Vec3::Z * 0.1 * b, b: p + Vec3::Z * 0.12 * b, ra: 0.042 * b, rb: 0.042 * b }));
    }
    s
}

/// Crankcase, whole: it is split at each cylinder by [`build`].
fn case(g: &EngineGeometry, d: &Dims, crank_x: [f32; 2]) -> Solid {
    let b = d.b;
    let id = Mat4::IDENTITY;
    let (ri, ro, top) = (chamber_radius(d), case_radius(d), base(d));
    let [x0, x1] = crank_x;
    let along = |from: f32, to: f32, r: f32| Prim::Cone { a: Vec3::X * from, b: Vec3::X * to, ra: r, rb: r };
    let mut s = Solid { blend: 0.06 * b, ..Default::default() };
    s.add.push(along(x0, x1, ro));
    for c in &g.cylinders {
        let tau = d.tilt[c.bank.min(d.tilt.len() - 1)];
        let side = if tau > 1e-6 { -1.0 } else { 1.0 };
        let x = c.axial as f32;
        let f = bank_frame(tau, x) * Mat4::from_translation(Vec3::X * d.e);
        // Deck under the cylinder, with the feet of the transfers.
        s.add.extend(square(f, 0.80 * b, top - 0.14 * b, top, 0.18 * b));
        s.add.push(slab(f, Vec3::new(-0.80 * b, -0.45 * b, 0.0), Vec3::new(0.80 * b, 0.45 * b, top - 0.05 * b), 0.08 * b));
        s.cut.push(along(x - CHAMBER * b, x + CHAMBER * b, ri));
        let r = 0.5 * b + LINER + FIT;
        s.hollow.push(Cavity { parts: std::iter::once(cone(f, Vec3::ZERO, Vec3::Z * (top + b), r, r)).chain(windows(g, d).0.iter().filter(|w| w.kind == PortKind::Transfer).map(|w| {
            let h = 0.5 * w.width;
            slab(f * turn(side, w.angle), Vec3::new(0.2 * b, -h, top - 0.07 * b), Vec3::new(0.5 * b + LINER + (WEB + DUCT) * b, h, top + b), 0.05 * b)
        })).collect(), blend: 0.03 * b, ..Default::default() });
        s.last.push(slab(f, Vec3::new(-3.0 * b, -3.0 * b, top), Vec3::new(3.0 * b, 3.0 * b, top + 3.0 * b), 0.0));
        // Flange of the split, with the bosses of its screws.
        s.add.push(along(x - 0.055 * b, x + 0.055 * b, ro + 0.05 * b));
        for u in lugs(d, tau) {
            let p = Vec3::X * x + u * (ro + 0.05 * b);
            s.add.push(Prim::Cone { a: p - Vec3::X * 0.20 * b, b: p + Vec3::X * 0.20 * b, ra: 0.075 * b, rb: 0.075 * b });
        }
        // Bearings of the crankshaft, in from the chamber.
        let (br, bw) = bearing(d);
        for k in [-1.0f32, 1.0] {
            s.cut.push(along(x + k * (CHAMBER - 0.02) * b, x + k * (CHAMBER * b + bw), br + FIT));
        }
    }
    s.cut.push(along(x0 - 0.1, x1 + 0.1, d.rj + 0.03 * b));
    // Lugs that hold the engine in its frame.
    for y in [-1.0f32, 1.0] {
        let p = Vec3::new(0.0, y * 0.75 * (ro + 0.14 * b), -0.75 * (ro + 0.14 * b));
        for x in [x0 + 0.12 * b, x1 - 0.12 * b] {
            let p = p.with_x(x);
            s.add.push(Prim::Cone { a: p - Vec3::X * 0.10 * b, b: p + Vec3::X * 0.10 * b, ra: 0.13 * b, rb: 0.13 * b });
            s.add.push(slab(id, p.min(p * 0.7) - Vec3::new(0.07 * b, 0.0, 0.0), p.max(p * 0.7) + Vec3::new(0.07 * b, 0.0, 0.0), 0.04 * b));
            s.last.push(Prim::Cone { a: p - Vec3::X * b, b: p + Vec3::X * b, ra: 0.055 * b, rb: 0.055 * b });
        }
    }
    s
}

/// Directions of the screws of a split, away from the cylinder at `tau` and from the lugs.
fn lugs(d: &Dims, tau: f32) -> Vec<Vec3> {
    (0..12).map(|k| TAU * k as f32 / 12.0).map(|a| Vec3::new(0.0, a.sin(), a.cos())).filter(|u| d.tilt.iter().chain([&tau]).all(|t| u.dot(Vec3::new(0.0, -t.sin(), t.cos())) < 0.3 && u.dot(Vec3::new(0.0, t.sin(), t.cos())) < 0.3) && u.z > -0.99).collect()
}

/// Outer radius and width of a main bearing.
fn bearing(d: &Dims) -> (f32, f32) {
    (2.0 * d.rj, 0.15 * d.b)
}

/// Main bearings with their balls and seals (world frame).
fn bearings(g: &EngineGeometry, d: &Dims, crank_x: [f32; 2]) -> Mesh {
    let b = d.b;
    let (ro, w) = bearing(d);
    let (h, ri) = (0.5 * w, d.rj + 0.0002);
    let (mid, ball) = (0.5 * (ri + ro), 0.27 * (ro - ri));
    let race = |r0: f32, r1: f32| Mesh::lathe_soft(&[(r0, -h), (r1, -h), (r1, h), (r0, h), (r0, -h)], 72, 0.004 * b);
    let mut one = race(ri, mid - 0.72 * ball);
    one.append(&race(mid + 0.72 * ball, ro));
    let sphere = Mesh::sphere(20, 10);
    let n = (TAU * mid / (2.5 * ball)) as usize;
    for k in 0..n {
        one.append(&sphere.transformed(Mat4::from_translation((Vec2::from_angle(TAU * k as f32 / n as f32) * mid).extend(0.0)) * Mat4::from_scale(Vec3::splat(ball))));
    }
    let mut m = Mesh::default();
    for c in &g.cylinders {
        for k in [-1.0f32, 1.0] {
            m.append(&one.transformed(pose(Vec3::X * (c.axial as f32 + k * (CHAMBER * b + h + 0.0002)), Vec3::X)));
        }
    }
    // Seals of the crankcase around the ends of the shaft.
    for (x, k) in [(crank_x[0], 1.0), (crank_x[1], -1.0)] {
        m.append(&ring(d.rj + 0.0002, d.rj + 0.03 * b - 0.0001, 0.015 * b, 64).transformed(pose(Vec3::X * (x + k * 0.02 * b), Vec3::X)));
    }
    m
}

/// Covers of the two ends of the crankcase (world frame), as those of a motorcycle engine: a round lid with a raised face,
/// held by screws all around. What a gearbox or a generator would add is not drawn.
fn covers(d: &Dims, crank_x: [f32; 2]) -> (Mesh, Mesh) {
    let b = d.b;
    let (mut lids, mut screws) = (Mesh::default(), Mesh::default());
    for (x, way, r) in [(crank_x[0], -1.0f32, 0.76 * b), (crank_x[1], 1.0, 0.66 * b)] {
        let (l, t) = (COVER * b, 0.05 * b);
        let mut m = Mesh::lathe_soft(&[
            (r - t, 0.0), (r + 0.06 * b, 0.0), (r + 0.06 * b, 0.07 * b), (r + 0.01 * b, 0.08 * b), (r - 0.03 * b, 0.80 * l), (r - 0.12 * b, 0.93 * l), (0.62 * r, 0.95 * l), (0.60 * r, l), (0.0, l),
            (0.0, l - t), (0.55 * r, l - t), (r - 0.15 * b, 0.93 * l - t), (r - 0.03 * b - t, 0.78 * l), (r - t, 0.07 * b), (r - t, 0.0),
        ], 120, 0.02 * b);
        let n = 8;
        for k in 0..n {
            let c = Vec2::from_angle(TAU * (k as f32 + 0.5) / n as f32) * (r + 0.045 * b);
            m.append(&Mesh::lathe_soft(&[(0.0, 0.0002), (0.075 * b, 0.0002), (0.070 * b, 0.13 * b), (0.0, 0.13 * b)], 24, 0.01 * b).transformed(Mat4::from_translation(c.extend(0.0))));
            screws.append(&bolt(0.0065).transformed(pose(Vec3::X * (x + way * 0.0003), Vec3::X * way) * Mat4::from_translation(c.extend(0.13 * b))));
        }
        lids.append(&m.transformed(pose(Vec3::X * (x + way * 0.0003), Vec3::X * way)));
    }
    (lids, screws)
}

/// Depth of these covers, over the bore.
const COVER: f32 = 0.50;

/// Primary pinion, drawn along +z from where [`crate::scene`] puts the flywheel.
pub fn pinion(d: &Dims) -> Mesh {
    let b = d.b;
    let teeth = 20;
    let (rf, root) = (0.40 * b, 0.33 * b);
    let gear: Vec<Vec2> = (0..teeth).flat_map(|i| [(0.0, root), (0.18, root), (0.38, rf), (0.62, rf), (0.82, root)].map(|(f, r)| Vec2::from_angle(TAU * (i as f32 + f) / teeth as f32) * r)).collect();
    let mut pinion = bevelled(&gear, 0.02 * b, 0.24 * b, 0.008 * b);
    pinion.append(&bolt(0.22 * b).transformed(Mat4::from_translation(Vec3::Z * 0.24 * b)));
    pinion
}

/// Boxes that contain the housings, as [`crate::engine_parts::envelopes`].
pub fn envelopes(g: &EngineGeometry, d: &Dims, crank_x: [f32; 2]) -> Vec<(Mat4, Vec3, Vec3)> {
    let b = d.b;
    let w = if g.air_cooled { 1.02 * b } else { rim(d) + 0.10 * b };
    let mut v: Vec<_> = d.tilt.iter().enumerate().map(|(k, &tau)| {
        let (_, lo, hi) = bank(g, k);
        (bank_frame(tau, 0.0).inverse(), Vec3::new(d.e - w.min(rim(d)), -hi - w, 0.0), Vec3::new(d.e + w.min(rim(d)), -lo + w, d.head_top))
    }).collect();
    let r = case_radius(d) + 0.15 * b;
    v.push((Mat4::IDENTITY, Vec3::new(crank_x[0] - (COVER + 0.05) * b, -r, -r), Vec3::new(crank_x[1] + (COVER + 0.05) * b, r, 0.5 * r)));
    v
}

/// Head nuts and water connections of a bank (bank frame).
fn trim(g: &EngineGeometry, d: &Dims, k: usize) -> Mesh {
    let b = d.b;
    let side = if d.tilt[k] > 1e-6 { -1.0 } else { 1.0 };
    let mut m = Mesh::default();
    for a in bank(g, k).0 {
        let c = Vec3::new(d.e, -a, 0.0);
        for (x, y) in corners() {
            let at = c + Vec3::new(x * STUD * b, y * STUD * b, 0.0);
            if g.air_cooled {
                m.append(&bolt(0.0105).transformed(Mat4::from_translation(at + Vec3::Z * (d.deck + GAP + 0.17 * b))));
            }
            m.append(&bolt(0.010).transformed(Mat4::from_translation(at + Vec3::Z * (base(d) + GAP + 0.15 * b))));
        }
        if g.air_cooled {
            continue;
        }
        for p in head_screws(d) {
            // With its shank, for the sections.
            let at = c + p + Vec3::Z * (d.deck + GAP + HEAD_BOSS * b);
            m.append(&bolt(0.0100).transformed(Mat4::from_translation(at)));
            let l = (HEAD_BOSS + 0.38) * b;
            m.append(&Mesh::lathe(&[(0.0, -l), (SCREW, -l), (SCREW, 0.0002), (0.0, 0.0002)], 24).transformed(Mat4::from_translation(at)));
        }
        for y in free_sides(g, k, a) {
            // Lid of the side cover: a trefoil with its three screws.
            let (at, u) = side_cover(g, d, side, a, y);
            let f = pose(at + u * 0.0003, u);
            let local = f.inverse();
            let holes: Vec<Vec2> = cover_screws(d, y).into_iter().map(|p| local.transform_vector3(p).truncate()).collect();
            let discs: Vec<(Vec2, f32)> = holes.iter().map(|&p| (p, 0.085 * b)).chain([(Vec2::ZERO, 0.31 * b)]).collect();
            m.append(&bevelled(&crate::engine_parts::disc_hull(&discs), 0.0, 0.06 * b, 0.012 * b).transformed(f));
            for p in holes {
                m.append(&bolt(0.0065).transformed(f * Mat4::from_translation(p.extend(0.06 * b))));
            }
        }
        for (p, q) in water_ends(g, d, side, a) {
            // Barbed end for the hose.
            let (r, t) = (0.080 * b, 0.018 * b);
            let l = 0.34 * b;
            let tube = [(r - t, 0.0), (r + 0.03 * b, 0.0), (r + 0.03 * b, 0.03 * b), (r, 0.03 * b), (r, l - 0.10 * b), (r + 0.012 * b, l - 0.10 * b), (r - 0.005 * b, l), (r - t, l), (r - t, 0.0)];
            m.append(&Mesh::lathe(&tube, 48).transformed(pose(q + (q - p).normalize() * 0.0003, q - p)));
        }
    }
    m
}

/// Builds the fixed parts, as [`crate::engine_parts::build`].
pub fn build(g: &EngineGeometry, d: &Dims, plan: &HeadPlan, crank_x: [f32; 2], detail: Detail) -> EngineParts {
    let b = d.b;
    let q = detail.0.clamp(0.4, 2.0);
    let cell = |k: f32| (k * b).clamp(0.0009, 0.0040) / q;
    let mut out = EngineParts::default();
    // Splits of the crankcase, through the axis of every cylinder.
    let mut cuts: Vec<f32> = g.cylinders.iter().map(|c| c.axial as f32).collect();
    cuts.sort_by(f32::total_cmp);
    let far = 0.5;
    let edges: Vec<f32> = std::iter::once(crank_x[0] - far).chain(cuts).chain([crank_x[1] + far]).collect();
    let whole = case(g, d, crank_x);
    std::thread::scope(|s| {
        let cases: Vec<_> = edges.windows(2).map(|e| {
            let (mut part, e) = (whole.clone(), [e[0], e[1]]);
            s.spawn(move || {
                let wall = |x0: f32, x1: f32| slab(Mat4::IDENTITY, Vec3::new(x0, -1.0, -1.0), Vec3::new(x1, 1.0, 1.0), 0.0);
                part.last.push(wall(e[0] - 4.0, e[0] + 0.0002));
                part.last.push(wall(e[1] - 0.0002, e[1] + 4.0));
                part.mesh(cell(0.030), &[])
            })
        }).collect();
        let banks: Vec<_> = (0..d.tilt.len()).map(|k| {
            let side = if d.tilt[k] > 1e-6 { -1.0 } else { 1.0 };
            let of: Vec<_> = bank(g, k).0.into_iter().map(|a| s.spawn(move || {
                let cylinder = barrel(g, d, side, a, &free_sides(g, k, a)).mesh(cell(0.019), &[]);
                let m = head(g, d, plan, side, a).mesh(cell(0.019), &[]);
                // The face that the gas heats.
                let at = Vec3::new(d.e, -a, d.deck);
                let chamber = crate::engine_parts::chamber(g, d, at, side);
                let Some(roof) = chamber else {
                    // The insert, around the plug.
                    let nose = wells(g, d, plan, side, a).first().map_or(0.0, |w| w.nose + FIT);
                    let (z, h, r) = (GAP, INSERT * b - FIT, 0.5 * b);
                    let disc = Mesh::lathe_soft(&[(nose, z), (r, z), (r, z + h), (nose, z + h), (nose, z)], 128, 0.004 * b);
                    return (cylinder, m, disc.transformed(Mat4::from_translation(at)));
                };
                let near = 0.25 * cell(0.019);
                let mut parts = split(&m, 1, |c| usize::from(roof.distance(c).abs() < near && c.z > d.deck + GAP + near)).into_iter();
                (cylinder, parts.next().unwrap_or_default(), parts.next().unwrap_or_default())
            })).collect();
            (k, of)
        }).collect();
        for c in cases {
            out.block.append(&c.join().unwrap_or_default());
        }
        for (k, of) in banks {
            let (mut heads, mut chambers) = (Mesh::default(), Mesh::default());
            for c in of {
                let (cylinder, head, chamber) = c.join().unwrap_or_default();
                out.block.append(&cylinder.transformed(bank_frame(d.tilt[k], 0.0)));
                heads.append(&head);
                chambers.append(&chamber);
            }
            #[cfg(test)]
            {
                let mut solid = heads.clone();
                solid.append(&chambers);
                solid.coords.clear();
                out.solid_heads.push(solid);
            }
            out.heads.push(heads);
            out.chambers.push(chambers);
        }
    });
    out.bulkheads = bearings(g, d, crank_x);
    let (lids, screws) = covers(d, crank_x);
    // In the place and the black paint of the oil pan of a four-stroke.
    out.sump = lids;
    out.screws = screws;
    let (_, ro) = (chamber_radius(d), case_radius(d));
    for c in &g.cylinders {
        for u in lugs(d, d.tilt[c.bank.min(d.tilt.len() - 1)]) {
            out.screws.append(&bolt(0.0070).transformed(pose(Vec3::X * (c.axial as f32 + 0.20 * b) + u * (ro + 0.05 * b), Vec3::X)));
        }
    }
    for k in 0..d.tilt.len() {
        out.covers.push(Mesh::default());
        out.trims.push(trim(g, d, k));
        // Two seals: around the bore, and around the water.
        let mut seals = Mesh::default();
        for a in bank(g, k).0 {
            let at = Mat4::from_translation(Vec3::new(d.e, -a, d.deck + 0.5 * GAP));
            seals.append(&ring(0.5 * b, 0.58 * b, 0.25 * GAP, 96).transformed(at));
            if !g.air_cooled {
                seals.append(&plate(|_| outside(d) - 0.004 * b, outside(d) - 0.035 * b, -0.25 * GAP, 0.25 * GAP, 96).transformed(at));
            }
        }
        out.gaskets.push(seals);
    }
    out
}

/// Skirt and pin bosses of the piston (local: z along the bore, z = 0 on the pin axis, pin along y, exhaust towards +x).
pub fn piston_skirt(g: &EngineGeometry, d: &Dims, rr: f32, top: f32, under: f32, pin_r: f32, q: f32) -> Mesh {
    let b = d.b;
    let ri = rr - 0.05 * b;
    let id = Mat4::IDENTITY;
    let mut s = Solid { blend: 0.03 * b, ..Default::default() };
    s.add.push(Prim::Cone { a: Vec3::Z * -d.skirt, b: Vec3::Z * top, ra: rr, rb: rr });
    s.cut.push(Prim::Cone { a: Vec3::Z * -(d.skirt + 0.1), b: Vec3::Z * (top + 0.1), ra: ri, rb: ri });
    // The skirt shuts the exhaust all over its width; over the pin it opens the way to the transfers.
    let wide = windows(g, d).0.iter().filter(|w| w.kind == PortKind::Exhaust).map(|w| rr * (w.angle.abs() + (0.5 * w.width / rr).min(0.98).asin()).min(1.3).cos()).fold(0.32 * b, f32::min);
    let x = (wide - 0.035 * b).clamp(0.16 * b, 0.30 * b);
    for k in [-1.0f32, 1.0] {
        let y = |a: f32, c: f32| ((k * a * b).min(k * c * b), (k * a * b).max(k * c * b));
        let (y0, y1) = y(0.36, 0.62);
        s.cut.push(slab(id, Vec3::new(-0.16 * b, y0, -d.skirt - 0.1 * b), Vec3::new(x, y1, -0.6 * pin_r), 0.08 * b));
        s.then.push(Prim::Cone { a: Vec3::Y * k * 0.17 * b, b: Vec3::Y * k * 0.46 * b, ra: pin_r + 0.055 * b, rb: pin_r + 0.055 * b });
        let (y0, y1) = y(0.17, 0.40);
        s.then.push(slab(id, Vec3::new(-0.05 * b, y0, 0.0), Vec3::new(0.05 * b, y1, under + 0.005 * b), 0.01 * b));
    }
    // Way of the intake.
    if let Some(depth) = cutaway(g, d).filter(|c| *c < d.pin_to_crown + d.skirt - 0.01 * b) {
        let half = windows(g, d).0.iter().filter(|w| w.kind == PortKind::Intake).map(|w| rr * (((PI - w.angle).abs()) + (0.5 * w.width / rr).min(0.98).asin()).sin()).fold(0.0, f32::max);
        s.last.push(slab(id, Vec3::new(-0.7 * b, -half - 0.0005, -d.skirt - 0.1 * b), Vec3::new(-0.22 * b, half + 0.0005, d.pin_to_crown - depth), 0.0));
    }
    s.last.push(Prim::Cone { a: Vec3::Y * -b, b: Vec3::Y * b, ra: pin_r + 0.0004, rb: pin_r + 0.0004 });
    // Nothing beyond the bore.
    let mut m = s;
    m.last.push(slab(id, Vec3::new(-b, 0.47 * b, -b), Vec3::new(b, b, b), 0.0));
    m.last.push(slab(id, Vec3::new(-b, -b, -b), Vec3::new(b, -0.47 * b, b), 0.0));
    m.mesh((0.017 * b).clamp(0.0007, 0.004) / q, &[])
}

/// The two plain rings of a piston of radius `rr`, in the grooves whose lower faces are at `grooves`, `gw` high and `h` deep.
pub fn rings(b: f32, rr: f32, grooves: &[f32], gw: f32, h: f32) -> Mesh {
    let (ri, ro) = (rr - 0.9 * h, rr + 0.0004 * b);
    let mut m = Mesh::default();
    for (i, z) in grooves.iter().enumerate() {
        let (lo, hi) = (z + 0.002 * b, z + gw - 0.002 * b);
        // Gaps on the intake side, where there is no port to catch their ends.
        m.append(&split_ring(&[(ri, lo), (ro, lo), (ro, hi), (ri, hi), (ri, lo)], 0.0015 * b, 0.006 * b, PI + if i == 0 { 0.35 } else { -0.35 }));
    }
    m
}

/// One-piece connecting rod on needle bearings (local: small end at the origin, big end at −l on z, pin along y): the rod,
/// the needles of its small end and those of its big end.
pub fn rod(d: &Dims, pin_r: f32, q: f32) -> (Mesh, Mesh, Mesh) {
    let (b, l, y) = (d.b, d.l, Vec3::Y);
    let c = Vec3::Z * -l;
    let t = 0.040 * b;
    let (small, big) = (pin_r + t + 0.045 * b, d.rp + t + 0.055 * b);
    let (ws, wb) = (0.13 * b, 0.42 * d.pl);
    let mut s = Solid { blend: 0.09 * b, ..Default::default() };
    s.add.push(Prim::Cone { a: -y * ws, b: y * ws, ra: small, rb: small });
    s.add.push(Prim::Cone { a: c - y * wb, b: c + y * wb, ra: big, rb: big });
    s.add.push(slab(Mat4::IDENTITY, Vec3::new(-0.115 * b, -0.085 * b, -l + 0.7 * big), Vec3::new(0.115 * b, 0.085 * b, -0.7 * small), 0.02 * b));
    for k in [-1.0f32, 1.0] {
        // I section, slots that oil the two bearings.
        s.cut.push(slab(Mat4::IDENTITY, Vec3::new(-0.080 * b, (k * 0.035 * b).min(k * 0.2 * b), -l + big + 0.10 * b), Vec3::new(0.080 * b, (k * 0.035 * b).max(k * 0.2 * b), -small - 0.08 * b), 0.03 * b));
    }
    s.last.push(Prim::Cone { a: -y * b, b: y * b, ra: pin_r + t, rb: pin_r + t });
    s.last.push(Prim::Cone { a: c - y * b, b: c + y * b, ra: d.rp + t, rb: d.rp + t });
    s.last.push(slab(Mat4::IDENTITY, Vec3::new(-0.03 * b, -0.05 * b, 0.0), Vec3::new(0.03 * b, 0.05 * b, 2.0 * small), 0.01 * b));
    let needles = |r: f32, half: f32, at: Vec3| {
        let n = (TAU * (r + 0.5 * t) / (1.25 * t)) as usize;
        let (rn, mut m) = (0.47 * t, Mesh::default());
        let one = Mesh::lathe_soft(&[(0.0, -half), (rn, -half), (rn, half), (0.0, half)], 14, 0.15 * t);
        for k in 0..n {
            m.append(&one.transformed(Mat4::from_translation((Vec2::from_angle(TAU * k as f32 / n as f32) * (r + 0.5 * t)).extend(0.0))));
        }
        m.transformed(pose(at, y))
    };
    (s.mesh((0.017 * b).clamp(0.0009, 0.004) / q, &[]), needles(pin_r, 0.92 * ws, Vec3::ZERO), needles(d.rp, 0.92 * wb, c))
}

/// One throw (as [`crate::engine_parts::throw`]): two full discs, the crankpin pressed in them, the main journals.
pub fn throw(d: &Dims, half: f32, q: f32) -> (Mesh, Mesh) {
    let (b, x, pin) = (d.b, Vec3::X, Vec3::Z * d.r);
    let (near, far) = (0.5 * d.pl, 0.5 * d.pl + d.tw);
    let mut s = Solid { blend: 0.02 * b, ..Default::default() };
    for k in [-1.0f32, 1.0] {
        s.add.push(Prim::Disc { a: x * k * near, b: x * k * far, r: d.rc, round: 0.02 * b });
        // Light side beside the crankpin.
        for a in [-0.95f32, 0.95] {
            let c = Vec3::new(0.0, a.sin(), a.cos()) * 0.70 * d.rc;
            s.last.push(Prim::Cone { a: c + x * k * (near + 0.3 * d.tw), b: c + x * k * (far + 0.01), ra: 0.11 * b, rb: 0.11 * b });
        }
    }
    let webs = s.mesh((0.019 * b).clamp(0.0008, 0.004) / q.max(1.0), &[]);
    let shaft = |r: f32, l0: f32, l1: f32, at: Vec3| Mesh::lathe_soft(&[(0.0, l0), (r, l0), (r, l1), (0.0, l1)], 72, 0.01 * b).transformed(pose(at, x));
    // The ends of the pin show on the outer faces.
    let mut ground = shaft(d.rp, -far - 0.0003, far + 0.0003, pin);
    ground.append(&shaft(d.rj, far - 0.02 * b, half, Vec3::ZERO));
    ground.append(&shaft(d.rj, -half, -far + 0.02 * b, Vec3::ZERO));
    (webs, ground)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scene::EngineScene;

    fn engine() -> (EngineGeometry, Dims) {
        let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../../presets/single_cylinder_2t_125_gp.toml");
        let e = sim_core::engine::Engine::new(sim_core::engine::EngineConfig::load(path).unwrap(), 900.0).unwrap();
        let g = e.geometry();
        let mut d = Dims::new(&g);
        crate::engine_parts::fit_head(&g, &mut d);
        (g, d)
    }

    /// Volumes of the separate hollows of `s` in the box `lo`..`hi`, m³, by cells of `h`; the one of the corner first.
    fn hollows(s: &Solid, lo: Vec3, hi: Vec3, h: f32) -> Vec<(f32, Vec3)> {
        let n = ((hi - lo) / h).as_ivec3();
        let at = |i: glam::IVec3| lo + i.as_vec3() * h;
        let index = |i: glam::IVec3| (i.x + n.x * (i.y + n.y * i.z)) as usize;
        let mut open: Vec<bool> = (0..n.z).flat_map(|z| (0..n.y).flat_map(move |y| (0..n.x).map(move |x| glam::IVec3::new(x, y, z)))).map(|i| s.distance(at(i)) > 0.0).collect();
        let mut found = Vec::new();
        for z in 0..n.z { for y in 0..n.y { for x in 0..n.x {
            let first = glam::IVec3::new(x, y, z);
            if !std::mem::take(&mut open[index(first)]) {
                continue;
            }
            let (mut todo, mut count) = (vec![first], 0);
            while let Some(i) = todo.pop() {
                count += 1;
                for k in 0..6 {
                    let mut j = i;
                    j[k / 2] += if k % 2 == 0 { 1 } else { -1 };
                    if j.cmpge(glam::IVec3::ZERO).all() && j.cmplt(n).all() && std::mem::take(&mut open[index(j)]) {
                        todo.push(j);
                    }
                }
            }
            found.push((count as f32 * h * h * h, at(first)));
        } } }
        found
    }

    /// The water meets neither the gas nor the crankcase, and nothing else is hollow in the castings.
    #[test]
    fn the_water_is_apart_from_the_gas() {
        let (g, d) = engine();
        let b = d.b;
        let mut s = barrel(&g, &d, 1.0, 0.0, &[-1.0]);
        // Without its holes, the water is shut in.
        s.drill.clear();
        let (lo, hi) = (Vec3::new(-1.2 * b, -1.1 * b, base(&d) - 0.1 * b), Vec3::new(1.2 * b, 1.1 * b, d.deck + 0.05 * b));
        // Less than a few cells: a corner of the water seen through the grid.
        let v: Vec<_> = hollows(&s, lo, hi, 0.0013).into_iter().filter(|v| v.0 > 1e-8).collect();
        assert_eq!(v.len(), 2, "{v:?}");
        assert!(v[1].0 > 15e-6, "{} m³ of water", v[1].0);
        // Its holes lead out of it, and still not to the gas: each hollow of the gas keeps its volume.
        for q in barrel(&g, &d, 1.0, 0.0, &[-1.0]).drill {
            let Prim::Cone { a, b: end, ra, .. } = q else { panic!() };
            for i in 0..=40 {
                let p = a.lerp(end, i as f32 / 40.0);
                let gas = passages(&g, &d, Mat4::IDENTITY, 1.0).iter().map(|c| c.distance(p)).fold((p.truncate().length() - 0.5 * b - LINER).max(p.z - d.deck), f32::min);
                assert!(gas > ra + 0.0008 || p.z > d.deck - 0.001, "{gas} m of metal at {p}");
            }
        }
    }

    /// The drawn piston uncovers, at every angle, the area that the simulation lets the gas through.
    #[test]
    fn the_piston_uncovers_the_simulated_areas() {
        let (g, d) = engine();
        let t = g.two_stroke.as_ref().unwrap();
        let (all, scale) = windows(&g, &d);
        assert_eq!(scale, 1.0);
        let shapes: Vec<_> = all.iter().map(|w| (w, w.cut(Mat4::IDENTITY, 1.0, 0.0, d.b))).collect();
        let (step, fine) = (0.0002, 0.00005);
        for deg in (0..=180).step_by(3) {
            let a = (deg as f32).to_radians();
            let x = d.r + d.l - d.r * a.cos() - (d.l * d.l - (d.r * a.sin()).powi(2)).sqrt();
            let crown = crown_tdc(&d) - x;
            for kind in [PortKind::Exhaust, PortKind::Transfer, PortKind::Intake] {
                let edge = if kind == PortKind::Intake { crown - cutaway(&g, &d).unwrap() } else { crown };
                let mut area = 0.0f32;
                for (w, cut) in shapes.iter().filter(|s| s.0.kind == kind) {
                    let f = turn(1.0, w.angle);
                    let n = ((w.width / step) as i32 + 2, ((w.z[1] - w.z[0]) / fine) as i32 + 2);
                    for i in 0..n.0 { for j in 0..n.1 {
                        let (y, z) = ((i as f32 + 0.5) * step - 0.5 * w.width, w.z[0] + (j as f32 + 0.5) * fine);
                        let seen = if kind == PortKind::Intake { z < edge } else { z > edge };
                        let p = f.transform_point3(Vec3::new(0.5 * d.b, y, z));
                        area += f32::from(seen && cut.iter().any(|c| c.distance(p) < 0.0)) * step * fine;
                    } }
                }
                let sim: f64 = t.ports.iter().filter(|p| p.kind == kind).map(|p| p.area(x as f64, 0.0)).sum();
                assert!((area as f64 - sim).abs() < 0.03 * sim + 3e-6, "{kind:?} at {deg}°: {area} m² drawn, {sim} simulated");
            }
        }
        // At top dead centre the skirt shuts the exhaust, at bottom dead centre the crown shuts the intake.
        for w in &all {
            match w.kind {
                PortKind::Exhaust => assert!(w.z[0] > crown_tdc(&d) - d.pin_to_crown - d.skirt),
                PortKind::Intake => assert!(w.z[1] < crown_tdc(&d) - 2.0 * d.r + 1e-5),
                PortKind::Transfer => {}
            }
        }
    }

    /// Several cylinders, a V, no reeds, air cooling: all build, each cylinder with its own chamber.
    #[test]
    fn every_two_stroke_builds() {
        let (g, _) = engine();
        for (n, bank_angle, reeds, air) in [(2, 0.0, true, false), (2, 1.57, true, false), (1, 0.0, false, true)] {
            let mut g = g.clone();
            let pitch = 1.25 * g.bore;
            g.cylinders = (0..n).map(|i| sim_core::engine::snapshot::CylinderGeom { firing_angle: 0.0, bank: if bank_angle > 0.0 { i } else { 0 }, axial: i as f64 * pitch }).collect();
            (g.bank_angle, g.air_cooled) = (bank_angle, air);
            if !reeds {
                g.reed = None;
            }
            let s = EngineScene::new(&g);
            assert_eq!(s.built_for(), &g);
            assert!(s.meshes.iter().all(|m| m.positions.iter().all(|p| p.is_finite())));
            for w in s.geometry.cylinders.windows(2) {
                assert!(w[1].axial - w[0].axial > 2.0 * f64::from(CHAMBER) * g.bore);
            }
        }
    }
}
