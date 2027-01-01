//! Shapes of the engine itself: crankcase and block, cylinder heads and covers, sump, timing
//! cover, crank train, camshafts. Bore, stroke, rod, chamber, valves, plugs and ports have their
//! simulated dimensions and places; everything around them is illustrative, scaled on the
//! bore `b` **[S]**.
//!
//! Castings are single closed solids with their cavities (bores, chambers, ports, spring wells),
//! so a section shows them as they are.

use crate::finger::{self, Bucket, Finger};
use crate::mesh::Mesh;
use crate::parts::{Detail, bolt, pose, ring};
use crate::scene::{Dims, bank_frame, lobe_width};
use crate::chain::{self, Chains};
use crate::casing::{Casing, Part, front_y};
use crate::timing::Drive;
use crate::timing_parts;
use crate::sdf::{Cavity, Jacket, Prim, Solid, Throat};
use glam::{Mat4, Quat, Vec2, Vec3, Vec4};
use sim_core::engine::config::{CamDrive, ValveDrive};
use sim_core::engine::snapshot::{EngineGeometry, InjectorPlace, RoofGeom, ValveGeom};
use std::f32::consts::{PI, TAU};

/// Valve train of one side (intake or exhaust) of a head, in the bank frame of cylinder 0 of the
/// crankshaft (x lateral, z along the bores).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Cam {
    /// Exhaust side.
    pub exhaust: bool,
    /// Lateral position and height of the camshaft axis, for `side` = +1.
    pub x: f32,
    /// Height of the axis.
    pub z: f32,
    /// Base circle radius.
    pub base: f32,
    /// Valve axis (unit, lateral and vertical) for `side` = +1.
    pub axis: Vec2,
}

/// Lengths of the head that follow from the valve gear.
#[derive(Debug, Clone, PartialEq)]
pub struct HeadPlan {
    /// Half width of the head and cover (the port flanges are on these faces).
    pub half_w: f32,
    /// Face between the head and its cover.
    pub rim: f32,
    /// Top of the cover.
    pub top: f32,
    /// Camshafts (none for a piston-ported engine).
    pub cams: Vec<Cam>,
    /// The adjusters of the fingers stand between the camshafts, not on the outer sides.
    pub inside: bool,
    /// The cams run on bucket tappets, not on fingers.
    pub buckets: bool,
    /// Belt that drives the camshafts, worked out by [`fit_head`].
    pub drive: Option<Drive>,
    /// Chains that drive them in place of a belt.
    pub chain: Option<Chains>,
}

impl HeadPlan {
    /// A timing drive stands in front of the cylinders.
    pub fn driven(&self) -> bool {
        self.drive.is_some() || self.chain.is_some()
    }

    /// Plans the head of `g`. The adjusters of the fingers stand between the camshafts, which keeps the head narrow,
    /// or else on its outer sides when a well, a spring or a camshaft is in the way.
    pub fn new(g: &EngineGeometry, d: &Dims) -> HeadPlan {
        if g.valve_drive == ValveDrive::Bucket && let Some(plan) = Self::with_buckets(g, d) {
            return plan;
        }
        let inside = Self::with_adjusters(g, d, true);
        if inside.fingers_clear(g, d) { inside } else { Self::with_adjusters(g, d, false) }
    }

    /// Camshafts straight over the valves, on their buckets; `None` when two camshafts would stand too close for that
    /// (upright valves close together), which leaves such a head its fingers.
    fn with_buckets(g: &EngineGeometry, d: &Dims) -> Option<HeadPlan> {
        let b = d.b;
        // Of each side: its axis, the tip of its valves, their diameter and lift.
        let mut sides = Vec::new();
        for exhaust in [false, true] {
            let v: Vec<_> = g.valves.iter().filter(|v| v.exhaust == exhaust).collect();
            if v.is_empty() {
                continue;
            }
            let n = v.len() as f32;
            let (x, y) = (v.iter().map(|v| v.x as f32).sum::<f32>() / n, v.iter().map(|v| v.y as f32).sum::<f32>() / n);
            let ax = d.roof_axis(g.roof, x, y);
            let axis = Vec2::new(ax.x, ax.z).normalize_or(Vec2::Y);
            let seat = Vec2::new(d.e + x, d.deck + d.roof_at(g.roof, x, y));
            let tip = seat + axis * (v.iter().map(|v| d.stem(g.roof, v)).sum::<f32>() / n);
            let lift = g.lift_curves[usize::from(exhaust)].iter().fold(0.0, |a: f64, &l| a.max(l)) as f32;
            sides.push((exhaust, axis, tip, v[0], lift));
        }
        // Two camshafts that stand close together need smaller lobes to pass each other.
        let gap = if let [a, b] = &sides[..] { b.2.x - a.2.x } else { f32::MAX };
        // A base circle smaller than this would leave a hollow cam.
        if sides.iter().any(|s| gap / 1.75 - s.4 < 0.0085) {
            return None;
        }
        let cams: Vec<Cam> = sides.iter().map(|&(exhaust, axis, tip, v, lift)| {
            let base = (0.15 * b).clamp(0.008, 0.022).min(gap / 1.75 - lift).max(0.0055);
            let c = tip + axis * (bucket(g, v, base).top + base);
            Cam { exhaust, x: c.x, z: c.y, base, axis }
        }).collect();
        let reach = cams.iter().map(|c| (c.x - d.e).abs() + c.base + 0.28 * b).fold(port_width(g, d), f32::max);
        let half_w = (0.5 * d.width).max(reach);
        let rim = d.head_top - 0.08 * b;
        let top = cams.iter().map(|c| c.z + c.base + 0.20 * b).fold(d.head_top, f32::max);
        Some(HeadPlan { half_w, rim, top, cams, inside: false, buckets: true, drive: None, chain: None })
    }

    fn with_adjusters(g: &EngineGeometry, d: &Dims, inside: bool) -> HeadPlan {
        let b = d.b;
        // Of each side: its axis, the centre of its rollers and their radius, the lift there, the ends of its gear.
        let mut sides = Vec::new();
        for exhaust in [false, true] {
            let v: Vec<_> = g.valves.iter().filter(|v| v.exhaust == exhaust).collect();
            if v.is_empty() {
                continue;
            }
            let n = v.len() as f32;
            let (x, y) = (v.iter().map(|v| v.x as f32).sum::<f32>() / n, v.iter().map(|v| v.y as f32).sum::<f32>() / n);
            let ax = d.roof_axis(g.roof, x, y);
            let axis = Vec2::new(ax.x, ax.z).normalize_or(Vec2::Y);
            let seat = Vec2::new(d.e + x, d.deck + d.roof_at(g.roof, x, y));
            let dh = v.iter().map(|v| v.head_diameter as f32).sum::<f32>() / n;
            let lift = g.lift_curves[usize::from(exhaust)].iter().fold(0.0, |a: f64, &l| a.max(l)) as f32;
            // Tip of the closed valve (same length as in the scene) and the roller of its finger.
            let tip = seat + axis * (v.iter().map(|v| d.stem(g.roof, v)).sum::<f32>() / n);
            let finger = Finger::new(dh, lobe_width(v[0]));
            let at = finger::frame(Vec3::new(tip.x, 0.0, tip.y), Vec3::new(axis.x, 0.0, axis.y), out(exhaust, inside));
            let ends = [finger.reach(), -0.45 * dh, 0.45 * dh].map(|x| (at.transform_point3(Vec3::X * x).x - d.e).abs());
            sides.push((exhaust, axis, at.transform_point3(Vec3::new(finger.roller.x, 0.0, finger.roller.y)), finger.r, finger.roller_at(0.0).distance(finger.roller_at(lift)), ends.into_iter().fold(0.0, f32::max)));
        }
        // Two camshafts that stand close together need smaller lobes to pass each other.
        let gap = if let [a, b] = &sides[..] { b.2.x - a.2.x } else { f32::MAX };
        let cams: Vec<Cam> = sides.iter().map(|&(exhaust, axis, roller, r, lift, ..)| {
            let base = (0.15 * b).clamp(0.008, 0.022).min(0.5 * gap - lift).max(0.0055);
            let c = Vec2::new(roller.x, roller.z) + axis * (r + base);
            Cam { exhaust, x: c.x, z: c.y, base, axis }
        }).collect();
        let reach = cams.iter().map(|c| (c.x - d.e).abs() + c.base + 0.28 * b).chain(sides.iter().map(|s| s.5 + 0.17 * b)).fold(port_width(g, d), f32::max);
        let half_w = (0.5 * d.width).max(reach);
        let rim = d.head_top - 0.08 * b;
        let top = cams.iter().map(|c| c.z + c.base + 0.20 * b).fold(d.head_top, f32::max);
        HeadPlan { half_w, rim, top, cams, inside, buckets: false, drive: None, chain: None }
    }

    /// Whether the fingers and their adjusters keep clear of the wells, of the gear of the other side and of one
    /// another, and the camshafts of the wells.
    fn fingers_clear(&self, g: &EngineGeometry, d: &Dims) -> bool {
        const FREE: f32 = 0.0012;
        if let [a, b] = &self.cams[..] && b.x - a.x < 0.45 * d.b {
            return false;
        }
        // Capsules of each finger: its arms, then its cup with the adjuster under it; and of its spring.
        let gear: Vec<_> = g.valves.iter().map(|v| {
            let (f, at) = finger_place(g, d, self, 1.0, 0.0, v);
            let p = |x: f32, z: f32| at.transform_point3(Vec3::new(x, 0.0, z));
            let (cup, half) = f.sizes();
            let dh = v.head_diameter as f32;
            let arms = (p(0.0, 0.1 * dh), p(f.pivot.x, 0.1 * dh), half);
            let foot = (p(f.pivot.x, f.pivot.y), p(f.pivot.x, f.pivot.y - f.depth()), cup);
            (v, [arms, foot], (p(0.0, 0.0), p(0.0, -(SPRING + RETAINER) * dh), POCKET * dh))
        }).collect();
        let near = |a: &(Vec3, Vec3, f32), b: &(Vec3, Vec3, f32)| {
            let on = |s: &(Vec3, Vec3, f32), t: f32| s.0.lerp(s.1, t);
            (0..=16).map(|i| {
                let q = on(a, i as f32 / 16.0);
                let e = b.1 - b.0;
                q.distance(on(b, ((q - b.0).dot(e) / e.length_squared().max(1e-12)).clamp(0.0, 1.0)))
            }).fold(f32::MAX, f32::min) - a.2 - b.2 < FREE
        };
        for (i, (v, finger, spring)) in gear.iter().enumerate() {
            for (w, other, coil) in &gear[..i] {
                if finger.iter().any(|a| other.iter().any(|b| near(a, b))) || v.exhaust != w.exhaust && (finger.iter().any(|a| near(a, coil)) || other.iter().any(|a| near(a, spring))) {
                    return false;
                }
            }
        }
        for well in wells(g, d, self, 1.0, 0.0) {
            let up = |z: f32| well.tip + well.axis * ((z - well.tip.z) / well.axis.z.max(0.3));
            let tube = (up(cam_floor(g, d, self)), up(self.top), well.r + TUBE);
            if gear.iter().any(|(_, finger, _)| finger.iter().any(|a| near(a, &tube))) {
                return false;
            }
            for (v, ..) in &gear {
                let Some(c) = self.cams.iter().find(|c| c.exhaust == v.exhaust) else { continue };
                let lift = g.lift_curves[usize::from(v.exhaust)].iter().fold(0.0, |a: f64, &l| a.max(l)) as f32;
                let p = up(c.z);
                let (across, along) = ((p.x - c.x).abs() - tube.2 - FREE, (p.y - v.y as f32).abs() - tube.2 - FREE - 0.5 * lobe_width(v));
                if across < c.base || across < c.base + 0.6 * lift && along < 0.0 {
                    return false;
                }
            }
        }
        true
    }
}

/// Least half width of a head, whatever drives its valves: the intake ports and their injectors keep this room beside
/// the gear **[S]**. The ports are routed from the faces of the head, so this also keeps their paths, and with them the
/// height of the head.
fn port_width(g: &EngineGeometry, d: &Dims) -> f32 {
    let b = d.b;
    let base = (0.15 * b).clamp(0.008, 0.022);
    [false, true].into_iter().fold(0.0, |most, exhaust| {
        let v: Vec<_> = g.valves.iter().filter(|v| v.exhaust == exhaust).collect();
        if v.is_empty() {
            return most;
        }
        let n = v.len() as f32;
        let (x, y) = (v.iter().map(|v| v.x as f32).sum::<f32>() / n, v.iter().map(|v| v.y as f32).sum::<f32>() / n);
        let ax = d.roof_axis(g.roof, x, y);
        let dh = v.iter().map(|v| v.head_diameter as f32).sum::<f32>() / n;
        let up = v.iter().map(|v| d.stem(g.roof, v)).sum::<f32>() / n + 0.44 * dh + base;
        most.max((x + Vec2::new(ax.x, ax.z).normalize_or(Vec2::Y).x * up).abs() + base + 0.28 * b)
    })
}

/// Radius of the pocket of a valve spring in the head over the valve head diameter **[S]**: just around its cup.
const POCKET: f32 = 0.41;

/// Bucket of a valve under a cam of base radius `base`: as wide as its neighbours of the same side allow.
pub fn bucket(g: &EngineGeometry, v: &ValveGeom, base: f32) -> Bucket {
    let near = g.valves.iter().filter(|o| !std::ptr::eq(*o, v) && o.exhaust == v.exhaust).map(|o| (o.x - v.x).hypot(o.y - v.y) as f32);
    let room = near.fold(f32::MAX, |m, l| m.min(0.5 * l - 0.0006));
    Bucket::new(v.head_diameter as f32, room, base, &g.lift_curves[usize::from(v.exhaust)])
}

/// Bucket of a valve and its place in the frame of its bank: origin at the tip of the closed valve, z along it.
pub fn bucket_place(g: &EngineGeometry, d: &Dims, plan: &HeadPlan, side: f32, axial: f32, v: &ValveGeom) -> (Bucket, Mat4) {
    let (seat, u) = seat_frame(g, d, side, axial, v);
    let base = plan.cams.iter().find(|c| c.exhaust == v.exhaust).map_or(0.01, |c| c.base);
    (bucket(g, v, base), pose(seat + u * d.stem(g.roof, v), u))
}

/// Radius of what moves about a valve above its seat: the retainer of its spring, or its bucket.
fn gear_radius(plan: &HeadPlan, v: &ValveGeom) -> f32 {
    let dh = v.head_diameter as f32;
    if plan.buckets { 0.50 * dh } else { 0.385 * dh }
}

/// Direction along x from a valve to its adjuster, in a head of side +1.
fn out(exhaust: bool, inside: bool) -> f32 {
    if exhaust == inside { -1.0 } else { 1.0 }
}

/// Finger of a valve and its place in the frame of its bank.
pub fn finger_place(g: &EngineGeometry, d: &Dims, plan: &HeadPlan, side: f32, axial: f32, v: &ValveGeom) -> (Finger, Mat4) {
    let (seat, u) = seat_frame(g, d, side, axial, v);
    (Finger::new(v.head_diameter as f32, lobe_width(v)), finger::frame(seat + u * d.stem(g.roof, v), u, side * out(v.exhaust, plan.inside)))
}

/// Free height between the seat of a valve spring and its retainer, valve closed, over the valve
/// head diameter **[S]**.
pub const SPRING: f32 = 0.85;

/// Place of the spring under the retainer of a stem of length `len`: `(foot, length)`.
pub fn spring_place(len: f32, dh: f32) -> (f32, f32) {
    let l = (SPRING * dh).min(0.5 * len);
    (len - RETAINER * dh - l, l)
}

/// Distance from the valve tip to the underside of the spring retainer over the head diameter.
pub const RETAINER: f32 = 0.13;

/// Floor of the cam box: the valve springs stand a little below it.
pub fn cam_floor(g: &EngineGeometry, d: &Dims, plan: &HeadPlan) -> f32 {
    let low = g.valves.iter().map(|v| {
        let (x, y) = (v.x as f32, v.y as f32);
        let len = d.stem(g.roof, v);
        d.deck + d.roof_at(g.roof, x, y) + d.roof_axis(g.roof, x, y).z * spring_place(len, v.head_diameter as f32).0
    });
    (low.fold(f32::MAX, f32::min) + 0.06 * d.b).min(plan.rim - 0.15 * d.b)
}

/// Everything built once per engine. World frame unless noted.
#[derive(Debug, Clone, Default)]
pub struct EngineParts {
    /// Block and crankcase.
    pub block: Mesh,
    /// Main bearing walls.
    pub bulkheads: Mesh,
    /// Heads, one per bank (bank frame).
    pub heads: Vec<Mesh>,
    /// Covers over the camshafts, one per bank (bank frame).
    pub covers: Vec<Mesh>,
    /// Cover trim (filler cap, screws), one per bank (bank frame).
    pub trims: Vec<Mesh>,
    /// Gaskets, one per bank (bank frame).
    pub gaskets: Vec<Mesh>,
    /// Oil pan.
    pub sump: Mesh,
    /// Timing cover.
    pub front: Mesh,
    /// Front walls of the covers over the camshafts, when a chain runs behind (world frame).
    pub front_covers: Vec<Mesh>,
    /// Fixed parts of the timing chains, but for the cover around the crankshaft.
    pub chain: Option<chain::Fixed>,
    /// Fixed parts of the timing drive, but for its cover.
    pub timing: Option<timing_parts::Fixed>,
    /// Screws of the crankcase.
    pub screws: Mesh,
    /// Cooling fins of an air-cooled engine.
    pub fins: Mesh,
    /// Walls of the combustion chambers, one mesh per bank (bank frame): the part of the head that
    /// the gas heats.
    pub chambers: Vec<Mesh>,
    /// Heads as closed solids, for the tests.
    #[cfg(test)]
    pub solid_heads: Vec<Mesh>,
    /// Lower end of the guide of each valve, along the valve from its seat, m.
    pub guide_feet: Vec<f32>,
    /// Port surfaces of the heads, in the order of the ports (world frame).
    pub ports: Vec<Mesh>,
}

/// A port cast in a head.
#[derive(Debug, Clone)]
pub struct Port {
    /// Bank of the head.
    pub bank: usize,
    /// Axial place of the cylinder.
    pub axial: f32,
    /// Exhaust side.
    pub exhaust: bool,
    /// Centre line from the valves to the flange, world frame.
    pub path: Vec<Vec3>,
    /// Arc-length fraction of its points along the pipe of the simulation.
    pub s: Vec<f32>,
    /// Bore radius.
    pub r: f32,
    /// Cells of the pipe.
    pub n_cells: usize,
}

/// Radius of the throat above a valve seat, which is the bore of its insert, over the head diameter **[S]**.
const THROAT: f32 = 0.43;

/// Frame of the seat of a valve in its bank: centre of the seat and outward axis.
fn seat_frame(g: &EngineGeometry, d: &Dims, side: f32, axial: f32, v: &ValveGeom) -> (Vec3, Vec3) {
    let (x, y) = (v.x as f32, v.y as f32);
    let h = d.roof_axis(g.roof, x, y);
    (Vec3::new(d.e + side * x, y - axial, d.deck + d.roof_at(g.roof, x, y)), Vec3::new(side * h.x, h.y, h.z))
}

/// Size of the plugs over that of an M14 plug with its 16 mm hexagon: smaller where a valve seat or a valve spring
/// stands close (M12, M10 and M8 plugs have 14 to 10 mm hexagons).
pub fn plug_size(g: &EngineGeometry, d: &Dims, plan: &HeadPlan) -> f32 {
    let mut k = 1.0f32;
    for p in &g.plugs {
        for v in &g.valves {
            k = k.min(((p[0] - v.x).hypot(p[1] - v.y) as f32 - seat_radius(g, v) - 0.0024) / PLUG[0]);
        }
        if plan.cams.is_empty() {
            continue;
        }
        let (tip, u) = plug_frame(g, d, plan, 1.0, 0.0, p);
        let off = |q: Vec3| (q - tip).reject_from(u).length();
        for v in &g.valves {
            let dh = v.head_diameter as f32;
            let (seat, w) = seat_frame(g, d, 1.0, 0.0, v);
            let len = d.stem(g.roof, v);
            let (foot, _) = spring_place(len, dh);
            let near = (0..=12).map(|i| off(seat + w * (foot + (len - foot) * i as f32 / 12.0))).fold(f32::MAX, f32::min);
            k = k.min((near - gear_radius(plan, v) - 0.0009 - TUBE) / PLUG[2]);
        }
        if let Some(i) = chamber_injector(g, d, plan, 1.0, 0.0).filter(|i| i.well) {
            let near = (0..=12).map(|n| off(i.tip + i.axis * ((i.nose + i.body) * n as f32 / 12.0))).fold(f32::MAX, f32::min);
            k = k.min((near - INJECTOR_WELL - 2.0 * TUBE - 0.0005) / PLUG[2]);
        }
    }
    k.max(0.5)
}

/// Radii of an M14 plug, m: thread, corners of its hexagon, well around them **[S]**.
pub const PLUG: [f32; 3] = [0.007, 0.00924, 0.0106];
/// Distance of the middle of the spark gap from the roof along the plug, m: the place where the simulation lights the
/// charge (`PLUG_PROTRUSION_MM` of sim-core).
pub const GAP_DEPTH: f32 = 0.002;
/// Half of the spark gap, m: 0.8 mm between the electrodes **[S]**.
pub const HALF_GAP: f32 = 0.0004;

/// Spark plug of size `k` (see [`plug_size`]; local: axis +z, roof of the chamber at the origin): its shell with the
/// ground electrode and the terminal, its alumina insulator, and the noble-metal tips of the electrodes. Proportions of
/// an M14 plug with a tapered 1.25 mm thread **[S]**.
pub fn spark_plug(k: f32) -> (Mesh, Mesh, Mesh) {
    let (r, hex) = (PLUG[0], PLUG[1]);
    // Written for an M14 plug, then scaled; the gap keeps its place and its width.
    let (gap, h) = (-GAP_DEPTH / k, HALF_GAP / k);
    let mut thread = vec![(0.0046, 0.0100), (0.0048, 0.0004), (0.0052, 0.0), (0.0060, 0.0), (r - 0.0007, 0.0010)];
    let pitch = 0.00125;
    for i in 0..13 {
        let z = 0.0012 + pitch * i as f32;
        thread.extend([(r - 0.0007, z), (r, z + 0.42 * pitch), (r, z + 0.54 * pitch), (r - 0.0007, z + 0.96 * pitch)]);
    }
    thread.extend([(r - 0.0008, 0.0178), (r - 0.0008, 0.0192), (0.0088, 0.0192)]);
    let mut metal = Mesh::lathe(&thread, 48);
    // Crushed gasket, collar, hexagon, rolled edge over the insulator.
    metal.append(&Mesh::lathe_smooth(&(0..=12).map(|i| { let a = TAU * i as f32 / 12.0; (0.0082 + 0.0012 * a.cos(), 0.0200 + 0.0008 * a.sin()) }).collect::<Vec<_>>(), 40));
    metal.append(&Mesh::lathe_soft(&[(0.0088, 0.0192), (0.0090, 0.0206), (0.0090, 0.0232), (0.0070, 0.0232)], 48, 0.0004));
    let flats: Vec<Vec2> = (0..6).map(|i| Vec2::from_angle(TAU * i as f32 / 6.0) * hex).collect();
    metal.append(&bevelled(&flats, 0.0230, 0.0318, 0.0007));
    metal.append(&Mesh::lathe_soft(&[(0.0076, 0.0316), (0.0076, 0.0332), (0.0068, 0.0342), (0.0060, 0.0342)], 48, 0.0005));
    // Terminal.
    metal.append(&Mesh::lathe_soft(&[(0.0, 0.0600), (0.0030, 0.0600), (0.0030, 0.0632), (0.0024, 0.0640), (0.0024, 0.0656), (0.0032, 0.0664), (0.0032, 0.0690), (0.0022, 0.0700), (0.0, 0.0700)], 40, 0.0003));
    // Ground electrode: a flat wire welded on the end of the shell, bent over the centre one.
    let (w, t) = (0.0013, 0.0013);
    let low = gap - h - 0.0003 - 0.5 * t;
    let bend = 0.0017;
    let x = 0.0056;
    let mut path = vec![Vec2::new(x, 0.0006), Vec2::new(x, 0.4 * (low + bend))];
    path.extend((0..=10).map(|i| { let a = 0.5 * PI * i as f32 / 10.0; Vec2::new(x - bend + bend * a.cos(), low + bend - bend * a.sin()) }));
    path.push(Vec2::new(-0.0009, low));
    metal.append(&flat_wire(&path, w, 0.5 * t));

    // Insulator: nose inside the shell, ribs against flashover, neck of the terminal.
    let mut nose = vec![(0.0012, gap + h + 0.0016), (0.0021, gap + h + 0.0017), (0.0025, gap + h + 0.0024), (0.0042, 0.0096), (0.0046, 0.0100)];
    nose.dedup();
    let mut ceramic = Mesh::lathe_soft(&nose, 40, 0.0004);
    let mut body = vec![(0.0060, 0.0336), (0.0060, 0.0385)];
    for i in 0..5 {
        let z = 0.0385 + 0.0030 * i as f32;
        body.extend([(0.0050, z + 0.0005), (0.0050, z + 0.0014), (0.0060, z + 0.0020), (0.0060, z + 0.0030)]);
    }
    body.extend([(0.0052, 0.0550), (0.0046, 0.0604), (0.0, 0.0604)]);
    ceramic.append(&Mesh::lathe_soft(&body, 48, 0.0004));

    // Centre electrode with its fine tip, and the pad of the other one.
    let (a, fine) = (gap + h, 0.0004 / k.max(0.5));
    let mut tips = Mesh::lathe_soft(&[(0.0, a), (fine, a), (fine, a + 0.0007), (0.0011, a + 0.0012), (0.0011, a + 0.0030), (0.0, a + 0.0030)], 32, 0.00008);
    tips.append(&Mesh::lathe_soft(&[(0.0, gap - h - 0.0004), (1.2 * fine, gap - h - 0.0004), (1.2 * fine, gap - h), (0.0, gap - h)], 32, 0.00008));
    let size = Mat4::from_scale(Vec3::splat(k));
    (metal.transformed(size), ceramic.transformed(size), tips.transformed(size))
}

/// Wire of rectangular section along `path` in the x-z plane: half width `w` along y, half thickness `t`.
fn flat_wire(path: &[Vec2], w: f32, t: f32) -> Mesh {
    let mut m = Mesh::default();
    let n = path.len();
    let along = |i: usize| (path[(i + 1).min(n - 1)] - path[i.saturating_sub(1)]).normalize_or(Vec2::X);
    // Corners with their normals: two faces and two edges.
    let ring = |i: usize| {
        let o = along(i).perp();
        let at = |a: f32, y: f32| { let p = path[i] + o * a; Vec3::new(p.x, y, p.y) };
        let up = Vec3::new(o.x, 0.0, o.y);
        [(at(t, w), up), (at(t, -w), up), (at(t, -w), -Vec3::Y), (at(-t, -w), -Vec3::Y), (at(-t, -w), -up), (at(-t, w), -up), (at(-t, w), Vec3::Y), (at(t, w), Vec3::Y)]
    };
    for i in 0..n - 1 {
        let (a, b) = (ring(i), ring(i + 1));
        for k in 0..4 {
            let v = [a[2 * k], b[2 * k], b[2 * k + 1], a[2 * k + 1]].map(|(p, q)| m.vertex(p, q));
            m.quad(v[0], v[1], v[2], v[3]);
        }
    }
    for (i, out) in [(0, -1.0f32), (n - 1, 1.0)] {
        let u = along(i) * out;
        let r = ring(i);
        let v = [r[0].0, r[2].0, r[4].0, r[6].0].map(|p| m.vertex(p, Vec3::new(u.x, 0.0, u.y)));
        if out > 0.0 { m.quad(v[3], v[2], v[1], v[0]) } else { m.quad(v[0], v[1], v[2], v[3]) }
    }
    // Faces outwards whatever the way of the path.
    let p = m.positions.clone();
    for t in m.indices.chunks_mut(3) {
        let n = (p[t[1] as usize] - p[t[0] as usize]).cross(p[t[2] as usize] - p[t[0] as usize]);
        if n.dot(m.normals[t[0] as usize]) < 0.0 {
            t.swap(1, 2);
        }
    }
    m
}

/// Thickness of the tubes that lead to the plugs through the cam box, m **[S]**.
const TUBE: f32 = 0.0014;
/// Radius of the well of an upright injector, m **[S]**.
const INJECTOR_WELL: f32 = 0.0100;

/// Hole that goes through a head to a chamber from its top, in the frame of the bank.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Well {
    pub(crate) tip: Vec3,
    pub(crate) axis: Vec3,
    /// Radius of the thread or nose.
    pub(crate) nose: f32,
    /// Radius of the well above it.
    pub(crate) r: f32,
    /// Distance from the tip to the floor of the well.
    pub(crate) seat: f32,
}

/// Tip and axis of spark plug `p` in the frame of its bank. Under a pent roof or a flat head the plug
/// leans so as to come out between the camshafts **[S]**.
pub fn plug_frame(g: &EngineGeometry, d: &Dims, plan: &HeadPlan, side: f32, axial: f32, p: &[f64; 2]) -> (Vec3, Vec3) {
    let (x, y) = (p[0] as f32, p[1] as f32);
    let z = d.roof_at(g.roof, x, y);
    let u = match (g.roof, &plan.cams[..]) {
        (RoofGeom::PentRoof(..) | RoofGeom::Flat, [a, .., c]) => Vec3::new(0.5 * (a.x + c.x) - d.e - x, 0.0, 0.5 * (a.z + c.z) - d.deck - z).normalize_or(Vec3::Z),
        _ => d.roof_axis(g.roof, x, y),
    };
    (Vec3::new(d.e + side * x, y - axial, d.deck + z), Vec3::new(side * u.x, u.y, u.z))
}

/// How an injector stands: its tip, its axis (outwards), the lengths of its nose and of its body behind it, m.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct InjectorSite {
    /// Tip, where the holes are.
    pub tip: Vec3,
    /// Unit axis, away from the tip.
    pub axis: Vec3,
    /// Length of the thin nose.
    pub nose: f32,
    /// Length of the body, up to the rail.
    pub body: f32,
    /// Stands in a well through the cam box, like a plug.
    pub well: bool,
}

/// Radii of the nose, of the body and of the fuel rail of an injector, m **[S]**.
pub const INJECTOR: [f32; 3] = [0.0037, 0.0088, 0.0085];
/// Reach of the connector of a port injector from its axis, m **[S]**.
const CONNECTOR: f32 = 0.018;
/// Slope of an injector that lies under a port, rad **[S]**.
const LYING: f32 = 0.17;

/// Side of the head under whose port a direct injector lies (true: exhaust); `None` when it stands in a well or there
/// is none. It lies when it is near the edge of the bore.
fn lying(g: &EngineGeometry, d: &Dims) -> Option<bool> {
    match g.injector?.place {
        InjectorPlace::Chamber([x, _]) if x.abs() as f32 > 0.30 * d.b => Some(x > 0.0),
        _ => None,
    }
}

/// Axis (head side +1) of a well of radius `r` from the place `p` of the roof to the cover, that passes beside the
/// springs, the fingers and the lobes: the least tilted one, or the one with the most room.
fn clear_axis(g: &EngineGeometry, d: &Dims, plan: &HeadPlan, p: &[f64; 2], r: f32) -> Vec3 {
    let (tip, rest) = plug_frame(g, d, plan, 1.0, 0.0, p);
    let Some(top) = plan.cams.iter().map(|c| c.z).reduce(f32::max) else { return rest };
    let gears: Vec<_> = g.valves.iter().map(|v| {
        let dh = v.head_diameter as f32;
        let (seat, w) = seat_frame(g, d, 1.0, 0.0, v);
        let len = d.stem(g.roof, v);
        let lift = g.lift_curves[usize::from(v.exhaust)].iter().fold(0.0, |m: f64, &l| m.max(l)) as f32;
        (seat + w * spring_place(len, dh).0, seat + w * (len + 0.3 * dh), gear_radius(plan, v), v, lift)
    }).collect();
    let room = |axis: Vec3| {
        let mut m = f32::MAX;
        for i in 0..=30 {
            let q = tip + axis * ((plan.top - tip.z) / axis.z.max(0.3) * (0.15 + 0.85 * i as f32 / 30.0));
            for (a, b, rs, v, lift) in &gears {
                let e = *b - *a;
                let t = ((q - *a).dot(e) / e.length_squared()).clamp(0.0, 1.0);
                m = m.min(q.distance(*a + e * t) - rs);
                // Its lobe, all the way around.
                for c in plan.cams.iter().filter(|c| c.exhaust == v.exhaust) {
                    let along = (q.y - v.y as f32).abs() - 0.5 * lobe_width(v) - 0.0035;
                    let across = (q.x - c.x).hypot(q.z - c.z) - c.base - lift;
                    m = m.min(if along > 0.0 && across > 0.0 { along.hypot(across) } else { along.max(across) });
                }
            }
        }
        m - r
    };
    let up = (top - tip.z).max(0.01);
    let foot = tip + rest * (up / rest.z.max(0.3));
    let mut best = (f32::MIN, f32::MAX, rest);
    for i in -12i32..=12 {
        for j in -20i32..=20 {
            let to = foot + Vec3::new(i as f32 * 0.0015, j as f32 * 0.0015, 0.0);
            if (to.y).abs() > 0.38 * d.pitch {
                continue;
            }
            let axis = (to - tip).normalize();
            let (free, tilt) = (room(axis).min(0.0), Vec2::new(i as f32, j as f32).length());
            if free > best.0 + 1e-5 || free > best.0 - 1e-5 && tilt < best.1 {
                best = (free, tilt, axis);
            }
        }
    }
    best.2
}

/// Direct injector of a cylinder in the frame of its bank: under the port near the edge of the bore, otherwise in a
/// well between the camshafts.
pub fn chamber_injector(g: &EngineGeometry, d: &Dims, plan: &HeadPlan, side: f32, axial: f32) -> Option<InjectorSite> {
    let InjectorPlace::Chamber(p) = g.injector?.place else { return None };
    if let Some(exhaust) = lying(g, d) {
        let (x, y) = (p[0] as f32, p[1] as f32);
        let lat = if exhaust { side } else { -side };
        let tip = Vec3::new(d.e + side * x, y - axial, d.deck + d.roof_at(g.roof, x, y) + 0.0032);
        return Some(InjectorSite { tip, axis: Vec3::new(lat * LYING.cos(), 0.0, LYING.sin()), nose: ((plan.half_w - x.abs()) / LYING.cos() - 0.004).max(0.012), body: 0.036, well: false });
    }
    let (tip, _) = plug_frame(g, d, plan, side, axial, &p);
    let axis = clear_axis(g, d, plan, &p, INJECTOR_WELL + TUBE + 0.001);
    let axis = Vec3::new(side * axis.x, axis.y, axis.z);
    let nose = 0.022;
    Some(InjectorSite { tip, axis, nose, body: ((plan.top - tip.z) / axis.z.max(0.3) + 0.028 - nose).max(0.03), well: true })
}

/// Injector in a port of centre line `path` (from the valves outwards) and radius `r`, at the distance `at` from the
/// valves, aimed at them from the side of `up`.
pub fn port_injector(path: &[Vec3], r: f32, at: f32, up: Vec3) -> Option<InjectorSite> {
    let len = crate::route::length(path);
    let mut left = at.clamp(0.3 * len, (len - 0.006).max(0.3 * len));
    let (mut p, mut out) = (*path.last()?, up);
    for q in path.windows(2) {
        let l = q[0].distance(q[1]);
        if l > 1e-6 {
            out = (q[1] - q[0]) / l;
            if left <= l {
                p = q[0] + out * left;
                break;
            }
        }
        left -= l;
    }
    let n = (up - out * up.dot(out)).normalize_or(out.any_orthonormal_vector());
    let (s, c) = 0.98f32.sin_cos();
    let axis = out * c + n * s;
    Some(InjectorSite { tip: p + axis * (0.93 * r / s), axis, nose: 0.010, body: 0.046, well: false })
}

/// Wells of the plugs and of an upright injector.
pub(crate) fn wells(g: &EngineGeometry, d: &Dims, plan: &HeadPlan, side: f32, axial: f32) -> Vec<Well> {
    let k = plug_size(g, d, plan);
    let mut v: Vec<_> = g.plugs.iter().map(|p| plug_frame(g, d, plan, side, axial, p)).map(|(tip, axis)| Well { tip, axis, nose: k * PLUG[0], r: k * PLUG[2], seat: k * 0.0191 }).collect();
    v.extend(chamber_injector(g, d, plan, side, axial).filter(|i| i.well).map(|i| Well { tip: i.tip, axis: i.axis, nose: INJECTOR[0], r: INJECTOR_WELL, seat: 0.019 }));
    v
}

/// Injector (local: tip at the origin, axis +z): its steel parts, and its moulded body with the connector.
pub fn injector(site: &InjectorSite) -> (Mesh, Mesh) {
    let [rn, rb, _] = INJECTOR;
    let (a, b) = (site.nose, site.nose + site.body);
    // Coil at the foot of the body; a long injector goes on as a tube.
    let coil = a + site.body.min(0.030);
    let mut steel = Mesh::lathe(&[(0.0, -0.0004), (0.45 * rn, -0.0004), (0.8 * rn, 0.0008), (rn, 0.0020), (rn, a), (rb, a), (rb, a + 0.006), (0.0, a + 0.006)], 32);
    steel.append(&Mesh::lathe(&[(0.0, coil), (0.0062, coil), (0.0062, b - 0.007), (0.0072, b - 0.006), (0.0072, b), (0.0, b)], 32));
    let mut body = Mesh::lathe(&[(0.0, a + 0.006), (rb - 0.0004, a + 0.006), (rb - 0.0004, coil - 0.004), (0.0066, coil), (0.0, coil)], 32);
    // Seal of the nose, then the connector, on the top of a tube that stands in a well.
    body.append(&Mesh::lathe(&[(rn, 0.0045), (rn + 0.0002, 0.0050), (rn + 0.0002, 0.0065), (rn, 0.0070)], 24));
    let foot = if site.well { b - 0.022 } else { coil - 0.012 };
    let mouth = [(-0.0050f32, -0.0035f32), (0.0050, -0.0035), (0.0050, 0.0035), (-0.0050, 0.0035)].map(|(x, y)| Vec2::new(x, y));
    body.append(&bevelled(&mouth, 0.0, 0.017, 0.0008).transformed(pose(Vec3::new(0.0, 0.0, foot), Vec3::new(0.0, 0.94, 0.342))));
    (steel, body)
}

/// Fuel rail over the injectors `at` of a bank (all along one line): a tube with a cup on each.
pub fn fuel_rail(at: &[InjectorSite], pitch: f32) -> Mesh {
    let r = INJECTOR[2];
    let end = |i: &InjectorSite| i.tip + i.axis * (i.nose + i.body + 0.6 * r);
    let Some(first) = at.first().map(end) else { return Mesh::default() };
    let far = at.iter().map(end).fold(first, |a, p| if p.distance(first) > a.distance(first) { p } else { a });
    let (first, far) = at.iter().map(end).fold((first, far), |(a, b), p| if p.distance(b) > a.distance(b) { (p, b) } else { (a, b) });
    let along = (far - first).normalize_or(at[0].axis.cross(Vec3::Z).normalize_or(Vec3::X));
    let (a, l) = (first - along * 0.22 * pitch, first.distance(far) + 0.44 * pitch);
    let mut m = Mesh::lathe(&[(0.0, 0.0), (r - 0.001, 0.0), (r, 0.001), (r, l - 0.001), (r - 0.001, l), (0.0, l)], 32).transformed(pose(a, along));
    for i in at {
        let p = i.tip + i.axis * (i.nose + i.body - 0.007);
        m.append(&Mesh::lathe(&[(0.0076, 0.0), (0.0098, 0.0), (0.0098, 0.009), (0.0076, 0.009), (0.0076, 0.0)], 32).transformed(pose(p, i.axis)));
    }
    m
}

/// Ends of the port of one side of a head, in the frame of its cylinder: `(seat, axis, flange,
/// outwards)`. `r`: its radius.
pub fn port_ends(g: &EngineGeometry, d: &Dims, plan: &HeadPlan, side: f32, exhaust: bool, r: f32) -> (Vec3, Vec3, Vec3, Vec3) {
    if g.two_stroke.is_some() {
        return crate::two_stroke::port_ends(g, d, side, exhaust);
    }
    let v: Vec<_> = g.valves.iter().filter(|v| v.exhaust == exhaust).collect();
    let lat = if exhaust { side } else { -side };
    let w = plan.half_w;
    let out = Vec3::new(lat, 0.0, 0.0);
    let n = v.len() as f32;
    let (x, y) = (v.iter().map(|v| v.x as f32).sum::<f32>() / n, v.iter().map(|v| v.y as f32).sum::<f32>() / n);
    let ax = d.roof_axis(g.roof, x, y);
    // Room for an injector and its rail under the port.
    let height = if lying(g, d) == Some(exhaust) { d.port_height(r).max(d.deck + 0.37 * d.b + r) } else { d.port_height(r) };
    (Vec3::new(d.e + side * x, y, d.deck + d.roof_at(g.roof, x, y)), Vec3::new(side * ax.x, ax.y, ax.z), Vec3::new(d.e + lat * w, y, height), out)
}

/// Raises the head until the valve springs stand on the roof of the ports.
pub fn fit_head(g: &EngineGeometry, d: &mut Dims) -> HeadPlan {
    let mut plan = HeadPlan::new(g, d);
    let limit = d.head_top + 1.2 * d.b;
    for _ in 0..8 {
        let mut need = d.head_top;
        // The ports leave from the common width: the gear does not move them before the head has its height.
        let routed = HeadPlan { half_w: (0.5 * d.width).max(port_width(g, d)), ..plan.clone() };
        for l in &g.links {
            let sim_core::engine::snapshot::LinkGeom::Valves { exhaust, port, .. } = l else { continue };
            let Some(p) = g.pipes.get(port.0) else { continue };
            let r = 0.5 * p.d_left.max(p.d_right) as f32;
            let (a, u, c, out) = port_ends(g, d, &routed, 1.0, *exhaust, r);
            if !p.head_port {
                continue;
            }
            let line = crate::route::hermite(a, u, c, out, p.length as f32, 48);
            // The same cavity as in the casting, for a cylinder of the first bank.
            let frame = bank_frame(d.tilt[0], 0.0);
            let n = line.len();
            let port = Port { bank: 0, axial: 0.0, exhaust: *exhaust, path: line.iter().map(|&q| frame.transform_point3(q)).collect(), s: vec![0.0; n], r, n_cells: 1 };
            let cavity = port_cavity(g, d, &routed, 0, &port);
            for v in g.valves.iter().filter(|v| v.exhaust == *exhaust) {
                let dh = v.head_diameter as f32;
                let (s, u) = seat_frame(g, d, 1.0, 0.0, v);
                let (e1, e2) = u.any_orthonormal_pair();
                // Lowest place of the spring seat with a wall between it and the port.
                let free = |t: f32| (0..=16).all(|i| {
                    let w = Vec2::from_angle(TAU * i as f32 / 16.0) * if i == 16 { 0.0 } else { POCKET * dh };
                    cavity.distance(s + u * t + e1 * w.x + e2 * w.y) > 0.040 * d.b
                });
                let foot = (0..400).rev().map(|i| i as f32 * 0.0005).take_while(|&t| free(t)).last().unwrap_or(0.0);
                need = need.max(s.z + (foot + (SPRING + RETAINER) * dh) * u.z + 0.05 * d.b);
            }
        }
        if need - d.head_top < 0.0003 {
            break;
        }
        d.head_top = need.min(limit);
        plan = HeadPlan::new(g, d);
    }
    if g.cam_drive == CamDrive::Chain {
        plan.chain = Chains::new(d, &plan);
    }
    if plan.chain.is_none() {
        plan.drive = Drive::new(d, &plan);
    }
    plan
}

/// Cavity of a port: a runner that divides into one branch per valve.
fn port_cavity(g: &EngineGeometry, d: &Dims, plan: &HeadPlan, k: usize, port: &Port) -> Cavity {
    let world = bank_frame(d.tilt[k], 0.0).inverse();
    let side = if d.tilt[k] > 1e-6 { -1.0 } else { 1.0 };
    let r = port.r;
    let p: Vec<Vec3> = port.path.iter().map(|&q| world.transform_point3(q)).collect();
    let valves: Vec<_> = g.valves.iter().filter(|v| v.exhaust == port.exhaust).map(|v| (seat_frame(g, d, side, port.axial, v), v.head_diameter as f32)).collect();
    // The runner starts where a wall is left between it and the chamber.
    let clear = |q: Vec3| valves.iter().map(|((s, u), _)| (q - *s).dot(*u)).fold(f32::MAX, f32::min) > r + 0.03 * d.b;
    // A plug well may stand in the way: the branches then pass on either side of it, and the runner
    // starts behind.
    let wells = wells(g, d, plan, side, port.axial);
    let wall = wells.iter().map(|w| w.r).fold(0.0, f32::max) + 0.0025;
    let off = |q: Vec3| wells.iter().map(|w| ((q - w.tip).reject_from(w.axis)).length()).fold(f32::MAX, f32::min);
    let blocked = p.iter().any(|&q| off(q) < r + wall);
    let first = p.iter().rposition(|&q| !clear(q) || off(q) < r + wall).map_or(0, |i| i + 1).min(p.len().saturating_sub(2));
    let twin = valves.len() > 1 && blocked;
    let half = r / (valves.len() as f32).sqrt();
    let mut parts: Vec<Prim> = p[first..].iter().step_by(3).chain(p.last()).copied().collect::<Vec<_>>().windows(2).filter(|q| q[0].distance(q[1]) > 1e-5).map(|q| Prim::Round { a: q[0], b: q[1], ra: r, rb: r }).collect();
    let throats = valves.iter().map(|&((foot, axis), dh)| Throat { foot, axis, r: THROAT * dh, ring: SEAT_DEPTH * dh, flare: 0.20 * dh, up: Vec3::Z }).collect();
    for ((s, u), dh) in valves {
        let (a, c) = (s + u * 0.30 * dh, s + u * 0.62 * dh);
        let rt = THROAT * dh;
        parts.push(Prim::Round { a, b: c, ra: rt, rb: rt });
        if let Some(Well { tip: t, axis: w, .. }) = wells.first().filter(|_| twin) {
            // Beside the well, at the height of the flange.
            let z = (p[p.len() - 1].z - t.z) / w.z.max(0.3);
            let at = *t + *w * z;
            let by = Vec3::new(at.x.mul_add(0.7, 0.3 * c.x), at.y + (s.y - at.y).signum() * (half + wall).max((s.y - at.y).abs()), at.z);
            parts.push(Prim::Round { a: c, b: by, ra: rt, rb: half });
            parts.push(Prim::Round { a: by, b: p[first], ra: half, rb: half });
        } else {
            parts.push(Prim::Round { a: c, b: p[first], ra: rt, rb: r });
        }
    }
    Cavity { parts, blend: 0.05 * d.b, throats }
}

/// Splits the triangles of `m` by `class` (0 keeps them in the first mesh).
pub(crate) fn split(m: &Mesh, n: usize, class: impl Fn(Vec3) -> usize + Sync) -> Vec<Mesh> {
    let mut kinds = vec![0usize; m.indices.len() / 3];
    let share = kinds.len().div_ceil(8).max(1);
    std::thread::scope(|s| for (kinds, t) in kinds.chunks_mut(share).zip(m.indices.chunks(3 * share)) {
        s.spawn(|| for (k, t) in kinds.iter_mut().zip(t.chunks(3)) {
            *k = class((m.positions[t[0] as usize] + m.positions[t[1] as usize] + m.positions[t[2] as usize]) / 3.0);
        });
    });
    let mut out = vec![Mesh::default(); n + 1];
    let mut map = vec![vec![u32::MAX; m.positions.len()]; n + 1];
    for (t, k) in m.indices.chunks(3).zip(kinds) {
        let v = [t[0], t[1], t[2]].map(|i| {
            if map[k][i as usize] == u32::MAX {
                map[k][i as usize] = out[k].vertex(m.positions[i as usize], m.normals[i as usize]);
            }
            map[k][i as usize]
        });
        out[k].tri(v[0], v[1], v[2]);
    }
    out
}

/// Head casting of bank `k` as `(casting, chamber walls, port surfaces with their index)`.
fn cast_head(g: &EngineGeometry, d: &Dims, plan: &HeadPlan, k: usize, ports: &[Port], casing: Option<&Casing>, cell: f32) -> (Mesh, Mesh, Vec<(usize, Mesh)>) {
    let solid = head(g, d, plan, k, ports, casing);
    let m = solid.mesh(cell, &[]);
    let mine: Vec<usize> = (0..ports.len()).filter(|&i| ports[i].bank == k).collect();
    let (ax, ..) = bank(g, k);
    let z0 = d.deck + GAP;
    let side = if d.tilt[k] > 1e-6 { -1.0 } else { 1.0 };
    let near = 0.25 * cell;
    let boxes: Vec<(Vec3, Vec3)> = solid.hollow.iter().map(|h| {
        let (lo, hi) = h.parts.iter().map(Prim::bounds).fold((Vec3::MAX, Vec3::MIN), |(l, u), (a, b)| (l.min(a), u.max(b)));
        (lo - Vec3::splat(near + h.blend), hi + Vec3::splat(near + h.blend))
    }).collect();
    let class = |c: Vec3| {
        for &a in &ax {
            let at = Vec3::new(d.e, -a, d.deck);
            let on = match chamber(g, d, at, side) {
                Some(p) => p.distance(c).abs() < near && c.z > z0 + 0.03 * cell,
                None => (c.z - z0).abs() < near && (c - at).truncate().length() < 0.5 * d.b,
            };
            if on {
                return 1;
            }
        }
        solid.hollow.iter().zip(&boxes).position(|(h, b)| c.cmpge(b.0).all() && c.cmple(b.1).all() && h.distance(c).abs() < near).map_or(0, |i| i + 2)
    };
    let mut parts = split(&m, mine.len() + 1, class).into_iter();
    let (casting, chambers) = (parts.next().unwrap_or_default(), parts.next().unwrap_or_default());
    let frame = bank_frame(d.tilt[k], 0.0);
    let ports = mine
        .into_iter()
        .zip(parts)
        .map(|(i, m)| {
            let mut m = m.transformed(frame);
            let port = &ports[i];
            // Cell coordinate of the nearest point of the centre line.
            m.coords = m.positions.iter().map(|&p| {
                let mut best = (f32::MAX, 0.0);
                for (q, s) in port.path.windows(2).zip(port.s.windows(2)) {
                    let e = q[1] - q[0];
                    let t = ((p - q[0]).dot(e) / e.length_squared().max(1e-12)).clamp(0.0, 1.0);
                    let l = p.distance_squared(q[0] + e * t);
                    if l < best.0 {
                        best = (l, s[0] + (s[1] - s[0]) * t);
                    }
                }
                best.1 * port.n_cells as f32
            }).collect();
            (i, m)
        })
        .collect();
    (casting, chambers, ports)
}

/// Combustion chamber over the bore whose deck centre is `at`; none under a flat head. `side`: sign of
/// the head layout of the bank.
pub(crate) fn chamber(g: &EngineGeometry, d: &Dims, at: Vec3, side: f32) -> Option<Prim> {
    let rb = 0.5 * d.b;
    match g.roof {
        RoofGeom::PentRoof(..) => g.roof.pent(rb as f64).map(|p| {
            let (i, e) = (p.intake_slope as f32, p.exhaust_slope as f32);
            let slopes = if side < 0.0 { [e, i] } else { [i, e] };
            Prim::Roof { inv: Mat4::from_translation(-at), r: rb, slopes, r0: rb, z0: -0.02, grow: 0.0 }
        }),
        RoofGeom::Hemispherical => Some(Prim::Round { a: at, b: at + Vec3::Z * 1e-5, ra: rb, rb }),
        RoofGeom::Flat => None,
    }
}

/// Space between the deck and the head, where the gasket lies.
pub(crate) const GAP: f32 = 0.0009;

/// Axial distance of the outer camshaft bearings from the end cylinders.
pub fn end_bearing(d: &Dims) -> f32 {
    axial_margin(d) - 0.19 * d.b
}

/// Of the bearings of a camshaft: its lateral place and height, the radius of its journals and the half width of the
/// caps, their ears for the screws included.
type Bearing = (f32, f32, f32, f32);

/// Bearings of the camshafts of a bank: axial places, and each camshaft.
fn bearing_places(g: &EngineGeometry, d: &Dims, plan: &HeadPlan, k: usize) -> (Vec<f32>, Vec<Bearing>) {
    let b = d.b;
    let (mut ax, lo, hi) = bank(g, k);
    if ax.is_empty() || plan.cams.is_empty() {
        return Default::default();
    }
    ax.sort_by(f32::total_cmp);
    let side = if d.tilt[k] > 1e-6 { -1.0 } else { 1.0 };
    let mut ys = vec![lo - end_bearing(d), hi + end_bearing(d)];
    ys.extend(ax.windows(2).map(|w| 0.5 * (w[0] + w[1])));
    // Two camshafts close together share the room between them.
    let gap = plan.cams.windows(2).map(|c| (c[0].x - c[1].x).abs()).fold(f32::MAX, f32::min);
    let cams = plan.cams.iter().map(|c| {
        let rs = JOURNAL * c.base;
        (d.e + side * (c.x - d.e), c.z, rs, (rs + 0.125 * b).min(0.48 * gap).max(rs + 0.05 * b))
    });
    (ys, cams.collect())
}

/// Half length of a camshaft bearing.
fn bearing_half(d: &Dims) -> f32 {
    0.040 * d.b
}

/// Height of the flat ears of a cap above the axis of its camshaft.
fn cap_ear(rs: f32) -> f32 {
    0.55 * rs
}

/// Adds the camshaft bearings to a head: pedestals with their caps, from the floor of the cam box.
fn bearings(s: &mut Solid, g: &EngineGeometry, d: &Dims, plan: &HeadPlan, k: usize) {
    let b = d.b;
    let (_, lo, hi) = bank(g, k);
    let id = Mat4::IDENTITY;
    let floor = cam_floor(g, d, plan) - 0.004;
    let h = bearing_half(d);
    let (ys, cams) = bearing_places(g, d, plan, k);
    for (x, z, rs, w) in cams {
        for &y in &ys {
            s.then.push(slab(id, Vec3::new(x - w, -y - h, floor), Vec3::new(x + w, -y + h, z), 0.008 * b));
            s.plain.push(slab(id, Vec3::new(x - w, -y - h, z - 0.05 * b), Vec3::new(x + w, -y + h, z + cap_ear(rs)), 0.008 * b));
            s.plain.push(Prim::Cone { a: Vec3::new(x, -y - h, z), b: Vec3::new(x, -y + h, z), ra: rs + 0.045 * b, rb: rs + 0.045 * b });
            // Joint of the cap.
            s.last.push(slab(id, Vec3::new(x - 2.0 * w, -y - 2.0 * h, z - 0.0002), Vec3::new(x + 2.0 * w, -y + 2.0 * h, z + 0.0002), 0.0));
        }
        s.last.push(Prim::Cone { a: Vec3::new(x, -hi - b, z), b: Vec3::new(x, -lo + b, z), ra: rs + 0.0001, rb: rs + 0.0001 });
    }
}

/// Screws of a head (bank frame): those of the caps of the camshaft bearings, and those that hold it on the block.
fn head_screws(g: &EngineGeometry, d: &Dims, plan: &HeadPlan, k: usize) -> Mesh {
    let mut m = Mesh::default();
    let (b, af) = (d.b, (0.085 * d.b).clamp(0.004, 0.009));
    let (ys, cams) = bearing_places(g, d, plan, k);
    for &(x, z, rs, w) in &cams {
        let at = 0.5 * (rs + 0.045 * b * 0.6 + w);
        for (&y, s) in ys.iter().flat_map(|y| [(y, -1.0f32), (y, 1.0)]) {
            if w - rs > 1.25 * af {
                m.append(&bolt(af).transformed(Mat4::from_translation(Vec3::new(x + s * at, -y, z + cap_ear(rs)))));
            }
        }
    }
    // Between the cylinders, over the columns of the block, where the bearings leave room.
    let (floor, af) = (cam_floor(g, d, plan), (0.15 * b).clamp(0.007, 0.015));
    let wall = plan.half_w - 0.09 * b - 0.75 * af;
    for (&y, s) in ys.iter().flat_map(|y| [(y, -1.0f32), (y, 1.0)]) {
        let x = s * (0.66 * b).min(wall);
        if cams.iter().all(|c| (d.e + x - c.0).abs() > c.3 + 0.75 * af) {
            m.append(&bolt(af).transformed(Mat4::from_translation(Vec3::new(d.e + x, -y, floor))));
        }
    }
    m
}

/// Axial places of the cylinders of a bank, and their span with half a bore around.
pub(crate) fn bank(g: &EngineGeometry, k: usize) -> (Vec<f32>, f32, f32) {
    let a: Vec<f32> = g.cylinders.iter().filter(|c| c.bank == k).map(|c| c.axial as f32).collect();
    let (lo, hi) = a.iter().fold((f32::MAX, f32::MIN), |(l, h), &x| (l.min(x), h.max(x)));
    if lo > hi { (a, 0.0, 0.0) } else { (a, lo, hi) }
}

pub(crate) fn slab(frame: Mat4, lo: Vec3, hi: Vec3, round: f32) -> Prim {
    let half = (hi - lo) * 0.5;
    Prim::Slab { inv: (frame * Mat4::from_translation((lo + hi) * 0.5)).inverse(), half, round: round.min(0.95 * half.min_element()) }
}

pub(crate) fn cone(f: Mat4, a: Vec3, b: Vec3, ra: f32, rb: f32) -> Prim {
    Prim::Cone { a: f.transform_point3(a), b: f.transform_point3(b), ra, rb }
}

/// Extent of the crankcase beyond the end cylinders.
fn case_x(crank_x: [f32; 2]) -> (f32, f32) {
    (crank_x[0], crank_x[1])
}

/// Depth of the sump flange below the crankshaft axis.
pub fn flange_z(d: &Dims) -> f32 {
    -(d.rc + 0.12 * d.b)
}

/// Half width of the sump flange.
pub fn flange_y(d: &Dims) -> f32 {
    d.rc + 0.26 * d.b
}

/// Thickness of the timing cover and how far the front pulley stands from the crank end.
pub fn front_depth(d: &Dims, plan: &HeadPlan) -> f32 {
    let belt = plan.drive.as_ref().map(|t| timing_parts::Layers::new(t).front);
    belt.or(plan.chain.as_ref().map(|c| c.layers().nose)).unwrap_or(0.26 * d.b)
}

/// Ends of the sump along the crankshaft: it goes on under the casing of the timing drive.
pub fn sump_x(d: &Dims, plan: &HeadPlan, crank_x: [f32; 2]) -> [f32; 2] {
    let front = plan.chain.as_ref().map(|c| c.layers().front).or(plan.drive.as_ref().map(|_| front_depth(d, plan)));
    [crank_x[0], crank_x[1] + front.unwrap_or(0.0)]
}

/// Radius of the end of the crankshaft, up to the back plate of the timing drive.
pub fn crank_end(d: &Dims) -> f32 {
    0.23 * d.b.min(d.rj / 0.24)
}

/// Boxes that contain the housings: `(world to local, corners)`.
pub fn envelopes(g: &EngineGeometry, d: &Dims, plan: &HeadPlan, crank_x: [f32; 2]) -> Vec<(Mat4, Vec3, Vec3)> {
    if g.two_stroke.is_some() {
        return crate::two_stroke::envelopes(g, d, crank_x);
    }
    let b = d.b;
    let mut v = Vec::new();
    for (k, &tau) in d.tilt.iter().enumerate() {
        let (_, lo, hi) = bank(g, k);
        let inv = bank_frame(tau, 0.0).inverse();
        let m = axial_margin(d);
        let w = 0.5 * d.width;
        // The castings go on in front of the cylinders.
        let front = if plan.driven() { -sump_x(d, plan, crank_x)[1] } else { -hi - m };
        v.push((inv, Vec3::new(d.e - w, front, 0.0), Vec3::new(d.e + w, -lo + m, d.deck)));
        v.push((inv, Vec3::new(d.e - plan.half_w, front, d.deck), Vec3::new(d.e + plan.half_w, -lo + m, plan.top)));
    }
    let y = flange_y(d) + 0.03 * b;
    v.push((Mat4::IDENTITY, Vec3::new(crank_x[0], -y, flange_z(d) - 0.72 * b), Vec3::new(sump_x(d, plan, crank_x)[1], y, d.rc + 0.15 * b)));
    let rf = d.r + 0.9 * b;
    v.push((Mat4::IDENTITY, Vec3::new(crank_x[0] - 0.35 * b, -rf, -rf), Vec3::new(crank_x[0], rf, rf)));
    // Timing drive: in front of the crankcase and heads.
    if plan.driven() {
        v.extend(plan.drive.iter().flat_map(|t| timing_parts::boxes(t, &d.tilt, crank_x[1], crank_end(d))));
        v.extend(plan.chain.iter().flat_map(|c| chain::boxes(c, &d.tilt, crank_x[1], crank_end(d))));
        // Pulley of the accessories.
        let (r, front) = (0.62 * b, crank_x[1] + front_depth(d, plan));
        v.push((Mat4::IDENTITY, Vec3::new(front, -r, -r), Vec3::new(front + 0.31 * b, r, r)));
        return v;
    }
    let top = d.tilt.iter().map(|t| t.cos() * plan.top).fold(0.0, f32::max);
    let side = d.tilt.iter().map(|t| t.sin().abs() * plan.top).fold(0.0, f32::max) + 0.6 * b;
    v.push((Mat4::IDENTITY, Vec3::new(crank_x[1], -side, flange_z(d)), Vec3::new(crank_x[1] + front_depth(d, plan) + 0.3 * b, side, top)));
    v
}

/// Boxes around the fuel rails (world corners), for the routing of the ducts. The ports are taken as they are planned:
/// the ducts are not placed yet.
pub fn rail_boxes(g: &EngineGeometry, d: &Dims, plan: &HeadPlan) -> Vec<(Vec3, Vec3)> {
    use sim_core::engine::snapshot::LinkGeom;
    // A single injector stands on a duct: no rail, nothing to keep clear at the ports.
    let Some(place) = g.injector.map(|i| i.place).filter(|_| g.single_point().is_none()) else { return Vec::new() };
    (0..d.tilt.len()).filter_map(|k| {
        let side = if d.tilt[k] > 1e-6 { -1.0 } else { 1.0 };
        let ends = g.cylinders.iter().enumerate().filter(|(_, c)| c.bank == k).filter_map(|(i, c)| {
            let site = match place {
                InjectorPlace::Chamber(_) => chamber_injector(g, d, plan, side, 0.0)?,
                InjectorPlace::Port(at) => {
                    let p = g.links.iter().find_map(|l| match l {
                        LinkGeom::Valves { cylinder, exhaust: false, port } if *cylinder == i => g.pipes.get(port.0).filter(|p| p.head_port),
                        _ => None,
                    })?;
                    let r = 0.5 * p.d_left.max(p.d_right) as f32;
                    let (a, u, c, out) = port_ends(g, d, plan, side, false, r);
                    port_injector(&crate::route::hermite(a, u, c, out, p.length as f32, 48), r, at as f32, Vec3::Z)?
                }
            };
            Some(bank_frame(d.tilt[k], c.axial as f32).transform_point3(site.tip + site.axis * (site.nose + site.body + 0.6 * INJECTOR[2])))
        });
        let (lo, hi) = ends.fold((Vec3::MAX, Vec3::MIN), |(l, h), p| (l.min(p), h.max(p)));
        let grow = Vec3::new(0.22 * d.pitch, INJECTOR[2] + 0.001, INJECTOR[2] + 0.001);
        (lo.x <= hi.x).then_some((lo - grow, hi + grow))
    }).collect()
}

fn axial_margin(d: &Dims) -> f32 {
    (0.5 * d.pitch).max(0.5 * d.b + 0.14 * d.b)
}

/// Plate with a round hole, between z0 and z1: `outline(angle)` is the outer radius.
pub(crate) fn plate(outline: impl Fn(f32) -> f32, r: f32, z0: f32, z1: f32, segs: usize) -> Mesh {
    let mut m = Mesh::default();
    for k in 0..segs {
        let (a, b) = (TAU * k as f32 / segs as f32, TAU * (k + 1) as f32 / segs as f32);
        let (ua, ub) = (Vec2::from_angle(a), Vec2::from_angle(b));
        let (oa, ob) = (ua * outline(a), ub * outline(b));
        for (z, up) in [(z0, false), (z1, true)] {
            let v = [ua * r, oa, ob, ub * r].map(|p| m.vertex(p.extend(z), if up { Vec3::Z } else { -Vec3::Z }));
            if up { m.quad(v[0], v[1], v[2], v[3]) } else { m.quad(v[3], v[2], v[1], v[0]) }
        }
        let e = ob - oa;
        let n = Vec3::new(e.y, -e.x, 0.0);
        let v = [oa.extend(z0), ob.extend(z0), ob.extend(z1), oa.extend(z1)].map(|p| m.vertex(p, n));
        m.quad(v[0], v[1], v[2], v[3]);
        let v = [(ua, z0), (ub, z0), (ub, z1), (ua, z1)].map(|(u, z)| m.vertex((u * r).extend(z), -u.extend(0.0)));
        m.quad(v[3], v[2], v[1], v[0]);
    }
    m
}

/// Builds the fixed parts. `ports`: the ports cast in the heads.
pub fn build(g: &EngineGeometry, d: &Dims, plan: &HeadPlan, crank_x: [f32; 2], ports: &[Port], detail: Detail) -> EngineParts {
    if g.two_stroke.is_some() {
        return crate::two_stroke::build(g, d, plan, crank_x, detail);
    }
    let q = detail.0.clamp(0.4, 2.0);
    let cell = |k: f32| (k * d.b).clamp(0.0016, 0.0060) / q;
    let mut out = EngineParts { ports: vec![Mesh::default(); ports.len()], ..Default::default() };
    let casing = Casing::new(d, plan, crank_x[1], crank_end(d));
    let casing = casing.as_ref();
    let bottom = sump_x(d, plan, crank_x);
    // One task per casting.
    std::thread::scope(|s| {
        let front = casing.map(|c| s.spawn(move || {
            let mut parts = vec![(Part::Block, block(g, d, crank_x, casing))];
            for k in 0..d.tilt.len() {
                parts.push((Part::Head(k), head(g, d, plan, k, ports, casing)));
                parts.push((Part::Cover(k), cover(g, d, plan, k, casing)));
            }
            c.fronts(&parts.iter().map(|p| (p.0, &p.1)).collect::<Vec<_>>(), flange_z(d), cell(0.026))
        }));
        let block = s.spawn(|| block(g, d, crank_x, casing).mesh(cell(0.034), &[]));
        let sump = s.spawn(|| sump(d, bottom).mesh(cell(0.034), &[]));
        let heads: Vec<_> = (0..d.tilt.len())
            .map(|k| {
                s.spawn(move || {
                    let head = cast_head(g, d, plan, k, ports, casing, 0.72 * cell(0.020));
                    let cover = if plan.cams.is_empty() { Mesh::default() } else { cover(g, d, plan, k, casing).mesh(cell(0.032), &[]) };
                    (head, cover)
                })
            })
            .collect();
        out.block = block.join().unwrap_or_default();
        out.sump = sump.join().unwrap_or_default();
        (out.front, out.front_covers) = front.and_then(|f| f.join().ok()).unwrap_or_default();
        for h in heads {
            let ((h, chamber, ports), c) = h.join().unwrap_or_default();
            #[cfg(test)]
            {
                let mut solid = h.clone();
                solid.append(&chamber);
                let back = bank_frame(d.tilt[out.solid_heads.len()], 0.0).inverse();
                ports.iter().for_each(|p| solid.append(&p.1.transformed(back)));
                solid.coords.clear();
                out.solid_heads.push(solid);
            }
            out.heads.push(h);
            out.chambers.push(chamber);
            for (i, m) in ports {
                out.ports[i] = m;
            }
            out.covers.push(c);
        }
    });
    out.guide_feet = guide_feet(g, d, plan, ports);
    out.bulkheads = bulkheads(g, d, crank_x);
    match plan.drive.as_ref().zip(casing) {
        Some((t, c)) => {
            let mut parts = timing_parts::fixed(t, plan, crank_x[1], crank_end(d), c.eye, &c.bolts);
            out.front.append(&std::mem::take(&mut parts.cover));
            out.timing = Some(parts);
        }
        None if plan.chain.is_none() => out.front = front(d, plan, crank_x),
        None => {}
    }
    out.chain = plan.chain.as_ref().map(|c| {
        let mut parts = c.fixed(crank_x[1], 0.80 * d.b);
        out.front.append(&std::mem::take(&mut parts.cover));
        parts
    });
    out.screws = screws(d, bottom);
    for k in 0..d.tilt.len() {
        out.trims.push(trim(g, d, plan, k, casing));
        out.gaskets.push(gasket(g, d, k, casing));
    }
    if g.air_cooled {
        out.fins = fins(g, d, plan);
    }
    out
}

fn block(g: &EngineGeometry, d: &Dims, crank_x: [f32; 2], casing: Option<&Casing>) -> Solid {
    let b = d.b;
    let rb = 0.5 * b;
    let (x0, x1) = case_x(crank_x);
    // Place up to which its sections go on.
    let end = casing.map_or(x1, Casing::reach);
    let (fz, fy) = (flange_z(d), flange_y(d));
    let id = Mat4::IDENTITY;
    let rcase = (d.rc + 0.17 * b).max(big_end_reach(d) + 0.08 * b);
    let mut s = Solid { blend: 0.07 * b, ..Default::default() };
    // Crankcase: a barrel about the crankshaft on a skirt down to the sump flange.
    s.add.push(Prim::Cone { a: Vec3::X * x0, b: Vec3::X * end, ra: rcase, rb: rcase });
    s.add.push(slab(id, Vec3::new(x0, -(rcase - 0.02 * b), fz), Vec3::new(end, rcase - 0.02 * b, 0.1 * b), 0.03 * b));
    s.add.push(slab(id, Vec3::new(x0, -fy, fz), Vec3::new(end, fy, fz + 0.09 * b), 0.012 * b));
    let inner = d.rc + 0.075 * b;
    let wall = 0.075 * b;
    s.cut.push(Prim::Cone { a: Vec3::X * (x0 + wall), b: Vec3::X * (x1 - wall), ra: inner, rb: inner });
    s.cut.push(slab(id, Vec3::new(x0 + wall, -inner, fz - 0.2 * b), Vec3::new(x1 - wall, inner, 0.0), 0.02 * b));
    s.cut.push(Prim::Cone { a: Vec3::X * (x0 - 0.1), b: Vec3::X * casing.map_or(x1 + 0.1, |_| x1 + 0.0003), ra: d.rj + 0.01 * b, rb: d.rj + 0.01 * b });
    for (k, &tau) in d.tilt.iter().enumerate() {
        let (ax, lo, hi) = bank(g, k);
        let f = bank_frame(tau, 0.0);
        let m = axial_margin(d);
        let y0 = front_y(g, k, m, casing);
        let z0 = 0.35 * d.bore_bottom;
        if g.air_cooled {
            for &a in &ax {
                s.add.push(cone(f, Vec3::new(d.e, -a, z0), Vec3::new(d.e, -a, d.deck), rb + 0.09 * b, rb + 0.09 * b));
                // Barrel foot.
                s.add.push(cone(f, Vec3::new(d.e, -a, d.bore_bottom - 0.04 * b), Vec3::new(d.e, -a, d.bore_bottom + 0.06 * b), rb + 0.26 * b, rb + 0.26 * b));
            }
            // The tunnel stands against the first barrel.
            if casing.is_some() {
                s.add.push(slab(f, Vec3::new(d.e - 0.61 * b, y0, z0), Vec3::new(d.e + 0.61 * b, -hi - 0.56 * b, d.deck), 0.03 * b));
            }
        } else {
            for &a in &ax {
                s.add.push(cone(f, Vec3::new(d.e, -a, z0), Vec3::new(d.e, -a, d.deck), rb + 0.20 * b, rb + 0.20 * b));
            }
            // Water jacket between the barrels, deck flange, stiffening ribs, bosses.
            s.add.push(slab(f, Vec3::new(d.e - 0.61 * b, y0 + 0.02 * b, z0), Vec3::new(d.e + 0.61 * b, -lo + m - 0.02 * b, d.deck), 0.03 * b));
            s.add.push(slab(f, Vec3::new(d.e - 0.5 * d.width, y0, d.deck - 0.11 * b), Vec3::new(d.e + 0.5 * d.width, -lo + m, d.deck), 0.02 * b));
            s.add.push(slab(f, Vec3::new(d.e - 0.68 * b, y0 + 0.04 * b, d.bore_bottom + 0.42 * (d.deck - d.bore_bottom)), Vec3::new(d.e + 0.68 * b, -lo + m - 0.04 * b, d.bore_bottom + 0.42 * (d.deck - d.bore_bottom) + 0.05 * b), 0.01 * b));
            for w in 0..=ax.len() {
                let y = -(lo - 0.5 * d.pitch + d.pitch * w as f32).clamp(lo - m + 0.05 * b, hi + m - 0.05 * b);
                for s0 in [-1.0f32, 1.0] {
                    // Head-bolt columns.
                    s.add.push(cone(f, Vec3::new(d.e + s0 * 0.66 * b, y, d.bore_bottom), Vec3::new(d.e + s0 * 0.66 * b, y, d.deck), 0.055 * b, 0.075 * b));
                }
            }
        }
        for &a in &ax {
            // Bores, around the liners.
            s.cut.push(cone(f, Vec3::new(d.e, -a, 0.2 * d.bore_bottom), Vec3::new(d.e, -a, d.deck + 0.1), rb + LINER + FIT, rb + LINER + FIT));
        }
    }
    // Way of the big ends and their screws.
    for c in &g.cylinders {
        let x = Vec3::X * c.axial as f32;
        let (w, r) = (Vec3::X * 0.17 * b, big_end_reach(d) + 0.015 * b);
        s.cut.push(Prim::Cone { a: x - w, b: x + w, ra: r, rb: r });
    }
    // Fillets swell the faces a little: machine the joint faces flat.
    for &tau in &d.tilt {
        let w = 0.5 * d.width + 0.06 * b;
        s.cut.push(slab(bank_frame(tau, 0.0), Vec3::new(d.e - w, -end - 0.1 * b, d.deck), Vec3::new(d.e + w, -x0 + 0.1 * b, d.deck + 0.12 * b), 0.0));
    }
    let w = fy + d.deck;
    s.cut.push(slab(id, Vec3::new(x0 - 0.2 * b, -w, fz - 0.1 * b), Vec3::new(end + 0.2 * b, w, fz), 0.0));
    for (a, c) in [(x0 - 0.2 * b, x0), (end, end + 0.2 * b)] {
        s.cut.push(slab(id, Vec3::new(a, -w, fz - 0.1 * b), Vec3::new(c, w, d.deck + 0.2 * b), 0.0));
    }
    // Oil filter mount and engine-mount pads on the sides.
    let xm = 0.5 * (x0 + x1);
    for sy in [-1.0f32, 1.0] {
        s.add.push(Prim::Cone { a: Vec3::new(xm, sy * (rcase - 0.1 * b), -0.1 * b), b: Vec3::new(xm, sy * (rcase + 0.10 * b), -0.1 * b), ra: 0.17 * b, rb: 0.15 * b });
    }
    if let Some(c) = casing {
        c.open(&mut s, Part::Block);
        s.last.push(Prim::Cone { a: Vec3::X * (x1 - 0.6 * wall), b: Vec3::X * c.joint, ra: c.crank, rb: c.crank });
    }
    s
}

/// Radial thickness of the drawn liner, m.
pub const LINER: f32 = 0.0035;

/// Play between a part and its place in a casting, m: solids that overlapped would hide each other's
/// cut face in a section.
pub(crate) const FIT: f32 = 0.0002;

fn bulkheads(g: &EngineGeometry, d: &Dims, crank_x: [f32; 2]) -> Mesh {
    let b = d.b;
    let mut xs: Vec<f32> = g.cylinders.iter().map(|c| c.axial as f32).collect();
    xs.sort_by(f32::total_cmp);
    xs.dedup_by(|a, c| (*a - *c).abs() < 0.3 * b);
    let mut m = Mesh::default();
    let r = d.rc + 0.075 * b - FIT;
    // Thickest wall between the webs of the throws around `x`.
    let room = |x: f32| xs.iter().map(|c| (c - x).abs()).fold(f32::MAX, f32::min) - 0.5 * d.pl - d.tw - 0.01 * b;
    let mut mids: Vec<(f32, f32)> = xs.windows(2).map(|w| 0.5 * (w[0] + w[1])).map(|x| (x, room(x).min(0.09 * b))).collect();
    // The end ones lean on the walls of the block, inside.
    for (x, way) in [(crank_x[0], 1.0), (crank_x[1], -1.0)] {
        let face = x + way * (0.075 * b + FIT);
        let h = (room(face) / 2.5).min(0.09 * b);
        mids.push((face + way * 1.25 * h, h));
    }
    for (x, h) in mids {
        if h < 0.02 * b {
            continue;
        }
        let cap = 1.55 * d.rj;
        let web = Mesh::lathe(&[(d.rj * 1.02, -h), (r, -h), (r, h), (d.rj * 1.02, h), (d.rj * 1.02, -h)], 72);
        let boss = ring(d.rj * 1.02, cap, h * 1.25, 48);
        let f = pose(Vec3::X * x, Vec3::X);
        // Upper half only below the bores: the web is a full disc inside the case.
        m.append(&web.transformed(f));
        m.append(&boss.transformed(f));
    }
    m
}

fn head(g: &EngineGeometry, d: &Dims, plan: &HeadPlan, k: usize, ports: &[Port], casing: Option<&Casing>) -> Solid {
    let b = d.b;
    let rb = 0.5 * b;
    let id = Mat4::IDENTITY;
    let (ax, lo, hi) = bank(g, k);
    let m = axial_margin(d);
    let y0 = front_y(g, k, m, casing);
    let side = if d.tilt[k] > 1e-6 { -1.0 } else { 1.0 };
    let world = bank_frame(d.tilt[k], 0.0).inverse();
    let z0 = d.deck + GAP;
    let feet = guide_feet(g, d, plan, ports);
    let mut s = Solid { blend: 0.05 * b, ..Default::default() };
    if plan.cams.is_empty() {
        // Piston-ported engine: a plain finned or jacketed cap.
        let top = d.head_top - 0.12 * b;
        for &a in &ax {
            s.add.push(cone(id, Vec3::new(d.e, -a, z0), Vec3::new(d.e, -a, top), rb + 0.24 * b, rb + 0.12 * b));
        }
    } else {
        let w = plan.half_w;
        s.add.push(slab(id, Vec3::new(d.e - w + 0.05 * b, y0 + 0.01 * b, z0), Vec3::new(d.e + w - 0.05 * b, -lo + m - 0.01 * b, plan.rim), 0.03 * b));
        s.add.push(slab(id, Vec3::new(d.e - 0.5 * d.width, y0, z0), Vec3::new(d.e + 0.5 * d.width, -lo + m, z0 + 0.10 * b), 0.015 * b));
        s.add.push(slab(id, Vec3::new(d.e - w, y0, plan.rim - 0.08 * b), Vec3::new(d.e + w, -lo + m, plan.rim), 0.015 * b));
        // Cam box.
        let t = 0.09 * b;
        // A chain in oil runs in front of it, without a wall between them.
        let y = casing.filter(|c| c.wet).map_or(-hi - m + t, |c| -c.joint - 0.1);
        s.cut.push(slab(id, Vec3::new(d.e - w + t, y, cam_floor(g, d, plan)), Vec3::new(d.e + w - t, -lo + m - t, plan.rim + 0.3 * b), 0.03 * b));
    }
    for port in ports.iter().filter(|p| p.bank == k) {
        let r = port.r;
        // Flange boss, port cavity.
        if let [.., a, z] = port.path[..] {
            let (a, z) = (world.transform_point3(a), world.transform_point3(z));
            let u = (z - a).normalize_or(Vec3::X);
            let foot = z - u * 0.16 * b;
            s.add.push(Prim::Cone { a: foot, b: z, ra: r + 0.10 * b, rb: r + 0.09 * b });
            for e in [-1.0f32, 1.0] {
                s.add.push(Prim::Cone { a: foot + Vec3::Y * e * (r + 0.11 * b), b: z + Vec3::Y * e * (r + 0.11 * b), ra: 0.07 * b, rb: 0.065 * b });
            }
        }
        s.hollow.push(port_cavity(g, d, plan, k, port));
    }
    if !plan.cams.is_empty() && !g.air_cooled {
        // Coolant, up to the floor of the cam box. Under the ports only slits would be left.
        let far = plan.half_w + hi - lo + 2.0 * b;
        s.jacket = Some(Jacket { within: slab(id, Vec3::new(d.e - far, if casing.is_some() { -hi - m } else { -hi - far }, z0 + 0.32 * b), Vec3::new(d.e + far, -lo + far, cam_floor(g, d, plan)), 0.0), wall: (0.05 * b).clamp(0.0035, 0.006), blend: 0.05 * b });
    }
    for &a in &ax {
        if plan.buckets {
            tappet_blocks(&mut s, g, d, plan, side, a);
        } else if !plan.cams.is_empty() {
            adjuster_rails(&mut s, g, d, plan, side, a);
        }
        s.cut.extend(chamber(g, d, Vec3::new(d.e, -a, d.deck), side));
        for (v, guide_foot) in g.valves.iter().zip(&feet) {
            let (seat, u) = seat_frame(g, d, side, a, v);
            let dh = v.head_diameter as f32;
            let len = d.stem(g.roof, v);
            let (foot, _) = spring_place(len, dh);
            // Pocket of the seat insert, guide and spring seat: last, through the wall of a
            // plug well that comes near.
            let ro = seat_radius(g, v) + FIT;
            s.last.push(Prim::Cone { a: seat - u * 0.004, b: seat + u * (SEAT_DEPTH * dh + FIT), ra: ro, rb: ro });
            // The guide stops short of the port: under it, only the way of the stem.
            let rs = 0.5 * v.stem_diameter as f32;
            s.last.push(Prim::Cone { a: seat, b: seat + u * len, ra: rs + 0.0003, rb: rs + 0.0003 });
            let rs = rs + GUIDE + FIT;
            s.last.push(Prim::Cone { a: seat + u * (guide_foot - FIT), b: seat + u * len, ra: rs, rb: rs });
            s.last.push(Prim::Cone { a: seat + u * foot, b: seat + u * (len + 0.4 * b), ra: POCKET * dh, rb: POCKET * dh });
            // Boss and bore of the hydraulic adjuster, or guide of the bucket.
            let [boss, bore] = if plan.buckets {
                let (bucket, at) = bucket_place(g, d, plan, side, a, v);
                bucket.housing(at)
            } else {
                let (finger, at) = finger_place(g, d, plan, side, a, v);
                finger.housing(at)
            };
            s.then.push(boss);
            s.last.push(bore);
        }
        for Well { tip, axis: u, nose: thread, r: well, seat } in wells(g, d, plan, side, a) {
            if !plan.cams.is_empty() {
                // Wall of the well where it passes beside a port.
                let floor = tube_foot(g, d, plan, tip, u) + 0.001;
                s.then.push(Prim::Cone { a: tip + u * 0.63 * seat, b: tip + u * 0.9 * seat, ra: thread + 0.0025, rb: thread + 0.0025 });
                s.then.push(Prim::Cone { a: tip + u * 0.9 * seat, b: tip + u * floor, ra: well + 0.0028, rb: well + 0.0028 });
            }
            s.last.push(Prim::Cone { a: tip - u * 0.003, b: tip + u * (seat + 0.001), ra: thread + FIT, rb: thread + FIT });
            s.last.push(Prim::Cone { a: tip + u * seat, b: tip + u * 0.5, ra: well, rb: well });
            if !plan.cams.is_empty() {
                // Seat of the plug tube.
                s.last.push(Prim::Cone { a: tip + u * (tube_foot(g, d, plan, tip, u) - FIT), b: tip + u * 0.5, ra: well + TUBE + FIT, rb: well + TUBE + FIT });
            }
        }
    }
    // Injectors that lie under the ports, or spray into them.
    let boss = INJECTOR[1] + 0.0035;
    for &a in &ax {
        if let Some(i) = chamber_injector(g, d, plan, side, a).filter(|i| !i.well) {
            s.last.push(Prim::Cone { a: i.tip - i.axis * 0.012, b: i.tip + i.axis * 0.3, ra: INJECTOR[0] + FIT, rb: INJECTOR[0] + FIT });
            s.last.push(Prim::Cone { a: i.tip + i.axis * (i.nose - 0.002), b: i.tip + i.axis * 0.3, ra: INJECTOR[1] + FIT, rb: INJECTOR[1] + FIT });
        }
    }
    if let Some(InjectorPlace::Port(at)) = g.injector.map(|i| i.place).filter(|_| g.single_point().is_none()) {
        for port in ports.iter().filter(|p| p.bank == k && !p.exhaust) {
            let path: Vec<Vec3> = port.path.iter().map(|&q| world.transform_point3(q)).collect();
            if let Some(i) = port_injector(&path, port.r, at as f32, Vec3::Z) {
                s.then.push(Prim::Cone { a: i.tip + i.axis * 0.004, b: i.tip + i.axis * 0.024, ra: boss, rb: boss });
                s.last.push(Prim::Cone { a: i.tip - i.axis * 0.006, b: i.tip + i.axis * 0.3, ra: INJECTOR[0] + FIT, rb: INJECTOR[0] + FIT });
                s.last.push(Prim::Cone { a: i.tip + i.axis * (i.nose - 0.001), b: i.tip + i.axis * 0.3, ra: INJECTOR[1] + FIT, rb: INJECTOR[1] + FIT });
                // Spot face for its connector, which stands out of the body.
                s.last.push(Prim::Cone { a: i.tip + i.axis * (i.nose + 0.015), b: i.tip + i.axis * 0.3, ra: CONNECTOR, rb: CONNECTOR });
            }
        }
    }
    // Joint faces machined flat (the fillets swell them, the port flanges reach past them).
    let w = plan.half_w + if casing.is_some() { 3.0 } else { 0.3 } * b;
    let y = (y0 - 0.1 * b, -lo + m + 0.1 * b);
    s.cut.push(slab(id, Vec3::new(d.e - w, y.0, z0 - 0.5 * b), Vec3::new(d.e + w, y.1, z0), 0.0));
    if !plan.cams.is_empty() {
        s.cut.push(slab(id, Vec3::new(d.e - w, y.0, plan.rim), Vec3::new(d.e + w, y.1, plan.rim + 0.5 * b), 0.0));
    }
    bearings(&mut s, g, d, plan, k);
    if let Some(c) = casing {
        c.open(&mut s, Part::Head(k));
        cam_seals(&mut s, d, plan, side, c);
    }
    s
}

/// Seats of the seals of the camshafts in the back wall of the tunnel.
fn cam_seals(s: &mut Solid, d: &Dims, plan: &HeadPlan, side: f32, casing: &Casing) {
    for (n, c) in plan.cams.iter().enumerate() {
        let r = timing_parts::shaft_radius(plan, n) + casing.lip();
        let x = d.e + side * (c.x - d.e);
        s.last.push(Prim::Cone { a: Vec3::new(x, -casing.wall[0], c.z), b: Vec3::new(x, -casing.joint, c.z), ra: r, rb: r });
    }
}

/// Blocks of the casting that hold the bucket tappets of a cylinder: on each side a mass around the bores, along the
/// valves, and the shelf that ties it to the outer wall, with its oil gallery **[S]** (after sectioned heads with two
/// camshafts).
fn tappet_blocks(s: &mut Solid, g: &EngineGeometry, d: &Dims, plan: &HeadPlan, side: f32, axial: f32) {
    let b = d.b;
    let floor = cam_floor(g, d, plan) - 0.03 * b;
    for exhaust in [false, true] {
        let v: Vec<_> = g.valves.iter().filter(|v| v.exhaust == exhaust).map(|v| bucket_place(g, d, plan, side, axial, v)).collect();
        let Some((first, _)) = v.first() else { continue };
        let r = first.r;
        let tip = v.iter().map(|(_, at)| at.w_axis.truncate()).sum::<Vec3>() / v.len() as f32;
        let up = v.iter().map(|(_, at)| at.z_axis.truncate()).sum::<Vec3>().with_y(0.0).normalize_or(Vec3::Z);
        // Room for the screws and the bearings between the cylinders.
        let reach = v.iter().map(|(_, at)| (at.w_axis.y - tip.y).abs()).fold(0.0, f32::max) + r;
        let half = (reach + 0.09 * b).min(0.5 * d.pitch - 0.12 * b).max(reach);
        let out = if exhaust { side } else { -side };
        // Under the lobe at its lowest, over the skirt of the lifted bucket.
        let lift = g.lift_curves[usize::from(exhaust)].iter().fold(0.0, |a: f64, &l| a.max(l)) as f32;
        let top = (0.40 * first.low).min(first.top - lift - 0.0018);
        let frame = Mat4::from_cols(Vec3::Y.cross(up).extend(0.0), Vec3::Y.extend(0.0), up.extend(0.0), tip.extend(1.0));
        let w = r + 0.12 * b;
        // Its lower corners are under the floor of the cam box, on the inner side too.
        s.then.push(slab(frame, Vec3::new(-w, -half, (floor - tip.z - w * up.x.abs()) / up.z.max(0.3)), Vec3::new(w, half, top), 0.03 * b));
        let wall = d.e + out * (plan.half_w - 0.05 * b);
        let shelf = tip.z + 1.15 * first.low;
        if shelf > floor + 0.06 * b {
            s.then.push(slab(Mat4::IDENTITY, Vec3::new(tip.x.min(wall), tip.y - half, floor), Vec3::new(tip.x.max(wall), tip.y + half, shelf), 0.02 * b));
        }
        // Clear of the bores, that lean outwards.
        let foot = tip + up * ((shelf - 0.07 * b - tip.z) / up.z.max(0.3));
        let x = foot.x + out * (r / up.z.max(0.3) + 0.075 * b);
        if (wall - x) * out > 0.04 * b {
            let at = |y: f32| Vec3::new(x, tip.y + y, shelf - 0.07 * b);
            s.last.push(Prim::Cone { a: at(-half - 0.01), b: at(half + 0.01), ra: 0.032 * b, rb: 0.032 * b });
        }
    }
}

/// What the casting has around the fingers of a cylinder: on each side a rail that joins the bosses of the adjusters,
/// tied to the outer wall, or to the other rail by a lower web when they stand between the camshafts; the oil gallery
/// drilled along it at the groove of the adjusters; and a raised rim around the seat of each spring **[S]** (after
/// sectioned heads with two camshafts).
fn adjuster_rails(s: &mut Solid, g: &EngineGeometry, d: &Dims, plan: &HeadPlan, side: f32, axial: f32) {
    let b = d.b;
    let floor = cam_floor(g, d, plan) - 0.03 * b;
    let wells = wells(g, d, plan, side, axial);
    // Of each rail: where it stands, half its length and its top.
    let mut rails: Vec<(Vec3, f32, f32)> = Vec::new();
    for exhaust in [false, true] {
        let v: Vec<_> = g.valves.iter().filter(|v| v.exhaust == exhaust).map(|v| finger_place(g, d, plan, side, axial, v)).collect();
        let Some((finger, _)) = v.first() else { continue };
        let ([boss, bore], [ledge, groove]) = (finger.boss(), finger.ledge());
        let tip = v.iter().map(|(_, at)| at.w_axis.truncate()).sum::<Vec3>() / v.len() as f32;
        let up = v.iter().map(|(_, at)| at.z_axis.truncate()).sum::<Vec3>().with_y(0.0).normalize_or(Vec3::Z);
        let out = side * out(exhaust, plan.inside);
        let away = Vec3::Y.cross(up) * out;
        let at = |x: f32, z: f32| tip + away * x + up * z;
        // Room for the screws and the bearings between the cylinders.
        let reach = v.iter().map(|(_, at)| (at.w_axis.y - tip.y).abs()).fold(0.0, f32::max) + boss;
        let half = (reach + 0.04 * b).min(0.5 * d.pitch - 0.12 * b).max(reach);
        let frame = Mat4::from_cols((away * out).extend(0.0), Vec3::Y.extend(0.0), up.extend(0.0), at(finger.pivot.x, 0.0).extend(1.0));
        // The oil gallery opens a little into the bores. None where it would enter a well.
        let r = 0.020 * b;
        let c = at(finger.pivot.x + bore + r - 0.0012, groove);
        let clear = wells.iter().all(|w| {
            let n = w.axis.cross(Vec3::Y).normalize_or(Vec3::X);
            (c - w.tip).dot(n).abs() > w.r + TUBE + r + 0.002
        });
        // Wide enough for a wall behind it.
        let back = if clear { (bore + 2.0 * r + 0.028 * b).max(boss) } else { boss };
        let low = (floor - at(finger.pivot.x, 0.0).z - boss * up.x.abs()) / up.z.max(0.3);
        if low < ledge - 0.02 * b {
            s.then.push(slab(frame, Vec3::new(if out > 0.0 { -boss } else { -back }, -half, low), Vec3::new(if out > 0.0 { back } else { boss }, half, ledge), 0.02 * b));
        }
        let top = at(finger.pivot.x + back, ledge);
        rails.push((at(finger.pivot.x, ledge), half, top.z.min(at(finger.pivot.x - boss, ledge).z)));
        if !plan.inside {
            let (from, wall) = (at(finger.pivot.x, ledge).x, d.e + out * (plan.half_w - 0.05 * b));
            let shelf = rails[rails.len() - 1].2;
            if shelf > floor + 0.05 * b && (wall - from) * out > 0.0 {
                s.then.push(slab(Mat4::IDENTITY, Vec3::new(from.min(wall), tip.y - half, floor), Vec3::new(from.max(wall), tip.y + half, shelf), 0.02 * b));
            }
        }
        if clear {
            s.last.push(Prim::Cone { a: c.with_y(tip.y - half - 0.01), b: c.with_y(tip.y + half + 0.01), ra: r, rb: r });
        }
    }
    if let (true, [(p, h, t), (q, k, u)]) = (plan.inside, &rails[..]) {
        // The valley between the rails.
        let z = floor + 0.35 * (t.min(*u) - floor);
        if z > floor + 0.03 * b {
            let half = h.min(*k);
            s.then.push(slab(Mat4::IDENTITY, Vec3::new(p.x.min(q.x), p.y - half, floor), Vec3::new(p.x.max(q.x), p.y + half, z), 0.02 * b));
        }
    }
    for v in &g.valves {
        let (seat, u) = seat_frame(g, d, side, axial, v);
        let dh = v.head_diameter as f32;
        let (foot, l) = spring_place(d.stem(g.roof, v), dh);
        let r = POCKET * dh + 0.035 * b;
        s.then.push(Prim::Cone { a: seat + u * (foot - 0.05 * b), b: seat + u * (foot + 0.32 * l), ra: r, rb: r });
    }
}

/// Depth of a valve seat insert over the valve head diameter **[S]**.
pub const SEAT_DEPTH: f32 = 0.17;

/// Outer radius of the seat insert of a valve: 56 % of its head, less where two valves are close
/// **[S]**.
pub fn seat_radius(g: &EngineGeometry, v: &ValveGeom) -> f32 {
    let dh = v.head_diameter as f32;
    let near = g.valves.iter().filter(|o| !std::ptr::eq(*o, v)).map(|o| ((o.x - v.x).hypot(o.y - v.y) as f32 - 0.0006) * dh / (dh + o.head_diameter as f32)).fold(f32::MAX, f32::min);
    (0.56 * dh).min(near).max(0.515 * dh)
}

/// Thickness of a valve guide, m **[S]**.
const GUIDE: f32 = 0.0015;

/// Lower end of the guide of each valve, from its seat: just above the roof of the port all around, so that nothing
/// stands in the flow. The same in every head.
fn guide_feet(g: &EngineGeometry, d: &Dims, plan: &HeadPlan, ports: &[Port]) -> Vec<f32> {
    let cavities: Vec<_> = ports.iter().filter(|p| p.bank < d.tilt.len()).map(|p| (p, port_cavity(g, d, plan, p.bank, p))).collect();
    g.valves.iter().map(|v| {
        let dh = v.head_diameter as f32;
        let r = 0.5 * v.stem_diameter as f32 + GUIDE + FIT;
        let top = spring_place(d.stem(g.roof, v), dh).0 - 0.25 * dh;
        cavities.iter().filter(|(p, _)| p.exhaust == v.exhaust).map(|(p, cavity)| {
            let (seat, u) = seat_frame(g, d, if d.tilt[p.bank] > 1e-6 { -1.0 } else { 1.0 }, p.axial, v);
            let (e, f) = u.any_orthonormal_pair();
            let open = |z: f32| (0..12).any(|i| { let a = Vec2::from_angle(TAU * i as f32 / 12.0) * r; cavity.distance(seat + u * z + e * a.x + f * a.y) < 0.0006 });
            (0..).map(|i| top - 0.0003 * i as f32).take_while(|&z| z > 0.5 * dh && !open(z)).last().unwrap_or(top)
        }).fold(0.55 * dh, f32::max)
    }).collect()
}

/// Guide of a valve (local: valve face at z = 0, stem along +z) from `foot` to `top`, under the spring.
pub fn guide(v: &ValveGeom, foot: f32, top: f32) -> Mesh {
    let rs = 0.5 * v.stem_diameter as f32;
    let (a, b) = (foot, top.max(foot + 0.08 * v.head_diameter as f32));
    Mesh::lathe(&[(rs + 0.0001, a), (rs + GUIDE - 0.0004, a), (rs + GUIDE, a + 0.0004), (rs + GUIDE, b), (rs + 0.0001, b), (rs + 0.0001, a)], 32)
}

/// Seat insert of a valve (local: valve face at z = 0, stem along +z): a sintered ring with the 45° face the closed
/// valve rests on.
pub fn seat(g: &EngineGeometry, v: &ValveGeom) -> Mesh {
    let dh = v.head_diameter as f32;
    let ro = seat_radius(g, v);
    // The valve has its rim at 0.05 dh and a 45° face above it.
    let (r1, z1) = (0.503 * dh, 0.047 * dh);
    let r2 = THROAT * dh;
    let z2 = z1 + (r1 - r2);
    Mesh::lathe(&[(r1, -0.0003), (ro, -0.0003), (ro, SEAT_DEPTH * dh), (r2, SEAT_DEPTH * dh), (r2, z2), (r1, z1), (r1, -0.0003)], 96)
}

/// Distance from the tip of a plug to the foot of its tube.
fn tube_foot(g: &EngineGeometry, d: &Dims, plan: &HeadPlan, tip: Vec3, u: Vec3) -> f32 {
    (cam_floor(g, d, plan) - 0.004 - tip.z) / u.z.max(0.3)
}

fn cover(g: &EngineGeometry, d: &Dims, plan: &HeadPlan, k: usize, casing: Option<&Casing>) -> Solid {
    let b = d.b;
    let id = Mat4::IDENTITY;
    let (ax, lo, hi) = bank(g, k);
    let m = axial_margin(d);
    let side = if d.tilt[k] > 1e-6 { -1.0 } else { 1.0 };
    let (y0, y1) = (-hi - m + 0.01 * b, -lo + m - 0.01 * b);
    // Front of its outer shape.
    let yf = casing.map_or(y0, |c| -c.reach());
    let z0 = plan.rim + 0.0008;
    let t = 0.07 * b;
    let mut s = Solid { blend: 0.09 * b, ..Default::default() };
    s.add.push(slab(id, Vec3::new(d.e - plan.half_w, yf, z0), Vec3::new(d.e + plan.half_w, y1, z0 + 0.09 * b), 0.02 * b));
    let h = plan.top - z0;
    s.add.push(slab(id, Vec3::new(d.e - plan.half_w + 0.09 * b, if casing.is_some() { yf } else { y0 + 0.05 * b }, z0), Vec3::new(d.e + plan.half_w - 0.09 * b, y1 - 0.05 * b, z0 + 0.62 * h), 0.05 * b));
    let open = casing.filter(|c| c.wet).map(|c| -c.joint - 0.1);
    s.cut.push(slab(id, Vec3::new(d.e - plan.half_w + 0.09 * b + t, open.unwrap_or(y0 + 0.05 * b + t), z0 - 0.1), Vec3::new(d.e + plan.half_w - 0.09 * b - t, y1 - 0.05 * b - t, z0 + 0.62 * h - t), 0.03 * b));
    // Humps over the camshafts, ribs across.
    for c in &plan.cams {
        let x = d.e + side * (c.x - d.e);
        let r = (plan.top - c.z).max(0.2 * b);
        s.add.push(Prim::Round { a: Vec3::new(x, if casing.is_some() { yf } else { y0 + 0.05 * b + r }, c.z), b: Vec3::new(x, y1 - 0.05 * b - r, c.z), ra: r, rb: r });
        s.cut.push(Prim::Round { a: Vec3::new(x, open.unwrap_or(y0 + 0.05 * b + r), c.z), b: Vec3::new(x, y1 - 0.05 * b - r, c.z), ra: r - t, rb: r - t });
    }
    let w = plan.half_w + if casing.is_some() { 3.0 } else { 0.2 } * b;
    s.cut.push(slab(id, Vec3::new(d.e - w, yf - 0.4 * b, z0 - 2.0 * b), Vec3::new(d.e + w, y1 + 0.2 * b, z0), 0.0));
    // Way of the camshafts out to their sprockets.
    for c in &plan.cams {
        let (x, r) = (d.e + side * (c.x - d.e), JOURNAL * c.base + 0.0012);
        s.last.push(Prim::Cone { a: Vec3::new(x, casing.map_or(y0 - 0.1 * b, |c| -c.joint), c.z), b: Vec3::new(x, y0 + 0.4 * b, c.z), ra: r, rb: r });
    }
    if let Some(c) = casing {
        c.open(&mut s, Part::Cover(k));
        cam_seals(&mut s, d, plan, side, c);
    }
    // Holes of the plug tubes (see [`trim`]), between the lobes.
    for &a in &ax {
        for Well { tip, axis: u, r: well, .. } in wells(g, d, plan, side, a) {
            let at = |z: f32| tip + u * ((z - tip.z) / u.z.max(0.3));
            s.last.push(Prim::Cone { a: at(z0 - 0.05), b: at(plan.top + 0.05), ra: well + TUBE + FIT, rb: well + TUBE + FIT });
        }
    }
    s
}

/// Filler cap and screws of a cover.
fn trim(g: &EngineGeometry, d: &Dims, plan: &HeadPlan, k: usize, casing: Option<&Casing>) -> Mesh {
    let mut m = Mesh::default();
    if plan.cams.is_empty() {
        return m;
    }
    let b = d.b;
    let (ax, lo, hi) = bank(g, k);
    let mg = axial_margin(d);
    let side = if d.tilt[k] > 1e-6 { -1.0 } else { 1.0 };
    let rows = (0..=ax.len()).map(|i| -(lo - 0.5 * d.pitch + d.pitch * i as f32).clamp(lo - mg + 0.07 * b, hi + mg - 0.07 * b));
    // One more row beside the tunnel.
    for y in rows.chain(casing.map(|c| 0.06 * b - c.joint)) {
        for s in [-1.0f32, 1.0] {
            if casing.is_some_and(|c| -y > hi + mg && !c.solid_at(k, d.e + s * (plan.half_w - 0.040 * b), plan.rim)) {
                continue;
            }
            m.append(&bolt(0.0062).transformed(Mat4::from_translation(Vec3::new(d.e + s * (plan.half_w - 0.040 * b), y, plan.rim + 0.0008 + 0.09 * b))));
        }
    }
    m.append(&head_screws(g, d, plan, k));
    // Tubes of the plug wells, from the floor of the cam box to just above the cover.
    let shell = Solid { last: Vec::new(), ..cover(g, d, plan, k, casing) };
    for &a in &ax {
        for Well { tip, axis: u, r: well, .. } in wells(g, d, plan, side, a) {
            let foot = tube_foot(g, d, plan, tip, u);
            let across = u.any_orthonormal_vector() * (well + TUBE);
            let out = (0..400).rev().map(|i| i as f32 * 0.0005).find(|&t| [across, -across].iter().any(|&w| shell.distance(tip + u * t + w) < 0.0)).unwrap_or(foot + 0.02);
            let (l, [ri, ro]) = (out + 0.0015 - foot, [well, well + TUBE]);
            m.append(&Mesh::lathe(&[(ri, 0.0), (ro, 0.0), (ro, l - 0.0004), (ro - 0.0004, l), (ri, l), (ri, 0.0)], 48).transformed(pose(tip + u * foot, u)));
        }
    }
    let c = plan.cams[0];
    let r = 0.19 * b;
    // Knurled oil filler cap on the intake hump.
    let grip: Vec<Vec2> = (0..72).map(|i| Vec2::from_angle(TAU * i as f32 / 72.0) * r * if i % 6 < 3 { 1.0 } else { 0.93 }).collect();
    let at = Mat4::from_translation(Vec3::new(d.e + side * (c.x - d.e), -hi + 0.1 * b, plan.top - 0.01 * b));
    m.append(&Mesh::extrude(&grip, 0.0, 0.11 * b).transformed(at));
    m.append(&Mesh::lathe_smooth(&[(0.86 * r, 0.11 * b), (0.70 * r, 0.14 * b), (0.0, 0.15 * b)], 48).transformed(at));
    m
}

fn gasket(g: &EngineGeometry, d: &Dims, k: usize, casing: Option<&Casing>) -> Mesh {
    let (ax, lo, hi) = bank(g, k);
    let m = axial_margin(d);
    // Between the deck and the head, touching neither: faces in the same plane would show at random.
    let (w, z0, z1) = (0.5 * d.width + 0.0008, d.deck + 0.0002, d.deck + 0.0007);
    let mut out = Mesh::default();
    let holes: Vec<(Vec2, f32)> = ax.iter().map(|&a| (Vec2::new(-a, d.e), 0.5 * d.b)).collect();
    let swap = Mat4::from_cols(Vec4::Y, Vec4::X, Vec4::Z, Vec4::W);
    // Beside the tunnel of the timing drive.
    if let Some(c) = casing {
        for [u, v] in c.strips(k, d.deck, d.e, w) {
            out.append(&Mesh::block(Vec3::new(u, -c.joint, z0), Vec3::new(v, -hi - m - 0.0008, z1)));
        }
    }
    let (p0, p1) = (Vec2::new(-hi - m - 0.0008, d.e - w), Vec2::new(-lo + m + 0.0008, d.e + w));
    if g.air_cooled {
        for &a in &ax {
            out.append(&ring(0.5 * d.b, 0.5 * d.b + 0.10 * d.b, 0.5 * (z1 - z0), 64).transformed(Mat4::from_translation(Vec3::new(d.e, -a, 0.5 * (z0 + z1)))));
        }
        return out;
    }
    for (z, up) in [(z0, false), (z1, true)] {
        out.append(&Mesh::plate_with_holes(p0, p1, &holes, z, up, 64).transformed(swap));
    }
    let c = [Vec2::new(p0.y, p0.x), Vec2::new(p1.y, p0.x), Vec2::new(p1.y, p1.x), Vec2::new(p0.y, p1.x)];
    for i in 0..4 {
        let (a, b) = (c[i], c[(i + 1) % 4]);
        let e = b - a;
        let n = Vec3::new(e.y, -e.x, 0.0);
        let v = [a.extend(z0), b.extend(z0), b.extend(z1), a.extend(z1)].map(|p| out.vertex(p, n));
        out.quad(v[0], v[1], v[2], v[3]);
    }
    out
}

fn sump(d: &Dims, crank_x: [f32; 2]) -> Solid {
    let b = d.b;
    let id = Mat4::IDENTITY;
    let (x0, x1) = case_x(crank_x);
    let (fz, fy) = (flange_z(d), flange_y(d));
    let z = fz - 0.0012;
    let w = d.rc + 0.13 * b;
    let t = 0.065 * b;
    // Shallow pan with a deep well at the rear.
    let xd = x0 + 0.62 * (x1 - x0);
    let (h1, h2) = (0.32 * b, 0.68 * b);
    let mut s = Solid { blend: 0.08 * b, ..Default::default() };
    s.add.push(slab(id, Vec3::new(x0, -fy, z - 0.055 * b), Vec3::new(x1, fy, z), 0.012 * b));
    s.add.push(slab(id, Vec3::new(x0 + 0.03 * b, -w, z - h1), Vec3::new(x1 - 0.03 * b, w, z - 0.01 * b), 0.09 * b));
    s.add.push(slab(id, Vec3::new(x0 + 0.03 * b, -w, z - h2), Vec3::new(xd, w, z - 0.01 * b), 0.09 * b));
    s.cut.push(slab(id, Vec3::new(x0 + 0.03 * b + t, -w + t, z - h1 + t), Vec3::new(x1 - 0.03 * b - t, w - t, z + 0.2 * b), 0.05 * b));
    s.cut.push(slab(id, Vec3::new(x0 + 0.03 * b + t, -w + t, z - h2 + t), Vec3::new(xd - t, w - t, z + 0.2 * b), 0.05 * b));
    s.cut.push(slab(id, Vec3::new(x0 - 0.1 * b, -fy - 0.1 * b, z), Vec3::new(x1 + 0.1 * b, fy + 0.1 * b, z + 0.4 * b), 0.0));
    // Cooling ribs under the well.
    let n = (((xd - x0) / (0.16 * b)) as usize).clamp(2, 14);
    for i in 1..n {
        let x = x0 + 0.05 * b + (xd - x0 - 0.08 * b) * i as f32 / n as f32;
        s.then.push(slab(id, Vec3::new(x - 0.022 * b, -w + 0.12 * b, z - h2 - 0.045 * b), Vec3::new(x + 0.022 * b, w - 0.12 * b, z - h2 + 0.5 * t), 0.015 * b));
    }
    s
}

/// Heights of the waves on the oil, as a fraction of the bore, from idle to high speed **[S]**.
const OIL_WAVES: [f32; 3] = [0.03, 0.06, 0.1];
/// Crankshaft speeds from which each height of [`OIL_WAVES`] is drawn, rad/s **[S]**.
const OIL_SPEEDS: [f64; 3] = [5.0, 250.0, 500.0];
/// Shapes of the oil over one period of the waves.
const OIL_PHASES: u32 = 24;
/// Period after which the waves repeat, s.
const OIL_PERIOD: f64 = 2.0;
/// Shapes of the oil: at rest, then [`OIL_PHASES`] for every height of [`OIL_WAVES`].
pub const OIL_POSES: u32 = 1 + OIL_WAVES.len() as u32 * OIL_PHASES;

/// Shape of the oil at crankshaft speed `omega` (rad/s) and simulated time `time` (s).
pub fn oil_pose(omega: f64, time: f64) -> u32 {
    let level = OIL_SPEEDS.iter().filter(|&&s| omega.abs() >= s).count() as u32;
    if level == 0 || !time.is_finite() {
        return 0;
    }
    let phase = ((time / OIL_PERIOD).rem_euclid(1.0) * OIL_PHASES as f64) as u32;
    1 + (level - 1) * OIL_PHASES + phase.min(OIL_PHASES - 1)
}

/// Oil in the pan: what the cavity of [`sump`] holds up to the level `fill` (0 empty, 1 up to just
/// below the counterweights), in its [`OIL_POSES`] successive shapes.
///
/// The motion is illustrative **[S]**, not a fluid simulation: standing waves of a rectangular tank
/// with the frequencies of linear wave theory, ω² = g·k·tanh(k·h), rounded so that they repeat after
/// [`OIL_PERIOD`], on a surface that the air dragged by the crankshaft piles up on one side.
pub fn oil_poses(d: &Dims, crank_x: [f32; 2], fill: f32) -> Vec<Mesh> {
    let b = d.b;
    let id = Mat4::IDENTITY;
    let (x0, x1) = case_x(crank_x);
    let z = flange_z(d) - 0.0012;
    let (w, t) = (d.rc + 0.13 * b, 0.065 * b);
    let xd = x0 + 0.62 * (x1 - x0);
    let (h1, h2) = (0.32 * b, 0.68 * b);
    let top = z - h2 + t + (h2 - t - 0.03 * b) * fill.clamp(0.02, 1.0);
    let g = 0.0002;
    let mut s = Solid::default();
    let x = x0 + 0.03 * b + t + g;
    s.add.push(slab(id, Vec3::new(x, -w + t + g, z - h2 + t + g), Vec3::new(xd - t - g, w - t - g, z + 0.2 * b), 0.05 * b));
    if top > z - h1 + t + 0.003 {
        s.add.push(slab(id, Vec3::new(x, -w + t + g, z - h1 + t + g), Vec3::new(x1 - 0.03 * b - t - g, w - t - g, z + 0.2 * b), 0.05 * b));
    }
    s.cut.push(slab(id, Vec3::new(x0 - b, -w - b, top), Vec3::new(x1 + b, w + b, z + b), 0.0));
    let rest = s.mesh((0.06 * b).clamp(0.003, 0.008), &[]);

    // Only what is above the floor of the shallow part moves; a trough never reaches it.
    let base = if top > z - h1 + t + 0.003 { z - h1 + t + g } else { z - h2 + t + g };
    let trough = 0.75 * (top - base);
    let (len, width) = (x1 - 0.03 * b - t - g - x, 2.0 * (w - t - g));
    let depth = top - (z - h2 + t);
    // Waves: half waves along and across the pan, share of the height, phase.
    let modes: [(f32, f32, f32, f32); 5] = [(1.0, 0.0, 0.34, 0.0), (3.0, 0.0, 0.2, 2.1), (0.0, 1.0, 0.24, 1.3), (4.0, 1.0, 0.13, 4.0), (6.0, 2.0, 0.09, 5.2)];
    let modes = modes.map(|(n, m, a, phase)| {
        let k = PI * (n / len).hypot(m / width);
        let turns = ((9.81 * k * (k * depth).tanh()).sqrt() * OIL_PERIOD as f32 / TAU).round().max(1.0);
        (PI * n / len, PI * m / width, a, phase, turns)
    });
    let height = |px: f32, py: f32, amp: f32, at: f32| -> f32 {
        let (u, v) = (px - x, py + 0.5 * width);
        let waves: f32 = modes.iter().map(|&(kx, ky, a, phase, turns)| a * (kx * u).cos() * (ky * v).cos() * (TAU * turns * at + phase).cos()).sum();
        // Turning forwards, the bottom of the crankshaft moves towards −y.
        let eta = amp * (1.6 * waves - 0.8 * py / width);
        if eta < 0.0 { -trough * (-eta / trough).tanh() } else { eta }
    };

    let mut out = vec![rest.clone()];
    for amp in OIL_WAVES {
        for k in 0..OIL_PHASES {
            let at = k as f32 / OIL_PHASES as f32;
            let mut m = rest.clone();
            for (p, n) in m.positions.iter_mut().zip(&mut m.normals) {
                let share = ((p.z - base) / (top - base)).clamp(0.0, 1.0);
                if share <= 0.0 {
                    continue;
                }
                if n.z > 0.9 && p.z > top - 0.01 * b {
                    let e = 0.01 * b;
                    let slope = |dx: f32, dy: f32| (height(p.x + dx, p.y + dy, amp * b, at) - height(p.x - dx, p.y - dy, amp * b, at)) / (2.0 * e);
                    *n = Vec3::new(-slope(e, 0.0), -slope(0.0, e), 1.0).normalize();
                }
                p.z += share * height(p.x, p.y, amp * b, at);
            }
            out.push(m);
        }
    }
    out
}

fn screws(d: &Dims, crank_x: [f32; 2]) -> Mesh {
    let mut m = Mesh::default();
    let b = d.b;
    let (x0, x1) = case_x(crank_x);
    let n = (((x1 - x0) / 0.055).round() as usize).max(2);
    let z = flange_z(d) - 0.0012 - 0.055 * b;
    for i in 0..n {
        let x = x0 + (x1 - x0) * (i as f32 + 0.5) / n as f32;
        for s in [-1.0f32, 1.0] {
            m.append(&bolt(0.0075).transformed(pose(Vec3::new(x, s * (flange_y(d) - 0.048 * b), z), -Vec3::Z)));
        }
    }
    // Drain plug at the back of the well.
    m.append(&bolt(0.017).transformed(pose(Vec3::new(x0 + 0.35 * (x1 - x0), -(d.rc + 0.13 * b), flange_z(d) - 0.55 * b), -Vec3::Y)));
    m
}

/// Hull of discs `(centre, radius)`, counter-clockwise.
pub(crate) fn disc_hull(discs: &[(Vec2, f32)]) -> Vec<Vec2> {
    let pts = discs.iter().flat_map(|&(c, r)| (0..40).map(move |k| c + Vec2::from_angle(TAU * k as f32 / 40.0) * r)).collect();
    crate::scene::hull(pts)
}

/// Extrusion with chamfered edges (the outline is shrunk towards its centroid by about `c`).
pub fn bevelled(outline: &[Vec2], z0: f32, z1: f32, c: f32) -> Mesh {
    let n = outline.len();
    let g = outline.iter().copied().sum::<Vec2>() / n as f32;
    let small: Vec<Vec2> = outline.iter().map(|&p| p - (p - g).normalize_or_zero() * c).collect();
    let mut m = Mesh::default();
    for (z, up) in [(z0, false), (z1, true)] {
        let nz = if up { Vec3::Z } else { -Vec3::Z };
        let ci = m.vertex(g.extend(z), nz);
        let v: Vec<u32> = small.iter().map(|p| m.vertex(p.extend(z), nz)).collect();
        for i in 0..n {
            let (a, b) = (v[i], v[(i + 1) % n]);
            if up { m.tri(ci, a, b) } else { m.tri(ci, b, a) }
        }
    }
    // Side normals averaged at the corners when they are nearly flat.
    let side = |i: usize| { let e = outline[(i + 1) % n] - outline[i % n]; Vec2::new(e.y, -e.x).normalize_or_zero() };
    for i in 0..n {
        let j = (i + 1) % n;
        let (p, s, q) = (side(i + n - 1), side(i), side(i + 1));
        let na = if p.dot(s) > 0.8 { (p + s).normalize() } else { s };
        let nb = if q.dot(s) > 0.8 { (q + s).normalize() } else { s };
        let v = [outline[i].extend(z0 + c), outline[j].extend(z0 + c), outline[j].extend(z1 - c), outline[i].extend(z1 - c)];
        let v = [m.vertex(v[0], na.extend(0.0)), m.vertex(v[1], nb.extend(0.0)), m.vertex(v[2], nb.extend(0.0)), m.vertex(v[3], na.extend(0.0))];
        m.quad(v[0], v[1], v[2], v[3]);
        for (za, zb, up) in [(z1 - c, z1, true), (z0 + c, z0, false)] {
            let nz = if up { 1.0 } else { -1.0 };
            let v = [m.vertex(outline[i].extend(za), na.extend(nz)), m.vertex(outline[j].extend(za), nb.extend(nz)), m.vertex(small[j].extend(zb), nb.extend(nz)), m.vertex(small[i].extend(zb), na.extend(nz))];
            if up { m.quad(v[0], v[1], v[2], v[3]) } else { m.quad(v[3], v[2], v[1], v[0]) }
        }
    }
    m
}

/// Maps a local (y, z, x) mesh, drawn in its x-y plane, to world axes.
fn along_x() -> Mat4 {
    Mat4::from_cols(Vec4::Y, Vec4::Z, Vec4::X, Vec4::W)
}

fn front(d: &Dims, plan: &HeadPlan, crank_x: [f32; 2]) -> Mesh {
    let b = d.b;
    let mut out = Mesh::default();
    for &tau in &d.tilt {
        // One cover per bank, both reaching down to the crankshaft.
        let mut discs = vec![(Vec2::ZERO, d.rc.min(0.95 * b) + 0.02 * b), (Vec2::new(0.0, flange_z(d) + 0.3 * b), 0.3 * b)];
        let f = bank_frame(tau, 0.0);
        for c in &plan.cams {
            for s in [-1.0f32, 1.0] {
                let p = f.transform_point3(Vec3::new(d.e + s * (c.x - d.e), 0.0, c.z));
                discs.push((Vec2::new(p.y, p.z), 0.27 * b));
            }
        }
        out.append(&front_cover(d, plan, &disc_hull(&discs), crank_x));
    }
    out
}

fn front_cover(d: &Dims, plan: &HeadPlan, hull: &[Vec2], crank_x: [f32; 2]) -> Mesh {
    let b = d.b;
    let (x0, x1) = (crank_x[1] + 0.0002, crank_x[1] + front_depth(d, plan));
    let mut m = bevelled(hull, x0, x1, 0.035 * b).transformed(along_x());
    // Hollow: the chain space.
    let g = hull.iter().copied().sum::<Vec2>() / hull.len() as f32;
    let inner: Vec<Vec2> = hull.iter().map(|&p| p - (p - g).normalize_or_zero() * 0.07 * b).collect();
    m.append(&Mesh::extrude(&inner, x0 + 0.004, x1 - 0.05 * b).flipped().transformed(along_x()));
    // Rim with its screws, crank seal boss.
    let n = 18;
    let len: f32 = (0..hull.len()).map(|i| hull[i].distance(hull[(i + 1) % hull.len()])).sum();
    let (mut acc, mut next) = (0.0, 0.0);
    for i in 0..hull.len() {
        let (p, q) = (hull[i], hull[(i + 1) % hull.len()]);
        let l = p.distance(q);
        while next < acc + l {
            let c = p.lerp(q, (next - acc) / l.max(1e-6));
            let c = c - (c - g).normalize_or_zero() * 0.10 * b;
            m.append(&Mesh::lathe(&[(0.0, 0.0), (0.062 * b, 0.0), (0.055 * b, 0.05 * b), (0.0, 0.05 * b)], 20).transformed(pose(Vec3::new(x1 - 0.002, c.x, c.y), Vec3::X)));
            m.append(&bolt(0.0075).transformed(pose(Vec3::new(x1 - 0.002 + 0.05 * b, c.x, c.y), Vec3::X)));
            next += len / n as f32;
        }
        acc += l;
    }
    m.append(&ring(0.25 * b, 0.42 * b, 0.02 * b, 48).transformed(pose(Vec3::X * (x1 + 0.015 * b), Vec3::X)));
    m
}

fn fins(g: &EngineGeometry, d: &Dims, plan: &HeadPlan) -> Mesh {
    let b = d.b;
    let rb = 0.5 * b;
    let mut m = Mesh::default();
    let square = |half: f32| move |a: f32| { let u = Vec2::from_angle(a); half / (u.x.abs().powi(6) + u.y.abs().powi(6)).powf(1.0 / 6.0) };
    for c in &g.cylinders {
        let f = bank_frame(d.tilt[c.bank.min(d.tilt.len() - 1)], c.axial as f32);
        let pitch = (0.105 * b).clamp(0.0065, 0.011);
        let (z0, z1) = (d.bore_bottom + 0.14 * b, d.deck - 0.02 * b);
        let n = ((z1 - z0) / pitch) as usize;
        for i in 0..n {
            let z = z0 + (z1 - z0) * (i as f32 + 0.5) / n as f32;
            // Longer towards the head, where the heat is.
            let half = rb + b * (0.24 + 0.14 * i as f32 / n as f32);
            // Up to the tunnel of the timing drive, which stands against the front of the first cylinder.
            let first = plan.driven() && g.cylinders.iter().all(|o| o.bank != c.bank || o.axial <= c.axial);
            let outline = move |a: f32| square(half)(a).min(if first && a.sin() < 0.0 { -0.60 * b / a.sin() } else { f32::MAX });
            m.append(&plate(outline, rb + 0.03 * b, z - 0.0011, z + 0.0011, 96).transformed(f * Mat4::from_translation(Vec3::new(d.e, 0.0, 0.0))));
        }
        // Head fins, below the cam box and above the gasket face.
        let (z0, z1) = (d.deck + 0.12 * b, plan.rim - 0.10 * b);
        let n = ((z1 - z0) / pitch).max(2.0) as usize;
        for i in 0..n {
            let z = z0 + (z1 - z0) * (i as f32 + 0.5) / n as f32;
            let t = |s: f32| {
                // Front and rear faces only: the ports leave sideways.
                let (y0, y1) = (0.55 * b, axial_margin(d) + 0.17 * b);
                let (y0, y1) = if s > 0.0 { (y0, y1) } else { (-y1, -y0) };
                Mesh::block(Vec3::new(d.e - 0.6 * b, y0, z - 0.0011), Vec3::new(d.e + 0.6 * b, y1, z + 0.0011))
            };
            m.append(&t(1.0).transformed(f));
            if !plan.driven() || g.cylinders.iter().any(|o| o.bank == c.bank && o.axial > c.axial) {
                m.append(&t(-1.0).transformed(f));
            }
        }
    }
    m
}

// --- moving parts -----------------------------------------------------------------------------

/// Section `profile` (closed, `(r, z)`) turned about z but for a gap of `gap` metres at the angle `at`: a split ring.
pub(crate) fn split_ring(profile: &[(f32, f32)], round: f32, gap: f32, at: f32) -> Mesh {
    let r = profile.iter().map(|p| p.0).fold(0.0, f32::max);
    let miss = gap / r;
    let mut m = Mesh::lathe_soft(profile, 144, round);
    let row = m.positions.len() / 145;
    for (i, (p, n)) in m.positions.iter_mut().zip(&mut m.normals).enumerate() {
        // Closed up a little as it goes around.
        let turn = Quat::from_rotation_z(at + 0.5 * miss - miss * (i / row) as f32 / 144.0);
        (*p, *n) = (turn * *p, turn * *n);
    }
    // Ends of the ring.
    let c = profile.iter().skip(1).map(|&(r, z)| Vec2::new(r, z)).sum::<Vec2>() / (profile.len() - 1) as f32;
    for (first, a, out) in [(0, at + 0.5 * miss, -1.0f32), (144 * row, at - 0.5 * miss, 1.0)] {
        let u = Vec2::from_angle(a);
        let n = u.perp().extend(0.0) * out;
        let o = m.vertex((u * c.x).extend(c.y), n);
        let ids: Vec<u32> = (first..first + row).map(|i| m.vertex(m.positions[i], n)).collect();
        for w in ids.windows(2) {
            if out < 0.0 { m.tri(o, w[1], w[0]) } else { m.tri(o, w[0], w[1]) }
        }
    }
    m
}

/// Rings of a piston of radius `rr` in the grooves whose lower faces are at `grooves` (from the top), `gw` high and `g`
/// deep: a barrel-faced compression ring, a taper-faced one and an oil ring made of two rails and their expander, the
/// gaps a third of a turn apart **[S]**.
pub fn piston_rings(b: f32, rr: f32, grooves: [f32; 3], gw: f32, g: f32) -> Mesh {
    let (ri, ro, c) = (rr - 0.9 * g, rr + 0.0004 * b, 0.0015 * b);
    let (lo, hi) = (0.002 * b, gw - 0.002 * b);
    let mid = 0.5 * gw;
    let gap = 0.006 * b;
    let [top, second, oil] = grooves;
    let mut m = split_ring(&[(ri, top + lo), (ro - 0.0012 * b, top + lo), (ro, top + mid), (ro - 0.0012 * b, top + hi), (ri, top + hi), (ri, top + lo)], c, gap, 0.6);
    m.append(&split_ring(&[(ri, second + lo), (ro, second + lo), (ro - 0.0022 * b, second + hi), (ri, second + hi), (ri, second + lo)], c, gap, 0.6 + TAU / 3.0));
    let t = 0.26 * (hi - lo);
    for z in [oil + lo, oil + hi - t] {
        m.append(&split_ring(&[(ri, z), (ro, z), (ro, z + t), (ri, z + t), (ri, z)], 0.4 * t, gap, 0.6 + 2.0 * TAU / 3.0 + if z > oil + mid { 0.25 } else { 0.0 }));
    }
    let (a, z) = (ro - 0.35 * g, [oil + lo + t, oil + hi - t]);
    m.append(&Mesh::lathe(&[(ri, z[0]), (a, z[0]), (a, z[1]), (ri, z[1]), (ri, z[0])], 96));
    m
}

/// How much the skirt is narrower than the ring belt over the bore **[S]**.
pub const SKIRT_STEP: f32 = 0.0016;

/// Half length of a piston pin **[S]**.
const PIN: f32 = 0.305;

/// Hollow piston pin of radius `r` (axis along y, centred), with the two circlips that hold it in its bosses.
pub fn piston_pin(b: f32, r: f32) -> Mesh {
    let (h, ri) = (PIN * b, 0.58 * r);
    // The bore opens in a cone at both ends.
    let mut m = Mesh::lathe_soft(&[(ri, -h + 0.05 * b), (ri + 0.022 * b, -h), (r, -h), (r, h), (ri + 0.022 * b, h), (ri, h - 0.05 * b), (ri, -h + 0.05 * b)], 72, 0.006 * b);
    let w = 0.0085 * b;
    let ring: Vec<(f32, f32)> = (0..=10).map(|k| { let a = TAU * k as f32 / 10.0; (r - 0.8 * w + w * a.cos(), h + 1.4 * w + w * a.sin()) }).collect();
    let clip = split_ring(&ring, 0.0, 0.30 * r, 0.5 * PI);
    m.append(&clip);
    m.append(&clip.transformed(Mat4::from_rotation_x(PI)));
    m.transformed(pose(Vec3::ZERO, Vec3::Y))
}

/// Graphite coating of the thrust faces of a skirt of radius `r`, from `z0` to `z1`: two patches with rounded corners
/// just over the metal.
pub fn skirt_coating(r: f32, z0: f32, z1: f32) -> Mesh {
    let mut m = Mesh::default();
    let (half, round) = (0.60, 0.012 / 0.086 * r);
    let (nu, nv) = (40, 24);
    for side in [0.0, PI] {
        let first = m.positions.len() as u32;
        for i in 0..=nv {
            let z = z0 + (z1 - z0) * i as f32 / nv as f32;
            // Narrower near the ends: quarter circles.
            let e = (round - (z - z0).min(z1 - z)).max(0.0);
            let w = half - (round - (round * round - e * e).max(0.0).sqrt()) / r;
            for j in 0..=nu {
                let u = Vec2::from_angle(side + w * (2.0 * j as f32 / nu as f32 - 1.0));
                m.vertex((u * r).extend(z), u.extend(0.0));
            }
        }
        for i in 0..nv {
            for j in 0..nu {
                let v = first + i * (nu + 1) + j;
                m.quad(v, v + 1, v + nu + 2, v + nu + 1);
            }
        }
    }
    m
}

/// Skirt and pin bosses of a piston (local: z along the bore, z = 0 on the pin axis, pin along y).
pub fn piston_skirt(d: &Dims, rr: f32, top: f32, under: f32, pin_r: f32, q: f32) -> Mesh {
    let b = d.b;
    let t = 0.055 * b;
    let mut s = Solid { blend: 0.03 * b, ..Default::default() };
    s.add.push(Prim::Cone { a: Vec3::Z * -d.skirt, b: Vec3::Z * top, ra: rr - SKIRT_STEP * b, rb: rr - SKIRT_STEP * b });
    s.cut.push(Prim::Cone { a: Vec3::Z * -(d.skirt + 0.1), b: Vec3::Z * (top + 0.1), ra: rr - t, rb: rr - t });
    // Slipper skirt: the sides over the pin are cut away.
    for k in [-1.0f32, 1.0] {
        s.cut.push(slab(Mat4::IDENTITY, Vec3::new(-0.30 * b, (k * 0.62 * b).min(k * 0.36 * b), -d.skirt - 0.1 * b), Vec3::new(0.30 * b, (k * 0.62 * b).max(k * 0.36 * b), pin_r * 1.2), 0.08 * b));
        s.then.push(Prim::Cone { a: Vec3::Y * k * 0.17 * b, b: Vec3::Y * k * 0.36 * b, ra: pin_r + 0.06 * b, rb: pin_r + 0.055 * b });
        s.then.push(slab(Mat4::IDENTITY, Vec3::new(-0.05 * b, (k * 0.17 * b).min(k * 0.36 * b), 0.0), Vec3::new(0.05 * b, (k * 0.17 * b).max(k * 0.36 * b), under + 0.005 * b), 0.01 * b));
        s.then.push(slab(Mat4::IDENTITY, Vec3::new(-0.32 * b, (k * 0.36 * b).min(k * 0.31 * b), -0.02 * b), Vec3::new(0.32 * b, (k * 0.36 * b).max(k * 0.31 * b), top), 0.01 * b));
    }
    s.last.push(Prim::Cone { a: Vec3::Y * -b, b: Vec3::Y * b, ra: pin_r + 0.0004, rb: pin_r + 0.0004 });
    s.mesh((0.019 * b).clamp(0.0010, 0.004) / q, &[])
}

/// Screws of a big end: distance to the axis of the crankpin, of their heads below it, width across flats **[S]**.
fn rod_screw(d: &Dims) -> (f32, f32, f32) {
    (d.rp + 0.075 * d.b, 0.16 * d.b, (0.085 * d.b).clamp(0.005, 0.013))
}

/// Farthest point of a big end from the axis of the crankshaft: its corners turn about the crankpin as the rod swings.
fn big_end_reach(d: &Dims) -> f32 {
    let (x, z, af) = rod_screw(d);
    d.r + (d.rp + 0.17 * d.b).max((x + 0.7 * af).hypot(z + 0.75 * af)).max((x + 0.065 * d.b).hypot(0.17 * d.b))
}

/// Connecting rod: I-section beam, split big end with its screws (local: small end at the origin,
/// big end at −l on z, pin axis along y). Returns the rod, the screws, the bronze bush of the small end and the two
/// bearing shells of the big end.
pub fn rod(d: &Dims, pin_r: f32, q: f32) -> (Mesh, Mesh, Mesh, Mesh) {
    let b = d.b;
    let l = d.l;
    let (small, big) = (pin_r + 0.055 * b, d.rp + 0.075 * b);
    let (ws, wb) = (0.13 * b, (0.15 * b).min(0.45 * d.pl));
    // Thickness of the bush and of the shells.
    let t = 0.017 * b;
    let mut s = Solid { blend: 0.09 * b, ..Default::default() };
    let y = Vec3::Y;
    let c = Vec3::Z * -l;
    s.add.push(Prim::Cone { a: -y * ws, b: y * ws, ra: small, rb: small });
    s.add.push(Prim::Cone { a: c - y * wb, b: c + y * wb, ra: big, rb: big });
    // Beam: two flanges and a web, wider towards the big end.
    let half = 0.10 * b;
    for k in [-1.0f32, 1.0] {
        let (p, r) = (Vec3::new(k * 0.075 * b, 0.0, -0.8 * small), Vec3::new(k * 0.115 * b, 0.0, -l + 0.75 * big));
        let u = (p - r).normalize();
        let f = Mat4::from_rotation_translation(Quat::from_rotation_arc(Vec3::Z, u), (p + r) * 0.5);
        let h = 0.5 * p.distance(r);
        s.add.push(slab(f, Vec3::new(-0.018 * b, -half, -h), Vec3::new(0.018 * b, half, h), 0.012 * b));
    }
    s.add.push(slab(Mat4::IDENTITY, Vec3::new(-0.10 * b, -0.028 * b, -l + 0.7 * big), Vec3::new(0.10 * b, 0.028 * b, -0.7 * small), 0.01 * b));
    // Screw bosses beside the big end.
    let (xs, zs, af) = rod_screw(d);
    for k in [-1.0f32, 1.0] {
        s.add.push(Prim::Cone { a: c + Vec3::new(k * xs, 0.0, -zs), b: c + Vec3::new(k * xs, 0.0, 0.17 * b), ra: 0.068 * b, rb: 0.062 * b });
    }
    s.last.push(Prim::Cone { a: -y * b, b: y * b, ra: pin_r + t, rb: pin_r + t });
    s.last.push(Prim::Cone { a: c - y * b, b: c + y * b, ra: d.rp + t, rb: d.rp + t });
    // Oil hole of the small end.
    s.last.push(Prim::Cone { a: Vec3::ZERO, b: Vec3::Z * 2.0 * small, ra: 0.018 * b, rb: 0.030 * b });
    // Parting line of the cap.
    s.last.push(slab(Mat4::IDENTITY, Vec3::new(-b, -b, -l - 0.00025), Vec3::new(b, b, -l + 0.00025), 0.0));
    let mut hw = Mesh::default();
    for k in [-1.0f32, 1.0] {
        hw.append(&bolt(af).transformed(pose(c + Vec3::new(k * xs, 0.0, -zs), -Vec3::Z)));
    }
    let sleeve = |ri: f32, half: f32, at: Vec3| Mesh::lathe_soft(&[(ri, -half), (ri + t - 0.0001, -half), (ri + t - 0.0001, half), (ri, half), (ri, -half)], 72, 0.25 * t).transformed(pose(at, y));
    let bush = sleeve(pin_r + 0.0002, 0.97 * ws, Vec3::ZERO);
    let shells = sleeve(d.rp + 0.0002, 0.93 * wb, c);
    (s.mesh((0.017 * b).clamp(0.0009, 0.004) / q, &[]), hw, bush, shells)
}

/// One throw of the crankshaft (local: x along the crankshaft, crankpin at +z, `half`: end of its main journals): the
/// forged webs, then the ground journals.
///
/// Each web is an arm around the two journals with a counterweight opposite the crankpin **[S]**; the journals join it
/// by the fillets that the fatigue of a crankshaft calls for.
pub fn throw(d: &Dims, half: f32, q: f32) -> (Mesh, Mesh) {
    let (b, r, tw, pl, rj, rp, rc) = (d.b, d.r, d.tw, d.pl, d.rj, d.rp, d.rc);
    let x = Vec3::X;
    let pin = Vec3::Z * r;
    // Wide enough for the mesh to follow it.
    let cell = (0.019 * b).min(0.095 * tw).clamp(0.0007, 0.004);
    let edge = (0.27 * tw).max(2.6 * cell).min(0.45 * tw);
    // Counterweights, cut to a sector with hollow flanks.
    let mut s = Solid { blend: 0.45 * tw, ..Default::default() };
    for k in [-1.0f32, 1.0] {
        let (a, c) = (x * k * (0.5 * pl + 0.04 * tw), x * k * (0.5 * pl + tw));
        s.add.push(Prim::Disc { a, b: c, r: rc, round: edge });
        // Arm: discs around the journals and a tapered plate between them.
        let (a, c) = (x * k * 0.5 * pl, x * k * (0.5 * pl + 0.93 * tw));
        let (big, small) = (rj + 0.075 * b, rp + 0.07 * b);
        s.then.push(Prim::Disc { a, b: c, r: big, round: edge });
        s.then.push(Prim::Disc { a: a + pin, b: c + pin, r: small, round: edge });
        // Flanks tangent to both discs.
        let lean = ((big - small) / r).clamp(-0.6, 0.6).asin();
        for side in [-1.0f32, 1.0] {
            let n = Vec2::new(side * lean.cos(), lean.sin());
            let (p0, p1) = (n * big, Vec2::new(0.0, r) + n * small);
            let w = 0.5 * big.min(small);
            let mid = (p0 + p1) * 0.5 - n * w;
            let f = Mat4::from_cols(x.extend(0.0), Vec3::new(0.0, n.x, n.y).extend(0.0), x.cross(Vec3::new(0.0, n.x, n.y)).extend(0.0), Vec3::new(0.5 * (a.x + c.x), mid.x, mid.y).extend(1.0));
            s.then.push(slab(f, Vec3::new(-0.465 * tw, -w, -0.5 * p0.distance(p1)), Vec3::new(0.465 * tw, w, 0.5 * p0.distance(p1)), edge));
        }
    }
    let far = 0.5 * pl + 2.0 * tw;
    // Top of the counterweights, and the hollows between them and the arm.
    s.cut.push(slab(Mat4::IDENTITY, Vec3::new(-far, -2.0 * rc, -0.10 * rc), Vec3::new(far, 2.0 * rc, 3.0 * rc), 0.0));
    for side in [-1.0f32, 1.0] {
        let c = Vec3::new(0.0, side * 1.06 * rc, 0.02 * rc);
        s.cut.push(Prim::Cone { a: c - x * far, b: c + x * far, ra: 0.42 * rc, rb: 0.42 * rc });
    }
    // Journals; their fillets are those of the joints made here.
    s.then.push(Prim::Cone { a: pin - x * (0.5 * pl + 0.4 * tw), b: pin + x * (0.5 * pl + 0.4 * tw), ra: rp, rb: rp });
    for k in [-1.0f32, 1.0] {
        s.then.push(Prim::Cone { a: x * k * (0.5 * pl + 0.6 * tw), b: x * k * half, ra: rj, rb: rj });
    }
    // Oil holes with their countersinks, balancing holes in the rims.
    let hole = 0.020 * b;
    let u = Vec3::new(0.0, 0.5, 0.866);
    s.last.push(Prim::Cone { a: pin, b: pin + u * (rp - 0.8 * hole), ra: hole, rb: hole });
    s.last.push(Prim::Cone { a: pin + u * (rp - 0.8 * hole), b: pin + u * (rp + 0.6 * hole), ra: hole, rb: 2.2 * hole });
    for k in [-1.0f32, 1.0] {
        let m = x * k * 0.5 * (0.5 * pl + tw + half);
        if half - 0.5 * pl - tw > 5.0 * hole {
            s.last.push(Prim::Cone { a: m, b: m + u * 1.2 * rj, ra: hole, rb: hole });
        }
        for a in [-0.16f32, 0.13] {
            let w = Vec3::new(0.0, a.sin(), -a.cos());
            let p = x * k * (0.5 * pl + 0.52 * tw) + w * rc;
            let rb = 0.24 * tw;
            s.last.push(Prim::Cone { a: p - w * 0.16 * rc, b: p + w * rc, ra: rb, rb });
        }
    }
    let m = s.mesh(cell / q.max(1.0), &[]);
    // The journals are what was ground to size.
    let ground = |c: Vec3| {
        let ax = c.x.abs();
        let on = |r: f32, z: f32| (Vec2::new(c.y, c.z - z).length() - r).abs() < 0.0015 * b;
        usize::from(ax < 0.5 * pl - 0.12 * tw && on(rp, r) || ax > 0.5 * pl + 1.05 * tw && on(rj, 0.0))
    };
    let mut parts = split(&m, 1, ground).into_iter();
    (parts.next().unwrap_or_default(), parts.next().unwrap_or_default())
}

/// Flywheel with its ring gear and front pulley: `(flywheel, pulley)`, axis +z.
pub fn wheels(d: &Dims) -> (Mesh, Mesh) {
    let b = d.b;
    let rf = d.r + 0.9 * b;
    let rj = d.rj;
    // The disc stops at the seat of the ring gear, behind a shoulder.
    let (seat, face) = (0.93 * rf, 0.125 * b);
    let mut fly = Mesh::lathe_soft(&[(0.0, 0.0), (0.955 * rf, 0.0), (0.955 * rf, 0.028 * b), (seat, 0.028 * b), (seat, 0.21 * b), (0.72 * rf, 0.21 * b), (0.66 * rf, 0.12 * b), (rj * 1.75, 0.12 * b), (rj * 1.70, 0.16 * b), (0.0, 0.16 * b)], 180, 0.012 * b);
    // Friction face of the clutch, ground: a shallow step.
    fly.append(&Mesh::lathe_soft(&[(0.70 * rf, 0.205 * b), (0.90 * rf, 0.205 * b), (0.90 * rf, 0.216 * b), (0.74 * rf, 0.216 * b), (0.70 * rf, 0.205 * b)], 180, 0.003 * b));
    // Ring gear of the starter: teeth with sloping flanks on a shrunk ring.
    let teeth = ((TAU * rf / 0.0085) as usize).clamp(60, 160);
    let root = 0.965 * rf;
    let gear: Vec<Vec2> = (0..teeth).flat_map(|i| [(0.0, root), (0.22, root), (0.40, rf), (0.68, rf), (0.86, root)].map(|(f, r)| Vec2::from_angle(TAU * (i as f32 + f) / teeth as f32) * r)).collect();
    fly.append(&Mesh::extrude(&gear, 0.030 * b, face));
    fly.append(&Mesh::lathe_soft(&[(seat - 0.001 * b, 0.032 * b), (0.958 * rf, 0.032 * b), (0.958 * rf, face + 0.008 * b), (seat - 0.001 * b, face + 0.008 * b)], 180, 0.004 * b));
    for k in 0..8 {
        let c = Vec2::from_angle(TAU * k as f32 / 8.0) * rj * 1.32;
        fly.append(&bolt(0.0125).transformed(Mat4::from_translation(c.extend(0.16 * b))));
    }
    for k in 0..6 {
        let c = Vec2::from_angle(TAU * (k as f32 + 0.5) / 6.0) * rf * 0.86;
        fly.append(&bolt(0.009).transformed(Mat4::from_translation(c.extend(0.216 * b))));
    }
    // Poly-V pulley with a damper ring.
    let r = 0.62 * b;
    let w = 0.24 * b;
    let mut prof = vec![(0.0, 0.0), (0.28 * b, 0.0), (0.30 * b, 0.05 * b), (r - 0.10 * b, 0.05 * b), (r - 0.09 * b, 0.0), (r, 0.0)];
    let v = 6;
    for k in 0..v {
        let z = 0.04 * b + (w - 0.08 * b) * k as f32 / v as f32;
        let p = (w - 0.08 * b) / v as f32;
        prof.extend([(r, z + 0.10 * p), (r - 0.70 * p, z + 0.44 * p), (r - 0.70 * p, z + 0.56 * p), (r, z + 0.90 * p)]);
    }
    prof.extend([(r, w), (r - 0.09 * b, w), (r - 0.10 * b, w - 0.07 * b), (0.20 * b, w - 0.07 * b), (0.20 * b, w - 0.02 * b), (0.0, w - 0.02 * b)]);
    let mut pulley = Mesh::lathe_soft(&prof, 128, 0.006 * b);
    pulley.append(&bolt(0.019).transformed(Mat4::from_translation(Vec3::Z * (w - 0.02 * b))));
    (fly, pulley)
}

/// Cam lobe (axis z, width `w` centred on z = 0): the simulated lift law, sampled over one cycle,
/// wrapped once around the base circle, so that the roller always touches it. `angle` 0 is the
/// firing TDC.
///
/// `centre`: place of the centre of the roller seen from the camshaft for a lift of the valve: along the axis of the
/// valve, and across it (the valves of a side need not be in line).
///
/// Returns the ground track with its rounded edges, then the flanks: a machined land, a shallow recess and the boss
/// that joins the shaft **[S]**.
pub fn lobe(centre: impl Fn(f32) -> Vec2, roller: f32, curve: &[f64], w: f32, base: f32) -> (Mesh, Mesh) {
    let n = curve.len().max(3);
    let lift = |i: usize| curve.get(i % n).copied().unwrap_or(0.0).max(0.0) as f32;
    // The cam is the path of the centre of the roller moved inwards by its radius, so it touches it on its flanks too.
    let centre = |i: usize| Vec2::from_angle(TAU * i as f32 / n as f32).rotate(centre(lift(i)));
    let outline: Vec<Vec2> = (0..n).map(|i| centre(i) + (centre(i + 1) - centre(i + n - 1)).perp().normalize_or_zero() * roller).collect();
    let outline = outline.as_slice();
    let normal = move |i: usize| (outline[(i + 1) % n] - outline[(i + n - 1) % n]).perp().normalize_or_zero() * -1.0;
    let (mut track, mut flanks) = (Mesh::default(), Mesh::default());
    // Rings of points (place, normal), joined two by two.
    type Ring<'a> = &'a dyn Fn(usize) -> (Vec3, Vec3);
    let join = |m: &mut Mesh, a: Ring, b: Ring, up: bool| {
        let first = m.positions.len() as u32;
        for i in 0..n {
            for (p, q) in [a(i), b(i)] {
                m.vertex(p, q);
            }
        }
        for i in 0..n as u32 {
            let j = (i + 1) % n as u32;
            let (p, q, r, s) = (first + 2 * i, first + 2 * j, first + 2 * j + 1, first + 2 * i + 1);
            if up { m.quad(p, q, r, s) } else { m.quad(s, r, q, p) }
        }
    };
    let c = 0.09 * w;
    let h = 0.5 * w;
    let edge = move |t: f32| (c * (1.0 - (t * 0.5 * PI).cos()), h - c + c * (t * 0.5 * PI).sin());
    join(&mut track, &|i| (outline[i].extend(c - h), normal(i).extend(0.0)), &|i| (outline[i].extend(h - c), normal(i).extend(0.0)), true);
    let (land, deep, hub) = (c + 0.10 * base, 0.045 * w, JOURNAL * base);
    for s in [-1.0f32, 1.0] {
        let up = s > 0.0;
        for k in 0..4 {
            let ring = |t: f32| move |i: usize| {
                let ((inset, z), a) = (edge(t), t * 0.5 * PI);
                ((outline[i] - normal(i) * inset).extend(s * z), (normal(i) * a.cos()).extend(s * a.sin()))
            };
            join(&mut track, &ring(k as f32 / 4.0), &ring((k + 1) as f32 / 4.0), up);
        }
        let face = |inset: f32, z: f32, slope: f32| move |i: usize| ((outline[i] - normal(i) * inset).extend(s * z), (normal(i) * -slope).extend(s).normalize());
        // The boss is round: its points stand at the angles of those of the outline.
        let round = |r: f32, z: f32, nr: f32, nz: f32| move |i: usize| { let u = outline[i].normalize_or(Vec2::X); ((u * r).extend(s * z), (u * nr).extend(s * nz).normalize()) };
        join(&mut flanks, &face(c, h, 0.0), &face(land, h, 0.0), up);
        join(&mut flanks, &face(land, h, 1.0), &face(land + deep, h - deep, 1.0), up);
        join(&mut flanks, &face(land + deep, h - deep, 0.0), &round(hub + 0.6 * deep, h - deep, 0.0, 1.0), up);
        join(&mut flanks, &round(hub + 0.6 * deep, h - deep, 0.3, 1.0), &round(hub, h - 0.4 * deep, 1.0, 0.3), up);
        let top = h + 0.07 * w;
        join(&mut flanks, &round(hub, h - 0.4 * deep, 1.0, 0.0), &round(hub, top - 0.0006, 1.0, 0.0), up);
        join(&mut flanks, &round(hub, top - 0.0006, 1.0, 1.0), &round(hub - 0.0006, top, 1.0, 1.0), up);
        join(&mut flanks, &round(hub - 0.0006, top, 0.0, 1.0), &round(0.5 * CORE * base, top, 0.0, 1.0), up);
    }
    // Closed inside the shaft.
    (track, flanks)
}

/// Radius of the bearings of a camshaft over that of its base circle, and of the shaft between them **[S]**.
pub const JOURNAL: f32 = 0.72;
/// See [`JOURNAL`].
const CORE: f32 = 0.60;

/// A camshaft without its lobes (axis z, from 0 to `len`): the ground journals at `bearings`, `half` long on either
/// side, and the hollow cast shaft that carries them.
pub fn cam_shaft(base: f32, len: f32, bearings: &[f32], half: f32) -> (Mesh, Mesh) {
    let (rj, rc, ri, f) = (JOURNAL * base, CORE * base, 0.26 * base, 0.10 * base);
    let mut at: Vec<f32> = bearings.to_vec();
    at.sort_by(f32::total_cmp);
    let mut journals = Mesh::default();
    let mut core = vec![(ri, 0.0), (rc - 0.0010, 0.0), (rc, 0.0010)];
    for z in at {
        let (a, b) = ((z - half).max(0.004), (z + half).min(len - 0.004));
        journals.append(&Mesh::lathe(&[(rc - 0.002, a), (rj - 0.0008, a), (rj, a + 0.0008), (rj, b - 0.0008), (rj - 0.0008, b), (rc - 0.002, b), (rc - 0.002, a)], 72));
        // Fillets up to the shoulders.
        core.extend([(rc, a - f), (rc + 0.25 * (rj - rc), a - 0.4 * f), (rj - 0.0012, a - 0.0001), (rc - 0.001, a - 0.0001), (rc - 0.001, b + 0.0001), (rj - 0.0012, b + 0.0001), (rc + 0.25 * (rj - rc), b + 0.4 * f), (rc, b + f)]);
    }
    core.extend([(rc, len - 0.0010), (rc - 0.0010, len), (ri, len), (ri, 0.0)]);
    // Close bearings leave no room for both fillets.
    for k in 1..core.len() - 3 {
        core[k].1 = core[k].1.max(core[k - 1].1).clamp(0.0, len);
    }
    (journals, Mesh::lathe(&core, 72))
}

/// Valve spring: a coil of round wire with closed ends ground flat **[S]** (proportions; the simulation
/// only knows the lift).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Spring {
    /// Mean radius of the coil, m.
    pub r: f32,
    /// Radius of the wire, m.
    pub wire: f32,
    /// Number of turns, the two dead ones included.
    pub turns: f32,
}

/// Thickness of the cup the spring stands on, over the valve head diameter.
const CUP: f32 = 0.022;

impl Spring {
    /// Spring of a valve of head diameter `dh`, `height` long when it is closed, whose coils stay
    /// apart at the largest lift.
    pub fn new(dh: f32, height: f32, lift: f32) -> Spring {
        let wire = 0.042 * dh;
        // Coil-bound height: (2 turns − 1) wire radii, the ends being ground.
        let room = (height - lift - 0.04 * dh).max(0.2 * height);
        let turns = (((room / wire + 1.0) * 0.5 * 4.0).floor() / 4.0).clamp(4.5, 7.0);
        Spring { r: 0.305 * dh, wire: wire.min(room / (2.0 * turns - 1.0)), turns }
    }

    /// The spring pressed to `height`, from z = 0. Only the active turns close up: the wire stays
    /// round and the dead coils keep their shape.
    pub fn mesh(&self, height: f32) -> Mesh {
        const ARC: usize = 16;
        let Spring { r, wire: w, turns } = *self;
        let n = (turns * 40.0).ceil() as usize;
        // Dead coils: turns that touch, the tip ground to a quarter of the wire over three
        // quarters of a turn.
        let pitch = (height - 3.0 * w) / (turns - 2.0);
        let low = |t: f32| w * (2.0 * t - 0.5);
        let rise = |t: f32| if t < 1.0 { low(t) } else if t > turns - 1.0 { height - low(turns - t) } else { low(1.0) + pitch * (t - 1.0) };
        let z = |t: f32| [-0.15, -0.05, 0.05, 0.15].map(|e| rise(t + e)).iter().sum::<f32>() / 4.0;
        let mut m = Mesh::default();
        let row = (ARC + 3) as u32;
        let mut cut = vec![false; n + 1];
        for (i, cut) in cut.iter_mut().enumerate() {
            let t = turns * i as f32 / n as f32;
            let out = Vec2::from_angle(TAU * t).extend(0.0);
            let c = out * r + Vec3::Z * z(t);
            let along = (Vec3::Z.cross(out) * TAU * r + Vec3::Z * (z(t + 0.01) - z(t - 0.01)) / 0.02).normalize();
            let down = along.cross(out);
            // Section of the wire: the arc left by the ground plane, then its chord.
            let q = (w * -down.z).max(1e-9);
            let (kb, kt) = ((c.z / q).clamp(-1.0, 1.0).asin(), ((height - c.z) / q).clamp(-1.0, 1.0).asin());
            // Start of the arc: opposite sides at both ends, turned slowly in between.
            let f = ((t - 1.0) / (turns - 2.0)).clamp(0.0, 1.0);
            let start = (PI - kb) * (1.0 - f) - kt * f;
            let span = PI + 2.0 * if f < 0.5 { kb } else { kt };
            *cut = span < TAU - 1e-3;
            let at = |a: f32| out * a.cos() + down * a.sin();
            for k in 0..=ARC {
                let d = at(start + span * k as f32 / ARC as f32);
                m.vertex(c + d * w, d);
            }
            let flat = if f < 0.5 { -Vec3::Z } else { Vec3::Z };
            m.vertex(c + at(start + span) * w, flat);
            m.vertex(c + at(start) * w, flat);
        }
        for i in 0..n {
            let (a, b) = (i as u32 * row, (i + 1) as u32 * row);
            for k in 0..ARC as u32 {
                m.quad(a + k, a + k + 1, b + k + 1, b + k);
            }
            if cut[i] || cut[i + 1] {
                let k = ARC as u32 + 1;
                m.quad(a + k, a + k + 1, b + k + 1, b + k);
            }
        }
        // Sheared ends of the wire.
        for (i, last) in [(0, false), (n, true)] {
            let base = i * row as usize;
            let ring: Vec<Vec3> = m.positions[base..=base + ARC].to_vec();
            let c = ring.iter().copied().sum::<Vec3>() / ring.len() as f32;
            let mut nn = (ring[0] - c).cross(ring[ARC / 3] - c).normalize_or(Vec3::Y);
            if !last {
                nn = -nn;
            }
            let o = m.vertex(c, nn);
            let ids: Vec<u32> = ring.iter().map(|&p| m.vertex(p, nn)).collect();
            for k in 0..ids.len() {
                let (a, b) = (ids[k], ids[(k + 1) % ids.len()]);
                if last { m.tri(o, a, b) } else { m.tri(o, b, a) }
            }
        }
        m
    }
}

/// What a valve spring stands on (local: spring pocket at z = 0): the steel cup that centres it, with
/// the garter spring of the stem seal, and the rubber of that seal. `rs`: radius of the stem.
pub fn spring_cup(dh: f32, rs: f32) -> (Mesh, Mesh) {
    let (t, bore) = (CUP * dh, rs + 0.0018);
    let (rim, c) = (0.385 * dh, 0.25 * CUP * dh);
    let mut steel = Mesh::lathe(&[(bore, 0.0002), (rim - c, 0.0002), (rim, 0.0002 + c), (rim, 0.075 * dh), (rim - c, 0.08 * dh), (rim - 0.6 * t, 0.075 * dh), (rim - t, t + c), (rim - 1.3 * t, t), (bore, t), (bore, 0.0002)], 64);
    // Lip seal pressed on the guide, closed on the stem above it.
    let (ro, h) = ((rs + 0.0034).min(0.24 * dh), 0.27 * dh);
    let (foot, neck) = (t + 0.0002, 0.17 * dh);
    let rubber = Mesh::lathe(&[(bore, foot), (ro, foot), (ro, neck), (0.45 * ro + 0.55 * rs, neck + 0.025 * dh), (0.45 * ro + 0.55 * rs, neck + 0.05 * dh), (0.75 * ro + 0.25 * rs, neck + 0.075 * dh), (0.7 * ro + 0.3 * rs, h), (rs + 0.0002, h), (rs + 0.0002, neck), (bore, neck - 0.01 * dh), (bore, foot)], 40);
    let g = 0.013 * dh;
    let rg = 0.45 * ro + 0.55 * rs + 0.8 * g;
    let ring: Vec<(f32, f32)> = (0..=10).map(|k| { let a = TAU * k as f32 / 10.0; (rg + g * a.cos(), neck + 0.0375 * dh + g * a.sin()) }).collect();
    steel.append(&Mesh::lathe_smooth(&ring, 40));
    (steel, rubber)
}

/// Height of the spring of a valve whose place is `length` tall: what the cup leaves.
pub fn spring_height(dh: f32, length: f32) -> f32 {
    length - CUP * dh - 0.0002
}

/// Valve (local: face at z = 0, stem along +z) of head diameter `dh`, stem diameter `ds` and length `len`, then its
/// retainer with the collets.
pub fn valve(dh: f32, ds: f32, len: f32) -> (Mesh, Mesh) {
    let (rh, rs) = (0.5 * dh, 0.5 * ds);
    // Head: face with a shallow turned recess, margin, 45° seat face, tulip to the stem.
    let prof = [(0.0, 0.012 * dh), (0.30 * dh, 0.012 * dh), (0.33 * dh, 0.0), (rh, 0.0), (rh, 0.05 * dh), (rh - 0.06 * dh, 0.11 * dh)];
    let mut head = Mesh::lathe_soft(&prof, 96, 0.012 * dh);
    let (r0, z0, zt) = (rh - 0.06 * dh, 0.11 * dh, 0.55 * dh);
    let tulip: Vec<(f32, f32)> = (0..=28).map(|k| k as f32 / 28.0).map(|f| (rs + (r0 - rs) * (1.0 - f).powi(3), z0 + (zt - z0) * f)).collect();
    head.append(&Mesh::lathe_smooth(&tulip, 96));
    let ret = len - RETAINER * dh;
    // Stem, with the groove of the collets just above the retainer.
    let (g, zg) = (0.86 * rs, ret + 0.045 * dh);
    head.append(&Mesh::lathe_soft(&[(rs, zt), (rs, zg), (g, zg + 0.1 * rs), (g, zg + 0.5 * rs), (rs, zg + 0.6 * rs), (rs, len), (0.0, len)], 40, 0.12 * rs));
    // Retainer: a dished washer on its collets, two half cones with a gap between them.
    let mut m = Mesh::lathe_soft(&[(0.19 * dh, ret - 0.10 * dh), (0.21 * dh, ret), (0.36 * dh, ret), (0.375 * dh, ret + 0.015 * dh), (0.375 * dh, ret + 0.05 * dh), (0.36 * dh, ret + 0.065 * dh), (0.22 * dh, ret + 0.065 * dh), (0.17 * dh, ret + 0.03 * dh), (0.13 * dh, ret - 0.10 * dh), (0.19 * dh, ret - 0.10 * dh)], 64, 0.008 * dh);
    let cone = |z: f32| 0.13 * dh + 0.04 * dh * ((z - ret + 0.10 * dh) / (0.13 * dh));
    let (zl, zh) = (ret - 0.095 * dh, ret + 0.04 * dh);
    for k in 0..2 {
        // Half ring: outer and inner walls, top and bottom, the two ends.
        let (a0, n) = (PI * k as f32 + 0.06, 24);
        let ring = |i: usize| Vec2::from_angle(a0 + (PI - 0.12) * i as f32 / n as f32);
        for i in 0..n {
            let (u, v) = (ring(i), ring(i + 1));
            let at = |u: Vec2, r: f32, z: f32| (u * r).extend(z);
            let mut face = |p: [(Vec2, f32, f32); 4], n: [Vec3; 4]| { let q: [u32; 4] = std::array::from_fn(|j| m.vertex(at(p[j].0, p[j].1, p[j].2), n[j])); m.quad(q[0], q[1], q[2], q[3]) };
            let (o, w) = (u.extend(0.0), v.extend(0.0));
            face([(u, cone(zl), zl), (v, cone(zl), zl), (v, cone(zh), zh), (u, cone(zh), zh)], [o, w, w, o]);
            face([(v, rs, zl), (u, rs, zl), (u, rs, zh), (v, rs, zh)], [-w, -o, -o, -w]);
            face([(u, cone(zh), zh), (v, cone(zh), zh), (v, rs, zh), (u, rs, zh)], [Vec3::Z; 4]);
            face([(v, cone(zl), zl), (u, cone(zl), zl), (u, rs, zl), (v, rs, zl)], [-Vec3::Z; 4]);
        }
        for (u, out) in [(ring(0), -1.0f32), (ring(n), 1.0)] {
            let nn = u.perp().extend(0.0) * out;
            let q = [(rs, zl), (cone(zl), zl), (cone(zh), zh), (rs, zh)].map(|(r, z)| m.vertex((u * r).extend(z), nn));
            if out < 0.0 { m.quad(q[0], q[1], q[2], q[3]) } else { m.quad(q[3], q[2], q[1], q[0]) }
        }
    }
    (head, m)
}

/// Pose of a camshaft in a bank frame: axis at `at`, turned so that the point of the lobe at the
/// cam angle `angle` faces `dir` (lateral, vertical).
pub fn cam_pose(at: Vec3, dir: Vec2, angle: f32) -> Mat4 {
    let u = Vec2::from_angle(-angle).rotate(dir);
    // Lobe angles run from x to y of the lobe; its axis is −y of the bank frame.
    let x = Vec3::new(u.x, 0.0, u.y);
    let z = -Vec3::Y;
    Mat4::from_cols(x.extend(0.0), z.cross(x).extend(0.0), z.extend(0.0), at.extend(1.0))
}

#[cfg(test)]
mod spring_tests {
    use super::*;

    /// The wire of a valve spring stays round when it is pressed, its coils apart, its ends flat on
    /// their seats.
    #[test]
    fn a_pressed_spring_keeps_its_wire() {
        for (dh, height, lift) in [(0.033, 0.0273, 0.0095), (0.040, 0.033, 0.012), (0.018, 0.0147, 0.006)] {
            let s = Spring::new(dh, height, lift);
            let volume = |m: &Mesh| m.indices.chunks(3).map(|t| { let [a, b, c] = [t[0], t[1], t[2]].map(|i| m.positions[i as usize]); a.dot(b.cross(c)) }).sum::<f32>() / 6.0;
            let (open, pressed) = (s.mesh(height), s.mesh(height - lift));
            for (m, h) in [(&open, height), (&pressed, height - lift)] {
                let (lo, hi) = m.bounds();
                assert!(lo.z.abs() < 1e-6 && (hi.z - h).abs() < 1e-6, "{lo} {hi} {h}");
                // Flat ends: a good part of a turn lies in each seat plane.
                let flat = |z: f32| m.positions.iter().zip(&m.normals).filter(|(p, n)| (p.z - z).abs() < 1e-7 && n.z.abs() > 0.999).count();
                assert!(flat(0.0) > 50 && flat(h) > 50, "{} {}", flat(0.0), flat(h));
                assert!(m.indices.chunks(3).all(|t| t.iter().all(|&i| m.normals[i as usize].is_finite())));
            }
            let (a, b) = (volume(&open), volume(&pressed));
            let wire = PI * s.wire * s.wire * TAU * s.r * s.turns;
            assert!((a / b - 1.0).abs() < 0.03 && a < wire && a > 0.8 * wire, "{a:e} {b:e} {wire:e}");
            assert!((height - lift - 3.0 * s.wire) / (s.turns - 2.0) > 2.0 * s.wire, "coils bind: {s:?}");
        }
    }
}
