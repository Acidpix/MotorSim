//! The reed valve block of a two-stroke: a housing on the barrel, a wedge-shaped cage with its windows,
//! the petals screwed at its wide end and their stop plates.
//!
//! The petals have the simulated number, width, length and tip lift; the cage and the housing have common
//! proportions **[S]**. Local frame: the end of the intake duct at the origin, the gas along +y towards the
//! barrel, z up.

use crate::mesh::Mesh;
use crate::scene::{Material, flags, materials};
use crate::sdf::{Prim, Solid};
use glam::{Mat4, Quat, Vec3};
use sim_core::engine::snapshot::ReedGeom;

/// Length of the block along the duct, m **[S]**.
pub const DEPTH: f32 = 0.046;
/// Half angle of the wedge, rad **[S]**.
const WEDGE: f32 = 0.45;
/// Where the petals are clamped, along the block, m.
const ROOT: f32 = 0.004;
/// Gap between two petals side by side, m.
const GAP: f32 = 0.002;
/// Pieces a petal is drawn with, for its bend.
const PIECES: usize = 6;

/// One piece of a petal.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Segment {
    /// Face of the wedge: 1 the upper one, −1 the lower one.
    side: f32,
    /// Position across the block, m.
    across: f32,
    /// Piece, from the clamped end.
    piece: usize,
    /// Free length of the petal, m.
    length: f32,
}

/// Deflection of a uniformly loaded cantilever at `s` (0 clamped, 1 free), per unit of tip deflection.
fn bend(s: f32) -> f32 {
    s * s * (6.0 - 4.0 * s + s * s) / 3.0
}

impl Segment {
    /// Where the piece is for a tip lift in metres: it follows the bent petal away from its seat.
    pub fn pose(&self, tip: f32) -> Mat4 {
        let lift = tip.clamp(0.0, 0.3 * self.length);
        // The face falls towards the apex of the wedge; its outward normal carries the lift.
        let along = Vec3::new(0.0, WEDGE.cos(), -self.side * WEDGE.sin());
        let out = Vec3::new(0.0, WEDGE.sin(), self.side * WEDGE.cos());
        let root = Vec3::new(self.across, ROOT, self.side * (self.length * WEDGE.sin() + 0.0022));
        let point = |i: usize| {
            let s = i as f32 / PIECES as f32;
            root + along * (s * self.length) + out * (lift * bend(s))
        };
        let (a, b) = (point(self.piece), point(self.piece + 1));
        // The piece is built along +y, its thickness along +z.
        let turn = Quat::from_rotation_arc(Vec3::Y, (b - a).normalize_or(along));
        Mat4::from_translation(0.5 * (a + b)) * Mat4::from_quat(turn)
    }
}

/// A part of the block.
#[derive(Debug, Clone)]
pub struct Part {
    /// Its shape.
    pub mesh: Mesh,
    /// Its surface; [`flags::CUT`] for the parts that a section opens.
    pub material: Material,
    /// The piece of petal it is, if it moves.
    pub segment: Option<Segment>,
}

/// Half width and half height of the outline of the housing, flange included, m.
pub fn outline(g: &ReedGeom) -> (f32, f32) {
    let (hx, hz) = inner(g);
    (hx + 0.010, hz + 0.015)
}

/// Half width and half height inside the housing, about the cage, m.
pub(crate) fn inner(g: &ReedGeom) -> (f32, f32) {
    let span = g.petals.div_ceil(2).max(1) as f32 * (g.width as f32 + GAP) + GAP;
    (0.5 * span, g.length as f32 * WEDGE.sin() + 0.002)
}

/// The parts of a block.
pub fn parts(g: &ReedGeom) -> Vec<Part> {
    let (width, length) = (g.width as f32, g.length as f32);
    let per_face = g.petals.div_ceil(2).max(1);
    let (hx, hz) = inner(g);
    let slab = |lo: Vec3, hi: Vec3, round: f32| Prim::Slab { inv: Mat4::from_translation(-0.5 * (lo + hi)), half: 0.5 * (hi - lo), round };
    let cut = |m: Material| Material { flags: m.flags | flags::CUT, ..m };
    // Housing bolted to the barrel.
    let (ox, oz) = (hx + 0.006, hz + 0.011);
    let mut body = Solid { blend: 0.002, ..Default::default() };
    body.add = vec![slab(Vec3::new(-ox, 0.0, -oz), Vec3::new(ox, DEPTH, oz), 0.006), slab(Vec3::new(-ox - 0.004, DEPTH - 0.006, -oz - 0.004), Vec3::new(ox + 0.004, DEPTH, oz + 0.004), 0.002)];
    body.cut = vec![slab(Vec3::new(-hx - 0.001, 0.003, -oz + 0.003), Vec3::new(hx + 0.001, DEPTH + 0.01, oz - 0.003), 0.004), slab(Vec3::new(-0.6 * hx, -0.01, -0.8 * hz), Vec3::new(0.6 * hx, 0.01, 0.8 * hz), 0.006)];
    let mut list = vec![Part { mesh: body.mesh(0.0009, &[]), material: cut(materials::CAST_ALUMINIUM), segment: None }];
    // Cage: the two sides of each window and the bar across the apex.
    let apex = ROOT + length * WEDGE.cos();
    let mut cage = Solid::default();
    for side in [-1.0f32, 1.0] {
        let turn = Mat4::from_translation(Vec3::new(0.0, ROOT, side * hz)) * Mat4::from_rotation_x(-side * WEDGE);
        let bar = |x: f32, half: Vec3, y: f32| Prim::Slab { inv: (turn * Mat4::from_translation(Vec3::new(x, y, -side * 0.001))).inverse(), half, round: 0.0005 };
        for i in 0..=per_face {
            cage.add.push(bar(-hx + 0.5 * GAP + i as f32 * (width + GAP), Vec3::new(0.0022, 0.5 * length, 0.0012), 0.5 * length));
        }
        cage.add.push(bar(0.0, Vec3::new(hx, 0.003, 0.0016), 0.002));
    }
    cage.add.push(slab(Vec3::new(-hx, apex - 0.003, -0.003), Vec3::new(hx, apex + 0.002, 0.003), 0.001));
    list.push(Part { mesh: cage.mesh(0.0006, &[]), material: cut(materials::BLACK), segment: None });
    // Petals, in carbon fibre, with a stop plate over each and two screws.
    let piece = slab(Vec3::new(-0.5 * width, -0.5 * length / PIECES as f32 - 0.0002, -0.0004), Vec3::new(0.5 * width, 0.5 * length / PIECES as f32 + 0.0002, 0.0004), 0.0002);
    let piece = Solid { add: vec![piece], ..Default::default() }.mesh(0.00035, &[]);
    let carbon = Material::dielectric([0.035, 0.035, 0.04], 0.3);
    for k in 0..g.petals {
        let side = if k < per_face { 1.0 } else { -1.0 };
        let across = -hx + GAP + (k % per_face) as f32 * (width + GAP) + 0.5 * width;
        for i in 0..PIECES {
            list.push(Part { mesh: piece.clone(), material: cut(carbon), segment: Some(Segment { side, across, piece: i, length }) });
        }
        // Stop plate: curved like a petal at its full lift, a little beyond.
        let seg = |i: usize| Segment { side, across, piece: i, length };
        let mut stop = Mesh::default();
        for i in 0..PIECES {
            let lifted = Mat4::from_translation(Vec3::new(0.0, 0.0, side * 0.0012)) * seg(i).pose(0.3 * length);
            stop.append(&piece.transformed(lifted * Mat4::from_scale(Vec3::new(0.45, 1.0, 1.4))));
        }
        list.push(Part { mesh: stop, material: cut(materials::STEEL), segment: None });
        for x in [-0.22, 0.22f32] {
            let head = Mat4::from_translation(Vec3::new(across + x * width, ROOT + 0.002, side * (hz + 0.0022))) * Mat4::from_scale(Vec3::splat(0.0026));
            list.push(Part { mesh: Mesh::cylinder(10).transformed(head), material: materials::ZINC, segment: None });
        }
    }
    list
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn petals_bend_from_their_clamp_and_stay_in_the_housing() {
        let g = ReedGeom { petals: 6, width: 0.023, length: 0.038 };
        let list = parts(&g);
        assert_eq!(list.iter().filter(|p| p.segment.is_some()).count(), 6 * PIECES);
        assert!(list.iter().all(|p| !p.mesh.indices.is_empty() && p.mesh.positions.iter().all(|v| v.is_finite())));
        let at = |piece, tip| Segment { side: 1.0, across: 0.0, piece, length: 0.038 }.pose(tip).transform_point3(Vec3::ZERO);
        let moved = |piece| at(piece, 0.008).distance(at(piece, 0.0));
        assert!(moved(0) < 0.001 && moved(PIECES - 1) > 0.005, "{} {}", moved(0), moved(PIECES - 1));
        // Outwards, and no further than the stop plate.
        assert!(at(PIECES - 1, 0.008).z > at(PIECES - 1, 0.0).z);
        assert_eq!(at(PIECES - 1, 1.0), at(PIECES - 1, 0.3 * 0.038));
    }
}
