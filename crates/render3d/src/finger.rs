//! Roller finger follower on a hydraulic lash adjuster: the drive of the valves of current engines with overhead
//! camshafts. A finger rests on the ball of a fixed adjuster, the cam presses a roller in its middle and its other end
//! pushes the stem. The adjuster takes up the clearance, the roller spares friction.
//!
//! The simulation knows the lift of the valve only. The finger is solved from it exactly, and the cam follows from the
//! finger, so the valve moves as simulated. The proportions are illustrative **[S]**.

use crate::engine_parts::{FIT, bevelled};
use crate::mesh::Mesh;
use crate::parts::pose;
use crate::sdf::{Prim, Solid};
use glam::{Mat4, Quat, Vec2, Vec3, Vec4};
use std::f32::consts::PI;

/// Finger of a valve. Origin at the tip of the closed valve, x towards the adjuster, y along the valve.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Finger {
    /// Diameter of the valve head, m: the scale of everything.
    dh: f32,
    /// Centre of the ball of the adjuster.
    pub pivot: Vec2,
    /// Centre of the roller, valve closed.
    pub roller: Vec2,
    /// Radius of the roller, m.
    pub r: f32,
    /// Radius of the pad on the stem, m.
    pad: f32,
    /// Width of the cam lobe, m.
    w: f32,
}

/// Radius of the ball of the adjuster, of the body of the adjuster and of its boss, over the valve head diameter.
const BALL: f32 = 0.11;
const BODY: f32 = 0.165;
const BOSS: f32 = 0.235;
/// Top of the body of the adjuster, its length, and the top of its boss under the ball, over the same diameter.
const SHOULDER: f32 = 0.10;
const LENGTH: f32 = 0.62;
const LEDGE: f32 = 0.20;

impl Finger {
    /// Finger of a valve of head diameter `dh` under a lobe of width `w`.
    pub fn new(dh: f32, w: f32) -> Finger {
        Finger { dh, pivot: Vec2::new(0.95, 0.04) * dh, roller: Vec2::new(0.475, 0.17) * dh, r: 0.19 * dh, pad: 0.22 * dh, w }
    }

    /// Turn of the finger about its ball for a lift of the valve, rad: the bottom of the round pad stays on the stem.
    pub fn swing(&self, lift: f32) -> f32 {
        let arm = Vec2::new(0.0, self.pad) - self.pivot;
        let at = |h: f32| PI - (h / arm.length()).clamp(-1.0, 1.0).asin();
        at(arm.y - lift) - at(arm.y)
    }

    /// Centre of the roller for a lift of the valve.
    pub fn roller_at(&self, lift: f32) -> Vec2 {
        self.pivot + Vec2::from_angle(self.swing(lift)).rotate(self.roller - self.pivot)
    }

    /// Pose of the finger in its frame (x towards the adjuster, z along the valve).
    pub fn pose(&self, lift: f32) -> Mat4 {
        let p = Vec3::new(self.pivot.x, 0.0, self.pivot.y);
        Mat4::from_translation(p) * Mat4::from_rotation_y(-self.swing(lift)) * Mat4::from_translation(-p)
    }

    /// Half width of the room between the cheeks, and thickness of a cheek.
    fn cheeks(&self) -> (f32, f32) {
        (0.5 * self.w + 0.0006, (0.065 * self.dh).min(0.0024))
    }

    /// The finger, valve closed (x towards the adjuster, z along the valve): its pressed body, then what is ground: the roller, its
    /// axle and the pad.
    pub fn mesh(&self) -> (Mesh, Mesh) {
        let k = self.dh;
        let (room, t) = self.cheeks();
        let half = room + t;
        let (pivot, roller) = (Vec3::new(self.pivot.x, 0.0, self.pivot.y), Vec3::new(self.roller.x, 0.0, self.roller.y));
        let slab = |a: Vec3, b: Vec3, y: [f32; 2], h: f32, round: f32| {
            let f = Mat4::from_rotation_translation(Quat::from_rotation_arc(Vec3::X, (b - a).normalize_or(Vec3::X)), (a + b) * 0.5 + Vec3::Y * 0.5 * (y[0] + y[1]));
            Prim::Slab { inv: f.inverse(), half: Vec3::new(0.5 * a.distance(b), 0.5 * (y[1] - y[0]), h), round }
        };
        let mut s = Solid { blend: 0.07 * k, ..Default::default() };
        let nose = Vec3::new(-0.05, 0.0, 0.115) * k;
        for y in [[-half, -room], [room, half]] {
            // Two arms that rise to the axle.
            s.add.push(slab(nose - Vec3::X * 0.08 * k, roller, y, 0.075 * k, 0.3 * t));
            s.add.push(slab(roller, pivot + Vec3::new(0.05, 0.0, 0.06) * k, y, 0.080 * k, 0.3 * t));
            s.add.push(Prim::Disc { a: roller + Vec3::Y * y[0], b: roller + Vec3::Y * y[1], r: 0.135 * k, round: 0.3 * t });
        }
        // The web over the stem and the cup over the ball.
        s.add.push(slab(Vec3::new(-0.13, 0.0, 0.105) * k, Vec3::new(0.15, 0.0, 0.115) * k, [-half, half], 0.075 * k, 0.035 * k));
        s.add.push(Prim::Round { a: pivot, b: pivot, ra: (BALL + 0.075) * k, rb: (BALL + 0.075) * k });
        s.add.push(slab(pivot + Vec3::new(-0.16, 0.0, 0.055) * k, pivot + Vec3::new(0.08, 0.0, 0.045) * k, [-half, half], 0.055 * k, 0.035 * k));
        let far = 2.0 * k;
        // Window of the roller, then the flat underside.
        s.cut.push(slab(roller - Vec3::X * (self.r + 0.03 * k), roller + Vec3::X * (self.r + 0.03 * k), [-room, room], far, 0.0));
        s.cut.push(slab(Vec3::new(-far, 0.0, 0.02 * k - far), Vec3::new(far, 0.0, 0.02 * k - far), [-far, far], far, 0.0));
        s.last.push(Prim::Round { a: pivot, b: pivot, ra: BALL * k + FIT, rb: BALL * k + FIT });
        // Oil hole over the ball.
        s.last.push(Prim::Cone { a: pivot, b: pivot + Vec3::Z * k, ra: 0.022 * k, rb: 0.022 * k });
        let body = s.mesh((0.016 * k).clamp(0.00025, 0.0008), &[]);
        let across = |p: &[(f32, f32)], round: f32| Mesh::lathe_soft(p, 64, round).transformed(pose(roller, Vec3::Y));
        let (ri, h) = (0.105 * k, 0.5 * self.w + 0.0002);
        let mut ground = across(&[(ri, -h), (self.r, -h), (self.r, h), (ri, h), (ri, -h)], 0.0005);
        let end = half + 0.0004;
        ground.append(&across(&[(0.0, -end), (0.075 * k, -end), (0.075 * k, end), (0.0, end)], 0.0003));
        // Pad: a slice of a cylinder, its flat side in the web.
        let a = 0.60f32;
        let arc: Vec<Vec2> = (0..=24).map(|i| Vec2::new(0.0, self.pad) + Vec2::from_angle(-0.5 * PI - a + 2.0 * a * i as f32 / 24.0) * self.pad).collect();
        // Outlines are in (z, x) here, extruded along y.
        let cyc = Mat4::from_cols(Vec4::Z, Vec4::X, Vec4::Y, Vec4::W);
        let mut outline: Vec<Vec2> = arc.iter().map(|p| Vec2::new(p.y, p.x)).collect();
        outline.reverse();
        ground.append(&bevelled(&outline, -0.8 * half, 0.8 * half, 0.0002).transformed(cyc));
        (body, ground)
    }

    /// The adjuster, in the frame of the finger: body with its oil groove, plunger and ball.
    pub fn adjuster(&self) -> Mesh {
        let k = self.dh;
        let (r, ball) = (BODY * k, BALL * k);
        let (top, low) = (-SHOULDER * k, -(SHOULDER + LENGTH) * k);
        let neck = 0.075 * k;
        let g = 0.018 * k;
        let mut m = Mesh::lathe_soft(&[(0.0, low), (r, low), (r, top - 0.36 * k), (r - g, top - 0.35 * k), (r - g, top - 0.26 * k), (r, top - 0.25 * k), (r, top), (0.095 * k, top), (0.095 * k, top - 0.02 * k), (neck, top - 0.02 * k), (0.0, top - 0.02 * k)], 64, 0.010 * k);
        // Neck, then the ball it widens into.
        let join = -(neck / ball).acos();
        let mut p = vec![(neck, top - 0.03 * k)];
        p.extend((0..=20).map(|i| join + (0.5 * PI - join) * i as f32 / 20.0).map(|a| (ball * a.cos(), ball * a.sin())));
        m.append(&Mesh::lathe_smooth(&p, 64));
        m.transformed(Mat4::from_translation(Vec3::new(self.pivot.x, 0.0, self.pivot.y)))
    }

    /// Radius of the cup over the ball, and half width of the finger.
    pub fn sizes(&self) -> (f32, f32) {
        let (room, t) = self.cheeks();
        ((BALL + 0.075) * self.dh, room + t)
    }

    /// Depth of the bore of the adjuster under the centre of the ball.
    pub fn depth(&self) -> f32 {
        (SHOULDER + LENGTH) * self.dh
    }

    /// Radius of the boss of the adjuster and that of its bore.
    pub fn boss(&self) -> [f32; 2] {
        [BOSS * self.dh, BODY * self.dh + FIT]
    }

    /// Heights in the frame of the finger: the top of the boss, and the oil groove of the adjuster.
    pub fn ledge(&self) -> [f32; 2] {
        [self.pivot.y - LEDGE * self.dh, self.pivot.y - (SHOULDER + 0.305) * self.dh]
    }

    /// Farthest point of the boss of the adjuster.
    pub fn reach(&self) -> f32 {
        self.pivot.x + BOSS * self.dh
    }

    /// What a head is given for the adjuster: its boss, then its bore. `frame`: that of the finger.
    pub fn housing(&self, frame: Mat4) -> [Prim; 2] {
        let k = self.dh;
        let at = |z: f32| frame.transform_point3(Vec3::new(self.pivot.x, 0.0, self.pivot.y + z * k));
        let (low, r) = (-(SHOULDER + LENGTH), BODY * k + FIT);
        [Prim::Cone { a: at(low - 0.07), b: at(-LEDGE), ra: BOSS * k, rb: BOSS * k }, Prim::Cone { a: at(low) - (at(0.0) - at(low)).normalize_or(Vec3::Z) * FIT, b: at(0.6), ra: r, rb: r }]
    }
}

/// Bucket tappet of a valve: an inverted cup over the spring that slides in the head and takes the side thrust of
/// the cam, its top slightly domed. Local frame: origin at the tip of the closed valve, z along the valve.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Bucket {
    /// Outer radius, m.
    pub r: f32,
    /// Radius of the dome, m.
    pub dome: f32,
    /// Height of the top of the dome above the tip, m.
    pub top: f32,
    /// Lower end of the skirt, below the tip (negative), m.
    pub low: f32,
}

impl Bucket {
    /// Bucket of a valve of head diameter `dh`, no wider than `room`, under a cam of base radius `base` that gives
    /// the lifts `curve` over one cycle.
    pub fn new(dh: f32, room: f32, base: f32, curve: &[f64]) -> Bucket {
        let r = (0.43 * dh).min(room);
        let dome = crown(base, curve).clamp(1.05 * r, 6.0 * dh);
        let sag = dome - (dome * dome - r * r).sqrt();
        Bucket { r, dome, top: sag + 0.07 * dh, low: -0.42 * dh }
    }

    /// Height of the domed top at the distance `x` from the axis.
    fn height(&self, x: f32) -> f32 {
        self.top - self.dome + (self.dome * self.dome - x * x).sqrt()
    }

    /// The cup.
    pub fn mesh(&self) -> Mesh {
        let Bucket { r, low, .. } = *self;
        let (wall, c) = (0.075 * r, 0.035 * r);
        let ri = r - wall;
        // Underside of the top, with the pad that bears on the stem.
        let (roof, pad) = (0.11 * r, 0.30 * r);
        let mut p = vec![(0.0, 0.0), (pad, 0.0), (pad + c, roof.min(self.height(ri) - 0.04 * r)), (ri, roof.min(self.height(ri) - 0.04 * r)), (ri, low + c), (ri + c, low), (r - c, low), (r, low + c), (r, self.height(r) - c)];
        p.extend((0..=16).map(|i| (r - c) * (1.0 - i as f32 / 16.0)).map(|x| (x, self.height(x))));
        Mesh::lathe_soft(&p, 96, 0.5 * c)
    }

    /// Outer radius of the guide of the bucket in the head, and its bore.
    pub fn housing(&self, frame: Mat4) -> [Prim; 2] {
        // The frame has its origin at the tip of the valve.
        let at = |z: f32| frame.transform_point3(Vec3::Z * z);
        let (boss, bore) = (1.16 * self.r, self.r + FIT);
        // The guide goes down to the seat of the spring, the bore far enough for the lifted skirt.
        [Prim::Cone { a: at(2.25 * self.low), b: at(0.35 * self.low), ra: boss, rb: boss }, Prim::Cone { a: at(2.2 * self.low), b: at(8.0 * self.r), ra: bore, rb: bore }]
    }
}

/// Largest radius of a domed tappet whose cam is nowhere hollow or folded: the curve of its centre, moved inwards by
/// that radius, must keep its sense everywhere, with a little to spare.
fn crown(base: f32, curve: &[f64]) -> f32 {
    let n = curve.len().max(3);
    let lift = |i: usize| curve.get(i % n).copied().unwrap_or(0.0).max(0.0) as f32;
    let fits = |dome: f32| {
        let at = |i: usize| Vec2::from_angle(std::f32::consts::TAU * i as f32 / n as f32) * (base + dome + lift(i));
        let on = |i: usize| at(i) - (at(i + 1) - at(i + n - 1)).perp().normalize_or_zero() * -(dome + 0.001);
        // The samples of the curve are a whole number of degrees apart: compared a few of them apart.
        let k = (n / 180).max(1);
        (0..n).all(|i| (on(i + k) - on(i)).dot(at(i + k) - at(i)) > 0.0)
    };
    let (mut lo, mut hi) = (0.0, 0.3);
    for _ in 0..24 {
        let m = 0.5 * (lo + hi);
        if fits(m) { lo = m } else { hi = m }
    }
    lo
}

/// Place of the finger of a valve in a head: `tip` of the closed valve of axis `axis`, `out`: +1 when the adjuster stands
/// towards +x. Columns: towards it, along the camshafts, up the valve.
pub fn frame(tip: Vec3, axis: Vec3, out: f32) -> Mat4 {
    let z = Vec3::new(axis.x, 0.0, axis.z).normalize_or(Vec3::Z);
    let x = Vec3::new(z.z, 0.0, -z.x) * out;
    Mat4::from_cols(x.extend(0.0), z.cross(x).extend(0.0), z.extend(0.0), tip.extend(1.0))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The pad stays on the stem at every lift, and slides less than the stem is wide.
    #[test]
    fn a_finger_follows_its_valve() {
        for (dh, lift) in [(0.018f32, 0.006f32), (0.033, 0.0095), (0.045, 0.014)] {
            let f = Finger::new(dh, 0.3 * dh);
            let (_, ground) = f.mesh();
            for k in 0..=20 {
                let h = lift * k as f32 / 20.0;
                let m = f.pose(h);
                let c = m.transform_point3(Vec3::new(0.0, 0.0, f.pad));
                assert!((c.z - f.pad + h).abs() < 1e-5, "{h}: {c}");
                assert!(c.x.abs() < 0.06 * dh, "{h}: slides {}", c.x);
                let low = ground.positions.iter().map(|&p| m.transform_point3(p)).filter(|p| p.x < 0.12 * dh).map(|p| p.z).fold(f32::MAX, f32::min);
                assert!((low + h).abs() < 5e-5, "{h}: {low}");
                let r = m.transform_point3(Vec3::new(f.roller.x, 0.0, f.roller.y));
                assert!(Vec2::new(r.x, r.z).distance(f.roller_at(h)) < 1e-6);
            }
        }
    }
}
