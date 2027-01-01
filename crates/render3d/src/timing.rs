//! Timing drive of a four-stroke engine: a toothed belt from the crankshaft to the camshafts, with its sprockets,
//! idlers and tensioner.
//!
//! The simulation knows the camshafts and their half speed; everything else is illustrative **[S]**, with the
//! proportions of a curved-tooth automotive belt of 8 mm pitch. The path is worked out in the plane across the
//! crankshaft, seen from the front of the engine: (y, z) of the world, x towards the eye. The crankshaft turns
//! clockwise there, and the belt with it.

use crate::engine_parts::{Cam, HeadPlan};
use crate::scene::{Dims, bank_frame};
use glam::{Vec2, Vec3};
use std::f32::consts::{PI, TAU};

/// Pitch line to the root of the belt teeth, over the pitch.
pub const LAND: f32 = 0.0858;
/// Height of a belt tooth over the pitch.
pub const TOOTH: f32 = 0.42;
/// Pitch line to the back of the belt over the pitch.
pub const BACK: f32 = 0.19;
/// Least number of teeth that a sprocket must hold.
pub const HELD: f32 = 6.0;
/// Least and largest numbers of teeth of the crankshaft sprocket.
const CRANK_TEETH: [usize; 2] = [14, 22];
/// Tooth pitch of a full-size engine, m.
const PITCH: f32 = 0.008;

/// Cost of [`Drive::route`] under which no sprocket lacks teeth and nothing is too close.
const SOUND: f32 = 10.0;

/// What a wheel is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Role {
    /// Sprocket of the crankshaft.
    Crank,
    /// Sprocket of camshaft `cam` of `HeadPlan::cams` on `bank`.
    Cam {
        /// Bank of the head.
        bank: usize,
        /// Index in `HeadPlan::cams`.
        cam: usize,
    },
    /// Smooth fixed roller on the back of the belt.
    Idler,
    /// Smooth roller of the tensioner, on the slack side.
    Tensioner,
}

/// A wheel on the way of a belt.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Wheel {
    /// What it is.
    pub role: Role,
    /// Centre.
    pub c: Vec2,
    /// Radius of the pitch line of the belt around it.
    pub r: f32,
    /// Teeth (0: a smooth roller).
    pub teeth: usize,
}

impl Wheel {
    /// −1 for a wheel inside the loop, which turns clockwise, 1 for one on the back of the belt.
    pub fn way(&self) -> f32 {
        if self.teeth > 0 { -1.0 } else { 1.0 }
    }
    /// Outer radius with the belt on it.
    fn reach(&self, pitch: f32) -> f32 {
        self.r + if self.teeth > 0 { BACK } else { LAND + TOOTH } * pitch
    }
}

/// Arc of the belt on a wheel, then the straight part to the next one.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Leg {
    /// Path length where the arc starts, and length of the arc.
    from: f32,
    arc: f32,
    /// Polar angle of the first contact, seen from the wheel.
    angle: f32,
    /// Start, direction and length of the straight part.
    start: Vec2,
    dir: Vec2,
    len: f32,
}

/// A belt around its wheels, run clockwise.
#[derive(Debug, Clone, PartialEq)]
pub struct Belt {
    /// Wheels in the order of the way of the belt.
    pub wheels: Vec<Wheel>,
    legs: Vec<Leg>,
    /// Length of the pitch line, m.
    pub length: f32,
    /// Tooth pitch, m.
    pub pitch: f32,
}

impl Belt {
    /// The taut belt around `wheels`; `None` when two of them overlap or a wheel would not be touched.
    pub(crate) fn new(wheels: Vec<Wheel>, pitch: f32) -> Option<Belt> {
        let n = wheels.len();
        let mut spans = Vec::with_capacity(n);
        for i in 0..n {
            let (a, b) = (wheels[i], wheels[(i + 1) % n]);
            let (d, k) = (b.c - a.c, b.way() * b.r - a.way() * a.r);
            let l2 = d.length_squared() - k * k;
            if l2 <= 1e-9 {
                return None;
            }
            // d = l·t + k·perp(t).
            let l = l2.sqrt();
            let t = (Vec2::new(l, -k).rotate(d) / d.length_squared()).normalize();
            spans.push((a.c - t.perp() * a.way() * a.r, t, l));
        }
        let (mut legs, mut at) = (Vec::with_capacity(n), 0.0);
        for (i, w) in wheels.iter().enumerate() {
            let (before, (start, dir, len)) = (spans[(i + n - 1) % n].1, spans[i]);
            let turn = (w.way() * before.angle_to(dir)).rem_euclid(TAU);
            if turn > 1.6 * PI {
                return None;
            }
            let arc = turn * w.r;
            legs.push(Leg { from: at, arc, angle: (before.perp() * -w.way()).to_angle(), start, dir, len });
            at += arc + len;
        }
        Some(Belt { wheels, legs, length: at, pitch })
    }

    /// Number of teeth.
    pub fn teeth(&self) -> usize {
        (self.length / self.pitch).round() as usize
    }

    /// Place on the pitch line at path length `s`, and the way the belt runs there.
    pub fn at(&self, s: f32) -> (Vec2, Vec2) {
        let s = s.rem_euclid(self.length);
        let i = self.legs.partition_point(|l| l.from <= s).max(1) - 1;
        let (l, w, u) = (self.legs[i], self.wheels[i], s - self.legs[i].from);
        if u < l.arc {
            let out = Vec2::from_angle(l.angle + w.way() * u / w.r);
            (w.c + out * w.r, out.perp() * w.way())
        } else {
            (l.start + l.dir * (u - l.arc), l.dir)
        }
    }

    /// Curvature at `s`: 0 on a straight part.
    pub fn bend(&self, s: f32) -> f32 {
        let s = s.rem_euclid(self.length);
        let i = self.legs.partition_point(|l| l.from <= s).max(1) - 1;
        if s - self.legs[i].from < self.legs[i].arc { 1.0 / self.wheels[i].r } else { 0.0 }
    }

    /// Ends of the straight part after wheel `i`.
    pub fn span(&self, i: usize) -> (Vec2, Vec2) {
        let l = &self.legs[i];
        (l.start, l.start + l.dir * l.len)
    }

    /// Path length where wheel `i` is first touched, and length of the arc on it.
    pub fn arc(&self, i: usize) -> (f32, f32) {
        (self.legs[i].from, self.legs[i].arc)
    }

    /// Angle of the belt around wheel `i`, rad.
    pub fn wrap(&self, i: usize) -> f32 {
        self.legs[i].arc / self.wheels[i].r
    }

    /// Teeth held by sprocket `i`.
    pub fn held(&self, i: usize) -> f32 {
        self.wrap(i) / TAU * self.wheels[i].teeth as f32
    }

    /// Angle of a gap of sprocket `i` when the belt is at its origin.
    pub fn phase(&self, i: usize) -> f32 {
        self.legs[i].angle + self.legs[i].from / self.wheels[i].r
    }

    /// Path length of the tooth on sprocket `i` nearest to the direction `u` from its centre, among those it holds
    /// whole, when the belt is at its origin.
    pub fn tooth_towards(&self, i: usize, u: Vec2) -> f32 {
        let l = self.legs[i];
        let (a, b) = ((l.from / self.pitch).ceil() as i32, ((l.from + l.arc) / self.pitch).floor() as i32);
        let near = |k: i32| Vec2::from_angle(l.angle - (k as f32 * self.pitch - l.from) / self.wheels[i].r).dot(u);
        (a..=b.max(a)).max_by(|&j, &k| near(j).total_cmp(&near(k))).unwrap_or(a) as f32 * self.pitch
    }

    /// Least space between the belt and the wheels it does not touch, between its straight parts, and between wheels.
    pub fn room(&self) -> f32 {
        let n = self.wheels.len();
        let (back, front) = (BACK * self.pitch, (LAND + TOOTH) * self.pitch);
        let mut least = f32::MAX;
        for i in 0..n {
            let l = self.legs[i];
            for (j, w) in self.wheels.iter().enumerate() {
                if j != i && j != (i + 1) % n {
                    let t = (w.c - l.start).dot(l.dir).clamp(0.0, l.len);
                    least = least.min(w.c.distance(l.start + l.dir * t) - w.reach(self.pitch) - back.max(front));
                }
                if j > i {
                    // Bare where they face one another inside the loop.
                    let bare = |w: &Wheel| if w.teeth > 0 { w.r - LAND * self.pitch } else { w.reach(self.pitch) };
                    least = least.min(w.c.distance(self.wheels[i].c) - bare(w) - bare(&self.wheels[i]));
                }
            }
            for (j, o) in self.legs.iter().enumerate().skip(i + 2) {
                if (j + 1) % n != i {
                    least = least.min(between((l.start, l.start + l.dir * l.len), (o.start, o.start + o.dir * o.len)) - 2.0 * front);
                }
            }
        }
        least
    }
}

/// Distance between two segments of a plane (0: they cross).
fn between(a: (Vec2, Vec2), b: (Vec2, Vec2)) -> f32 {
    let side = |s: (Vec2, Vec2), p: Vec2| (s.1 - s.0).perp_dot(p - s.0);
    if side(a, b.0) * side(a, b.1) < 0.0 && side(b, a.0) * side(b, a.1) < 0.0 {
        return 0.0;
    }
    let to = |s: (Vec2, Vec2), p: Vec2| { let e = s.1 - s.0; p.distance(s.0 + e * ((p - s.0).dot(e) / e.length_squared().max(1e-12)).clamp(0.0, 1.0)) };
    to(a, b.0).min(to(a, b.1)).min(to(b, a.0)).min(to(b, a.1))
}

/// Small belt that drives the second camshaft of a head from the first, when they stand too close for two sprockets.
#[derive(Debug, Clone, PartialEq)]
pub struct Link {
    /// Bank of the head.
    pub bank: usize,
    /// The belt around its two sprockets.
    pub belt: Belt,
}

/// The timing drive.
#[derive(Debug, Clone, PartialEq)]
pub struct Drive {
    /// Main belt; its first wheel is that of the crankshaft.
    pub belt: Belt,
    /// Belts between the camshafts of each head.
    pub links: Vec<Link>,
    /// Scale of the parts: the bore over 86 mm.
    pub k: f32,
}

/// Places of the camshafts `cam` in the plane of the drive, bank by bank.
pub(crate) fn shaft(d: &Dims, bank: usize, cam: &Cam) -> Vec2 {
    let side = if d.tilt[bank] > 1e-6 { -1.0 } else { 1.0 };
    let p = bank_frame(d.tilt[bank], 0.0).transform_point3(Vec3::new(d.e + side * (cam.x - d.e), 0.0, cam.z));
    Vec2::new(p.y, p.z)
}

/// Pitch radius of a sprocket.
pub(crate) fn pitch_radius(teeth: usize, pitch: f32) -> f32 {
    teeth as f32 * pitch / TAU
}

impl Drive {
    /// The drive of an engine; `None` without camshafts.
    pub fn new(d: &Dims, plan: &HeadPlan) -> Option<Drive> {
        if plan.cams.is_empty() {
            return None;
        }
        let k = (d.b / 0.086).clamp(0.35, 1.6);
        let pitch = PITCH * (d.b / 0.070).min(1.0);
        // Shafts in the way of the belt: clockwise, from the left bank to the right one, left to right on each.
        let mut banks: Vec<usize> = (0..d.tilt.len()).collect();
        banks.sort_by(|&a, &b| d.tilt[b].total_cmp(&d.tilt[a]));
        let mut heads: Vec<Vec<(Role, Vec2)>> = banks.iter().map(|&bank| plan.cams.iter().enumerate().map(|(cam, c)| (Role::Cam { bank, cam }, shaft(d, bank, c))).collect()).collect();
        for (h, &bank) in heads.iter_mut().zip(&banks) {
            let across = Vec2::from_angle(d.tilt[bank]);
            h.sort_by(|a, b| a.1.dot(across).total_cmp(&b.1.dot(across)));
        }
        let near = |l: &[(Role, Vec2)]| l.iter().enumerate().flat_map(|(i, a)| l[..i].iter().map(move |b| a.1.distance(b.1))).fold(f32::MAX, f32::min);
        // Two sprockets side by side keep 1.5 mm between their teeth.
        let largest = |gap: f32, pitch: f32| ((((gap - 0.0015 * k) / 2.0 + LAND * pitch) * TAU / pitch / 2.0) as usize).min(CRANK_TEETH[1]);
        let mut links = Vec::new();
        if largest(heads.iter().map(|h| near(h)).fold(f32::MAX, f32::min), pitch) < CRANK_TEETH[0] {
            for h in heads.iter_mut().filter(|h| h.len() > 1) {
                let small = 0.6 * pitch;
                let teeth = (2 * largest(near(h), small)).max(10);
                // The shafts are not a whole number of teeth apart: the pitch takes up the difference.
                let r = pitch_radius(teeth, small);
                let whole = (2.0 * near(h) / small).round().max(1.0);
                let fit = (2.0 * near(h) / whole).min(small * 1.04);
                let wheels = h.iter().map(|&(role, c)| Wheel { role, c, r: r * fit / small, teeth }).collect();
                let Role::Cam { bank, .. } = h[0].0 else { continue };
                links.extend(Belt::new(wheels, fit).map(|belt| Link { bank, belt }));
                // The intake camshaft carries the large sprocket.
                h.retain(|(role, _)| matches!(role, Role::Cam { cam, .. } if !plan.cams[*cam].exhaust));
            }
        }
        let gap = near(&heads.concat());
        // Banks that nearly touch are left smaller teeth.
        let pitch = pitch.min((gap - 0.0015 * k) / (2.0 * (CRANK_TEETH[0] as f32 / PI - LAND)));
        let teeth = largest(gap, pitch).min((0.30 * d.b * TAU / pitch) as usize).max(CRANK_TEETH[0]);
        // Rollers as large as the room around the crankshaft lets them be.
        let found = [0.32, 0.27, 0.22, 0.18].into_iter().filter_map(|f| Self::route(&heads, teeth, pitch, f * d.b.min(0.110), k));
        let mut best: Option<(f32, Belt)> = None;
        for (cost, belt) in found {
            if best.as_ref().is_none_or(|b| cost < b.0) {
                best = Some((cost, belt));
            }
            if best.as_ref().is_some_and(|b| b.0 < SOUND) {
                break;
            }
        }
        best.map(|(_, belt)| Drive { belt, links, k })
    }

    /// Looks for the places of the rollers of radius `roller`, then sets the tensioner for a whole number of teeth.
    fn route(heads: &[Vec<(Role, Vec2)>], teeth: usize, pitch: f32, roller: f32, k: f32) -> Option<(f32, Belt)> {
        let crank = Wheel { role: Role::Crank, c: Vec2::ZERO, r: pitch_radius(teeth, pitch), teeth };
        let back = roller + BACK * pitch;
        let smooth = |role, c| Wheel { role, c, r: back, teeth: 0 };
        let cams = |h: &[(Role, Vec2)]| h.iter().map(|&(role, c)| Wheel { role, c, r: 2.0 * crank.r, teeth: 2 * teeth }).collect::<Vec<_>>();
        let build = |t: Vec2, i: Vec2, valley: Option<Vec2>| {
            let mut w = vec![crank, smooth(Role::Tensioner, t)];
            for (n, h) in heads.iter().enumerate() {
                if let Some(v) = valley.filter(|_| n == 1) {
                    w.push(smooth(Role::Idler, v));
                }
                w.extend(cams(h));
            }
            // The tensioner is enough for an engine in line.
            if heads.len() > 1 {
                w.push(smooth(Role::Idler, i));
            }
            Belt::new(w, pitch)
        };
        let top = heads.iter().flatten().map(|c| c.1.y).fold(f32::MIN, f32::max);
        let far = heads.iter().flatten().map(|c| c.1.length()).fold(0.0, f32::max);
        // Lack of the teeth held, lack of room, then what makes a good-looking drive.
        let cost = |b: &Belt| {
            let short = (0..b.wheels.len()).filter(|&i| b.wheels[i].teeth > 0).map(|i| (HELD + 0.3 - b.held(i)).max(0.0)).sum::<f32>();
            let tight = ((0.004 * k - b.room()) / k * 1000.0).max(0.0);
            let bent: f32 = (0..b.wheels.len()).filter(|&i| b.wheels[i].teeth == 0).map(|i| (b.wrap(i) - 0.75).powi(2) + 20.0 * (0.25 - b.wrap(i)).max(0.0)).sum();
            100.0 * (short + tight) + bent + 0.4 * (b.wrap(0) - 3.4).powi(2) + 0.5 * b.length / far
        };
        let mut best: Option<(f32, Belt)> = None;
        let mut keep = |b: Option<Belt>| {
            if let Some(b) = b {
                let c = cost(&b);
                if best.as_ref().is_none_or(|x| c < x.0) {
                    best = Some((c, b));
                }
            }
        };
        let valleys: Vec<Option<Vec2>> = std::iter::once(None).chain((0..24).filter(|_| heads.len() > 1).map(|n| Some(Vec2::new(0.0, crank.r + back + (top + back) * n as f32 / 23.0)))).collect();
        for step in 0..14 {
            let dist = crank.r + back + (0.006 + 0.014 * step as f32) * k;
            for turn in 0..24 {
                // From 40° below the horizontal to nearly upright.
                let u = Vec2::from_angle((-40.0 + 5.0 * turn as f32).to_radians()) * dist;
                for &v in &valleys {
                    keep(build(Vec2::new(-u.x, u.y), u, v));
                }
            }
        }
        let (_, start) = best?;
        // Pushed in, the tensioner lengthens the way of the belt.
        let n = start.wheels.iter().position(|w| w.role == Role::Tensioner)?;
        let middle = start.legs[n].angle + 0.5 * start.wrap(n);
        let push = |x: f32| {
            let mut w = start.wheels.clone();
            w[n].c += Vec2::from_angle(middle) * x;
            Belt::new(w, pitch)
        };
        let length = |x: f32| push(x).map(|b| b.length);
        let mut found: Option<(f32, Belt)> = None;
        for whole in [(start.length / pitch).floor(), (start.length / pitch).ceil()] {
            let goal = whole * pitch;
            let (mut lo, mut hi) = (-0.022 * k, 0.022 * k);
            // The ends may be out of reach of the belt.
            while lo < 0.0 && length(lo).is_none() { lo += 0.001 * k }
            while hi > 0.0 && length(hi).is_none() { hi -= 0.001 * k }
            if length(lo)? > goal || length(hi)? < goal {
                continue;
            }
            for _ in 0..40 {
                let x = 0.5 * (lo + hi);
                if length(x)? < goal { lo = x } else { hi = x }
            }
            if let Some(b) = push(0.5 * (lo + hi)) {
                let c = cost(&b);
                if found.as_ref().is_none_or(|f| c < f.0) {
                    found = Some((c, b));
                }
            }
        }
        found
    }

    /// Straight parts of the main belt.
    pub fn spans(&self) -> impl Iterator<Item = (Vec2, Vec2)> + '_ {
        self.belt.legs.iter().map(|l| (l.start, l.start + l.dir * l.len))
    }

    /// Direction in which the tensioner pushes the belt.
    pub fn push(&self) -> Option<(Wheel, Vec2)> {
        let i = self.belt.wheels.iter().position(|w| w.role == Role::Tensioner)?;
        Some((self.belt.wheels[i], Vec2::from_angle(self.belt.legs[i].angle + 0.5 * self.belt.wrap(i))))
    }

    /// Every belt of the drive.
    pub fn belts(&self) -> impl Iterator<Item = &Belt> {
        std::iter::once(&self.belt).chain(self.links.iter().map(|l| &l.belt))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim_core::engine::config::ValveDrive;
    use sim_core::engine::{Engine, EngineConfig};

    /// Every four-stroke engine delivered or measured, with both drives of its valves; worked out once for all the tests.
    fn drives() -> &'static [(String, Drive)] {
        static ALL: std::sync::OnceLock<Vec<(String, Drive)>> = std::sync::OnceLock::new();
        ALL.get_or_init(|| {
            let root = format!("{}/../..", env!("CARGO_MANIFEST_DIR"));
            let list = |d: &str| std::fs::read_dir(format!("{root}/{d}")).unwrap().map(|f| f.unwrap().path()).collect::<Vec<_>>();
            let files: Vec<_> = list("presets").into_iter().chain(list("validation").into_iter().map(|p| p.join("engine.toml")).filter(|p| p.exists())).collect();
            let next = std::sync::atomic::AtomicUsize::new(0);
            let work = || {
                let mut v = Vec::new();
                while let Some(f) = files.get(next.fetch_add(1, std::sync::atomic::Ordering::Relaxed)) {
                    let config = EngineConfig::load(f).unwrap();
                    let mut g = Engine::new(config, 300.0).unwrap().geometry();
                    for drive in [ValveDrive::Finger, ValveDrive::Bucket] {
                        g.valve_drive = drive;
                        let mut d = Dims::new(&g);
                        let plan = crate::engine_parts::fit_head(&g, &mut d);
                        assert_eq!(plan.cams.is_empty(), g.valves.is_empty());
                        if !plan.cams.is_empty() {
                            let name = format!("{} {drive:?}", f.strip_prefix(&root).unwrap().display());
                            let found = Drive::new(&d, &plan).unwrap_or_else(|| panic!("{name}: no way for the belt"));
                            v.push((name, found));
                        }
                    }
                }
                v
            };
            let v: Vec<_> = std::thread::scope(|s| (0..4).map(|_| s.spawn(work)).collect::<Vec<_>>().into_iter().flat_map(|t| t.join().unwrap()).collect());
            assert!(v.len() > 30);
            v
        })
    }

    #[test]
    fn every_engine_has_a_sound_drive() {
        let mut bad = String::new();
        for (name, d) in drives() {
            let b = &d.belt;
            for b in d.belts() {
                let off = (b.length / b.pitch - b.teeth() as f32).abs();
                if off > 2e-3 { bad += &format!("{name}: {off} of a tooth left\n") }
                if b.room() < 0.001 * d.k { bad += &format!("{name}: room {:.2} mm\n", b.room() * 1e3) }
                for (i, w) in b.wheels.iter().enumerate() {
                    if w.teeth > 0 && b.held(i) < HELD { bad += &format!("{name}: {:?} holds {:.1} teeth\n", w.role, b.held(i)) }
                    if w.teeth == 0 && b.wrap(i) < 0.15 { bad += &format!("{name}: {:?} hardly touched\n", w.role) }
                }
            }
            assert_eq!(b.wheels.iter().filter(|w| w.role == Role::Tensioner).count(), 1);
            assert!(name.contains("v") && !name.contains("inline") || name.contains("flat") || b.wheels.iter().all(|w| w.role != Role::Idler), "{name}");
            // Half speed, and all the camshafts driven once.
            let cams: Vec<_> = b.wheels.iter().filter(|w| matches!(w.role, Role::Cam { .. })).collect();
            assert!(cams.iter().all(|w| w.teeth == 2 * b.wheels[0].teeth));
            assert!(d.links.iter().all(|l| l.belt.wheels[0].teeth == l.belt.wheels[1].teeth));
        }
        assert!(bad.is_empty(), "{bad}");
    }

    /// The way of the belt is closed and smooth, and the teeth fall in the gaps of every sprocket at any angle.
    #[test]
    fn teeth_mesh_with_every_sprocket() {
        for (name, d) in drives() {
            for b in d.belts() {
                let n = 4000;
                for i in 0..n {
                    let (s, h) = (b.length * i as f32 / n as f32, b.length / n as f32);
                    let ((p, t), (q, _)) = (b.at(s), b.at(s + h));
                    assert!((p.distance(q) - h).abs() < 0.02 * h && (q - p).normalize().dot(t) > 0.99, "{name}: broken at {s}");
                }
                for turn in [0.0f32, 0.37, 2.0, 12.0] {
                    let run = turn * TAU * b.wheels[0].r;
                    for (i, w) in b.wheels.iter().enumerate().filter(|(_, w)| w.teeth > 0) {
                        let l = b.legs[i];
                        let first = ((l.from - run) / b.pitch).ceil() * b.pitch + run;
                        let tooth = (b.at(first).0 - w.c).to_angle();
                        let gaps = (tooth - (b.phase(i) - run / w.r)) / TAU * w.teeth as f32;
                        assert!((gaps - gaps.round()).abs() < 0.02, "{name}: {:?} off by {} of a tooth", w.role, gaps - gaps.round());
                    }
                }
            }
        }
    }
}
