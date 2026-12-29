//! Camera shots (architecture §34.6): keyframes interpolated along centripetal Catmull-Rom
//! splines (P. J. Barry, R. N. Goldman, "A recursive evaluation algorithm for a class of
//! Catmull-Rom splines", SIGGRAPH 1988; centripetal parametrisation, C. Yuksel, S. Schaefer,
//! J. Keyser, "Parameterization and applications of Catmull-Rom curves", CAD 43(7), 2011: no cusp
//! or self-intersection inside a segment).

use crate::camera::Camera;
use glam::Vec3;
use serde::{Deserialize, Serialize};

/// One keyframe.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Key {
    /// Film time, s.
    pub t: f32,
    /// Camera at that time.
    pub camera: Camera,
    /// Throttle opening commanded to the engine at that time, 0..1.
    pub throttle: f32,
    /// Section plane at that time, when the shot moves it.
    #[serde(default)]
    pub cut: Option<CutKey>,
}

/// Place of the section plane in a keyframe.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct CutKey {
    /// Offset along the normal, m.
    pub offset: f32,
    /// Azimuth of a free plane, degrees.
    pub yaw_deg: f32,
    /// Elevation of a free plane, degrees.
    pub pitch_deg: f32,
}

/// Output format and quality of an offline render.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct RenderJob {
    /// Image width, px.
    pub width: u32,
    /// Image height, px.
    pub height: u32,
    /// Frames per second of the film.
    pub fps: u32,
    /// Simulated seconds per film second (1 real time, below 1 slow motion).
    pub speed: f32,
    /// Shutter angle, degrees (180° exposes half of each frame interval).
    pub shutter_deg: f32,
    /// Poses of the scene inside the shutter interval (motion blur), 1–16.
    pub motion_samples: u32,
    /// Samples per pixel (0: real-time raster view instead of the path tracer).
    pub spp: u32,
    /// Longest light path.
    pub bounces: u32,
    /// Output folder.
    pub folder: String,
}

impl Default for RenderJob {
    fn default() -> Self {
        RenderJob { width: 1280, height: 720, fps: 30, speed: 1.0, shutter_deg: 180.0, motion_samples: 8, spp: 128, bounces: 5, folder: String::new() }
    }
}

impl RenderJob {
    /// Number of frames for a film of `duration` seconds.
    pub fn frames(&self, duration: f32) -> usize {
        ((duration.max(0.0) * self.fps.max(1) as f32).round() as usize).max(1)
    }

    /// Shutter interval of a frame, in film seconds.
    pub fn exposure(&self) -> f32 {
        (self.shutter_deg.clamp(0.0, 360.0) / 360.0) / self.fps.max(1) as f32
    }

    /// Sound can only accompany a film at real-time speed: playing slowed sound would be
    /// pitch-shifting, which the project forbids.
    pub fn has_sound(&self) -> bool {
        (self.speed - 1.0).abs() < 1e-6
    }
}

/// A camera move.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Shot {
    /// Keyframes in time order.
    pub keys: Vec<Key>,
    /// Render settings.
    pub job: RenderJob,
    /// Share of the shot over which the camera gathers speed, and slows down at the end, 0 to 0.5.
    pub ease: f32,
    /// The ends follow the curve of the next keys (a circle stays one) instead of straightening.
    pub round_ends: bool,
}

/// Ready-made camera moves, from the current view.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Move {
    /// One turn around the target, at the same height.
    Orbit,
    /// Towards the target.
    PushIn,
    /// Sideways, the target moving along.
    Slide,
}

/// Easing of new shots.
pub const EASE: f32 = 0.25;

/// Centripetal Catmull-Rom point between `p1` and `p2` at `u` in [0, 1].
fn catmull_rom(p0: Vec3, p1: Vec3, p2: Vec3, p3: Vec3, u: f32) -> Vec3 {
    let knot = |a: Vec3, b: Vec3| a.distance(b).sqrt().max(1e-6);
    let t0 = 0.0;
    let t1 = t0 + knot(p0, p1);
    let t2 = t1 + knot(p1, p2);
    let t3 = t2 + knot(p2, p3);
    let t = t1 + (t2 - t1) * u;
    let lerp = |a: Vec3, b: Vec3, ta: f32, tb: f32| if (tb - ta).abs() < 1e-9 { a } else { a * ((tb - t) / (tb - ta)) + b * ((t - ta) / (tb - ta)) };
    let a1 = lerp(p0, p1, t0, t1);
    let a2 = lerp(p1, p2, t1, t2);
    let a3 = lerp(p2, p3, t2, t3);
    let b1 = lerp(a1, a2, t0, t2);
    let b2 = lerp(a2, a3, t1, t3);
    lerp(b1, b2, t1, t2)
}

impl CutKey {
    /// The plane of `cut`.
    pub fn of(cut: &crate::scene::SectionCut) -> CutKey {
        CutKey { offset: cut.offset, yaw_deg: cut.yaw_deg, pitch_deg: cut.pitch_deg }
    }

    /// Moves the plane of `cut` here.
    pub fn apply(&self, cut: &mut crate::scene::SectionCut) {
        (cut.offset, cut.yaw_deg, cut.pitch_deg) = (self.offset, self.yaw_deg, self.pitch_deg);
    }
}

impl Shot {
    /// Film length, s (time of the last key).
    pub fn duration(&self) -> f32 {
        self.keys.last().map(|k| k.t).unwrap_or(0.0)
    }

    /// Sorts the keys by time.
    pub fn sort(&mut self) {
        self.keys.sort_by(|a, b| a.t.total_cmp(&b.t));
    }

    /// Stretches or shortens the whole shot to `d` seconds.
    pub fn set_duration(&mut self, d: f32) {
        let now = self.duration();
        if now > 0.0 && d > 0.0 {
            for k in &mut self.keys {
                k.t *= d / now;
            }
        }
    }

    /// Replaces the keys by a ready-made move of `d` seconds from `start` (its camera, throttle and
    /// section plane).
    pub fn set_move(&mut self, m: Move, start: Key, d: f32) {
        let c = start.camera;
        let away = c.position - c.target;
        // Every 30° for the turn.
        let n = if m == Move::Orbit { 12 } else { 1 };
        let right = (-away).normalize_or(Vec3::X).cross(Vec3::Z).normalize_or(Vec3::Y);
        self.keys = (0..=n)
            .map(|i| {
                let u = i as f32 / n as f32;
                let mut cam = c;
                match m {
                    Move::Orbit => cam.position = c.target + glam::Quat::from_rotation_z(u * std::f32::consts::TAU) * away,
                    Move::PushIn => cam.position = c.target + away * (1.0 - 0.45 * u),
                    Move::Slide => {
                        let by = right * (away.length() * 0.6 * (u - 0.5));
                        (cam.position, cam.target) = (c.position + by, c.target + by);
                    }
                }
                Key { t: d.max(0.1) * u, camera: cam, ..start }
            })
            .collect();
        (self.ease, self.round_ends) = (EASE, m == Move::Orbit);
    }

    /// Film time at which the shot reaches the time `t` of its keys: the inverse of [`Shot::key_time`].
    pub fn film_time(&self, t: f32) -> f32 {
        let (Some(a), Some(b)) = (self.keys.first(), self.keys.last()) else { return t };
        let (e, d) = (self.ease.clamp(0.0, 0.5), b.t - a.t);
        if e <= 0.0 || d <= 0.0 || t <= a.t || t >= b.t {
            return t;
        }
        let y = (t - a.t) / d;
        let v = 1.0 / (1.0 - e);
        // Way covered at the end of the gentle start.
        let ramp = 0.5 * v * e;
        let x = if y < ramp {
            (2.0 * e * y / v).sqrt()
        } else if y > 1.0 - ramp {
            1.0 - (2.0 * e * (1.0 - y) / v).sqrt()
        } else {
            y / v + 0.5 * e
        };
        a.t + d * x
    }

    /// Time on the keys at film time `t`: the speed rises evenly over the first `ease` of the shot
    /// and falls likewise at its end.
    pub fn key_time(&self, t: f32) -> f32 {
        let (Some(a), Some(b)) = (self.keys.first(), self.keys.last()) else { return t };
        let (e, d) = (self.ease.clamp(0.0, 0.5), b.t - a.t);
        if e <= 0.0 || d <= 0.0 || t <= a.t || t >= b.t {
            return t;
        }
        let x = (t - a.t) / d;
        let v = 1.0 / (1.0 - e);
        let y = if x < e {
            0.5 * v * x * x / e
        } else if x > 1.0 - e {
            1.0 - 0.5 * v * (1.0 - x) * (1.0 - x) / e
        } else {
            v * (x - 0.5 * e)
        };
        a.t + d * y
    }

    /// Segment index and local parameter at film time `t`.
    fn locate(&self, t: f32) -> Option<(usize, f32)> {
        let t = self.key_time(t);
        let n = self.keys.len();
        if n == 0 {
            return None;
        }
        if n == 1 || t <= self.keys[0].t {
            return Some((0, 0.0));
        }
        if t >= self.keys[n - 1].t {
            return Some((n - 2, 1.0));
        }
        let i = self.keys.partition_point(|k| k.t <= t).clamp(1, n - 1) - 1;
        let (a, b) = (self.keys[i].t, self.keys[i + 1].t);
        Some((i, if b > a { (t - a) / (b - a) } else { 0.0 }))
    }

    /// Camera at film time `t`: position and target along the splines, lens settings
    /// interpolated linearly (focal length geometrically, so zooms look even).
    pub fn camera_at(&self, t: f32) -> Option<Camera> {
        let (i, u) = self.locate(t)?;
        let n = self.keys.len();
        if n == 1 {
            return Some(self.keys[0].camera);
        }
        let k = |j: isize| self.keys[j.clamp(0, n as isize - 1) as usize].camera;
        let (c0, c1, c2, c3) = (k(i as isize - 1), k(i as isize), k(i as isize + 1), k(i as isize + 2));
        // End tangents: reflect the neighbour so the curve does not stop abruptly.
        let ext = |a: Vec3, b: Vec3, c: Vec3| if a.distance(b) < 1e-9 { 2.0 * b - c } else { a };
        let mut before = (ext(c0.position, c1.position, c2.position), ext(c0.target, c1.target, c2.target));
        let mut after = (ext(c3.position, c2.position, c1.position), ext(c3.target, c2.target, c1.target));
        if self.round_ends && n > 2 {
            // A closed turn goes on with the keys of its other end; otherwise, the point that continues the
            // curve of the three nearest keys.
            let (first, last) = (k(0), k(n as isize - 1));
            let closed = first.position.distance(last.position) < 1e-4 && first.target.distance(last.target) < 1e-4;
            let wrap = |c: Camera| (c.position, c.target);
            let on = |a: Camera, b: Camera, c: Camera| (3.0 * (a.position - b.position) + c.position, 3.0 * (a.target - b.target) + c.target);
            if i == 0 {
                before = if closed { wrap(k(n as isize - 2)) } else { on(c1, c2, c3) };
            }
            if i + 2 == n {
                after = if closed { wrap(k(1)) } else { on(c2, c1, c0) };
            }
        }
        let pos = catmull_rom(before.0, c1.position, c2.position, after.0, u);
        let tgt = catmull_rom(before.1, c1.target, c2.target, after.1, u);
        let lin = |a: f32, b: f32| a + (b - a) * u;
        Some(Camera {
            position: pos,
            target: tgt,
            focal_mm: (c1.focal_mm.max(1.0).ln() * (1.0 - u) + c2.focal_mm.max(1.0).ln() * u).exp(),
            f_number: lin(c1.f_number, c2.f_number),
            focus: lin(c1.focus, c2.focus),
        })
    }

    /// Section plane at film time `t` (linear between keys that both have one).
    pub fn cut_at(&self, t: f32) -> Option<CutKey> {
        let (i, u) = self.locate(t)?;
        let a = self.keys[i].cut;
        let b = self.keys.get(i + 1).and_then(|k| k.cut);
        match (a, b) {
            (Some(a), Some(b)) => {
                let lin = |x: f32, y: f32| x + (y - x) * u;
                Some(CutKey { offset: lin(a.offset, b.offset), yaw_deg: lin(a.yaw_deg, b.yaw_deg), pitch_deg: lin(a.pitch_deg, b.pitch_deg) })
            }
            (a, b) => a.or(b),
        }
    }

    /// Throttle at film time `t` (linear between keys).
    pub fn throttle_at(&self, t: f32) -> Option<f32> {
        let (i, u) = self.locate(t)?;
        if self.keys.len() == 1 {
            return Some(self.keys[0].throttle);
        }
        let (a, b) = (self.keys[i].throttle, self.keys[i + 1].throttle);
        Some((a + (b - a) * u).clamp(0.0, 1.0))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn key(t: f32, x: f32, throttle: f32) -> Key {
        Key { t, camera: Camera { position: Vec3::new(x, 1.0, 0.5), target: Vec3::ZERO, focal_mm: 35.0 + x, f_number: 0.0, focus: 0.0 }, throttle, cut: None }
    }

    #[test]
    fn section_plane_moves_between_the_keys_that_set_it() {
        let c = |offset| Some(CutKey { offset, yaw_deg: 0.0, pitch_deg: 10.0 });
        let mut s = Shot { keys: vec![key(0.0, 0.0, 0.0), key(1.0, 1.0, 1.0), key(2.0, 2.0, 1.0)], ..Default::default() };
        assert_eq!(s.cut_at(0.5), None);
        s.keys[0].cut = c(0.0);
        s.keys[1].cut = c(0.1);
        assert!((s.cut_at(0.5).unwrap().offset - 0.05).abs() < 1e-6);
        assert_eq!(s.cut_at(1.5), c(0.1));
    }

    #[test]
    fn spline_passes_through_the_keys() {
        let s = Shot { keys: vec![key(0.0, 0.0, 0.0), key(1.0, 1.0, 1.0), key(3.0, -1.0, 0.5), key(4.0, 2.0, 0.2)], ..Default::default() };
        for k in &s.keys {
            let c = s.camera_at(k.t).unwrap();
            assert!(c.position.distance(k.camera.position) < 1e-5, "{}", k.t);
            assert!((c.focal_mm - k.camera.focal_mm).abs() < 1e-3);
            assert!((s.throttle_at(k.t).unwrap() - k.throttle).abs() < 1e-6);
        }
        // Continuous across a key.
        let a = s.camera_at(1.0 - 1e-4).unwrap().position;
        let b = s.camera_at(1.0 + 1e-4).unwrap().position;
        assert!(a.distance(b) < 1e-2);
        assert_eq!(s.duration(), 4.0);
        // Clamped outside the shot.
        assert_eq!(s.camera_at(-1.0).unwrap().position, s.keys[0].camera.position);
        assert!(s.camera_at(9.0).unwrap().position.distance(s.keys[3].camera.position) < 1e-5);
    }

    #[test]
    fn eased_shots_start_and_stop_gently_and_keep_their_ends() {
        let mut s = Shot { keys: vec![key(1.0, 0.0, 0.0), key(5.0, 4.0, 1.0)], ..Default::default() };
        let x = |s: &Shot, t: f32| s.camera_at(t).unwrap().position.x;
        // Files without easing keep their even motion.
        assert!((x(&s, 2.0) - 1.0).abs() < 1e-4);
        s.ease = 0.25;
        let speed = |t: f32| (x(&s, t + 0.01) - x(&s, t - 0.01)) / 0.02;
        assert!(speed(1.02) < 0.05 && speed(4.98) < 0.05 && (speed(3.0) - 4.0 / 3.0).abs() < 0.01);
        assert!((x(&s, 3.0) - 2.0).abs() < 1e-4 && x(&s, 1.0) == 0.0 && (x(&s, 5.0) - 4.0).abs() < 1e-5);
        for i in 0..400 {
            let t = 1.0 + i as f32 * 0.01;
            assert!(x(&s, t + 0.01) >= x(&s, t) - 1e-6 && (speed(t + 0.02) - speed(t)).abs() < 0.06, "{t}");
        }
        for i in 0..=60 {
            let t = 0.1 * i as f32;
            assert!((s.key_time(s.film_time(t)) - t).abs() < 1e-4, "{t}");
        }
        s.set_duration(10.0);
        assert_eq!((s.keys[0].t, s.duration()), (2.0, 10.0));
    }

    #[test]
    fn ready_made_moves_do_what_they_say() {
        let start = Key { camera: Camera { position: Vec3::new(1.0, 0.5, 0.6), target: Vec3::new(0.1, 0.0, 0.2), ..Camera::default() }, ..key(0.0, 0.0, 0.3) };
        let (c, d) = (start.camera, start.camera.position.distance(start.camera.target));
        let mut s = Shot::default();
        for m in [Move::Orbit, Move::PushIn, Move::Slide] {
            s.set_move(m, start, 6.0);
            assert_eq!(s.duration(), 6.0);
            let mut turned = 0.0;
            for i in 0..=600 {
                let a = s.camera_at(i as f32 * 0.01).unwrap();
                let b = s.camera_at(i as f32 * 0.01 + 0.01).unwrap();
                let (va, vb) = (a.position - a.target, b.position - b.target);
                match m {
                    Move::Orbit => {
                        assert!((va.length() / d - 1.0).abs() < 2e-3 && (a.position.z - c.position.z).abs() < 1e-4, "{i}: {}", va.length() / d);
                        turned += va.truncate().angle_to(vb.truncate());
                    }
                    Move::PushIn => assert!(a.target.distance(c.target) < 1e-6 && vb.length() <= va.length() + 1e-5, "{i}: {} {} {}", a.target, va.length(), vb.length()),
                    Move::Slide => assert!((va - (c.position - c.target)).length() < 1e-4),
                }
            }
            if m == Move::Orbit {
                assert!((turned - std::f32::consts::TAU).abs() < 1e-2, "{turned}");
            }
        }
    }

    #[test]
    fn degenerate_shots_do_not_fail() {
        assert!(Shot::default().camera_at(0.0).is_none());
        let one = Shot { keys: vec![key(2.0, 1.0, 0.3)], ..Default::default() };
        assert_eq!(one.camera_at(5.0).unwrap(), one.keys[0].camera);
        let same = Shot { keys: vec![key(0.0, 1.0, 0.0), key(0.0, 1.0, 0.0), key(1.0, 1.0, 0.0)], ..Default::default() };
        assert!(same.camera_at(0.5).unwrap().position.is_finite());
    }

    #[test]
    fn slow_motion_is_silent() {
        let j = RenderJob { speed: 0.1, ..Default::default() };
        assert!(!j.has_sound() && RenderJob::default().has_sound());
        assert_eq!(RenderJob::default().frames(2.0), 60);
        assert!((RenderJob::default().exposure() - 1.0 / 60.0).abs() < 1e-7);
    }
}
