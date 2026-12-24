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
}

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

    /// Segment index and local parameter at film time `t`.
    fn locate(&self, t: f32) -> Option<(usize, f32)> {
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
        let pos = catmull_rom(ext(c0.position, c1.position, c2.position), c1.position, c2.position, ext(c3.position, c2.position, c1.position), u);
        let tgt = catmull_rom(ext(c0.target, c1.target, c2.target), c1.target, c2.target, ext(c3.target, c2.target, c1.target), u);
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
