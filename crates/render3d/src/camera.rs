//! Physical camera (full-frame sensor, focal length, f-number, focus distance) and the orbit
//! controller of the interactive view.

use glam::{Mat4, Vec3};
use serde::{Deserialize, Serialize};

/// Full-frame (35 mm) sensor height, mm.
pub const SENSOR_HEIGHT_MM: f32 = 24.0;

/// A thin-lens camera. Distances in metres, z up.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Camera {
    /// Centre of the lens.
    pub position: Vec3,
    /// Point looked at.
    pub target: Vec3,
    /// Focal length, mm (on a 36 × 24 mm sensor).
    pub focal_mm: f32,
    /// Aperture f-number N (aperture diameter = f / N).
    pub f_number: f32,
    /// Focus distance, m; 0 focuses on the target.
    pub focus: f32,
}

impl Default for Camera {
    fn default() -> Self {
        Camera { position: Vec3::new(0.6, 0.9, 0.45), target: Vec3::new(0.0, 0.0, 0.15), focal_mm: 50.0, f_number: 8.0, focus: 0.0 }
    }
}

impl Camera {
    /// Vertical field of view, rad: 2·atan(h / 2f).
    pub fn vfov(&self) -> f32 {
        2.0 * (0.5 * SENSOR_HEIGHT_MM / self.focal_mm.max(1.0)).atan()
    }

    /// World → view (right-handed, z up).
    pub fn view(&self) -> Mat4 {
        let up = if (self.target - self.position).normalize_or_zero().cross(Vec3::Z).length_squared() < 1e-8 { Vec3::Y } else { Vec3::Z };
        Mat4::look_at_rh(self.position, self.target, up)
    }

    /// Perspective projection with depth in [0, 1] (wgpu convention).
    pub fn projection(&self, aspect: f32) -> Mat4 {
        let dist = self.position.distance(self.target).max(0.01);
        Mat4::perspective_rh(self.vfov(), aspect.max(1e-3), (dist * 0.01).max(0.002), dist * 60.0 + 20.0)
    }

    /// Focus distance actually used, m.
    pub fn focus_distance(&self) -> f32 {
        if self.focus > 0.0 { self.focus } else { self.position.distance(self.target).max(0.01) }
    }

    /// Radius of the entrance pupil, m: f / (2N).
    pub fn aperture_radius(&self) -> f32 {
        if self.f_number <= 0.0 { 0.0 } else { self.focal_mm * 1e-3 / (2.0 * self.f_number) }
    }
}

/// Mouse-driven orbit around a target.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Orbit {
    /// Point orbited.
    pub target: Vec3,
    /// Azimuth about z, rad.
    pub yaw: f32,
    /// Elevation, rad.
    pub pitch: f32,
    /// Distance, m.
    pub distance: f32,
    /// Lens.
    pub focal_mm: f32,
}

impl Default for Orbit {
    fn default() -> Self {
        Orbit { target: Vec3::ZERO, yaw: 0.9, pitch: 0.35, distance: 1.0, focal_mm: 50.0 }
    }
}

impl Orbit {
    /// Frames the box `[lo, hi]` from the current direction.
    pub fn frame(&mut self, lo: Vec3, hi: Vec3) {
        self.target = (lo + hi) * 0.5;
        let radius = (hi - lo).length() * 0.5;
        let half = 0.5 * Camera { focal_mm: self.focal_mm, ..Camera::default() }.vfov();
        self.distance = (radius / half.sin()).max(0.05) * 0.95;
    }

    /// The orbit that sees what `cam` sees (same position, target and lens).
    pub fn from_camera(cam: &Camera) -> Orbit {
        let d = cam.position - cam.target;
        let distance = d.length().max(0.02);
        Orbit { target: cam.target, yaw: d.y.atan2(d.x), pitch: (d.z / distance).clamp(-1.0, 1.0).asin(), distance, focal_mm: cam.focal_mm }
    }

    /// The camera for this orbit.
    pub fn camera(&self) -> Camera {
        let dir = Vec3::new(self.pitch.cos() * self.yaw.cos(), self.pitch.cos() * self.yaw.sin(), self.pitch.sin());
        Camera { position: self.target + dir * self.distance, target: self.target, focal_mm: self.focal_mm, f_number: 0.0, focus: 0.0 }
    }

    /// Rotates by a mouse drag (pixels).
    pub fn rotate(&mut self, dx: f32, dy: f32) {
        self.yaw -= dx * 0.008;
        self.pitch = (self.pitch + dy * 0.008).clamp(-1.5, 1.5);
    }

    /// Moves the target in the view plane by a drag of `dx, dy` pixels on a view `height` pixels tall.
    pub fn pan(&mut self, dx: f32, dy: f32, height: f32) {
        let cam = self.camera();
        let fwd = (cam.target - cam.position).normalize_or(Vec3::X);
        let right = fwd.cross(Vec3::Z).normalize_or(Vec3::Y);
        let up = right.cross(fwd);
        let scale = 2.0 * self.distance * (0.5 * cam.vfov()).tan() / height.max(1.0);
        self.target += (-right * dx + up * dy) * scale;
    }

    /// Zooms by `steps` wheel notches (positive closer).
    pub fn zoom(&mut self, steps: f32) {
        self.distance = (self.distance * (-steps * 0.12).exp()).clamp(0.02, 50.0);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fifty_millimetres_sees_27_degrees_vertically() {
        let c = Camera { focal_mm: 50.0, ..Camera::default() };
        assert!((c.vfov().to_degrees() - 26.99).abs() < 0.05);
        assert!((Camera { f_number: 2.0, ..c }.aperture_radius() - 0.0125).abs() < 1e-7);
    }

    #[test]
    fn orbit_round_trips_through_a_camera() {
        let o = Orbit { target: Vec3::new(0.1, -0.2, 0.3), yaw: 2.0, pitch: -0.4, distance: 1.7, focal_mm: 85.0 };
        let back = Orbit::from_camera(&o.camera());
        assert!((back.yaw - o.yaw).abs() < 1e-5 && (back.pitch - o.pitch).abs() < 1e-5 && (back.distance - o.distance).abs() < 1e-5);
    }

    #[test]
    fn framing_keeps_the_box_in_view() {
        let mut o = Orbit::default();
        o.frame(Vec3::splat(-0.3), Vec3::splat(0.3));
        let cam = o.camera();
        let vp = cam.projection(1.0) * cam.view();
        for k in 0..8 {
            let p = Vec3::new(if k & 1 == 0 { -0.3 } else { 0.3 }, if k & 2 == 0 { -0.3 } else { 0.3 }, if k & 4 == 0 { -0.3 } else { 0.3 });
            let c = vp * p.extend(1.0);
            let n = c.truncate() / c.w;
            assert!(n.x.abs() <= 1.0 && n.y.abs() <= 1.0, "{n}");
        }
    }
}
