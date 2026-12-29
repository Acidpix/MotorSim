//! Area lights placed in the scene: rectangular or round soft boxes, one-sided Lambertian emitters.
//! The path tracers sample their surface, so highlights and the softness of shadows follow their
//! shape and size; the raster view shades with them without shadows (`lights.wgsl`).
//!
//! A light is stored relative to the engine (see [`Stage`]): the same set suits any engine.

use crate::blackbody::{blackbody_xyz, luminance, xyz_to_linear_srgb};
use glam::Vec3;
use serde::{Deserialize, Serialize};
use std::f32::consts::PI;

/// Most lights lit at once.
pub const MAX_LIGHTS: usize = 16;

/// Outline of the luminous face.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum Shape {
    /// Rectangle.
    #[default]
    Square,
    /// Ellipse.
    Round,
}

/// Colour of a light.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub enum Tint {
    /// Black body of this temperature, K.
    Kelvin(f32),
    /// Linear sRGB; only the ratios count.
    Colour([f32; 3]),
}

impl Tint {
    /// Linear sRGB of luminance 1.
    pub fn unit(self) -> [f32; 3] {
        let c = match self {
            Tint::Kelvin(t) => xyz_to_linear_srgb(blackbody_xyz(t.clamp(1000.0, 20_000.0) as f64)),
            Tint::Colour(c) => c.map(|v| v as f64),
        }
        .map(|v| v.max(0.0) as f32);
        let y = luminance(c);
        if y > 1e-6 { c.map(|v| v / y) } else { [1.0; 3] }
    }
}

/// Place and size of the engine the lights are arranged around.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Stage {
    /// Centre of the engine, m.
    pub centre: Vec3,
    /// Half diagonal of its block, m: the unit of the lengths of a [`Light`].
    pub radius: f32,
}

impl Stage {
    /// The stage of a scene whose block fills the box `[lo, hi]`.
    pub fn new((lo, hi): (Vec3, Vec3)) -> Stage {
        Stage { centre: (lo + hi) * 0.5, radius: (0.5 * (hi - lo).length()).max(0.01) }
    }
}

/// A light. Lengths are in radii of the [`Stage`], from its centre.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Light {
    /// Lit.
    pub on: bool,
    /// Outline.
    pub shape: Shape,
    /// Centre of the face.
    pub position: Vec3,
    /// Azimuth of the direction it shines to, degrees.
    pub yaw_deg: f32,
    /// Elevation of that direction, degrees.
    pub pitch_deg: f32,
    /// Turn about that direction, degrees.
    pub roll_deg: f32,
    /// Width and height.
    pub size: [f32; 2],
    /// Luminous flux per square radius, lm: the illuminance of the engine does not depend on its size.
    pub power: f32,
    /// Colour.
    pub tint: Tint,
    /// Share of the half size over which the face fades towards its edge, 0 (even) to 1.
    pub softness: f32,
    /// Seen by the camera, and not only in reflections.
    pub visible: bool,
}

impl Default for Light {
    fn default() -> Self {
        Light { on: true, shape: Shape::Square, position: Vec3::new(1.0, 1.0, 1.0), yaw_deg: 0.0, pitch_deg: 0.0, roll_deg: 0.0, size: [0.8, 0.8], power: 6000.0, tint: Tint::Kelvin(5600.0), softness: 0.3, visible: false }
    }
}

/// Mean over the face of the fading towards the edges: the integral of `light_profile`.
fn mean_profile(shape: Shape, s: f32) -> f32 {
    match shape {
        Shape::Square => (1.0 - 0.5 * s) * (1.0 - 0.5 * s),
        Shape::Round => 1.0 - s + 0.3 * s * s,
    }
}

impl Light {
    /// Right, up and forward (the way it shines).
    pub fn axes(&self) -> (Vec3, Vec3, Vec3) {
        let (y, p, r) = (self.yaw_deg.to_radians(), self.pitch_deg.to_radians(), self.roll_deg.to_radians());
        let n = Vec3::new(p.cos() * y.cos(), p.cos() * y.sin(), p.sin());
        // From the azimuth, so that it stays defined straight up and down.
        let right = Vec3::new(y.sin(), -y.cos(), 0.0);
        let up = right.cross(n);
        (right * r.cos() + up * r.sin(), up * r.cos() - right * r.sin(), n)
    }

    /// Turns the light towards `p` (radii from the centre of the stage).
    pub fn aim(&mut self, p: Vec3) {
        let d = p - self.position;
        if d.length_squared() > 1e-10 {
            let d = d.normalize();
            if d.truncate().length_squared() > 1e-8 {
                self.yaw_deg = d.y.atan2(d.x).to_degrees();
            }
            self.pitch_deg = d.z.clamp(-1.0, 1.0).asin().to_degrees();
        }
    }

    /// Luminous area, square radii.
    pub fn area(&self) -> f32 {
        let a = self.size[0].max(1e-3) * self.size[1].max(1e-3);
        if self.shape == Shape::Round { 0.25 * PI * a } else { a }
    }

    /// Luminance of the middle of the face, cd/m²: Φ = π L A for a Lambertian emitter.
    pub fn luminance(&self) -> f32 {
        self.power.max(0.0) / (PI * self.area() * mean_profile(self.shape, self.softness.clamp(0.0, 1.0)))
    }

    /// Sets the flux that gives this luminance in the middle of the face, cd/m².
    pub fn set_luminance(&mut self, l: f32) {
        self.power = l * PI * self.area() * mean_profile(self.shape, self.softness.clamp(0.0, 1.0));
    }

    /// Light received at the centre of the stage: direction it comes from × illuminance, lux
    /// (of a small source, to the inverse square of the distance softened by its size).
    pub fn at_centre(&self) -> Vec3 {
        if !self.on {
            return Vec3::ZERO;
        }
        let d2 = self.position.length_squared();
        let to = self.position.normalize_or_zero();
        let cos = (-self.axes().2.dot(to)).max(0.0);
        to * (self.power.max(0.0) / PI * cos / (d2 + self.area() / PI))
    }
}

/// The lights of [`crate::EnvPreset::Film`] as soft boxes: a warm panel, two cold ones, a strip above, and
/// a large dim one for the fill of the room.
pub fn film() -> Vec<Light> {
    // Azimuth, elevation, half angles, luminance and colour, as in `EnvMap::preset`; the fill is in
    // front and low, where nothing else is: the faces of a section mirror it.
    let warm = [1.0, 0.42, 0.10];
    let cold = [0.10, 0.45, 1.0];
    [
        (Shape::Square, 0.1, 0.35, [0.45, 0.60], 3200.0, warm, 0.25),
        (Shape::Square, 2.4, 0.35, [0.45, 0.60], 2600.0, cold, 0.25),
        (Shape::Square, 4.4, 0.6, [0.30, 0.60], 1200.0, cold, 0.25),
        (Shape::Square, 1.2, 1.3, [1.0, 0.20], 700.0, [1.0; 3], 0.25),
        (Shape::Round, 4.85, -0.35, [1.05, 0.8], 90.0, [1.0; 3], 0.3),
    ]
    .into_iter()
    .map(|(shape, phi, elev, half, l, c, softness): (Shape, f32, f32, [f32; 2], f32, [f32; 3], f32)| {
        let (phi, distance) = (phi + crate::env::FILM_YAW, 4.5);
        let to = Vec3::new(phi.cos() * elev.cos(), phi.sin() * elev.cos(), elev.sin());
        let mut light = Light { shape, position: to * distance, size: half.map(|h| 2.0 * distance * h.tan()), softness, tint: Tint::Colour(c), ..Light::default() };
        light.aim(Vec3::ZERO);
        light.set_luminance(l * luminance(c));
        light
    })
    .collect()
}

/// Shader form of a light (`lights.wgsl`).
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Default, bytemuck::Pod, bytemuck::Zeroable)]
pub(crate) struct AreaLight {
    /// Centre, 1 when round.
    centre: [f32; 4],
    /// Right, half width; up, half height; forward, 1 when the camera sees it.
    right: [f32; 4],
    up: [f32; 4],
    fwd: [f32; 4],
    /// Radiance of the middle of the face, softness.
    radiance: [f32; 4],
}

/// The lights of an image, placed in the world.
#[derive(Clone, Copy, PartialEq)]
pub struct Lights {
    pub(crate) list: [AreaLight; MAX_LIGHTS],
    n: usize,
}

impl Default for Lights {
    fn default() -> Self {
        Lights { list: [AreaLight::default(); MAX_LIGHTS], n: 0 }
    }
}

impl std::fmt::Debug for Lights {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        self.list[..self.n].fmt(f)
    }
}

impl Lights {
    /// Those of `lights` that are lit, around `stage`, their flux multiplied by `gain`.
    pub fn new(lights: &[Light], stage: Stage, gain: f32) -> Lights {
        let mut out = Lights::default();
        for l in lights.iter().filter(|l| l.on && l.power > 0.0).take(MAX_LIGHTS) {
            let (r, u, n) = l.axes();
            let y = l.luminance() * gain;
            let c = l.tint.unit().map(|v| v * y);
            let half = l.size.map(|s| 0.5 * s.max(1e-3) * stage.radius);
            out.list[out.n] = AreaLight {
                centre: (stage.centre + l.position * stage.radius).extend(f32::from(l.shape == Shape::Round)).to_array(),
                right: r.extend(half[0]).to_array(),
                up: u.extend(half[1]).to_array(),
                fwd: n.extend(f32::from(l.visible)).to_array(),
                radiance: [c[0], c[1], c[2], l.softness.clamp(0.0, 1.0)],
            };
            out.n += 1;
        }
        out
    }

    /// Lights lit.
    pub fn count(&self) -> usize {
        self.n
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_axes_are_orthonormal_and_the_light_looks_where_it_is_aimed() {
        for p in [Vec3::new(1.0, 2.0, 0.5), Vec3::new(0.0, 0.0, 2.0), Vec3::new(-1.0, 0.1, -3.0)] {
            let mut l = Light { position: p, roll_deg: 30.0, ..Light::default() };
            l.aim(Vec3::ZERO);
            let (r, u, n) = l.axes();
            assert!(n.dot(-p.normalize()) > 0.99999, "{n}");
            assert!(r.dot(u).abs() < 1e-5 && r.dot(n).abs() < 1e-5 && (r.cross(u) + n).length() < 1e-5);
        }
    }

    #[test]
    fn flux_does_not_depend_on_the_size_nor_the_softness() {
        for shape in [Shape::Square, Shape::Round] {
            for s in [0.0f32, 0.4, 1.0] {
                // Mean of the shader's profile by quadrature.
                let e = |x: f32| if s <= 0.0 { 1.0 } else { let t = ((1.0 - x) / s).clamp(0.0, 1.0); t * t * (3.0 - 2.0 * t) };
                let n = 400;
                let (mut sum, mut inside) = (0.0f64, 0.0f64);
                for i in 0..n {
                    for j in 0..n {
                        let (x, y) = ((i as f32 + 0.5) / n as f32, (j as f32 + 0.5) / n as f32);
                        let r = x.hypot(y);
                        if shape == Shape::Square || r < 1.0 {
                            inside += 1.0;
                            sum += if shape == Shape::Square { e(x) * e(y) } else { e(r) } as f64;
                        }
                    }
                }
                assert!((sum / inside - mean_profile(shape, s) as f64).abs() < 3e-3, "{shape:?} {s}");
            }
        }
        let (a, b) = (Light { size: [0.5, 0.5], ..Light::default() }, Light { size: [1.0, 1.0], ..Light::default() });
        assert!((a.luminance() / b.luminance() - 4.0).abs() < 1e-3);
    }

    #[test]
    fn tints_have_a_luminance_of_one() {
        for t in [Tint::Kelvin(2700.0), Tint::Kelvin(12_000.0), Tint::Colour([0.1, 0.4, 1.0])] {
            assert!((luminance(t.unit()) - 1.0).abs() < 1e-4);
        }
        assert!(Tint::Kelvin(2700.0).unit()[2] < 0.5 && Tint::Kelvin(12_000.0).unit()[2] > 1.2);
    }

    #[test]
    fn only_lit_lights_are_placed() {
        let l = Light::default();
        let stage = Stage { centre: Vec3::X, radius: 0.5 };
        let set = Lights::new(&[l, Light { on: false, ..l }, l], stage, 1.0);
        assert_eq!(set.count(), 2);
        assert_eq!(set.list[0].centre, [1.5, 0.5, 0.5, 0.0]);
        assert_eq!(Lights::new(&[l; 40], stage, 1.0).count(), MAX_LIGHTS);
    }
}
