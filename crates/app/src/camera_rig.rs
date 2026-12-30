//! The film camera seen from outside, in the rendering workspace: its body, its path, and handles to
//! move, turn, aim and zoom it (architecture §34.6).

use eframe::egui::{self, Pos2, Rect, Shape as Drawn, Stroke, Vec2};
use render3d::Camera;
use render3d::cinema::Shot;
use render3d::glam::{Quat, Vec3};
use std::f32::consts::TAU;

use crate::lights::Screen;
use crate::theme::{accent, data};

/// Shortest and longest lens, mm.
pub const LENSES: std::ops::RangeInclusive<f32> = 14.0..=200.0;
const AXES: [Vec3; 3] = [Vec3::X, Vec3::Y, Vec3::Z];
/// Sizes on the screen, points: arrows, turning rings, body of the camera.
const ARROW: f32 = 62.0;
const RING: f32 = 44.0;
const REACH: f32 = 9.0;
/// Highest and lowest sight, sine: the image has no roll, straight up and down it would spin.
const STEEP: f32 = 0.995;

/// What the mouse holds of the camera.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Part {
    /// Its centre: moved in the plane of the image, without turning.
    Centre,
    /// Moved along x, y or z.
    Axis(usize),
    /// Turned to the sides, or up and down; place held on the ring, rad.
    Turn(bool, f32),
    /// The point it looks at.
    Target,
    /// Edge of its field: the focal length.
    Lens,
}

/// State of the handles.
#[derive(Debug, Default)]
pub struct Rig {
    held: Option<Part>,
}

/// Right, up and forward of a camera.
fn axes(c: &Camera) -> [Vec3; 3] {
    let f = (c.target - c.position).normalize_or(Vec3::X);
    let r = f.cross(Vec3::Z).normalize_or(Vec3::Y);
    [r, r.cross(f), f]
}

/// `c` turned on itself about `axis`.
fn turned(c: &Camera, axis: Vec3, angle: f32) -> Camera {
    let to = Quat::from_axis_angle(axis, angle) * (c.target - c.position);
    if to.normalize_or_zero().z.abs() > STEEP { *c } else { Camera { target: c.position + to, ..*c } }
}

/// Point of a turning ring: around the vertical, or around the right of the camera.
fn ring(c: &Camera, sides: bool, radius: f32, a: f32) -> Vec3 {
    let [r, _, f] = axes(c);
    let flat = Vec3::new(f.x, f.y, 0.0).normalize_or(Vec3::X);
    let (u, v) = if sides { (flat, Vec3::Z.cross(flat)) } else { (flat, r.cross(flat)) };
    c.position + (u * a.cos() + v * a.sin()) * radius
}

/// Distance from the lens at which its field is drawn, m.
fn depth(c: &Camera) -> f32 {
    0.3 * c.position.distance(c.target).max(0.05)
}

/// Middle of the upper edge of the field.
fn lens_grip(c: &Camera) -> Vec3 {
    let [_, u, f] = axes(c);
    c.position + (f + u * (0.5 * c.vfov()).tan()) * depth(c)
}

/// `c` with the held part moved by `d` points.
fn moved(c: &Camera, part: Part, s: &Screen, d: Vec2) -> Camera {
    // Share of the way from `a` to `b` covered by the mouse along their line on the screen.
    let along = |a: Vec3, b: Vec3| {
        let v = s.point(b)? - s.point(a)?;
        (v.length_sq() > 9.0).then(|| (d.x * v.x + d.y * v.y) / v.length_sq())
    };
    let shift = |by: Vec3| Camera { position: c.position + by, target: c.target + by, ..*c };
    match part {
        Part::Centre => shift(s.slide(c.position, d)),
        Part::Axis(k) => {
            let len = ARROW * s.scale(c.position);
            along(c.position, c.position + AXES[k] * len).map_or(*c, |x| shift(AXES[k] * (x * len)))
        }
        Part::Turn(sides, a) => {
            let radius = RING * s.scale(c.position);
            let small = 0.2;
            let (p, q) = (ring(c, sides, radius, a), ring(c, sides, radius, a + small));
            let axis = if sides { Vec3::Z } else { axes(c)[0] };
            along(p, q).map_or(*c, |x| turned(c, axis, x * small))
        }
        Part::Target => {
            let target = c.target + s.slide(c.target, d);
            let to = target - c.position;
            if to.length() < 0.02 || to.normalize().z.abs() > STEEP { *c } else { Camera { target, ..*c } }
        }
        Part::Lens => {
            let foot = c.position + axes(c)[2] * depth(c);
            along(foot, lens_grip(c)).map_or(*c, |x| {
                let half = (0.5 * c.vfov()).tan() * (1.0 + x).max(0.05);
                Camera { focal_mm: (0.5 * render3d::camera::SENSOR_HEIGHT_MM / half).clamp(*LENSES.start(), *LENSES.end()), ..*c }
            })
        }
    }
}

impl Rig {
    /// The mouse holds the camera: the view stays still.
    pub fn busy(&self) -> bool {
        self.held.is_some()
    }

    /// Lets go, when the camera is not shown.
    pub fn release(&mut self) {
        self.held = None;
    }

    /// Draws the film camera `c` and its path in the view of `view`, and moves it with the mouse. `over`: the
    /// mouse is free over the view.
    pub fn show(&mut self, ui: &egui::Ui, rect: Rect, view: Camera, c: &mut Camera, shot: &Shot, over: bool) {
        let s = Screen::new(rect, view);
        let (pos, delta, pressed, down) = ui.input(|i| (i.pointer.interact_pos(), i.pointer.delta(), i.pointer.primary_pressed(), i.pointer.primary_down()));
        if !down {
            self.held = None;
        }
        let mut hot = self.held;
        if over && self.held.is_none() && let Some(m) = pos {
            hot = self.under(c, &s, m);
            if pressed {
                self.held = hot;
            }
        }
        if hot.is_some() {
            ui.ctx().set_cursor_icon(egui::CursorIcon::Grab);
        }
        if let Some(part) = self.held && delta != Vec2::ZERO {
            *c = moved(c, part, &s, delta);
        }

        let p = ui.painter().with_clip_rect(rect);
        let line = |a: Vec3, b: Vec3, stroke: Stroke| {
            if let (Some(a), Some(b)) = (s.point(a), s.point(b)) {
                p.line_segment([a, b], stroke);
            }
        };
        // The way of the shot and its keyframes.
        let d = shot.duration();
        if shot.keys.len() > 1 {
            let way: Vec<Vec3> = (0..=120).filter_map(|i| shot.camera_at(d * i as f32 / 120.0)).map(|c| c.position).collect();
            way.windows(2).for_each(|w| line(w[0], w[1], Stroke::new(1.5_f32, accent())));
        }
        for q in shot.keys.iter().filter_map(|k| s.point(k.camera.position)) {
            p.add(Drawn::convex_polygon(vec![q - Vec2::Y * 5.0, q + Vec2::X * 5.0, q + Vec2::Y * 5.0, q - Vec2::X * 5.0], accent(), Stroke::NONE));
        }
        // What the camera sees, up to a part of the way to its target.
        let [r, u, f] = axes(c);
        let body = Stroke::new(1.5_f32, data::MARK);
        let h = (0.5 * c.vfov()).tan();
        let w = h * shot.job.width.max(1) as f32 / shot.job.height.max(1) as f32;
        let corner = |x: f32, y: f32| c.position + (f + r * (x * w) + u * (y * h)) * depth(c);
        let corners = [corner(-1.0, 1.0), corner(1.0, 1.0), corner(1.0, -1.0), corner(-1.0, -1.0)];
        for k in 0..4 {
            line(c.position, corners[k], body);
            line(corners[k], corners[(k + 1) % 4], body);
        }
        line(c.position, c.target, Stroke::new(1.0_f32, data::HANDLE_IDLE));
        let grown = |part: Part, a: f32| if hot == Some(part) { a + 2.0 } else { a };
        // Turning rings, arrows, target, lens.
        let unit = s.scale(c.position);
        for (sides, colour) in [(true, data::INTAKE), (false, data::PETROL)] {
            let on = matches!(hot, Some(Part::Turn(x, _)) if x == sides);
            let stroke = Stroke::new(if on { 3.0_f32 } else { 1.5 }, colour);
            for i in 0..48 {
                let a = |i: i32| ring(c, sides, RING * unit, i as f32 * TAU / 48.0);
                line(a(i), a(i + 1), stroke);
            }
        }
        for (k, colour) in [data::EXHAUST, data::SERIES_GREEN, data::INTAKE].into_iter().enumerate() {
            let on = hot == Some(Part::Axis(k));
            let end = c.position + AXES[k] * (ARROW * unit);
            line(c.position, end, Stroke::new(if on { 3.0_f32 } else { 2.0 }, colour));
            if let Some(q) = s.point(end) {
                p.circle_filled(q, if on { 6.5 } else { 4.5 }, colour);
            }
        }
        let shade = Stroke::new(1.0_f32, data::SHADE);
        if let Some(q) = s.point(c.target) {
            p.circle(q, grown(Part::Target, 5.0), data::HANDLE, shade);
        }
        if let Some(q) = s.point(lens_grip(c)) {
            p.rect(Rect::from_center_size(q, Vec2::splat(2.0 * grown(Part::Lens, 4.5))), 1.0, data::MARK, shade, egui::StrokeKind::Middle);
        }
        if let Some(q) = s.point(c.position) {
            p.circle(q, grown(Part::Centre, 6.0), data::MARK, shade);
        }
    }

    /// Handle at the point `m` of the screen.
    fn under(&self, c: &Camera, s: &Screen, m: Pos2) -> Option<Part> {
        let unit = s.scale(c.position);
        let near = |p: Vec3| s.point(p).is_some_and(|q| q.distance(m) < REACH);
        // Seen from its own place, the camera has nothing to hold.
        s.point(c.position)?;
        if near(c.position) {
            return Some(Part::Centre);
        }
        if let Some(k) = (0..3).find(|&k| near(c.position + AXES[k] * (ARROW * unit))) {
            return Some(Part::Axis(k));
        }
        if near(c.target) {
            return Some(Part::Target);
        }
        if near(lens_grip(c)) {
            return Some(Part::Lens);
        }
        let on_ring = |sides: bool| {
            (0..72)
                .map(|i| i as f32 * TAU / 72.0)
                .filter_map(|a| Some((a, s.point(ring(c, sides, RING * unit, a))?.distance(m))))
                .min_by(|a, b| a.1.total_cmp(&b.1))
                .filter(|x| x.1 < 6.0)
                .map(|x| (x.1, Part::Turn(sides, x.0)))
        };
        [on_ring(true), on_ring(false)].into_iter().flatten().min_by(|a, b| a.0.total_cmp(&b.0)).map(|x| x.1)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn set() -> (Camera, Screen) {
        let film = Camera { position: Vec3::new(1.0, 0.4, 0.5), target: Vec3::new(0.0, 0.0, 0.1), focal_mm: 50.0, f_number: 0.0, focus: 0.0 };
        let view = Camera { position: Vec3::new(1.2, 2.6, 1.6), target: Vec3::new(0.4, 0.2, 0.2), focal_mm: 35.0, ..film };
        (film, Screen::new(Rect::from_min_size(Pos2::new(30.0, 40.0), Vec2::new(1100.0, 600.0)), view))
    }

    #[test]
    fn moving_the_camera_keeps_its_direction() {
        let (c, s) = set();
        let d = Vec2::new(20.0, -12.0);
        for part in [Part::Centre, Part::Axis(0), Part::Axis(1), Part::Axis(2)] {
            let m = moved(&c, part, &s, d);
            assert!(m.position.distance(c.position) > 1e-3, "{part:?}");
            assert!(((m.target - m.position) - (c.target - c.position)).length() < 1e-5 && m.focal_mm == c.focal_mm);
        }
        let m = moved(&c, Part::Centre, &s, d);
        assert!(s.point(m.position).unwrap().distance(s.point(c.position).unwrap() + d) < 0.5);
    }

    /// Turning and aiming leave the camera in place; the ring held follows the mouse.
    #[test]
    fn turning_the_camera_keeps_its_place() {
        let (c, s) = set();
        for sides in [true, false] {
            for a in [0.3f32, 2.0, 4.0] {
                let radius = RING * s.scale(c.position);
                let (p, q) = (s.point(ring(&c, sides, radius, a)).unwrap(), s.point(ring(&c, sides, radius, a + 0.1)).unwrap());
                if p.distance(q) < 2.0 {
                    continue;
                }
                let m = moved(&c, Part::Turn(sides, a), &s, q - p);
                assert!(m.position == c.position && (m.target.distance(m.position) / c.target.distance(c.position) - 1.0).abs() < 1e-5);
                let angle = (m.target - m.position).angle_between(c.target - c.position);
                assert!(angle > 0.05 && angle < 0.13, "{sides} {a}: {angle}");
            }
        }
        let m = moved(&c, Part::Target, &s, Vec2::new(15.0, 9.0));
        assert!(m.position == c.position && s.point(m.target).unwrap().distance(s.point(c.target).unwrap() + Vec2::new(15.0, 9.0)) < 0.5);
        // Never straight up: the image would spin.
        let mut up = c;
        for _ in 0..200 {
            up = turned(&up, axes(&up)[0], 0.05);
        }
        assert!((up.target - up.position).normalize().z <= STEEP);
    }

    #[test]
    fn opening_the_field_shortens_the_lens() {
        let (c, s) = set();
        let (foot, grip) = (s.point(c.position + axes(&c)[2] * depth(&c)).unwrap(), s.point(lens_grip(&c)).unwrap());
        let out = (grip - foot) * 0.3;
        let m = moved(&c, Part::Lens, &s, out);
        assert!((c.focal_mm / m.focal_mm - 1.3).abs() < 0.01, "{}", m.focal_mm);
        assert!(s.point(lens_grip(&m)).unwrap().distance(grip + out) < 3.0);
        assert!(moved(&c, Part::Lens, &s, -out * 3.0).focal_mm <= *LENSES.end());
    }

    #[test]
    fn every_handle_can_be_held() {
        let (c, s) = set();
        let rig = Rig::default();
        let unit = s.scale(c.position);
        let at = |p: Vec3| rig.under(&c, &s, s.point(p).unwrap());
        assert_eq!(at(c.position), Some(Part::Centre));
        assert_eq!(at(c.target), Some(Part::Target));
        assert_eq!(at(lens_grip(&c)), Some(Part::Lens));
        for (k, axis) in AXES.into_iter().enumerate() {
            assert_eq!(at(c.position + axis * (ARROW * unit)), Some(Part::Axis(k)));
        }
        for sides in [true, false] {
            assert!((0..72).any(|i| matches!(at(ring(&c, sides, RING * unit, i as f32 * TAU / 72.0)), Some(Part::Turn(x, _)) if x == sides)));
        }
    }
}
