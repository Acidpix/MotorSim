//! Lights of the 3D view: their handles in the view and their settings (architecture §34.3 bis).

use eframe::egui::{self, Pos2, Rect, RichText, Shape as Drawn, Stroke, Vec2};
use egui_phosphor::regular as ic;
use render3d::Camera;
use render3d::glam::{Mat4, Vec3};
use render3d::lights::{Light, MAX_LIGHTS, Shape, Stage, Tint};
use sim_core::{t, tf};

use crate::theme::{data, muted};
use crate::ui_kit::{icon_button, num_field, row_split, row_with, slider};
use crate::view3d::View3dPrefs;

/// What the mouse holds of the selected light.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Part {
    /// Its centre, moved in the plane of the image.
    Centre,
    /// An arrow: moved along x, y or z.
    Axis(usize),
    /// The end of its beam: turned.
    Aim,
    /// A corner: resized.
    Corner,
}

/// State of the handles.
#[derive(Debug, Default)]
pub struct Handles {
    /// Light being set.
    pub selected: Option<usize>,
    held: Option<Part>,
    /// Light changed in the view, for the caller to store.
    pub edited: Option<(usize, Light)>,
}

const AXES: [Vec3; 3] = [Vec3::X, Vec3::Y, Vec3::Z];
/// Largest side of a light, radii of the stage.
const MAX_SIZE: f32 = 30.0;
/// Reach of the mouse around a handle, points.
const REACH: f32 = 11.0;

/// The image of a camera on the screen.
pub(crate) struct Screen {
    rect: Rect,
    vp: Mat4,
    camera: Camera,
    right: Vec3,
    up: Vec3,
    fwd: Vec3,
}

impl Screen {
    pub(crate) fn new(rect: Rect, camera: Camera) -> Screen {
        let fwd = (camera.target - camera.position).normalize_or(Vec3::X);
        let right = fwd.cross(Vec3::Z).normalize_or(Vec3::Y);
        Screen { rect, vp: camera.projection(rect.width() / rect.height().max(1.0)) * camera.view(), camera, right, up: right.cross(fwd), fwd }
    }

    pub(crate) fn point(&self, p: Vec3) -> Option<Pos2> {
        let c = self.vp * p.extend(1.0);
        (c.w > 1e-3).then(|| Pos2::new(self.rect.min.x + (c.x / c.w * 0.5 + 0.5) * self.rect.width(), self.rect.min.y + (0.5 - c.y / c.w * 0.5) * self.rect.height()))
    }

    /// World length of one point of the screen at `p`.
    pub(crate) fn scale(&self, p: Vec3) -> f32 {
        2.0 * (p - self.camera.position).dot(self.fwd).max(1e-3) * (0.5 * self.camera.vfov()).tan() / self.rect.height().max(1.0)
    }

    /// World move of a move `d` of the mouse in the plane of the image through `p`.
    pub(crate) fn slide(&self, p: Vec3, d: Vec2) -> Vec3 {
        (self.right * d.x - self.up * d.y) * self.scale(p)
    }

    /// Direction seen at the point `s` of the screen.
    fn ray(&self, s: Pos2) -> Vec3 {
        let q = s - self.rect.center();
        let k = 2.0 * (0.5 * self.camera.vfov()).tan() / self.rect.height().max(1.0);
        (self.fwd + (self.right * q.x - self.up * q.y) * k).normalize()
    }
}

/// `l` with the held part moved by `d` points, the mouse now at `at`.
fn moved(l: &Light, part: Part, stage: Stage, s: &Screen, d: Vec2, at: Pos2) -> Light {
    let mut l = *l;
    let p = stage.centre + l.position * stage.radius;
    match part {
        Part::Centre => l.position += s.slide(p, d) / stage.radius,
        Part::Axis(k) => {
            let len = arrow(stage);
            if let (Some(a), Some(b)) = (s.point(p), s.point(p + AXES[k] * len)) {
                let v = b - a;
                if v.length_sq() > 16.0 {
                    l.position += AXES[k] * (len / stage.radius * (d.x * v.x + d.y * v.y) / v.length_sq());
                }
            }
        }
        Part::Aim => {
            // The end of the beam turns on a sphere around the light: where the mouse meets it, on the side
            // the beam is now, or its edge when the mouse is outside.
            let q = beam_end(&l, stage) - p;
            let ray = s.ray(at);
            let o = s.camera.position - p;
            let near = o - ray * o.dot(ray);
            let half = (q.length_squared() - near.length_squared()).max(0.0).sqrt();
            let side = if q.dot(ray) < 0.0 { -half } else { half };
            l.aim((p + near + ray * side - stage.centre) / stage.radius);
        }
        Part::Corner => {
            let (r, u, n) = l.axes();
            let ray = s.ray(at);
            let k = ray.dot(n);
            // Seen edge-on, a face has no corner to pull.
            if k.abs() > 0.05 {
                let t = (p - s.camera.position).dot(n) / k;
                if t > 0.0 {
                    let q = (s.camera.position + ray * t - p) / stage.radius;
                    l.size = [q.dot(r), q.dot(u)].map(|x| (2.0 * x.abs()).clamp(0.02, MAX_SIZE));
                }
            }
        }
    }
    l.position = l.position.clamp(Vec3::splat(-20.0), Vec3::splat(20.0));
    l
}

/// Length of the arrows, m.
fn arrow(stage: Stage) -> f32 {
    0.35 * stage.radius
}

fn beam_end(l: &Light, stage: Stage) -> Vec3 {
    stage.centre + (l.position + l.axes().2 * (0.5 * l.position.length()).max(0.4)) * stage.radius
}

/// Colour of a light on the screen.
fn shown(t: Tint) -> egui::Color32 {
    let c = t.unit();
    let m = c[0].max(c[1]).max(c[2]).max(1e-6);
    egui::Rgba::from_rgb(c[0] / m, c[1] / m, c[2] / m).into()
}

impl Handles {
    /// The mouse holds a handle: the camera stays still.
    pub fn busy(&self) -> bool {
        self.held.is_some()
    }

    /// Lets go of what the mouse holds, when the handles are not shown.
    pub fn release(&mut self) {
        self.held = None;
    }

    /// Reads the mouse, and returns the drawing of the lights and of the handles of the selected one.
    pub fn show(&mut self, ui: &egui::Ui, rect: Rect, camera: Camera, stage: Stage, lights: &[Light], over: bool) -> Vec<Drawn> {
        if self.selected.is_some_and(|k| k >= lights.len()) {
            self.selected = None;
        }
        let s = Screen::new(rect, camera);
        let world = |l: &Light| stage.centre + l.position * stage.radius;
        let corner = |l: &Light, x: f32, y: f32| {
            let (r, u, _) = l.axes();
            world(l) + (r * (0.5 * x * l.size[0]) + u * (0.5 * y * l.size[1])) * stage.radius
        };
        let (pos, delta, pressed, down, double) = ui.input(|i| (i.pointer.interact_pos(), i.pointer.delta(), i.pointer.primary_pressed(), i.pointer.primary_down(), i.pointer.button_double_clicked(egui::PointerButton::Primary)));
        if !down {
            self.held = None;
        }
        // The parts of the selected light, the ones in front first.
        let parts = |l: &Light| {
            let mut v = vec![(Part::Corner, s.point(corner(l, 1.0, 1.0))), (Part::Aim, s.point(beam_end(l, stage)))];
            v.extend((0..3).map(|k| (Part::Axis(k), s.point(world(l) + AXES[k] * arrow(stage)))));
            v.push((Part::Centre, s.point(world(l))));
            v
        };
        let near = |p: Option<Pos2>| p.zip(pos).is_some_and(|(p, x)| p.distance(x) < REACH);
        let mut hot = self.held;
        if over && self.held.is_none() {
            hot = self.selected.and_then(|k| parts(&lights[k]).into_iter().find(|p| near(p.1))).map(|p| p.0);
            let other = lights.iter().enumerate().position(|(k, l)| Some(k) != self.selected && l.on && near(s.point(world(l))));
            if pressed {
                if hot.is_none() && other.is_some() {
                    (self.selected, hot) = (other, Some(Part::Centre));
                }
                self.held = hot;
            }
            if hot.is_some() || other.is_some() {
                ui.ctx().set_cursor_icon(egui::CursorIcon::Grab);
            }
        }
        if let (Some(part), Some(k), Some(at)) = (self.held, self.selected, pos) {
            if double && part == Part::Aim {
                let mut l = lights[k];
                l.aim(Vec3::ZERO);
                self.edited = Some((k, l));
            } else if delta != Vec2::ZERO {
                self.edited = Some((k, moved(&lights[k], part, stage, &s, delta, at)));
            }
        }

        let mut out = Vec::new();
        for (k, l) in lights.iter().enumerate() {
            let l = self.edited.filter(|e| e.0 == k).map_or(*l, |e| e.1);
            let selected = self.selected == Some(k);
            if !l.on && !selected {
                continue;
            }
            let c = if l.on { shown(l.tint) } else { data::UNKNOWN };
            let stroke = Stroke::new(if selected { 2.0_f32 } else { 1.0 }, c);
            let outline: Option<Vec<Pos2>> = match l.shape {
                Shape::Square => [(1.0, 1.0), (-1.0, 1.0), (-1.0, -1.0), (1.0, -1.0)].iter().map(|&(x, y)| s.point(corner(&l, x, y))).collect(),
                Shape::Round => (0..48).map(|i| (i as f32 * std::f32::consts::TAU / 48.0).sin_cos()).map(|(y, x)| s.point(corner(&l, x, y))).collect(),
            };
            if let Some(o) = outline {
                out.push(Drawn::closed_line(o, stroke));
            }
            let Some(p) = s.point(world(&l)) else { continue };
            if let Some(q) = s.point(beam_end(&l, stage)) {
                out.push(Drawn::line_segment([p, q], Stroke::new(1.0_f32, c)));
                if selected {
                    out.push(Drawn::circle_filled(q, if hot == Some(Part::Aim) { 7.0 } else { 5.0 }, c));
                }
            }
            if selected {
                for (a, colour) in [data::EXHAUST, data::SERIES_GREEN, data::INTAKE].into_iter().enumerate() {
                    if let Some(q) = s.point(world(&l) + AXES[a] * arrow(stage)) {
                        let grown = hot == Some(Part::Axis(a));
                        out.push(Drawn::line_segment([p, q], Stroke::new(if grown { 3.0_f32 } else { 2.0 }, colour)));
                        out.push(Drawn::circle_filled(q, if grown { 6.0 } else { 4.5 }, colour));
                    }
                }
                if let Some(q) = s.point(corner(&l, 1.0, 1.0)) {
                    let r = if hot == Some(Part::Corner) { 6.0 } else { 4.5 };
                    out.push(Drawn::rect_filled(Rect::from_center_size(q, Vec2::splat(2.0 * r)), 1.0, c));
                }
            }
            let r = if selected && hot == Some(Part::Centre) { 7.0 } else { 5.0 };
            out.push(Drawn::circle_filled(p, r, c));
            out.push(Drawn::circle_stroke(p, r, Stroke::new(1.0_f32, data::SHADE)));
        }
        out
    }
}

/// A light beside the engine, in the image of `camera`, turned towards the engine.
pub fn beside(camera: &Camera) -> Light {
    let s = Screen::new(Rect::from_min_size(Pos2::ZERO, Vec2::splat(1.0)), *camera);
    let mut l = Light { position: s.right * 1.2 + s.up * 0.7 - s.fwd * 0.6, ..Light::default() };
    l.aim(Vec3::ZERO);
    l
}

fn shape_name(s: Shape) -> &'static str {
    match s {
        Shape::Square => t!("Square (light)"),
        Shape::Round => t!("Round (light)"),
    }
}

/// List of the lights and settings of the selected one.
pub fn settings(ui: &mut egui::Ui, p: &mut View3dPrefs, stage: Stage, camera: &Camera, handles: &mut Handles, frame_all: &mut bool) {
    let sel = &mut handles.selected;
    let full = p.lights.len() >= MAX_LIGHTS;
    ui.horizontal_wrapped(|ui| {
        for (shape, icon, label) in [(Shape::Square, ic::SQUARE, t!("Add a square light")), (Shape::Round, ic::CIRCLE, t!("Add a round light"))] {
            if ui.add_enabled(!full, egui::Button::new(format!("{icon} {label}"))).on_disabled_hover_text(tf!("{MAX_LIGHTS} lights at most")).clicked() {
                *sel = Some(p.lights.len());
                p.lights.push(Light { shape, ..beside(camera) });
                p.light_handles = true;
            }
        }
    });
    if p.lights.is_empty() {
        ui.label(RichText::new(t!("Soft boxes placed around the engine, added to the environment. Choose “Total black” in Light to work with them alone.")).small().color(muted()));
        return;
    }
    ui.horizontal_wrapped(|ui| {
        ui.checkbox(&mut p.light_handles, t!("handles in the view")).on_hover_text(t!("Dot: move; arrows: move along an axis; end of the beam: turn (double click: towards the engine); corner: resize"));
        if ui.button(tf!("{} See them all", ic::FRAME_CORNERS)).on_hover_text(t!("Moves the camera back until every light is in the image")).clicked() {
            *frame_all = true;
        }
    });
    let (mut copy, mut remove) = (None, None);
    for (k, l) in p.lights.iter_mut().enumerate() {
        ui.horizontal(|ui| {
            let (r, _) = ui.allocate_exact_size(Vec2::splat(14.0), egui::Sense::hover());
            ui.painter().circle_filled(r.center(), 5.0, shown(l.tint));
            let name = RichText::new(format!("{}  {}", k + 1, shape_name(l.shape)));
            if ui.selectable_label(*sel == Some(k), if l.on { name } else { name.color(muted()) }).clicked() {
                *sel = Some(k);
            }
            if icon_button(ui, if l.on { ic::EYE } else { ic::EYE_SLASH }, if l.on { t!("Switch off") } else { t!("Switch on") }, false).clicked() {
                l.on = !l.on;
            }
            if !full && icon_button(ui, ic::COPY, t!("Duplicate"), false).clicked() {
                copy = Some(k);
            }
            if icon_button(ui, ic::TRASH, t!("Delete"), false).clicked() {
                remove = Some(k);
            }
        });
    }
    if let Some(k) = copy {
        // Beside the first, not on it.
        let l = p.lights[k];
        p.lights.push(Light { position: l.position + l.axes().0 * (l.size[0] + 0.1), ..l });
        *sel = Some(p.lights.len() - 1);
    }
    if let Some(k) = remove {
        p.lights.remove(k);
        *sel = match *sel {
            Some(s) if s == k => None,
            Some(s) if s > k => Some(s - 1),
            s => s,
        };
    }
    let Some(l) = sel.and_then(|k| p.lights.get_mut(k)) else { return };
    ui.add_space(4.0);
    row_with(ui, Some(ic::SHAPES), t!("Shape"), |ui| {
        for s in [Shape::Square, Shape::Round] {
            ui.selectable_value(&mut l.shape, s, shape_name(s));
        }
    });
    let share = 0.36;
    // Shown in centimetres for the engine on screen.
    let cm = stage.radius * 100.0;
    let length = |ui: &mut egui::Ui, v: &mut f32, lo: f32, hi: f32, name: &str| {
        let mut x = *v * cm;
        if ui.add(num_field(&mut x).range(lo * cm..=hi * cm).speed(0.5).max_decimals(1).suffix(" cm")).on_hover_text(name).changed() {
            *v = x / cm;
        }
    };
    row_split(ui, Some(ic::ARROWS_OUT_SIMPLE), t!("Size"), share, |ui| {
        length(ui, &mut l.size[0], 0.02, MAX_SIZE, t!("Width"));
        length(ui, &mut l.size[1], 0.02, MAX_SIZE, t!("Height"));
    });
    row_split(ui, Some(ic::ARROWS_OUT_CARDINAL), t!("Position"), share, |ui| {
        length(ui, &mut l.position.x, -20.0, 20.0, t!("Along the crankshaft, from the centre of the engine"));
        length(ui, &mut l.position.y, -20.0, 20.0, t!("Sideways, from the centre of the engine"));
        length(ui, &mut l.position.z, -20.0, 20.0, t!("Up, from the centre of the engine"));
    });
    row_split(ui, Some(ic::ARROWS_CLOCKWISE), t!("Orientation"), share, |ui| {
        ui.add(num_field(&mut l.yaw_deg).range(-360.0..=360.0).speed(0.5).max_decimals(0).suffix("°")).on_hover_text(t!("Azimuth"));
        ui.add(num_field(&mut l.pitch_deg).range(-90.0..=90.0).speed(0.5).max_decimals(0).suffix("°")).on_hover_text(t!("Tilt"));
        ui.add(num_field(&mut l.roll_deg).range(-180.0..=180.0).speed(0.5).max_decimals(0).suffix("°")).on_hover_text(t!("Turn on itself"));
        if ui.button(ic::CROSSHAIR).on_hover_text(t!("Turn it towards the engine")).clicked() {
            l.aim(Vec3::ZERO);
        }
    });
    row_split(ui, Some(ic::LIGHTBULB), t!("Intensity"), share, |ui| {
        let area = stage.radius * stage.radius;
        let mut lm = l.power * area;
        if ui.add(slider(&mut lm, 100.0 * area..=1.0e6 * area).logarithmic(true).max_decimals(0).suffix(" lm")).on_hover_text(t!("Total light, whatever the size. With metered exposure the image does not get brighter when every light grows alike.")).changed() {
            l.power = lm / area;
        }
    });
    row_split(ui, Some(ic::THERMOMETER), t!("Colour"), share, |ui| {
        let warm = matches!(l.tint, Tint::Kelvin(_));
        if ui.selectable_label(warm, t!("Temperature")).clicked() && !warm {
            l.tint = Tint::Kelvin(5600.0);
        }
        if ui.selectable_label(!warm, t!("Free (colour)")).clicked() && warm {
            let c = l.tint.unit();
            let m = c[0].max(c[1]).max(c[2]);
            l.tint = Tint::Colour(c.map(|v| v / m));
        }
        match &mut l.tint {
            Tint::Kelvin(k) => {
                ui.add(slider(k, 1800.0..=12_000.0).max_decimals(0).suffix(" K")).on_hover_text(t!("3200 K: tungsten; 5600 K: daylight; above: bluer"));
            }
            Tint::Colour(c) => {
                let mut x = *c;
                if ui.color_edit_button_rgb(&mut x).changed() {
                    *c = x;
                }
            }
        }
    });
    row_split(ui, Some(ic::DROP_HALF), t!("Softness"), share, |ui| {
        ui.add(slider(&mut l.softness, 0.0..=1.0)).on_hover_text(t!("Fades the edges of the soft box, in reflections too. The softness of the shadows comes above all from its size."));
    });
    row_with(ui, Some(ic::CAMERA), t!("In the image"), |ui| {
        ui.checkbox(&mut l.visible, t!("seen by the camera, and not only in reflections"));
    });
}

#[cfg(test)]
mod tests {
    use super::*;

    fn set() -> (Stage, Camera, Screen) {
        let stage = Stage { centre: Vec3::new(0.1, 0.0, 0.2), radius: 0.3 };
        let camera = Camera { position: Vec3::new(1.0, 1.5, 0.8), target: stage.centre, ..Camera::default() };
        (stage, camera, Screen::new(Rect::from_min_size(Pos2::new(50.0, 20.0), Vec2::new(800.0, 500.0)), camera))
    }

    /// Every handle follows the mouse: the part held ends up under it.
    #[test]
    fn handles_follow_the_mouse() {
        let (stage, camera, s) = set();
        let l = beside(&camera);
        let world = |l: &Light| stage.centre + l.position * stage.radius;
        let d = Vec2::new(12.0, -7.0);
        let near = |a: Option<Pos2>, b: Pos2, tol: f32| assert!(a.unwrap().distance(b) < tol, "{a:?} {b:?}");
        let c = s.point(world(&l)).unwrap();
        near(s.point(world(&moved(&l, Part::Centre, stage, &s, d, c + d))), c + d, 0.5);
        let a = s.point(beam_end(&l, stage)).unwrap();
        near(s.point(beam_end(&moved(&l, Part::Aim, stage, &s, d, a + d), stage)), a + d, 0.5);
        let tip = |l: &Light| {
            let (r, u, _) = l.axes();
            s.point(world(l) + (r * l.size[0] + u * l.size[1]) * 0.5 * stage.radius)
        };
        let e = tip(&l).unwrap();
        near(tip(&moved(&l, Part::Corner, stage, &s, d, e + d)), e + d, 0.5);
        // Along an arrow only its own coordinate changes.
        let m = moved(&l, Part::Axis(2), stage, &s, d, c + d);
        assert!(m.position.z > l.position.z && m.position.truncate() == l.position.truncate());
    }

    #[test]
    fn a_new_light_is_in_the_image_and_lights_the_engine() {
        let (stage, _, _) = set();
        for yaw in [0.0, 2.0, 4.0] {
            let mut o = render3d::Orbit { yaw, ..Default::default() };
            o.frame(stage.centre - Vec3::splat(0.17 * 1.35), stage.centre + Vec3::splat(0.17 * 1.35));
            let s = Screen::new(Rect::from_min_size(Pos2::ZERO, Vec2::new(1280.0, 720.0)), o.camera());
            let l = beside(&o.camera());
            assert!(s.rect.contains(s.point(stage.centre + l.position * stage.radius).unwrap()));
            assert!(l.at_centre().length() > 100.0);
        }
    }
}
