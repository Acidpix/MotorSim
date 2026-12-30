//! Blueprint sheets of the configuration workspace: one x-ray style technical drawing per settings
//! category, drawn from the engine configuration itself (bore, stroke, rod, valve layout, lift laws,
//! duct network…). The part that the hovered or edited parameter changes is highlighted.
//!
//! The sheets are also editors. Every value printed with [`Sheet::val`] can be dragged sideways,
//! clicked and typed; shapes that stand for a value carry a [`Handle`] to drag. Parameters that a
//! drawing does not show are listed in the lower left corner, so that a sheet always gives access to
//! its whole category.
//!
//! The drawings are explanatory: proportions come from the configuration where it defines them
//! (cylinder, crank, valves, lift curves, ducts); the shapes of parts the simulation does not model
//! in detail (head casting, carburettor body, starter motor) are schematic.

use sim_core::{t, tf};
use std::cell::RefCell;
use std::f32::consts::{FRAC_PI_2, PI, TAU};
use std::rc::Rc;
use std::sync::Arc;

use eframe::egui::{self, Align2, Color32, Pos2, Rect, Shape, Stroke, epaint::TextShape, pos2, vec2};
use sim_core::engine::config::EngineConfig;
use sim_core::engine::ducts::{DuctLink, DuctOwner, DuctSystem, PerforateTarget, PortRef};
use sim_core::flow::face::End;
use sim_core::flow::valve::ValveKind;
use sim_core::params::{self, ParamSpec};

use crate::theme::{Slot, bad, color, good, mix};

/// Sheet background.
pub(crate) fn paper() -> Color32 {
    color(Slot::SheetBg)
}
/// Ordinary line work.
pub(crate) fn ink() -> Color32 {
    color(Slot::SheetInk)
}
/// Dimension lines and secondary text.
fn dim_ink() -> Color32 {
    mix(color(Slot::SheetInk), color(Slot::SheetBg), 0.28)
}
/// Highlight of the zone changed by the active parameter.
pub(crate) fn hot_ink() -> Color32 {
    color(Slot::SheetHot)
}

/// The parameter whose zone is highlighted, with a strength in 0..1 (fades after the last touch).
#[derive(Debug, Clone, Copy)]
pub struct Highlight<'a> {
    /// Parameter id (registry id).
    pub id: &'a str,
    /// 1 while touched, then fading to 0.
    pub strength: f32,
}

/// A value printed on the sheet.
struct Hit {
    rect: Rect,
    id: String,
}

/// Pointer position on the screen → parameter values (SI).
type DragMap = Arc<dyn Fn(Pos2) -> Vec<(String, f64)> + Send + Sync>;

/// A point of the drawing that can be dragged to change parameters.
struct Handle {
    pos: Pos2,
    /// Grab radius, px.
    r: f32,
    /// Parameter highlighted while hovered.
    id: String,
    map: DragMap,
}

/// State of the edit in progress, kept while the mouse button is down. Values are computed from the
/// configuration and the map of the moment the drag began: nothing the drag itself changes feeds back.
#[derive(Clone)]
struct Drag {
    /// Which value or handle is dragged.
    key: egui::Id,
    map: DragMap,
    base: Arc<EngineConfig>,
    /// View of the sheet, frozen during the drag.
    bounds: [f32; 4],
}

/// Drawing context: world coordinates in millimetres (y up) mapped to the screen.
struct Sheet<'a> {
    /// Shapes only, without names or values: a small preview.
    quiet: bool,
    p: egui::Painter,
    origin: Pos2,
    k: f32,
    hl: Option<Highlight<'a>>,
    t: f32,
    cfg: &'a EngineConfig,
    specs: Rc<Vec<ParamSpec>>,
    /// Values formatted by `val` and not printed yet: (parameter, text).
    pending: RefCell<Vec<(String, String)>>,
    hits: Rc<RefCell<Vec<Hit>>>,
    handles: Rc<RefCell<Vec<Handle>>>,
}

impl<'a> Sheet<'a> {
    /// The same sheet with the world origin moved to (x, y).
    fn shifted(&self, x: f32, y: f32) -> Sheet<'a> {
        Sheet { quiet: self.quiet, p: self.p.clone(), origin: self.s(x, y), k: self.k, hl: self.hl, t: self.t, cfg: self.cfg, specs: self.specs.clone(), pending: RefCell::default(), hits: self.hits.clone(), handles: self.handles.clone() }
    }

    fn s(&self, x: f32, y: f32) -> Pos2 {
        pos2(self.origin.x + x * self.k, self.origin.y - y * self.k)
    }

    fn sv(&self, v: [f32; 2]) -> Pos2 {
        self.s(v[0], v[1])
    }

    /// True when the highlighted parameter belongs to `ids` (exact id or id prefix).
    fn on(&self, ids: &[&str]) -> bool {
        self.hl.is_some_and(|h| h.strength > 0.0 && ids.iter().any(|i| h.id == *i || h.id.starts_with(i)))
    }

    /// Pulsing highlight colour and glow alpha.
    fn hot(&self) -> (Color32, f32) {
        let s = self.hl.map(|h| h.strength).unwrap_or(0.0);
        let pulse = 0.75 + 0.25 * (self.t * 5.0).sin();
        (hot_ink().gamma_multiply(s.max(0.35)), s * pulse)
    }

    /// Line work of a zone: glow and bright stroke when highlighted, thin x-ray ink otherwise.
    fn path(&self, pts: Vec<Pos2>, closed: bool, ids: &[&str]) {
        let mk = |pts: Vec<Pos2>, st: Stroke| if closed { Shape::closed_line(pts, st) } else { Shape::line(pts, st) };
        if self.on(ids) {
            let (c, g) = self.hot();
            self.p.add(mk(pts.clone(), Stroke::new(7.0_f32, hot_ink().gamma_multiply(0.22 * g))));
            self.p.add(mk(pts, Stroke::new(2.2_f32, c)));
        } else {
            self.p.add(mk(pts.clone(), Stroke::new(3.0_f32, ink().gamma_multiply(0.10))));
            self.p.add(mk(pts, Stroke::new(1.2_f32, ink())));
        }
    }

    fn poly(&self, pts: &[[f32; 2]], closed: bool, ids: &[&str]) {
        self.path(pts.iter().map(|v| self.sv(*v)).collect(), closed, ids);
    }

    /// Translucent fill of a convex region (x-ray density), stronger when highlighted.
    fn fill(&self, pts: &[[f32; 2]], ids: &[&str], density: f32) {
        let pts: Vec<Pos2> = pts.iter().map(|v| self.sv(*v)).collect();
        let col = if self.on(ids) { hot_ink().gamma_multiply(0.20 * self.hot().1.max(0.4)) } else { ink().gamma_multiply(density) };
        self.p.add(Shape::convex_polygon(pts, col, Stroke::NONE));
    }

    fn rect(&self, x0: f32, y0: f32, x1: f32, y1: f32, ids: &[&str], density: f32) {
        let r = [[x0, y0], [x1, y0], [x1, y1], [x0, y1]];
        if density > 0.0 {
            self.fill(&r, ids, density);
        }
        self.poly(&r, true, ids);
    }

    fn circle(&self, x: f32, y: f32, r: f32, ids: &[&str], density: f32) {
        let pts: Vec<[f32; 2]> = (0..64).map(|i| i as f32 / 64.0 * TAU).map(|a| [x + r * a.cos(), y + r * a.sin()]).collect();
        if density > 0.0 {
            self.fill(&pts, ids, density);
        }
        self.poly(&pts, true, ids);
    }

    fn arc(&self, x: f32, y: f32, r: f32, a0: f32, a1: f32, ids: &[&str]) {
        let n = ((a1 - a0).abs() / 0.05).ceil().max(2.0) as usize;
        let pts: Vec<[f32; 2]> = (0..=n).map(|i| a0 + (a1 - a0) * i as f32 / n as f32).map(|a| [x + r * a.cos(), y + r * a.sin()]).collect();
        self.poly(&pts, false, ids);
    }

    fn dashed(&self, a: [f32; 2], b: [f32; 2], ids: &[&str]) {
        let col = if self.on(ids) { self.hot().0 } else { dim_ink().gamma_multiply(0.8) };
        self.p.extend(Shape::dashed_line(&[self.sv(a), self.sv(b)], Stroke::new(1.0_f32, col), 6.0, 4.0));
    }

    /// Text at a world point.
    fn text(&self, x: f32, y: f32, align: Align2, text: impl ToString, ids: &[&str], size: f32) {
        let col = if self.on(ids) { self.hot().0 } else { dim_ink() };
        self.label(self.s(x, y), align, &text.to_string(), size, col);
    }

    /// Prints a text at a screen point and registers the values it contains.
    /// Name of an element, above it.
    fn name(&self, at: Pos2, name: &str, col: Color32) {
        if !self.quiet {
            self.p.text(at, Align2::CENTER_BOTTOM, name, crate::theme::mono(11.0), col);
        }
    }

    fn label(&self, pos: Pos2, align: Align2, text: &str, size: f32, col: Color32) {
        if self.quiet {
            return;
        }
        let r = self.p.text(pos, align, text, crate::theme::mono(size), col);
        let cw = r.width() / text.chars().count().max(1) as f32;
        for (id, v) in self.pending.take() {
            // Monospace: the value's rectangle follows from its position in the text.
            let Some(at) = text.find(&v) else { continue };
            let x0 = r.min.x + text[..at].chars().count() as f32 * cw;
            let rect = Rect::from_min_max(pos2(x0, r.min.y), pos2(x0 + v.chars().count() as f32 * cw, r.max.y));
            self.hits.borrow_mut().push(Hit { rect, id });
        }
    }

    /// A handle at a world point; `f` maps a world point to the value (SI) of `id`.
    fn handle(&self, x: f32, y: f32, id: &str, f: impl Fn(f32, f32) -> f64 + Send + Sync + 'static) {
        let name = id.to_string();
        self.handle_at(self.s(x, y), 6.0, id, self.world(move |x, y| vec![(name.clone(), f(x, y))]));
    }

    fn handle_at(&self, pos: Pos2, r: f32, id: &str, map: DragMap) {
        if self.specs.iter().any(|s| s.id == id) {
            self.handles.borrow_mut().push(Handle { pos, r, id: id.into(), map });
        }
    }

    /// Turns a map of world points (mm) into a map of screen points for the current view.
    fn world(&self, f: impl Fn(f32, f32) -> Vec<(String, f64)> + Send + Sync + 'static) -> DragMap {
        let (o, k) = (self.origin, self.k);
        Arc::new(move |p: Pos2| f((p.x - o.x) / k, (o.y - p.y) / k))
    }

    /// Dimension between two world points, offset perpendicular by `off` mm, with its value.
    fn dim(&self, a: [f32; 2], b: [f32; 2], off: f32, label: &str, ids: &[&str]) {
        let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
        let len = (dx * dx + dy * dy).sqrt().max(1e-6);
        let (nx, ny) = (-dy / len * off, dx / len * off);
        let (a2, b2) = ([a[0] + nx, a[1] + ny], [b[0] + nx, b[1] + ny]);
        let hot = self.on(ids);
        let col = if hot { self.hot().0 } else { dim_ink() };
        let st = Stroke::new(if hot { 1.8 } else { 1.0_f32 }, col);
        let ext = |p: [f32; 2], q: [f32; 2]| {
            let e = off.signum() * 2.0;
            let (ux, uy) = (nx / off.abs().max(1e-6), ny / off.abs().max(1e-6));
            self.p.line_segment([self.s(p[0] + ux * 0.8, p[1] + uy * 0.8), self.s(q[0] + ux * e.abs(), q[1] + uy * e.abs())], Stroke::new(0.8_f32, col));
        };
        ext(a, a2);
        ext(b, b2);
        let (sa, sb) = (self.sv(a2), self.sv(b2));
        self.p.line_segment([sa, sb], st);
        let dir = (sb - sa).normalized();
        let perp = vec2(-dir.y, dir.x);
        for (tip, d) in [(sa, dir), (sb, -dir)] {
            self.p.add(Shape::convex_polygon(vec![tip, tip + d * 9.0 + perp * 3.0, tip + d * 9.0 - perp * 3.0], col, Stroke::NONE));
        }
        // Label centred on the dimension line, rotated along it (kept upright).
        let mut ang = dir.y.atan2(dir.x);
        if ang > FRAC_PI_2 || ang < -FRAC_PI_2 {
            ang += PI;
        }
        let font = crate::theme::mono(if hot { 13.0 } else { 11.5 });
        let galley = self.p.layout_no_wrap(label.to_string(), font, col);
        let mid = sa + (sb - sa) * 0.5;
        let (c, s) = (ang.cos(), ang.sin());
        let half = galley.size() * 0.5;
        // Top-left corner so that the rotated text is centred just above the line.
        let lift = 3.0 + half.y;
        let centre = mid + vec2(s, -c) * lift;
        let pos = centre - vec2(c * half.x - s * half.y, s * half.x + c * half.y);
        if hot {
            let bg = Rect::from_center_size(centre, galley.size() + vec2(8.0, 4.0));
            if ang.abs() < 0.01 {
                self.p.rect_filled(bg, 3.0, paper().gamma_multiply(0.9));
            }
        }
        // Box around the rotated text.
        let box_ = vec2(half.x * c.abs() + half.y * s.abs(), half.x * s.abs() + half.y * c.abs()) * 2.0;
        self.p.add(TextShape::new(pos, galley, col).with_angle(ang));
        for (id, _) in self.pending.take() {
            self.hits.borrow_mut().push(Hit { rect: Rect::from_center_size(centre, box_), id });
        }
    }

    /// Leader from a label to a point of the drawing.
    fn leader(&self, from: [f32; 2], to: [f32; 2], label: &str, ids: &[&str]) {
        let col = if self.on(ids) { self.hot().0 } else { dim_ink() };
        let (a, b) = (self.sv(from), self.sv(to));
        self.p.line_segment([a, b], Stroke::new(0.8_f32, col));
        self.p.circle_filled(b, 2.2, col);
        let align = if b.x >= a.x { Align2::RIGHT_CENTER } else { Align2::LEFT_CENTER };
        let off = if b.x >= a.x { vec2(-4.0, 0.0) } else { vec2(4.0, 0.0) };
        self.label(a + off, align, label, if self.on(ids) { 13.0 } else { 11.5 }, col);
    }

    /// Current value of a parameter, formatted with its display unit. The next text printed on the
    /// sheet makes it editable.
    fn val(&self, id: &str) -> String {
        match (self.specs.iter().find(|s| s.id == id), params::get(self.cfg, id)) {
            (Some(s), Some(v)) => {
                let t = format_value(s, v);
                self.pending.borrow_mut().push((id.into(), t.clone()));
                t
            }
            _ => "—".into(),
        }
    }

    fn num(&self, id: &str) -> f64 {
        params::get(self.cfg, id).unwrap_or(0.0)
    }
}

/// On/off parameter (0 or 1).
pub(crate) fn is_switch(s: &ParamSpec) -> bool {
    s.integer && s.min == 0.0 && s.max == 1.0 && s.choices.is_empty()
}

/// Name of the value of a choice.
pub(crate) fn choice_name(s: &ParamSpec, si: f64) -> &'static str {
    s.choices.get((si - s.min).round().max(0.0) as usize).copied().unwrap_or("—")
}

/// Parameter that rebuilds the engine's architecture at each change: chosen or typed, never dragged.
fn is_structural(s: &ParamSpec) -> bool {
    !s.choices.is_empty() || s.id == "engine.cylinders"
}

/// Decimals shown for a display value.
fn decimals(s: &ParamSpec, d: f64) -> usize {
    if s.integer || d.abs() >= 100.0 { 0 } else if d.abs() >= 10.0 { 1 } else { 2 }
}

fn format_value(s: &ParamSpec, si: f64) -> String {
    if !s.choices.is_empty() {
        return choice_name(s, si).into();
    }
    if is_switch(s) {
        return if si >= 0.5 { t!("yes") } else { t!("no") }.into();
    }
    let d = s.to_display(si);
    let num = format!("{d:.*}", decimals(s, d));
    if s.unit.is_empty() { num } else { format!("{num} {}", s.unit) }
}

/// Something the user did on a sheet.
#[derive(Debug, Clone)]
pub enum SheetAction {
    /// The wizard of duct plans is asked for.
    Wizard,
    /// A parameter zone is hovered (highlight it like a hovered settings row).
    Touch(String),
    /// New parameter values (SI), already checked. A drag gives the configuration it started from:
    /// the values apply to it, so that intermediate positions leave no trace.
    Set {
        /// Parameter ids and values.
        values: Vec<(String, f64)>,
        /// Configuration at the start of the drag.
        base: Option<Arc<EngineConfig>>,
    },
    /// A change of the duct network, for every cylinder or one.
    Ducts(crate::duct_edit::DuctCommand, bool),
}

/// Draws the sheet of a settings category into the remaining space of `ui`. `cylinder` restricts the
/// duct sheet to the path of one cylinder.
pub fn sheet(ui: &mut egui::Ui, cfg: &EngineConfig, group: &str, hl: Option<Highlight>, time: f64, cylinder: Option<usize>) -> Option<SheetAction> {
    let rect = ui.available_rect_before_wrap();
    ui.allocate_rect(rect, egui::Sense::hover());
    let p = ui.painter_at(rect);
    background(&p, rect);
    let t = time as f32;
    // World extents of the drawing (mm), fitted into the sheet with a margin.
    let (mut bounds, draw): ([f32; 4], fn(&Sheet)) = match group {
        "Architecture" => ([-215.0, 228.0, -132.0, 130.0], architecture),
        "Calculateur" => ([-212.0, 212.0, -134.0, 100.0], control_unit),
        "Géométrie" => (geometry_bounds(cfg), geometry),
        "Distribution" => (distribution_bounds(cfg), distribution),
        "Allumage" => (ignition_bounds(cfg), ignition),
        "Carburant" if cfg.fuel_system.delivers() => ([-200.0, 200.0, -326.0, 128.0], fuel_sheet),
        "Carburant" => ([-200.0, 200.0, -108.0, 128.0], intake),
        "Diesel" => ([-160.0, 260.0, -70.0, 110.0], diesel),
        "Démarreur" => ([-150.0, 235.0, -95.0, 100.0], starter),
        "Inertie" => ([-140.0, 140.0, -90.0, 90.0], inertia),
        "Thermique" => ([-170.0, 170.0, -90.0, 110.0], thermal),
        "Deux temps" => (geometry_bounds(cfg), two_stroke),
        _ => ([-140.0, 140.0, -80.0, 90.0], generic),
    };
    let drag_id = egui::Id::unique("sheet_drag");
    let mut drag: Option<Drag> = ui.data(|d| d.get_temp(drag_id));
    if drag.is_some() && !ui.input(|i| i.pointer.any_down() || i.pointer.any_released()) {
        ui.data_mut(|d| d.remove::<Drag>(drag_id));
        drag = None;
    }
    if let Some(d) = &drag {
        bounds = d.bounds;
    }
    // Parameters the drawing does not show (found on the previous frame), listed bottom left.
    let list_id = egui::Id::unique(("sheet_list", group));
    let listed: Vec<String> = ui.data(|d| d.get_temp(list_id)).unwrap_or_default();
    let specs = Rc::new(params::registry(cfg));
    let block_w = title_block(&p, rect, group, cylinder.filter(|_| group == "Conduits").map(|c| tf!("cylinder {}", c + 1)));
    let chips = chip_rows(&p, cfg, &specs, &listed, rect.width() - block_w - 60.0);
    let foot = 34.0f32.max(chips.len() as f32 * CHIP_H + 6.0);
    let area = Rect::from_min_max(rect.min + vec2(18.0, 18.0), rect.max - vec2(18.0, 18.0 + foot));
    let (w, h) = (bounds[1] - bounds[0], bounds[3] - bounds[2]);
    let k = (area.width() / w).min(area.height() / h).max(0.05);
    let cx = (bounds[0] + bounds[1]) * 0.5;
    let cy = (bounds[2] + bounds[3]) * 0.5;
    let origin = pos2(area.center().x - cx * k, area.center().y + cy * k);
    let sh = Sheet { quiet: false, p: p.clone(), origin, k, hl, t, cfg, specs: specs.clone(), pending: RefCell::default(), hits: Rc::default(), handles: Rc::default() };
    let mut places = crate::duct_sheet::Places::new();
    if group == "Conduits" {
        // Room for the commands at the top.
        ducts(&sh, area.with_min_y(area.min.y + 48.0), cfg, cylinder, &mut places);
        crate::duct_sheet::pick(ui, &sh.p, &places);
    } else {
        draw(&sh);
    }
    let shown: Vec<String> = sh.hits.borrow().iter().map(|h| h.id.clone()).chain(sh.handles.borrow().iter().map(|h| h.id.clone())).collect();
    let missing: Vec<String> = specs.iter().filter(|s| s.group == group && !shown.contains(&s.id) && !s.id.starts_with("plug.") && !(group == "Conduits" && crate::duct_sheet::in_panel(&s.id))).filter(|_| cylinder.is_none() || group != "Conduits").map(|s| s.id.clone()).collect();
    if missing != listed {
        ui.data_mut(|d| d.insert_temp(list_id, missing));
        ui.ctx().request_repaint();
    }
    let mut y = rect.max.y - 12.0 - chips.len() as f32 * CHIP_H;
    for row in &chips {
        let mut x = rect.min.x + 16.0;
        for (id, name, w) in row {
            sh.pending.take();
            let v = sh.val(id);
            let col = if sh.on(&[id.as_str()]) { sh.hot().0 } else { dim_ink() };
            sh.label(pos2(x, y), Align2::LEFT_TOP, &tf!("{name}: {v}"), 10.5, col);
            x += w;
        }
        y += CHIP_H;
    }
    #[cfg(test)]
    ui.data_mut(|d| {
        let v: Vec<(String, Pos2, bool)> = sh.hits.borrow().iter().map(|h| (h.id.clone(), h.rect.center(), true)).chain(sh.handles.borrow().iter().map(|h| (h.id.clone(), h.pos, false))).collect();
        d.insert_temp(egui::Id::unique("sheet_targets"), v);
        let m: Vec<(String, Pos2, DragMap)> = sh.handles.borrow().iter().map(|h| (h.id.clone(), h.pos, h.map.clone())).collect();
        d.insert_temp(egui::Id::unique("sheet_maps"), m);
    });
    let mut action = edit(ui, &sh, rect, bounds, drag, drag_id);
    if group == "Conduits" {
        action = crate::duct_sheet::panel(ui, cfg, rect, &places).or_else(|| crate::duct_sheet::toolbar(ui, cfg, rect)).or(action);
    }
    crate::layout::round_corners(&p, rect, 8.0);
    action
}

/// The duct sheet of an engine that is not the running one, to look at only: nothing on it can be clicked or
/// dragged.
pub fn duct_preview(ui: &mut egui::Ui, cfg: &EngineConfig, size: egui::Vec2) {
    let (rect, _) = ui.allocate_exact_size(size, egui::Sense::hover());
    let p = ui.painter_at(rect);
    background(&p, rect);
    let specs = Rc::new(params::registry(cfg));
    let sh = Sheet { quiet: true, p: p.clone(), origin: rect.center(), k: 1.0, hl: None, t: 0.0, cfg, specs, pending: RefCell::default(), hits: Rc::default(), handles: Rc::default() };
    // The path of one cylinder for large engines, as on the sheet.
    let cylinder = (cfg.cylinders.len() > 4).then_some(0);
    ducts(&sh, rect.shrink(14.0), cfg, cylinder, &mut crate::duct_sheet::Places::new());
    crate::layout::round_corners(&p, rect, 8.0);
}

/// Row height of the list of parameters without a drawing.
const CHIP_H: f32 = 17.0;

/// Splits the listed parameters into rows of `width` px: (id, short name, advance).
fn chip_rows(p: &egui::Painter, cfg: &EngineConfig, specs: &[ParamSpec], ids: &[String], width: f32) -> Vec<Vec<(String, String, f32)>> {
    let cw = p.layout_no_wrap("0".into(), crate::theme::mono(10.5), ink()).size().x;
    let mut rows: Vec<Vec<(String, String, f32)>> = Vec::new();
    let mut x = f32::INFINITY;
    for id in ids {
        let (Some(s), Some(v)) = (specs.iter().find(|s| s.id == *id), params::get(cfg, id)) else { continue };
        let name = s.label.replace(" (0/1)", "");
        let w = (name.chars().count() + format_value(s, v).chars().count() + 6) as f32 * cw;
        if x + w > width {
            rows.push(Vec::new());
            x = 0.0;
        }
        x += w;
        if let Some(r) = rows.last_mut() {
            r.push((id.clone(), name, w));
        }
    }
    rows
}

/// Bounds and rounds the values, then checks that the configuration accepts them together.
fn check(cfg: &EngineConfig, specs: &[ParamSpec], mut values: Vec<(String, f64)>) -> Result<Vec<(String, f64)>, String> {
    // A dragged plug or injector goes to the free place nearest to the pointer, not rounded: it could end up
    // taken again.
    if params::snap_hole(cfg, &mut values) {
        params::set_all(&mut cfg.clone(), &values).map_err(|(_, e)| e)?;
        return Ok(values);
    }
    let mut trial = cfg.clone();
    let mut out = Vec::new();
    for (id, v) in values {
        let s = specs.iter().find(|s| s.id == id).ok_or_else(|| tf!("unknown parameter: {id}"))?;
        if !v.is_finite() {
            return Err(t!("unreadable value").into());
        }
        // Rounded to what the sheet prints.
        let d = s.to_display(s.clamp(v));
        let m = 10f64.powi(decimals(s, d) as i32);
        let v = s.clamp(s.from_display((d * m).round() / m));
        params::set(&mut trial, &id, v)?;
        out.push((id, v));
    }
    Ok(out)
}

/// Typing in progress: parameter, text, and whether the field still has to take the focus.
#[derive(Clone)]
struct Typing {
    id: String,
    text: String,
    fresh: bool,
    at: Pos2,
}

/// Values and handles under the pointer: drag, click to type, click to switch.
fn edit(ui: &mut egui::Ui, sh: &Sheet, rect: Rect, bounds: [f32; 4], drag: Option<Drag>, drag_id: egui::Id) -> Option<SheetAction> {
    let mut action = None;
    let typing_id = egui::Id::unique("sheet_typing");
    let mut typing: Option<Typing> = ui.data(|d| d.get_temp(typing_id));
    let pointer = ui.input(|i| i.pointer.interact_pos());
    let start = |key: egui::Id, map: DragMap| Drag { key, map, base: Arc::new(sh.cfg.clone()), bounds };
    let mut drag = drag;
    // Applies the drag `d` at the pointer: the checked values, or the refusal shown next to it.
    let pull = |d: &Drag, action: &mut Option<SheetAction>| {
        let Some(p) = pointer else { return };
        match check(&d.base, &sh.specs, (d.map)(p)) {
            Ok(values) => {
                let txt: Vec<String> = values.iter().filter_map(|(id, v)| sh.specs.iter().find(|s| s.id == *id).map(|s| format_value(s, *v))).collect();
                tag(&sh.p, rect, p, &txt.join(" · "), good());
                *action = Some(SheetAction::Set { values, base: Some(d.base.clone()) });
            }
            Err(e) => {
                sh.p.circle_stroke(p, 9.0, Stroke::new(2.0_f32, bad()));
                tag(&sh.p, rect, p, &e, bad());
            }
        }
    };
    for (n, h) in sh.handles.borrow().iter().enumerate() {
        let key = egui::Id::unique(("sheet_handle", &h.id, n));
        let resp = ui.interact(Rect::from_center_size(h.pos, vec2(2.0, 2.0) * (h.r + 4.0)).intersect(rect), key, egui::Sense::drag());
        let active = drag.as_ref().is_some_and(|d| d.key == key);
        if resp.hovered() || active {
            ui.ctx().set_cursor_icon(if active { egui::CursorIcon::Grabbing } else { egui::CursorIcon::Grab });
            action = Some(SheetAction::Touch(h.id.clone()));
        }
        let big = resp.hovered() || active;
        if h.r < 10.0 {
            sh.p.circle(h.pos, if big { 6.0 } else { 0.7 * h.r }, if big { hot_ink() } else { paper() }, Stroke::new(1.6_f32, hot_ink()));
        } else if big {
            sh.p.circle_stroke(h.pos, h.r + 2.0, Stroke::new(1.6_f32, hot_ink()));
        }
        if resp.drag_started() {
            // Keep the distance between the pointer and the handle.
            let off = h.pos - ui.input(|i| i.pointer.press_origin()).unwrap_or(h.pos);
            let map = h.map.clone();
            drag = Some(start(key, Arc::new(move |p| map(p + off))));
        }
        if resp.dragged() {
            if let Some(d) = drag.as_ref().filter(|d| d.key == key) {
                pull(d, &mut action);
            }
        }
    }
    for (i, h) in sh.hits.borrow().iter().enumerate() {
        let Some(s) = sh.specs.iter().find(|s| s.id == h.id) else { continue };
        let key = egui::Id::unique(("sheet_value", &h.id, i));
        let r = h.rect.expand2(vec2(3.0, 2.0)).intersect(rect);
        let switch = is_switch(s) || !s.choices.is_empty();
        let resp = ui.interact(r, key, if switch || is_structural(s) { egui::Sense::click() } else { egui::Sense::click_and_drag() });
        let active = drag.as_ref().is_some_and(|d| d.key == key);
        let faint = if resp.hovered() || active { hot_ink() } else { ink().gamma_multiply(0.35) };
        sh.p.line_segment([r.left_bottom(), r.right_bottom()], Stroke::new(1.0_f32, faint));
        if resp.hovered() || active {
            sh.p.rect_filled(r, 3.0, hot_ink().gamma_multiply(0.16));
            ui.ctx().set_cursor_icon(if switch || is_structural(s) { egui::CursorIcon::PointingHand } else { egui::CursorIcon::ResizeHorizontal });
            action = Some(SheetAction::Touch(h.id.clone()));
        }
        let v0 = params::get(sh.cfg, &h.id).unwrap_or(0.0);
        if resp.drag_started() {
            let origin = ui.input(|i| i.pointer.press_origin()).unwrap_or(r.center());
            let per_px = if s.integer { 1.0 / 14.0 } else { (s.max - s.min) / 500.0 };
            let id = h.id.clone();
            drag = Some(start(key, Arc::new(move |p: Pos2| vec![(id.clone(), v0 + (p.x - origin.x) as f64 * per_px)])));
        }
        if resp.dragged() {
            if let Some(d) = drag.as_ref().filter(|d| d.key == key) {
                pull(d, &mut action);
            }
        }
        if resp.clicked() {
            if !s.choices.is_empty() {
                // Next choice this engine accepts.
                let n = s.choices.len();
                let next = (1..n).map(|k| s.min + ((v0 - s.min).round() as usize + k).rem_euclid(n) as f64).find(|v| params::set(&mut sh.cfg.clone(), &h.id, *v).is_ok());
                action = next.map(|v| SheetAction::Set { values: vec![(h.id.clone(), v)], base: None }).or(action);
            } else if switch {
                action = Some(SheetAction::Set { values: vec![(h.id.clone(), 1.0 - v0.round())], base: None });
            } else {
                let d = s.to_display(v0);
                typing = Some(Typing { id: h.id.clone(), text: format!("{d:.*}", decimals(s, d)), fresh: true, at: r.left_top() });
            }
        }
        if !ui.ctx().dragged_id().is_some_and(|d| d == key) {
            resp.on_hover_text(if switch { tf!("{}\nClick to change.", s.label) } else if is_structural(s) { tf!("{}\nClick to type a value.", s.label) } else { tf!("{}\nDrag left or right, or click to type a value.", s.label) });
        }
    }
    match &drag {
        Some(d) => ui.data_mut(|m| {
            m.insert_temp(drag_id, d.clone());
        }),
        None => ui.data_mut(|m| m.remove::<Drag>(drag_id)),
    }
    // Field to type a value: Enter or a click elsewhere applies, Escape cancels.
    if let Some(mut t) = typing.take() {
        let spec = sh.specs.iter().find(|s| s.id == t.id);
        let mut keep = spec.is_some();
        if let Some(s) = spec {
            let at = pos2(t.at.x.min(rect.max.x - 190.0), t.at.y - 6.0);
            egui::Area::new(egui::Id::unique("sheet_field")).order(egui::Order::Foreground).fixed_pos(at).show(ui.ctx(), |ui| {
                egui::Frame::popup(ui.style()).inner_margin(egui::Margin::same(6)).show(ui, |ui| {
                    ui.horizontal(|ui| {
                        let resp = ui.add(egui::TextEdit::singleline(&mut t.text).desired_width(80.0));
                        ui.label(s.unit);
                        if t.fresh {
                            resp.request_focus();
                            t.fresh = false;
                            // Whole number selected: typing replaces it.
                            if let Some(mut st) = egui::TextEdit::load_state(ui.ctx(), resp.id) {
                                let end = egui::text::CCursor::new(t.text.chars().count());
                                st.cursor.set_char_range(Some(egui::text::CCursorRange::two(egui::text::CCursor::new(0), end)));
                                st.store(ui.ctx(), resp.id);
                            }
                        } else if resp.lost_focus() {
                            keep = false;
                            if !ui.input(|i| i.key_pressed(egui::Key::Escape)) {
                                if let Ok(d) = t.text.trim().replace(',', ".").parse::<f64>() {
                                    // Not checked here: the refusal is shown with the settings.
                                    action = Some(SheetAction::Set { values: vec![(t.id.clone(), s.clamp(s.from_display(d)))], base: None });
                                }
                            }
                        }
                    });
                });
            });
        }
        if keep {
            typing = Some(t);
        }
    }
    match typing {
        Some(t) => ui.data_mut(|m| {
            m.insert_temp(typing_id, t);
        }),
        None => ui.data_mut(|m| m.remove::<Typing>(typing_id)),
    }
    action
}

/// Small text box beside the pointer, kept inside the sheet.
fn tag(p: &egui::Painter, rect: Rect, at: Pos2, text: &str, col: Color32) {
    let g = p.layout(text.to_string(), crate::theme::mono(12.0), col, 320.0);
    let size = g.size() + vec2(12.0, 8.0);
    let x = (at.x + 14.0).min(rect.max.x - size.x - 4.0);
    let y = (at.y - size.y - 10.0).max(rect.min.y + 4.0);
    let r = Rect::from_min_size(pos2(x, y), size);
    p.rect(r, 6.0, paper(), Stroke::new(1.0_f32, col), egui::StrokeKind::Inside);
    p.galley(r.min + vec2(6.0, 4.0), g, col);
}

pub(crate) fn background(p: &egui::Painter, r: Rect) {
    p.rect_filled(r, 4.0, paper());
    let minor = 22.0;
    let mut x = r.min.x;
    let mut i = 0;
    while x < r.max.x {
        let a = if i % 5 == 0 { 0.13 } else { 0.05 };
        p.line_segment([pos2(x, r.min.y), pos2(x, r.max.y)], Stroke::new(1.0_f32, ink().gamma_multiply(a)));
        x += minor;
        i += 1;
    }
    let mut y = r.min.y;
    i = 0;
    while y < r.max.y {
        let a = if i % 5 == 0 { 0.13 } else { 0.05 };
        p.line_segment([pos2(r.min.x, y), pos2(r.max.x, y)], Stroke::new(1.0_f32, ink().gamma_multiply(a)));
        y += minor;
        i += 1;
    }
    p.rect_stroke(r.shrink(6.0), 2.0, Stroke::new(1.0_f32, ink().gamma_multiply(0.45)), egui::StrokeKind::Inside);
}

/// Draws the title block in the lower right corner and returns its width.
fn title_block(p: &egui::Painter, r: Rect, group: &str, note: Option<String>) -> f32 {
    // Width from the title so that long category names stay inside their cell.
    let title = format!("PISTONFORGE · {}", params::group_label(group).to_uppercase());
    let tw = p.layout_no_wrap(title.clone(), crate::theme::mono(12.0), ink()).size().x;
    let note = note.unwrap_or_else(|| t!("underlined values: adjustable").into());
    let nw = p.layout_no_wrap(note.clone(), crate::theme::mono(10.0), ink()).size().x;
    let w = (tw.max(nw) + 16.0).max(190.0);
    let b = Rect::from_min_max(pos2(r.max.x - w - 10.0, r.max.y - 44.0), pos2(r.max.x - 10.0, r.max.y - 10.0));
    p.rect_filled(b, 0.0, paper());
    p.rect_stroke(b, 0.0, Stroke::new(1.0_f32, ink().gamma_multiply(0.6)), egui::StrokeKind::Inside);
    p.text(b.min + vec2(8.0, 6.0), Align2::LEFT_TOP, title, crate::theme::mono(12.0), ink());
    p.text(b.min + vec2(8.0, 21.0), Align2::LEFT_TOP, note, crate::theme::mono(10.0), dim_ink());
    w + 10.0
}

// ---------------------------------------------------------------------------------------------
// Géométrie: cylinder, piston, rod and crank at a slowly turning crank angle.

/// Main dimensions of the slider-crank in mm: bore, stroke, rod, crank radius, piston compression
/// height (drawing proportion), clearance height of the equivalent flat chamber.
fn kin_mm(cfg: &EngineConfig) -> (f32, f32, f32, f32, f32, f32) {
    let b = cfg.kin.bore.si() as f32 * 1e3;
    let s = cfg.kin.stroke.si() as f32 * 1e3;
    let l = cfg.kin.rod_length.si() as f32 * 1e3;
    let hc = 0.42 * b; // piston crown above the pin, drawing proportion
    let clear = s / (cfg.kin.compression_ratio as f32 - 1.0).max(1.01);
    (b, s, l, s * 0.5, hc, clear)
}

fn geometry_bounds(cfg: &EngineConfig) -> [f32; 4] {
    let (b, _, l, r, hc, clear) = kin_mm(cfg);
    let top = r + l + hc + clear + 0.85 * b;
    [-1.45 * b - 60.0, 1.25 * b + 70.0, -1.45 * r - 20.0, top + 12.0]
}

/// Draws the cylinder, piston, rod and crank; returns the deck height (bottom of the head).
fn cylinder_section(sh: &Sheet, theta: f32, annotate: bool) -> f32 {
    let (b, s, l, r, hc, clear) = kin_mm(sh.cfg);
    let pin_y = r * theta.cos() + (l * l - (r * theta.sin()).powi(2)).max(0.0).sqrt();
    let top_tdc = r + l + hc;
    let deck = top_tdc + clear;
    let piston_top = pin_y + hc;
    let skirt = 0.72 * b;
    let wall = 0.09 * b;
    let liner_bottom = top_tdc - s - skirt * 0.55;
    let bore_ids: &[&str] = &["geometry.bore"];
    // Liner walls and the head.
    sh.rect(-b / 2.0 - wall, liner_bottom, -b / 2.0, deck, bore_ids, 0.10);
    sh.rect(b / 2.0, liner_bottom, b / 2.0 + wall, deck, bore_ids, 0.10);
    sh.rect(-b / 2.0 - wall - 6.0, deck, b / 2.0 + wall + 6.0, deck + 0.5 * b, &[], 0.05);
    // Clearance volume (equivalent flat chamber) at TDC.
    let cr_ids: &[&str] = &["geometry.compression_ratio"];
    sh.fill(&[[-b / 2.0, top_tdc], [b / 2.0, top_tdc], [b / 2.0, deck], [-b / 2.0, deck]], cr_ids, 0.04);
    sh.dashed([-b / 2.0, top_tdc], [b / 2.0, top_tdc], &["geometry.stroke", "geometry.compression_ratio"]);
    // Valves in the head (schematic).
    for (sx, kind) in [(-0.24f32, t!("INT")), (0.24, t!("EXH"))] {
        let x = sx * b;
        let hd = 0.17 * b;
        sh.poly(&[[x - hd, deck], [x + hd, deck], [x + 0.03 * b, deck + 0.12 * b], [x + 0.03 * b, deck + 0.5 * b], [x - 0.03 * b, deck + 0.5 * b], [x - 0.03 * b, deck + 0.12 * b]], true, &[]);
        if annotate {
            sh.text(x, deck + 0.53 * b, Align2::CENTER_BOTTOM, kind, &[], 10.5);
        }
    }
    // Piston with rings and pin.
    let pw = b * 0.985;
    // Domed crown: the roof line lowered by the space left above the dome.
    let dome_ids: &[&str] = &["chamber.dome_height"];
    let dome = sh.cfg.chamber.dome_top() as f32 * 1e3;
    let gap_top = sh.cfg.chamber.max_roof_height() as f32 * 1e3 - dome;
    if dome > 0.05 {
        let mut pts: Vec<[f32; 2]> = (0..=40)
            .map(|i| (i as f32 / 40.0 - 0.5) * pw)
            .map(|x| [x, piston_top + (sh.cfg.chamber.roof_height((x * 1e-3) as f64, 0.0) as f32 * 1e3 - gap_top).max(0.0)])
            .collect();
        pts.push([pw / 2.0, piston_top]);
        pts.insert(0, [-pw / 2.0, piston_top]);
        sh.fill(&pts, dome_ids, 0.16);
        sh.poly(&pts, false, dome_ids);
    }
    sh.rect(-pw / 2.0, piston_top - skirt, pw / 2.0, piston_top, &[], 0.16);
    for k in 1..=3 {
        let y = piston_top - k as f32 * 0.055 * b;
        sh.poly(&[[-pw / 2.0, y], [pw / 2.0, y]], false, &[]);
    }
    sh.circle(0.0, pin_y, 0.11 * b, &[], 0.2);
    // Rod from the pin to the crank pin.
    let crank_pin = [r * theta.sin(), r * theta.cos()];
    let rod_ids: &[&str] = &["geometry.rod_length"];
    let (dx, dy) = (crank_pin[0], crank_pin[1] - pin_y);
    let len = (dx * dx + dy * dy).sqrt().max(1e-3);
    let (nx, ny) = (-dy / len, dx / len);
    let (w1, w2) = (0.09 * b, 0.13 * b);
    sh.fill(&[[nx * w1, pin_y + ny * w1], [-nx * w1, pin_y - ny * w1], [crank_pin[0] - nx * w2, crank_pin[1] - ny * w2], [crank_pin[0] + nx * w2, crank_pin[1] + ny * w2]], rod_ids, 0.14);
    sh.poly(&[[nx * w1, pin_y + ny * w1], [crank_pin[0] + nx * w2, crank_pin[1] + ny * w2]], false, rod_ids);
    sh.poly(&[[-nx * w1, pin_y - ny * w1], [crank_pin[0] - nx * w2, crank_pin[1] - ny * w2]], false, rod_ids);
    // Crank: journal, web with counterweight, crank-pin circle path.
    let st_ids: &[&str] = &["geometry.stroke"];
    sh.arc(0.0, 0.0, r, 0.0, TAU, st_ids);
    let cw: Vec<[f32; 2]> = (0..=24)
        .map(|i| PI * 0.62 + PI * 0.76 * i as f32 / 24.0)
        .map(|a| a + FRAC_PI_2 - theta)
        .map(|a| [1.35 * r * a.cos(), 1.35 * r * a.sin()])
        .chain(std::iter::once([0.0, 0.0]))
        .collect();
    sh.fill(&cw, &[], 0.10);
    sh.poly(&cw, true, &[]);
    sh.circle(0.0, 0.0, 0.16 * b, &[], 0.2);
    sh.circle(crank_pin[0], crank_pin[1], 0.13 * b, st_ids, 0.2);
    if annotate {
        let x_dim = b / 2.0 + wall + 26.0;
        sh.dashed([b / 2.0 + wall, top_tdc - s], [x_dim + 8.0, top_tdc - s], st_ids);
        sh.dashed([b / 2.0 + wall, top_tdc], [x_dim + 8.0, top_tdc], st_ids);
        sh.text(x_dim + 10.0, top_tdc, Align2::LEFT_CENTER, t!("TDC"), st_ids, 11.0);
        sh.text(x_dim + 10.0, top_tdc - s, Align2::LEFT_CENTER, t!("BDC"), st_ids, 11.0);
        sh.dim([x_dim, top_tdc - s], [x_dim, top_tdc], 0.0, &tf!("stroke {}", sh.val("geometry.stroke")), st_ids);
        sh.dim([-b / 2.0, liner_bottom - 6.0], [b / 2.0, liner_bottom - 6.0], -8.0, &format!("Ø {}", sh.val("geometry.bore")), bore_ids);
        // Rod length at a fixed place (crank pin to gudgeon pin at TDC), so that it can be grabbed
        // while the crank turns.
        let xr = -b / 2.0 - wall - 30.0;
        sh.dashed([xr - 4.0, r], [0.0, r], rod_ids);
        sh.dashed([xr - 4.0, r + l], [0.0, r + l], rod_ids);
        sh.dim([xr, r], [xr, r + l], 0.0, &tf!("rod {}", sh.val("geometry.rod_length")), rod_ids);
        sh.handle(xr, r + l, "geometry.rod_length", move |_, y| (y - r) as f64 * 1e-3);
        // Both ends of the stroke, the bore edge and the deck (clearance → compression ratio).
        sh.handle(x_dim, top_tdc, "geometry.stroke", move |_, y| 2.0 * (y - l - hc) as f64 * 1e-3);
        sh.handle(x_dim, top_tdc - s, "geometry.stroke", move |_, y| 2.0 * (l + hc - y) as f64 * 1e-3);
        sh.handle(b / 2.0, liner_bottom - 14.0, "geometry.bore", |x, _| 2.0 * x as f64 * 1e-3);
        sh.handle(-b / 2.0, liner_bottom - 14.0, "geometry.bore", |x, _| -2.0 * x as f64 * 1e-3);
        sh.handle(-b * 0.3, deck, "geometry.compression_ratio", move |_, y| 1.0 + s as f64 / (y - top_tdc).max(0.05) as f64);
        let vc = sh.cfg.kin.clearance_volume() * 1e6;
        sh.leader([-b / 2.0 - wall - 30.0, deck + 0.75 * b], [-b * 0.3, (top_tdc + deck) / 2.0], &format!("ε {} : 1 · Vc {vc:.1} cm³", sh.val("geometry.compression_ratio").trim_end_matches(" ")), cr_ids);
    }
    deck
}

fn geometry(sh: &Sheet) {
    let theta = sh.t * 0.5;
    cylinder_section(sh, theta, true);
}

// ---------------------------------------------------------------------------------------------
// Distribution: head layout from above (left) and valve lift curves over the cycle (right).

fn distribution_bounds(cfg: &EngineConfig) -> [f32; 4] {
    let b = cfg.kin.bore.si() as f32 * 1e3;
    let w = b * 1.3;
    // Room for the section of the head under its top view.
    let low = if cfg.chamber.pent().is_some() { SECTION_DECK * b - 0.24 * b } else { -w * 0.75 };
    [-w - 10.0, w * 2.4, low, w * 0.85]
}

/// Height of the deck plane in the section of the head, over the bore.
const SECTION_DECK: f32 = -1.95;

/// Section of a pent-roof head: roof and valves at their angle. The tip of a stem is dragged around
/// its seat.
fn head_section(sh: &Sheet) {
    let Some(p) = sh.cfg.chamber.pent() else { return };
    let b = sh.cfg.kin.bore.si() as f32 * 1e3;
    let deck = SECTION_DECK * b;
    let roof = |x: f32| deck + p.height(x as f64 * 1e-3) as f32 * 1e3;
    let ridge = p.ridge() as f32 * 1e3;
    let both: &[&str] = &["valves.intake_angle", "valves.exhaust_angle"];
    let h = b / 2.0;
    // Chamber, deck plane and cylinder axis.
    sh.fill(&[[-h, deck], [ridge, roof(ridge)], [h, deck]], both, 0.08);
    sh.poly(&[[-h - 0.12 * b, deck], [-h, deck]], false, &[]);
    sh.poly(&[[h, deck], [h + 0.12 * b, deck]], false, &[]);
    sh.dashed([-h, deck], [h, deck], &[]);
    sh.dashed([0.0, deck - 0.05 * b], [0.0, deck + 0.92 * b], &[]);
    let mut included = 0.0;
    for (kind, id, name, sgn) in [(ValveKind::Intake, "valves.intake_angle", t!("int."), -1.0f32), (ValveKind::Exhaust, "valves.exhaust_angle", t!("exh."), 1.0)] {
        let ids: &[&str] = &[id];
        sh.poly(&[[sgn * h, deck], [ridge, roof(ridge)]], false, ids);
        let mean = |f: &dyn Fn(&sim_core::flow::valve::Valve) -> f64| {
            let v: Vec<f64> = sh.cfg.layout.valves.iter().filter(|v| v.kind == kind).map(f).collect();
            (v.iter().sum::<f64>() / v.len().max(1) as f64) as f32 * 1e3
        };
        let (x, r, rs) = (mean(&|v| v.x.si()), 0.5 * mean(&|v| v.head_diameter.si()), 0.5 * mean(&|v| v.stem_diameter.si()));
        let y = roof(x);
        let a = sh.num(id) as f32;
        included += a.to_degrees();
        // Valve frame: `u` along the stem, `w` along the face of the roof.
        let (u, w) = ([sgn * a.sin(), a.cos()], [a.cos(), -sgn * a.sin()]);
        let at = |along: f32, across: f32| [x + u[0] * along + w[0] * across, y + u[1] * along + w[1] * across];
        let len = 0.66 * b;
        sh.poly(&[at(0.0, -r), at(0.0, r), at(0.03 * b, r), at(0.13 * b, rs), at(len, rs), at(len, -rs), at(0.13 * b, -rs), at(0.03 * b, -r)], true, ids);
        // Angle between the stem and a parallel to the cylinder axis.
        sh.dashed([x, y], [x, y + 0.62 * b], ids);
        sh.arc(x, y, 0.55 * b, FRAC_PI_2, FRAC_PI_2 - sgn * a, ids);
        let tip = at(len, 0.0);
        let align = if sgn < 0.0 { Align2::RIGHT_CENTER } else { Align2::LEFT_CENTER };
        sh.text(tip[0] + sgn * 0.09 * b, tip[1], align, format!("{name} {}", sh.val(id)), ids, 11.0);
        sh.handle(tip[0], tip[1], id, move |px, py| (sgn * (px - x)).atan2((py - y).max(1e-3)) as f64);
    }
    sh.text(0.0, deck - 0.08 * b, Align2::CENTER_TOP, tf!("section of the head · included angle {included:.1}°"), both, 11.0);
}

/// Direct injector seen from above, dragged like the plugs: its y moves with the x handle. The bore is centred at
/// (`cx`, `cy`) and drawn at the scale `k`.
fn injector_top(sh: &Sheet, cx: f32, cy: f32, k: f32) {
    let Some(inj) = sh.cfg.layout.injector else { return };
    let (x, y) = (cx + inj.x.si() as f32 * 1e3 * k, cy + inj.y.si() as f32 * 1e3 * k);
    let r = sim_core::head::layout::INJECTOR_NOSE as f32 * 0.5e3 * k;
    sh.circle(x, y, r, &["injector."], 0.25);
    sh.handle_at(sh.s(x, y), (r * sh.k).max(10.0), "injector.x", sh.world(move |x, y| vec![("injector.x".to_string(), ((x - cx) / k) as f64 * 1e-3), ("injector.y".to_string(), ((y - cy) / k) as f64 * 1e-3)]));
}

/// Small head seen from above on the fuel sheet, to move the direct injector (a diesel has no ignition sheet).
fn injector_inset(sh: &Sheet) {
    let (cx, cy, room) = (142.0, 46.0, 42.0);
    let b = sh.cfg.kin.bore.si() as f32 * 1e3;
    let k = (room / (0.5 * b)).min(1.0);
    sh.circle(cx, cy, 0.5 * b * k, &[], 0.0);
    for v in &sh.cfg.layout.valves {
        sh.circle(cx + v.x.si() as f32 * 1e3 * k, cy + v.y.si() as f32 * 1e3 * k, v.head_diameter.si() as f32 * 0.5e3 * k, &[], 0.08);
    }
    for p in &sh.cfg.layout.plugs {
        sh.circle(cx + p.x.si() as f32 * 1e3 * k, cy + p.y.si() as f32 * 1e3 * k, sh.cfg.layout.plug_hole_diameter.si() as f32 * 0.5e3 * k, &[], 0.0);
    }
    injector_top(sh, cx, cy, k);
    if sh.cfg.layout.injector.is_some() {
        sh.text(cx, cy - 0.5 * b * k - 3.0, Align2::CENTER_TOP, tf!("injector x {} · y {}", sh.val("injector.x"), sh.val("injector.y")), &["injector."], 10.0);
        sh.text(cx, cy + 0.5 * b * k + 3.0, Align2::CENTER_BOTTOM, t!("drag the injector to move it"), &["injector."], 10.0);
    }
}

/// Head seen from above: bore circle, valves and plugs. `ids_of` gives the zone of each valve kind.
fn head_top(sh: &Sheet, cx: f32, plug_ids: &[&str], valve_ids: &dyn Fn(ValveKind) -> Vec<&'static str>) {
    let b = sh.cfg.kin.bore.si() as f32 * 1e3;
    sh.circle(cx, 0.0, b / 2.0, &["geometry.bore"], 0.05);
    sh.circle(cx, 0.0, b / 2.0 + 0.09 * b, &[], 0.0);
    for v in &sh.cfg.layout.valves {
        let (x, y) = (v.x.si() as f32 * 1e3, v.y.si() as f32 * 1e3);
        let r = v.head_diameter.si() as f32 * 0.5e3;
        let ids = valve_ids(v.kind);
        sh.circle(cx + x, y, r, &ids, 0.14);
        sh.circle(cx + x, y, v.stem_diameter.si() as f32 * 0.5e3, &ids, 0.3);
    }
    for pl in &sh.cfg.layout.plugs {
        let (x, y) = (pl.x.si() as f32 * 1e3, pl.y.si() as f32 * 1e3);
        let r = sh.cfg.layout.plug_hole_diameter.si() as f32 * 0.5e3;
        sh.circle(cx + x, y, r, plug_ids, 0.25);
    }
    let side = |k: ValveKind| sh.cfg.layout.valves.iter().filter(|v| v.kind == k).map(|v| v.x.si() as f32).sum::<f32>().signum();
    let (si, se) = (side(ValveKind::Intake), side(ValveKind::Exhaust));
    sh.text(cx + si * b * 0.62, -b * 0.62, Align2::CENTER_CENTER, t!("INT"), &valve_ids(ValveKind::Intake), 11.0);
    sh.text(cx + se * b * 0.62, -b * 0.62, Align2::CENTER_CENTER, t!("EXH"), &valve_ids(ValveKind::Exhaust), 11.0);
}

fn distribution(sh: &Sheet) {
    let cfg = sh.cfg;
    let b = cfg.kin.bore.si() as f32 * 1e3;
    if cfg.two_stroke.is_some() {
        sh.text(0.0, 0.0, Align2::CENTER_CENTER, t!("Ported engine: no valves"), &[], 13.0);
        return;
    }
    head_top(sh, 0.0, &[], &|k| match k {
        ValveKind::Intake => vec!["valves.n_intake", "valves.intake_max_lift", "valves.intake_diameter"],
        ValveKind::Exhaust => vec!["valves.n_exhaust", "valves.exhaust_max_lift", "valves.exhaust_diameter"],
    });
    // Edge of every valve, away from the bore axis: drag it to change the diameter.
    for v in &cfg.layout.valves {
        let (x, y, r) = (v.x.si() as f32 * 1e3, v.y.si() as f32 * 1e3, v.head_diameter.si() as f32 * 0.5e3);
        let n = (x * x + y * y).sqrt().max(1e-3);
        let id = if v.kind == ValveKind::Intake { "valves.intake_diameter" } else { "valves.exhaust_diameter" };
        sh.handle(x + r * x / n, y + r * y / n, id, move |wx, wy| 2e-3 * ((wx - x).powi(2) + (wy - y).powi(2)).sqrt() as f64);
    }
    sh.text(0.0, b * 0.76, Align2::CENTER_BOTTOM, t!("cylinder head from above"), &[], 11.0);
    sh.text(0.0, b * 0.69, Align2::CENTER_BOTTOM, tf!("int. {} × Ø {}", sh.val("valves.n_intake"), sh.val("valves.intake_diameter")), &["valves.n_intake", "valves.intake_diameter"], 11.0);
    sh.text(0.0, b * 0.62, Align2::CENTER_BOTTOM, tf!("exh. {} × Ø {}", sh.val("valves.n_exhaust"), sh.val("valves.exhaust_diameter")), &["valves.n_exhaust", "valves.exhaust_diameter"], 11.0);
    head_section(sh);
    // Lift diagram.
    let (x0, x1) = (b * 0.95, b * 3.05);
    let (y0, y1) = (-b * 0.55, b * 0.6);
    let cycle = cfg.intake_law.cycle_angle.si() as f32;
    // Fixed scale (largest lift allowed, 16 mm), so that a dragged curve follows the pointer.
    let lmax = 17.0f32;
    let gx = |th: f32| x0 + (x1 - x0) * (th / cycle);
    let gy = |l: f32| y0 + (y1 - y0) * (l / lmax);
    sh.poly(&[[x0, y0], [x1, y0]], false, &[]);
    sh.poly(&[[x0, y0], [x0, y1]], false, &[]);
    let n_marks = (cycle / PI).round() as i32;
    for k in 0..=n_marks {
        let th = k as f32 * PI;
        sh.dashed([gx(th), y0], [gx(th), y1], &[]);
        let lab = if k % 2 == 0 { t!("TDC") } else { t!("BDC") };
        sh.text(gx(th), y0 - 3.0, Align2::CENTER_TOP, format!("{lab} {:.0}°", th.to_degrees()), &[], 9.5);
    }
    sh.text(x0 - 3.0, y1, Align2::RIGHT_TOP, t!("lift"), &[], 10.0);
    for (row, (law, kind, ids)) in [
        (&cfg.intake_law, t!("int."), ["valves.intake_opening", "valves.intake_duration", "valves.intake_max_lift"]),
        (&cfg.exhaust_law, t!("exh."), ["valves.exhaust_opening", "valves.exhaust_duration", "valves.exhaust_max_lift"]),
    ]
    .into_iter()
    .enumerate()
    {
        // Staggered annotation heights so that the two valve groups do not overlap.
        let (y_dur, y_open) = if row == 0 { (0.86, 1.0) } else { (0.72, 1.1) };
        let n = 360;
        let pts: Vec<[f32; 2]> = (0..=n)
            .map(|i| i as f32 / n as f32 * cycle)
            .map(|th| [gx(th), gy(law.lift(th as f64) as f32 * 1e3)])
            .collect();
        sh.poly(&pts, false, &ids);
        let open = law.valve_opening().si() as f32;
        let dur = law.duration.si() as f32;
        let wrap = |a: f32| a.rem_euclid(cycle);
        let (o, c) = (wrap(open), wrap(open + dur));
        sh.dashed([gx(o), y0], [gx(o), gy(lmax * 0.95)], &[ids[0]]);
        let mid = wrap(open + dur * 0.5);
        let peak = law.lift(mid as f64) as f32 * 1e3;
        sh.dim([gx(mid), y0], [gx(mid), gy(peak)], 0.0, &format!("{} {}", kind, sh.val(ids[2])), &[ids[2]]);
        if c > o {
            sh.dim([gx(o), gy(lmax * y_dur)], [gx(c), gy(lmax * y_dur)], 0.0, &tf!("{kind} duration {}", sh.val(ids[1])), &[ids[1]]);
        }
        // Start and end of the cam, top of the lift.
        let (start, base) = (law.opening.si() as f32, y0);
        let angle = move |x: f32| ((x - x0) / (x1 - x0)).clamp(0.0, 1.0) * cycle;
        sh.handle(gx(wrap(start)), base, ids[0], move |x, _| angle(x) as f64);
        sh.handle(gx(wrap(start + dur)), base, ids[1], move |x, _| (angle(x) - start).rem_euclid(cycle) as f64);
        sh.handle(gx(mid), gy(peak), ids[2], move |_, y| ((y - y0) / (y1 - y0) * lmax) as f64 * 1e-3);
        sh.text(gx(o), gy(lmax * y_open), Align2::CENTER_BOTTOM, tf!("{kind} opens {}", sh.val(ids[0])), &[ids[0]], 10.0);
    }
}

// ---------------------------------------------------------------------------------------------
// Allumage: plugs and flame kernels (left), timing disc with the advance (right), rev limiter
// gauge under the disc. One sheet clock drives the crank arm, the spark and the flame kernels.

fn ignition_bounds(cfg: &EngineConfig) -> [f32; 4] {
    let b = cfg.kin.bore.si() as f32 * 1e3;
    [-0.78 * b, 3.05 * b, -1.62 * b, 1.08 * b]
}

/// Crank angle of the sheet clock (rad, growing; the disc turns clockwise).
const SHEET_OMEGA: f32 = 1.4;

fn ignition(sh: &Sheet) {
    let cfg = sh.cfg;
    let b = cfg.kin.bore.si() as f32 * 1e3;
    let four_stroke = cfg.two_stroke.is_none();
    let cycle = if four_stroke { 2.0 * TAU } else { TAU };
    let adv = cfg.advance as f32;
    let crank_adv = cfg.cranking_advance as f32;
    let theta = sh.t * SHEET_OMEGA;
    // Crank angle since the last spark (the spark fires `adv` before the firing TDC, θ ≡ 0 mod cycle).
    let since = (theta + adv).rem_euclid(cycle);
    let spark = since < 0.25;
    head_top(sh, 0.0, &["ignition.n_plugs", "plug."], &|_| vec![]);
    // Flame kernels growing from each plug after the spark, with cycle-to-cycle dispersion.
    let burn = 1.6; // crank angle of the drawn growth, rad (drawing proportion)
    let disp = sh.num("ignition.cyclic_variability") as f32;
    let n_cycle = (theta + adv).div_euclid(cycle) as i32;
    for (i, pl) in cfg.layout.plugs.iter().enumerate() {
        let (x, y) = (pl.x.si() as f32 * 1e3, pl.y.si() as f32 * 1e3);
        if spark {
            star(sh, x, y, 0.09 * b, &["ignition.advance"]);
        }
        if since < burn {
            let f = since / burn;
            for k in 0..3 {
                let jitter = 1.0 + disp * (((n_cycle * 17 + (i * 7 + k * 13) as i32) as f32).sin()) * 1.5;
                let r = (f * b * 0.42 * jitter * (1.0 - 0.18 * k as f32)).max(1.0);
                let ids: &[&str] = if k == 0 { &["ignition.n_plugs", "ignition.cyclic_variability"] } else { &["ignition.cyclic_variability"] };
                sh.arc(x, y, r, 0.0, TAU, ids);
            }
        }
    }
    sh.text(0.0, b * 0.75, Align2::CENTER_BOTTOM, tf!("{} plug(s) · hole Ø {} · scatter {}", sh.val("ignition.n_plugs"), sh.val("ignition.plug_hole_diameter"), sh.val("ignition.cyclic_variability")), &["ignition.n_plugs"], 11.0);
    sh.text(0.0, -b * 0.74, Align2::CENTER_TOP, t!("drag a plug to move it"), &["plug."], 10.0);
    // Timing disc: crank angle θ drawn at (sin θ, cos θ), so θ grows clockwise from the top.
    let (cx, cy, r) = (2.05 * b, 0.12 * b, 0.58 * b);
    let at = |a: f32, rr: f32| [cx + rr * a.sin(), cy + rr * a.cos()];
    sh.circle(cx, cy, r, &[], 0.04);
    for k in 0..36 {
        let a = k as f32 / 36.0 * TAU;
        let rr = if k % 9 == 0 { 0.84 } else if k % 3 == 0 { 0.89 } else { 0.93 };
        sh.poly(&[at(a, r * rr), at(a, r)], false, &[]);
    }
    sh.text(cx, cy + r + 5.0, Align2::CENTER_BOTTOM, t!("TDC"), &[], 11.0);
    sh.text(cx, cy - r - 4.0, Align2::CENTER_TOP, t!("BDC"), &[], 11.0);
    sh.text(cx + r + 5.0, cy, Align2::LEFT_CENTER, "90°", &[], 9.5);
    // Rotation arrow (clockwise) outside the disc, upper right.
    let (a0, a1) = (0.35f32, 1.05f32);
    let arrow: Vec<[f32; 2]> = (0..=16).map(|i| a0 + (a1 - a0) * i as f32 / 16.0).map(|a| at(a, r * 1.12)).collect();
    sh.poly(&arrow, false, &[]);
    let tip = at(a1, r * 1.12);
    let back = at(a1 - 0.12, r * 1.12);
    let (dx, dy) = (tip[0] - back[0], tip[1] - back[1]);
    let n = (dx * dx + dy * dy).sqrt().max(1e-3);
    let (ux, uy) = (dx / n, dy / n);
    let hl = 0.05 * b;
    sh.poly(&[[tip[0] - ux * hl - uy * hl * 0.6, tip[1] - uy * hl + ux * hl * 0.6], tip, [tip[0] - ux * hl + uy * hl * 0.6, tip[1] - uy * hl - ux * hl * 0.6]], false, &[]);
    sh.text(at(0.7, r * 1.2)[0], at(0.7, r * 1.2)[1], Align2::LEFT_BOTTOM, t!("rotation"), &[], 9.5);
    // Advance (before TDC: on the side the arm comes from, left of the top) and cranking advance.
    let adv_ids: &[&str] = &["ignition.advance"];
    let crank_ids: &[&str] = &["ignition.cranking_advance"];
    let arc_on = |rr: f32, from: f32, ids: &[&str]| {
        let n = ((from.abs() / 0.04).ceil() as usize).max(2);
        let pts: Vec<[f32; 2]> = (0..=n).map(|i| -from + from * i as f32 / n as f32).map(|a| at(a, rr)).collect();
        sh.poly(&pts, false, ids);
    };
    arc_on(r * 0.74, adv, adv_ids);
    sh.poly(&[at(-adv, r * 0.55), at(-adv, r * 1.02)], false, adv_ids);
    arc_on(r * 0.5, crank_adv, crank_ids);
    sh.poly(&[at(-crank_adv, r * 0.38), at(-crank_adv, r * 0.6)], false, crank_ids);
    sh.leader([cx - r * 1.2, cy + r * 0.62], at(-adv * 0.5, r * 0.74), &tf!("advance {}", sh.val("ignition.advance")), adv_ids);
    sh.leader([cx - r * 1.2, cy + r * 0.18], at(-crank_adv * 0.5, r * 0.5), &tf!("cranking {}", sh.val("ignition.cranking_advance")), crank_ids);
    let before_tdc = move |x: f32, y: f32| -((x - cx).atan2(y - cy)) as f64;
    let (m1, m2) = (at(-adv, r * 1.02), at(-crank_adv, r * 0.6));
    sh.handle(m1[0], m1[1], "ignition.advance", before_tdc);
    sh.handle(m2[0], m2[1], "ignition.cranking_advance", before_tdc);
    // Plugs: dragged across the head, kept where every bridge to the valves and the bore holds.
    for (i, pl) in cfg.layout.plugs.iter().enumerate() {
        let r_hole = (cfg.layout.plug_hole_diameter.si() as f32 * 0.5e3).max(3.0);
        let c = sh.s(pl.x.si() as f32 * 1e3, pl.y.si() as f32 * 1e3);
        let k = i + 1;
        sh.handle_at(c, (r_hole * sh.k).max(10.0), &format!("plug.{k}.x"), sh.world(move |x, y| vec![(format!("plug.{k}.x"), x as f64 * 1e-3), (format!("plug.{k}.y"), y as f64 * 1e-3)]));
    }
    injector_top(sh, 0.0, 0.0, 1.0);
    // Crank arm and the spark at the advance mark.
    let arm = at(theta, r * 0.82);
    sh.poly(&[[cx, cy], arm], false, &[]);
    sh.circle(arm[0], arm[1], 0.035 * b, &[], 0.5);
    sh.circle(cx, cy, 0.04 * b, &[], 0.5);
    if spark {
        let m = at(-adv, r * 1.02);
        star(sh, m[0], m[1], 0.07 * b, adv_ids);
    }
    if four_stroke {
        sh.text(cx, cy - r - 0.2 * b, Align2::CENTER_TOP, t!("spark: 1 turn in 2"), &[], 9.5);
    }
    // Rev limiter gauge, clear of the disc.
    let (tx, ty, tr) = (cx, -1.32 * b, 0.4 * b);
    let lim = if cfg.rev_limit.is_finite() { cfg.rev_limit as f32 * 60.0 / TAU } else { 8000.0 };
    let max = 20_000.0f32; // largest limiter setting: the mark follows the pointer
    let ang = |rpm: f32| PI * (1.0 - rpm / max);
    sh.arc(tx, ty, tr, ang(lim), ang(0.0), &[]);
    sh.arc(tx, ty, tr, ang(max), ang(lim), &["ignition.rev_limit"]);
    sh.arc(tx, ty, tr * 0.93, ang(max), ang(lim), &["ignition.rev_limit"]);
    for k in 0..=10 {
        let a = ang(k as f32 * 2000.0);
        sh.poly(&[[tx + tr * 0.86 * a.cos(), ty + tr * 0.86 * a.sin()], [tx + tr * a.cos(), ty + tr * a.sin()]], false, &[]);
    }
    sh.poly(&[[tx - tr, ty], [tx + tr, ty]], false, &[]);
    sh.text(tx - tr - 3.0, ty, Align2::RIGHT_CENTER, "0", &[], 9.5);
    sh.text(tx + tr + 3.0, ty, Align2::LEFT_CENTER, "20 000", &[], 9.5);
    let a = ang(lim.min(max));
    sh.handle(tx + tr * a.cos(), ty + tr * a.sin(), "ignition.rev_limit", move |x, y| {
        let f = 1.0 - ((y - ty).max(0.0).atan2(x - tx) / PI).clamp(0.0, 1.0);
        (f * max / 60.0 * TAU) as f64
    });
    sh.text(tx, ty - 3.0, Align2::CENTER_TOP, tf!("limiter {}", sh.val("ignition.rev_limit")), &["ignition.rev_limit"], 10.5);
}

/// Small spark star at a world point.
fn star(sh: &Sheet, x: f32, y: f32, r: f32, ids: &[&str]) {
    for k in 0..4 {
        let a = k as f32 * PI / 4.0;
        sh.poly(&[[x - r * a.cos(), y - r * a.sin()], [x + r * a.cos(), y + r * a.sin()]], false, ids);
    }
    sh.p.circle_filled(sh.s(x, y), (0.35 * r * sh.k).max(2.0), crate::theme::data::SPARK);
}

// ---------------------------------------------------------------------------------------------
// Carburant, upper part: the intake path from left to right. Throttle body with its idle stop, fuel
// delivery (injector or carburettor jet), intake port and valve, cylinder with knock waves in the
// end gas, exhaust with duct combustion; richness scale with the flammability band below.

/// Width, normal and length frame of an injector body drawn along `dir` from its nozzle tip.
fn injector(sh: &Sheet, tip: [f32; 2], dir: [f32; 2], ids: &[&str]) {
    // dir points from the nozzle back to the connector.
    let n = [-dir[1], dir[0]];
    let pt = |s: f32, w: f32| [tip[0] + dir[0] * s + n[0] * w, tip[1] + dir[1] * s + n[1] * w];
    let seg = |s0: f32, s1: f32, w0: f32, w1: f32, d: f32| {
        sh.fill(&[pt(s0, -w0), pt(s0, w0), pt(s1, w1), pt(s1, -w1)], ids, d);
        sh.poly(&[pt(s0, -w0), pt(s0, w0), pt(s1, w1), pt(s1, -w1)], true, ids);
    };
    seg(0.0, 7.0, 1.6, 2.4, 0.25); // nozzle
    seg(7.0, 9.5, 4.8, 4.8, 0.30); // O-ring
    seg(9.5, 32.0, 5.5, 6.0, 0.12); // body (solenoid)
    seg(32.0, 36.0, 4.0, 4.0, 0.20); // upper O-ring seat
    seg(36.0, 48.0, 5.0, 5.0, 0.10); // connector
    // Connector plug stub on the side and the solenoid winding lines.
    sh.poly(&[pt(39.0, 5.0), pt(39.0, 11.0), pt(45.0, 11.0), pt(45.0, 5.0)], false, ids);
    for k in 0..5 {
        let s = 13.0 + k as f32 * 4.0;
        sh.poly(&[pt(s, -5.5), pt(s + 2.0, 5.5)], false, ids);
    }
}

/// Slide carburettor on the intake path: the slide on its cable, its needle in the needle jet and the screw that stops
/// it at idle.
fn slide_carburettor(sh: &Sheet, yc: f32, hh: f32) {
    let cfg = sh.cfg;
    let thr: &[&str] = &["controls.throttle"];
    let idle_ids: &[&str] = &["controls.idle_throttle"];
    let (sx, th) = (-150.0f32, 13.0f32);
    for side in [1.0f32, -1.0] {
        let y = |h: f32| yc + side * h;
        sh.poly(&[[-198.0, y(hh)], [sx - 30.0, y(hh)], [sx - 14.0, y(th)], [sx + 14.0, y(th)], [sx + 30.0, y(hh)], [-110.0, y(hh)]], false, &[]);
    }
    sh.text(-198.0, yc + hh + 3.0, Align2::LEFT_BOTTOM, "air →", &[], 11.0);
    let (throttle, idle) = (cfg.throttle as f32, cfg.idle_throttle as f32);
    // The stop screw holds the slide at least at the idle opening; a slit is left when shut.
    let travel = 2.0 * th - 3.0;
    let foot_at = move |f: f32| yc + th - (1.0 - f.clamp(0.0, 1.0)) * travel;
    let foot = foot_at(throttle.max(idle));
    let (height, top) = (32.0f32, yc + th + 46.0);
    // Barrel, cap, slide and cable.
    sh.poly(&[[sx - 14.0, yc + th], [sx - 14.0, top], [sx + 14.0, top], [sx + 14.0, yc + th]], false, &[]);
    sh.rect(sx - 17.0, top, sx + 17.0, top + 5.0, &[], 0.2);
    sh.rect(sx - 12.0, foot, sx + 12.0, foot + height, thr, 0.18);
    sh.poly(&[[sx, foot + height], [sx, top + 16.0]], false, thr);
    // Needle and needle jet.
    sh.poly(&[[sx - 1.6, foot], [sx - 0.6, foot - 2.0 * th - 4.0], [sx + 0.6, foot - 2.0 * th - 4.0], [sx + 1.6, foot]], false, thr);
    sh.rect(sx - 4.0, yc - th - 20.0, sx + 4.0, yc - th, &["mixture.phi"], 0.2);
    // Lug on the slide, out through a slot of the barrel, resting on the stop screw.
    let lug = |f: f32| foot_at(f) + 20.0;
    let tip = lug(idle);
    sh.poly(&[[sx + 12.0, lug(throttle.max(idle))], [sx + 26.0, lug(throttle.max(idle))]], false, thr);
    sh.rect(sx + 21.0, tip - 18.0, sx + 24.0, tip, idle_ids, 0.25);
    let mut t = tip - 16.0;
    while t < tip - 3.0 {
        sh.poly(&[[sx + 21.0, t], [sx + 24.0, t + 1.5]], false, idle_ids);
        t += 3.0;
    }
    sh.rect(sx + 19.0, tip - 22.0, sx + 26.0, tip - 18.0, idle_ids, 0.3);
    sh.handle(sx - 6.0, foot, "controls.throttle", move |_, y| {
        let f = 1.0 - (yc + th - y) / travel;
        // Against the stop screw, the pedal is released.
        if f <= idle + 0.004 { 0.0 } else { f.min(1.0) as f64 }
    });
    sh.handle(sx + 22.5, tip - 22.0, "controls.idle_throttle", move |_, y| (1.0 - (yc + th - (y + 22.0 - 20.0)) / travel).clamp(0.0, 0.3) as f64);
    let rest = if throttle <= idle { t!("resting on the stop") } else { t!("off the stop") };
    sh.leader([-105.0, 122.0], [sx + 22.5, tip - 10.0], &tf!("idle stop {}", sh.val("controls.idle_throttle")), idle_ids);
    sh.text(sx, -12.0, Align2::CENTER_TOP, tf!("slide {rest}"), &[], 9.5);
    sh.text(sx, -26.0, Align2::CENTER_TOP, tf!("throttle {}", sh.val("controls.throttle")), thr, 11.0);
}

/// Butterfly throttle body with its idle stop screw, lever and return spring.
fn butterfly(sh: &Sheet, yc: f32, hh: f32) {
    let cfg = sh.cfg;
    let thr: &[&str] = &["controls.throttle"];
    let idle_ids: &[&str] = &["controls.idle_throttle"];
    sh.poly(&[[-198.0, yc + hh], [-110.0, yc + hh]], false, &[]);
    sh.poly(&[[-198.0, yc - hh], [-110.0, yc - hh]], false, &[]);
    sh.text(-198.0, yc + hh + 3.0, Align2::LEFT_BOTTOM, "air →", &[], 11.0);
    let closed = 0.12f32;
    let open_frac = |f: f32| closed + (FRAC_PI_2 - closed) * f.clamp(0.0, 1.0);
    let throttle = cfg.throttle as f32;
    let idle = cfg.idle_throttle as f32;
    // The idle stop screw holds the plate at least at the idle opening.
    let a = open_frac(throttle.max(idle));
    let a_idle = open_frac(idle);
    let a_closed = open_frac(0.0);
    let (sx, sy, pr) = (-150.0f32, yc, hh - 1.0);
    sh.poly(&[[sx - pr * a.sin(), sy - pr * a.cos()], [sx + pr * a.sin(), sy + pr * a.cos()]], false, thr);
    sh.circle(sx, sy, 2.5, &[], 0.5);
    // Lever on the shaft end, rigidly fixed to the plate (δ from the plate direction).
    let delta = 0.5f32;
    let ll = 34.0f32;
    let lev = |a: f32| [sx + ll * (a + delta).sin(), sy + ll * (a + delta).cos()];
    let tip = lev(a);
    sh.poly(&[[sx, sy], tip], false, thr);
    sh.circle(tip[0], tip[1], 2.2, thr, 0.4);
    // Stop screw: fixed axis tangent to the lever tip path at the closed position, pointing the way
    // the lever closes; its tip sits where the lever rests at the idle opening.
    let t0 = lev(a_closed);
    let u = [-(a_closed + delta).cos(), (a_closed + delta).sin()]; // closing direction at t0
    let ti = lev(a_idle);
    let proj = (ti[0] - t0[0]) * u[0] + (ti[1] - t0[1]) * u[1] - 2.4;
    let on = |s: f32, w: f32| [t0[0] + u[0] * s - u[1] * w, t0[1] + u[1] * s + u[0] * w];
    let bracket = 16.0f32;
    sh.fill(&[on(proj, -1.6), on(proj, 1.6), on(proj + bracket + 7.0, 1.6), on(proj + bracket + 7.0, -1.6)], idle_ids, 0.25);
    sh.poly(&[on(proj, -1.6), on(proj, 1.6), on(proj + bracket + 7.0, 1.6), on(proj + bracket + 7.0, -1.6)], true, idle_ids);
    let mut st = proj + 2.0;
    while st < proj + bracket + 6.0 {
        sh.poly(&[on(st, -1.6), on(st + 1.2, 1.6)], false, idle_ids);
        st += 2.0;
    }
    sh.poly(&[on(proj + bracket + 7.0, -3.5), on(proj + bracket + 7.0, 3.5), on(proj + bracket + 11.0, 3.5), on(proj + bracket + 11.0, -3.5)], true, idle_ids);
    // Bracket on the throttle body holding the screw.
    let b0 = 9.0f32;
    sh.poly(&[on(b0, -5.0), on(b0, 5.0)], false, &[]);
    sh.poly(&[on(b0, -5.0), [on(b0, -5.0)[0], yc + hh]], false, &[]);
    // Return spring from the lever to an anchor on the body (pulls the lever closed).
    let mid = [sx + 0.6 * (tip[0] - sx), sy + 0.6 * (tip[1] - sy)];
    let anchor = [sx + 34.0, yc + hh + 1.0];
    let zig: Vec<[f32; 2]> = (0..=12)
        .map(|i| {
            let f = i as f32 / 12.0;
            let (dx, dy) = (anchor[0] - mid[0], anchor[1] - mid[1]);
            let n = (dx * dx + dy * dy).sqrt().max(1e-3);
            let w = if i == 0 || i == 12 { 0.0 } else if i % 2 == 0 { 2.5 } else { -2.5 };
            [mid[0] + dx * f - dy / n * w, mid[1] + dy * f + dx / n * w]
        })
        .collect();
    sh.poly(&zig, false, &[]);
    // Lever tip: angle → opening. Screw head: position along its axis → idle opening.
    sh.handle(tip[0], tip[1], "controls.throttle", move |x, y| {
        let f = ((x - sx).atan2(y - sy) - delta - closed) / (FRAC_PI_2 - closed);
        // Against the stop screw, the pedal is released.
        if f <= idle + 0.004 { 0.0 } else { f as f64 }
    });
    let head = on(proj + bracket + 12.0, 0.0);
    sh.handle(head[0], head[1], "controls.idle_throttle", move |x, y| {
        let want = (x - t0[0]) * u[0] + (y - t0[1]) * u[1] - bracket - 12.0;
        // The tip position decreases with the idle opening: bisection over the whole range.
        let tip_at = |f: f32| {
            let a = closed + (FRAC_PI_2 - closed) * f + delta;
            (sx + ll * a.sin() - t0[0]) * u[0] + (sy + ll * a.cos() - t0[1]) * u[1] - 2.4
        };
        let (mut lo, mut hi) = (0.0f32, 0.3f32);
        for _ in 0..30 {
            let m = 0.5 * (lo + hi);
            if tip_at(m) > want { lo = m } else { hi = m }
        }
        (0.5 * (lo + hi)) as f64
    });
    let rest = if throttle <= idle { t!("resting on the stop") } else { t!("off the stop") };
    sh.leader([-160.0, 120.0], on(proj + bracket + 9.0, 0.0), &tf!("idle stop {}", sh.val("controls.idle_throttle")), idle_ids);
    sh.text(-150.0, -36.0, Align2::CENTER_TOP, tf!("lever {rest}"), &[], 9.5);
    sh.text(sx + 22.0, yc - hh - 4.0, Align2::LEFT_TOP, tf!("throttle {}", sh.val("controls.throttle")), thr, 11.0);
    // Face-on view of the plate under the body.
    let (fx, fy, fr) = (-150.0f32, -2.0f32, 17.0f32);
    sh.circle(fx, fy, fr, &[], 0.03);
    let ell: Vec<[f32; 2]> = (0..64).map(|i| i as f32 / 64.0 * TAU).map(|q| [fx + fr * 0.96 * a.cos() * q.cos(), fy + fr * 0.96 * q.sin()]).collect();
    sh.fill(&ell, thr, 0.12);
    sh.poly(&ell, true, thr);
    sh.poly(&[[fx, fy - fr], [fx, fy + fr]], false, &[]);
    sh.text(fx, fy - fr - 3.0, Align2::CENTER_TOP, t!("front view"), &[], 9.5);
}

fn intake(sh: &Sheet) {
    use sim_core::fuel::FuelSystemKind as K;
    let cfg = sh.cfg;
    let phi_ids: &[&str] = &["mixture.phi"];
    let theta = sh.t * SHEET_OMEGA; // crank angle of the sheet clock
    let c4 = theta.rem_euclid(2.0 * TAU); // 0: TDC at the start of the intake stroke
    // --- Throttle body or carburettor (duct centre y = 55, half height 18) ---
    let (yc, hh) = (55.0f32, 18.0f32);
    if matches!(cfg.fuel_system.kind, K::Carburettor(_)) {
        slide_carburettor(sh, yc, hh);
    } else {
        butterfly(sh, yc, hh);
    }
    // --- Runner and port down to the intake valve ---
    let (bx0, bx1, deck) = (-5.0f32, 65.0f32, 30.0f32);
    let iv = [12.0f32, deck];
    let ev = [48.0f32, deck];
    sh.poly(&[[-110.0, yc + hh], [-40.0, yc + hh], [iv[0] + 10.0, deck]], false, &[]);
    sh.poly(&[[-110.0, yc - hh], [-50.0, yc - hh], [iv[0] - 10.0, deck]], false, &[]);
    // Fuel delivery.
    let inj_on = c4 > TAU * 0.92 || c4 < PI * 0.8; // pulse just before and during the intake stroke
    let spray = |sh: &Sheet, from: [f32; 2], to: [f32; 2], half: f32, n: usize, ids: &[&str]| {
        let (dx, dy) = (to[0] - from[0], to[1] - from[1]);
        for i in 0..n {
            let f = ((i as f32 * 0.137) + sh.t * 0.9).fract();
            let side = ((i * 37) as f32).sin() * half * f;
            let (px, py) = (from[0] + dx * f - dy * side, from[1] + dy * f + dx * side);
            sh.circle(px, py, 0.9 + 0.5 * f, ids, 0.6);
        }
    };
    match &cfg.fuel_system.kind {
        K::PortInjection => {
            let ntip = [-40.0f32, yc + hh + 2.0];
            let dir = [-0.42f32, 0.91f32];
            injector(sh, ntip, dir, phi_ids);
            if inj_on {
                spray(sh, ntip, [iv[0] - 6.0, deck + 12.0], 0.22, 36, phi_ids);
            }
            sh.leader([14.0, 118.0], [ntip[0] - 0.42 * 22.0, ntip[1] + 0.91 * 22.0], t!("injector"), phi_ids);
        }
        K::DirectInjection => {
            let ntip = [bx0 + 8.0, deck - 1.0];
            injector(sh, ntip, [-0.5, 0.866], phi_ids);
            if inj_on {
                spray(sh, ntip, [bx0 + 40.0, deck - 30.0], 0.25, 30, phi_ids);
            }
            sh.leader([30.0, 118.0], [ntip[0] - 0.5 * 22.0, ntip[1] + 0.866 * 22.0], t!("direct injector"), phi_ids);
        }
        K::Carburettor(_) => {
            spray(sh, [-150.0, yc - 11.0], [-112.0, yc + 2.0], 0.08, 26, phi_ids);
            sh.leader([-40.0, -30.0], [-146.0, yc - 27.0], t!("jet at the venturi throat"), phi_ids);
        }
        K::Premixed => {
            // Venturi throat upstream of the throttle with the main jet nozzle.
            let (vx, vw) = (-182.0f32, 7.0f32);
            sh.poly(&[[vx - 14.0, yc + hh], [vx, yc + hh - vw], [vx + 14.0, yc + hh]], false, &[]);
            sh.poly(&[[vx - 14.0, yc - hh], [vx, yc - hh + vw], [vx + 14.0, yc - hh]], false, &[]);
            sh.rect(vx - 1.5, yc - hh - 14.0, vx + 1.5, yc - 2.0, phi_ids, 0.3);
            spray(sh, [vx, yc - 2.0], [-115.0, yc + 2.0], 0.06, 26, phi_ids);
            sh.leader([-60.0, -8.0], [vx + 1.5, yc - hh - 10.0], t!("charge premixed upstream"), phi_ids);
        }
    }
    sh.text(-104.0, yc - hh - 16.0, Align2::LEFT_TOP, t!("air + fuel mixture"), phi_ids, 10.0);
    // --- Cylinder section ---
    let hd = deck + 46.0;
    sh.rect(bx0 - 7.0, -62.0, bx0, deck, &[], 0.10);
    sh.rect(bx1, -62.0, bx1 + 7.0, deck, &[], 0.10);
    sh.poly(&[[bx0 - 7.0, deck], [iv[0] - 10.0, deck]], false, &[]);
    sh.poly(&[[iv[0] + 10.0, deck], [ev[0] - 10.0, deck]], false, &[]);
    sh.poly(&[[ev[0] + 10.0, deck], [bx1 + 7.0, deck]], false, &[]);
    let _ = hd;
    // Valve timing on the sheet clock: intake opens over the intake stroke, exhaust over the last.
    let lift_in = if c4 < PI { 7.0 * c4.sin() } else { 0.0 };
    let lift_ex = if c4 > 3.0 * PI { 7.0 * (c4 - 3.0 * PI).sin() } else { 0.0 };
    for (v, lift, axis, ids) in [(iv, lift_in, [-0.45f32, 0.89f32], phi_ids), (ev, lift_ex, [0.45, 0.89], &[][..])] {
        let c = [v[0] - axis[0] * lift, v[1] - axis[1] * lift];
        let n = [axis[1], -axis[0]];
        let w = 9.0;
        sh.fill(&[[c[0] - n[0] * w, c[1] - n[1] * w], [c[0] + n[0] * w, c[1] + n[1] * w], [c[0] + n[0] * 2.0 + axis[0] * 5.0, c[1] + n[1] * 2.0 + axis[1] * 5.0], [c[0] - n[0] * 2.0 + axis[0] * 5.0, c[1] - n[1] * 2.0 + axis[1] * 5.0]], ids, 0.25);
        sh.poly(&[[c[0] + axis[0] * 5.0, c[1] + axis[1] * 5.0], [c[0] + axis[0] * 40.0, c[1] + axis[1] * 40.0]], false, ids);
    }
    // Piston on the same clock (exact slider-crank proportions are on the geometry sheet).
    let crank = 18.0f32;
    let rod = 55.0f32;
    let pin_y = crank * theta.cos() + (rod * rod - (crank * theta.sin()).powi(2)).sqrt() - 65.0;
    let top = pin_y + 18.0;
    sh.rect(bx0 + 1.0, top - 30.0, bx1 - 1.0, top, &[], 0.14);
    for k in 1..=2 {
        sh.poly(&[[bx0 + 1.0, top - 4.0 * k as f32], [bx1 - 1.0, top - 4.0 * k as f32]], false, &[]);
    }
    sh.circle((bx0 + bx1) / 2.0, pin_y, 4.0, &[], 0.3);
    let cp = [(bx0 + bx1) / 2.0 + crank * theta.sin(), -65.0 + crank * theta.cos()];
    sh.poly(&[[(bx0 + bx1) / 2.0, pin_y], [cp[0], cp[1].max(-62.0)]], false, &[]);
    // End-gas pressure waves (knock), set by the octane number.
    let ph = (sh.t * 1.5).fract();
    for k in 0..3 {
        let r = 4.0 + (ph + k as f32 / 3.0).fract() * 16.0;
        sh.arc(bx1 - 4.0, deck - 6.0, r, PI * 0.55, PI * 1.25, &["mixture.octane"]);
    }
    sh.text(bx1 + 12.0, deck - 12.0, Align2::LEFT_CENTER, tf!("knock: octane number {}", sh.val("mixture.octane")), &["mixture.octane"], 10.5);
    // --- Exhaust with duct combustion ---
    let dc: &[&str] = &["mixture.duct_combustion"];
    sh.poly(&[[ev[0] - 10.0, deck], [80.0, 78.0], [198.0, 78.0]], false, dc);
    sh.poly(&[[ev[0] + 10.0, deck], [92.0, 52.0], [198.0, 52.0]], false, dc);
    if cfg.duct_combustion {
        let fx = 110.0 + (sh.t * 30.0) % 70.0;
        sh.poly(&[[fx, 55.0], [fx + 6.0, 64.0], [fx + 2.0, 74.0], [fx + 13.0, 64.0], [fx + 9.0, 55.0]], false, dc);
    }
    sh.text(150.0, 82.0, Align2::CENTER_BOTTOM, tf!("combustion in the ducts: {}", sh.val("mixture.duct_combustion")), dc, 10.5);
    sh.text(196.0, 47.0, Align2::RIGHT_TOP, t!("→ exhaust"), &[], 10.0);
    // --- Richness scale with the flammability band ---
    let (x0, x1, y) = (-190.0f32, 190.0f32, -84.0f32);
    let gx = |phi: f32| x0 + (x1 - x0) * ((phi - 0.4) / 1.6);
    sh.poly(&[[x0, y], [x1, y]], false, &[]);
    let gas = sim_core::thermo::mixture::GasModel::new(cfg.fuel.clone());
    let (lean, rich) = sim_core::combustion::flammability::phi_limits(&gas);
    let (xl, xr) = (gx((lean as f32).max(0.4)), gx((rich as f32).min(2.0)));
    sh.fill(&[[xl, y - 3.0], [xr, y - 3.0], [xr, y + 3.0], [xl, y + 3.0]], &["mixture.misfire"], 0.12);
    for phi in [0.5f32, 1.0, 1.5, 2.0] {
        sh.poly(&[[gx(phi), y - 4.0], [gx(phi), y + 4.0]], false, &[]);
        sh.text(gx(phi), y - 6.0, Align2::CENTER_TOP, format!("{phi:.1}"), &[], 9.5);
    }
    let phi = cfg.phi as f32;
    sh.poly(&[[gx(phi), y + 5.0], [gx(phi) - 5.0, y + 13.0], [gx(phi) + 5.0, y + 13.0]], true, phi_ids);
    sh.text(gx(phi) + 8.0, y + 10.0, Align2::LEFT_CENTER, tf!("equivalence ratio φ = {}", sh.val("mixture.phi")), phi_ids, 11.0);
    sh.text(gx(1.13), y - 17.0, Align2::CENTER_TOP, tf!("flammable range · misfires outside: {}", sh.val("mixture.misfire")), &["mixture.misfire"], 9.5);
    sh.handle(gx(phi), y + 13.0, "mixture.phi", move |x, _| (0.4 + 1.6 * (x - x0) / (x1 - x0)) as f64);
}

// ---------------------------------------------------------------------------------------------
// Carburant, lower part: carburettor, or injector with its wall film and its pulse.

/// The intake path above the detail of the fuel system.
fn fuel_sheet(sh: &Sheet) {
    intake(sh);
    if sh.cfg.fuel_system.kind == sim_core::fuel::FuelSystemKind::Premixed {
        return;
    }
    fuel(&sh.shifted(0.0, -235.0));
}

fn fuel(sh: &Sheet) {
    let carb = matches!(sh.cfg.fuel_system.kind, sim_core::fuel::FuelSystemKind::Carburettor(_));
    if carb {
        // Venturi body.
        let top: Vec<[f32; 2]> = (0..=40).map(|i| -150.0 + i as f32 * 7.5).map(|x| [x, 70.0 - 22.0 * (-(x / 45.0).powi(2)).exp()]).collect();
        let bot: Vec<[f32; 2]> = top.iter().map(|p| [p[0], 10.0 - (p[1] - 70.0)]).collect();
        sh.poly(&top, false, &[]);
        sh.poly(&bot, false, &[]);
        sh.text(-150.0, 76.0, Align2::LEFT_BOTTOM, "air →", &[], 11.0);
        // Float bowl with fuel level.
        sh.rect(-40.0, -70.0, 40.0, -10.0, &[], 0.0);
        let level = -10.0 - sh.num("fuel_system.float_head") as f32 * 1e3 * 2.0 - 6.0;
        sh.fill(&[[-40.0, -70.0], [40.0, -70.0], [40.0, level], [-40.0, level]], &["fuel_system.float_head"], 0.10);
        sh.dashed([-40.0, level], [40.0, level], &["fuel_system.float_head"]);
        sh.dim([46.0, level], [46.0, -10.0], 0.0, &sh.val("fuel_system.float_head"), &["fuel_system.float_head"]);
        // Main jet and emulsion tube up to the venturi throat.
        sh.poly(&[[-4.0, -60.0], [-4.0, 33.0]], false, &["fuel_system.main_jet"]);
        sh.poly(&[[4.0, -60.0], [4.0, 33.0]], false, &["fuel_system.main_jet"]);
        sh.circle(0.0, -60.0, 3.0, &["fuel_system.main_jet"], 0.5);
        sh.leader([-90.0, -40.0], [0.0, -60.0], &tf!("main jet {}", sh.val("fuel_system.main_jet")), &["fuel_system.main_jet"]);
        // Idle circuit downstream of the throttle with its mixture screw.
        sh.poly(&[[20.0, -50.0], [90.0, -50.0], [90.0, 12.0]], false, &["fuel_system.idle_jet"]);
        sh.circle(90.0, 12.0, 2.5, &["fuel_system.idle_screw"], 0.5);
        sh.leader([150.0, -20.0], [90.0, -50.0], &tf!("idle jet {}", sh.val("fuel_system.idle_jet")), &["fuel_system.idle_jet"]);
        sh.leader([150.0, 0.0], [90.0, 12.0], &tf!("mixture screw {}", sh.val("fuel_system.idle_screw")), &["fuel_system.idle_screw"]);
        // Accelerator pump.
        sh.rect(-110.0, -60.0, -80.0, -20.0, &["fuel_system.pump_volume"], 0.08);
        sh.poly(&[[-95.0, -20.0], [-95.0, 22.0]], false, &["fuel_system.pump_volume"]);
        sh.text(-95.0, -64.0, Align2::CENTER_TOP, tf!("accelerator pump {}", sh.val("fuel_system.pump_volume")), &["fuel_system.pump_volume"], 10.0);
        // Slide over the throat, with its needle in the needle jet, and the floats of the bowl.
        let thr: &[&str] = &["controls.throttle"];
        let (throat, travel) = (48.0f32, 14.0f32);
        let foot = throat - (1.0 - sh.cfg.throttle.max(sh.cfg.idle_throttle) as f32) * travel;
        sh.poly(&[[-17.0, 50.0], [-17.0, 102.0], [17.0, 102.0], [17.0, 50.0]], false, &[]);
        sh.rect(-20.0, 102.0, 20.0, 108.0, &[], 0.2);
        sh.rect(-15.0, foot, 15.0, foot + 32.0, thr, 0.18);
        sh.poly(&[[0.0, foot + 32.0], [0.0, 120.0]], false, thr);
        sh.poly(&[[-2.0, foot], [-0.7, foot - 24.0], [0.7, foot - 24.0], [2.0, foot]], true, thr);
        sh.leader([95.0, 100.0], [15.0, foot + 20.0], &tf!("slide {}", sh.val("controls.throttle")), thr);
        sh.handle(-9.0, foot, "controls.throttle", move |_, y| (1.0 - (throat - y) / travel).clamp(0.0, 1.0) as f64);
        for x in [-18.0f32, 18.0] {
            sh.circle(x, level, 8.0, &["fuel_system.float_head"], 0.12);
        }
    } else {
        // Port with the injector aimed at the valve, wall film on the port floor.
        sh.poly(&[[-150.0, 70.0], [40.0, 70.0], [90.0, 20.0]], false, &[]);
        sh.poly(&[[-150.0, 20.0], [20.0, 20.0], [60.0, -10.0]], false, &[]);
        if sh.cfg.fuel_system.kind == sim_core::fuel::FuelSystemKind::PortInjection {
            sh.fill(&[[-60.0, 20.0], [20.0, 20.0], [20.0, 26.0], [-60.0, 26.0]], &["fuel_system.film_fraction", "fuel_system.film_time_constant"], 0.18);
            sh.text(-20.0, 14.0, Align2::CENTER_TOP, tf!("wall film {} · τ {}", sh.val("fuel_system.film_fraction"), sh.val("fuel_system.film_time_constant")), &["fuel_system.film_fraction", "fuel_system.film_time_constant"], 10.0);
        }
        // Injector body and spray cone; in a port it slides along it.
        let port = sh.cfg.fuel_system.kind == sim_core::fuel::FuelSystemKind::PortInjection;
        let dx = if port { 119.0 - 2.0 * (sh.num("fuel_system.injector_distance") as f32 * 1e3).clamp(20.0, 105.0) } else { 0.0 };
        if port {
            let at = -44.0 + dx;
            sh.dim([at, 78.0], [75.0, 78.0], 0.0, &tf!("injector {} from the intake valves", sh.val("fuel_system.injector_distance")), &["fuel_system.injector_distance"]);
            sh.handle(at, 70.0, "fuel_system.injector_distance", |x, _| ((75.0 - x) * 0.5e-3).clamp(0.01, 0.3) as f64);
        } else {
            injector_inset(sh);
        }
        sh.poly(&[[-70.0 + dx, 105.0], [-55.0 + dx, 105.0], [-40.0 + dx, 72.0], [-48.0 + dx, 70.0]], true, &["fuel_system.rail_pressure", "fuel_system.dead_time"]);
        for k in 0..12 {
            let f = ((k as f32 * 0.21) + sh.t * 1.3).fract();
            sh.circle(-44.0 + dx + f * 55.0, 70.0 - f * 40.0 + (k as f32).sin() * f * 6.0, 1.0, &["fuel_system.rail_pressure"], 0.6);
        }
        sh.poly(&[[-120.0, 105.0], [20.0, 105.0]], false, &["fuel_system.rail_pressure"]);
        sh.text(-120.0, 108.0, Align2::LEFT_BOTTOM, tf!("rail {}", sh.val("fuel_system.rail_pressure")), &["fuel_system.rail_pressure"], 10.5);
        // Injection pulse over the crank angle.
        let (x0, y0) = (-150.0, -60.0);
        sh.poly(&[[x0, y0], [150.0, y0]], false, &[]);
        let soi = sh.num("fuel_system.start_of_injection") as f32;
        let xs = x0 + 300.0 * ((soi.to_degrees() + 360.0).rem_euclid(720.0) / 720.0);
        let dead = 6.0 + sh.num("fuel_system.dead_time") as f32 * 1e3 * 8.0;
        sh.poly(&[[xs, y0], [xs, y0 + 4.0], [xs + dead, y0 + 4.0], [xs + dead, y0 + 22.0], [xs + dead + 40.0, y0 + 22.0], [xs + dead + 40.0, y0]], false, &["fuel_system.start_of_injection"]);
        sh.dim([xs, y0 + 30.0], [xs + dead, y0 + 30.0], 0.0, &tf!("dead time {}", sh.val("fuel_system.dead_time")), &["fuel_system.dead_time"]);
        sh.handle(xs, y0, "fuel_system.start_of_injection", move |x, _| ((((x - x0) / 300.0).clamp(0.0, 0.999) * 720.0 + 360.0).rem_euclid(720.0)).to_radians() as f64);
        sh.text(xs, y0 - 5.0, Align2::CENTER_TOP, tf!("start {}", sh.val("fuel_system.start_of_injection")), &["fuel_system.start_of_injection"], 10.0);
        sh.text(0.0, y0 - 19.0, Align2::CENTER_TOP, tf!("overrun fuel cut: {} · above {}", sh.val("fuel_system.fuel_cut"), sh.val("fuel_system.fuel_cut_speed")), &["fuel_system.fuel_cut", "fuel_system.fuel_cut_speed"], 10.0);
    }
}

// ---------------------------------------------------------------------------------------------
// Diesel: bowl piston and sprays, delay and heat release.

fn diesel(sh: &Sheet) {
    // Bowl piston and the injector with its sprays.
    sh.poly(&[[-90.0, 40.0], [-40.0, 40.0], [-34.0, 10.0], [34.0, 10.0], [40.0, 40.0], [90.0, 40.0], [90.0, -40.0], [-90.0, -40.0]], true, &[]);
    sh.rect(-8.0, 70.0, 8.0, 108.0, &["fuel_system.full_load_quantity"], 0.1);
    let reach = 34.0 + 8.0 * (sh.t * 2.0).sin().abs();
    for a in [-0.9f32, -0.45, 0.45, 0.9] {
        let d = [a.sin(), -a.cos()];
        sh.poly(&[[0.0, 70.0], [d[0] * reach, 70.0 + d[1] * reach * 1.2]], false, &["fuel_system.full_load_quantity", "diesel.mixing_constant"]);
    }
    sh.text(0.0, -46.0, Align2::CENTER_TOP, tf!("full load {} · smoke λ ≥ {}", sh.val("fuel_system.full_load_quantity"), sh.val("fuel_system.smoke_lambda")), &["fuel_system.full_load_quantity", "fuel_system.smoke_lambda"], 10.5);
    // Heat release: delay then premixed spike, then diffusion hump.
    let (x0, y0) = (100.0, -40.0);
    sh.poly(&[[x0, y0], [x0 + 150.0, y0]], false, &[]);
    sh.poly(&[[x0, y0], [x0, y0 + 110.0]], false, &[]);
    let delay = 18.0 + (55.0 - sh.num("diesel.cetane") as f32).max(0.0) * 0.6;
    let pm = 6.0 + sh.num("diesel.premixed_duration") as f32 * 1e3 * 2.0;
    sh.poly(&[[x0 + 4.0, y0], [x0 + 4.0, y0 + 10.0], [x0 + 24.0, y0 + 10.0], [x0 + 24.0, y0]], false, &[]);
    sh.dim([x0 + 4.0, y0 + 16.0], [x0 + 4.0 + delay, y0 + 16.0], 0.0, &tf!("delay (cetane {})", sh.val("diesel.cetane")), &["diesel.cetane"]);
    let spike: Vec<[f32; 2]> = (0..=30).map(|i| i as f32 / 30.0).map(|f| [x0 + 4.0 + delay + f * pm, y0 + 80.0 * (PI * f).sin()]).collect();
    sh.poly(&spike, false, &["diesel.premixed_duration"]);
    let hump: Vec<[f32; 2]> = (0..=40).map(|i| i as f32 / 40.0).map(|f| [x0 + 4.0 + delay + pm * 0.5 + f * 90.0, y0 + 32.0 * (PI * f).sin().powf(0.7)]).collect();
    sh.poly(&hump, false, &["diesel.mixing_constant"]);
    sh.text(x0 + 75.0, y0 + 112.0, Align2::CENTER_BOTTOM, t!("heat release"), &[], 10.5);
}

// ---------------------------------------------------------------------------------------------
// Démarreur: ring gear and pinion in mesh, starter motor with its solenoid and shift fork, battery,
// torque–speed line.

/// Spur gear outline: `teeth` teeth between radii `r_root` and `r_tip`, turned by `rot`.
#[allow(clippy::too_many_arguments)]
fn gear(sh: &Sheet, cx: f32, cy: f32, r_root: f32, r_tip: f32, teeth: usize, rot: f32, ids: &[&str], density: f32) {
    let n = teeth * 4;
    let pts: Vec<[f32; 2]> = (0..n)
        .map(|i| {
            let a = rot + i as f32 / n as f32 * TAU;
            let r = if matches!(i % 4, 1 | 2) { r_tip } else { r_root };
            [cx + r * a.cos(), cy + r * a.sin()]
        })
        .collect();
    if density > 0.0 {
        sh.fill(&pts, ids, density);
    }
    sh.poly(&pts, true, ids);
}

fn starter(sh: &Sheet) {
    let motor: &[&str] = &["starter.free_speed", "starter.stall_torque"];
    let batt: &[&str] = &["starter.battery_voltage"];
    let (zr, zp) = (60usize, 10usize);
    let (cx, r) = (-55.0f32, 70.0f32);
    let rp = r * zp as f32 / zr as f32;
    let rot = sh.t * 0.35;
    // Ring gear on the flywheel, pinion meshing on its right.
    sh.circle(cx, 0.0, r - 6.0, &["inertia.flywheel"], 0.05);
    gear(sh, cx, 0.0, r, r + 4.0, zr, -rot, &[], 0.0);
    sh.circle(cx, 0.0, 14.0, &[], 0.2);
    for k in 0..6 {
        let a = k as f32 / 6.0 * TAU - rot;
        sh.circle(cx + 32.0 * a.cos(), 32.0 * a.sin(), 3.0, &[], 0.15);
    }
    let px = cx + r + 2.0 + rp;
    let half_tooth = PI / zp as f32;
    gear(sh, px, 0.0, rp, rp + 4.0, zp, rot * zr as f32 / zp as f32 + half_tooth, motor, 0.15);
    sh.circle(px, 0.0, 2.5, &[], 0.5);
    // Motor: drive housing (nose), yoke with field coils, end cap with brushes; shaft to the pinion.
    let (x0, x1, x2, x3) = (px + 14.0, px + 30.0, px + 95.0, px + 106.0);
    sh.poly(&[[px, 2.5], [x0, 2.5]], false, motor);
    sh.poly(&[[px, -2.5], [x0, -2.5]], false, motor);
    sh.fill(&[[x0, -12.0], [x0, 12.0], [x1, 19.0], [x1, -19.0]], motor, 0.06);
    sh.poly(&[[x0, -12.0], [x0, 12.0], [x1, 19.0], [x1, -19.0]], true, motor);
    sh.rect(x1, -22.0, x2, 22.0, motor, 0.08);
    for k in 0..6 {
        let x = x1 + 8.0 + k as f32 * 10.0;
        sh.poly(&[[x, -22.0], [x, -14.0]], false, motor);
        sh.poly(&[[x, 22.0], [x, 14.0]], false, motor);
    }
    sh.rect(x1 + 6.0, -7.0, x2 - 6.0, 7.0, motor, 0.12); // armature
    sh.fill(&[[x2, -17.0], [x2, 17.0], [x3, 12.0], [x3, -12.0]], motor, 0.10);
    sh.poly(&[[x2, -17.0], [x2, 17.0], [x3, 12.0], [x3, -12.0]], true, motor);
    // Solenoid on top with its two terminals, plunger and shift fork down to the pinion.
    let (sx0, sx1, sy0, sy1) = (x1 + 4.0, x2 - 6.0, 24.0, 44.0);
    sh.rect(sx0, sy0, sx1, sy1, motor, 0.08);
    for tx in [sx1 - 22.0, sx1 - 8.0] {
        sh.rect(tx - 3.0, sy1, tx + 3.0, sy1 + 6.0, batt, 0.3);
    }
    sh.rect(sx0 - 12.0, 31.0, sx0, 37.0, motor, 0.2);
    sh.poly(&[[sx0 - 12.0, 34.0], [px + 10.0, 30.0], [px + 4.0, rp + 5.0]], false, motor);
    sh.circle(px + 10.0, 30.0, 2.0, &[], 0.4);
    sh.text((x1 + x2) / 2.0, -26.0, Align2::CENTER_TOP, t!("starter motor · solenoid"), motor, 10.5);
    // Battery: case, cells, terminals, cable to the solenoid.
    let (bx0, bx1, by0, by1) = (px + 20.0, px + 100.0, -80.0, -48.0);
    sh.rect(bx0, by0, bx1, by1, batt, 0.08);
    for k in 1..6 {
        let x = bx0 + k as f32 * (bx1 - bx0) / 6.0;
        sh.poly(&[[x, by0 + 4.0], [x, by1 - 4.0]], false, batt);
    }
    sh.rect(bx0 + 8.0, by1, bx0 + 18.0, by1 + 5.0, batt, 0.3);
    sh.rect(bx1 - 18.0, by1, bx1 - 8.0, by1 + 5.0, batt, 0.3);
    sh.text(bx0 + 13.0, by1 + 7.0, Align2::CENTER_BOTTOM, "+", batt, 11.0);
    sh.text(bx1 - 13.0, by1 + 7.0, Align2::CENTER_BOTTOM, "−", batt, 11.0);
    sh.poly(&[[bx0 + 13.0, by1 + 5.0], [bx0 + 13.0, -36.0], [x3 + 14.0, -36.0], [x3 + 14.0, sy1 + 14.0], [sx1 - 8.0, sy1 + 14.0], [sx1 - 8.0, sy1 + 6.0]], false, batt);
    sh.text((bx0 + bx1) / 2.0, by0 - 3.0, Align2::CENTER_TOP, tf!("battery {}", sh.val("starter.battery_voltage")), batt, 11.0);
    // Torque–speed characteristic, upper right.
    let (gx0, gy0, w, h) = (px + 125.0, 38.0, 70.0, 50.0);
    sh.poly(&[[gx0, gy0], [gx0 + w, gy0]], false, &[]);
    sh.poly(&[[gx0, gy0], [gx0, gy0 + h]], false, &[]);
    sh.poly(&[[gx0, gy0 + h * 0.9], [gx0 + w * 0.9, gy0]], false, motor);
    sh.text(gx0 + 3.0, gy0 + h * 0.95, Align2::LEFT_BOTTOM, tf!("stall {}", sh.val("starter.stall_torque")), &["starter.stall_torque"], 9.5);
    sh.text(gx0 + w, gy0 - 3.0, Align2::RIGHT_TOP, tf!("no load {}", sh.val("starter.free_speed")), &["starter.free_speed"], 9.5);
    sh.text(gx0 + w / 2.0, gy0 + h + 4.0, Align2::CENTER_BOTTOM, t!("torque / speed"), &[], 9.5);
    sh.text(cx, r + 10.0, Align2::CENTER_BOTTOM, tf!("ring gear · decompressor: lift {}", sh.val("starter.decompressor_lift")), &["starter.decompressor_lift"], 10.5);
}

// ---------------------------------------------------------------------------------------------
// Inertie: crankshaft and flywheel.

fn inertia(sh: &Sheet) {
    let th = sh.t;
    // Crankshaft side view.
    sh.poly(&[[-130.0, 0.0], [40.0, 0.0]], false, &[]);
    for k in 0..3 {
        let x = -110.0 + k as f32 * 55.0;
        sh.rect(x, -30.0, x + 10.0, 30.0, &[], 0.08);
        let off = 18.0 * (th + k as f32 * PI).sin();
        sh.rect(x + 10.0, off - 6.0, x + 30.0, off + 6.0, &[], 0.1);
        sh.rect(x + 30.0, -30.0, x + 40.0, 30.0, &[], 0.08);
    }
    // Flywheel disc seen edge-on and face-on.
    sh.rect(50.0, -80.0, 70.0, 80.0, &["inertia.flywheel"], 0.12);
    sh.circle(110.0, 0.0, 30.0, &["inertia.flywheel"], 0.06);
    sh.poly(&[[110.0, 0.0], [110.0 + 30.0 * th.cos(), 30.0 * th.sin()]], false, &["inertia.flywheel"]);
    sh.text(60.0, 84.0, Align2::CENTER_BOTTOM, tf!("flywheel J = {}", sh.val("inertia.flywheel")), &["inertia.flywheel"], 11.5);
}

// ---------------------------------------------------------------------------------------------
// Thermique: block with coolant jacket, radiator, heat paths.

fn thermal(sh: &Sheet) {
    let split: &[&str] = &["heat.surface_split"];
    // Block section around one cylinder with the coolant jacket.
    sh.rect(-120.0, -60.0, -20.0, 80.0, &[], 0.05);
    sh.rect(-100.0, -40.0, -40.0, 60.0, split, 0.0);
    sh.fill(&[[-112.0, -40.0], [-104.0, -40.0], [-104.0, 70.0], [-112.0, 70.0]], &[], 0.18);
    sh.fill(&[[-36.0, -40.0], [-28.0, -40.0], [-28.0, 70.0], [-36.0, 70.0]], &[], 0.18);
    sh.rect(-98.0, 0.0, -42.0, 30.0, split, 0.1);
    sh.text(-70.0, 64.0, Align2::CENTER_BOTTOM, t!("head / piston / liner"), split, 10.0);
    // Radiator.
    sh.rect(60.0, -50.0, 120.0, 70.0, &[], 0.04);
    for k in 0..12 {
        let y = -45.0 + k as f32 * 10.0;
        sh.poly(&[[60.0, y], [120.0, y]], false, &[]);
    }
    sh.poly(&[[-20.0, 60.0], [60.0, 60.0]], false, &[]);
    sh.poly(&[[-20.0, -40.0], [60.0, -40.0]], false, &[]);
    sh.circle(20.0, 60.0, 7.0, &[], 0.2);
    sh.text(20.0, 70.0, Align2::CENTER_BOTTOM, "thermostat", &[], 10.0);
    // Ambient air.
    for k in 0..4 {
        let y = -30.0 + k as f32 * 25.0;
        let f = (sh.t * 0.7 + k as f32 * 0.3).fract();
        sh.poly(&[[170.0 - f * 30.0, y], [150.0 - f * 30.0, y]], false, &["thermal.ambient_temperature"]);
    }
    sh.text(150.0, 84.0, Align2::CENTER_BOTTOM, tf!("ambient air {}", sh.val("thermal.ambient_temperature")), &["thermal.ambient_temperature"], 11.0);
    sh.text(0.0, -80.0, Align2::CENTER_TOP, tf!("thermal acceleration × {}", sh.val("thermal.acceleration")), &["thermal.acceleration"], 10.5);
}

// ---------------------------------------------------------------------------------------------
// Deux temps: cylinder with ports and the crankcase pump.

fn two_stroke(sh: &Sheet) {
    let deck = cylinder_section(sh, sh.t * 0.6, false);
    let (b, s, l, r, hc, _) = kin_mm(sh.cfg);
    let top_tdc = r + l + hc;
    let wall = 0.09 * b;
    // Exhaust and transfer ports opened by the piston.
    sh.rect(b / 2.0, top_tdc - s * 0.55, b / 2.0 + wall + 30.0, top_tdc - s * 0.2, &[], 0.08);
    sh.text(b / 2.0 + wall + 32.0, top_tdc - s * 0.35, Align2::LEFT_CENTER, t!("exhaust"), &[], 10.5);
    sh.rect(-b / 2.0 - wall - 30.0, top_tdc - s * 0.85, -b / 2.0, top_tdc - s * 0.6, &[], 0.08);
    sh.text(-b / 2.0 - wall - 32.0, top_tdc - s * 0.72, Align2::RIGHT_CENTER, t!("transfer"), &[], 10.5);
    // Crankcase.
    sh.circle(0.0, 0.0, 1.55 * r + 10.0, &["two_stroke.crankcase_compression_ratio"], 0.05);
    sh.text(0.0, -1.55 * r - 14.0, Align2::CENTER_TOP, tf!("crankcase pump ε {}", sh.val("two_stroke.crankcase_compression_ratio")), &["two_stroke.crankcase_compression_ratio"], 11.0);
    let _ = deck;
}

fn generic(sh: &Sheet) {
    cylinder_section(sh, sh.t * 0.5, false);
}

// ---------------------------------------------------------------------------------------------
// Architecture: front view of the banks, top view of the cylinders with their firing order.

/// Units of the architecture sheet: front view on the left, top view on the right.
fn architecture(sh: &Sheet) {
    use sim_core::engine::Arrangement;
    let cfg = sh.cfg;
    let n = cfg.cylinders.len();
    let cycle = cfg.cycle_angle() as f32;
    let count: &[&str] = &["engine.cylinders"];
    let shape: &[&str] = &["engine.arrangement", "engine.bank_angle"];
    let theta = (sh.t * SHEET_OMEGA).rem_euclid(cycle);
    // --- Front view: crankcase, and one cylinder per bank ---
    let (cx, cy) = (-125.0f32, -35.0f32);
    let half = match cfg.arrangement {
        Arrangement::Inline => None,
        Arrangement::V { bank_angle } => Some(0.5 * bank_angle as f32),
        Arrangement::Flat => Some(FRAC_PI_2),
    };
    let (b, s, l, _, _, _) = kin_mm(cfg);
    // The whole bank, head and axis included, stays within 82 units of the crankshaft.
    let k = (46.0 / b.max(0.6 * s)).min(82.0 / (0.5 * s + l + 0.225 * b + 0.25 * b));
    let (hb, r, rod) = (0.5 * b * k, 0.5 * s * k, l * k);
    let deck = r + rod + 0.45 * hb;
    let tilts: Vec<f32> = half.map_or(vec![0.0], |h| vec![-h, h]);
    sh.circle(cx, cy, 1.5 * r + 7.0, &[], 0.06);
    sh.circle(cx, cy, 5.0, &[], 0.4);
    for (bank, &a) in tilts.iter().enumerate() {
        let (ax, nx) = ([a.sin(), a.cos()], [a.cos(), -a.sin()]);
        let pt = |u: f32, v: f32| [cx + nx[0] * u + ax[0] * v, cy + nx[1] * u + ax[1] * v];
        let quad = |u0: f32, v0: f32, u1: f32, v1: f32, d: f32, ids: &[&str]| {
            let q = [pt(u0, v0), pt(u1, v0), pt(u1, v1), pt(u0, v1)];
            sh.fill(&q, ids, d);
            sh.poly(&q, true, ids);
        };
        let v0 = 1.5 * r + 4.0;
        quad(-hb - 5.0, v0, -hb, deck, 0.12, shape);
        quad(hb, v0, hb + 5.0, deck, 0.12, shape);
        quad(-hb - 5.0, deck, hb + 5.0, deck + 16.0, 0.10, shape);
        // First cylinder of the bank on the sheet clock; its crank pin follows its firing angle.
        let first = cfg.cylinders.iter().find(|c| c.bank == bank).map_or(0.0, |c| c.firing_angle as f32);
        let q = theta - first;
        let pin_v = r * q.cos() + (rod * rod - (r * q.sin()).powi(2)).max(0.0).sqrt();
        let top = pin_v + 0.35 * hb;
        quad(-hb + 0.8, top - 0.75 * hb, hb - 0.8, top, 0.16, &[]);
        let big = pt(r * q.sin(), r * q.cos());
        sh.poly(&[pt(0.0, pin_v), big], false, &[]);
        sh.poly(&[[cx, cy], big], false, &[]);
        sh.circle(big[0], big[1], 3.0, &[], 0.4);
        sh.dashed([cx, cy], pt(0.0, deck + 22.0), shape);
    }
    if let (Some(h), Arrangement::V { .. }) = (half, cfg.arrangement) {
        let ra = deck + 20.0;
        sh.arc(cx, cy, ra, FRAC_PI_2 - h, FRAC_PI_2 + h, &["engine.bank_angle"]);
        sh.text(cx, cy + ra + 4.0, Align2::CENTER_BOTTOM, sh.val("engine.bank_angle"), &["engine.bank_angle"], 12.0);
        sh.handle(cx + ra * h.sin(), cy + ra * h.cos(), "engine.bank_angle", move |x, y| 2.0 * (x - cx).atan2(y - cy).abs() as f64);
    }
    sh.text(cx, -108.0, Align2::CENTER_TOP, if n == 1 { tf!("{} cylinder · {}", sh.val("engine.cylinders"), sh.val("engine.arrangement")) } else { tf!("{} cylinders · {}", sh.val("engine.cylinders"), sh.val("engine.arrangement")) }, &["engine.cylinders", "engine.arrangement"], 13.0);
    let total = cfg.kin.displacement() * n as f64 * 1e6;
    sh.text(cx, -121.0, Align2::CENTER_TOP, tf!("displacement {total:.0} cm³"), count, 10.5);
    // --- Top view: bores along the crankshaft, numbered, lit while they fire ---
    let end = cfg.cylinders.iter().map(|c| c.axial as f32).fold(0.0, f32::max) * 1e3;
    let banks = tilts.len();
    let f = (215.0 / (end + 1.25 * b)).min(if banks == 2 { 52.0 } else { 80.0 } / b);
    let (x0, y0) = (112.0 - 0.5 * f * end, 45.0f32);
    let rad = 0.5 * b * f;
    let row = |bank: usize| if banks == 1 { y0 } else if bank == 0 { y0 + 1.25 * rad } else { y0 - 1.25 * rad };
    let (xa, xb) = (x0 - 1.25 * rad, x0 + f * end + 1.25 * rad);
    let (ya, yb) = (row(banks - 1) - 1.25 * rad, row(0) + 1.25 * rad);
    sh.rect(xa, ya, xb, yb, count, 0.05);
    sh.dashed([xa - 6.0, y0], [xb + 6.0, y0], &[]);
    let small = (0.5 * rad * sh.k).clamp(7.0, 15.0);
    for (i, c) in cfg.cylinders.iter().enumerate() {
        let (x, y) = (x0 + f * c.axial as f32 * 1e3, row(c.bank));
        let since = (theta - c.firing_angle as f32).rem_euclid(cycle);
        let glow = (1.0 - since / PI).max(0.0);
        if glow > 0.0 {
            sh.p.circle_filled(sh.s(x, y), rad * sh.k, hot_ink().gamma_multiply(0.45 * glow));
        }
        sh.circle(x, y, rad, count, 0.08);
        sh.text(x, y, Align2::CENTER_CENTER, i + 1, count, small);
    }
    // --- Firings over the cycle ---
    let mut order: Vec<usize> = (0..n).collect();
    order.sort_by(|a, b| cfg.cylinders[*a].firing_angle.total_cmp(&cfg.cylinders[*b].firing_angle));
    // Crank pins seen from the front, cylinder 1 at top dead centre; a pin is dragged around the shaft.
    let (vx, vy, vr) = (-20.0f32, -68.0f32, 17.0f32);
    let tilt = |i: usize| tilts[cfg.cylinders[i].bank.min(tilts.len() - 1)];
    sh.circle(vx, vy, 4.0, &[], 0.4);
    let mut places: Vec<(f32, u32)> = Vec::new();
    for (i, c) in cfg.cylinders.iter().enumerate() {
        let a = tilt(i) - c.firing_angle as f32;
        let id = format!("crank.{}", i + 1);
        let ids: &[&str] = if i == 0 { &["engine.crank"] } else { &["engine.crank", &id] };
        let (px, py) = (vx + vr * a.sin(), vy + vr * a.cos());
        sh.poly(&[[vx, vy], [px, py]], false, ids);
        sh.circle(px, py, 3.2, ids, 0.35);
        if i > 0 {
            let a1 = tilt(0);
            sh.handle(px, py, &id, move |x, y| (a1 - (x - vx).atan2(y - vy)).rem_euclid(TAU) as f64);
        }
        // Numbers of the cylinders on the same pin side by side, outwards.
        let near = |p: &&mut (f32, u32)| (p.0 - a).cos() > 0.999;
        let rank = match places.iter_mut().find(near) {
            Some(p) => {
                p.1 += 1;
                p.1
            }
            None => {
                places.push((a, 0));
                0
            }
        };
        let d = vr + 8.0 + 7.5 * rank as f32;
        if rank < 3 {
            sh.text(vx + d * a.sin(), vy + d * a.cos(), Align2::CENTER_CENTER, if rank == 2 && n > 6 { "…".into() } else { (i + 1).to_string() }, ids, 10.0);
        }
    }
    if n > 1 {
        sh.text(vx, -134.0, Align2::CENTER_TOP, tf!("crankshaft: {}", sh.val("engine.crank")), &["engine.crank"], 10.5);
    }
    if n == 2 {
        sh.text(vx, -147.0, Align2::CENTER_TOP, tf!("phase {}", sh.val("crank.2")), &["crank.2"], 10.5);
    }
    let (gx, gw, gy) = (30.0f32, 185.0f32, -66.0f32);
    sh.poly(&[[gx, gy], [gx + gw, gy]], false, &[]);
    for (j, &c) in order.iter().enumerate() {
        let x = gx + gw * cfg.cylinders[c].firing_angle as f32 / cycle;
        let id = format!("firing.{}", c + 1);
        let ids: &[&str] = &["engine.cylinders", "engine.crank", &id];
        sh.poly(&[[x, gy], [x, gy + 12.0]], false, ids);
        if c > 0 {
            sh.handle(x, gy + 5.0, &id, move |x, _| ((x - gx) / gw).clamp(0.0, 1.0) as f64 * cycle as f64);
        }
        // Two levels when the numbers would touch.
        let up = if n > 12 && j % 2 == 1 { 9.0 } else { 0.0 };
        sh.text(x, gy + 14.0 + up, Align2::CENTER_BOTTOM, c + 1, count, if n > 12 { 9.0 } else { 11.0 });
    }
    let x = gx + gw * theta / cycle;
    sh.poly(&[[x, gy - 4.0], [x, gy + 12.0]], false, shape);
    sh.text(gx, gy - 6.0, Align2::LEFT_TOP, "0°", &[], 9.5);
    sh.text(gx + gw, gy - 6.0, Align2::RIGHT_TOP, format!("{:.0}°", cycle.to_degrees()), &[], 9.5);
    // Intervals between successive firings.
    let at = |j: usize| cfg.cylinders[order[j % n]].firing_angle as f32 + if j >= n { cycle } else { 0.0 };
    let gaps: Vec<i32> = (0..n).map(|j| (at(j + 1) - at(j)).to_degrees().round() as i32).collect();
    let list = if n <= 12 { format!(" {}", order.iter().map(|c| (c + 1).to_string()).collect::<Vec<_>>().join("-")) } else { String::new() };
    let gap = if gaps.iter().all(|g| (g - gaps[0]).abs() <= 1) {
        tf!("every {}°", gaps[0])
    } else if n <= 8 {
        tf!("intervals {}°", gaps.iter().map(|g| g.to_string()).collect::<Vec<_>>().join("-"))
    } else {
        t!("uneven intervals").into()
    };
    sh.text(gx + gw / 2.0, gy - 18.0, Align2::CENTER_TOP, tf!("firing order{list}"), count, 10.5);
    sh.text(gx + gw / 2.0, gy - 29.0, Align2::CENTER_TOP, gap, count, 10.5);
}

// ---------------------------------------------------------------------------------------------
// Calculateur: the opened housing with its board, the sensors on the left, the actuators on the right.

fn control_unit(sh: &Sheet) {
    let cfg = sh.cfg;
    let e = &cfg.ecu;
    let inj = sim_core::ecu::has_injection(cfg);
    let on: &[&str] = &["ecu.enabled"];
    let looped: &[&str] = &["ecu.closed_loop", "ecu.gain", "ecu.limit"];
    let learn: &[&str] = &["ecu.learning"];
    let probe: &[&str] = &["ecu.switching", "ecu.sensor_time", "ecu.sensor_heating"];
    let flow: &[&str] = &["ecu.injector_error"];
    // --- Housing: cast aluminium with fins, four ears, cover cut open on the board ---
    let (x0, x1, y0, y1) = (-88.0f32, 88.0f32, -48.0f32, 72.0f32);
    for (x, s) in [(x0, -1.0f32), (x1, 1.0)] {
        for y in [y0 + 14.0, y1 - 14.0] {
            sh.poly(&[[x, y - 8.0], [x + s * 9.0, y - 8.0], [x + s * 14.0, y - 4.0], [x + s * 14.0, y + 4.0], [x + s * 9.0, y + 8.0], [x, y + 8.0]], false, &[]);
            sh.circle(x + s * 7.0, y, 3.0, &[], 0.0);
        }
    }
    let c = 6.0;
    let shell = [[x0 + c, y0], [x1 - c, y0], [x1, y0 + c], [x1, y1 - c], [x1 - c, y1], [x0 + c, y1], [x0, y1 - c], [x0, y0 + c]];
    sh.fill(&shell, &[], 0.05);
    sh.poly(&shell, true, &[]);
    // Cooling fins along the upper edge.
    for i in 0..21 {
        let x = x0 + 14.0 + i as f32 * 7.4;
        sh.rect(x - 1.4, y1, x + 1.4, y1 + 7.0, &[], 0.12);
    }
    let (bx0, bx1, by0, by1) = (x0 + 7.0, x1 - 7.0, y0 + 7.0, y1 - 7.0);
    sh.rect(bx0, by0, bx1, by1, &[], 0.06);
    for (x, y) in [(bx0 + 5.0, by0 + 5.0), (bx1 - 5.0, by0 + 5.0), (bx0 + 5.0, by1 - 5.0), (bx1 - 5.0, by1 - 5.0)] {
        sh.circle(x, y, 2.2, &[], 0.3);
    }
    // --- Connector: two rows of pins below the board, with its two locking tabs ---
    sh.rect(-62.0, y0 - 17.0, 62.0, y0, &[], 0.14);
    for x in [-66.0f32, 62.0] {
        sh.rect(x, y0 - 13.0, x + 4.0, y0 - 4.0, &[], 0.2);
    }
    for r in 0..2 {
        for i in 0..22 {
            let (x, y) = (-57.75 + i as f32 * 5.5, y0 - 5.5 - r as f32 * 6.5);
            sh.rect(x - 1.1, y - 1.6, x + 1.1, y + 1.6, &[], 0.45);
        }
    }
    // --- Microcontroller, pins on its four sides ---
    let (mx, my, mh) = (-2.0f32, 22.0f32, 17.0f32);
    for i in 0..11 {
        let u = -mh + 3.0 + i as f32 * (2.0 * mh - 6.0) / 10.0;
        for q in [[[mx + u, my + mh], [mx + u, my + mh + 4.0]], [[mx + u, my - mh], [mx + u, my - mh - 4.0]], [[mx + mh, my + u], [mx + mh + 4.0, my + u]], [[mx - mh, my + u], [mx - mh - 4.0, my + u]]] {
            sh.poly(&q, false, on);
        }
    }
    sh.rect(mx - mh, my - mh, mx + mh, my + mh, on, 0.22);
    sh.circle(mx - mh + 4.0, my + mh - 4.0, 1.4, on, 0.6);
    sh.text(mx, my + 6.0, Align2::CENTER_CENTER, t!("maps"), on, 10.0);
    sh.text(mx, my - 5.0, Align2::CENTER_CENTER, sh.val("ecu.enabled"), on, 12.0);
    // --- Memory with the filling and advance maps of this engine ---
    let maps = [(&e.ve, t!("filling"), inj), (&e.advance, t!("advance"), true)];
    for (i, (m, name, used)) in maps.into_iter().enumerate() {
        let (x, y, w, h) = (-72.0f32, 27.0 - i as f32 * 41.0, 38.0f32, 28.0f32);
        let (nx, ny) = (m.speeds().len(), m.loads().len());
        let (lo, hi) = m.values().iter().fold((f64::MAX, f64::MIN), |a, v| (a.0.min(*v), a.1.max(*v)));
        for (q, v) in m.values().iter().enumerate() {
            let (cx, cy) = ((q % nx) as f32, (q / nx) as f32);
            let level = ((v - lo) / (hi - lo).max(1e-9)) as f32;
            let a = sh.s(x + w * cx / nx as f32, y + h * (cy + 1.0) / ny as f32);
            let b = sh.s(x + w * (cx + 1.0) / nx as f32, y + h * cy / ny as f32);
            let col = if used && e.enabled { hot_ink() } else { ink() };
            sh.p.rect_filled(Rect::from_min_max(a, b).shrink(0.4), 0.0, col.gamma_multiply(0.08 + 0.55 * level));
        }
        sh.rect(x, y, x + w, y + h, on, 0.0);
        sh.text(x + w / 2.0, y - 1.5, Align2::CENTER_TOP, name, on, 9.0);
        // Bus to the microcontroller.
        for j in 0..3 {
            let d = j as f32 * 3.0;
            let ym = my + 8.0 - i as f32 * 14.0 - d;
            sh.poly(&[[x + w, y + h - 6.0 - d], [x + w + 5.0 + d, y + h - 6.0 - d], [x + w + 5.0 + d, ym], [mx - mh - 4.0, ym]], false, on);
        }
    }
    // --- Power stage: drivers, capacitors, coil, tracks to the connector ---
    for i in 0..4 {
        let x = 34.0 + (i % 2) as f32 * 20.0;
        let y = 30.0 - (i / 2) as f32 * 20.0;
        let ids: &[&str] = if i < 2 { flow } else { &[] };
        sh.rect(x, y, x + 14.0, y + 11.0, ids, 0.16);
        for j in 0..4 {
            let u = x + 2.2 + j as f32 * 3.2;
            sh.poly(&[[u, y], [u, y - 2.6]], false, ids);
        }
    }
    for x in [38.0f32, 52.0, 66.0] {
        sh.circle(x, 54.0, 5.2, &[], 0.12);
        sh.poly(&[[x - 3.7, 57.7], [x + 3.7, 57.7]], false, &[]);
    }
    for i in 0..6 {
        let x = 34.0 + i as f32 * 6.0;
        sh.poly(&[[x, 7.0], [x, -12.0 - i as f32 * 2.5], [x - 22.0, -30.0 - i as f32], [x - 22.0, y0]], false, if i < 3 { flow } else { &[] });
    }
    for i in 0..5 {
        let x = -14.0 + i as f32 * 6.0;
        sh.poly(&[[x, my - mh - 4.0], [x, -20.0], [x - 26.0, -34.0], [x - 26.0, y0]], false, if i < 2 { probe } else { &[] });
    }
    // Quartz.
    sh.rect(14.0, -14.0, 26.0, -8.0, &[], 0.25);
    // --- Signals running along the harness ---
    let wire = |pts: &[[f32; 2]], ids: &[&str], live: bool, inward: bool| {
        sh.poly(pts, false, ids);
        let len = |a: [f32; 2], b: [f32; 2]| ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2)).sqrt();
        let total: f32 = pts.windows(2).map(|w| len(w[0], w[1])).sum();
        if !live {
            return;
        }
        for k in 0..3 {
            let mut f = (sh.t * 0.22 + k as f32 / 3.0).fract();
            if !inward {
                f = 1.0 - f;
            }
            let mut d = f * total;
            for w in pts.windows(2) {
                let l = len(w[0], w[1]);
                if d <= l {
                    let q = d / l.max(1e-3);
                    sh.p.circle_filled(sh.s(w[0][0] + (w[1][0] - w[0][0]) * q, w[0][1] + (w[1][1] - w[0][1]) * q), 2.4, hot_ink());
                    break;
                }
                d -= l;
            }
        }
    };
    let live = e.enabled;
    let plug = y0 - 17.0;
    // Crank sensor on its toothed wheel (two teeth missing).
    let (wx, wy) = (-176.0f32, 62.0f32);
    let teeth = 24;
    for i in 0..teeth - 2 {
        let a = i as f32 / teeth as f32 * TAU - sh.t * 0.6;
        let h = 0.5 * PI / teeth as f32;
        let p = |r: f32, a: f32| [wx + r * a.cos(), wy + r * a.sin()];
        sh.poly(&[p(18.0, a - h), p(22.0, a - h), p(22.0, a + h), p(18.0, a + h)], true, &[]);
    }
    sh.circle(wx, wy, 18.0, &[], 0.05);
    sh.circle(wx, wy, 4.0, &[], 0.3);
    sh.rect(wx + 24.0, wy - 4.0, wx + 40.0, wy + 4.0, &[], 0.2);
    wire(&[[wx + 40.0, wy], [-112.0, wy], [-112.0, -92.0], [-50.0, -92.0], [-50.0, plug]], &[], live, true);
    sh.text(wx, wy + 25.0, Align2::CENTER_BOTTOM, t!("speed and position"), &[], 10.0);
    // Intake pressure and temperature sensor.
    let (px, py) = (-170.0f32, 8.0f32);
    sh.rect(px - 13.0, py - 9.0, px + 13.0, py + 9.0, &[], 0.12);
    sh.rect(px - 4.0, py - 17.0, px + 4.0, py - 9.0, &[], 0.2);
    sh.rect(px + 13.0, py - 5.0, px + 22.0, py + 5.0, &[], 0.2);
    wire(&[[px + 22.0, py], [-118.0, py], [-118.0, -98.0], [-38.0, -98.0], [-38.0, plug]], &[], live, true);
    sh.text(px, py - 19.0, Align2::CENTER_TOP, if e.load_axis == sim_core::ecu::LoadAxis::Pressure { t!("intake pressure") } else { t!("throttle position") }, &[], 10.0);
    // Ignition: one coil on its plug, lit on the sheet clock.
    let (sx, sy) = (170.0f32, 20.0f32);
    let spark = (sh.t * 1.3).fract() < 0.15;
    sh.rect(sx - 9.0, sy + 18.0, sx + 9.0, sy + 34.0, &[], 0.14);
    sh.rect(sx - 4.0, sy - 2.0, sx + 4.0, sy + 18.0, &[], 0.08);
    sh.rect(sx - 6.0, sy - 9.0, sx + 6.0, sy - 2.0, &[], 0.25);
    sh.rect(sx - 3.5, sy - 20.0, sx + 3.5, sy - 9.0, &[], 0.12);
    sh.poly(&[[sx + 3.5, sy - 20.0], [sx + 3.5, sy - 26.0], [sx - 1.0, sy - 26.0]], false, &[]);
    if spark && live {
        star(sh, sx, sy - 23.0, 6.0, on);
    }
    wire(&[[38.0, plug], [38.0, -98.0], [118.0, -98.0], [118.0, sy + 26.0], [sx - 9.0, sy + 26.0]], &[], live, true);
    sh.text(sx, sy + 38.0, Align2::CENTER_BOTTOM, t!("coil and plug"), &[], 10.0);
    if !inj {
        sh.text(0.0, -108.0, Align2::CENTER_TOP, t!("no injectors: only the advance follows its map"), &[], 10.5);
        return;
    }
    // Lambda sensor in the exhaust wall.
    let (lx, ly) = (-170.0f32, -62.0f32);
    sh.poly(&[[lx - 34.0, ly - 14.0], [lx + 30.0, ly - 14.0]], false, &[]);
    sh.poly(&[[lx - 34.0, ly - 34.0], [lx + 30.0, ly - 34.0]], false, &[]);
    sh.rect(lx - 3.5, ly - 25.0, lx + 3.5, ly - 14.0, probe, 0.3);
    sh.rect(lx - 7.0, ly - 14.0, lx + 7.0, ly - 7.0, probe, 0.25);
    sh.rect(lx - 5.0, ly - 7.0, lx + 5.0, ly + 9.0, probe, 0.12);
    wire(&[[lx, ly + 9.0], [lx, ly + 17.0], [-124.0, ly + 17.0], [-124.0, -104.0], [-26.0, -104.0], [-26.0, plug]], probe, live && e.closed_loop, true);
    sh.text(lx + 34.0, ly - 37.0, Align2::RIGHT_TOP, tf!("switching sensor: {}", sh.val("ecu.switching")), &["ecu.switching"], 10.0);
    sh.text(lx + 34.0, ly - 48.0, Align2::RIGHT_TOP, tf!("response {} · heating {}", sh.val("ecu.sensor_time"), sh.val("ecu.sensor_heating")), &["ecu.sensor_time", "ecu.sensor_heating"], 10.0);
    // Injector.
    let tip = [150.0f32, -92.0f32];
    injector(sh, tip, [0.5, 0.866], flow);
    if (sh.t * 1.3 + 0.4).fract() < 0.35 && live {
        for k in 0..9 {
            let f = ((k as f32 * 0.21) + sh.t * 1.7).fract();
            let side = (k as f32 * 2.3).sin() * f * 6.0;
            sh.circle(tip[0] - f * 9.0 + side, tip[1] - f * 15.0 - side * 0.5, 0.9, flow, 0.6);
        }
    }
    wire(&[[50.0, plug], [50.0, -92.0], [112.0, -92.0], [112.0, -50.0], [171.0, -50.0]], flow, live, true);
    sh.text(206.0, -112.0, Align2::RIGHT_TOP, tf!("real / declared flow {}", sh.val("ecu.injector_error")), flow, 10.0);
    // Loop and learning, under the harness.
    sh.text(0.0, -110.0, Align2::CENTER_TOP, tf!("lambda correction: {} · speed {} · limit ± {}", sh.val("ecu.closed_loop"), sh.val("ecu.gain"), sh.val("ecu.limit")), looped, 10.5);
    sh.text(0.0, -122.0, Align2::CENTER_TOP, tf!("learning: {} · speed {}", sh.val("ecu.learning"), sh.val("ecu.learning_rate")), learn, 10.5);
}

// ---------------------------------------------------------------------------------------------
// Conduits: the duct network laid out from the cylinder outwards.

/// A node of the network layout.
#[derive(Clone, Copy, PartialEq, Eq, Hash, Debug)]
enum Node {
    Pipe(usize),
    Vol(usize),
}

fn ducts(sh: &Sheet, area: Rect, cfg: &EngineConfig, cylinder: Option<usize>, places: &mut crate::duct_sheet::Places) {
    let Some(d) = &cfg.ducts else {
        sh.p.text(area.center(), Align2::CENTER_CENTER, t!("No duct network: valves connected to reservoirs."), crate::theme::mono(13.0), dim_ink());
        return;
    };
    let layout = duct_layout(d, cylinder);
    let max_rank = layout.iter().map(|(_, (_, r, _))| *r).max().unwrap_or(0) as f32 + 1.0;
    let rows = |side: i32, rank: usize| layout.iter().filter(|(_, (s, r, _))| *s == side && *r == rank).count().max(1) as f32;
    let max_rows = layout.iter().map(|(_, (_, _, row))| *row).max().unwrap_or(0) as f32 + 1.0;
    let area = area.shrink2(vec2(6.0, 16.0));
    let col_w = area.width() / (2.0 * max_rank + 1.0);
    let row_h = (area.height() / max_rows).min(110.0);
    let centre = area.center();
    // Every column centred on the cylinder block.
    let place = |side: i32, rank: usize, row: usize| -> Pos2 {
        let x = centre.x + side as f32 * (rank as f32 + 1.0) * col_w;
        pos2(x, centre.y + row_h * (row as f32 + 0.5 - rows(side, rank) * 0.5))
    };
    let cyl = Rect::from_center_size(centre, vec2(col_w * 0.5, (row_h * max_rows * 0.6).max(60.0)));
    let centres: std::collections::HashMap<Node, Pos2> = layout.iter().map(|(n, (s, r, row))| (*n, place(*s, *r, *row))).collect();
    // Connections first, under the elements.
    for (a, b, orifice) in duct_edges(d) {
        if let (Some(pa), Some(pb)) = (centres.get(&a), centres.get(&b)) {
            let id = orifice.as_ref().map(|n| format!("orifice.{n}.diameter"));
            let hot = id.as_ref().is_some_and(|n| sh.on(&[n.as_str()]));
            let col = if hot { sh.hot().0 } else { ink().gamma_multiply(0.7) };
            sh.p.line_segment([*pa, *pb], Stroke::new(if hot { 2.0 } else { 1.0_f32 }, col));
            if let Some(id) = &id {
                let m = *pa + (*pb - *pa) * 0.5;
                sh.p.line_segment([m + vec2(0.0, -7.0), m + vec2(0.0, 7.0)], Stroke::new(2.0_f32, col));
                let v = sh.val(id);
                sh.label(m + vec2(0.0, 9.0), Align2::CENTER_TOP, &format!("Ø {v}"), 10.0, col);
            }
        }
    }
    for (node, (_, rank, _)) in &layout {
        if *rank == 0 {
            if let Some(c) = centres.get(node) {
                sh.p.line_segment([*c, pos2(cyl.center().x, c.y.clamp(cyl.min.y, cyl.max.y))], Stroke::new(1.0_f32, ink().gamma_multiply(0.7)));
            }
        }
    }
    sh.p.rect_filled(cyl, 6.0, paper());
    sh.p.rect(cyl, 6.0, ink().gamma_multiply(0.06), Stroke::new(1.2_f32, ink()), egui::StrokeKind::Inside);
    let n_cyl = cfg.cylinders.len();
    sh.p.text(cyl.center(), Align2::CENTER_CENTER, cylinder.map_or(format!("{n_cyl} cyl."), |c| format!("cyl. {}", c + 1)), crate::theme::mono(12.0), ink());
    // Fixed scales (square root of the length against 3 m, diameter against 0.1 m), so that a
    // dragged end follows the pointer.
    let small = (row_h / 90.0).min(1.0);
    let half = move |dia: f32| (2.0 + dia / 0.1 * 16.0) * small.max(0.35);
    let half_w = move |len: f32| 0.5 * col_w * (0.2 + 0.7 * (len / 3.0).sqrt());
    // Labels of odd columns stand further out, so that neighbours do not overlap.
    let stagger = |rank: usize| if rank % 2 == 1 && row_h > 80.0 { (13.0f32, 24.0f32) } else { (0.0, 0.0) };
    for (node, (_, rank, _)) in &layout {
        let (up, down) = stagger(*rank);
        let c = centres[node];
        match node {
            Node::Pipe(i) => {
                let pp = &d.pipes[*i];
                let (id_len, id_d) = (format!("pipe.{}.length", pp.name), format!("pipe.{}.diameter", pp.name));
                let hot = sh.on(&[id_len.as_str(), id_d.as_str()]);
                let w = half_w(pp.length as f32);
                // Drawn from the cylinder outwards on both sides.
                let (hl, hr) = (half(pp.d_left as f32), half(pp.d_right as f32));
                let quad = vec![c + vec2(-w, -hl), c + vec2(w, -hr), c + vec2(w, hr), c + vec2(-w, hl)];
                if let Some(f) = d.perforates.iter().find(|f| f.pipe == *i) {
                    // Silencer: shell around the perforated part of the core.
                    let ids: Vec<String> = ["porosity", "fibre", "resistivity", "thickness"].iter().map(|k| format!("silencer.{}.{k}", pp.name)).collect();
                    let hot = ids.iter().any(|i| sh.on(&[i.as_str()]));
                    let l = pp.length.max(1e-3);
                    let shell = Rect::from_min_max(c + vec2(w * (2.0 * (f.range.0 / l) as f32 - 1.0), -hl - 12.0 * small), c + vec2(w * (2.0 * (f.range.1 / l) as f32 - 1.0), hl + 12.0 * small));
                    let col = if hot { sh.hot().0 } else { ink() };
                    sh.p.rect(shell, 5.0, col.gamma_multiply(if f.perforate.absorbent.is_some() { 0.22 } else { 0.06 }), Stroke::new(if hot { 2.0 } else { 1.2_f32 }, col), egui::StrokeKind::Inside);
                    // Its settings, further below than any other label of the row.
                    let mut y = c.y + hl + 60.0;
                    let mut lines = vec![(ids[0].clone(), t!("perforated")), (ids[1].clone(), t!("wool"))];
                    if f.perforate.absorbent.is_some() {
                        lines.extend([(ids[2].clone(), ""), (ids[3].clone(), t!("thk."))]);
                    }
                    if let PerforateTarget::Volume(v) = f.target {
                        lines.insert(0, (format!("volume.{}.volume", d.volumes[v].name), t!("shell")));
                    }
                    if row_h > 60.0 {
                        sh.p.line_segment([shell.center_bottom(), pos2(c.x, y - 2.0)], Stroke::new(0.8_f32, dim_ink()));
                        for (id, name) in lines {
                            let v = sh.val(&id);
                            let col = if sh.on(&[id.as_str()]) { sh.hot().0 } else { dim_ink() };
                            sh.label(pos2(c.x, y), Align2::CENTER_TOP, format!("{name} {v}").trim(), 10.0, col);
                            y += 13.0;
                        }
                    }
                }
                sh.p.add(Shape::convex_polygon(quad.clone(), paper(), Stroke::NONE));
                let (fill, st) = if hot { (hot_ink().gamma_multiply(0.18 * sh.hot().1.max(0.4)), Stroke::new(2.0_f32, sh.hot().0)) } else { (ink().gamma_multiply(0.07), Stroke::new(1.2_f32, ink())) };
                sh.p.add(Shape::convex_polygon(quad, fill, st));
                let col = if hot { sh.hot().0 } else { dim_ink() };
                let shell = if d.perforates.iter().any(|f| f.pipe == *i) { 12.0 * small } else { 0.0 };
                let top = hl.max(hr) + shell;
                sh.name(c + vec2(0.0, -top - 4.0 - up), &pp.name, col);
                let (vl, vd) = (sh.val(&id_len), sh.val(&id_d));
                if col_w > 118.0 {
                    sh.label(c + vec2(0.0, top + 3.0 + down), Align2::CENTER_TOP, &format!("{vl} × Ø {vd}"), 10.0, col);
                } else {
                    // Narrow column: length and diameter on two lines.
                    let (a, b) = { let mut p = sh.pending.borrow_mut(); let b = p.pop(); (p.pop(), b) };
                    sh.pending.borrow_mut().extend(a);
                    sh.label(c + vec2(0.0, top + 3.0 + down), Align2::CENTER_TOP, &vl, 10.0, col);
                    sh.pending.borrow_mut().extend(b);
                    sh.label(c + vec2(0.0, top + 14.0 + down), Align2::CENTER_TOP, &format!("Ø {vd}"), 10.0, col);
                }
                if row_h > 34.0 {
                    let (x0, name) = (c.x, id_len.clone());
                    sh.handle_at(c + vec2(w, 0.0), 4.0, &id_len, Arc::new(move |p: Pos2| {
                        let f = ((2.0 * (p.x - x0) / col_w - 0.2) / 0.7).max(0.0);
                        vec![(name.clone(), (3.0 * f * f) as f64)]
                    }));
                    let (y0, name) = (c.y, id_d.clone());
                    sh.handle_at(c - vec2(0.0, 0.5 * (hl + hr)), 4.0, &id_d, Arc::new(move |p: Pos2| vec![(name.clone(), (((y0 - p.y) / small.max(0.35) - 2.0) / 16.0 * 0.1) as f64)]));
                }
            }
            Node::Vol(j) => {
                let v = &d.volumes[*j];
                let id = format!("volume.{}.volume", v.name);
                let hot = sh.on(&[id.as_str()]);
                // Side grows with the cube root of the volume.
                let k = 16.0 * small.max(0.35);
                let side = ((v.volume as f32 * 1e3).cbrt() * k).max(6.0);
                let r = Rect::from_center_size(c, vec2((side * 1.6).min(col_w * 0.8), side));
                sh.p.rect_filled(r, 6.0, paper());
                let (fill, st) = if hot { (hot_ink().gamma_multiply(0.18 * sh.hot().1.max(0.4)), Stroke::new(2.0_f32, sh.hot().0)) } else { (ink().gamma_multiply(0.07), Stroke::new(1.2_f32, ink())) };
                sh.p.rect(r, 6.0, fill, st, egui::StrokeKind::Inside);
                let col = if hot { sh.hot().0 } else { dim_ink() };
                sh.name(r.center_top() - vec2(0.0, 3.0 + up), &v.name, col);
                let t = sh.val(&id);
                sh.label(r.center_bottom() + vec2(0.0, 3.0 + down), Align2::CENTER_TOP, &t, 10.0, col);
                if row_h > 34.0 {
                    let (y0, name) = (c.y, id.clone());
                    sh.handle_at(r.center_bottom(), 4.0, &id, Arc::new(move |p: Pos2| vec![(name.clone(), ((2.0 * (p.y - y0) / k).max(0.0).powi(3) * 1e-3) as f64)]));
                }
            }
        }
    }
    duct_elements(sh, d, &centres, &layout, places, &half_w);
    sh.p.text(area.left_top() - vec2(0.0, 14.0), Align2::LEFT_TOP, t!("← intake"), crate::theme::mono(11.0), dim_ink());
    sh.p.text(area.right_top() - vec2(0.0, 14.0), Align2::RIGHT_TOP, t!("exhaust →"), crate::theme::mono(11.0), dim_ink());
}

/// The elements that are not pipes or volumes (throttles, filters, turbochargers, mouths…), and the places that
/// can be picked.
fn duct_elements(sh: &Sheet, d: &DuctSystem, centres: &std::collections::HashMap<Node, Pos2>, layout: &[(Node, (i32, usize, usize))], places: &mut crate::duct_sheet::Places, half_w: &dyn Fn(f32) -> f32) {
    use crate::duct_sheet::Picked;
    // The bodies first: the markers over them take the click.
    for (node, _) in layout {
        let c = centres[node];
        match node {
            Node::Pipe(i) => {
                let w = half_w(d.pipes[*i].length as f32);
                places.push((Picked::Pipe(d.pipes[*i].name.clone()), Rect::from_center_size(c, vec2(1.6 * w, 16.0))));
            }
            Node::Vol(j) => places.push((Picked::Volume(d.volumes[*j].name.clone()), Rect::from_center_size(c, vec2(24.0, 18.0)))),
        }
    }
    for link in &d.links {
        let ports = DuctSystem::link_ports(link);
        let Some(&first) = ports.first() else { continue };
        let Some(&at) = centres.get(&Node::Pipe(first.pipe)) else { continue };
        let name = d.pipes[first.pipe].name.clone();
        let other = match link {
            DuctLink::Volume { volume, .. } => centres.get(&Node::Vol(*volume)),
            _ => ports.get(1).and_then(|p| centres.get(&Node::Pipe(p.pipe))),
        };
        let (pos, what) = match (link, other) {
            (DuctLink::Open { .. } | DuctLink::Closed { .. }, _) => {
                // At the far end of the pipe, away from the cylinders.
                let side = layout.iter().find(|n| n.0 == Node::Pipe(first.pipe)).map_or(1.0, |n| n.1.0 as f32);
                let pos = at + vec2(side * (half_w(d.pipes[first.pipe].length as f32) + 8.0), 0.0);
                (pos, Picked::End((name, first.end)))
            }
            (DuctLink::Valves { .. }, _) => continue,
            (DuctLink::Junction { .. }, _) if ports.len() != 2 => continue,
            (_, Some(&b)) => (at + (b - at) * 0.5, Picked::Joint((name, first.end))),
            (_, None) => continue,
        };
        if !matches!(link, DuctLink::Orifice { .. }) {
            crate::duct_sheet::marker(&sh.p, pos, link, ink(), paper());
        }
        places.push((what, Rect::from_center_size(pos, vec2(18.0, 18.0))));
    }
}

/// Other ends reachable from a pipe end through one link, with the name of a fixed restriction on
/// the way (orifice links).
fn neighbours(d: &DuctSystem, port: PortRef) -> Vec<(Node, Option<String>)> {
    let same = |p: &PortRef| p.pipe == port.pipe && p.end == port.end;
    let mut out = Vec::new();
    for l in &d.links {
        match l {
            DuctLink::Junction { ports } if ports.iter().any(same) => {
                out.extend(ports.iter().filter(|p| !same(p)).map(|p| (Node::Pipe(p.pipe), None)));
            }
            DuctLink::Volume { volume, port: p, .. } if same(p) => out.push((Node::Vol(*volume), None)),
            DuctLink::Throttle { a, b, .. } | DuctLink::Filter { a, b, .. } | DuctLink::Compressor { a, b, .. } | DuctLink::Turbine { a, b, .. } | DuctLink::Valve { a, b, .. } => {
                if same(a) {
                    out.push((Node::Pipe(b.pipe), None));
                } else if same(b) {
                    out.push((Node::Pipe(a.pipe), None));
                }
            }
            DuctLink::Orifice { a, b, .. } => {
                let name = d.pipes[a.pipe].name.clone();
                if same(a) {
                    out.push((Node::Pipe(b.pipe), Some(name)));
                } else if same(b) {
                    out.push((Node::Pipe(a.pipe), Some(name)));
                }
            }
            _ => {}
        }
    }
    out
}

/// Every connection between two layout nodes.
fn duct_edges(d: &DuctSystem) -> Vec<(Node, Node, Option<String>)> {
    let mut out = Vec::new();
    for (i, _) in d.pipes.iter().enumerate() {
        for end in [End::Left, End::Right] {
            for (n, o) in neighbours(d, PortRef { pipe: i, end }) {
                if Node::Pipe(i) != n && !out.iter().any(|(a, b, _)| *a == n && *b == Node::Pipe(i)) {
                    out.push((Node::Pipe(i), n, o));
                }
            }
        }
    }
    out
}

/// Breadth-first layout from the head ports: side (−1 intake, +1 exhaust), rank (distance from
/// the cylinder) and row within the column. With `only`, the path of one cylinder: elements that
/// serve another cylinder alone are left out.
fn duct_layout(d: &DuctSystem, only: Option<usize>) -> Vec<(Node, (i32, usize, usize))> {
    use std::collections::{HashMap, VecDeque};
    let mut seen: HashMap<Node, (i32, usize)> = HashMap::new();
    let mut q = VecDeque::new();
    let n_cyl = d.links.iter().filter_map(|l| if let DuctLink::Valves { cylinder, .. } = l { Some(cylinder + 1) } else { None }).max().unwrap_or(1);
    let own = d.ownership(n_cyl);
    let keep = |n: Node| {
        let o = match n {
            Node::Pipe(i) => own.pipes[i],
            Node::Vol(j) => own.volumes[j],
        };
        !matches!((only, o), (Some(c), DuctOwner::Cylinder { cylinder, .. }) if cylinder != c)
    };
    for (i, p) in d.pipes.iter().enumerate() {
        if let Some(kind) = p.head_port.filter(|_| keep(Node::Pipe(i))) {
            let side = if kind == ValveKind::Intake { -1 } else { 1 };
            seen.insert(Node::Pipe(i), (side, 0));
            q.push_back(Node::Pipe(i));
        }
    }
    while let Some(n) = q.pop_front() {
        let (side, rank) = seen[&n];
        let next: Vec<Node> = match n {
            Node::Pipe(i) => [End::Left, End::Right].into_iter().flat_map(|e| neighbours(d, PortRef { pipe: i, end: e })).map(|(n, _)| n).collect(),
            Node::Vol(j) => d
                .links
                .iter()
                .filter_map(|l| match l {
                    DuctLink::Volume { volume, port, .. } if *volume == j => Some(Node::Pipe(port.pipe)),
                    _ => None,
                })
                .collect(),
        };
        for m in next.into_iter().filter(|m| keep(*m)) {
            if let std::collections::hash_map::Entry::Vacant(e) = seen.entry(m) {
                e.insert((side, rank + 1));
                q.push_back(m);
            }
        }
    }
    // Rows in order of discovery within each column.
    let mut count: HashMap<(i32, usize), usize> = HashMap::new();
    let mut nodes: Vec<(Node, (i32, usize))> = seen.into_iter().collect();
    nodes.sort_by_key(|(n, (s, r))| (*s, *r, match n {
        Node::Pipe(i) => *i,
        Node::Vol(j) => 1000 + *j,
    }));
    nodes
        .into_iter()
        .map(|(n, (s, r))| {
            let c = count.entry((s, r)).or_insert(0);
            let row = *c;
            *c += 1;
            (n, (s, r, row))
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn presets() -> Vec<EngineConfig> {
        let dir = concat!(env!("CARGO_MANIFEST_DIR"), "/../../presets");
        let mut v: Vec<_> = std::fs::read_dir(dir).unwrap().map(|e| e.unwrap().path()).filter(|p| p.extension().is_some_and(|x| x == "toml")).collect();
        v.sort();
        v.iter().map(|p| crate::host::load_config(&p.to_string_lossy()).unwrap()).collect()
    }

    fn groups(cfg: &EngineConfig) -> Vec<&'static str> {
        crate::settings::config_groups(&params::registry(cfg))
    }

    fn input(events: Vec<egui::Event>) -> egui::RawInput {
        egui::RawInput { screen_rect: Some(Rect::from_min_size(Pos2::ZERO, vec2(1100.0, 760.0))), events, ..Default::default() }
    }

    fn run(ctx: &egui::Context, cfg: &EngineConfig, g: &str, events: Vec<egui::Event>) -> Option<SheetAction> {
        let mut out = None;
        let _ = crate::tests::run_ui(ctx, input(events), |ui| {
            egui::CentralPanel::default().show(ui, |ui| out = sheet(ui, cfg, g, None, 0.4, None));
        });
        out
    }

    /// Draws a sheet and returns what can be edited on it: values and handles with their places.
    fn targets(cfg: &EngineConfig, g: &'static str) -> Vec<(String, Pos2, bool)> {
        let ctx = egui::Context::default();
        for _ in 0..3 {
            run(&ctx, cfg, g, vec![]);
        }
        ctx.data(|d| d.get_temp::<Vec<(String, Pos2, bool)>>(egui::Id::unique("sheet_targets"))).unwrap_or_default()
    }

    #[test]
    fn every_preset_sheet_draws_and_edits_its_whole_category() {
        for cfg in presets() {
            for g in groups(&cfg) {
                let found = targets(&cfg, g);
                for s in params::registry(&cfg).iter().filter(|s| s.group == g && !(g == "Conduits" && crate::duct_sheet::in_panel(&s.id))) {
                    // The y of a plug moves with its x handle.
                    let id = if s.id.starts_with("plug.") { s.id.replace(".y", ".x") } else { s.id.clone() };
                    assert!(found.iter().any(|f| f.0 == id), "{}: '{}' cannot be edited on the sheet {g}", cfg.name, s.id);
                }
            }
        }
    }

    /// Presses at `from`, moves to `to`, and returns the values set on the way.
    fn drag(cfg: &EngineConfig, g: &str, from: Pos2, to: Pos2) -> Option<Vec<(String, f64)>> {
        let ctx = egui::Context::default();
        for _ in 0..3 {
            run(&ctx, cfg, g, vec![egui::Event::PointerMoved(from)]);
        }
        let button = |pos, pressed| egui::Event::PointerButton { pos, button: egui::PointerButton::Primary, pressed, modifiers: egui::Modifiers::NONE };
        run(&ctx, cfg, g, vec![button(from, true)]);
        let mut set = None;
        for f in [0.5f32, 1.0, 1.0] {
            if let Some(SheetAction::Set { values, .. }) = run(&ctx, cfg, g, vec![egui::Event::PointerMoved(from + (to - from) * f)]) {
                set = Some(values);
            }
        }
        run(&ctx, cfg, g, vec![button(to, false)]);
        set
    }

    #[test]
    fn dragging_handles_and_values_changes_the_parameter() {
        let cfg = crate::host::load_config(concat!(env!("CARGO_MANIFEST_DIR"), "/../../presets/inline4_4t_si.toml")).unwrap();
        for (g, id, by) in [
            ("Géométrie", "geometry.bore", vec2(3.0, 0.0)),
            ("Géométrie", "geometry.rod_length", vec2(0.0, -8.0)),
            ("Distribution", "valves.intake_max_lift", vec2(0.0, 12.0)),
            ("Distribution", "valves.exhaust_duration", vec2(9.0, 0.0)),
            ("Distribution", "valves.intake_angle", vec2(6.0, 0.0)),
            ("Distribution", "valves.exhaust_angle", vec2(-6.0, 0.0)),
            ("Allumage", "ignition.advance", vec2(-12.0, 4.0)),
            ("Allumage", "ignition.rev_limit", vec2(20.0, -20.0)),
            ("Carburant", "mixture.phi", vec2(15.0, 0.0)),
            ("Carburant", "controls.idle_throttle", vec2(4.0, 4.0)),
        ] {
            for value in [false, true] {
                let Some(t) = targets(&cfg, g).into_iter().find(|t| t.0 == id && t.2 == value) else { panic!("{id}: no target (value {value})") };
                let by = if value { vec2(12.0, 0.0) } else { by };
                let set = drag(&cfg, g, t.1, t.1 + by).unwrap_or_else(|| panic!("{id} (value {value}): the drag changed nothing"));
                assert_eq!(set[0].0, id);
                let v0 = params::get(&cfg, id).unwrap();
                assert!((set[0].1 - v0).abs() > 1e-6 * v0.abs().max(1e-6), "{id}: still {v0}");
            }
        }
    }

    /// A spark plug follows the pointer across the places where it cannot be, and is never left in one.
    #[test]
    fn a_dragged_plug_crosses_the_valves() {
        let _alone = crate::tests::LANGUAGE.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
        let cfg = crate::host::load_config(concat!(env!("CARGO_MANIFEST_DIR"), "/../../presets/inline4_4t_si.toml")).unwrap();
        let plug = targets(&cfg, "Allumage").into_iter().find(|t| t.0 == "plug.1.x" && !t.2).unwrap().1;
        // Screen pixels per metre, from a handle of known position: the maps of the sheet give the values.
        let ctx = egui::Context::default();
        for _ in 0..3 {
            run(&ctx, &cfg, "Allumage", vec![]);
        }
        let maps = ctx.data(|d| d.get_temp::<Vec<(String, Pos2, DragMap)>>(egui::Id::unique("sheet_maps"))).unwrap();
        let map = maps.iter().find(|m| m.0 == "plug.1.x").unwrap().2.clone();
        let k = 1.0 / (map(plug + vec2(1.0, 0.0))[0].1 - map(plug)[0].1);
        let at = |x: f64, y: f64| plug + vec2(((x - cfg.layout.plugs[0].x.si()) * k) as f32, (-(y - cfg.layout.plugs[0].y.si()) * k) as f32);
        // Onto a valve, then to the edge of the head beyond it.
        for v in &cfg.layout.valves {
            for q in [(v.x.si(), v.y.si()), (1.5 * v.x.si(), 1.5 * v.y.si())] {
                let set = drag(&cfg, "Allumage", plug, at(q.0, q.1)).expect("the plug moves");
                let mut moved = cfg.clone();
                params::set_all(&mut moved, &set).expect("an accepted place");
                let p = &moved.layout.plugs[0];
                let (x, y) = params::nearest_plug(&cfg, 0, q.0, q.1).unwrap();
                // The distance is compared, not the place: two places may be as near (pointer on a valve centre).
                let d = |x: f64, y: f64| (x - q.0).hypot(y - q.1);
                assert!((d(p.x.si(), p.y.si()) - d(x, y)).abs() < 5e-4, "pointer {q:?}: plug at {:?}, nearest {:?}", (p.x.si(), p.y.si()), (x, y));
            }
        }
    }

    #[test]
    fn a_handle_that_has_not_moved_gives_the_current_value() {
        // Grab exactly on the handle and move by a fraction of a pixel's worth of value.
        // The sheet is drawn twice: the language must not change in between, labels move the handles.
        let _alone = crate::tests::LANGUAGE.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
        let cfg = crate::host::load_config(concat!(env!("CARGO_MANIFEST_DIR"), "/../../presets/inline4_4t_si.toml")).unwrap();
        for g in ["Géométrie", "Distribution", "Allumage", "Carburant", "Conduits"] {
            for t in targets(&cfg, g).into_iter().filter(|t| !t.2 && !t.0.starts_with("plug.")) {
                let (v0, s) = (params::get(&cfg, &t.0).unwrap(), params::registry(&cfg).into_iter().find(|s| s.id == t.0).unwrap());
                let ctx = egui::Context::default();
                for _ in 0..3 {
                    run(&ctx, &cfg, g, vec![]);
                }
                let maps = ctx.data(|d| d.get_temp::<Vec<(String, Pos2, DragMap)>>(egui::Id::unique("sheet_maps"))).unwrap();
                let m = maps.iter().find(|m| m.0 == t.0 && m.1 == t.1).unwrap();
                let v = (m.2)(m.1)[0].1;
                assert!((v - v0).abs() < 0.02 * (s.max - s.min), "{}: handle gives {v}, value is {v0}", t.0);
            }
        }
    }

    #[test]
    fn duct_layout_reaches_every_pipe_of_the_turbo_preset() {
        let cfg = crate::host::load_config(concat!(env!("CARGO_MANIFEST_DIR"), "/../../presets/inline4_4t_si_turbo.toml")).unwrap();
        let d = cfg.ducts.as_ref().unwrap();
        let lay = duct_layout(d, None);
        let pipes = lay.iter().filter(|(n, _)| matches!(n, Node::Pipe(_))).count();
        assert_eq!(pipes, d.pipes.len(), "every pipe is placed");
        // One cylinder's path: its own runner, nobody else's.
        let one = duct_layout(d, Some(1));
        let names: Vec<&str> = one.iter().filter_map(|(n, _)| if let Node::Pipe(i) = n { Some(d.pipes[*i].name.as_str()) } else { None }).collect();
        assert!(names.contains(&"runner2") && !names.contains(&"runner1"), "{names:?}");
    }
}
