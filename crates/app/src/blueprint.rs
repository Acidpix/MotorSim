//! Blueprint sheets of the configuration workspace: one x-ray style technical drawing per settings
//! category, drawn from the engine configuration itself (bore, stroke, rod, valve layout, lift laws,
//! duct network…). The part that the hovered or edited parameter changes is highlighted.
//!
//! The drawings are explanatory: proportions come from the configuration where it defines them
//! (cylinder, crank, valves, lift curves, ducts); the shapes of parts the simulation does not model
//! in detail (head casting, carburettor body, starter motor) are schematic.

use std::f32::consts::{FRAC_PI_2, PI, TAU};

use eframe::egui::{self, Align2, Color32, FontId, Pos2, Rect, Shape, Stroke, epaint::TextShape, pos2, vec2};
use sim_core::engine::config::EngineConfig;
use sim_core::engine::ducts::{DuctLink, DuctSystem, PortRef};
use sim_core::flow::face::End;
use sim_core::flow::valve::ValveKind;
use sim_core::params;

/// Sheet background (deep blueprint blue).
const BG: Color32 = Color32::from_rgb(9, 30, 62);
/// Ordinary line work.
const INK: Color32 = Color32::from_rgb(150, 208, 255);
/// Dimension lines and secondary text.
const DIM: Color32 = Color32::from_rgb(105, 165, 228);
/// Highlight of the zone changed by the active parameter.
const HOT: Color32 = Color32::from_rgb(255, 196, 82);

/// The parameter whose zone is highlighted, with a strength in 0..1 (fades after the last touch).
#[derive(Debug, Clone, Copy)]
pub struct Highlight<'a> {
    /// Parameter id (registry id).
    pub id: &'a str,
    /// 1 while touched, then fading to 0.
    pub strength: f32,
}

/// Drawing context: world coordinates in millimetres (y up) mapped to the screen.
struct Sheet<'a> {
    p: egui::Painter,
    origin: Pos2,
    k: f32,
    hl: Option<Highlight<'a>>,
    t: f32,
    cfg: &'a EngineConfig,
}

impl<'a> Sheet<'a> {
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
        (HOT.gamma_multiply(s.max(0.35)), s * pulse)
    }

    /// Line work of a zone: glow and bright stroke when highlighted, thin x-ray ink otherwise.
    fn path(&self, pts: Vec<Pos2>, closed: bool, ids: &[&str]) {
        let mk = |pts: Vec<Pos2>, st: Stroke| if closed { Shape::closed_line(pts, st) } else { Shape::line(pts, st) };
        if self.on(ids) {
            let (c, g) = self.hot();
            self.p.add(mk(pts.clone(), Stroke::new(7.0_f32, HOT.gamma_multiply(0.22 * g))));
            self.p.add(mk(pts, Stroke::new(2.2_f32, c)));
        } else {
            self.p.add(mk(pts.clone(), Stroke::new(3.0_f32, INK.gamma_multiply(0.10))));
            self.p.add(mk(pts, Stroke::new(1.2_f32, INK)));
        }
    }

    fn poly(&self, pts: &[[f32; 2]], closed: bool, ids: &[&str]) {
        self.path(pts.iter().map(|v| self.sv(*v)).collect(), closed, ids);
    }

    /// Translucent fill of a convex region (x-ray density), stronger when highlighted.
    fn fill(&self, pts: &[[f32; 2]], ids: &[&str], density: f32) {
        let pts: Vec<Pos2> = pts.iter().map(|v| self.sv(*v)).collect();
        let col = if self.on(ids) { HOT.gamma_multiply(0.20 * self.hot().1.max(0.4)) } else { INK.gamma_multiply(density) };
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
        let col = if self.on(ids) { self.hot().0 } else { DIM.gamma_multiply(0.8) };
        self.p.extend(Shape::dashed_line(&[self.sv(a), self.sv(b)], Stroke::new(1.0_f32, col), 6.0, 4.0));
    }

    /// Text at a world point.
    fn text(&self, x: f32, y: f32, align: Align2, text: impl ToString, ids: &[&str], size: f32) {
        let col = if self.on(ids) { self.hot().0 } else { DIM };
        self.p.text(self.s(x, y), align, text.to_string(), FontId::monospace(size), col);
    }

    /// Dimension between two world points, offset perpendicular by `off` mm, with its value.
    fn dim(&self, a: [f32; 2], b: [f32; 2], off: f32, label: &str, ids: &[&str]) {
        let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
        let len = (dx * dx + dy * dy).sqrt().max(1e-6);
        let (nx, ny) = (-dy / len * off, dx / len * off);
        let (a2, b2) = ([a[0] + nx, a[1] + ny], [b[0] + nx, b[1] + ny]);
        let hot = self.on(ids);
        let col = if hot { self.hot().0 } else { DIM };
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
        let font = FontId::monospace(if hot { 13.0 } else { 11.5 });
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
                self.p.rect_filled(bg, 3.0, BG.gamma_multiply(0.9));
            }
        }
        self.p.add(TextShape::new(pos, galley, col).with_angle(ang));
    }

    /// Leader from a label to a point of the drawing.
    fn leader(&self, from: [f32; 2], to: [f32; 2], label: &str, ids: &[&str]) {
        let col = if self.on(ids) { self.hot().0 } else { DIM };
        let (a, b) = (self.sv(from), self.sv(to));
        self.p.line_segment([a, b], Stroke::new(0.8_f32, col));
        self.p.circle_filled(b, 2.2, col);
        let align = if b.x >= a.x { Align2::RIGHT_CENTER } else { Align2::LEFT_CENTER };
        let off = if b.x >= a.x { vec2(-4.0, 0.0) } else { vec2(4.0, 0.0) };
        self.p.text(a + off, align, label, FontId::monospace(if self.on(ids) { 13.0 } else { 11.5 }), col);
    }

    /// Current value of a parameter, formatted with its display unit.
    fn val(&self, id: &str) -> String {
        let spec = params::registry(self.cfg).into_iter().find(|s| s.id == id);
        match (spec, params::get(self.cfg, id)) {
            (Some(s), Some(v)) => {
                let d = s.to_display(v);
                let num = if s.integer || d.abs() >= 100.0 { format!("{d:.0}") } else if d.abs() >= 10.0 { format!("{d:.1}") } else { format!("{d:.2}") };
                if s.unit.is_empty() { num } else { format!("{num} {}", s.unit) }
            }
            _ => "—".into(),
        }
    }

    fn num(&self, id: &str) -> f64 {
        params::get(self.cfg, id).unwrap_or(0.0)
    }
}

/// Something the user did on a sheet.
#[derive(Debug, Clone, PartialEq)]
pub enum SheetAction {
    /// A parameter zone is hovered (highlight it like a hovered settings row).
    Touch(String),
    /// Spark plug `index` (0-based) was dropped at head-plane position (x, y), m.
    PlugMoved {
        /// Plug index.
        index: usize,
        /// Position, m.
        x: f64,
        /// Position, m.
        y: f64,
    },
}

/// Draws the sheet of a settings category into the remaining space of `ui`.
pub fn sheet(ui: &mut egui::Ui, cfg: &EngineConfig, group: &str, hl: Option<Highlight>, time: f64) -> Option<SheetAction> {
    let rect = ui.available_rect_before_wrap();
    ui.allocate_rect(rect, egui::Sense::hover());
    let p = ui.painter_at(rect);
    background(&p, rect);
    let t = time as f32;
    // World extents of the drawing (mm), fitted into the sheet with a margin.
    let (bounds, draw): ([f32; 4], fn(&Sheet)) = match group {
        "Géométrie" => (geometry_bounds(cfg), geometry),
        "Distribution" => (two_panel_bounds(cfg), distribution),
        "Allumage" => (ignition_bounds(cfg), ignition),
        "Commande et mélange" => ([-200.0, 200.0, -100.0, 128.0], intake),
        "Alimentation" | "Diesel" => ([-160.0, 160.0, -70.0, 110.0], if group == "Diesel" { diesel } else { fuel }),
        "Démarreur" => ([-150.0, 235.0, -95.0, 100.0], starter),
        "Inertie" => ([-140.0, 140.0, -90.0, 90.0], inertia),
        "Thermique" => ([-170.0, 170.0, -90.0, 110.0], thermal),
        "Simulation" => ([-170.0, 170.0, -80.0, 90.0], simulation),
        "Deux temps" => (geometry_bounds(cfg), two_stroke),
        _ => ([-140.0, 140.0, -80.0, 90.0], generic),
    };
    let title_h = 34.0;
    let area = Rect::from_min_max(rect.min + vec2(18.0, 18.0), rect.max - vec2(18.0, 18.0 + title_h));
    let (w, h) = (bounds[1] - bounds[0], bounds[3] - bounds[2]);
    let k = (area.width() / w).min(area.height() / h).max(0.05);
    let cx = (bounds[0] + bounds[1]) * 0.5;
    let cy = (bounds[2] + bounds[3]) * 0.5;
    let origin = pos2(area.center().x - cx * k, area.center().y + cy * k);
    let sh = Sheet { p: p.clone(), origin, k, hl, t, cfg };
    if group == "Conduits" {
        ducts(&sh, rect, cfg);
    } else {
        draw(&sh);
    }
    let action = if group == "Allumage" { drag_plugs(ui, &sh) } else { None };
    title_block(&p, rect, group, k);
    action
}

/// Spark plugs of the ignition sheet can be dragged across the head: a ghost follows the pointer,
/// green where the position keeps every bridge to the valves and the bore, red elsewhere; the move
/// is returned when the plug is dropped.
fn drag_plugs(ui: &mut egui::Ui, sh: &Sheet) -> Option<SheetAction> {
    let cfg = sh.cfg;
    let mut action = None;
    let r_hole = (cfg.layout.plug_hole_diameter.si() as f32 * 0.5e3).max(3.0);
    for (i, pl) in cfg.layout.plugs.iter().enumerate() {
        let (x, y) = (pl.x.si() as f32 * 1e3, pl.y.si() as f32 * 1e3);
        let c = sh.s(x, y);
        let rad = (r_hole * sh.k).max(9.0);
        let id = ui.id().with(("plug_drag", i));
        let resp = ui.interact(Rect::from_center_size(c, vec2(2.0 * rad, 2.0 * rad)), id, egui::Sense::drag());
        let resp = resp.on_hover_cursor(egui::CursorIcon::Grab).on_hover_text("Glisser pour déplacer la bougie");
        if resp.hovered() || resp.dragged() {
            action = Some(SheetAction::Touch(format!("plug.{}.x", i + 1)));
        }
        if let Some(pos) = resp.interact_pointer_pos().filter(|_| resp.dragged() || resp.drag_stopped()) {
            ui.ctx().set_cursor_icon(egui::CursorIcon::Grabbing);
            // Pointer → head plane (mm, y up).
            let wx = (pos.x - sh.origin.x) / sh.k;
            let wy = (sh.origin.y - pos.y) / sh.k;
            let (xs, ys) = (wx as f64 * 1e-3, wy as f64 * 1e-3);
            let mut trial = cfg.clone();
            let ok = params::set(&mut trial, &format!("plug.{}.x", i + 1), xs).and_then(|_| params::set(&mut trial, &format!("plug.{}.y", i + 1), ys)).is_ok();
            let col = if ok { Color32::from_rgb(110, 230, 140) } else { Color32::from_rgb(255, 95, 80) };
            sh.p.circle_stroke(sh.s(wx, wy), r_hole * sh.k, Stroke::new(2.0_f32, col));
            sh.p.line_segment([c, sh.s(wx, wy)], Stroke::new(1.0_f32, col.gamma_multiply(0.6)));
            sh.p.text(sh.s(wx, wy) + vec2(0.0, -r_hole * sh.k - 4.0), Align2::CENTER_BOTTOM, format!("x {wx:.1} · y {wy:.1} mm"), FontId::monospace(11.0), col);
            if resp.drag_stopped() {
                action = Some(SheetAction::PlugMoved { index: i, x: xs, y: ys });
            }
        }
    }
    action
}

fn background(p: &egui::Painter, r: Rect) {
    p.rect_filled(r, 4.0, BG);
    let minor = 22.0;
    let mut x = r.min.x;
    let mut i = 0;
    while x < r.max.x {
        let a = if i % 5 == 0 { 0.13 } else { 0.05 };
        p.line_segment([pos2(x, r.min.y), pos2(x, r.max.y)], Stroke::new(1.0_f32, INK.gamma_multiply(a)));
        x += minor;
        i += 1;
    }
    let mut y = r.min.y;
    i = 0;
    while y < r.max.y {
        let a = if i % 5 == 0 { 0.13 } else { 0.05 };
        p.line_segment([pos2(r.min.x, y), pos2(r.max.x, y)], Stroke::new(1.0_f32, INK.gamma_multiply(a)));
        y += minor;
        i += 1;
    }
    p.rect_stroke(r.shrink(6.0), 2.0, Stroke::new(1.0_f32, INK.gamma_multiply(0.45)), egui::StrokeKind::Inside);
}

fn title_block(p: &egui::Painter, r: Rect, group: &str, k: f32) {
    // Width from the title so that long category names stay inside their cell.
    let title = format!("MOTORSIM · {}", group.to_uppercase());
    let tw = p.layout_no_wrap(title.clone(), FontId::monospace(12.0), INK).size().x;
    let left_w = (tw + 16.0).max(190.0);
    let b = Rect::from_min_max(pos2(r.max.x - left_w - 140.0, r.max.y - 44.0), pos2(r.max.x - 10.0, r.max.y - 10.0));
    p.rect_filled(b, 0.0, BG);
    p.rect_stroke(b, 0.0, Stroke::new(1.0_f32, INK.gamma_multiply(0.6)), egui::StrokeKind::Inside);
    p.line_segment([pos2(b.min.x + left_w, b.min.y), pos2(b.min.x + left_w, b.max.y)], Stroke::new(1.0_f32, INK.gamma_multiply(0.6)));
    p.text(b.min + vec2(8.0, 6.0), Align2::LEFT_TOP, title, FontId::monospace(12.0), INK);
    p.text(b.min + vec2(8.0, 21.0), Align2::LEFT_TOP, "planche explicative", FontId::monospace(10.0), DIM);
    p.text(pos2(b.min.x + left_w + 8.0, b.min.y + 6.0), Align2::LEFT_TOP, "cotes en mm", FontId::monospace(10.5), DIM);
    p.text(pos2(b.min.x + left_w + 8.0, b.min.y + 21.0), Align2::LEFT_TOP, format!("{k:.2} px/mm"), FontId::monospace(10.0), DIM);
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
    for (sx, kind) in [(-0.24f32, "ADM"), (0.24, "ÉCH")] {
        let x = sx * b;
        let hd = 0.17 * b;
        sh.poly(&[[x - hd, deck], [x + hd, deck], [x + 0.03 * b, deck + 0.12 * b], [x + 0.03 * b, deck + 0.5 * b], [x - 0.03 * b, deck + 0.5 * b], [x - 0.03 * b, deck + 0.12 * b]], true, &[]);
        if annotate {
            sh.text(x, deck + 0.53 * b, Align2::CENTER_BOTTOM, kind, &[], 10.5);
        }
    }
    // Piston with rings and pin.
    let pw = b * 0.985;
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
        sh.text(x_dim + 10.0, top_tdc, Align2::LEFT_CENTER, "PMH", st_ids, 11.0);
        sh.text(x_dim + 10.0, top_tdc - s, Align2::LEFT_CENTER, "PMB", st_ids, 11.0);
        sh.dim([x_dim, top_tdc - s], [x_dim, top_tdc], 0.0, &format!("course {}", sh.val("geometry.stroke")), st_ids);
        sh.dim([-b / 2.0, liner_bottom - 6.0], [b / 2.0, liner_bottom - 6.0], -8.0, &format!("Ø {}", sh.val("geometry.bore")), bore_ids);
        sh.dim([crank_pin[0], crank_pin[1]], [0.0, pin_y], -(0.2 * b + 10.0), &format!("bielle {}", sh.val("geometry.rod_length")), rod_ids);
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

fn two_panel_bounds(cfg: &EngineConfig) -> [f32; 4] {
    let b = cfg.kin.bore.si() as f32 * 1e3;
    let w = b * 1.3;
    [-w - 10.0, w * 2.4, -w * 0.75, w * 0.85]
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
    sh.text(cx + si * b * 0.62, -b * 0.62, Align2::CENTER_CENTER, "ADM", &valve_ids(ValveKind::Intake), 11.0);
    sh.text(cx + se * b * 0.62, -b * 0.62, Align2::CENTER_CENTER, "ÉCH", &valve_ids(ValveKind::Exhaust), 11.0);
}

fn distribution(sh: &Sheet) {
    let cfg = sh.cfg;
    let b = cfg.kin.bore.si() as f32 * 1e3;
    if cfg.two_stroke.is_some() {
        sh.text(0.0, 0.0, Align2::CENTER_CENTER, "Moteur à lumières : pas de soupapes", &[], 13.0);
        return;
    }
    head_top(sh, 0.0, &[], &|k| match k {
        ValveKind::Intake => vec!["valves.n_intake", "valves.intake_max_lift"],
        ValveKind::Exhaust => vec!["valves.n_exhaust", "valves.exhaust_max_lift"],
    });
    sh.text(0.0, b * 0.75, Align2::CENTER_BOTTOM, "culasse vue de dessus", &[], 11.0);
    // Lift diagram.
    let (x0, x1) = (b * 0.95, b * 3.05);
    let (y0, y1) = (-b * 0.55, b * 0.6);
    let cycle = cfg.intake_law.cycle_angle.si() as f32;
    let lmax = (cfg.intake_law.max_lift.si().max(cfg.exhaust_law.max_lift.si()) as f32 * 1e3).max(1.0) * 1.3;
    let gx = |th: f32| x0 + (x1 - x0) * (th / cycle);
    let gy = |l: f32| y0 + (y1 - y0) * (l / lmax);
    sh.poly(&[[x0, y0], [x1, y0]], false, &[]);
    sh.poly(&[[x0, y0], [x0, y1]], false, &[]);
    let n_marks = (cycle / PI).round() as i32;
    for k in 0..=n_marks {
        let th = k as f32 * PI;
        sh.dashed([gx(th), y0], [gx(th), y1], &[]);
        let lab = if k % 2 == 0 { "PMH" } else { "PMB" };
        sh.text(gx(th), y0 - 3.0, Align2::CENTER_TOP, format!("{lab} {:.0}°", th.to_degrees()), &[], 9.5);
    }
    sh.text(x0 - 3.0, y1, Align2::RIGHT_TOP, "levée", &[], 10.0);
    for (row, (law, kind, ids)) in [
        (&cfg.intake_law, "adm.", ["valves.intake_opening", "valves.intake_duration", "valves.intake_max_lift"]),
        (&cfg.exhaust_law, "éch.", ["valves.exhaust_opening", "valves.exhaust_duration", "valves.exhaust_max_lift"]),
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
            sh.dim([gx(o), gy(lmax * y_dur)], [gx(c), gy(lmax * y_dur)], 0.0, &format!("{kind} durée {}", sh.val(ids[1])), &[ids[1]]);
        }
        sh.text(gx(o), gy(lmax * y_open), Align2::CENTER_BOTTOM, format!("{kind} ouv. {}", sh.val(ids[0])), &[ids[0]], 10.0);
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
    sh.text(0.0, b * 0.75, Align2::CENTER_BOTTOM, format!("{} bougie(s) · fronts de flamme", cfg.layout.plugs.len()), &["ignition.n_plugs"], 11.0);
    sh.text(0.0, -b * 0.74, Align2::CENTER_TOP, "glisser une bougie pour la déplacer", &["plug."], 10.0);
    // Timing disc: crank angle θ drawn at (sin θ, cos θ), so θ grows clockwise from the top.
    let (cx, cy, r) = (2.05 * b, 0.12 * b, 0.58 * b);
    let at = |a: f32, rr: f32| [cx + rr * a.sin(), cy + rr * a.cos()];
    sh.circle(cx, cy, r, &[], 0.04);
    for k in 0..36 {
        let a = k as f32 / 36.0 * TAU;
        let rr = if k % 9 == 0 { 0.84 } else if k % 3 == 0 { 0.89 } else { 0.93 };
        sh.poly(&[at(a, r * rr), at(a, r)], false, &[]);
    }
    sh.text(cx, cy + r + 5.0, Align2::CENTER_BOTTOM, "PMH", &[], 11.0);
    sh.text(cx, cy - r - 4.0, Align2::CENTER_TOP, "PMB", &[], 11.0);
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
    sh.text(at(0.7, r * 1.2)[0], at(0.7, r * 1.2)[1], Align2::LEFT_BOTTOM, "sens", &[], 9.5);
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
    sh.leader([cx - r * 1.2, cy + r * 0.62], at(-adv * 0.5, r * 0.74), &format!("avance {:.0}°", adv.to_degrees()), adv_ids);
    sh.leader([cx - r * 1.2, cy + r * 0.18], at(-crank_adv * 0.5, r * 0.5), &format!("démarrage {:.0}°", crank_adv.to_degrees()), crank_ids);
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
        sh.text(cx, cy - r - 0.2 * b, Align2::CENTER_TOP, "étincelle : 1 tour sur 2", &[], 9.5);
    }
    // Rev limiter gauge, clear of the disc.
    let (tx, ty, tr) = (cx, -1.32 * b, 0.4 * b);
    let lim = if cfg.rev_limit.is_finite() { cfg.rev_limit as f32 * 60.0 / TAU } else { 8000.0 };
    let max = (lim * 1.25 / 1000.0).ceil() * 1000.0;
    let ang = |rpm: f32| PI * (1.0 - rpm / max);
    sh.arc(tx, ty, tr, ang(lim), ang(0.0), &[]);
    sh.arc(tx, ty, tr, ang(max), ang(lim), &["ignition.rev_limit"]);
    sh.arc(tx, ty, tr * 0.93, ang(max), ang(lim), &["ignition.rev_limit"]);
    for k in 0..=(max / 1000.0) as i32 {
        let a = ang(k as f32 * 1000.0);
        sh.poly(&[[tx + tr * 0.86 * a.cos(), ty + tr * 0.86 * a.sin()], [tx + tr * a.cos(), ty + tr * a.sin()]], false, &[]);
    }
    sh.poly(&[[tx - tr, ty], [tx + tr, ty]], false, &[]);
    sh.text(tx, ty - 3.0, Align2::CENTER_TOP, format!("limiteur {}", sh.val("ignition.rev_limit")), &["ignition.rev_limit"], 10.5);
}

/// Small spark star at a world point.
fn star(sh: &Sheet, x: f32, y: f32, r: f32, ids: &[&str]) {
    for k in 0..4 {
        let a = k as f32 * PI / 4.0;
        sh.poly(&[[x - r * a.cos(), y - r * a.sin()], [x + r * a.cos(), y + r * a.sin()]], false, ids);
    }
    sh.p.circle_filled(sh.s(x, y), (0.35 * r * sh.k).max(2.0), Color32::from_rgb(255, 240, 150));
}

// ---------------------------------------------------------------------------------------------
// Commande et mélange: the intake path from left to right. Throttle body with its idle stop, fuel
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

fn intake(sh: &Sheet) {
    use sim_core::fuel::FuelSystemKind as K;
    let cfg = sh.cfg;
    let thr: &[&str] = &["controls.throttle"];
    let idle_ids: &[&str] = &["controls.idle_throttle"];
    let phi_ids: &[&str] = &["mixture.phi"];
    let theta = sh.t * SHEET_OMEGA; // crank angle of the sheet clock
    let c4 = theta.rem_euclid(2.0 * TAU); // 0: TDC at the start of the intake stroke
    // --- Throttle body (duct centre y = 55, half height 18) ---
    let (yc, hh) = (55.0f32, 18.0f32);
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
    sh.fill(&[on(proj, -1.6), on(proj, 1.6), on(bracket + 6.0, 1.6), on(bracket + 6.0, -1.6)], idle_ids, 0.25);
    sh.poly(&[on(proj, -1.6), on(proj, 1.6), on(bracket + 6.0, 1.6), on(bracket + 6.0, -1.6)], true, idle_ids);
    let mut st = proj + 2.0;
    while st < bracket + 5.0 {
        sh.poly(&[on(st, -1.6), on(st + 1.2, 1.6)], false, idle_ids);
        st += 2.0;
    }
    sh.poly(&[on(bracket + 6.0, -3.5), on(bracket + 6.0, 3.5), on(bracket + 10.0, 3.5), on(bracket + 10.0, -3.5)], true, idle_ids);
    // Bracket on the throttle body holding the screw.
    sh.poly(&[on(bracket - 1.0, -5.0), on(bracket - 1.0, 5.0)], false, &[]);
    sh.poly(&[on(bracket - 1.0, -5.0), [on(bracket - 1.0, -5.0)[0], yc + hh]], false, &[]);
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
    let rest = if throttle <= idle { "en appui sur la butée" } else { "décollé de la butée" };
    sh.leader([-160.0, 120.0], on(bracket + 8.0, 0.0), &format!("butée de ralenti {}", sh.val("controls.idle_throttle")), idle_ids);
    sh.text(-156.0, 110.0, Align2::LEFT_CENTER, format!("levier {rest}"), &[], 9.5);
    sh.text(sx + 22.0, yc - hh - 4.0, Align2::LEFT_TOP, format!("papillon {}", sh.val("controls.throttle")), thr, 11.0);
    // Face-on view of the plate under the body.
    let (fx, fy, fr) = (-150.0f32, -2.0f32, 17.0f32);
    sh.circle(fx, fy, fr, &[], 0.03);
    let ell: Vec<[f32; 2]> = (0..64).map(|i| i as f32 / 64.0 * TAU).map(|q| [fx + fr * 0.96 * a.cos() * q.cos(), fy + fr * 0.96 * q.sin()]).collect();
    sh.fill(&ell, thr, 0.12);
    sh.poly(&ell, true, thr);
    sh.poly(&[[fx, fy - fr], [fx, fy + fr]], false, &[]);
    sh.text(fx, fy - fr - 3.0, Align2::CENTER_TOP, "vue de face", &[], 9.5);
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
            sh.leader([14.0, 118.0], [ntip[0] - 0.42 * 22.0, ntip[1] + 0.91 * 22.0], "injecteur", phi_ids);
        }
        K::DirectInjection => {
            let ntip = [bx0 + 8.0, deck - 1.0];
            injector(sh, ntip, [-0.5, 0.866], phi_ids);
            if inj_on {
                spray(sh, ntip, [bx0 + 40.0, deck - 30.0], 0.25, 30, phi_ids);
            }
            sh.leader([30.0, 118.0], [ntip[0] - 0.5 * 22.0, ntip[1] + 0.866 * 22.0], "injecteur direct", phi_ids);
        }
        K::Carburettor(_) | K::Premixed => {
            // Venturi throat upstream of the throttle with the main jet nozzle.
            let (vx, vw) = (-182.0f32, 7.0f32);
            sh.poly(&[[vx - 14.0, yc + hh], [vx, yc + hh - vw], [vx + 14.0, yc + hh]], false, &[]);
            sh.poly(&[[vx - 14.0, yc - hh], [vx, yc - hh + vw], [vx + 14.0, yc - hh]], false, &[]);
            sh.rect(vx - 1.5, yc - hh - 14.0, vx + 1.5, yc - 2.0, phi_ids, 0.3);
            spray(sh, [vx, yc - 2.0], [-115.0, yc + 2.0], 0.06, 26, phi_ids);
            let label = if matches!(cfg.fuel_system.kind, K::Premixed) { "mélange préparé en amont" } else { "gicleur au col du venturi" };
            sh.leader([-60.0, -8.0], [vx + 1.5, yc - hh - 10.0], label, phi_ids);
        }
    }
    sh.text(-104.0, yc - hh - 16.0, Align2::LEFT_TOP, "mélange air + carburant", phi_ids, 10.0);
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
    sh.text(bx1 + 12.0, deck - 12.0, Align2::LEFT_CENTER, format!("cliquetis : indice d'octane {}", sh.val("mixture.octane")), &["mixture.octane"], 10.5);
    // --- Exhaust with duct combustion ---
    let dc: &[&str] = &["mixture.duct_combustion"];
    sh.poly(&[[ev[0] - 10.0, deck], [80.0, 78.0], [198.0, 78.0]], false, dc);
    sh.poly(&[[ev[0] + 10.0, deck], [92.0, 52.0], [198.0, 52.0]], false, dc);
    if cfg.duct_combustion {
        let fx = 110.0 + (sh.t * 30.0) % 70.0;
        sh.poly(&[[fx, 55.0], [fx + 6.0, 64.0], [fx + 2.0, 74.0], [fx + 13.0, 64.0], [fx + 9.0, 55.0]], false, dc);
    }
    sh.text(150.0, 82.0, Align2::CENTER_BOTTOM, if cfg.duct_combustion { "combustion dans l'échappement" } else { "combustion dans l'échappement : coupée" }, dc, 10.5);
    sh.text(196.0, 47.0, Align2::RIGHT_TOP, "→ échappement", &[], 10.0);
    // --- Richness scale with the flammability band ---
    let (x0, x1, y) = (-190.0f32, 190.0f32, -84.0f32);
    let gx = |phi: f32| x0 + (x1 - x0) * ((phi - 0.4) / 1.6);
    sh.poly(&[[x0, y], [x1, y]], false, &[]);
    sh.fill(&[[gx(0.66), y - 3.0], [gx(1.6), y - 3.0], [gx(1.6), y + 3.0], [gx(0.66), y + 3.0]], &["mixture.misfire"], 0.12);
    for phi in [0.5f32, 1.0, 1.5, 2.0] {
        sh.poly(&[[gx(phi), y - 4.0], [gx(phi), y + 4.0]], false, &[]);
        sh.text(gx(phi), y - 6.0, Align2::CENTER_TOP, format!("{phi:.1}"), &[], 9.5);
    }
    let phi = cfg.phi as f32;
    sh.poly(&[[gx(phi), y + 5.0], [gx(phi) - 5.0, y + 13.0], [gx(phi) + 5.0, y + 13.0]], true, phi_ids);
    sh.text(gx(phi) + 8.0, y + 10.0, Align2::LEFT_CENTER, format!("richesse φ = {}", sh.val("mixture.phi")), phi_ids, 11.0);
    sh.text(gx(1.13), y - 17.0, Align2::CENTER_TOP, "zone inflammable", &["mixture.misfire"], 9.5);
}

// ---------------------------------------------------------------------------------------------
// Alimentation: carburettor or injector with its wall film.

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
        sh.poly(&[[0.0, -60.0], [0.0, 30.0]], false, &["fuel_system.main_jet"]);
        sh.circle(0.0, -60.0, 3.0, &["fuel_system.main_jet"], 0.5);
        sh.leader([-90.0, -40.0], [0.0, -60.0], &format!("gicleur principal {}", sh.val("fuel_system.main_jet")), &["fuel_system.main_jet"]);
        // Idle circuit downstream of the throttle with its mixture screw.
        sh.poly(&[[20.0, -50.0], [90.0, -50.0], [90.0, 12.0]], false, &["fuel_system.idle_jet"]);
        sh.circle(90.0, 12.0, 2.5, &["fuel_system.idle_screw"], 0.5);
        sh.leader([150.0, -20.0], [90.0, -50.0], &format!("gicleur de ralenti {}", sh.val("fuel_system.idle_jet")), &["fuel_system.idle_jet"]);
        sh.leader([150.0, 0.0], [90.0, 12.0], &format!("vis de richesse {}", sh.val("fuel_system.idle_screw")), &["fuel_system.idle_screw"]);
        // Accelerator pump.
        sh.rect(-110.0, -60.0, -80.0, -20.0, &["fuel_system.pump_volume"], 0.08);
        sh.poly(&[[-95.0, -20.0], [-95.0, 22.0]], false, &["fuel_system.pump_volume"]);
        sh.text(-95.0, -64.0, Align2::CENTER_TOP, format!("pompe de reprise {}", sh.val("fuel_system.pump_volume")), &["fuel_system.pump_volume"], 10.0);
        // Throttle plate.
        let a = 0.3 + sh.cfg.throttle as f32 * 1.2;
        sh.poly(&[[60.0 - 16.0 * a.cos(), 40.0 - 16.0 * a.sin()], [60.0 + 16.0 * a.cos(), 40.0 + 16.0 * a.sin()]], false, &["controls.throttle"]);
    } else {
        // Port with the injector aimed at the valve, wall film on the port floor.
        sh.poly(&[[-150.0, 70.0], [40.0, 70.0], [90.0, 20.0]], false, &[]);
        sh.poly(&[[-150.0, 20.0], [20.0, 20.0], [60.0, -10.0]], false, &[]);
        sh.fill(&[[-60.0, 20.0], [20.0, 20.0], [20.0, 26.0], [-60.0, 26.0]], &["fuel_system.film_fraction", "fuel_system.film_time_constant"], 0.18);
        sh.text(-20.0, 14.0, Align2::CENTER_TOP, format!("film pariétal {} · τ {}", sh.val("fuel_system.film_fraction"), sh.val("fuel_system.film_time_constant")), &["fuel_system.film_fraction", "fuel_system.film_time_constant"], 10.0);
        // Injector body and spray cone.
        sh.poly(&[[-70.0, 105.0], [-55.0, 105.0], [-40.0, 72.0], [-48.0, 70.0]], true, &["fuel_system.rail_pressure", "fuel_system.dead_time"]);
        for k in 0..12 {
            let f = ((k as f32 * 0.21) + sh.t * 1.3).fract();
            sh.circle(-44.0 + f * 55.0, 70.0 - f * 40.0 + (k as f32).sin() * f * 6.0, 1.0, &["fuel_system.rail_pressure"], 0.6);
        }
        sh.poly(&[[-120.0, 105.0], [20.0, 105.0]], false, &["fuel_system.rail_pressure"]);
        sh.text(-120.0, 108.0, Align2::LEFT_BOTTOM, format!("rampe {}", sh.val("fuel_system.rail_pressure")), &["fuel_system.rail_pressure"], 10.5);
        // Injection pulse over the crank angle.
        let (x0, y0) = (-150.0, -60.0);
        sh.poly(&[[x0, y0], [150.0, y0]], false, &[]);
        let soi = sh.num("fuel_system.start_of_injection") as f32;
        let xs = x0 + 300.0 * ((soi.to_degrees() + 360.0).rem_euclid(720.0) / 720.0);
        let dead = 6.0 + sh.num("fuel_system.dead_time") as f32 * 1e3 * 8.0;
        sh.poly(&[[xs, y0], [xs, y0 + 4.0], [xs + dead, y0 + 4.0], [xs + dead, y0 + 22.0], [xs + dead + 40.0, y0 + 22.0], [xs + dead + 40.0, y0]], false, &["fuel_system.start_of_injection"]);
        sh.dim([xs, y0 + 30.0], [xs + dead, y0 + 30.0], 0.0, &format!("temps mort {}", sh.val("fuel_system.dead_time")), &["fuel_system.dead_time"]);
        sh.text(xs, y0 - 3.0, Align2::CENTER_TOP, format!("début {}", sh.val("fuel_system.start_of_injection")), &["fuel_system.start_of_injection"], 10.0);
        sh.text(150.0, y0 + 40.0, Align2::RIGHT_BOTTOM, format!("coupure en décélération sous {}", sh.val("fuel_system.fuel_cut_speed")), &["fuel_system.fuel_cut", "fuel_system.fuel_cut_speed"], 10.0);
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
    sh.text(0.0, -46.0, Align2::CENTER_TOP, format!("pleine charge {} · fumée λ ≥ {}", sh.val("fuel_system.full_load_quantity"), sh.val("fuel_system.smoke_lambda")), &["fuel_system.full_load_quantity", "fuel_system.smoke_lambda"], 10.5);
    // Heat release: delay then premixed spike, then diffusion hump.
    let (x0, y0) = (100.0, -40.0);
    sh.poly(&[[x0, y0], [x0 + 150.0, y0]], false, &[]);
    sh.poly(&[[x0, y0], [x0, y0 + 110.0]], false, &[]);
    let delay = 18.0 + (55.0 - sh.num("diesel.cetane") as f32).max(0.0) * 0.6;
    let pm = 6.0 + sh.num("diesel.premixed_duration") as f32 * 1e3 * 2.0;
    sh.poly(&[[x0 + 4.0, y0], [x0 + 4.0, y0 + 10.0], [x0 + 24.0, y0 + 10.0], [x0 + 24.0, y0]], false, &[]);
    sh.dim([x0 + 4.0, y0 + 16.0], [x0 + 4.0 + delay, y0 + 16.0], 0.0, &format!("délai (cétane {})", sh.val("diesel.cetane")), &["diesel.cetane"]);
    let spike: Vec<[f32; 2]> = (0..=30).map(|i| i as f32 / 30.0).map(|f| [x0 + 4.0 + delay + f * pm, y0 + 80.0 * (PI * f).sin()]).collect();
    sh.poly(&spike, false, &["diesel.premixed_duration"]);
    let hump: Vec<[f32; 2]> = (0..=40).map(|i| i as f32 / 40.0).map(|f| [x0 + 4.0 + delay + pm * 0.5 + f * 90.0, y0 + 32.0 * (PI * f).sin().powf(0.7)]).collect();
    sh.poly(&hump, false, &["diesel.mixing_constant"]);
    sh.text(x0 + 75.0, y0 + 112.0, Align2::CENTER_BOTTOM, "dégagement de chaleur", &[], 10.5);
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
    sh.text((x1 + x2) / 2.0, -26.0, Align2::CENTER_TOP, "moteur de démarreur · solénoïde", motor, 10.5);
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
    sh.text((bx0 + bx1) / 2.0, by0 - 3.0, Align2::CENTER_TOP, format!("batterie {}", sh.val("starter.battery_voltage")), batt, 11.0);
    // Torque–speed characteristic, upper right.
    let (gx0, gy0, w, h) = (px + 125.0, 38.0, 70.0, 50.0);
    sh.poly(&[[gx0, gy0], [gx0 + w, gy0]], false, &[]);
    sh.poly(&[[gx0, gy0], [gx0, gy0 + h]], false, &[]);
    sh.poly(&[[gx0, gy0 + h * 0.9], [gx0 + w * 0.9, gy0]], false, motor);
    sh.text(gx0 + 3.0, gy0 + h * 0.95, Align2::LEFT_BOTTOM, format!("calage {}", sh.val("starter.stall_torque")), &["starter.stall_torque"], 9.5);
    sh.text(gx0 + w, gy0 - 3.0, Align2::RIGHT_TOP, format!("à vide {}", sh.val("starter.free_speed")), &["starter.free_speed"], 9.5);
    sh.text(gx0 + w / 2.0, gy0 + h + 4.0, Align2::CENTER_BOTTOM, "couple / vitesse", &[], 9.5);
    sh.text(cx, r + 10.0, Align2::CENTER_BOTTOM, format!("couronne du volant · décompresseur : levée {}", sh.val("starter.decompressor_lift")), &["starter.decompressor_lift"], 10.5);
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
    sh.text(60.0, 84.0, Align2::CENTER_BOTTOM, format!("volant J = {}", sh.val("inertia.flywheel")), &["inertia.flywheel"], 11.5);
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
    sh.text(-70.0, 64.0, Align2::CENTER_BOTTOM, "culasse / piston / chemise", split, 10.0);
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
    sh.text(150.0, 84.0, Align2::CENTER_BOTTOM, format!("air ambiant {}", sh.val("thermal.ambient_temperature")), &["thermal.ambient_temperature"], 11.0);
    sh.text(0.0, -80.0, Align2::CENTER_TOP, format!("accélération thermique × {}", sh.val("thermal.acceleration")), &["thermal.acceleration"], 10.5);
}

// ---------------------------------------------------------------------------------------------
// Simulation: discretised pipe and time steps.

fn simulation(sh: &Sheet) {
    let cells = (12.0 / sh.num("simulation.cell_scale").max(0.25) as f32).clamp(3.0, 48.0) as usize;
    let (x0, x1) = (-160.0, 160.0);
    sh.rect(x0, 30.0, x1, 60.0, &[], 0.04);
    for k in 1..cells {
        let x = x0 + (x1 - x0) * k as f32 / cells as f32;
        sh.poly(&[[x, 30.0], [x, 60.0]], false, &["simulation.cell_scale"]);
    }
    // Travelling pressure wave across the cells.
    let pts: Vec<[f32; 2]> = (0..=200).map(|i| i as f32 / 200.0).map(|f| [x0 + (x1 - x0) * f, 45.0 + 10.0 * ((f * 10.0 - sh.t * 2.0) * PI).sin()]).collect();
    sh.poly(&pts, false, &[]);
    sh.text(0.0, 66.0, Align2::CENTER_BOTTOM, format!("conduit maillé · taille des mailles × {}", sh.val("simulation.cell_scale")), &["simulation.cell_scale"], 10.5);
    // Time axis: gas steps, valve sub-steps, wall thermal steps.
    let y = -30.0;
    sh.poly(&[[x0, y], [x1, y]], false, &[]);
    let steps = (16.0 * sh.num("simulation.rate_multiplier").max(1.0) as f32).min(64.0) as usize;
    for k in 0..=steps {
        let x = x0 + (x1 - x0) * k as f32 / steps as f32;
        sh.poly(&[[x, y - 4.0], [x, y + 4.0]], false, &["simulation.rate_multiplier", "simulation.precision"]);
    }
    sh.text(x0, y + 8.0, Align2::LEFT_BOTTOM, format!("pas de calcul : {}", sh.val("simulation.rate_multiplier")), &["simulation.rate_multiplier"], 10.0);
    for k in 0..=4 {
        let x = x0 + (x1 - x0) * k as f32 / 4.0;
        sh.poly(&[[x, y - 18.0], [x, y - 8.0]], false, &["simulation.thermal_step"]);
    }
    sh.text(x0, y - 22.0, Align2::LEFT_TOP, format!("thermique des parois toutes les {}", sh.val("simulation.thermal_step")), &["simulation.thermal_step"], 10.0);
    sh.text(x1, y - 22.0, Align2::RIGHT_TOP, "soupapes à chaque sous-pas", &["simulation.valve_substeps"], 10.0);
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
    sh.text(b / 2.0 + wall + 32.0, top_tdc - s * 0.35, Align2::LEFT_CENTER, "échappement", &[], 10.5);
    sh.rect(-b / 2.0 - wall - 30.0, top_tdc - s * 0.85, -b / 2.0, top_tdc - s * 0.6, &[], 0.08);
    sh.text(-b / 2.0 - wall - 32.0, top_tdc - s * 0.72, Align2::RIGHT_CENTER, "transfert", &[], 10.5);
    // Crankcase.
    sh.circle(0.0, 0.0, 1.55 * r + 10.0, &["two_stroke.crankcase_compression_ratio"], 0.05);
    sh.text(0.0, -1.55 * r - 14.0, Align2::CENTER_TOP, format!("carter-pompe ε {}", sh.val("two_stroke.crankcase_compression_ratio")), &["two_stroke.crankcase_compression_ratio"], 11.0);
    let _ = deck;
}

fn generic(sh: &Sheet) {
    cylinder_section(sh, sh.t * 0.5, false);
}

// ---------------------------------------------------------------------------------------------
// Conduits: the duct network laid out from the cylinder outwards.

/// A node of the network layout.
#[derive(Clone, Copy, PartialEq, Eq, Hash, Debug)]
enum Node {
    Pipe(usize),
    Vol(usize),
}

fn ducts(sh: &Sheet, rect: Rect, cfg: &EngineConfig) {
    let Some(d) = &cfg.ducts else {
        sh.p.text(rect.center(), Align2::CENTER_CENTER, "Pas de réseau de conduits : soupapes reliées à des réservoirs.", FontId::monospace(13.0), DIM);
        return;
    };
    let layout = duct_layout(d);
    let max_rank = layout.iter().map(|(_, (_, r, _))| *r).max().unwrap_or(0) as f32 + 1.0;
    let rows = |side: i32| layout.iter().filter(|(_, (s, _, _))| *s == side).map(|(_, (_, _, row))| *row).max().unwrap_or(0) + 1;
    let max_rows = rows(-1).max(rows(1)) as f32;
    let area = rect.shrink2(vec2(30.0, 50.0));
    let col_w = area.width() / (2.0 * max_rank + 1.0);
    let row_h = (area.height() / max_rows).min(90.0);
    let centre = area.center();
    let place = |side: i32, rank: usize, row: usize| -> Pos2 {
        let x = centre.x + side as f32 * (rank as f32 + 1.0) * col_w;
        let y = area.min.y + row_h * (row as f32 + 0.5) + (area.height() - row_h * max_rows) * 0.5;
        pos2(x, y)
    };
    // Cylinder block in the middle.
    let cyl = Rect::from_center_size(centre, vec2(col_w * 0.5, (row_h * max_rows * 0.6).max(60.0)));
    sh.p.rect_filled(cyl, 4.0, INK.gamma_multiply(0.06));
    sh.p.rect_stroke(cyl, 4.0, Stroke::new(1.2_f32, INK), egui::StrokeKind::Inside);
    sh.p.text(cyl.center(), Align2::CENTER_CENTER, format!("{} cyl.", cfg.cylinders.len()), FontId::monospace(12.0), INK);
    let max_d = d.pipes.iter().map(|p| p.d_left.max(p.d_right)).fold(1e-3, f64::max) as f32;
    let mut centres = std::collections::HashMap::new();
    for (node, (side, rank, row)) in &layout {
        let c = place(*side, *rank, *row);
        centres.insert(*node, c);
        match node {
            Node::Pipe(i) => {
                let pp = &d.pipes[*i];
                let ids_len = format!("pipe.{}.length", pp.name);
                let ids_d = format!("pipe.{}.diameter", pp.name);
                let hot_len = sh.on(&[ids_len.as_str()]);
                let hot_d = sh.on(&[ids_d.as_str()]);
                // Drawn length grows with the pipe length (square root), thickness with the diameter.
                let max_len = d.pipes.iter().map(|p| p.length).fold(1e-3, f64::max) as f32;
                let w = col_w * (0.3 + 0.55 * (pp.length as f32 / max_len).sqrt());
                let (hl_, hr_) = (pp.d_left as f32 / max_d * 11.0 + 2.0, pp.d_right as f32 / max_d * 11.0 + 2.0);
                let (hl, hr) = if *side < 0 { (hr_, hl_) } else { (hl_, hr_) };
                let quad = vec![c + vec2(-w / 2.0, -hl), c + vec2(w / 2.0, -hr), c + vec2(w / 2.0, hr), c + vec2(-w / 2.0, hl)];
                let hot = hot_len || hot_d;
                let (fill, st) = if hot { (HOT.gamma_multiply(0.18 * sh.hot().1.max(0.4)), Stroke::new(2.0_f32, sh.hot().0)) } else { (INK.gamma_multiply(0.07), Stroke::new(1.2_f32, INK)) };
                sh.p.add(Shape::convex_polygon(quad, fill, st));
                let col = if hot { sh.hot().0 } else { DIM };
                sh.p.text(c + vec2(0.0, -hl.max(hr) - 4.0), Align2::CENTER_BOTTOM, &pp.name, FontId::monospace(11.0), col);
                sh.p.text(c + vec2(0.0, hl.max(hr) + 3.0), Align2::CENTER_TOP, format!("{:.0} × Ø{:.0}", pp.length * 1e3, pp.d_left.max(pp.d_right) * 1e3), FontId::monospace(10.0), col);
            }
            Node::Vol(j) => {
                let v = &d.volumes[*j];
                let id = format!("volume.{}.volume", v.name);
                let hot = sh.on(&[id.as_str()]);
                let side = (v.volume as f32 * 1e3).cbrt().clamp(0.3, 3.0) * row_h * 0.3;
                let r = Rect::from_center_size(c, vec2(side * 1.6, side));
                let (fill, st) = if hot { (HOT.gamma_multiply(0.18 * sh.hot().1.max(0.4)), Stroke::new(2.0_f32, sh.hot().0)) } else { (INK.gamma_multiply(0.07), Stroke::new(1.2_f32, INK)) };
                sh.p.rect(r, 6.0, fill, st, egui::StrokeKind::Inside);
                let col = if hot { sh.hot().0 } else { DIM };
                sh.p.text(r.center_top() - vec2(0.0, 3.0), Align2::CENTER_BOTTOM, &v.name, FontId::monospace(11.0), col);
                sh.p.text(r.center(), Align2::CENTER_CENTER, format!("{:.2} L", v.volume * 1e3), FontId::monospace(10.0), col);
            }
        }
    }
    // Connections.
    for (a, b, orifice) in duct_edges(d) {
        if let (Some(pa), Some(pb)) = (centres.get(&a), centres.get(&b)) {
            let hot = orifice.as_ref().is_some_and(|n| sh.on(&[format!("orifice.{n}.diameter").as_str()]));
            let col = if hot { sh.hot().0 } else { INK.gamma_multiply(0.7) };
            sh.p.line_segment([*pa, *pb], Stroke::new(if hot { 2.0 } else { 1.0_f32 }, col));
            if orifice.is_some() {
                let m = *pa + (*pb - *pa) * 0.5;
                sh.p.line_segment([m + vec2(0.0, -7.0), m + vec2(0.0, 7.0)], Stroke::new(2.0_f32, col));
            }
        }
    }
    for (node, (side, rank, _)) in &layout {
        if *rank == 0 {
            if let Some(c) = centres.get(node) {
                let edge = pos2(if *side < 0 { cyl.min.x } else { cyl.max.x }, cyl.center().y.clamp(cyl.min.y, cyl.max.y));
                sh.p.line_segment([*c + vec2(-*side as f32 * col_w * 0.39, 0.0), edge], Stroke::new(1.0_f32, INK.gamma_multiply(0.7)));
            }
        }
    }
    sh.p.text(pos2(area.min.x, rect.min.y + 16.0), Align2::LEFT_TOP, "← admission", FontId::monospace(11.0), DIM);
    sh.p.text(pos2(area.max.x, rect.min.y + 16.0), Align2::RIGHT_TOP, "échappement →", FontId::monospace(11.0), DIM);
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
/// the cylinder) and row within the column.
fn duct_layout(d: &DuctSystem) -> Vec<(Node, (i32, usize, usize))> {
    use std::collections::{HashMap, VecDeque};
    let mut seen: HashMap<Node, (i32, usize)> = HashMap::new();
    let mut q = VecDeque::new();
    for (i, p) in d.pipes.iter().enumerate() {
        if let Some(kind) = p.head_port {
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
        for m in next {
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

    #[test]
    fn every_preset_sheet_draws() {
        let dir = concat!(env!("CARGO_MANIFEST_DIR"), "/../../presets");
        let ctx = egui::Context::default();
        for e in std::fs::read_dir(dir).unwrap() {
            let p = e.unwrap().path();
            if p.extension().is_none_or(|x| x != "toml") {
                continue;
            }
            let cfg = crate::host::load_config(&p.to_string_lossy()).unwrap();
            let groups: Vec<&str> = params::registry(&cfg).iter().map(|s| s.group).collect();
            let ids: Vec<String> = params::registry(&cfg).iter().map(|s| s.id.clone()).collect();
            let _ = ctx.run(egui::RawInput::default(), |ctx| {
                egui::CentralPanel::default().show(ctx, |ui| {
                    for g in &groups {
                        for id in ids.iter().take(3) {
                            sheet(ui, &cfg, g, Some(Highlight { id, strength: 1.0 }), 1.3);
                        }
                        sheet(ui, &cfg, g, None, 0.0);
                    }
                });
            });
        }
    }

    #[test]
    fn duct_layout_reaches_every_pipe_of_the_turbo_preset() {
        let cfg = crate::host::load_config(concat!(env!("CARGO_MANIFEST_DIR"), "/../../presets/inline4_4t_si_turbo.toml")).unwrap();
        let d = cfg.ducts.as_ref().unwrap();
        let lay = duct_layout(d);
        let pipes = lay.iter().filter(|(n, _)| matches!(n, Node::Pipe(_))).count();
        assert_eq!(pipes, d.pipes.len(), "every pipe is placed");
    }
}
