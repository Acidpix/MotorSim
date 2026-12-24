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

/// Draws the sheet of a settings category into the remaining space of `ui`.
pub fn sheet(ui: &mut egui::Ui, cfg: &EngineConfig, group: &str, hl: Option<Highlight>, time: f64) {
    let rect = ui.available_rect_before_wrap();
    ui.allocate_rect(rect, egui::Sense::hover());
    let p = ui.painter_at(rect);
    background(&p, rect);
    let t = time as f32;
    // World extents of the drawing (mm), fitted into the sheet with a margin.
    let (bounds, draw): ([f32; 4], fn(&Sheet)) = match group {
        "Géométrie" => (geometry_bounds(cfg), geometry),
        "Distribution" => (two_panel_bounds(cfg), distribution),
        "Allumage" => (two_panel_bounds(cfg), ignition),
        "Mélange" => ([-160.0, 160.0, -70.0, 110.0], mixture),
        "Alimentation" | "Diesel" => ([-160.0, 160.0, -70.0, 110.0], if group == "Diesel" { diesel } else { fuel }),
        "Démarreur" => ([-160.0, 160.0, -90.0, 100.0], starter),
        "Inertie" => ([-140.0, 140.0, -90.0, 90.0], inertia),
        "Thermique" => ([-170.0, 170.0, -90.0, 110.0], thermal),
        "Simulation" => ([-170.0, 170.0, -80.0, 90.0], simulation),
        "Commandes" => ([-140.0, 140.0, -80.0, 90.0], controls),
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
    title_block(&p, rect, group, k);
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
    let b = Rect::from_min_max(pos2(r.max.x - 330.0, r.max.y - 44.0), pos2(r.max.x - 10.0, r.max.y - 10.0));
    p.rect_filled(b, 0.0, BG);
    p.rect_stroke(b, 0.0, Stroke::new(1.0_f32, INK.gamma_multiply(0.6)), egui::StrokeKind::Inside);
    p.line_segment([pos2(b.min.x + 190.0, b.min.y), pos2(b.min.x + 190.0, b.max.y)], Stroke::new(1.0_f32, INK.gamma_multiply(0.6)));
    p.text(b.min + vec2(8.0, 6.0), Align2::LEFT_TOP, format!("MOTORSIM · {}", group.to_uppercase()), FontId::monospace(12.0), INK);
    p.text(b.min + vec2(8.0, 21.0), Align2::LEFT_TOP, "planche explicative", FontId::monospace(10.0), DIM);
    p.text(pos2(b.min.x + 198.0, b.min.y + 6.0), Align2::LEFT_TOP, "cotes en mm", FontId::monospace(10.5), DIM);
    p.text(pos2(b.min.x + 198.0, b.min.y + 21.0), Align2::LEFT_TOP, format!("{k:.2} px/mm"), FontId::monospace(10.0), DIM);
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
// Allumage: plugs and flame kernels (left), timing disc with the advance (right).

fn ignition(sh: &Sheet) {
    let cfg = sh.cfg;
    let b = cfg.kin.bore.si() as f32 * 1e3;
    head_top(sh, 0.0, &["ignition.n_plugs"], &|_| vec![]);
    // Flame kernels growing from each plug, with cycle-to-cycle dispersion.
    let phase = (sh.t * 0.8).fract();
    let disp = sh.num("ignition.cyclic_variability") as f32;
    for (i, pl) in cfg.layout.plugs.iter().enumerate() {
        let (x, y) = (pl.x.si() as f32 * 1e3, pl.y.si() as f32 * 1e3);
        for k in 0..3 {
            let jitter = 1.0 + disp * ((i * 7 + k * 13) as f32).sin() * 3.0;
            let r = (phase * b * 0.42 * jitter).max(1.0);
            let ids: &[&str] = if k == 0 { &["ignition.n_plugs", "ignition.cyclic_variability"] } else { &["ignition.cyclic_variability"] };
            sh.arc(x, y, r, 0.0, TAU, ids);
        }
    }
    sh.text(0.0, b * 0.75, Align2::CENTER_BOTTOM, format!("{} bougie(s) · fronts de flamme", cfg.layout.plugs.len()), &["ignition.n_plugs"], 11.0);
    // Timing disc.
    let (cx, r) = (b * 2.0, b * 0.55);
    sh.circle(cx, 0.0, r, &[], 0.04);
    for k in 0..36 {
        let a = k as f32 / 36.0 * TAU;
        let rr = if k % 3 == 0 { 0.88 } else { 0.93 };
        sh.poly(&[[cx + r * rr * a.sin(), r * rr * a.cos()], [cx + r * a.sin(), r * a.cos()]], false, &[]);
    }
    sh.text(cx, r + 4.0, Align2::CENTER_BOTTOM, "PMH", &[], 11.0);
    let adv = (cfg.advance as f32).abs();
    let crank_adv = (cfg.cranking_advance as f32).abs();
    sh.arc(cx, 0.0, r * 0.72, FRAC_PI_2, FRAC_PI_2 + adv, &["ignition.advance"]);
    let a = FRAC_PI_2 + adv;
    sh.poly(&[[cx, 0.0], [cx + r * a.cos(), r * a.sin()]], false, &["ignition.advance"]);
    sh.text(cx + r * 1.08 * a.cos(), r * 1.08 * a.sin(), Align2::RIGHT_CENTER, format!("avance {}", sh.val("ignition.advance")), &["ignition.advance"], 11.0);
    sh.arc(cx, 0.0, r * 0.5, FRAC_PI_2, FRAC_PI_2 + crank_adv, &["ignition.cranking_advance"]);
    sh.text(cx, -r * 0.2, Align2::CENTER_CENTER, format!("démarrage {}", sh.val("ignition.cranking_advance")), &["ignition.cranking_advance"], 10.0);
    // Crank arm turning.
    let th = sh.t * 1.2;
    sh.poly(&[[cx, 0.0], [cx + r * 0.85 * th.sin(), r * 0.85 * th.cos()]], false, &[]);
    // Rev limiter scale.
    let (tx, ty, tr) = (cx, -r * 1.25, r * 0.5);
    let lim = if cfg.rev_limit.is_finite() { cfg.rev_limit as f32 * 60.0 / TAU } else { 8000.0 };
    let max = (lim * 1.25 / 1000.0).ceil() * 1000.0;
    let ang = |rpm: f32| PI * (1.0 - rpm / max);
    sh.arc(tx, ty, tr, ang(0.0), ang(lim), &[]);
    sh.arc(tx, ty, tr, ang(lim), ang(max), &["ignition.rev_limit"]);
    sh.text(tx, ty - 6.0, Align2::CENTER_TOP, format!("limiteur {}", sh.val("ignition.rev_limit")), &["ignition.rev_limit"], 10.5);
}

// ---------------------------------------------------------------------------------------------
// Mélange: intake port with spray, richness scale and flammability limits, knock, duct flame.

fn mixture(sh: &Sheet) {
    // Intake port leading into a cylinder.
    sh.rect(-40.0, -40.0, 40.0, 60.0, &[], 0.04);
    sh.poly(&[[-150.0, 85.0], [-60.0, 85.0], [-25.0, 60.0]], false, &[]);
    sh.poly(&[[-150.0, 55.0], [-70.0, 55.0], [-40.0, 40.0]], false, &[]);
    // Spray droplets moving toward the valve.
    for i in 0..40 {
        let f = ((i as f32 * 0.137) + sh.t * 0.6).fract();
        let x = -120.0 + f * 85.0;
        let y = 70.0 - f * 18.0 + ((i * 31) as f32).sin() * 6.0 * f;
        sh.circle(x, y, 1.1, &["mixture.phi"], 0.6);
    }
    sh.text(-120.0, 92.0, Align2::LEFT_BOTTOM, "mélange air + carburant", &["mixture.phi"], 11.0);
    // End-gas pressure waves (knock), depends on octane.
    let ph = (sh.t * 1.5).fract();
    for k in 0..3 {
        let r = 8.0 + (ph + k as f32 / 3.0).fract() * 28.0;
        sh.arc(28.0, 40.0, r, PI * 0.6, PI * 1.4, &["mixture.octane"]);
    }
    sh.text(0.0, -46.0, Align2::CENTER_TOP, format!("indice d'octane {}", sh.val("mixture.octane")), &["mixture.octane"], 11.0);
    // Duct combustion: flame in the exhaust pipe.
    sh.poly(&[[40.0, 50.0], [150.0, 50.0]], false, &["mixture.duct_combustion"]);
    sh.poly(&[[40.0, 30.0], [150.0, 30.0]], false, &["mixture.duct_combustion"]);
    let fx = 70.0 + (sh.t * 30.0) % 70.0;
    sh.poly(&[[fx, 32.0], [fx + 6.0, 40.0], [fx + 2.0, 48.0], [fx + 12.0, 40.0]], false, &["mixture.duct_combustion"]);
    sh.text(95.0, 56.0, Align2::CENTER_BOTTOM, "combustion dans l'échappement", &["mixture.duct_combustion"], 10.5);
    // Richness scale with the flammability band.
    let (x0, x1, y) = (-150.0, 150.0, -62.0);
    let gx = |phi: f32| x0 + (x1 - x0) * ((phi - 0.4) / 1.6);
    sh.poly(&[[x0, y], [x1, y]], false, &[]);
    sh.fill(&[[gx(0.55), y - 3.0], [gx(1.6), y - 3.0], [gx(1.6), y + 3.0], [gx(0.55), y + 3.0]], &["mixture.misfire"], 0.12);
    for phi in [0.5f32, 1.0, 1.5, 2.0] {
        sh.poly(&[[gx(phi), y - 4.0], [gx(phi), y + 4.0]], false, &[]);
        sh.text(gx(phi), y - 6.0, Align2::CENTER_TOP, format!("{phi:.1}"), &[], 9.5);
    }
    let phi = sh.cfg.phi as f32;
    sh.poly(&[[gx(phi), y - 9.0], [gx(phi) - 5.0, y - 17.0], [gx(phi) + 5.0, y - 17.0]], true, &["mixture.phi"]);
    sh.text(gx(phi), y + 8.0, Align2::CENTER_BOTTOM, format!("richesse φ = {}", sh.val("mixture.phi")), &["mixture.phi"], 11.0);
    sh.text(gx(1.07), y - 20.0, Align2::CENTER_TOP, "zone inflammable", &["mixture.misfire"], 9.5);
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
// Démarreur: ring gear, pinion, motor, battery, torque–speed line.

fn starter(sh: &Sheet) {
    let th = sh.t * 0.9;
    let (cx, r) = (-60.0, 70.0);
    sh.circle(cx, 0.0, r, &["inertia.flywheel"], 0.05);
    let teeth: Vec<[f32; 2]> = (0..=240)
        .map(|i| {
            let a = i as f32 / 240.0 * TAU + th;
            let rr = if (i / 2) % 2 == 0 { r + 4.0 } else { r };
            [cx + rr * a.cos(), rr * a.sin()]
        })
        .collect();
    sh.poly(&teeth, false, &[]);
    sh.circle(cx, 0.0, 14.0, &[], 0.2);
    // Pinion and motor.
    let (px, pr) = (cx + r + 16.0, 12.0);
    sh.circle(px, 0.0, pr, &["starter.free_speed", "starter.stall_torque"], 0.2);
    sh.rect(px - 10.0, 14.0, px + 60.0, 50.0, &["starter.free_speed", "starter.stall_torque"], 0.08);
    sh.text(px + 25.0, 54.0, Align2::CENTER_BOTTOM, "moteur de démarreur", &[], 10.5);
    // Battery.
    sh.rect(px + 10.0, -70.0, px + 70.0, -36.0, &["starter.battery_voltage"], 0.08);
    sh.text(px + 40.0, -53.0, Align2::CENTER_CENTER, format!("+ {} −", sh.val("starter.battery_voltage")), &["starter.battery_voltage"], 11.0);
    sh.poly(&[[px + 20.0, -36.0], [px + 20.0, 14.0]], false, &["starter.battery_voltage"]);
    // Torque–speed characteristic.
    let (x0, y0, w, h) = (-150.0, -85.0, 60.0, 50.0);
    sh.poly(&[[x0, y0], [x0 + w, y0]], false, &[]);
    sh.poly(&[[x0, y0], [x0, y0 + h]], false, &[]);
    sh.poly(&[[x0, y0 + h * 0.9], [x0 + w * 0.9, y0]], false, &["starter.stall_torque", "starter.free_speed"]);
    sh.text(x0 + 3.0, y0 + h * 0.95, Align2::LEFT_BOTTOM, format!("calage {}", sh.val("starter.stall_torque")), &["starter.stall_torque"], 9.5);
    sh.text(x0 + w, y0 - 3.0, Align2::RIGHT_TOP, format!("à vide {}", sh.val("starter.free_speed")), &["starter.free_speed"], 9.5);
    sh.text(cx, 82.0, Align2::CENTER_BOTTOM, format!("décompresseur : levée {}", sh.val("starter.decompressor_lift")), &["starter.decompressor_lift"], 10.5);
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
// Commandes: throttle body.

fn controls(sh: &Sheet) {
    let r = 50.0;
    sh.poly(&[[-140.0, r], [60.0, r]], false, &[]);
    sh.poly(&[[-140.0, -r], [60.0, -r]], false, &[]);
    // Face-on view: the plate seen along the flow covers the bore according to its angle.
    let closed0 = 0.12;
    let a0 = closed0 + (FRAC_PI_2 - closed0) * sh.cfg.throttle as f32;
    sh.circle(115.0, 0.0, r * 0.9, &[], 0.03);
    let ell: Vec<[f32; 2]> = (0..64).map(|i| i as f32 / 64.0 * TAU).map(|t| [115.0 + r * 0.88 * a0.cos() * t.cos(), r * 0.88 * t.sin()]).collect();
    sh.fill(&ell, &["controls.throttle"], 0.12);
    sh.poly(&ell, true, &["controls.throttle"]);
    sh.poly(&[[115.0, -r], [115.0, r]], false, &[]);
    sh.text(115.0, -r - 8.0, Align2::CENTER_TOP, "vue de face", &[], 10.0);
    let closed = 0.12;
    let a = closed + (FRAC_PI_2 - closed) * sh.cfg.throttle as f32;
    sh.poly(&[[-r * a.sin(), -r * a.cos()], [r * a.sin(), r * a.cos()]], false, &["controls.throttle"]);
    sh.circle(0.0, 0.0, 4.0, &[], 0.4);
    // Lever and idle stop screw.
    let idle = closed + (FRAC_PI_2 - closed) * sh.num("controls.idle_throttle") as f32;
    sh.poly(&[[0.0, 0.0], [40.0 * idle.cos(), 75.0 + 20.0 * idle.sin()]], false, &["controls.idle_throttle"]);
    sh.rect(48.0, 68.0, 90.0, 76.0, &["controls.idle_throttle"], 0.1);
    sh.text(-140.0, r + 8.0, Align2::LEFT_BOTTOM, "air →", &[], 11.0);
    sh.text(0.0, -r - 8.0, Align2::CENTER_TOP, format!("papillon {}", sh.val("controls.throttle")), &["controls.throttle"], 11.5);
    sh.text(92.0, 80.0, Align2::LEFT_BOTTOM, format!("butée de ralenti {}", sh.val("controls.idle_throttle")), &["controls.idle_throttle"], 10.5);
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
