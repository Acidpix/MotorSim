//! Reusable widgets of the interface (architecture §25.1): section titles with an accent bar, large
//! instrument values with a level bar, analog dials.

use std::f32::consts::PI;

use eframe::egui::{self, Align2, Color32, FontId, Pos2, Rect, Sense, Stroke, UiBuilder, Vec2};

use crate::theme::{ACCENT, BAD, LINE, MUTED, RAISED, TEXT, WARN, strong};

/// Height of a table row.
const ROW_H: f32 = 27.0;

/// Splits a row into its icon, key and value parts and draws the icon, the key and the rule below.
fn row_frame(ui: &mut egui::Ui, icon: Option<&str>, key: &str) -> (Rect, egui::Response) {
    let w = ui.available_width();
    let (r, resp) = ui.allocate_exact_size(egui::vec2(w, ROW_H), Sense::hover());
    let p = ui.painter_at(r);
    let mut x = r.min.x + 4.0;
    if let Some(i) = icon {
        p.text(Pos2::new(x + 9.0, r.center().y), Align2::CENTER_CENTER, i, FontId::proportional(16.0), MUTED);
        x += 28.0;
    }
    let split = r.min.x + (w * 0.5).max(x - r.min.x + 60.0).min(w - 60.0);
    p.with_clip_rect(Rect::from_min_max(r.min, Pos2::new(split - 6.0, r.max.y))).text(
        Pos2::new(x, r.center().y),
        Align2::LEFT_CENTER,
        key,
        FontId::proportional(13.5),
        Color32::from_rgb(196, 205, 220),
    );
    p.line_segment([Pos2::new(r.min.x, r.max.y - 0.5), Pos2::new(r.max.x, r.max.y - 0.5)], Stroke::new(1.0_f32, LINE));
    (Rect::from_min_max(Pos2::new(split, r.min.y), r.max), resp)
}

/// Table row: optional icon, key, value and an optional right-aligned note (e.g. "@ 6200 tr/min").
pub fn row(ui: &mut egui::Ui, icon: Option<&str>, key: &str, value: &str, note: Option<&str>) -> egui::Response {
    let (v, resp) = row_frame(ui, icon, key);
    let p = ui.painter_at(v);
    p.text(Pos2::new(v.min.x, v.center().y), Align2::LEFT_CENTER, value, FontId::proportional(13.5), TEXT);
    if let Some(n) = note {
        p.text(Pos2::new(v.max.x - 4.0, v.center().y), Align2::RIGHT_CENTER, n, FontId::proportional(12.5), MUTED);
    }
    resp
}

/// Table row whose value is an interactive widget.
pub fn row_with(ui: &mut egui::Ui, icon: Option<&str>, key: &str, add: impl FnOnce(&mut egui::Ui)) -> egui::Response {
    let (v, resp) = row_frame(ui, icon, key);
    let inner = Rect::from_min_max(Pos2::new(v.min.x, v.min.y + 2.0), Pos2::new(v.max.x - 2.0, v.max.y - 2.0));
    ui.scope_builder(UiBuilder::new().max_rect(inner).layout(egui::Layout::left_to_right(egui::Align::Center)), add);
    resp
}


/// Square icon button; `selected` draws it in the accent colour.
pub fn icon_button(ui: &mut egui::Ui, icon: &str, tooltip: &str, selected: bool) -> egui::Response {
    let (r, resp) = ui.allocate_exact_size(egui::vec2(38.0, 32.0), Sense::click());
    let p = ui.painter_at(r);
    let (fill, stroke, col) = if selected {
        (ACCENT.gamma_multiply(0.22), Stroke::new(1.0_f32, ACCENT), ACCENT)
    } else if resp.hovered() {
        (RAISED, Stroke::new(1.0_f32, LINE), TEXT)
    } else {
        (Color32::TRANSPARENT, Stroke::NONE, Color32::from_rgb(190, 200, 215))
    };
    p.rect(r.shrink(1.0), 5.0, fill, stroke, egui::StrokeKind::Inside);
    // Plain text labels ("3D", "2D") in the bold face, icons in the icon font size.
    let font = if icon.is_ascii() { strong(14.5) } else { FontId::proportional(19.0) };
    p.text(r.center(), Align2::CENTER_CENTER, icon, font, col);
    resp.on_hover_text(tooltip).on_hover_cursor(egui::CursorIcon::PointingHand)
}

/// Large filled command button (play, pause, stop).
pub fn command_button(ui: &mut egui::Ui, icon: &str, tooltip: &str, primary: bool, active: bool) -> egui::Response {
    let (r, resp) = ui.allocate_exact_size(egui::vec2(48.0, 32.0), Sense::click());
    let p = ui.painter_at(r);
    let fill = match (primary, active || resp.hovered()) {
        (true, _) => if resp.hovered() { Color32::from_rgb(80, 165, 255) } else { ACCENT },
        (false, true) => Color32::from_rgb(52, 66, 94),
        (false, false) => RAISED,
    };
    p.rect_filled(r, 4.0, fill);
    if active && !primary {
        p.rect_stroke(r, 4.0, Stroke::new(1.0_f32, ACCENT), egui::StrokeKind::Inside);
    }
    p.text(r.center(), Align2::CENTER_CENTER, icon, FontId::proportional(18.0), Color32::WHITE);
    resp.on_hover_text(tooltip).on_hover_cursor(egui::CursorIcon::PointingHand)
}

/// Legend entry: coloured square and label.
pub fn legend_chip(ui: &mut egui::Ui, color: Color32, label: &str) {
    let (r, _) = ui.allocate_exact_size(egui::vec2(11.0, 11.0), Sense::hover());
    ui.painter().rect_filled(r, 2.0, color);
    ui.label(egui::RichText::new(label).size(12.5));
}

/// Instrument block: icon, label, large value, unit and an optional level bar (0..1).
#[allow(clippy::too_many_arguments)]
pub fn instrument(ui: &mut egui::Ui, icon: &str, label: &str, value: &str, unit: &str, level: Option<f32>, width: f32) {
    ui.allocate_ui_with_layout(egui::vec2(width, 118.0), egui::Layout::top_down(egui::Align::Center), |ui| {
        ui.set_width(width);
        ui.spacing_mut().item_spacing.y = 3.0;
        ui.label(egui::RichText::new(icon).size(24.0).color(Color32::from_rgb(200, 210, 225)));
        ui.label(egui::RichText::new(label).color(MUTED).size(12.5));
        ui.label(egui::RichText::new(value).font(strong(26.0)).color(TEXT));
        ui.label(egui::RichText::new(unit).color(MUTED).size(12.0));
        if let Some(l) = level {
            level_bar(ui, width * 0.72, l);
        }
    });
}

/// Thin level bar (0..1), accent then warning and red near the top.
pub fn level_bar(ui: &mut egui::Ui, width: f32, level: f32) {
    let (r, _) = ui.allocate_exact_size(egui::vec2(width, 5.0), Sense::hover());
    ui.painter().rect_filled(r, 2.0, RAISED);
    let mut f = r;
    f.set_width(r.width() * level.clamp(0.0, 1.0));
    let col = if level > 0.9 {
        BAD
    } else if level > 0.75 {
        WARN
    } else {
        ACCENT
    };
    ui.painter().rect_filled(f, 2.0, col);
}

/// Section title: accent bar, bold text, thin rule below.
pub fn section(ui: &mut egui::Ui, title: &str) {
    ui.horizontal(|ui| {
        let (r, _) = ui.allocate_exact_size(egui::vec2(3.0, 18.0), Sense::hover());
        ui.painter().rect_filled(r, 1.0, ACCENT);
        ui.label(egui::RichText::new(title).strong().size(15.0));
    });
    let w = ui.available_width();
    let (r, _) = ui.allocate_exact_size(egui::vec2(w, 1.0), Sense::hover());
    ui.painter().rect_filled(r, 0.0, LINE);
    ui.add_space(2.0);
}



/// Analog dial (tachometer, pressure gauge): 270° arc, ticks, red zone from `red`, needle at
/// `value`, numeric readout. `scale` divides the tick labels (e.g. 1000 for ×1000 rpm).
#[allow(clippy::too_many_arguments)]
pub fn dial(
    ui: &mut egui::Ui,
    size: f32,
    value: f64,
    min: f64,
    max: f64,
    red: Option<f64>,
    label: &str,
    readout: &str,
    scale: f64,
) {
    // The caption sits under the dial, outside the face.
    let (rect, _) = ui.allocate_exact_size(Vec2::new(size, size + size * 0.1), Sense::hover());
    let p = ui.painter_at(rect);
    let c = Pos2::new(rect.center().x, rect.min.y + size * 0.5);
    let r = size * 0.44;
    let (a0, a1) = (PI * 0.75, PI * 2.25); // from bottom-left, clockwise to bottom-right
    let ang = |v: f64| a0 + (a1 - a0) * (((v - min) / (max - min)).clamp(0.0, 1.0) as f32);
    let pt = |a: f32, rr: f32| Pos2::new(c.x + rr * a.cos(), c.y + rr * a.sin());
    p.circle_filled(c, r * 1.06, Color32::from_rgb(12, 18, 30));
    p.circle_stroke(c, r * 1.06, Stroke::new(1.5_f32, LINE));
    let arc = |from: f64, to: f64, col: Color32, w: f32| {
        let n = 48;
        let pts: Vec<Pos2> = (0..=n)
            .map(|i| {
                pt(
                    ang(from) + (ang(to) - ang(from)) * i as f32 / n as f32,
                    r * 0.92,
                )
            })
            .collect();
        p.add(egui::Shape::line(pts, Stroke::new(w, col)));
    };
    arc(min, max, RAISED, 6.0);
    if let Some(rz) = red {
        arc(rz, max, BAD.gamma_multiply(0.85), 6.0);
    }
    arc(min, value.clamp(min, max), ACCENT, 6.0);
    // Ticks every tenth of the range, labels every fifth of it.
    for i in 0..=10 {
        let v = min + (max - min) * i as f64 / 10.0;
        let a = ang(v);
        let major = i % 2 == 0;
        p.line_segment(
            [pt(a, r * if major { 0.70 } else { 0.76 }), pt(a, r * 0.82)],
            Stroke::new(if major { 2.0 } else { 1.0_f32 }, MUTED),
        );
        if major {
            let span = (max - min) / scale;
            let txt = if span < 10.0 {
                format!("{:.1}", v / scale)
            } else {
                format!("{:.0}", v / scale)
            };
            p.text(
                pt(a, r * 0.56),
                Align2::CENTER_CENTER,
                txt,
                FontId::proportional((size * 0.065).max(9.5)),
                MUTED,
            );
        }
    }
    let a = ang(value);
    p.line_segment(
        [pt(a + PI, r * 0.12), pt(a, r * 0.86)],
        Stroke::new(2.5_f32, Color32::from_rgb(255, 120, 60)),
    );
    p.circle_filled(c, r * 0.07, Color32::from_rgb(200, 205, 215));
    // Readout in the open bottom quarter of the arc, caption below the face.
    p.text(
        c + egui::vec2(0.0, r * 0.74),
        Align2::CENTER_CENTER,
        readout,
        FontId::proportional(size * 0.095),
        TEXT,
    );
    p.text(
        Pos2::new(c.x, rect.max.y - size * 0.04),
        Align2::CENTER_CENTER,
        label,
        FontId::proportional((size * 0.06).max(10.5)),
        MUTED,
    );
}

