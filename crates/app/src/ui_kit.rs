//! Reusable widgets of the interface (architecture §25.1): section titles with an accent bar, large
//! instrument values with a level bar, analog dials.

use std::f32::consts::PI;

use eframe::egui::{self, Align2, Color32, FontId, Pos2, Rect, Sense, Stroke, Vec2};

use crate::theme::{ACCENT, BAD, LINE, MUTED, RAISED, TEXT, WARN};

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

/// Two-column key/value row (fiche technique).
pub fn kv(ui: &mut egui::Ui, key: &str, value: impl Into<String>) {
    ui.label(egui::RichText::new(key).color(MUTED));
    ui.label(value.into());
    ui.end_row();
}

/// Large instrument value: label, value, unit, optional level bar (0..1).
pub fn big_value(
    ui: &mut egui::Ui,
    label: &str,
    value: &str,
    unit: &str,
    level: Option<f32>,
    width: f32,
) {
    ui.allocate_ui_with_layout(
        egui::vec2(width, 96.0),
        egui::Layout::top_down(egui::Align::Center),
        |ui| {
            ui.set_width(width);
            ui.label(egui::RichText::new(label).color(MUTED).size(12.5));
            ui.label(egui::RichText::new(value).size(27.0).strong().color(TEXT));
            ui.label(egui::RichText::new(unit).color(MUTED).size(12.0));
            if let Some(l) = level {
                let (r, _) = ui.allocate_exact_size(egui::vec2(width * 0.7, 5.0), Sense::hover());
                ui.painter().rect_filled(r, 2.0, RAISED);
                let mut f = r;
                f.set_width(r.width() * l.clamp(0.0, 1.0));
                let col = if l > 0.9 {
                    BAD
                } else if l > 0.75 {
                    WARN
                } else {
                    ACCENT
                };
                ui.painter().rect_filled(f, 2.0, col);
            }
        },
    );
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

/// Thin horizontal level bar (0..1) with a label on the left and a value on the right.
pub fn level_row(ui: &mut egui::Ui, label: &str, value: &str, level: f32) {
    ui.horizontal(|ui| {
        ui.label(egui::RichText::new(label).color(MUTED));
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            ui.label(value);
            let (r, _) = ui.allocate_exact_size(
                egui::vec2(ui.available_width().max(20.0), 6.0),
                Sense::hover(),
            );
            ui.painter().rect_filled(r, 3.0, RAISED);
            let mut f: Rect = r;
            f.set_width(r.width() * level.clamp(0.0, 1.0));
            ui.painter().rect_filled(f, 3.0, ACCENT);
        });
    });
}
