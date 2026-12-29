//! Reusable widgets of the interface (architecture §25.1): section titles with an accent bar, large
//! instrument values with a level bar, analog dials.

use std::f32::consts::PI;

use eframe::egui::{self, Align2, Color32, FontId, Pos2, Rect, Sense, Stroke, UiBuilder, Vec2};

use crate::theme::{BUTTON_RADIUS, accent, bad, bg, line, mix, muted, raised, soft, strong, text, warn};

/// Number padded to `width` characters with figure spaces (as wide as a digit): the text keeps its
/// width while the value changes.
pub fn fig(v: f64, width: usize, prec: usize) -> String {
    if !v.is_finite() {
        return format!("{:>width$}", "—").replace(' ', "\u{2007}");
    }
    // No "-0" for values that round to zero.
    let v = if v.abs() < 0.5 * 10f64.powi(-(prec as i32)) { 0.0 } else { v };
    format!("{v:>width$.prec$}").replace(' ', "\u{2007}")
}

/// A typed number, with a point or a comma for the decimals; spaces are ignored.
fn parse_number(s: &str) -> Option<f64> {
    s.chars().filter(|c| !c.is_whitespace()).map(|c| match c { ',' => '.', '−' => '-', c => c }).collect::<String>().parse().ok()
}

/// Number field: typed freely, taken on Enter, Tab or a click elsewhere, given up on Escape; the bounds apply to
/// the whole number, not while it is typed. Dragging acts at once. Every number field of the interface is made
/// with this or with [`slider`].
pub fn num_field<Num: egui::emath::Numeric>(value: &mut Num) -> egui::DragValue<'_> {
    egui::DragValue::new(value).update_while_editing(false).custom_parser(parse_number)
}

/// Slider whose number is typed like that of [`num_field`].
pub fn slider<Num: egui::emath::Numeric>(value: &mut Num, range: std::ops::RangeInclusive<Num>) -> egui::Slider<'_> {
    egui::Slider::new(value, range).update_while_editing(false).custom_parser(parse_number)
}

/// Height of a table row.
const ROW_H: f32 = 27.0;

/// Splits a row into its icon, key and value parts and draws the icon, the key and the rule below.
fn row_frame(ui: &mut egui::Ui, icon: Option<&str>, key: &str, share: f32) -> (Rect, egui::Response) {
    let w = ui.available_width();
    let (r, resp) = ui.allocate_exact_size(egui::vec2(w, ROW_H), Sense::hover());
    let p = ui.painter_at(r);
    let mut x = r.min.x + 4.0;
    if let Some(i) = icon {
        p.text(Pos2::new(x + 9.0, r.center().y), Align2::CENTER_CENTER, i, FontId::proportional(16.0), muted());
        x += 28.0;
    }
    let split = r.min.x + (w * share).max(x - r.min.x + 60.0).min(w - 40.0);
    p.with_clip_rect(Rect::from_min_max(r.min, Pos2::new(split - 6.0, r.max.y))).text(
        Pos2::new(x, r.center().y),
        Align2::LEFT_CENTER,
        key,
        FontId::proportional(13.5),
        soft(),
    );
    p.line_segment([Pos2::new(r.min.x, r.max.y - 0.5), Pos2::new(r.max.x, r.max.y - 0.5)], Stroke::new(1.0_f32, line()));
    (Rect::from_min_max(Pos2::new(split, r.min.y), r.max), resp)
}

/// Table row: optional icon, key, value and an optional right-aligned note (e.g. "@ 6200 tr/min").
pub fn row(ui: &mut egui::Ui, icon: Option<&str>, key: &str, value: &str, note: Option<&str>) -> egui::Response {
    let (v, resp) = row_frame(ui, icon, key, 0.5);
    let p = ui.painter_at(v);
    p.text(Pos2::new(v.min.x, v.center().y), Align2::LEFT_CENTER, value, FontId::proportional(13.5), text());
    if let Some(n) = note {
        p.text(Pos2::new(v.max.x - 4.0, v.center().y), Align2::RIGHT_CENTER, n, FontId::proportional(12.5), muted());
    }
    resp
}

/// Table row whose value is an interactive widget.
pub fn row_with(ui: &mut egui::Ui, icon: Option<&str>, key: &str, add: impl FnOnce(&mut egui::Ui)) -> egui::Response {
    row_split(ui, icon, key, 0.5, add)
}

/// [`row_with`] with the share of the width given to the key.
pub fn row_split(ui: &mut egui::Ui, icon: Option<&str>, key: &str, share: f32, add: impl FnOnce(&mut egui::Ui)) -> egui::Response {
    let (v, resp) = row_frame(ui, icon, key, share);
    let inner = Rect::from_min_max(Pos2::new(v.min.x, v.min.y + 2.0), Pos2::new(v.max.x - 2.0, v.max.y - 2.0));
    // A child that does not report its size: a field wider than its place must not widen the table.
    let mut ui = ui.new_child(UiBuilder::new().max_rect(inner).layout(egui::Layout::left_to_right(egui::Align::Center)));
    ui.shrink_clip_rect(inner.expand(1.0));
    // Buttons and fields as high as the row allows, not more.
    ui.spacing_mut().button_padding.y = 2.0;
    ui.spacing_mut().interact_size.y = 22.0;
    add(&mut ui);
    resp
}


/// Square icon button; `selected` draws it in the accent colour.
pub fn icon_button(ui: &mut egui::Ui, icon: &str, tooltip: &str, selected: bool) -> egui::Response {
    let (r, resp) = ui.allocate_exact_size(egui::vec2(38.0, 32.0), Sense::click());
    let p = ui.painter_at(r);
    let (fill, stroke, col) = if selected {
        (accent().gamma_multiply(0.22), Stroke::new(1.0_f32, accent()), accent())
    } else if resp.hovered() {
        (raised(), Stroke::new(1.0_f32, line()), text())
    } else {
        (Color32::TRANSPARENT, Stroke::NONE, soft())
    };
    p.rect(r.shrink(1.0), BUTTON_RADIUS as f32, fill, stroke, egui::StrokeKind::Inside);
    // Plain text labels ("3D", "2D") in the bold face, icons in the icon font size.
    let font = if icon.is_ascii() { strong(14.5) } else { FontId::proportional(19.0) };
    p.text(r.center(), Align2::CENTER_CENTER, icon, font, col);
    resp.on_hover_text(tooltip).on_hover_cursor(egui::CursorIcon::PointingHand)
}

/// Toolbar button with a word instead of an icon; same look as [`icon_button`].
pub fn text_button(ui: &mut egui::Ui, label: &str, tooltip: &str, selected: bool) -> egui::Response {
    let g = ui.painter().layout_no_wrap(label.into(), strong(13.5), Color32::WHITE);
    let (r, resp) = ui.allocate_exact_size(egui::vec2(g.size().x + 20.0, 32.0), Sense::click());
    let (fill, stroke, col) = if selected {
        (accent().gamma_multiply(0.22), Stroke::new(1.0_f32, accent()), accent())
    } else if resp.hovered() {
        (raised(), Stroke::new(1.0_f32, line()), text())
    } else {
        (Color32::TRANSPARENT, Stroke::NONE, soft())
    };
    let p = ui.painter_at(r);
    p.rect(r.shrink(1.0), BUTTON_RADIUS as f32, fill, stroke, egui::StrokeKind::Inside);
    p.galley_with_override_text_color(r.center() - g.size() / 2.0, g, col);
    resp.on_hover_text(tooltip).on_hover_cursor(egui::CursorIcon::PointingHand)
}

/// Entry of a vertical side menu.
pub fn menu_entry(ui: &mut egui::Ui, icon: &str, label: &str, selected: bool) -> egui::Response {
    let (r, resp) = ui.allocate_exact_size(egui::vec2(ui.available_width(), 38.0), Sense::click());
    let p = ui.painter_at(r);
    if selected {
        p.rect_filled(r, BUTTON_RADIUS as f32, accent().gamma_multiply(0.14));
        p.rect_filled(Rect::from_min_max(r.min + egui::vec2(0.0, 9.0), Pos2::new(r.min.x + 3.0, r.max.y - 9.0)), 1.5, accent());
    } else if resp.hovered() {
        p.rect_filled(r, BUTTON_RADIUS as f32, raised());
    }
    let col = if selected { accent() } else if resp.hovered() { text() } else { soft() };
    p.text(Pos2::new(r.min.x + 22.0, r.center().y), Align2::CENTER_CENTER, icon, FontId::proportional(18.0), col);
    p.text(Pos2::new(r.min.x + 42.0, r.center().y), Align2::LEFT_CENTER, label, strong(14.0), col);
    resp.on_hover_cursor(egui::CursorIcon::PointingHand)
}

/// Preview of a colour set: a small card with its accent, its text and its name.
pub fn theme_swatch(ui: &mut egui::Ui, name: &str, set: &crate::theme::Colors, selected: bool) -> egui::Response {
    use crate::theme::Slot;
    let c = |s: Slot| {
        let v = set.0[s as usize];
        Color32::from_rgb(v[0], v[1], v[2])
    };
    let (r, resp) = ui.allocate_exact_size(egui::vec2(132.0, 78.0), Sense::click());
    let p = ui.painter_at(r);
    let edge = if selected || resp.hovered() { accent() } else { line() };
    p.rect(r, 10.0, c(Slot::Bg), Stroke::new(if selected { 2.0 } else { 1.0_f32 }, edge), egui::StrokeKind::Inside);
    let card = Rect::from_min_max(r.min + egui::vec2(9.0, 9.0), r.max - egui::vec2(9.0, 27.0));
    p.rect(card, 6.0, c(Slot::Card), Stroke::new(1.0_f32, c(Slot::Line)), egui::StrokeKind::Inside);
    p.rect_filled(Rect::from_min_size(card.min + egui::vec2(8.0, 9.0), egui::vec2(34.0, 6.0)), 3.0, c(Slot::Accent));
    p.rect_filled(Rect::from_min_size(card.min + egui::vec2(8.0, 21.0), egui::vec2(58.0, 4.0)), 2.0, c(Slot::Text));
    p.rect_filled(Rect::from_min_size(card.min + egui::vec2(8.0, 30.0), egui::vec2(42.0, 4.0)), 2.0, c(Slot::Muted));
    p.circle_filled(card.right_center() - egui::vec2(16.0, 0.0), 6.0, c(Slot::Accent2));
    p.text(Pos2::new(r.center().x, r.max.y - 14.0), Align2::CENTER_CENTER, name, FontId::proportional(12.0), c(Slot::Text));
    resp.on_hover_cursor(egui::CursorIcon::PointingHand)
}

/// Button of the control strip: coloured icon and word on a tint of its colour, filled while `active`.
pub fn color_button(ui: &mut egui::Ui, icon: &str, label: &str, tooltip: &str, color: Color32, active: bool) -> egui::Response {
    let g = ui.painter().layout_no_wrap(label.into(), strong(13.0), Color32::WHITE);
    let (r, resp) = ui.allocate_exact_size(egui::vec2(g.size().x + 35.0, 32.0), Sense::click());
    let down = resp.is_pointer_button_down_on();
    let (fill, col) = if active || down {
        (color, bg())
    } else {
        (mix(raised(), color, if resp.hovered() { 0.38 } else { 0.2 }), color)
    };
    let p = ui.painter_at(r);
    p.rect(r.shrink(1.0), BUTTON_RADIUS as f32, fill, Stroke::new(1.0_f32, mix(raised(), color, 0.7)), egui::StrokeKind::Inside);
    p.text(Pos2::new(r.min.x + 16.0, r.center().y), Align2::CENTER_CENTER, icon, FontId::proportional(17.0), col);
    let words = if active || down { bg() } else { text() };
    p.galley_with_override_text_color(Pos2::new(r.min.x + 27.0, r.center().y - g.size().y / 2.0), g, words);
    resp.on_hover_text(tooltip).on_hover_cursor(egui::CursorIcon::PointingHand)
}

/// Legend entry: coloured square and label.
pub fn legend_chip(ui: &mut egui::Ui, color: Color32, label: &str) {
    let (r, _) = ui.allocate_exact_size(egui::vec2(11.0, 11.0), Sense::hover());
    ui.painter().rect_filled(r, 2.0, color);
    ui.label(egui::RichText::new(label).size(12.5));
}

/// Height of an instrument block.
pub const INSTRUMENT_H: f32 = 84.0;

/// Instrument block: icon and label, large value, unit and an optional level bar (0..1).
#[allow(clippy::too_many_arguments)]
pub fn instrument(ui: &mut egui::Ui, icon: &str, label: &str, value: &str, unit: &str, level: Option<f32>, width: f32) {
    let (r, _) = ui.allocate_exact_size(egui::vec2(width, INSTRUMENT_H), Sense::hover());
    let p = ui.painter_at(r);
    let x = r.center().x;
    let g = p.layout_no_wrap(label.into(), FontId::proportional(12.0), muted());
    let w = g.size().x + 20.0;
    p.text(Pos2::new(x - w / 2.0 + 7.0, r.min.y + 11.0), Align2::CENTER_CENTER, icon, FontId::proportional(15.0), soft());
    p.galley(Pos2::new(x - w / 2.0 + 20.0, r.min.y + 11.0 - g.size().y / 2.0), g, muted());
    p.text(Pos2::new(x, r.min.y + 38.0), Align2::CENTER_CENTER, value, strong(26.0), text());
    p.text(Pos2::new(x, r.min.y + 61.0), Align2::CENTER_CENTER, unit, FontId::proportional(12.0), muted());
    if let Some(l) = level {
        level_bar(&p, Rect::from_center_size(Pos2::new(x, r.min.y + 76.0), egui::vec2(width * 0.72, 5.0)), l);
    }
}

/// Thin level bar (0..1), accent then warning and red near the top.
fn level_bar(p: &egui::Painter, r: Rect, level: f32) {
    p.rect_filled(r, 2.0, raised());
    let mut f = r;
    f.set_width(r.width() * level.clamp(0.0, 1.0));
    let col = if level > 0.9 {
        bad()
    } else if level > 0.75 {
        warn()
    } else {
        accent()
    };
    p.rect_filled(f, 2.0, col);
}

/// Section title: accent bar, bold text, thin rule below.
pub fn section(ui: &mut egui::Ui, title: &str) {
    ui.horizontal(|ui| {
        let (r, _) = ui.allocate_exact_size(egui::vec2(3.0, 18.0), Sense::hover());
        ui.painter().rect_filled(r, 1.0, accent());
        ui.label(egui::RichText::new(title).strong().size(15.0));
    });
    let w = ui.available_width();
    let (r, _) = ui.allocate_exact_size(egui::vec2(w, 1.0), Sense::hover());
    ui.painter().rect_filled(r, 0.0, line());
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
    p.circle_filled(c, r * 1.06, bg());
    p.circle_stroke(c, r * 1.06, Stroke::new(1.5_f32, line()));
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
    arc(min, max, raised(), 6.0);
    if let Some(rz) = red {
        arc(rz, max, bad().gamma_multiply(0.85), 6.0);
    }
    arc(min, value.clamp(min, max), accent(), 6.0);
    // Ticks every tenth of the range, labels every fifth of it.
    for i in 0..=10 {
        let v = min + (max - min) * i as f64 / 10.0;
        let a = ang(v);
        let major = i % 2 == 0;
        p.line_segment(
            [pt(a, r * if major { 0.70 } else { 0.76 }), pt(a, r * 0.82)],
            Stroke::new(if major { 2.0 } else { 1.0_f32 }, muted()),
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
                muted(),
            );
        }
    }
    let a = ang(value);
    p.line_segment(
        [pt(a + PI, r * 0.12), pt(a, r * 0.86)],
        Stroke::new(2.5_f32, Color32::from_rgb(255, 120, 60)),
    );
    p.circle_filled(c, r * 0.07, soft());
    // Readout in the open bottom quarter of the arc, caption below the face.
    p.text(
        c + egui::vec2(0.0, r * 0.74),
        Align2::CENTER_CENTER,
        readout,
        FontId::proportional(size * 0.095),
        text(),
    );
    p.text(
        Pos2::new(c.x, rect.max.y - size * 0.04),
        Align2::CENTER_CENTER,
        label,
        FontId::proportional((size * 0.06).max(10.5)),
        muted(),
    );
}

