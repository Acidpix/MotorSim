//! Reusable widgets of the interface (architecture §25.1), drawn as on the web site: section titles in spaced
//! capitals, pill buttons, large thin instrument values with a level line, analog dials.

use std::f32::consts::PI;

use eframe::egui::{self, Align2, Color32, Pos2, Rect, Sense, Stroke, StrokeKind, UiBuilder, Vec2};
use sim_core::t;

use crate::theme::{self, BODY, BUTTON_RADIUS, CARD_RADIUS, accent, bad, bg, edge, font, light, line, medium, mix, muted, soft, strong, text, warn};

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

/// Metric horsepower (PS, 735.49875 W) of a power in kilowatts.
pub fn horsepower(kw: f64) -> f64 {
    kw * 1000.0 / 735.49875
}

/// Power in kilowatts, then in metric horsepower: `61.3 kW (83.3 PS)`. `—` for a value not finite.
pub fn kw_and_ps(kw: f64, prec: usize) -> String {
    if !kw.is_finite() {
        return "—".into();
    }
    format!("{kw:.prec$} kW ({:.prec$} {})", horsepower(kw), t!("PS"))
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

/// The mark of the web site (its `logo.svg`, rendered white on transparent).
static LOGO: &[u8] = include_bytes!("../assets/logo/logo.png");

/// Width of the mark for a height of 1.
const LOGO_ASPECT: f32 = 240.0 / 147.0;

/// Draws the mark of `height` points in `color`, its left centre at `at`. Returns its width. The picture is
/// reduced to the pixels it covers: scaled by the graphics card from a large one, its thin strokes break up.
pub fn logo(p: &egui::Painter, at: Pos2, height: f32, color: Color32) -> f32 {
    let width = height * LOGO_ASPECT;
    let ctx = p.ctx();
    let pixels = [width, height].map(|v| (v * ctx.pixels_per_point()).round().max(1.0) as u32);
    let id = egui::Id::unique(("logo", pixels));
    let texture = ctx.data(|d| d.get_temp::<egui::TextureHandle>(id)).or_else(|| {
        let large = image::load_from_memory_with_format(LOGO, image::ImageFormat::Png).ok()?.into_rgba8();
        let small = image::imageops::resize(&large, pixels[0], pixels[1], image::imageops::FilterType::Lanczos3);
        let image = egui::ColorImage::from_rgba_unmultiplied(pixels.map(|v| v as usize), small.as_raw());
        let texture = ctx.load_texture("logo", image, egui::TextureOptions::LINEAR);
        ctx.data_mut(|d| d.insert_temp(id, texture.clone()));
        Some(texture)
    });
    if let Some(t) = texture {
        let rect = Rect::from_min_size(Pos2::new(at.x, at.y - height / 2.0), egui::vec2(width, height));
        p.image(t.id(), rect, Rect::from_min_max(Pos2::ZERO, Pos2::new(1.0, 1.0)), color);
    }
    width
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
        p.text(Pos2::new(x + 9.0, r.center().y), Align2::CENTER_CENTER, i, font(16.0), muted());
        x += 28.0;
    }
    let split = r.min.x + (w * share).max(x - r.min.x + 60.0).min(w - 40.0);
    p.with_clip_rect(Rect::from_min_max(r.min, Pos2::new(split - 6.0, r.max.y))).text(
        Pos2::new(x, r.center().y),
        Align2::LEFT_CENTER,
        key,
        font(BODY),
        soft(),
    );
    p.line_segment([Pos2::new(r.min.x, r.max.y - 0.5), Pos2::new(r.max.x, r.max.y - 0.5)], Stroke::new(1.0_f32, line()));
    (Rect::from_min_max(Pos2::new(split, r.min.y), r.max), resp)
}

/// Table row: optional icon, key, value and an optional right-aligned note (e.g. "@ 6200 tr/min").
pub fn row(ui: &mut egui::Ui, icon: Option<&str>, key: &str, value: &str, note: Option<&str>) -> egui::Response {
    let (v, resp) = row_frame(ui, icon, key, 0.5);
    let p = ui.painter_at(v);
    p.text(Pos2::new(v.min.x, v.center().y), Align2::LEFT_CENTER, value, font(BODY), text());
    if let Some(n) = note {
        p.text(Pos2::new(v.max.x - 4.0, v.center().y), Align2::RIGHT_CENTER, n, font(12.5), muted());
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


/// Fill, border and content colour of a pill button: chosen, it is filled light as on the web site.
fn pill_look(selected: bool, hovered: bool, border: Color32) -> (Color32, Stroke, Color32) {
    if selected {
        (text(), Stroke::NONE, bg())
    } else if hovered {
        (Color32::TRANSPARENT, Stroke::new(1.0_f32, muted()), text())
    } else {
        (Color32::TRANSPARENT, Stroke::new(1.0_f32, border), soft())
    }
}

/// Round icon button, without a border until pointed at; `selected` fills it.
pub fn icon_button(ui: &mut egui::Ui, icon: &str, tooltip: &str, selected: bool) -> egui::Response {
    let (r, resp) = ui.allocate_exact_size(egui::vec2(38.0, 32.0), Sense::click());
    let p = ui.painter_at(r);
    let (fill, stroke, col) = pill_look(selected, resp.hovered(), Color32::TRANSPARENT);
    p.rect(Rect::from_center_size(r.center(), Vec2::splat(30.0)), BUTTON_RADIUS as f32, fill, stroke, StrokeKind::Inside);
    // Plain text labels ("3D", "2D") in the bold face, icons in the icon font size.
    let font = if icon.is_ascii() { strong(14.0) } else { font(18.0) };
    p.text(r.center(), Align2::CENTER_CENTER, icon, font, col);
    resp.on_hover_text(tooltip).on_hover_cursor(egui::CursorIcon::PointingHand)
}

/// Pill with a word.
pub fn text_button(ui: &mut egui::Ui, label: &str, tooltip: &str, selected: bool) -> egui::Response {
    let g = ui.painter().layout_no_wrap(label.into(), medium(13.0), Color32::PLACEHOLDER);
    let (r, resp) = ui.allocate_exact_size(egui::vec2(g.size().x + 28.0, 30.0), Sense::click());
    let (fill, stroke, col) = pill_look(selected, resp.hovered(), edge());
    let p = ui.painter_at(r);
    p.rect(r.shrink(1.0), BUTTON_RADIUS as f32, fill, stroke, StrokeKind::Inside);
    p.galley(r.center() - g.size() / 2.0, g, col);
    let resp = if tooltip.is_empty() { resp } else { resp.on_hover_text(tooltip) };
    resp.on_hover_cursor(egui::CursorIcon::PointingHand)
}

/// Entry of a vertical side menu, as that of the documentation of the web site: a line at the left, light beside
/// the chosen page.
pub fn menu_entry(ui: &mut egui::Ui, label: &str, selected: bool) -> egui::Response {
    let (r, resp) = ui.allocate_exact_size(egui::vec2(ui.available_width(), 36.0), Sense::click());
    let p = ui.painter_at(r);
    // Reaches into the space between two entries: the lines join.
    ui.painter().line_segment(
        [Pos2::new(r.min.x + 0.5, r.min.y), Pos2::new(r.min.x + 0.5, r.max.y + ui.spacing().item_spacing.y)],
        Stroke::new(1.0_f32, if selected { text() } else { line() }),
    );
    let col = if selected || resp.hovered() { text() } else { muted() };
    p.text(Pos2::new(r.min.x + 14.0, r.center().y), Align2::LEFT_CENTER, label, font(14.0), col);
    resp.on_hover_cursor(egui::CursorIcon::PointingHand)
}

/// Preview of a colour set: a small card with its accent, its text and its name.
pub fn theme_swatch(ui: &mut egui::Ui, name: &str, set: &crate::theme::Colors, selected: bool) -> egui::Response {
    use crate::theme::Slot;
    let c = |s: Slot| {
        theme::data::rgb(set.0[s as usize])
    };
    let (r, resp) = ui.allocate_exact_size(egui::vec2(132.0, 78.0), Sense::click());
    let p = ui.painter_at(r);
    let border = if selected || resp.hovered() { text() } else { edge() };
    p.rect(r, CARD_RADIUS as f32, c(Slot::Bg), Stroke::new(1.0_f32, border), StrokeKind::Inside);
    let card = Rect::from_min_max(r.min + egui::vec2(9.0, 9.0), r.max - egui::vec2(9.0, 27.0));
    p.rect(card, 6.0, c(Slot::Card), Stroke::new(1.0_f32, c(Slot::Line)), egui::StrokeKind::Inside);
    p.rect_filled(Rect::from_min_size(card.min + egui::vec2(8.0, 9.0), egui::vec2(34.0, 6.0)), 3.0, c(Slot::Accent));
    p.rect_filled(Rect::from_min_size(card.min + egui::vec2(8.0, 21.0), egui::vec2(58.0, 4.0)), 2.0, c(Slot::Text));
    p.rect_filled(Rect::from_min_size(card.min + egui::vec2(8.0, 30.0), egui::vec2(42.0, 4.0)), 2.0, c(Slot::Muted));
    p.circle_filled(card.right_center() - egui::vec2(16.0, 0.0), 6.0, c(Slot::Accent2));
    p.text(Pos2::new(r.center().x, r.max.y - 14.0), Align2::CENTER_CENTER, name, font(12.0), c(Slot::Text));
    resp.on_hover_cursor(egui::CursorIcon::PointingHand)
}

/// Sign of a round button, drawn as on the player of the web site.
#[derive(Clone, Copy)]
pub enum Sign {
    Play,
    Pause,
}

/// Round button with a hairline border, filled light while `active`.
pub fn round_button(ui: &mut egui::Ui, sign: Sign, name: &str, tooltip: &str, active: bool) -> egui::Response {
    let (r, resp) = ui.allocate_exact_size(Vec2::splat(36.0), Sense::click());
    let (fill, stroke, col) = pill_look(active || resp.is_pointer_button_down_on(), resp.hovered(), edge());
    let col = if col == soft() { text() } else { col };
    let p = ui.painter_at(r);
    let c = r.center();
    p.circle(c, 17.5, fill, stroke);
    match sign {
        Sign::Play => {
            let at = |x: f32, y: f32| c + egui::vec2(x, y);
            p.add(egui::Shape::convex_polygon(vec![at(-3.5, -6.0), at(6.5, 0.0), at(-3.5, 6.0)], col, Stroke::NONE));
        }
        Sign::Pause => {
            for x in [-3.5, 3.5] {
                p.rect_filled(Rect::from_center_size(c + egui::vec2(x, 0.0), egui::vec2(3.0, 11.0)), 0.0, col);
            }
        }
    }
    resp.on_hover_text(format!("{name}\n\n{tooltip}")).on_hover_cursor(egui::CursorIcon::PointingHand)
}

/// A value without a box, over a hairline: a number to type or drag, not to be taken for a button.
pub fn underlined(ui: &mut egui::Ui, add: impl FnOnce(&mut egui::Ui) -> egui::Response) -> egui::Response {
    let resp = ui
        .scope(|ui| {
            let w = &mut ui.visuals_mut().widgets;
            w.inactive.bg_stroke = Stroke::NONE;
            w.inactive.corner_radius = 0.into();
            w.hovered.corner_radius = 0.into();
            add(ui)
        })
        .inner;
    ui.painter().line_segment([resp.rect.left_bottom(), resp.rect.right_bottom()], Stroke::new(1.0_f32, edge()));
    resp
}

/// Buttons joined in one outlined pill.
pub fn segment(ui: &mut egui::Ui, add: impl FnOnce(&mut egui::Ui)) {
    egui::Frame::new().stroke(Stroke::new(1.0_f32, edge())).corner_radius(BUTTON_RADIUS).inner_margin(egui::Margin::symmetric(4, 2)).show(ui, |ui| {
        ui.spacing_mut().item_spacing.x = 0.0;
        ui.spacing_mut().button_padding.x = 9.0;
        ui.visuals_mut().widgets.inactive.bg_stroke = Stroke::NONE;
        add(ui);
    });
}

/// Legend entry: coloured dot and label.
pub fn legend_chip(ui: &mut egui::Ui, color: Color32, label: &str) {
    let (r, _) = ui.allocate_exact_size(egui::vec2(8.0, 11.0), Sense::hover());
    ui.painter().circle_filled(r.center(), 3.5, color);
    ui.label(egui::RichText::new(label).size(12.5));
}

/// Height of an instrument block.
pub const INSTRUMENT_H: f32 = 84.0;

/// Instrument block: label, large value, unit and an optional level bar (0..1).
#[allow(clippy::too_many_arguments)]
pub fn instrument(ui: &mut egui::Ui, label: &str, value: &str, unit: &str, level: Option<f32>, width: f32) {
    let (r, _) = ui.allocate_exact_size(egui::vec2(width, INSTRUMENT_H), Sense::hover());
    let p = ui.painter_at(r);
    let x = r.center().x;
    p.text(Pos2::new(x, r.min.y + 11.0), Align2::CENTER_CENTER, label, font(12.0), muted());
    // Centred: the padding of `fig`, on the left only, would push the digits to the right.
    let value = value.trim_start_matches('\u{2007}');
    p.text(Pos2::new(x, r.min.y + 38.0), Align2::CENTER_CENTER, value, light(29.0), text());
    p.text(Pos2::new(x, r.min.y + 61.0), Align2::CENTER_CENTER, unit, font(12.0), muted());
    if let Some(l) = level {
        level_bar(&p, Rect::from_center_size(Pos2::new(x, r.min.y + 76.0), egui::vec2(width * 0.72, 2.0)), l);
    }
}

/// Level line (0..1), accent then warning and red near the top.
fn level_bar(p: &egui::Painter, r: Rect, level: f32) {
    p.rect_filled(r, 1.0, edge());
    let mut f = r;
    f.set_width(r.width() * level.clamp(0.0, 1.0));
    let col = if level > 0.9 {
        bad()
    } else if level > 0.75 {
        warn()
    } else {
        accent()
    };
    p.rect_filled(f, 1.0, col);
}

/// Height of an entry of a panel or a menu of actions.
const ACTION_H: f32 = 32.0;

/// Entry of a panel of actions: a whole row with its icon, lit under the pointer. A removal turns to the colour of
/// faults there. Greyed, with its reason as tooltip, when `refusal` says why it cannot be done.
pub fn action(ui: &mut egui::Ui, icon: &str, label: &str, removes: bool, refusal: Option<&str>) -> egui::Response {
    let sense = if refusal.is_none() { Sense::click() } else { Sense::hover() };
    let w = ui.available_width();
    let g = ui.painter().layout(label.into(), font(BODY), Color32::PLACEHOLDER, (w - 46.0).max(40.0));
    let (r, resp) = ui.allocate_exact_size(egui::vec2(w, ACTION_H.max(g.size().y + 12.0)), sense);
    let lit = refusal.is_none() && resp.hovered();
    let ink = match (refusal.is_none(), lit && removes) {
        (false, _) => mix(bg(), muted(), 0.6),
        (true, true) => bad(),
        (true, false) => text(),
    };
    let p = ui.painter_at(r);
    if lit {
        p.rect_filled(r, 8.0, mix(bg(), ink, 0.1));
    }
    let faint = if refusal.is_none() && !lit { muted() } else { ink };
    p.text(Pos2::new(r.min.x + 18.0, r.center().y), Align2::CENTER_CENTER, icon, font(16.0), faint);
    p.galley(Pos2::new(r.min.x + 38.0, r.center().y - g.size().y / 2.0), g, ink);
    match refusal {
        Some(why) => resp.on_hover_text(why),
        None => resp.on_hover_cursor(egui::CursorIcon::PointingHand),
    }
}

/// Section title: spaced capitals in the accent colour, thin rule below.
pub fn section(ui: &mut egui::Ui, title: &str) {
    ui.add_space(4.0);
    ui.label(theme::kicker(title, 11.5, accent()));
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
    p.circle_stroke(c, r * 1.06, Stroke::new(1.0_f32, edge()));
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
    arc(min, max, edge(), 2.0);
    if let Some(rz) = red {
        arc(rz, max, bad(), 2.0);
    }
    arc(min, value.clamp(min, max), text(), 3.0);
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
                font((size * 0.065).max(9.5)),
                muted(),
            );
        }
    }
    let a = ang(value);
    p.line_segment(
        [pt(a + PI, r * 0.12), pt(a, r * 0.86)],
        Stroke::new(2.0_f32, accent()),
    );
    p.circle_filled(c, r * 0.07, soft());
    // Readout in the open bottom quarter of the arc, caption below the face.
    p.text(
        c + egui::vec2(0.0, r * 0.74),
        Align2::CENTER_CENTER,
        readout,
        font(size * 0.095),
        text(),
    );
    p.text(
        Pos2::new(c.x, rect.max.y - size * 0.04),
        Align2::CENTER_CENTER,
        label,
        font((size * 0.06).max(10.5)),
        muted(),
    );
}

