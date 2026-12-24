//! Visual theme (architecture §25.1): dark navy background, blue accent, rounded cards.

use eframe::egui::{self, Color32, CornerRadius, FontFamily, FontId, Stroke, TextStyle};

/// Window background.
pub const BG: Color32 = Color32::from_rgb(10, 15, 26);
/// Card background.
pub const CARD: Color32 = Color32::from_rgb(17, 24, 39);
/// Raised elements (buttons, inputs) on a card.
pub const RAISED: Color32 = Color32::from_rgb(27, 37, 58);
/// Thin separators and card borders.
pub const LINE: Color32 = Color32::from_rgb(38, 50, 74);
/// Accent (selection, card title bar, active elements).
pub const ACCENT: Color32 = Color32::from_rgb(56, 150, 255);
/// Main text.
pub const TEXT: Color32 = Color32::from_rgb(226, 232, 242);
/// Secondary text (labels, units).
pub const MUTED: Color32 = Color32::from_rgb(140, 154, 178);
/// Warning (rebuild pending, knock).
pub const WARN: Color32 = Color32::from_rgb(255, 190, 70);
/// Error.
pub const BAD: Color32 = Color32::from_rgb(255, 95, 95);
/// Positive state (running).
pub const GOOD: Color32 = Color32::from_rgb(70, 210, 120);
/// Second plot colour (torque, curves).
pub const ACCENT2: Color32 = Color32::from_rgb(255, 92, 92);

/// Applies the theme to the context.
pub fn apply(ctx: &egui::Context) {
    let mut style = (*ctx.style()).clone();
    let mut v = egui::Visuals::dark();
    v.panel_fill = BG;
    v.window_fill = CARD;
    v.extreme_bg_color = Color32::from_rgb(8, 12, 20);
    v.faint_bg_color = RAISED;
    v.override_text_color = Some(TEXT);
    v.selection.bg_fill = ACCENT.gamma_multiply(0.55);
    v.selection.stroke = Stroke::new(1.0_f32, ACCENT);
    v.hyperlink_color = ACCENT;
    v.window_corner_radius = CornerRadius::same(8);
    v.window_stroke = Stroke::new(1.0_f32, LINE);
    for w in [
        &mut v.widgets.noninteractive,
        &mut v.widgets.inactive,
        &mut v.widgets.hovered,
        &mut v.widgets.active,
        &mut v.widgets.open,
    ] {
        w.corner_radius = CornerRadius::same(5);
    }
    v.widgets.noninteractive.bg_fill = CARD;
    v.widgets.noninteractive.bg_stroke = Stroke::new(1.0_f32, LINE);
    v.widgets.noninteractive.fg_stroke = Stroke::new(1.0_f32, TEXT);
    v.widgets.inactive.bg_fill = RAISED;
    v.widgets.inactive.weak_bg_fill = RAISED;
    v.widgets.inactive.fg_stroke = Stroke::new(1.0_f32, TEXT);
    v.widgets.hovered.bg_fill = Color32::from_rgb(38, 52, 80);
    v.widgets.hovered.weak_bg_fill = Color32::from_rgb(38, 52, 80);
    v.widgets.hovered.bg_stroke = Stroke::new(1.0_f32, ACCENT.gamma_multiply(0.7));
    v.widgets.active.bg_fill = ACCENT.gamma_multiply(0.8);
    v.widgets.active.weak_bg_fill = ACCENT.gamma_multiply(0.8);
    style.visuals = v;
    style.spacing.item_spacing = egui::vec2(8.0, 6.0);
    style.spacing.button_padding = egui::vec2(10.0, 5.0);
    style.spacing.interact_size.y = 24.0;
    style.text_styles = [
        (
            TextStyle::Heading,
            FontId::new(17.0, FontFamily::Proportional),
        ),
        (TextStyle::Body, FontId::new(14.0, FontFamily::Proportional)),
        (
            TextStyle::Monospace,
            FontId::new(13.0, FontFamily::Monospace),
        ),
        (
            TextStyle::Button,
            FontId::new(14.0, FontFamily::Proportional),
        ),
        (
            TextStyle::Small,
            FontId::new(11.5, FontFamily::Proportional),
        ),
    ]
    .into();
    ctx.set_style(style);
}

/// Style of the dock area (tab bars) matching the theme.
pub fn dock_style(ctx: &egui::Context) -> egui_dock::Style {
    let mut s = egui_dock::Style::from_egui(ctx.style().as_ref());
    s.tab_bar.bg_fill = BG;
    s.tab_bar.hline_color = LINE;
    s.tab_bar.corner_radius = CornerRadius::same(6);
    s.tab.active.bg_fill = CARD;
    s.tab.active.text_color = TEXT;
    s.tab.inactive.bg_fill = BG;
    s.tab.inactive.text_color = MUTED;
    s.tab.focused.bg_fill = CARD;
    s.tab.focused.text_color = ACCENT;
    s.tab.hovered.bg_fill = RAISED;
    s.tab.tab_body.bg_fill = CARD;
    s.tab.tab_body.stroke = Stroke::new(1.0_f32, LINE);
    s.tab.tab_body.corner_radius = CornerRadius::same(6);
    s.separator.color_idle = BG;
    s.separator.color_hovered = ACCENT.gamma_multiply(0.6);
    s.separator.color_dragged = ACCENT;
    s.separator.width = 6.0;
    s.main_surface_border_stroke = Stroke::NONE;
    s
}
