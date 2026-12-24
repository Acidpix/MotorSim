//! Visual theme (architecture §25.1): dark navy background, blue accent, cards with an icon title,
//! Inter typeface (SIL Open Font License, `assets/fonts/Inter-LICENSE.txt`) and Phosphor line icons
//! (MIT licence, crate `egui-phosphor`).

use eframe::egui::{self, Color32, CornerRadius, FontData, FontDefinitions, FontFamily, FontId, Margin, Stroke, TextStyle};

/// Name of the semi-bold font family (titles, large values).
const SEMIBOLD: &str = "semibold";

/// Semi-bold font of the given size.
pub fn strong(size: f32) -> FontId {
    FontId::new(size, FontFamily::Name(SEMIBOLD.into()))
}

/// Installs Inter (regular and semi-bold) with the Phosphor icons as fallback, then egui's own fonts
/// for the remaining symbols.
fn fonts(ctx: &egui::Context) {
    let mut f = FontDefinitions::default();
    f.font_data.insert("inter".into(), FontData::from_static(include_bytes!("../assets/fonts/Inter-Regular.ttf")).into());
    f.font_data.insert("inter-semibold".into(), FontData::from_static(include_bytes!("../assets/fonts/Inter-SemiBold.ttf")).into());
    f.font_data.insert("phosphor".into(), egui_phosphor::Variant::Regular.font_data().into());
    let defaults = f.families.get(&FontFamily::Proportional).cloned().unwrap_or_default();
    // Inter first. The bundled Inter files have their Private Use Area removed (fontTools subset,
    // U+E000–F8FF), where Inter keeps alternates that would hide the Phosphor icons.
    let mut prop = vec!["inter".to_string(), "phosphor".to_string()];
    prop.extend(defaults.iter().cloned());
    let mut semi = vec!["inter-semibold".to_string(), "phosphor".to_string()];
    semi.extend(defaults);
    f.families.insert(FontFamily::Proportional, prop);
    f.families.insert(FontFamily::Name(SEMIBOLD.into()), semi);
    if let Some(m) = f.families.get_mut(&FontFamily::Monospace) {
        m.push("phosphor".into());
    }
    ctx.set_fonts(f);
}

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
    fonts(ctx);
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
        (TextStyle::Body, FontId::new(13.5, FontFamily::Proportional)),
        (
            TextStyle::Monospace,
            FontId::new(13.0, FontFamily::Monospace),
        ),
        (
            TextStyle::Button,
            FontId::new(13.5, FontFamily::Proportional),
        ),
        (
            TextStyle::Small,
            FontId::new(11.5, FontFamily::Proportional),
        ),
    ]
    .into();
    ctx.set_style(style);
}

/// Style of the dock area: each leaf looks like a card whose tab bar is the card title row.
pub fn dock_style(ctx: &egui::Context) -> egui_dock::Style {
    let mut s = egui_dock::Style::from_egui(ctx.style().as_ref());
    s.tab_bar.bg_fill = CARD;
    s.tab_bar.height = 34.0;
    s.tab_bar.hline_color = LINE;
    s.tab_bar.corner_radius = CornerRadius { nw: 6, ne: 6, sw: 0, se: 0 };
    s.tab_bar.fill_tab_bar = false;
    for (t, text) in [
        (&mut s.tab.active, TEXT),
        (&mut s.tab.focused, TEXT),
        (&mut s.tab.active_with_kb_focus, TEXT),
        (&mut s.tab.focused_with_kb_focus, TEXT),
        (&mut s.tab.inactive, MUTED),
        (&mut s.tab.inactive_with_kb_focus, MUTED),
        (&mut s.tab.hovered, TEXT),
    ] {
        t.bg_fill = CARD;
        t.outline_color = Color32::TRANSPARENT;
        t.text_color = text;
        t.corner_radius = CornerRadius::ZERO;
    }
    s.tab.hovered.bg_fill = RAISED;
    s.tab.hline_below_active_tab_name = true;
    s.tab.tab_body.bg_fill = CARD;
    s.tab.tab_body.stroke = Stroke::new(1.0_f32, LINE);
    s.tab.tab_body.corner_radius = CornerRadius { nw: 0, ne: 0, sw: 6, se: 6 };
    s.tab.tab_body.inner_margin = Margin::symmetric(10, 8);
    s.buttons.add_tab_color = MUTED;
    s.buttons.add_tab_active_color = ACCENT;
    s.buttons.add_tab_bg_fill = RAISED;
    s.buttons.add_tab_border_color = Color32::TRANSPARENT;
    s.separator.color_idle = BG;
    s.separator.color_hovered = ACCENT.gamma_multiply(0.6);
    s.separator.color_dragged = ACCENT;
    s.separator.width = 8.0;
    s.main_surface_border_stroke = Stroke::NONE;
    s
}
