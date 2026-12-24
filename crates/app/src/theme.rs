//! Visual theme (architecture §25.1): colours chosen by the user, rounded cards with an icon title,
//! Inter typeface (SIL Open Font License, `assets/fonts/Inter-LICENSE.txt`) and Phosphor line icons
//! (MIT licence, crate `egui-phosphor`). The digits of the bundled Inter files all have the same width
//! (`tools/tabular_digits.py`), so that live numbers do not move their neighbours.

use sim_core::t;
use std::sync::atomic::{AtomicU32, Ordering};

use eframe::egui::{self, Color32, CornerRadius, FontData, FontDefinitions, FontFamily, FontId, Stroke, TextStyle};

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

/// Colours of the interface, chosen on the Paramètres page. The data colours (temperature, pressure
/// and composition scales) are not part of it: they carry values.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(usize)]
pub enum Slot {
    /// Window background.
    Bg,
    /// Card background.
    Card,
    /// Raised elements (buttons, inputs) on a card.
    Raised,
    /// Thin separators and card borders.
    Line,
    /// Accent (selection, active elements, power curve).
    Accent,
    /// Second plot colour (torque).
    Accent2,
    /// Main text.
    Text,
    /// Secondary text (labels, units).
    Muted,
    /// Positive state (running), third plot colour.
    Good,
    /// Warning (rebuild pending, knock).
    Warn,
    /// Error.
    Bad,
    /// Blueprint background.
    SheetBg,
    /// Blueprint line work.
    SheetInk,
    /// Blueprint highlight.
    SheetHot,
}

/// Number of colours.
pub const N_SLOTS: usize = 14;

impl Slot {
    /// Every colour, in the order of the Couleurs page.
    pub const ALL: [Slot; N_SLOTS] = [
        Slot::Bg, Slot::Card, Slot::Raised, Slot::Line, Slot::Accent, Slot::Accent2, Slot::Text, Slot::Muted, Slot::Good, Slot::Warn, Slot::Bad, Slot::SheetBg, Slot::SheetInk, Slot::SheetHot,
    ];

    /// Label on the Couleurs page.
    pub fn label(self) -> &'static str {
        match self {
            Slot::Bg => t!("Fond de la fenêtre", "Window background"),
            Slot::Card => t!("Cartes", "Cards"),
            Slot::Raised => t!("Boutons et champs", "Buttons and fields"),
            Slot::Line => t!("Bordures et filets", "Borders and rules"),
            Slot::Accent => t!("Accent (sélection, puissance)", "Accent (selection, power)"),
            Slot::Accent2 => t!("Seconde courbe (couple)", "Second curve (torque)"),
            Slot::Text => t!("Texte", "Text"),
            Slot::Muted => t!("Texte secondaire", "Secondary text"),
            Slot::Good => t!("Marche, troisième courbe", "Running, third curve"),
            Slot::Warn => t!("Avertissement", "Warning"),
            Slot::Bad => t!("Erreur, zone rouge", "Error, red zone"),
            Slot::SheetBg => t!("Planche : fond", "Sheet: background"),
            Slot::SheetInk => t!("Planche : tracé", "Sheet: lines"),
            Slot::SheetHot => t!("Planche : mise en évidence", "Sheet: highlight"),
        }
    }
}

/// A set of interface colours (sRGB), indexed by [`Slot`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct Colors(pub [[u8; 3]; N_SLOTS]);

impl Default for Colors {
    fn default() -> Self {
        THEMES[0].1
    }
}

/// Ready-made colour sets.
pub const THEMES: [([&str; 2], Colors); 5] = [
    (["Bleu nuit", "Midnight blue"], Colors([[10, 15, 26], [17, 24, 39], [27, 37, 58], [38, 50, 74], [56, 150, 255], [255, 92, 92], [226, 232, 242], [140, 154, 178], [70, 210, 120], [255, 190, 70], [255, 95, 95], [9, 30, 62], [150, 208, 255], [255, 196, 82]])),
    (["Graphite", "Graphite"], Colors([[18, 18, 20], [28, 28, 31], [42, 42, 47], [58, 58, 64], [92, 168, 255], [255, 110, 90], [232, 232, 235], [156, 156, 164], [95, 205, 125], [250, 190, 80], [255, 95, 95], [24, 28, 34], [196, 206, 220], [255, 196, 82]])),
    (["Atelier", "Workshop"], Colors([[20, 16, 13], [31, 25, 21], [48, 39, 32], [68, 55, 45], [255, 150, 50], [90, 190, 235], [242, 234, 224], [176, 160, 143], [140, 200, 95], [255, 205, 80], [255, 95, 80], [36, 26, 18], [245, 205, 160], [120, 215, 255]])),
    (["Vert banc d'essai", "Test-bench green"], Colors([[8, 17, 14], [14, 27, 23], [23, 42, 36], [34, 60, 52], [45, 212, 160], [255, 130, 90], [224, 240, 234], [134, 164, 153], [130, 215, 90], [250, 200, 80], [255, 100, 95], [6, 38, 32], [150, 235, 210], [255, 206, 90]])),
    (["Clair", "Light"], Colors([[222, 227, 234], [246, 248, 251], [224, 230, 239], [196, 205, 218], [20, 105, 215], [205, 50, 50], [24, 32, 46], [88, 101, 122], [22, 140, 70], [180, 105, 0], [200, 40, 40], [235, 242, 252], [28, 74, 140], [200, 85, 0]])),
];

/// Current colours, read by the accessors below (0x00RRGGBB; set by [`set_colors`]).
static CURRENT: [AtomicU32; N_SLOTS] = [const { AtomicU32::new(0) }; N_SLOTS];

/// Current colour of a slot.
pub fn color(s: Slot) -> Color32 {
    let v = CURRENT[s as usize].load(Ordering::Relaxed);
    if v == 0 {
        // Not set yet (tests that draw without a context setup): default set.
        let c = THEMES[0].1.0[s as usize];
        return Color32::from_rgb(c[0], c[1], c[2]);
    }
    Color32::from_rgb((v >> 16) as u8, (v >> 8) as u8, v as u8)
}

macro_rules! accessors {
    ($($(#[$doc:meta])* $name:ident => $slot:ident;)*) => {
        $($(#[$doc])* pub fn $name() -> Color32 { color(Slot::$slot) })*
    };
}

accessors! {
    /// Window background.
    bg => Bg;
    /// Card background.
    card => Card;
    /// Raised elements.
    raised => Raised;
    /// Separators and borders.
    line => Line;
    /// Accent.
    accent => Accent;
    /// Second plot colour.
    accent2 => Accent2;
    /// Main text.
    text => Text;
    /// Secondary text.
    muted => Muted;
    /// Positive state.
    good => Good;
    /// Warning.
    warn => Warn;
    /// Error.
    bad => Bad;
}

/// Linear mix of two colours in sRGB (`t` = 0: `a`, 1: `b`).
pub fn mix(a: Color32, b: Color32, t: f32) -> Color32 {
    let f = |x: u8, y: u8| (x as f32 + (y as f32 - x as f32) * t).round() as u8;
    Color32::from_rgb(f(a.r(), b.r()), f(a.g(), b.g()), f(a.b(), b.b()))
}

/// Text of labels: between the main and the secondary text.
pub fn soft() -> Color32 {
    mix(text(), muted(), 0.35)
}

/// Raised element under the pointer.
pub fn hovered() -> Color32 {
    mix(raised(), text(), 0.12)
}

/// Corner radius of the cards.
pub const CARD_RADIUS: u8 = 10;
/// Corner radius of buttons and fields.
pub const BUTTON_RADIUS: u8 = 7;

/// Installs the fonts and the colours in the context (once, at start).
pub fn apply(ctx: &egui::Context, colors: &Colors) {
    fonts(ctx);
    set_colors(ctx, colors);
}

/// Changes the interface colours.
pub fn set_colors(ctx: &egui::Context, colors: &Colors) {
    for (slot, c) in CURRENT.iter().zip(colors.0) {
        // Bit 24 marks the slot as set (black stays distinct from "not set").
        slot.store(1 << 24 | (c[0] as u32) << 16 | (c[1] as u32) << 8 | c[2] as u32, Ordering::Relaxed);
    }
    let mut style = (*ctx.global_style()).clone();
    let light = bg().intensity() > 0.5;
    let mut v = if light { egui::Visuals::light() } else { egui::Visuals::dark() };
    v.panel_fill = bg();
    v.window_fill = card();
    v.extreme_bg_color = if light { mix(card(), Color32::WHITE, 0.6) } else { mix(bg(), Color32::BLACK, 0.22) };
    v.faint_bg_color = raised();
    v.override_text_color = Some(text());
    v.selection.bg_fill = accent().gamma_multiply(if light { 0.3 } else { 0.55 });
    v.selection.stroke = Stroke::new(1.0_f32, accent());
    v.hyperlink_color = accent();
    v.window_corner_radius = CornerRadius::same(CARD_RADIUS);
    v.menu_corner_radius = CornerRadius::same(CARD_RADIUS);
    v.window_stroke = Stroke::new(1.0_f32, line());
    for w in [&mut v.widgets.noninteractive, &mut v.widgets.inactive, &mut v.widgets.hovered, &mut v.widgets.active, &mut v.widgets.open] {
        w.corner_radius = CornerRadius::same(BUTTON_RADIUS);
    }
    v.widgets.noninteractive.bg_fill = card();
    v.widgets.noninteractive.bg_stroke = Stroke::new(1.0_f32, line());
    v.widgets.noninteractive.fg_stroke = Stroke::new(1.0_f32, text());
    v.widgets.inactive.bg_fill = raised();
    v.widgets.inactive.weak_bg_fill = raised();
    v.widgets.inactive.bg_stroke = Stroke::new(1.0_f32, mix(raised(), text(), 0.16));
    v.widgets.inactive.fg_stroke = Stroke::new(1.0_f32, text());
    v.widgets.hovered.bg_fill = hovered();
    v.widgets.hovered.weak_bg_fill = hovered();
    v.widgets.hovered.bg_stroke = Stroke::new(1.0_f32, accent().gamma_multiply(0.7));
    v.widgets.active.bg_fill = accent().gamma_multiply(0.8);
    v.widgets.active.weak_bg_fill = accent().gamma_multiply(0.8);
    v.widgets.open.bg_fill = raised();
    v.widgets.open.weak_bg_fill = raised();
    style.visuals = v;
    style.spacing.item_spacing = egui::vec2(8.0, 6.0);
    style.spacing.button_padding = egui::vec2(10.0, 5.0);
    style.spacing.interact_size.y = 24.0;
    style.text_styles = [
        (TextStyle::Heading, FontId::new(17.0, FontFamily::Proportional)),
        (TextStyle::Body, FontId::new(13.5, FontFamily::Proportional)),
        (TextStyle::Monospace, FontId::new(13.0, FontFamily::Monospace)),
        (TextStyle::Button, FontId::new(13.5, FontFamily::Proportional)),
        (TextStyle::Small, FontId::new(11.5, FontFamily::Proportional)),
    ]
    .into();
    ctx.set_global_style(style);
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn digits_and_figure_space_have_one_width() {
        let ctx = egui::Context::default();
        fonts(&ctx);
        let _ = ctx.run_ui(egui::RawInput::default(), |_| {});
        let _ = ctx.run_ui(egui::RawInput::default(), |ui| {
            let ctx = ui.ctx();
            for font in [FontId::proportional(13.5), strong(26.0)] {
                let w = |s: &str| ctx.fonts_mut(|f| f.layout_no_wrap(s.into(), font.clone(), Color32::WHITE).size().x);
                let w0 = w("0000");
                for s in ["1111", "7777", "4444", "\u{2007}\u{2007}\u{2007}1"] {
                    assert!((w(s) - w0).abs() < 0.6, "{s:?}: {} vs {w0}", w(s));
                }
            }
        });
    }
}
