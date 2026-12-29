//! Visual theme (architecture §25.1), the single place for colours and typefaces: the art direction of the web
//! site (black, warm white, hairline rules, pill buttons, a rare orange), Figtree as on the site (SIL Open Font
//! License, `assets/fonts/Figtree-LICENSE.txt`, built by `tools/figtree.py`), Inter behind it for the glyphs it
//! lacks (Greek), and Phosphor line icons (MIT licence, crate `egui-phosphor`). The digits of the bundled files all
//! have the same width, so that live numbers do not move their neighbours. The colours of values and of drawn
//! parts are in [`data`].

use sim_core::{t, tl};
use std::sync::atomic::{AtomicU32, Ordering};

use eframe::egui::{self, Color32, CornerRadius, FontData, FontDefinitions, FontFamily, FontId, Shadow, Stroke, TextFormat, TextStyle, text::LayoutJob};

pub mod data;

/// Names of the font families beside the regular one.
const LIGHT: &str = "light";
const MEDIUM: &str = "medium";
const SEMIBOLD: &str = "semibold";

/// Text size of small notes, pt.
pub const SMALL: f32 = 11.5;
/// Text size of the interface, pt.
pub const BODY: f32 = 13.5;
/// Text size of headings, pt.
pub const HEADING: f32 = 17.0;

/// Side margin of the window and of its cards: everything starts on one column, as on the web site.
pub const MARGIN: f32 = 16.0;

/// Regular font of the given size.
pub fn font(size: f32) -> FontId {
    FontId::new(size, FontFamily::Proportional)
}

/// Light font of the given size (large figures).
pub fn light(size: f32) -> FontId {
    FontId::new(size, FontFamily::Name(LIGHT.into()))
}

/// Medium font of the given size (wordmark, spaced capitals).
pub fn medium(size: f32) -> FontId {
    FontId::new(size, FontFamily::Name(MEDIUM.into()))
}

/// Semi-bold font of the given size (titles).
pub fn strong(size: f32) -> FontId {
    FontId::new(size, FontFamily::Name(SEMIBOLD.into()))
}

/// Fixed-width font of the given size (blueprint sheets, colour codes).
pub fn mono(size: f32) -> FontId {
    FontId::new(size, FontFamily::Monospace)
}

/// Widely spaced capitals, as the small titles of the web site.
pub fn kicker(text: &str, size: f32, color: Color32) -> LayoutJob {
    let format = TextFormat { font_id: medium(size), color, extra_letter_spacing: 0.24 * size, ..Default::default() };
    LayoutJob::single_section(text.to_uppercase(), format)
}

/// Installs Figtree, Inter behind it and the Phosphor icons, then egui's own fonts for the remaining symbols.
fn fonts(ctx: &egui::Context) {
    let mut f = FontDefinitions::default();
    macro_rules! add {
        ($name:literal, $file:literal) => {
            f.font_data.insert($name.into(), FontData::from_static(include_bytes!(concat!("../../assets/fonts/", $file))).into());
        };
    }
    add!("figtree-light", "Figtree-Light.ttf");
    add!("figtree", "Figtree-Regular.ttf");
    add!("figtree-medium", "Figtree-Medium.ttf");
    add!("figtree-semibold", "Figtree-SemiBold.ttf");
    add!("inter", "Inter-Regular.ttf");
    add!("inter-semibold", "Inter-SemiBold.ttf");
    f.font_data.insert("phosphor".into(), egui_phosphor::Variant::Regular.font_data().into());
    let defaults = f.families.get(&FontFamily::Proportional).cloned().unwrap_or_default();
    // The bundled Inter files have their Private Use Area removed (fontTools subset, U+E000–F8FF), where
    // Inter keeps alternates that would hide the Phosphor icons.
    let chain = |first: &str, second: &str| {
        let mut c = vec![first.to_string(), "phosphor".to_string(), second.to_string()];
        c.extend(defaults.iter().cloned());
        c
    };
    f.families.insert(FontFamily::Proportional, chain("figtree", "inter"));
    f.families.insert(FontFamily::Name(LIGHT.into()), chain("figtree-light", "inter"));
    f.families.insert(FontFamily::Name(MEDIUM.into()), chain("figtree-medium", "inter"));
    f.families.insert(FontFamily::Name(SEMIBOLD.into()), chain("figtree-semibold", "inter-semibold"));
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
            Slot::Bg => t!("Window background"),
            Slot::Card => t!("Cards"),
            Slot::Raised => t!("Buttons and fields"),
            Slot::Line => t!("Borders and rules"),
            Slot::Accent => t!("Accent (selection, power)"),
            Slot::Accent2 => t!("Second curve (torque)"),
            Slot::Text => t!("Text"),
            Slot::Muted => t!("Secondary text"),
            Slot::Good => t!("Running, third curve"),
            Slot::Warn => t!("Warning"),
            Slot::Bad => t!("Error, red zone"),
            Slot::SheetBg => t!("Sheet: background"),
            Slot::SheetInk => t!("Sheet: lines"),
            Slot::SheetHot => t!("Sheet: highlight"),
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

/// Ready-made colour sets; the first one, the colours of the web site, is the default.
pub const THEMES: [([&str; sim_core::lang::Lang::COUNT], Colors); 6] = [
    (tl!("PistonForge"), Colors([[0, 0, 0], [18, 17, 16], [36, 34, 32], [52, 50, 47], [255, 138, 61], [63, 140, 255], [245, 243, 240], [141, 138, 134], [92, 190, 122], [255, 207, 46], [255, 74, 34], [11, 11, 12], [189, 185, 180], [255, 138, 61]])),
    (tl!("Midnight blue"), Colors([[10, 15, 26], [17, 24, 39], [27, 37, 58], [38, 50, 74], [56, 150, 255], [255, 92, 92], [226, 232, 242], [140, 154, 178], [70, 210, 120], [255, 190, 70], [255, 95, 95], [9, 30, 62], [150, 208, 255], [255, 196, 82]])),
    (tl!("Graphite"), Colors([[18, 18, 20], [28, 28, 31], [42, 42, 47], [58, 58, 64], [92, 168, 255], [255, 110, 90], [232, 232, 235], [156, 156, 164], [95, 205, 125], [250, 190, 80], [255, 95, 95], [24, 28, 34], [196, 206, 220], [255, 196, 82]])),
    (tl!("Workshop"), Colors([[20, 16, 13], [31, 25, 21], [48, 39, 32], [68, 55, 45], [255, 150, 50], [90, 190, 235], [242, 234, 224], [176, 160, 143], [140, 200, 95], [255, 205, 80], [255, 95, 80], [36, 26, 18], [245, 205, 160], [120, 215, 255]])),
    (tl!("Test-bench green"), Colors([[8, 17, 14], [14, 27, 23], [23, 42, 36], [34, 60, 52], [45, 212, 160], [255, 130, 90], [224, 240, 234], [134, 164, 153], [130, 215, 90], [250, 200, 80], [255, 100, 95], [6, 38, 32], [150, 235, 210], [255, 206, 90]])),
    (tl!("Bright"), Colors([[222, 227, 234], [246, 248, 251], [224, 230, 239], [196, 205, 218], [20, 105, 215], [205, 50, 50], [24, 32, 46], [88, 101, 122], [22, 140, 70], [180, 105, 0], [200, 40, 40], [235, 242, 252], [28, 74, 140], [200, 85, 0]])),
];

/// Default colours of the first art direction, black cards on a black page: replaced by the present ones in the
/// preferences that still hold them.
pub const FORMER_DEFAULT: Colors = Colors([[0, 0, 0], [0, 0, 0], [22, 21, 20], [29, 28, 27], [255, 138, 61], [63, 140, 255], [245, 243, 240], [141, 138, 134], [92, 190, 122], [255, 207, 46], [255, 74, 34], [11, 11, 12], [189, 185, 180], [255, 138, 61]]);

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

/// Border of buttons and fields: stronger than the rules.
pub fn edge() -> Color32 {
    mix(bg(), text(), 0.23)
}

/// Fill of dialogs and menus, above the page.
pub fn popup() -> Color32 {
    mix(bg(), text(), 0.045)
}

/// Corner radius of blocks (menus, swatches).
pub const CARD_RADIUS: u8 = 10;
/// Corner radius of dialogs.
pub const BOX_RADIUS: u8 = 18;
/// Corner radius of buttons and fields: a pill (the radius is limited to half the height).
pub const BUTTON_RADIUS: u8 = u8::MAX;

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
    let light_theme = bg().intensity() > 0.5;
    let mut v = if light_theme { egui::Visuals::light() } else { egui::Visuals::dark() };
    v.panel_fill = bg();
    v.window_fill = popup();
    v.extreme_bg_color = popup();
    v.faint_bg_color = raised();
    v.weak_text_color = Some(muted());
    // Chosen elements are light on black (dark on white with the light colours), never tinted. egui also takes the
    // selection stroke as the colour of the text on that fill.
    v.selection.bg_fill = text();
    v.selection.stroke = Stroke::new(1.0_f32, bg());
    v.hyperlink_color = accent();
    v.warn_fg_color = warn();
    v.error_fg_color = bad();
    v.window_corner_radius = CornerRadius::same(BOX_RADIUS);
    v.menu_corner_radius = CornerRadius::same(CARD_RADIUS);
    v.window_stroke = Stroke::new(1.0_f32, mix(bg(), text(), 0.17));
    v.window_shadow = Shadow::NONE;
    v.popup_shadow = Shadow::NONE;
    // Buttons are outlines: `weak_bg_fill` is their fill, `bg_fill` that of boxes, handles and scroll bars.
    let widget = |w: &mut egui::style::WidgetVisuals, fill: Color32, mark: Color32, border: Color32, ink: Color32| {
        w.corner_radius = CornerRadius::same(BUTTON_RADIUS);
        w.weak_bg_fill = fill;
        w.bg_fill = mark;
        w.bg_stroke = Stroke::new(1.0_f32, border);
        w.fg_stroke = Stroke::new(1.0_f32, ink);
        w.expansion = 0.0;
    };
    widget(&mut v.widgets.noninteractive, card(), card(), line(), text());
    widget(&mut v.widgets.inactive, Color32::TRANSPARENT, edge(), edge(), text());
    widget(&mut v.widgets.hovered, Color32::TRANSPARENT, edge(), muted(), text());
    // Only while pressed. egui also takes this ink for its "strong" text: it stays that of the text.
    widget(&mut v.widgets.active, edge(), edge(), text(), text());
    widget(&mut v.widgets.open, raised(), edge(), muted(), text());
    style.visuals = v;
    style.spacing.item_spacing = egui::vec2(8.0, 6.0);
    style.spacing.button_padding = egui::vec2(10.0, 4.0);
    style.spacing.interact_size.y = 24.0;
    style.spacing.slider_rail_height = 2.0;
    // A thin upright handle, as the marker of the cycle on the web site.
    style.visuals.handle_shape = egui::style::HandleShape::Rect { aspect_ratio: 0.2 };
    style.text_styles = [
        (TextStyle::Heading, strong(HEADING)),
        (TextStyle::Body, font(BODY)),
        (TextStyle::Monospace, mono(13.0)),
        (TextStyle::Button, font(BODY)),
        (TextStyle::Small, font(SMALL)),
    ]
    .into();
    ctx.set_global_style(style);
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Colours and typefaces are written in this folder only: a literal anywhere else would not follow the theme.
    #[test]
    fn no_colour_or_font_outside_the_theme() {
        fn sources(dir: &std::path::Path, found: &mut Vec<String>) {
            for e in std::fs::read_dir(dir).unwrap() {
                let path = e.unwrap().path();
                if path.is_dir() {
                    if !path.ends_with("theme") {
                        sources(&path, found);
                    }
                    continue;
                }
                let text = std::fs::read_to_string(&path).unwrap();
                // The expected values of a test are not colours of the interface.
                let code = text.split("mod tests {").next().unwrap_or(&text);
                for (n, line) in code.lines().enumerate() {
                    if written_colour_or_font(line) {
                        found.push(format!("{}:{}: {}", path.display(), n + 1, line.trim()));
                    }
                }
            }
        }
        let mut found = Vec::new();
        sources(&std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("src"), &mut found);
        assert!(found.is_empty(), "move these into theme/:\n{}", found.join("\n"));
    }

    /// A font built in place, a named colour, or a colour built from numbers.
    fn written_colour_or_font(line: &str) -> bool {
        if line.contains("FontId::") || line.contains("FontFamily::") {
            return true;
        }
        line.split("Color32::").skip(1).any(|rest| {
            let name: String = rest.chars().take_while(|c| c.is_alphanumeric() || *c == '_').collect();
            if name.starts_with("from_") {
                rest[name.len()..].strip_prefix('(').is_some_and(|a| a.starts_with(|c: char| c.is_ascii_digit()))
            } else {
                !["TRANSPARENT", "PLACEHOLDER"].contains(&name.as_str()) && name.chars().all(|c| c.is_ascii_uppercase() || c == '_') && !name.is_empty()
            }
        })
    }

    #[test]
    fn digits_and_figure_space_have_one_width() {
        let ctx = egui::Context::default();
        fonts(&ctx);
        let _ = crate::tests::run_ui(&ctx, egui::RawInput::default(), |_| {});
        let _ = crate::tests::run_ui(&ctx, egui::RawInput::default(), |ui| {
            let ctx = ui.ctx();
            for font in [font(13.5), light(26.0), medium(13.0), strong(26.0)] {
                let w = |s: &str| ctx.fonts_mut(|f| f.layout_no_wrap(s.into(), font.clone(), Color32::WHITE).size().x);
                let w0 = w("0000");
                for s in ["1111", "7777", "4444", "\u{2007}\u{2007}\u{2007}1"] {
                    assert!((w(s) - w0).abs() < 0.6, "{s:?}: {} vs {w0}", w(s));
                }
            }
        });
    }
}
