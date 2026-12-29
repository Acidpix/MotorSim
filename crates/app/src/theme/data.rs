//! Colours that carry values or draw parts: they do not change with the colours of the interface.

use eframe::egui::Color32;

/// Colour of a stored sRGB triplet.
pub const fn rgb(c: [u8; 3]) -> Color32 {
    Color32::from_rgb(c[0], c[1], c[2])
}
