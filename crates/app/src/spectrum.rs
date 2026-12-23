//! Spectrum and spectrogram of the output sound (architecture §9). Owner: bench/plots agent.

use eframe::egui;

/// Spectrum analyser fed with the 48 kHz mix.
#[derive(Default)]
pub struct Spectrum {}

impl Spectrum {
    /// New analyser.
    pub fn new() -> Self {
        Spectrum {}
    }

    /// Feeds output samples (Pa, 48 kHz).
    pub fn push(&mut self, samples: &[f32]) {
        let _ = samples;
    }

    /// Draws the spectrum (dB SPL vs Hz, Hann window) and the spectrogram.
    pub fn ui(&mut self, ui: &mut egui::Ui) {
        ui.label("spectrum (to be drawn)");
    }
}
