//! Spectrum and spectrogram of the output sound (architecture §9). Owner: bench/plots agent.

use sim_core::t;
use std::sync::Arc;

use eframe::egui::{self, Color32, ColorImage, TextureHandle, TextureOptions};
use egui_plot::{Legend, Line, Plot, PlotPoints};
use realfft::{RealFftPlanner, RealToComplex, num_complex::Complex};

use crate::plots::{BLUE, ORANGE, log_grid, log_label};

/// FFT size (points).
pub const FFT_SIZE: usize = 8192;
/// Sample rate of the analysed signal, Hz.
pub const SAMPLE_RATE: f32 = 48_000.0;
/// Samples between two FFTs (about 50 ms).
const HOP: usize = 2400;
/// Reference pressure, Pa.
const P_REF: f32 = 20e-6;
/// Spectrogram width in columns (200 columns of 50 ms = 10 s) and height in rows.
const COLS: usize = 200;
const ROWS: usize = 200;
const F_MIN: f32 = 20.0;
const F_MAX: f32 = 20_000.0;
/// Spectrogram colour range, dB SPL.
const DB_LO: f32 = 10.0;
const DB_HI: f32 = 100.0;

/// Spectrum analyser fed with the 48 kHz mix.
pub struct Spectrum {
    fft: Arc<dyn RealToComplex<f32>>,
    window: Vec<f32>,
    /// Coherent gain of the window: sum of the coefficients.
    window_sum: f32,
    ring: Vec<f32>,
    pos: usize,
    filled: usize,
    since: usize,
    time: Vec<f32>,
    spec: Vec<Complex<f32>>,
    scratch: Vec<Complex<f32>>,
    /// Latest spectrum, dB SPL per bin.
    db: Vec<f32>,
    /// Peak-hold spectrum, dB SPL per bin.
    peak: Vec<f32>,
    /// Show and update the peak-hold curve.
    pub peak_hold: bool,
    line: Vec<[f64; 2]>,
    peak_line: Vec<[f64; 2]>,
    first_bin: usize,
    last_bin: usize,
    row_bins: Vec<(usize, usize)>,
    lut: Vec<Color32>,
    img: Vec<Color32>,
    head: usize,
    pending: Vec<(usize, Vec<Color32>)>,
    texture: Option<TextureHandle>,
}

impl Default for Spectrum {
    fn default() -> Self {
        Self::new()
    }
}

fn colormap(t: f32) -> Color32 {
    const STOPS: [(f32, [f32; 3]); 6] = [
        (0.0, [0.0, 0.0, 0.0]),
        (0.2, [20.0, 20.0, 110.0]),
        (0.45, [140.0, 30.0, 140.0]),
        (0.7, [235.0, 80.0, 40.0]),
        (0.88, [250.0, 200.0, 50.0]),
        (1.0, [255.0, 255.0, 220.0]),
    ];
    let t = t.clamp(0.0, 1.0);
    for w in STOPS.windows(2) {
        let (a, b) = (w[0], w[1]);
        if t <= b.0 {
            let u = (t - a.0) / (b.0 - a.0);
            let c = |i: usize| (a.1[i] + (b.1[i] - a.1[i]) * u) as u8;
            return Color32::from_rgb(c(0), c(1), c(2));
        }
    }
    Color32::WHITE
}

impl Spectrum {
    /// New analyser.
    pub fn new() -> Self {
        let fft = RealFftPlanner::<f32>::new().plan_fft_forward(FFT_SIZE);
        let window: Vec<f32> = (0..FFT_SIZE)
            .map(|i| 0.5 - 0.5 * (2.0 * std::f32::consts::PI * i as f32 / FFT_SIZE as f32).cos())
            .collect();
        let window_sum = window.iter().sum();
        let nbins = FFT_SIZE / 2 + 1;
        let bin_hz = SAMPLE_RATE / FFT_SIZE as f32;
        let first_bin = (F_MIN / bin_hz).ceil() as usize;
        let last_bin = ((F_MAX / bin_hz).floor() as usize).min(nbins - 1);
        // Row 0 is the top row (highest frequency); frequencies are log-spaced.
        let row_bins = (0..ROWS)
            .map(|r| {
                let f = |k: f32| F_MIN * (F_MAX / F_MIN).powf(k / ROWS as f32);
                let k = (ROWS - 1 - r) as f32;
                let (lo, hi) = (f(k) / bin_hz, f(k + 1.0) / bin_hz);
                let a = (lo.round() as usize).clamp(1, nbins - 1);
                let b = (hi.round() as usize).clamp(a + 1, nbins);
                (a, b)
            })
            .collect();
        let lut = (0..256).map(|i| colormap(i as f32 / 255.0)).collect();
        Spectrum {
            scratch: fft.make_scratch_vec(),
            spec: fft.make_output_vec(),
            fft,
            window,
            window_sum,
            ring: vec![0.0; FFT_SIZE],
            pos: 0,
            filled: 0,
            since: 0,
            time: vec![0.0; FFT_SIZE],
            db: vec![-20.0; nbins],
            peak: vec![-20.0; nbins],
            peak_hold: false,
            line: Vec::with_capacity(last_bin - first_bin + 1),
            peak_line: Vec::with_capacity(last_bin - first_bin + 1),
            first_bin,
            last_bin,
            row_bins,
            lut,
            img: vec![Color32::BLACK; COLS * ROWS],
            head: 0,
            pending: Vec::new(),
            texture: None,
        }
    }

    /// Feeds output samples (Pa, 48 kHz).
    pub fn push(&mut self, samples: &[f32]) {
        for &x in samples {
            self.ring[self.pos] = x;
            self.pos = (self.pos + 1) % FFT_SIZE;
        }
        self.filled = (self.filled + samples.len()).min(FFT_SIZE);
        self.since += samples.len();
        if self.since >= HOP && self.filled >= FFT_SIZE {
            self.since = 0;
            self.analyse();
        }
    }

    /// Width of an FFT bin, Hz.
    pub fn bin_hz() -> f32 {
        SAMPLE_RATE / FFT_SIZE as f32
    }

    /// Latest spectrum, dB SPL (re 20 µPa) of the RMS amplitude of each bin.
    #[allow(dead_code)] // used by tests and kept for UI extensions
    pub fn levels_db(&self) -> &[f32] {
        &self.db
    }

    /// Peak-hold spectrum, dB SPL.
    #[allow(dead_code)] // used by tests and kept for UI extensions
    pub fn peak_db(&self) -> &[f32] {
        &self.peak
    }

    /// Clears the peak hold.
    pub fn reset_peak(&mut self) {
        self.peak.fill(-20.0);
    }

    fn analyse(&mut self) {
        // Oldest sample is at `pos`.
        let (a, b) = self.ring.split_at(self.pos);
        for (i, (&x, &w)) in b.iter().chain(a.iter()).zip(&self.window).enumerate() {
            self.time[i] = x * w;
        }
        if self.fft.process_with_scratch(&mut self.time, &mut self.spec, &mut self.scratch).is_err() {
            return;
        }
        // A sine of amplitude A gives |X| = A * sum(w) / 2 at its bin; RMS = A / sqrt(2).
        let k = 2.0 / self.window_sum / std::f32::consts::SQRT_2 / P_REF;
        for (d, c) in self.db.iter_mut().zip(&self.spec) {
            *d = 20.0 * (c.norm() * k).max(1e-9).log10();
        }
        for (p, &d) in self.peak.iter_mut().zip(&self.db) {
            *p = p.max(d);
        }
        let bin_hz = Self::bin_hz() as f64;
        self.line.clear();
        self.peak_line.clear();
        for i in self.first_bin..=self.last_bin {
            let x = (i as f64 * bin_hz).log10();
            self.line.push([x, self.db[i] as f64]);
            self.peak_line.push([x, self.peak[i] as f64]);
        }
        // New spectrogram column.
        let col = self.head;
        let mut pixels = Vec::with_capacity(ROWS);
        for (r, &(a, b)) in self.row_bins.iter().enumerate() {
            let v = self.db[a..b].iter().fold(f32::MIN, |m, &x| m.max(x));
            let t = ((v - DB_LO) / (DB_HI - DB_LO) * 255.0).clamp(0.0, 255.0) as usize;
            let c = self.lut[t];
            self.img[r * COLS + col] = c;
            pixels.push(c);
        }
        self.head = (self.head + 1) % COLS;
        if self.texture.is_some() {
            self.pending.push((col, pixels));
        }
    }

    /// Draws the spectrum (dB SPL vs Hz, Hann window) and the spectrogram.
    pub fn ui(&mut self, ui: &mut egui::Ui) {
        ui.horizontal(|ui| {
            ui.checkbox(&mut self.peak_hold, t!("maintien des crêtes", "peak hold"));
            if ui.button(t!("effacer les crêtes", "reset peak")).clicked() {
                self.reset_peak();
            }
        });
        let avail = ui.available_height().max(260.0);
        let (lo, hi) = ((F_MIN as f64).log10(), (F_MAX as f64).log10());
        Plot::new("spectrum_plot")
            .y_axis_min_width(42.0)
            .height(avail * 0.55)
            .x_axis_label("Hz")
            .y_axis_label("dB SPL")
            .include_x(lo)
            .include_x(hi)
            .include_y(0.0)
            .include_y(100.0)
            .x_grid_spacer(log_grid)
            .x_axis_formatter(log_label)
            .legend(Legend::default())
            .show(ui, |pui| {
                pui.line(Line::new(t!("spectre", "spectrum"), PlotPoints::from(self.line.clone())).color(BLUE).width(1.2_f32));
                if self.peak_hold {
                    pui.line(Line::new(t!("crête", "peak"), PlotPoints::from(self.peak_line.clone())).color(ORANGE).width(1.0_f32));
                }
            });
        self.spectrogram(ui, avail * 0.4);
        ui.ctx().request_repaint_after(std::time::Duration::from_millis(50));
    }

    fn spectrogram(&mut self, ui: &mut egui::Ui, height: f32) {
        let ctx = ui.ctx().clone();
        let tex = self.texture.get_or_insert_with(|| {
            let image = ColorImage::new([COLS, ROWS], self.img.clone());
            self.pending.clear();
            ctx.load_texture("spectrogram", image, TextureOptions::LINEAR)
        });
        for (col, pixels) in self.pending.drain(..) {
            tex.set_partial([col, 0], ColorImage::new([1, ROWS], pixels), TextureOptions::LINEAR);
        }
        let (rect, _) = ui.allocate_exact_size(egui::vec2(ui.available_width(), height.max(80.0)), egui::Sense::hover());
        let painter = ui.painter_at(rect);
        // Oldest column is at `head`: draw head..COLS then 0..head.
        let split = (COLS - self.head) as f32 / COLS as f32;
        let xm = rect.left() + rect.width() * split;
        let white = Color32::WHITE;
        let h = self.head as f32 / COLS as f32;
        if self.head < COLS {
            let r1 = egui::Rect::from_min_max(rect.min, egui::pos2(xm, rect.bottom()));
            painter.image(tex.id(), r1, egui::Rect::from_min_max(egui::pos2(h, 0.0), egui::pos2(1.0, 1.0)), white);
        }
        if self.head > 0 {
            let r2 = egui::Rect::from_min_max(egui::pos2(xm, rect.top()), rect.max);
            painter.image(tex.id(), r2, egui::Rect::from_min_max(egui::pos2(0.0, 0.0), egui::pos2(h, 1.0)), white);
        }
        let font = egui::FontId::proportional(10.0);
        for (f, label) in [(20.0, "20"), (100.0, "100"), (1000.0, "1k"), (10000.0, "10k")] {
            let t = (f / F_MIN).log10() / (F_MAX / F_MIN).log10();
            let y = rect.bottom() - rect.height() * t;
            painter.text(egui::pos2(rect.left() + 2.0, y), egui::Align2::LEFT_BOTTOM, label, font.clone(), Color32::WHITE);
        }
        painter.text(rect.right_top() + egui::vec2(-4.0, 2.0), egui::Align2::RIGHT_TOP, t!("10 dernières secondes, Hz (log)", "last 10 s, Hz (log)"), font, Color32::WHITE);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pure_tone_level_and_frequency() {
        let mut s = Spectrum::new();
        // Bin-centred tone so the Hann scalloping loss is nil; amplitude 1 Pa -> 0.7071 Pa RMS.
        let k = 300usize;
        let f = k as f32 * Spectrum::bin_hz();
        let n = 48_000;
        let tone: Vec<f32> = (0..n)
            .map(|i| (2.0 * std::f64::consts::PI * f as f64 * i as f64 / SAMPLE_RATE as f64).sin() as f32)
            .collect();
        for chunk in tone.chunks(777) {
            s.push(chunk);
        }
        let db = s.levels_db();
        let (imax, vmax) = db.iter().enumerate().fold((0, f32::MIN), |m, (i, &v)| if v > m.1 { (i, v) } else { m });
        assert_eq!(imax, k);
        let expected = 20.0 * (std::f32::consts::FRAC_1_SQRT_2 / P_REF).log10();
        assert!((vmax - expected).abs() < 0.5, "level {vmax} dB, expected {expected} dB");
        // An off-bin tone peaks within one bin of its frequency.
        let f2 = 1234.5f32;
        let mut s = Spectrum::new();
        let t2: Vec<f32> = (0..n)
            .map(|i| (2.0 * std::f64::consts::PI * f2 as f64 * i as f64 / SAMPLE_RATE as f64).sin() as f32)
            .collect();
        s.push(&t2);
        let imax = s.levels_db().iter().enumerate().fold((0, f32::MIN), |m, (i, &v)| if v > m.1 { (i, v) } else { m }).0;
        assert!((imax as f32 * Spectrum::bin_hz() - f2).abs() < Spectrum::bin_hz());
    }
}
