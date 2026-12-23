//! Streaming sample-rate conversion by an arbitrary ratio, for internal physics rates that are not
//! 24, 48, 96 or 192 kHz (those use the exact half-band stages of [`crate::decimate`]).
//!
//! Band-limited interpolation (J.O. Smith and P. Gossett, "A flexible sampling-rate conversion method",
//! Proc. IEEE ICASSP 1984; J.O. Smith, "Digital Audio Resampling Home Page", CCRMA, 2002): each output
//! sample at the (fractional) input time `t` is
//!
//! `y(t) = sum_k x[k] h(t - k)`, `h(tau) = 2 f sinc(2 f tau) w(tau / H)`,
//!
//! with `f = f_c / f_in` the cutoff in cycles per input sample, `f_c = 0.45 min(f_in, f_out)` (below both
//! Nyquist frequencies, so the conversion neither aliases when it decimates nor images when it
//! interpolates), `H = Z / (2 f)` input samples (`Z` zero crossings of the sinc on each side) and `w` a
//! Kaiser window. `sum_k h(t - k) = 1` to within the window ripple, so the DC gain is one in both
//! directions.
//!
//! Window: Kaiser (1974), `beta = 0.1102 (A - 8.7)` for `A = 90 dB`. Transition width of the windowed
//! sinc `(A - 7.95) f_c / (14.36 Z)` (Kaiser's length formula rewritten for a kernel of `Z / f_c` seconds):
//! with `Z = 24` it spans `0.24 f_c`, so the stop band starts at `0.45 + 0.054 = 0.504 min(f_in, f_out)`,
//! at the Nyquist frequency, and the pass band is flat to about `0.40 min(f_in, f_out)` (19 kHz at 48 kHz).
//!
//! The kernel is tabulated at construction on `TABLE_STEPS` points per input sample and read with linear
//! interpolation (Smith 2002, "implementation"): the interpolation error of a smooth kernel sampled
//! 512 times per zero crossing interval is below 1e-6, under the window's sidelobes.
//!
//! Latency: `H` input samples ([`Resampler::latency_s`]). No allocation after construction.

use crate::decimate::bessel_i0;

/// Sinc zero crossings on each side of the kernel.
pub const ZERO_CROSSINGS: f64 = 24.0;
/// Cutoff as a fraction of `min(f_in, f_out)`.
pub const CUTOFF_FRACTION: f64 = 0.45;
/// Design stop-band attenuation, dB.
pub const ATTENUATION_DB: f64 = 90.0;
/// Kernel table points per input sample.
const TABLE_STEPS: f64 = 512.0;

/// Multichannel streaming resampler from `f_in` to `f_out`.
#[derive(Debug, Clone)]
pub struct Resampler {
    channels: usize,
    /// Input samples per output sample.
    step: f64,
    /// Half length of the kernel, input samples.
    half: f64,
    table: Vec<f64>,
    /// Input history, `channels` rings of `cap` samples.
    ring: Vec<f64>,
    mask: usize,
    /// Input samples pushed so far.
    n_in: u64,
    /// Next output time, input samples (integer and fractional parts kept apart: no drift).
    t_int: i64,
    t_frac: f64,
    weights: Vec<f64>,
    frame: Vec<f64>,
}

impl Resampler {
    /// Creates a resampler for `channels` channels from `f_in` to `f_out` (Hz, both positive).
    pub fn new(channels: usize, f_in: f64, f_out: f64) -> Self {
        let f = CUTOFF_FRACTION * f_in.min(f_out) / f_in;
        let half = ZERO_CROSSINGS / (2.0 * f);
        let beta = 0.1102 * (ATTENUATION_DB - 8.7);
        let i0b = bessel_i0(beta);
        let n = (half * TABLE_STEPS).ceil() as usize + 2;
        let table = (0..n)
            .map(|i| {
                let tau = i as f64 / TABLE_STEPS;
                let u = tau / half;
                if u >= 1.0 {
                    return 0.0;
                }
                let x = 2.0 * f * tau;
                let sinc = if x.abs() < 1e-12 { 1.0 } else { (std::f64::consts::PI * x).sin() / (std::f64::consts::PI * x) };
                2.0 * f * sinc * bessel_i0(beta * (1.0 - u * u).sqrt()) / i0b
            })
            .collect();
        let cap = (2.0 * half + 4.0).ceil() as usize;
        let cap = cap.next_power_of_two();
        let max_taps = (2.0 * half).ceil() as usize + 2;
        Self {
            channels,
            step: f_in / f_out,
            half,
            table,
            ring: vec![0.0; channels * cap],
            mask: cap - 1,
            n_in: 0,
            t_int: 0,
            t_frac: 0.0,
            weights: vec![0.0; max_taps],
            frame: vec![0.0; channels],
        }
    }

    /// Latency of the streaming conversion, s (at the input rate `f_in`).
    pub fn latency_s(&self, f_in: f64) -> f64 {
        self.half / f_in
    }

    /// Largest number of output frames one input frame can produce.
    pub fn max_outputs_per_input(&self) -> usize {
        (1.0 / self.step).ceil() as usize + 1
    }

    fn kernel(&self, tau: f64) -> f64 {
        let pos = tau.abs() * TABLE_STEPS;
        let i = pos as usize;
        if i + 1 >= self.table.len() {
            return 0.0;
        }
        let fr = pos - i as f64;
        self.table[i] + (self.table[i + 1] - self.table[i]) * fr
    }

    /// Pushes one input frame (`channels` values) and calls `emit` with each output frame it completes.
    pub fn push(&mut self, x: &[f64], mut emit: impl FnMut(&[f64])) {
        let cap = self.mask + 1;
        let slot = (self.n_in as usize) & self.mask;
        for c in 0..self.channels {
            self.ring[c * cap + slot] = x.get(c).copied().unwrap_or(0.0);
        }
        let newest = self.n_in as i64;
        self.n_in += 1;
        loop {
            let t = self.t_int as f64 + self.t_frac;
            // All the taps of this output are in: t + H <= newest.
            if t + self.half > newest as f64 {
                break;
            }
            let k_lo = (t - self.half).ceil() as i64;
            let k_hi = (t + self.half).floor() as i64;
            let nk = (k_hi - k_lo + 1) as usize;
            for j in 0..nk {
                self.weights[j] = self.kernel(t - (k_lo + j as i64) as f64);
            }
            for (c, o) in self.frame.iter_mut().enumerate() {
                let base = c * cap;
                let mut acc = 0.0;
                for (j, w) in self.weights[..nk].iter().enumerate() {
                    let k = k_lo + j as i64;
                    // Samples before the first input are zero (the ring starts zeroed and is only
                    // reached at negative k before it has wrapped once).
                    if k >= 0 {
                        acc += w * self.ring[base + (k as usize & self.mask)];
                    }
                }
                *o = acc;
            }
            emit(&self.frame);
            self.t_frac += self.step;
            let whole = self.t_frac.floor();
            self.t_int += whole as i64;
            self.t_frac -= whole;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn run(f_in: f64, f_out: f64, tone: f64, seconds: f64) -> Vec<f64> {
        let mut r = Resampler::new(1, f_in, f_out);
        let mut y = Vec::new();
        let n = (seconds * f_in) as usize;
        for k in 0..n {
            let x = (std::f64::consts::TAU * tone * k as f64 / f_in).sin();
            r.push(&[x], |o| y.push(o[0]));
        }
        y
    }

    /// Amplitude of the component at `f` (single-bin DFT over the tail).
    fn amp(y: &[f64], f: f64, fs: f64) -> f64 {
        let (mut re, mut im) = (0.0, 0.0);
        for (n, v) in y.iter().enumerate() {
            let ph = std::f64::consts::TAU * f * n as f64 / fs;
            re += v * ph.cos();
            im += v * ph.sin();
        }
        2.0 * (re * re + im * im).sqrt() / y.len() as f64
    }

    #[test]
    fn output_count_follows_the_ratio() {
        for f_in in [16_000.0, 30_000.0, 72_000.0, 150_000.0] {
            let y = run(f_in, 48_000.0, 0.0, 1.0);
            let r = Resampler::new(1, f_in, 48_000.0);
            let expect = 48_000.0 - r.latency_s(f_in) * 48_000.0;
            assert!((y.len() as f64 - expect).abs() <= 2.0, "{f_in}: {} vs {expect}", y.len());
        }
    }

    #[test]
    fn pass_band_tone_keeps_its_amplitude() {
        for (f_in, tone) in [(16_000.0, 1000.0), (30_000.0, 5000.0), (72_000.0, 15_000.0), (150_000.0, 1000.0)] {
            let y = run(f_in, 48_000.0, tone, 0.5);
            let tail = &y[y.len() / 2..];
            let a = amp(tail, tone, 48_000.0);
            assert!((a - 1.0).abs() < 2e-3, "{f_in} Hz, {tone} Hz: {a}");
        }
    }

    #[test]
    fn no_aliasing_when_decimating() {
        // 30 kHz at 72 kHz cannot be represented at 48 kHz; without filtering it would fold to 18 kHz.
        let y = run(72_000.0, 48_000.0, 30_000.0, 0.5);
        let tail = &y[y.len() / 2..];
        let a = amp(tail, 18_000.0, 48_000.0);
        assert!(a < 10f64.powf(-70.0 / 20.0), "alias {a}");
    }

    #[test]
    fn no_images_when_interpolating() {
        // A 5 kHz tone at 16 kHz has its first image at 11 kHz in the 48 kHz output.
        let y = run(16_000.0, 48_000.0, 5000.0, 0.5);
        let tail = &y[y.len() / 2..];
        let a = amp(tail, 11_000.0, 48_000.0);
        assert!(a < 10f64.powf(-70.0 / 20.0), "image {a}");
    }
}
