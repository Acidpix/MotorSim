//! Streaming decimation from N x 48 kHz to 48 kHz, N in {1, 2, 4}.
//!
//! Each factor-2 stage is a half-band FIR low-pass with its cutoff at a quarter of its input rate
//! (Nyquist/2), designed by the windowed-sinc method with a Kaiser window (Kaiser 1974, in Kaiser and
//! Schafer, "On the use of the I0-sinh window for spectrum analysis", IEEE TASSP 28, 1980, sec. II):
//!
//! - filter length from `N - 1 = (A - 7.95) / (2.285 dw)` with `dw = 2 pi (f_stop - f_pass) / f_in`;
//! - Kaiser shape `beta = 0.1102 (A - 8.7)` for `A > 50 dB` (Kaiser 1974, eq. 3-4);
//! - design attenuation `A = 100 dB` (the requirement is 90 dB; the margin absorbs the design formula's
//!   approximation). Ideal half-band taps are `sin(pi n / 2) / (pi n)`, so every even non-zero tap is
//!   exactly zero and only one tap in two is computed.
//! - the taps are normalised to unit DC gain. The coefficients are computed at construction; nothing is
//!   tabulated.
//!
//! Stage plan (`f_in` is the stage input rate):
//! - N = 2: one stage, 96 kHz -> 48 kHz, passband 20 kHz, stopband from 28 kHz.
//! - N = 4: stage A, 192 kHz -> 96 kHz, passband 28 kHz, stopband from 68 kHz; then stage B as above.
//!   Stage A has its stopband at 68 kHz (the mirror of 28 kHz about its cutoff 48 kHz) so that an input
//!   tone at 68 to 76 kHz, which would otherwise fold to 20 to 28 kHz at 96 kHz, is removed before stage B.
//!
//! The filter is causal: each output sample is emitted `half_length` input samples after its centre,
//! so [`Decimator::group_delay_s`] reports the latency of the streaming implementation.

use crate::AudioError;

/// Passband edge of the output band, Hz. Ripple is specified up to this frequency.
pub const PASSBAND_HZ: f64 = 20_000.0;

/// Design stopband attenuation, dB.
pub const DESIGN_ATTENUATION_DB: f64 = 100.0;

/// Description of one half-band stage, for verification of its coefficients.
#[derive(Debug, Clone)]
pub struct StageInfo {
    /// Input sample rate of the stage, Hz.
    pub input_rate_hz: f64,
    /// Half length of the filter: taps run from `-half_length` to `+half_length`.
    pub half_length: usize,
    /// Kaiser window parameter beta.
    pub kaiser_beta: f64,
    /// All `2 half_length + 1` taps, from `-half_length` to `+half_length`.
    pub taps: Vec<f64>,
}

#[derive(Debug, Clone)]
struct HalfBandStage {
    input_rate_hz: f64,
    half: usize,
    beta: f64,
    taps: Vec<f64>,
    ring: Vec<f64>,
    mask: usize,
    /// Number of input samples pushed so far.
    count: u64,
}

impl HalfBandStage {
    fn new(input_rate_hz: f64, pass_hz: f64, stop_hz: f64) -> Self {
        let (taps, half, beta) =
            design_half_band(input_rate_hz, pass_hz, stop_hz, DESIGN_ATTENUATION_DB);
        let cap = (2 * half + 1).next_power_of_two();
        Self {
            input_rate_hz,
            half,
            beta,
            taps,
            ring: vec![0.0; cap],
            mask: cap - 1,
            count: 0,
        }
    }

    /// Pushes one input sample; returns an output sample every second input (once the centre is complete).
    fn push(&mut self, x: f64) -> Option<f64> {
        let idx = self.count;
        self.ring[(idx as usize) & self.mask] = x;
        self.count += 1;
        let half = self.half as u64;
        if idx < half {
            return None;
        }
        let c = idx - half;
        if c % 2 != 0 {
            return None;
        }
        // y[c] = sum_k h[k] x[c - k], k in [-half, half]; the newest sample used is x[c + half] = x[idx].
        let mut acc = 0.0;
        for (i, &h) in self.taps.iter().enumerate() {
            let k = i as i64 - self.half as i64;
            let src = c as i64 - k;
            if src >= 0 {
                acc += h * self.ring[(src as usize) & self.mask];
            }
        }
        Some(acc)
    }

    fn group_delay_s(&self) -> f64 {
        self.half as f64 / self.input_rate_hz
    }
}

/// Modified Bessel function of the first kind, order 0, by its power series (Abramowitz and Stegun 9.6.12).
pub(crate) fn bessel_i0(x: f64) -> f64 {
    let half_sq = (x / 2.0) * (x / 2.0);
    let mut term = 1.0;
    let mut sum = 1.0;
    for k in 1..500 {
        term *= half_sq / ((k * k) as f64);
        sum += term;
        if term < sum * 1e-18 {
            break;
        }
    }
    sum
}

/// Designs a half-band low-pass with cutoff at `input_rate / 4`, returns (taps, half length, beta).
fn design_half_band(
    input_rate_hz: f64,
    pass_hz: f64,
    stop_hz: f64,
    atten_db: f64,
) -> (Vec<f64>, usize, f64) {
    let dw = 2.0 * std::f64::consts::PI * (stop_hz - pass_hz) / input_rate_hz;
    // Kaiser (1974): filter order N - 1 = (A - 7.95) / (2.285 dw).
    let order = (atten_db - 7.95) / (2.285 * dw);
    let half = ((order / 2.0).ceil() as usize).max(1);
    let beta = 0.1102 * (atten_db - 8.7);
    let i0_beta = bessel_i0(beta);
    let mut taps: Vec<f64> = (-(half as i64)..=(half as i64))
        .map(|k| {
            let n = k as f64;
            let ideal = if k == 0 {
                0.5
            } else {
                (std::f64::consts::PI * n / 2.0).sin() / (std::f64::consts::PI * n)
            };
            let r = n / half as f64;
            let window = bessel_i0(beta * (1.0 - r * r).max(0.0).sqrt()) / i0_beta;
            ideal * window
        })
        .collect();
    let dc: f64 = taps.iter().sum();
    for t in &mut taps {
        *t /= dc;
    }
    (taps, half, beta)
}

/// Streaming decimator from N x 48 kHz to 48 kHz.
#[derive(Debug, Clone)]
pub struct Decimator {
    factor: u32,
    stages: Vec<HalfBandStage>,
}

impl Decimator {
    /// Creates a decimator for `factor` in {1, 2, 4}; the coefficients are designed here.
    ///
    /// # Errors
    /// Returns [`AudioError::UnsupportedRate`] for any other factor.
    pub fn new(factor: u32) -> Result<Self, AudioError> {
        let rate = |f: u32| f64::from(f) * crate::OUTPUT_RATE_HZ;
        let stages = match factor {
            1 => Vec::new(),
            2 => vec![HalfBandStage::new(rate(2), PASSBAND_HZ, 28_000.0)],
            4 => vec![
                HalfBandStage::new(rate(4), 28_000.0, 68_000.0),
                HalfBandStage::new(rate(2), PASSBAND_HZ, 28_000.0),
            ],
            _ => {
                return Err(AudioError::UnsupportedRate(
                    f64::from(factor) * crate::OUTPUT_RATE_HZ,
                ));
            }
        };
        Ok(Self { factor, stages })
    }

    /// Decimation factor N.
    pub fn factor(&self) -> u32 {
        self.factor
    }

    /// Pushes one sample at the internal rate. Returns `Some` once every N inputs, at 48 kHz.
    ///
    /// Does not allocate.
    pub fn push(&mut self, x: f64) -> Option<f64> {
        let mut v = x;
        for stage in &mut self.stages {
            v = stage.push(v)?;
        }
        Some(v)
    }

    /// Streaming latency of the cascade, s (sum of the stage half lengths at their input rates).
    pub fn group_delay_s(&self) -> f64 {
        self.stages.iter().map(HalfBandStage::group_delay_s).sum()
    }

    /// Coefficients and design parameters of each stage, first stage first.
    pub fn stage_info(&self) -> Vec<StageInfo> {
        self.stages
            .iter()
            .map(|s| StageInfo {
                input_rate_hz: s.input_rate_hz,
                half_length: s.half,
                kaiser_beta: s.beta,
                taps: s.taps.clone(),
            })
            .collect()
    }
}

/// Streaming ×2 interpolator from 24 kHz to 48 kHz (internal rate 0.5 × 48 kHz).
///
/// Zero-stuffing followed by the same Kaiser half-band design as the decimator, at 48 kHz with its
/// cutoff at 12 kHz (pass band to 10.5 kHz, stop band from 13.5 kHz, 100 dB), gain 2. The images
/// of the 24 kHz signal above 12 kHz are removed; nothing above 12 kHz is created.
#[derive(Debug, Clone)]
pub struct Interpolator {
    taps: Vec<f64>,
    half: usize,
    ring: Vec<f64>,
    mask: usize,
    count: usize,
}

/// Pass-band edge of the interpolator, Hz.
pub const INTERP_PASS_HZ: f64 = 10_500.0;
/// Stop-band edge of the interpolator, Hz.
pub const INTERP_STOP_HZ: f64 = 13_500.0;

impl Interpolator {
    /// Creates the interpolator (coefficients designed here).
    pub fn new() -> Self {
        let (taps, half, _) = design_half_band(crate::OUTPUT_RATE_HZ, INTERP_PASS_HZ, INTERP_STOP_HZ, DESIGN_ATTENUATION_DB);
        let cap = (2 * half + 1).next_power_of_two();
        Self { taps, half, ring: vec![0.0; cap], mask: cap - 1, count: 0 }
    }

    fn filter_one(&mut self, x: f64) -> f64 {
        self.ring[self.count & self.mask] = x;
        let c = self.count;
        self.count += 1;
        let mut acc = 0.0;
        for (i, &h) in self.taps.iter().enumerate() {
            if h != 0.0 && c >= i {
                acc += h * self.ring[(c - i) & self.mask];
            }
        }
        acc
    }

    /// Pushes one 24 kHz sample and returns the two 48 kHz samples. Does not allocate.
    pub fn push(&mut self, x: f64) -> [f64; 2] {
        [2.0 * self.filter_one(x), 2.0 * self.filter_one(0.0)]
    }

    /// Streaming latency, s.
    pub fn group_delay_s(&self) -> f64 {
        self.half as f64 / crate::OUTPUT_RATE_HZ
    }
}

impl Default for Interpolator {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::PI;

    /// Runs one tone through the decimator and returns the steady-state output (after the transient).
    fn run_tone(dec: &mut Decimator, f_in: f64, freq: f64, amp: f64) -> Vec<f64> {
        let internal = f64::from(dec.factor()) * crate::OUTPUT_RATE_HZ;
        let n_in = (0.25 * internal) as usize;
        let mut out = Vec::new();
        for n in 0..n_in {
            let x = amp * (2.0 * PI * freq * n as f64 / f_in).sin();
            if let Some(y) = dec.push(x) {
                out.push(y);
            }
        }
        let skip = (0.05 * crate::OUTPUT_RATE_HZ) as usize;
        out.split_off(skip)
    }

    /// Amplitude of a steady tone at `freq` in a 48 kHz signal, by least-squares fit of cos and sin.
    ///
    /// Solving the 2 x 2 normal equations removes the leakage that a plain projection shows when the
    /// window does not hold an integer number of cycles.
    fn amplitude_at(y: &[f64], freq: f64) -> f64 {
        let w = 2.0 * PI * freq / crate::OUTPUT_RATE_HZ;
        let (mut cc, mut ss, mut cs, mut yc, mut ys) = (0.0, 0.0, 0.0, 0.0, 0.0);
        for (n, &v) in y.iter().enumerate() {
            let (s, c) = (w * n as f64).sin_cos();
            cc += c * c;
            ss += s * s;
            cs += c * s;
            yc += v * c;
            ys += v * s;
        }
        let det = cc * ss - cs * cs;
        let a = (yc * ss - ys * cs) / det;
        let b = (ys * cc - yc * cs) / det;
        (a * a + b * b).sqrt()
    }

    fn rms(y: &[f64]) -> f64 {
        (y.iter().map(|v| v * v).sum::<f64>() / y.len() as f64).sqrt()
    }

    #[test]
    fn identity_for_factor_one() {
        let mut d = Decimator::new(1).unwrap();
        assert_eq!(d.push(0.25), Some(0.25));
        assert_eq!(d.group_delay_s(), 0.0);
    }

    #[test]
    fn rejects_unsupported_factor() {
        assert!(Decimator::new(3).is_err());
        assert!(Decimator::new(8).is_err());
    }

    #[test]
    fn dc_gain_is_unity() {
        for &f in &[2u32, 4] {
            let mut d = Decimator::new(f).unwrap();
            let mut last = 0.0;
            for _ in 0..20_000 {
                if let Some(y) = d.push(1.0) {
                    last = y;
                }
            }
            assert!((last - 1.0).abs() < 1e-12, "N = {f}: DC gain {last}");
        }
    }

    #[test]
    fn passband_ripple_below_0p1_db_up_to_20_khz() {
        for &f in &[2u32, 4] {
            let internal = f64::from(f) * crate::OUTPUT_RATE_HZ;
            let mut worst: f64 = 0.0;
            let mut freq = 100.0;
            while freq <= PASSBAND_HZ {
                let mut d = Decimator::new(f).unwrap();
                let y = run_tone(&mut d, internal, freq, 1.0);
                let a = amplitude_at(&y, freq);
                worst = worst.max((20.0 * a.log10()).abs());
                freq += 500.0;
            }
            println!("N = {f}: worst passband ripple up to 20 kHz = {worst:.6} dB");
            assert!(worst < 0.1, "N = {f}: ripple {worst} dB");
        }
    }

    #[test]
    fn stopband_rejection_at_least_90_db_above_28_khz() {
        for &f in &[2u32, 4] {
            let internal = f64::from(f) * crate::OUTPUT_RATE_HZ;
            let mut worst_db = f64::INFINITY;
            let mut worst_f = 0.0;
            let mut freq = 28_000.0;
            while freq <= internal / 2.0 {
                let mut d = Decimator::new(f).unwrap();
                let y = run_tone(&mut d, internal, freq, 1.0);
                // Full-scale unit sine has RMS 1/sqrt(2); rejection relative to that.
                let rej = 20.0 * ((1.0 / 2f64.sqrt()) / rms(&y).max(1e-300)).log10();
                if rej < worst_db {
                    worst_db = rej;
                    worst_f = freq;
                }
                freq += 250.0;
            }
            println!(
                "N = {f}: worst stopband rejection above 28 kHz = {worst_db:.1} dB at {worst_f} Hz"
            );
            assert!(
                worst_db >= 90.0,
                "N = {f}: rejection {worst_db} dB at {worst_f} Hz"
            );
        }
    }

    #[test]
    fn group_delay_is_reported() {
        let d2 = Decimator::new(2).unwrap();
        let d4 = Decimator::new(4).unwrap();
        let info2 = d2.stage_info();
        assert_eq!(info2.len(), 1);
        assert_eq!(info2[0].taps.len(), 2 * info2[0].half_length + 1);
        println!(
            "N = 2: half length {} taps, beta {:.3}, group delay {:.1} us",
            info2[0].half_length,
            info2[0].kaiser_beta,
            d2.group_delay_s() * 1e6
        );
        println!("N = 4: group delay {:.1} us", d4.group_delay_s() * 1e6);
        assert!(d2.group_delay_s() > 0.0 && d4.group_delay_s() > d2.group_delay_s());
    }

    /// A 24 kHz tone below 10 kHz comes out at 48 kHz with unit gain; its image (24 kHz − f) is
    /// suppressed by the design attenuation.
    #[test]
    fn interpolator_passes_tone_and_rejects_image() {
        let mut it = Interpolator::new();
        let (f, amp) = (3_000.0, 1.0);
        let mut y = Vec::new();
        for n in 0..12_000 {
            let x = amp * (2.0 * PI * f * n as f64 / 24_000.0).sin();
            y.extend_from_slice(&it.push(x));
        }
        let y = y.split_off(2_000);
        assert!((amplitude_at(&y, f) - amp).abs() < 1e-3, "{}", amplitude_at(&y, f));
        assert!(amplitude_at(&y, 24_000.0 - f) < 1e-4, "image {}", amplitude_at(&y, 24_000.0 - f));
    }
}
