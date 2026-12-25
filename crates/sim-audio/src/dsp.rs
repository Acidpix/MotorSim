//! Small building blocks shared by the synthesised voices.

use std::f64::consts::PI;

/// Steps between two updates of the slow quantities (levels, filter frequencies) of a voice.
pub(crate) const CONTROL_STEPS: usize = 16;

/// SplitMix64 generator (Steele et al. 2014), deterministic.
#[derive(Debug, Clone)]
pub(crate) struct SplitMix64(u64);

impl SplitMix64 {
    pub(crate) fn new(seed: u64) -> Self {
        Self(seed)
    }
    fn next_u64(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }
    fn unit(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 / (1u64 << 53) as f64
    }
    /// Approximately Gaussian, unit variance (Irwin-Hall of 4 uniforms).
    pub(crate) fn gauss(&mut self) -> f64 {
        let s = self.unit() + self.unit() + self.unit() + self.unit();
        (s - 2.0) * 3.0f64.sqrt()
    }
}

/// Value moving linearly from one control update to the next.
#[derive(Debug, Clone, Copy, Default)]
pub(crate) struct Ramp {
    value: f64,
    slope: f64,
}

impl Ramp {
    /// Sets the value reached after [`CONTROL_STEPS`] steps.
    pub(crate) fn to(&mut self, target: f64) {
        self.slope = (target - self.value) / CONTROL_STEPS as f64;
    }
    pub(crate) fn next(&mut self) -> f64 {
        self.value += self.slope;
        self.value
    }
}

/// Slow random value of unit variance (first-order low-passed noise), stepped at the control updates.
#[derive(Debug, Clone, Copy, Default)]
pub(crate) struct Wander(f64);

impl Wander {
    /// Advances by `dt` (s) with the cut-off `fc` (Hz).
    pub(crate) fn step(&mut self, rng: &mut SplitMix64, fc: f64, dt: f64) {
        let a = (-2.0 * PI * fc * dt).exp();
        self.0 = a * self.0 + (1.0 - a * a).sqrt() * rng.gauss();
    }
    pub(crate) fn value(&self) -> f64 {
        self.0
    }
}

/// State-variable filter (trapezoidal integration, Zavalishin, *The Art of VA Filter Design*, 2012): it stays
/// stable while its frequency moves.
#[derive(Debug, Clone, Copy, Default)]
pub(crate) struct Svf {
    a: [f64; 3],
    gain: f64,
    s1: f64,
    s2: f64,
}

impl Svf {
    fn set(&mut self, f: f64, q: f64, fs: f64) -> f64 {
        let f = f.min(0.4 * fs);
        let g = (PI * f / fs).tan();
        let a1 = 1.0 / (1.0 + g * (g + 1.0 / q));
        self.a = [a1, g * a1, g * g * a1];
        f
    }
    /// Band-pass whose output has unit variance for unit white noise (that of the analogue filter, white
    /// noise of bandwidth `fs/2`: `π f / (Q fs)`; the digital one is up to 1.4 dB lower at 20 kHz).
    pub(crate) fn band(&mut self, f: f64, q: f64, fs: f64) {
        let f = self.set(f, q, fs);
        self.gain = (q * fs / (PI * f)).sqrt() / q;
    }
    /// Low-pass of unit gain at zero frequency.
    pub(crate) fn low(&mut self, f: f64, q: f64, fs: f64) {
        self.set(f, q, fs);
        self.gain = 1.0;
    }
    fn tick(&mut self, x: f64) -> (f64, f64) {
        let v3 = x - self.s2;
        let v1 = self.a[0] * self.s1 + self.a[1] * v3;
        let v2 = self.s2 + self.a[1] * self.s1 + self.a[2] * v3;
        self.s1 = 2.0 * v1 - self.s1;
        self.s2 = 2.0 * v2 - self.s2;
        (v1, v2)
    }
    pub(crate) fn process_band(&mut self, x: f64) -> f64 {
        self.gain * self.tick(x).0
    }
    pub(crate) fn process_low(&mut self, x: f64) -> f64 {
        self.gain * self.tick(x).1
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn band_noise_has_unit_variance_at_every_rate() {
        for fs in [20_000.0, 48_000.0, 96_000.0, 192_000.0] {
            let (mut rng, mut f) = (SplitMix64::new(1), Svf::default());
            f.band(1500.0, 0.7, fs);
            let n = 200_000;
            let var = (0..n).map(|_| f.process_band(rng.gauss()).powi(2)).sum::<f64>() / f64::from(n);
            assert!((var - 1.0).abs() < 0.3, "{fs}: {var}");
        }
    }
}
