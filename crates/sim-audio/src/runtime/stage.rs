//! Filters, compressor and safety limiter of the output (non-physical, applied to the final mix only).
//!
//! Allocated once, then free of allocation and lock: it runs in the audio callback.

use crate::loudness::{COMPRESSION, KWeighting, TARGET_LUFS};
use std::collections::VecDeque;

/// Low cut: corner of the second-order high-pass that removes the offset and what no speaker plays, Hz.
const LOW_CUT_HZ: f32 = 20.0;
/// Softening of the highs: high shelf, its middle frequency (Hz) and its gain well above (dB).
const SHELF_HZ: f32 = 5_000.0;
const SHELF_DB: f32 = -4.0;
/// Highest sample the limiter lets out (−1 dBFS).
pub const CEILING: f32 = 0.891_251;
/// How far ahead the limiter looks, and how long it takes to lower its gain, s.
const LOOKAHEAD_SECONDS: f32 = 0.003;
/// Time constant of the return of the limiter gain, s.
const RELEASE_SECONDS: f32 = 0.150;

/// Most the compressor raises a quiet passage when it gives back everything that is missing, dB.
const MOST_GAIN_DB: f64 = 36.0;
/// Below the first level (LUFS) nothing is raised: silence stays silent; in full from the second.
const GATE_LUFS: [f64; 2] = [-75.0, -65.0];
/// Time the level is averaged over, then time constants of the gain going down and coming back up, s.
const DETECTOR_SECONDS: f64 = 0.100;
const DOWN_SECONDS: f64 = 0.030;
const UP_SECONDS: f64 = 0.800;

/// Upward compressor of the output, after the fixed gain of the engine: it brings idle and light load closer to
/// full load. It follows the perceived level of the signal (ITU-R BS.1770 weighting), down quickly and up slowly
/// so as not to pump; at and above its target level it does nothing.
#[derive(Debug, Clone)]
pub struct Compressor {
    /// Share of what is missing under the target that is given back, 0..1.
    amount: f64,
    target: f64,
    weighting: KWeighting,
    power: f64,
    gain_db: f64,
    detector: f64,
    down: f64,
    up: f64,
}

impl Compressor {
    /// Compressor for a signal at `rate` Hz.
    pub fn new(rate: f32) -> Self {
        let step = |seconds: f64| 1.0 - (-1.0 / (f64::from(rate) * seconds)).exp();
        Self { amount: COMPRESSION, target: TARGET_LUFS, weighting: KWeighting::default(), power: 0.0, gain_db: 0.0, detector: step(DETECTOR_SECONDS), down: step(DOWN_SECONDS), up: step(UP_SECONDS) }
    }

    /// Strength (0: nothing, 1: everything under the target brought up to it) and target level, LUFS.
    pub fn set(&mut self, amount: f32, target: f32) {
        self.amount = f64::from(amount).clamp(0.0, 1.0);
        self.target = f64::from(target);
    }

    /// Gain wanted for a steady signal of `level` LUFS, dB.
    fn curve(&self, level: f64) -> f64 {
        let open = ((level - GATE_LUFS[0]) / (GATE_LUFS[1] - GATE_LUFS[0])).clamp(0.0, 1.0);
        (self.amount * (self.target - level)).clamp(0.0, MOST_GAIN_DB * self.amount) * open
    }

    /// One sample.
    pub fn process(&mut self, x: f32) -> f32 {
        let y = self.weighting.process(x);
        self.power += (y * y - self.power) * self.detector;
        let wanted = self.curve(KWeighting::lufs(self.power.max(1e-12)));
        let step = if wanted < self.gain_db { self.down } else { self.up };
        self.gain_db += (wanted - self.gain_db) * step;
        x * 10f64.powf(self.gain_db / 20.0) as f32
    }

    /// Gain applied to the last sample, dB.
    pub fn gain_db(&self) -> f32 {
        self.gain_db as f32
    }

    /// Forgets the past (silence).
    pub fn reset(&mut self) {
        self.weighting = KWeighting::default();
        self.power = 0.0;
        self.gain_db = 0.0;
    }
}

/// Second-order section, transposed direct form II (R. Bristow-Johnson, *Audio EQ Cookbook*).
#[derive(Debug, Clone, Copy)]
struct Biquad {
    b: [f64; 3],
    a: [f64; 2],
    z: [f64; 2],
}

impl Biquad {
    fn normalised(b: [f64; 3], a: [f64; 3]) -> Self {
        Self { b: b.map(|v| v / a[0]), a: [a[1] / a[0], a[2] / a[0]], z: [0.0; 2] }
    }

    fn high_pass(f: f64, rate: f64) -> Self {
        let w = std::f64::consts::TAU * f / rate;
        let (c, alpha) = (w.cos(), w.sin() / std::f64::consts::SQRT_2);
        Self::normalised([(1.0 + c) / 2.0, -(1.0 + c), (1.0 + c) / 2.0], [1.0 + alpha, -2.0 * c, 1.0 - alpha])
    }

    fn high_shelf(f: f64, db: f64, rate: f64) -> Self {
        let a = 10f64.powf(db / 40.0);
        // Gentle slope (S = 0.7).
        let w = std::f64::consts::TAU * f.min(0.45 * rate) / rate;
        let (c, alpha) = (w.cos(), w.sin() / 2.0 * ((a + 1.0 / a) * (1.0 / 0.7 - 1.0) + 2.0).sqrt());
        let k = 2.0 * a.sqrt() * alpha;
        Self::normalised(
            [a * ((a + 1.0) + (a - 1.0) * c + k), -2.0 * a * ((a - 1.0) + (a + 1.0) * c), a * ((a + 1.0) + (a - 1.0) * c - k)],
            [(a + 1.0) - (a - 1.0) * c + k, 2.0 * ((a - 1.0) - (a + 1.0) * c), (a + 1.0) - (a - 1.0) * c - k],
        )
    }

    fn process(&mut self, x: f64) -> f64 {
        let y = self.b[0] * x + self.z[0];
        self.z[0] = self.b[1] * x - self.a[0] * y + self.z[1];
        self.z[1] = self.b[2] * x - self.a[1] * y;
        y
    }
}

/// Low cut and softening of the highs, the same for every engine.
#[derive(Debug, Clone)]
pub struct Tone {
    low_cut: Biquad,
    shelf: Biquad,
}

impl Tone {
    /// Filters for a signal at `rate` Hz.
    pub fn new(rate: f32) -> Self {
        let rate = f64::from(rate);
        Self { low_cut: Biquad::high_pass(f64::from(LOW_CUT_HZ), rate), shelf: Biquad::high_shelf(f64::from(SHELF_HZ), f64::from(SHELF_DB), rate) }
    }

    /// One sample.
    pub fn process(&mut self, x: f32) -> f32 {
        self.shelf.process(self.low_cut.process(f64::from(x))) as f32
    }

    /// Forgets the past.
    pub fn reset(&mut self) {
        self.low_cut.z = [0.0; 2];
        self.shelf.z = [0.0; 2];
    }
}

/// Look-ahead limiter: below the ceiling the signal is untouched (only late by [`Limiter::latency`] samples);
/// above, the gain comes down before the peak arrives and goes back slowly. The waveform is not bent.
#[derive(Debug)]
pub struct Limiter {
    /// Samples waiting to go out.
    delay: Vec<f32>,
    /// Gains of the last samples, averaged to lower the gain smoothly.
    held: Vec<f32>,
    sum: f64,
    at: usize,
    /// Smallest wanted gains of the window: (sample number, gain), gains increasing.
    lowest: VecDeque<(u64, f32)>,
    count: u64,
    gain: f32,
    release: f32,
}

impl Limiter {
    /// Limiter for a signal at `rate` Hz.
    pub fn new(rate: f32) -> Self {
        let n = ((rate * LOOKAHEAD_SECONDS) as usize).max(1);
        Self {
            delay: vec![0.0; n],
            held: vec![1.0; n],
            sum: n as f64,
            at: 0,
            lowest: VecDeque::with_capacity(n + 1),
            count: 0,
            gain: 1.0,
            release: 1.0 - (-1.0 / (rate * RELEASE_SECONDS)).exp(),
        }
    }

    /// Delay of the output, samples.
    #[cfg(test)]
    pub fn latency(&self) -> usize {
        self.delay.len() - 1
    }

    /// Takes one sample, gives the sample [`Limiter::latency`] older and the gain applied to it.
    pub fn process(&mut self, x: f32) -> (f32, f32) {
        let n = self.delay.len();
        let wanted = if x.abs() > CEILING { CEILING / x.abs() } else { 1.0 };
        while self.lowest.back().is_some_and(|&(_, g)| g >= wanted) {
            self.lowest.pop_back();
        }
        if self.lowest.front().is_some_and(|&(k, _)| k + n as u64 <= self.count) {
            self.lowest.pop_front();
        }
        self.lowest.push_back((self.count, wanted));
        self.count += 1;
        let least = self.lowest.front().map_or(1.0, |&(_, g)| g);
        self.gain = least.min(self.gain + (1.0 - self.gain) * self.release);
        self.sum += f64::from(self.gain) - f64::from(self.held[self.at]);
        self.held[self.at] = self.gain;
        self.delay[self.at] = x;
        self.at = (self.at + 1) % n;
        let gain = ((self.sum / n as f64) as f32).min(1.0);
        ((self.delay[self.at] * gain).clamp(-CEILING, CEILING), gain)
    }

    /// Forgets the past (silence).
    pub fn reset(&mut self) {
        self.delay.fill(0.0);
        self.held.fill(1.0);
        self.sum = self.held.len() as f64;
        self.lowest.clear();
        self.gain = 1.0;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sine(f: f32, amp: f32, n: usize) -> impl Iterator<Item = f32> {
        (0..n).map(move |k| amp * (std::f32::consts::TAU * f * k as f32 / 48_000.0).sin())
    }

    fn peak_after(t: &mut Tone, f: f32) -> f32 {
        sine(f, 1.0, 96_000).map(|x| t.process(x)).skip(48_000).fold(0.0, |m, v| m.max(v.abs()))
    }

    #[test]
    fn tone_removes_offset_and_softens_the_highs() {
        let mut t = Tone::new(48_000.0);
        let offset = (0..48_000).map(|_| t.process(1.0)).last().unwrap();
        assert!(offset.abs() < 1e-3, "{offset}");
        let mid = peak_after(&mut Tone::new(48_000.0), 500.0);
        let high = peak_after(&mut Tone::new(48_000.0), 11_000.0);
        assert!((mid - 1.0).abs() < 0.03, "{mid}");
        assert!((20.0 * high.log10() - SHELF_DB).abs() < 0.8, "{high}");
    }

    /// Gain after `seconds` of a 500 Hz sine of amplitude `amp`, and its span over the last second, dB.
    fn settled(c: &mut Compressor, amp: f32, seconds: usize) -> (f32, f32) {
        let (mut lo, mut hi) = (f32::MAX, f32::MIN);
        for (n, x) in sine(500.0, amp, seconds * 48_000).enumerate() {
            c.process(x);
            if n >= (seconds - 1) * 48_000 {
                (lo, hi) = (lo.min(c.gain_db()), hi.max(c.gain_db()));
            }
        }
        (c.gain_db(), hi - lo)
    }

    #[test]
    fn compressor_raises_the_quiet_keeps_the_order_and_does_not_pump() {
        let mut c = Compressor::new(48_000.0);
        // Amplitude 0.28 reads about −14 LUFS: untouched.
        assert!(settled(&mut c, 0.4, 3).0 < 0.1);
        // 30 dB below: two thirds of it are given back, without moving once settled.
        let (gain, span) = settled(&mut c, 0.282 * 10f32.powf(-1.5), 8);
        assert!((gain - 20.0).abs() < 0.5 && span < 0.1, "{gain} {span}");
        // A louder sound is raised less but stays louder, and the gain comes down within a tenth of a second.
        sine(500.0, 0.282, 4800).for_each(|x| {
            c.process(x);
        });
        assert!(c.gain_db() < 4.0, "{}", c.gain_db());
        // Silence is not raised.
        assert!(settled(&mut c, 1e-5, 8).0 < 0.1);
    }

    #[test]
    fn limiter_is_transparent_below_the_ceiling() {
        let mut l = Limiter::new(48_000.0);
        let x: Vec<f32> = sine(300.0, 0.85, 4800).collect();
        let y: Vec<f32> = x.iter().map(|&v| l.process(v).0).collect();
        let d = l.latency();
        assert!(x.iter().zip(&y[d..]).all(|(a, b)| (a - b).abs() < 1e-6));
    }

    #[test]
    fn limiter_holds_the_ceiling_without_bending_the_wave_and_comes_back() {
        let mut l = Limiter::new(48_000.0);
        let quiet = sine(300.0, 0.3, 4800);
        let loud = sine(300.0, 10.0, 9600);
        let after = sine(300.0, 0.3, 96_000);
        let y: Vec<(f32, f32)> = quiet.chain(loud).chain(after).map(|v| l.process(v)).collect();
        assert!(y.iter().all(|&(v, _)| v.abs() <= CEILING + 1e-6));
        // Gain nearly constant over the loud tone: it is turned down, not clipped.
        let steady: Vec<f32> = y[9600..14_000].iter().map(|&(_, g)| g).collect();
        let (lo, hi) = steady.iter().fold((1.0f32, 0.0f32), |(a, b), &g| (a.min(g), b.max(g)));
        assert!(hi / lo < 1.02, "{lo} {hi}");
        assert!(y.last().unwrap().1 > 0.99);
    }
}
