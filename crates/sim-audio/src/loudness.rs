//! Perceived level of a signal: K-weighted loudness of ITU-R BS.1770-4, in LUFS.
//!
//! The two filters are those tabulated by the recommendation for 48 kHz (annex 1, tables 1 and 2): a high shelf
//! for the effect of the head, then the RLB high-pass. No gating: the caller chooses what it measures.

/// Constant of the recommendation: a 997 Hz sine of full scale reads −3.01 LUFS.
const OFFSET_DB: f64 = -0.691;

/// Second-order section, transposed direct form II.
#[derive(Debug, Clone)]
struct Biquad {
    b: [f64; 3],
    a: [f64; 2],
    z: [f64; 2],
}

impl Biquad {
    fn process(&mut self, x: f64) -> f64 {
        let y = self.b[0] * x + self.z[0];
        self.z[0] = self.b[1] * x - self.a[0] * y + self.z[1];
        self.z[1] = self.b[2] * x - self.a[1] * y;
        y
    }
}

/// Mean K-weighted power of a 48 kHz mono signal pushed sample by sample.
#[derive(Debug, Clone)]
pub struct LoudnessMeter {
    shelf: Biquad,
    high_pass: Biquad,
    sum: f64,
    count: u64,
}

impl Default for LoudnessMeter {
    fn default() -> Self {
        Self {
            shelf: Biquad {
                b: [1.535_124_859_586_97, -2.691_696_189_406_38, 1.198_392_810_852_85],
                a: [-1.690_659_293_182_41, 0.732_480_774_215_85],
                z: [0.0; 2],
            },
            high_pass: Biquad { b: [1.0, -2.0, 1.0], a: [-1.990_047_454_833_98, 0.990_072_250_366_21], z: [0.0; 2] },
            sum: 0.0,
            count: 0,
        }
    }
}

impl LoudnessMeter {
    /// Adds one sample; it counts in the level only if `measured` (the filters always run, so that they are
    /// settled when the measurement starts).
    pub fn push(&mut self, x: f32, measured: bool) {
        let y = self.high_pass.process(self.shelf.process(f64::from(x)));
        if measured {
            self.sum += y * y;
            self.count += 1;
        }
    }

    /// Level of what was measured, LUFS (relative to an amplitude of 1); −∞ for silence.
    pub fn lufs(&self) -> f64 {
        OFFSET_DB + 10.0 * (self.sum / self.count.max(1) as f64).log10()
    }
}

/// Level of a whole 48 kHz mono signal, LUFS.
pub fn lufs(x: &[f32]) -> f64 {
    let mut m = LoudnessMeter::default();
    x.iter().for_each(|&v| m.push(v, true));
    m.lufs()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sine(f: f64) -> Vec<f32> {
        (0..96_000).map(|n| (std::f64::consts::TAU * f * f64::from(n) / 48_000.0).sin() as f32).collect()
    }

    /// Reference of the recommendation: 997 Hz at full scale reads −3.01 LUFS.
    #[test]
    fn reference_tone() {
        assert!((lufs(&sine(997.0)) + 3.01).abs() < 0.05, "{}", lufs(&sine(997.0)));
        assert!(lufs(&sine(30.0)) < lufs(&sine(997.0)) - 5.0, "lows count less");
    }
}
