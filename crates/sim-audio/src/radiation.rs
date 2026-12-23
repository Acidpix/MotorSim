//! Monopole radiation from one open pipe end, in a free field.
//!
//! Kinsler et al., *Fundamentals of Acoustics* (4th ed., 2000), sec. 12.4 (simple source):
//! `p'(r, t) = (1 / (4 pi r)) * d(mdot)/dt (t - r / a0)`, with `mdot` the mass flow leaving the duct
//! (kg/s), so that `p'` is in Pa. Free field [S]: no ground reflection, no directivity, no turbulent
//! jet noise.
//!
//! Time derivative: the mass flow arrives at the internal rate `fs` as samples `m[n]`. The derivative is
//! a 5-tap centred 4th-order finite difference, `d[c] = fs (8 (m[c+1] - m[c-1]) - (m[c+2] - m[c-2])) / 12`,
//! evaluated at `c = n - 2` when sample `n` arrives (2 samples of latency). Its frequency response is
//! `H(w) = j (8 sin(wT) - sin(2wT)) / (6T)`, i.e. exact phase `j w` (no extra delay beyond the stated
//! latency) and amplitude `1 - (wT)^4 / 30`: a relative error of 0.04 % at 5 kHz for fs = 96 kHz and
//! 0.55 % at fs = 48 kHz. [S]
//!
//! Retarded time: the pressure at time `t_q = q / fs` needs `d[c]` at the fractional index
//! `q - r/a0 * fs`, read with 3rd-order Lagrange interpolation over four neighbours. The pressure for
//! sample `q` becomes available after `LATENCY_SAMPLES` further pushes.

use crate::AudioError;

/// Ratio of specific heats of dry air, dimensionless. Ideal diatomic gas at ambient temperature [S].
pub const AIR_GAMMA: f64 = 1.4;

/// Specific gas constant of dry air, J/(kg K). Value 287.05 as tabulated by the U.S. Standard Atmosphere (1976).
pub const AIR_GAS_CONSTANT: f64 = 287.05;

/// Minimum source-to-microphone distance, m [S]. Avoids the 1/r singularity for a microphone placed on a
/// source.
pub const MIN_DISTANCE_M: f64 = 0.1;

/// Latency, in internal samples, between a mass-flow push and the pressure sample it completes
/// (2 samples of derivative stencil plus 2 samples of interpolation support).
pub const LATENCY_SAMPLES: u64 = 4;

/// Speed of sound in dry air, a0 = sqrt(gamma R T), in m/s.
///
/// `t_kelvin` is the ambient temperature in kelvin. Caller must ensure it is positive and finite.
pub fn speed_of_sound(t_kelvin: f64) -> f64 {
    (AIR_GAMMA * AIR_GAS_CONSTANT * t_kelvin).sqrt()
}

/// Monopole source at a fixed position, observed by a fixed microphone.
///
/// Feed one mass-flow value per internal step with [`MonopoleRadiator::push`], then read the pressure
/// of the sample that the push completed with [`MonopoleRadiator::pressure`].
#[derive(Debug, Clone)]
pub struct MonopoleRadiator {
    internal_rate_hz: f64,
    /// 1 / (4 pi r), 1/m.
    gain: f64,
    /// Retarded delay r / a0 expressed in internal samples.
    delay_samples: f64,
    /// Ring buffer of derivative samples, indexed by (time index mod capacity).
    ring: Vec<f64>,
    mask: usize,
    /// Last five mass-flow samples, oldest first: m[n-4] .. m[n].
    mdot_hist: [f64; 5],
    /// Number of pushes so far.
    count: u64,
}

impl MonopoleRadiator {
    /// Creates a radiator for a source at `source` (m) observed at `mic` (m), in air at `ambient_t` K.
    ///
    /// The distance is clamped to [`MIN_DISTANCE_M`] [S]. The ring buffer is sized from the retarded
    /// delay at construction, so [`MonopoleRadiator::push`] does not allocate.
    ///
    /// # Errors
    /// Returns [`AudioError::InvalidTemperature`] if `ambient_t` is not positive and finite, and
    /// [`AudioError::UnsupportedRate`] if `internal_rate_hz` is not positive and finite.
    pub fn new(
        internal_rate_hz: f64,
        source: [f64; 3],
        mic: [f64; 3],
        ambient_t: f64,
    ) -> Result<Self, AudioError> {
        if !(ambient_t.is_finite() && ambient_t > 0.0) {
            return Err(AudioError::InvalidTemperature(ambient_t));
        }
        if !(internal_rate_hz.is_finite() && internal_rate_hz > 0.0) {
            return Err(AudioError::UnsupportedRate(internal_rate_hz));
        }
        let dx = [mic[0] - source[0], mic[1] - source[1], mic[2] - source[2]];
        let r = (dx[0] * dx[0] + dx[1] * dx[1] + dx[2] * dx[2])
            .sqrt()
            .max(MIN_DISTANCE_M);
        let a0 = speed_of_sound(ambient_t);
        let delay_samples = r / a0 * internal_rate_hz;
        let cap = (delay_samples.ceil() as usize + 16).next_power_of_two();
        Ok(Self {
            internal_rate_hz,
            gain: 1.0 / (4.0 * std::f64::consts::PI * r),
            delay_samples,
            ring: vec![0.0; cap],
            mask: cap - 1,
            mdot_hist: [0.0; 5],
            count: 0,
        })
    }

    /// Retarded delay r / a0 in internal samples.
    pub fn delay_samples(&self) -> f64 {
        self.delay_samples
    }

    /// Retarded delay r / a0 in seconds.
    pub fn delay_seconds(&self) -> f64 {
        self.delay_samples / self.internal_rate_hz
    }

    /// Pushes the mass flow leaving the duct at the next internal step (kg/s, positive out of the duct).
    pub fn push(&mut self, mdot: f64) {
        self.mdot_hist.rotate_left(1);
        self.mdot_hist[4] = mdot;
        self.count += 1;
        // Derivative centred on c = n - 2, where n is the index of the sample just pushed.
        let n = self.count as i64 - 1;
        let c = n - 2;
        let h = &self.mdot_hist;
        let d = self.internal_rate_hz * (8.0 * (h[3] - h[1]) - (h[4] - h[0])) / 12.0;
        self.ring[(c.rem_euclid(self.mask as i64 + 1)) as usize] = d;
    }

    /// Pressure p'(t_q) in Pa at the microphone, for the sample `q = pushes - LATENCY_SAMPLES - 1`.
    ///
    /// Returns 0 until enough samples have been pushed to complete the first sample.
    pub fn pressure(&self) -> f64 {
        if self.count <= LATENCY_SAMPLES {
            return 0.0;
        }
        let q = (self.count - LATENCY_SAMPLES - 1) as f64;
        let x0 = q - self.delay_samples;
        let j = x0.floor();
        let mu = x0 - j;
        let w = lagrange3(mu);
        let j = j as i64;
        let mut acc = 0.0;
        for (k, wk) in w.iter().enumerate() {
            let c = j + k as i64 - 1;
            acc += wk * self.derivative_at(c);
        }
        self.gain * acc
    }

    fn derivative_at(&self, c: i64) -> f64 {
        self.ring[(c.rem_euclid(self.mask as i64 + 1)) as usize]
    }
}

/// Third-order Lagrange weights for nodes at offsets -1, 0, 1, 2 evaluated at fractional position `mu`
/// in [0, 1) relative to the node at offset 0.
fn lagrange3(mu: f64) -> [f64; 4] {
    [
        -mu * (mu - 1.0) * (mu - 2.0) / 6.0,
        (mu + 1.0) * (mu - 1.0) * (mu - 2.0) / 2.0,
        -(mu + 1.0) * mu * (mu - 2.0) / 2.0,
        (mu + 1.0) * mu * (mu - 1.0) / 6.0,
    ]
}

#[cfg(test)]
mod tests {
    use super::*;

    const FS: f64 = 96_000.0;
    const T_AMB: f64 = 293.15;

    /// Pressure series for a mass flow `mdot(n)` at internal rate `FS`.
    fn run(source: [f64; 3], mic: [f64; 3], steps: usize, mdot: impl Fn(usize) -> f64) -> Vec<f64> {
        let mut r = MonopoleRadiator::new(FS, source, mic, T_AMB).unwrap();
        let mut out = Vec::with_capacity(steps);
        for n in 0..steps {
            r.push(mdot(n));
            if n >= LATENCY_SAMPLES as usize {
                out.push(r.pressure());
            }
        }
        out
    }

    #[test]
    fn speed_of_sound_at_293k() {
        let a0 = speed_of_sound(293.15);
        assert!((a0 - 343.2).abs() < 0.1, "a0 = {a0}");
    }

    #[test]
    fn sinusoidal_flow_gives_monopole_amplitude() {
        // Q sin(wt) at f gives p = (2 pi f Q) / (4 pi r) amplitude, for r = 2 m and 1 kHz to 4.9 kHz at 96 kHz.
        let q_amp = 1.0e-3; // kg/s
        let r = 2.0;
        for &f in &[100.0_f64, 1_000.0, 2_000.0, 4_900.0] {
            let w = 2.0 * std::f64::consts::PI * f;
            let steps = (0.4 * FS) as usize;
            let p = run([0.0; 3], [r, 0.0, 0.0], steps, |n| {
                q_amp * (w * n as f64 / FS).sin()
            });
            let tau = r / speed_of_sound(T_AMB) * FS;
            // Steady window, after the arrival of the wave front and the start-up transient.
            let start = (tau.ceil() as usize) + 2000;
            let end = p.len();
            let (mut sc, mut ss, mut cnt) = (0.0, 0.0, 0.0);
            for (q, &v) in p.iter().enumerate().take(end).skip(start) {
                let t = q as f64 / FS;
                sc += v * (w * t).cos();
                ss += v * (w * t).sin();
                cnt += 1.0;
            }
            let amp = 2.0 * (sc * sc + ss * ss).sqrt() / cnt;
            let expected =
                2.0 * std::f64::consts::PI * f * q_amp / (4.0 * std::f64::consts::PI * r);
            let rel = (amp - expected).abs() / expected;
            assert!(
                rel < 5.0e-3,
                "f = {f} Hz: amplitude {amp}, expected {expected}, rel err {rel}"
            );
        }
    }

    #[test]
    fn arrival_delay_matches_r_over_a0() {
        // Unit step in mass flow: the derivative is a Dirac pulse, its centroid arrives at r/a0 minus the
        // 4th-order stencil centroid (-0.5 sample for a step). Requirement: within one sample of r/a0.
        let r = 10.0;
        let steps = 6000;
        let p = run([0.0; 3], [r, 0.0, 0.0], steps, |_| 1.0);
        let (mut num, mut den) = (0.0, 0.0);
        for (q, &v) in p.iter().enumerate() {
            num += q as f64 * v.abs();
            den += v.abs();
        }
        let centroid = num / den;
        let tau = r / speed_of_sound(T_AMB) * FS;
        assert!(
            (centroid - tau).abs() < 1.0,
            "centroid {centroid}, tau {tau}"
        );
    }

    #[test]
    fn distance_clamp_applies_to_coincident_points() {
        let r = MonopoleRadiator::new(FS, [1.0; 3], [1.0; 3], T_AMB).unwrap();
        let expected_delay = MIN_DISTANCE_M / speed_of_sound(T_AMB) * FS;
        assert!((r.delay_samples() - expected_delay).abs() < 1e-9);
    }

    #[test]
    fn rejects_bad_temperature() {
        assert!(MonopoleRadiator::new(FS, [0.0; 3], [1.0, 0.0, 0.0], 0.0).is_err());
        assert!(MonopoleRadiator::new(FS, [0.0; 3], [1.0, 0.0, 0.0], f64::NAN).is_err());
    }

    #[test]
    fn lagrange_weights_partition_unity_and_reproduce_nodes() {
        for &mu in &[0.0, 0.25, 0.5, 0.9] {
            let w = lagrange3(mu);
            assert!((w.iter().sum::<f64>() - 1.0).abs() < 1e-12);
        }
        let w = lagrange3(0.0);
        assert!((w[1] - 1.0).abs() < 1e-12 && w[0].abs() < 1e-12 && w[2].abs() < 1e-12);
    }
}
