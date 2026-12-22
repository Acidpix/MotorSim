//! Knock onset: Livengood and Wu (1955) integral with the Douaud and Eyzat (1978, SAE 780080)
//! ignition-delay correlation [SE]; cavity resonance frequencies after Draper (1938).
//!
//! Autoignition of the end gas starts when `∫ dt / τ(p, T_u) = 1` (Livengood and Wu 1955).
//! Delay: `τ[ms] = 17.68 (ON/100)^3.402 · p[atm]^−1.7 · exp(3800/T_u)` (Douaud and Eyzat 1978).

use std::f64::consts::PI;

/// Standard atmosphere (Pa), used to convert pressure to atm in the delay correlation.
const P_STD: f64 = 101_325.0;

/// Autoignition delay `τ` (s) of the unburned end gas [SE], Douaud and Eyzat (1978, SAE 780080):
/// `τ[ms] = 17.68 (ON/100)^3.402 · p[atm]^−1.7 · exp(3800/T_u)`.
///
/// * `p`: pressure in Pa (SI), converted to atm internally.
/// * `t_u`: unburned-gas temperature (K).
/// * `octane`: research octane number ON (e.g. 95 for RON 95).
pub fn douaud_eyzat_delay(p: f64, t_u: f64, octane: f64) -> f64 {
    let p_atm = p / P_STD;
    let tau_ms = 17.68 * (octane / 100.0).powf(3.402) * p_atm.powf(-1.7) * (3800.0 / t_u).exp();
    tau_ms * 1e-3
}

/// Livengood–Wu integral accumulator for one cycle [SE].
#[derive(Debug, Clone, PartialEq)]
pub struct KnockIntegrator {
    /// Accumulated `∫ dt/τ` (dimensionless); reaches 1 at knock onset.
    pub integral: f64,
    /// Crank angle (rad) at which the integral reached 1, if it has.
    pub onset_angle: Option<f64>,
}

impl Default for KnockIntegrator {
    fn default() -> Self {
        Self::new()
    }
}

/// Tolerance on the integral so that rounding in repeated sums (e.g. ten steps of `τ/10`) does
/// not miss the onset.
const INTEGRAL_TOLERANCE: f64 = 1e-9;

impl KnockIntegrator {
    /// Fresh integrator with zero integral and no onset.
    pub fn new() -> Self {
        Self { integral: 0.0, onset_angle: None }
    }

    /// Clears the integral and the onset angle (start of a new cycle).
    pub fn reset(&mut self) {
        *self = Self::new();
    }

    /// Advances the integral by `dt` (s) at pressure `p` (Pa), unburned temperature `t_u` (K),
    /// octane number `octane` and crank angle `theta` (rad). Returns `true` exactly once, at the
    /// step where the integral first reaches 1 (onset); the onset angle is then stored.
    pub fn step(&mut self, dt: f64, p: f64, t_u: f64, octane: f64, theta: f64) -> bool {
        if self.onset_angle.is_some() {
            return false;
        }
        self.integral += dt / douaud_eyzat_delay(p, t_u, octane);
        if self.integral >= 1.0 - INTEGRAL_TOLERANCE {
            self.onset_angle = Some(theta);
            true
        } else {
            false
        }
    }
}

/// Acoustic cavity mode frequencies `f_mn = a α_mn / (π B)` (Hz) of a cylindrical chamber of bore
/// `bore` (m) and sound speed `sound_speed` (m/s), for the modes `(1,0)`, `(2,0)` and `(0,1)`
/// (Draper 1938; `α_10 = 1.841`, `α_20 = 3.054`, `α_01 = 3.832`, first zeros of Bessel functions
/// J′₁, J′₂ and J₀ respectively).
pub fn draper_frequencies(sound_speed: f64, bore: f64) -> [f64; 3] {
    const ALPHA: [f64; 3] = [1.841, 3.054, 3.832];
    ALPHA.map(|a_mn| sound_speed * a_mn / (PI * bore))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn delay_formula_at_sample_point() {
        // ON 100 at 1 atm and T_u = 800 K: τ = 17.68 · exp(4.75) ms = 2043.7 ms.
        let tau = douaud_eyzat_delay(P_STD, 800.0, 100.0);
        let expected = 17.68 * 4.75f64.exp() * 1e-3;
        assert!((tau - expected).abs() / expected < 1e-12);
        assert!((tau - 2.0437).abs() < 1e-3);
        // Octane 95 at 2 atm and 700 K, by hand: 17.68 · 0.95^3.402 · 2^-1.7 · exp(3800/700) ms.
        let tau2 = douaud_eyzat_delay(2.0 * P_STD, 700.0, 95.0);
        let hand = 17.68 * 0.95f64.powf(3.402) * 2f64.powf(-1.7) * (3800.0f64 / 700.0).exp() * 1e-3;
        assert!((tau2 - hand).abs() / hand < 1e-12);
    }

    #[test]
    fn integral_reaches_one_after_exactly_tau() {
        let (p, t, oct) = (P_STD, 800.0, 100.0);
        let tau = douaud_eyzat_delay(p, t, oct);
        let mut k = KnockIntegrator::new();
        let n = 10;
        let dt = tau / n as f64;
        let mut onsets = 0;
        for i in 1..=(2 * n) {
            if k.step(dt, p, t, oct, i as f64 * 0.01) {
                onsets += 1;
                assert_eq!(i, n, "onset must happen after exactly τ");
            }
        }
        assert_eq!(onsets, 1);
        assert!((k.onset_angle.unwrap() - n as f64 * 0.01).abs() < 1e-12);
        k.reset();
        assert_eq!(k.integral, 0.0);
        assert!(k.onset_angle.is_none());
    }

    #[test]
    fn draper_frequencies_formula() {
        let f = draper_frequencies(350.0, 0.086);
        let f10 = 350.0 * 1.841 / (PI * 0.086);
        assert!((f[0] - f10).abs() < 1e-9);
        // 350 · 1.841 / (π · 0.086) = 2384.9 Hz.
        assert!((f[0] - 2384.9).abs() < 0.5, "f10 = {}", f[0]);
        assert!(f[0] < f[1] && f[1] < f[2]);
    }
}
