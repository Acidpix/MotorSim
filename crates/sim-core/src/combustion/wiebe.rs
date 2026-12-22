//! Wiebe mass-fraction-burned function (Wiebe 1970; Heywood, *Internal Combustion Engine
//! Fundamentals*, 1988, §9.2.4) [SE].
//!
//! `x_b(θ) = 1 − exp[−a ((θ − θ₀)/Δθ)^(m+1)]` for `θ ≥ θ₀`, and 0 before the start.
//! Defaults `a = 5`, `m = 2` (Heywood §9.2.4). Note that `x_b(θ₀ + Δθ) = 1 − e^(−a)`, not 1.

use crate::units::Angle;

/// Wiebe burn-rate parameters.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Wiebe {
    /// Efficiency parameter `a` (dimensionless); 5 gives 99.3 % burned at the end of `Δθ`.
    pub a: f64,
    /// Form factor `m` (dimensionless); 2 is typical for spark-ignition engines.
    pub m: f64,
    /// Crank angle of the start of combustion `θ₀`.
    pub start: Angle,
    /// Combustion duration `Δθ` in crank angle.
    pub duration: Angle,
}

impl Default for Wiebe {
    /// `a = 5`, `m = 2` (Heywood §9.2.4); start and duration are zero and must be set by the caller.
    fn default() -> Self {
        Self { a: 5.0, m: 2.0, start: Angle::ZERO, duration: Angle::ZERO }
    }
}

impl Wiebe {
    /// Burned mass fraction at crank angle `theta` (rad, same frame as `start`).
    pub fn fraction(&self, theta: f64) -> f64 {
        let dt = self.duration.si();
        let x = theta - self.start.si();
        if x <= 0.0 {
            return 0.0;
        }
        if dt <= 0.0 {
            // Instantaneous burn: the whole fraction is released at the start.
            return 1.0 - (-self.a).exp();
        }
        let s = x / dt;
        1.0 - (-self.a * s.powf(self.m + 1.0)).exp()
    }

    /// Burn rate `dx_b/dθ` (1/rad) at crank angle `theta` (rad).
    pub fn rate(&self, theta: f64) -> f64 {
        let dt = self.duration.si();
        let x = theta - self.start.si();
        if x <= 0.0 || dt <= 0.0 {
            return 0.0;
        }
        let s = x / dt;
        self.a * (self.m + 1.0) * s.powf(self.m) / dt * (-self.a * s.powf(self.m + 1.0)).exp()
    }

    /// Copy with the duration scaled by `l_n / l_ref` [SE]: Δθ = Δθ · L_N / L_ref, where `L` is
    /// the maximum flame travel distance (m) for the plug layout `l_n` and the reference layout
    /// `l_ref` (same units).
    pub fn scaled_for_travel(&self, l_n: f64, l_ref: f64) -> Self {
        Self { duration: self.duration * (l_n / l_ref), ..*self }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn wiebe() -> Wiebe {
        Wiebe {
            a: 5.0,
            m: 2.0,
            start: Angle::from_deg(-10.0),
            duration: Angle::from_deg(50.0),
        }
    }

    #[test]
    fn fraction_at_end_of_duration() {
        let w = wiebe();
        let end = w.start + w.duration;
        assert!((w.fraction(end.si()) - (1.0 - (-5.0f64).exp())).abs() < 1e-12);
        assert_eq!(w.fraction(w.start.si() - 0.1), 0.0);
    }

    #[test]
    fn rate_integrates_to_fraction() {
        let w = wiebe();
        let end = (w.start + w.duration).si();
        let t0 = w.start.si();
        let n = 20000;
        let h = (end - t0) / n as f64;
        let mut sum = 0.0;
        for i in 0..n {
            // midpoint rule
            sum += w.rate(t0 + (i as f64 + 0.5) * h) * h;
        }
        assert!((sum - w.fraction(end)).abs() < 1e-6, "integral {sum} fraction {}", w.fraction(end));
    }

    #[test]
    fn ten_to_ninety_duration() {
        // Δθ_10-90 = Δθ · [(ln 10 / a)^(1/(m+1)) − (ln(1/0.9) / a)^(1/(m+1))] for a = 5, m = 2.
        let w = wiebe();
        // Closed form: x_b = 0.1 at s = (−ln 0.9 / a)^(1/3), x_b = 0.9 at s = (−ln 0.1 / a)^(1/3).
        let s10 = (-(0.9f64).ln() / 5.0).powf(1.0 / 3.0);
        let s90 = (-(0.1f64).ln() / 5.0).powf(1.0 / 3.0);
        let t10 = w.start.si() + s10 * w.duration.si();
        let t90 = w.start.si() + s90 * w.duration.si();
        assert!((w.fraction(t10) - 0.1).abs() < 1e-9);
        assert!((w.fraction(t90) - 0.9).abs() < 1e-9);
        // Span as a fraction of Δθ: (s90 − s10) ≈ 0.7725 − 0.2762 = 0.4963 for a = 5, m = 2.
        assert!(((t90 - t10) / w.duration.si() - 0.4963).abs() < 1e-3);
    }

    #[test]
    fn scaling_changes_only_duration() {
        let w = wiebe();
        let s = w.scaled_for_travel(0.5, 1.0);
        assert!((s.duration.si() - 0.5 * w.duration.si()).abs() < 1e-15);
        assert_eq!(s.start, w.start);
        assert_eq!(s.a, w.a);
    }
}
