//! Chen and Flynn (1965) friction model, SAE 650733 **[SE]**.
//!
//! FMEP = A + B · p_max + C · S̄p + D · S̄p², with p_max the peak in-cylinder pressure (Pa) and
//! S̄p the mean piston speed (m/s). Mean friction torque from the FMEP:
//! T = FMEP · V_d / (2π · n_R), with n_R = 2 revolutions per cycle for a four-stroke engine.
//!
//! **Coefficients.** The 1965 paper was not available, and the published sets differ: constant 0 to 0.5 bar, peak
//! pressure 0.004 to 0.006, speed 0.08 to 0.1 bar·s/m (Reitz, Princeton CEFRC lectures 2018: 0.25, 0.005, 0.1;
//! full-system model of the National Academies report 21744, 2015: 0, 0.004, 0.08), square of the speed 0.0006 to
//! 0.0012 bar·s²/m². The defaults (0.35 bar, 0.005, 0.09 bar·s/m, 0.0009 bar·s²/m²) are inside; they give 1.6 to 1.8 bar at
//! 12 m/s, an engine of the 1980s–1990s. The modern engine measured by the EPA (architecture §39) has about half:
//! 0.36 bar, 0.005, 0, 0.0037 bar·s²/m². A quantitative study needs the coefficients of the engine (`[friction]`).
//! The model is semi-empirical and is designed to be switched off (FMEP = 0) [SE].
//!
//! Simplifications **[S]**: the mean torque is spread uniformly over the cycle; the whole friction
//! power is converted to heat by the caller (see `thermal::engine_walls`).

/// Chen-Flynn coefficients, SI.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ChenFlynn {
    /// Constant term A, Pa. Default 35 kPa (0.35 bar).
    pub a: f64,
    /// Peak-pressure coefficient B, dimensionless. Default 0.005.
    pub b: f64,
    /// Linear piston-speed coefficient C, Pa·s/m. Default 9000 Pa·s/m = 0.09 bar·s/m.
    pub c: f64,
    /// Quadratic piston-speed coefficient D, Pa·s²/m². Default 90 Pa·s²/m² = 0.0009 bar·s²/m².
    pub d: f64,
}

impl Default for ChenFlynn {
    fn default() -> Self {
        Self { a: 35_000.0, b: 0.005, c: 9_000.0, d: 90.0 }
    }
}

impl ChenFlynn {
    /// Friction mean effective pressure (Pa).
    ///
    /// `p_max` peak in-cylinder pressure (Pa), `mean_piston_speed` S̄p (m/s).
    pub fn fmep(&self, p_max: f64, mean_piston_speed: f64) -> f64 {
        let sp = mean_piston_speed;
        self.a + self.b * p_max + self.c * sp + self.d * sp * sp
    }

    /// Mean friction torque (N·m): fmep · V_d / (2π · n_R).
    ///
    /// `fmep` in Pa, `total_displacement` in m³ (all cylinders), `revolutions_per_cycle` n_R (2 for a
    /// four-stroke engine, 1 for a two-stroke).
    pub fn mean_torque(fmep: f64, total_displacement: f64, revolutions_per_cycle: f64) -> f64 {
        fmep * total_displacement / (2.0 * std::f64::consts::PI * revolutions_per_cycle)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fmep_hand_value() {
        // p_max = 60 bar, S̄p = 10 m/s:
        // A + B p_max + C Sp + D Sp² = 35000 + 0.005·6e6 + 9000·10 + 90·100 = 35000 + 30000 + 90000 + 9000 = 164000 Pa
        let f = ChenFlynn::default().fmep(6.0e6, 10.0);
        assert!((f - 164_000.0).abs() < 1e-6, "fmep = {f}");
    }

    #[test]
    fn torque_relation() {
        // fmep = 1 bar, Vd = 2 L (4 cylinders × 0.5 L), four-stroke: T = 1e5 · 2e-3 / (4π) = 15.92 N·m
        let t = ChenFlynn::mean_torque(1.0e5, 2.0e-3, 2.0);
        assert!((t - 15.915_494).abs() < 1e-5, "torque = {t}");
    }

    #[test]
    fn fmep_increases_with_speed_and_load() {
        let cf = ChenFlynn::default();
        assert!(cf.fmep(5e6, 12.0) > cf.fmep(5e6, 8.0));
        assert!(cf.fmep(6e6, 8.0) > cf.fmep(4e6, 8.0));
    }
}
