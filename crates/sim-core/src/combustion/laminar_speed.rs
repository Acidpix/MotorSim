//! Laminar burning velocity of fuel–air mixtures, Metghalchi and Keck (1982) with the
//! dilution factor of Rhodes and Keck (1985) [SE].
//!
//! `S_L = S_L0(φ) (T_u/T0)^α (p/p0)^β (1 − 2.06 x_dil^0.77)`, with
//! `S_L0 = B_m + B_φ (φ − φ_m)²`, `α = 2.18 − 0.8(φ − 1)`, `β = −0.16 + 0.22(φ − 1)`.
//!
//! Coefficients per fuel in [`FlameSpeedFit`]; for iso-octane (Metghalchi and Keck 1982, Combust. Flame 48; values in cm/s,
//! checked with a copy of the paper): `B_m = 26.32`, `B_φ = −84.72`, `φ_m = 1.13`.
//!
//! Validity [SE]: roughly φ ∈ 0.8–1.3, unburned temperature 300–700 K, pressure up to about
//! 10 atm, residual/EGR dilution up to about 0.2 mole fraction. Inputs outside these ranges are
//! clamped (φ to `[0.6, 1.6]`, `x_dil` to `[0, 0.6]`) and the result is floored at
//! [`MIN_LAMINAR_SPEED`] to keep the entrainment model finite.

/// Lower bound of the returned laminar speed (m/s) [S]; keeps `τ_b = λ/S_L` finite.
pub const MIN_LAMINAR_SPEED: f64 = 0.01;

/// Reference temperature of the correlations (K).
const T0: f64 = 298.0;
/// Reference pressure of the Metghalchi and Keck correlation (Pa), one standard atmosphere.
const P0: f64 = 101_325.0;

/// Laminar burning velocity of a fuel in air.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum FlameSpeedFit {
    /// Metghalchi and Keck (1982): peak velocity `b_m` and curvature `b_phi` (cm/s), equivalence ratio of the
    /// peak `phi_m`; the temperature and pressure exponents are common to all fuels.
    MetghalchiKeck {
        /// `B_m`, cm/s.
        b_m: f64,
        /// `B_φ`, cm/s.
        b_phi: f64,
        /// `φ_m`.
        phi_m: f64,
    },
    /// Hinton, Stone, Cracknell and Olm, "Aqueous ethanol laminar burning velocity measurements using constant
    /// volume bomb methods" (Fuel, 2018; accepted manuscript, Oxford University Research Archive), Table 3 without
    /// water: `S_L = S(φ) (T/T0)^α(φ) (p/1 bar)^β(φ)`, polynomials in `φ − 1`. Data: φ 0.70–1.41, 393–633 K,
    /// 0.66–16.9 bar.
    Ethanol,
    /// Gasoline, Rhodes and Keck 1985 (SAE 850047) as given by Heywood 1988, §9.3.4 (Table 9.3 and eqs. 9.33–9.34b):
    /// `S_L0 = 30.5 − 54.9 (φ − 1.21)²` cm/s, `α = 2.4 − 0.271 φ^3.51`, `β = −0.357 + 0.14 φ^2.77` (to verify in the
    /// book).
    Gasoline,
}

impl FlameSpeedFit {
    /// Iso-octane (Metghalchi and Keck 1982).
    pub const ISOOCTANE: Self = Self::MetghalchiKeck { b_m: 26.32, b_phi: -84.72, phi_m: 1.13 };
    /// Methanol (same source).
    pub const METHANOL: Self = Self::MetghalchiKeck { b_m: 36.92, b_phi: -140.51, phi_m: 1.11 };
    /// Gasoline.
    pub const GASOLINE: Self = Self::Gasoline;
    /// Propane (same source).
    pub const PROPANE: Self = Self::MetghalchiKeck { b_m: 34.22, b_phi: -138.65, phi_m: 1.08 };
}

/// Laminar flame speed (m/s) of a fuel–air mixture at equivalence ratio `phi`, unburned temperature
/// `t_u` (K), pressure `p` (Pa) and diluent mole fraction `x_dil` (residual gas, [SE] Rhodes and
/// Keck 1985, SAE 850047, fitted on gasoline and used for every fuel **[S]**).
///
/// Reference point φ = 1, 298 K, 1 atm, no dilution gives about 0.249 m/s for iso-octane.
pub fn laminar_flame_speed(fit: &FlameSpeedFit, phi: f64, t_u: f64, p: f64, x_dil: f64) -> f64 {
    laminar_flame_speed_raw(fit, phi, t_u, p, x_dil).max(MIN_LAMINAR_SPEED)
}

/// Same correlation without the floor: zero or negative when the dilution term
/// `1 − 2.06 x_dil^0.77` is (x_dil ≥ 0.39), i.e. when the diluted mixture cannot propagate a flame
/// according to the correlation (extrapolated beyond its fitted range).
pub fn laminar_flame_speed_raw(fit: &FlameSpeedFit, phi: f64, t_u: f64, p: f64, x_dil: f64) -> f64 {
    let phi = phi.clamp(0.6, 1.6);
    let x_dil = x_dil.clamp(0.0, 0.6);
    let dphi = phi - 1.0;
    let (s_l0_cm, alpha, beta, p0) = match *fit {
        FlameSpeedFit::MetghalchiKeck { b_m, b_phi, phi_m } => {
            (b_m + b_phi * (phi - phi_m) * (phi - phi_m), 2.18 - 0.8 * dphi, -0.16 + 0.22 * dphi, P0)
        }
        FlameSpeedFit::Gasoline => (30.5 - 54.9 * (phi - 1.21) * (phi - 1.21), 2.4 - 0.271 * phi.powf(3.51), -0.357 + 0.14 * phi.powf(2.77), P0),
        FlameSpeedFit::Ethanol => (
            35.615 + dphi * (21.159 + dphi * (-130.38 + dphi * (-38.952 + dphi * 79.839))),
            1.9195 + dphi * (-0.2463 + dphi * 2.3624),
            -0.2596 + dphi * (0.2100 + dphi * -0.3083),
            1e5,
        ),
    };
    let s_l0 = s_l0_cm * 1e-2; // cm/s -> m/s
    let dilution = 1.0 - 2.06 * x_dil.powf(0.77);

    s_l0 * (t_u / T0).powf(alpha) * (p / p0).powf(beta) * dilution
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stoichiometric_reference_value() {
        // φ = 1, 298 K, 1 atm: S_L0 = 26.32 − 84.72·(0.13)² = 24.89 cm/s.
        let s = laminar_flame_speed(&FlameSpeedFit::ISOOCTANE, 1.0, 298.0, P0, 0.0);
        assert!((s - 0.2489).abs() < 5e-4, "s = {s}");
    }

    #[test]
    fn temperature_and_pressure_trends() {
        let base = laminar_flame_speed(&FlameSpeedFit::ISOOCTANE, 1.0, 298.0, P0, 0.0);
        // α = 2.18 at φ = 1: hotter mixture burns faster.
        assert!(laminar_flame_speed(&FlameSpeedFit::ISOOCTANE, 1.0, 400.0, P0, 0.0) > base);
        // β = −0.16 at φ = 1: higher pressure burns slower.
        assert!(laminar_flame_speed(&FlameSpeedFit::ISOOCTANE, 1.0, 298.0, 5.0 * P0, 0.0) < base);
    }

    #[test]
    fn dilution_reduces_speed_and_is_floored() {
        let base = laminar_flame_speed(&FlameSpeedFit::ISOOCTANE, 1.0, 400.0, P0, 0.0);
        let diluted = laminar_flame_speed(&FlameSpeedFit::ISOOCTANE, 1.0, 400.0, P0, 0.1);
        assert!(diluted < base);
        // Extreme dilution would make the factor negative: the floor keeps the speed positive.
        let extreme = laminar_flame_speed(&FlameSpeedFit::ISOOCTANE, 1.0, 298.0, P0, 0.6);
        assert!(extreme >= MIN_LAMINAR_SPEED);
    }

    #[test]
    fn richness_peak_is_near_phi_m() {
        let s_peak = laminar_flame_speed(&FlameSpeedFit::ISOOCTANE, 1.13, 298.0, P0, 0.0);
        let s_lean = laminar_flame_speed(&FlameSpeedFit::ISOOCTANE, 0.8, 298.0, P0, 0.0);
        let s_rich = laminar_flame_speed(&FlameSpeedFit::ISOOCTANE, 1.4, 298.0, P0, 0.0);
        assert!(s_peak > s_lean && s_peak > s_rich);
    }

    #[test]
    fn all_fuels_burn_at_comparable_speeds_in_an_engine() {
        // End of compression, stoichiometric: 650 K, 15 bar. Ethanol comes out 11 % slower than iso-octane here, faster
        // at 1 atm: the two correlations have different pressure exponents (−0.26 and −0.16).
        let s = |f: &FlameSpeedFit| laminar_flame_speed(f, 1.0, 650.0, 15e5, 0.0);
        let iso = s(&FlameSpeedFit::ISOOCTANE);
        for f in [FlameSpeedFit::METHANOL, FlameSpeedFit::Ethanol, FlameSpeedFit::PROPANE] {
            assert!(s(&f) > 0.8 * iso && s(&f) < 2.0 * iso, "{f:?}: {} vs {iso}", s(&f));
        }
        // Largest velocity of the ethanol data set (106 cm/s): the fit stays of that order at its hot end.
        let hot = laminar_flame_speed(&FlameSpeedFit::Ethanol, 1.1, 633.0, 5e5, 0.0);
        assert!((0.7..1.3).contains(&hot), "{hot}");
        for i in 0..=100 {
            let phi = 0.6 + 0.01 * i as f64;
            assert!(laminar_flame_speed_raw(&FlameSpeedFit::Ethanol, phi, 298.0, 1e5, 0.0) > 0.0, "{phi}");
        }
    }
}
