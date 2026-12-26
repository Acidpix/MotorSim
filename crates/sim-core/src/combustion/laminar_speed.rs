//! Laminar burning velocity of fuel–air mixtures, Metghalchi and Keck (1982), slowed down by the burned gas it
//! contains ([`DilutionLaw`]) [SE].
//!
//! `S_L = S_L0(φ) (T_u/T0)^α (p/p0)^β D(f)`, with
//! `S_L0 = B_m + B_φ (φ − φ_m)²`, `α = 2.18 − 0.8(φ − 1)`, `β = −0.16 + 0.22(φ − 1)`.
//!
//! Coefficients per fuel in [`FlameSpeedFit`]; for iso-octane (Metghalchi and Keck 1982, Combust. Flame 48; values in cm/s,
//! checked with a copy of the paper): `B_m = 26.32`, `B_φ = −84.72`, `φ_m = 1.13`.
//!
//! Validity [SE]: roughly φ ∈ 0.8–1.3, unburned temperature 300–700 K, pressure up to about
//! 10 atm, burned gas up to a mass fraction of 0.25. Inputs outside these ranges are
//! clamped (φ to `[0.6, 1.6]`, burned fraction to `[0, 0.6]`) and the result is floored at
//! [`MIN_LAMINAR_SPEED`] to keep the entrainment model finite.

/// Lower bound of the returned laminar speed (m/s) [S]; keeps `τ_b = λ/S_L` finite.
pub const MIN_LAMINAR_SPEED: f64 = 0.01;

/// Reference temperature of the correlations (K).
const T0: f64 = 298.0;
/// Reference pressure of the Metghalchi and Keck correlation (Pa), one standard atmosphere.
const P0: f64 = 101_325.0;

/// Slowing down of the flame by the burned gas in the mixture: ratio of the laminar burning velocities with and without a
/// mass fraction `f` of burned gas. The four laws are compared by Smith et al. 2019 (SAE Int. J. Engines 12(2), eqs. 21 to
/// 24, fig. 6). At `f` = 0.25 they give 0.68, 0.48, 0.48 and 0.29.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub enum DilutionLaw {
    /// Smith et al. 2019: `1 − 0.835 f^0.687`, `f` ≤ 0.25. Deduced from the cylinder pressure of an engine at 30 bar and
    /// 768 K. `f` is the recirculated gas only, on top of the residual gas of that engine.
    Engine,
    /// Bhattacharya et al. 2015: `1 − 1.68 f^0.84`, real gasoline on a burner at 1 bar and 423 K, diluent CO₂ and N₂. The law
    /// that best follows the consumption of the engine measured by the EPA over the whole range (architecture §39), with
    /// that of Metghalchi and Keck, which is nearly the same.
    #[default]
    Bhattacharya,
    /// Metghalchi and Keck 1982: `1 − 2.1 f`, bomb at 1 bar and 320 to 440 K, diluent CO₂ and N₂.
    MetghalchiKeck,
    /// Rhodes and Keck 1985 (SAE 850047): `1 − 2.06 x^0.773`, bomb at 1 to 2 bar and 350 to 550 K, diluent CO₂ and N₂. `x`
    /// is a mole fraction; the mass fraction, at most 5 % smaller, is used instead.
    RhodesKeck,
}

impl DilutionLaw {
    /// Laws in the order of the setting, with their name in the engine files.
    pub const ALL: [(Self, &'static str); 4] =
        [(Self::Engine, "engine"), (Self::Bhattacharya, "bhattacharya"), (Self::MetghalchiKeck, "metghalchi_keck"), (Self::RhodesKeck, "rhodes_keck")];

    /// Ratio of the burning velocities at a mass fraction `f` of burned gas; zero or negative when the law lets no flame
    /// propagate.
    pub fn factor(self, f: f64) -> f64 {
        match self {
            Self::Engine => 1.0 - 0.835 * f.powf(0.687),
            Self::Bhattacharya => 1.0 - 1.68 * f.powf(0.84),
            Self::MetghalchiKeck => 1.0 - 2.1 * f,
            Self::RhodesKeck => 1.0 - 2.06 * f.powf(0.773),
        }
    }
}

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
/// `t_u` (K), pressure `p` (Pa) and mass fraction `burned` of burned gas, whose effect follows `law` (measured on gasoline
/// or iso-octane, used for every fuel **[S]**).
///
/// Reference point φ = 1, 298 K, 1 atm, no dilution gives about 0.249 m/s for iso-octane.
pub fn laminar_flame_speed(fit: &FlameSpeedFit, phi: f64, t_u: f64, p: f64, burned: f64, law: DilutionLaw) -> f64 {
    laminar_flame_speed_raw(fit, phi, t_u, p, burned, law).max(MIN_LAMINAR_SPEED)
}

/// Same correlation without the floor: zero or negative when the dilution factor is (from 0.39 on with
/// [`DilutionLaw::RhodesKeck`]), i.e. when the diluted mixture cannot propagate a flame according to the correlation
/// (extrapolated beyond its fitted range).
pub fn laminar_flame_speed_raw(fit: &FlameSpeedFit, phi: f64, t_u: f64, p: f64, burned: f64, law: DilutionLaw) -> f64 {
    let phi = phi.clamp(0.6, 1.6);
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
    s_l0 * (t_u / T0).powf(alpha) * (p / p0).powf(beta) * law.factor(burned.clamp(0.0, 0.6))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stoichiometric_reference_value() {
        // φ = 1, 298 K, 1 atm: S_L0 = 26.32 − 84.72·(0.13)² = 24.89 cm/s.
        let s = laminar_flame_speed(&FlameSpeedFit::ISOOCTANE, 1.0, 298.0, P0, 0.0, DilutionLaw::default());
        assert!((s - 0.2489).abs() < 5e-4, "s = {s}");
    }

    #[test]
    fn temperature_and_pressure_trends() {
        let base = laminar_flame_speed(&FlameSpeedFit::ISOOCTANE, 1.0, 298.0, P0, 0.0, DilutionLaw::default());
        // α = 2.18 at φ = 1: hotter mixture burns faster.
        assert!(laminar_flame_speed(&FlameSpeedFit::ISOOCTANE, 1.0, 400.0, P0, 0.0, DilutionLaw::default()) > base);
        // β = −0.16 at φ = 1: higher pressure burns slower.
        assert!(laminar_flame_speed(&FlameSpeedFit::ISOOCTANE, 1.0, 298.0, 5.0 * P0, 0.0, DilutionLaw::default()) < base);
    }

    #[test]
    fn dilution_reduces_speed_and_is_floored() {
        let base = laminar_flame_speed(&FlameSpeedFit::ISOOCTANE, 1.0, 400.0, P0, 0.0, DilutionLaw::default());
        let diluted = laminar_flame_speed(&FlameSpeedFit::ISOOCTANE, 1.0, 400.0, P0, 0.1, DilutionLaw::default());
        assert!(diluted < base);
        // Extreme dilution would make the factor negative: the floor keeps the speed positive.
        let extreme = laminar_flame_speed(&FlameSpeedFit::ISOOCTANE, 1.0, 298.0, P0, 0.6, DilutionLaw::default());
        assert!(extreme >= MIN_LAMINAR_SPEED);
    }

    #[test]
    fn dilution_laws_match_the_published_comparison() {
        // Smith et al. 2019, figure 6 (read to 0.01) at 10 and 25 % of recirculated gas.
        for (law, at10, at25) in [(DilutionLaw::Engine, 0.83, 0.68), (DilutionLaw::Bhattacharya, 0.76, 0.48), (DilutionLaw::MetghalchiKeck, 0.79, 0.48), (DilutionLaw::RhodesKeck, 0.65, 0.295)] {
            assert_eq!(law.factor(0.0), 1.0);
            assert!((law.factor(0.10) - at10).abs() < 0.01, "{law:?} {}", law.factor(0.10));
            assert!((law.factor(0.25) - at25).abs() < 0.01, "{law:?} {}", law.factor(0.25));
        }
        // Bomb measurements let no flame propagate in a charge half burned.
        assert!(DilutionLaw::RhodesKeck.factor(0.5) < 0.0);
    }

    #[test]
    fn richness_peak_is_near_phi_m() {
        let s_peak = laminar_flame_speed(&FlameSpeedFit::ISOOCTANE, 1.13, 298.0, P0, 0.0, DilutionLaw::default());
        let s_lean = laminar_flame_speed(&FlameSpeedFit::ISOOCTANE, 0.8, 298.0, P0, 0.0, DilutionLaw::default());
        let s_rich = laminar_flame_speed(&FlameSpeedFit::ISOOCTANE, 1.4, 298.0, P0, 0.0, DilutionLaw::default());
        assert!(s_peak > s_lean && s_peak > s_rich);
    }

    #[test]
    fn all_fuels_burn_at_comparable_speeds_in_an_engine() {
        // End of compression, stoichiometric: 650 K, 15 bar. Ethanol comes out 11 % slower than iso-octane here, faster
        // at 1 atm: the two correlations have different pressure exponents (−0.26 and −0.16).
        let s = |f: &FlameSpeedFit| laminar_flame_speed(f, 1.0, 650.0, 15e5, 0.0, DilutionLaw::default());
        let iso = s(&FlameSpeedFit::ISOOCTANE);
        for f in [FlameSpeedFit::METHANOL, FlameSpeedFit::Ethanol, FlameSpeedFit::PROPANE] {
            assert!(s(&f) > 0.8 * iso && s(&f) < 2.0 * iso, "{f:?}: {} vs {iso}", s(&f));
        }
        // Largest velocity of the ethanol data set (106 cm/s): the fit stays of that order at its hot end.
        let hot = laminar_flame_speed(&FlameSpeedFit::Ethanol, 1.1, 633.0, 5e5, 0.0, DilutionLaw::default());
        assert!((0.7..1.3).contains(&hot), "{hot}");
        for i in 0..=100 {
            let phi = 0.6 + 0.01 * i as f64;
            assert!(laminar_flame_speed_raw(&FlameSpeedFit::Ethanol, phi, 298.0, 1e5, 0.0, DilutionLaw::default()) > 0.0, "{phi}");
        }
    }
}
