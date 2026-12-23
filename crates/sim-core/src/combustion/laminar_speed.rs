//! Laminar burning velocity of iso-octane/air mixtures, Metghalchi and Keck (1982) with the
//! dilution factor of Rhodes and Keck (1985) [SE].
//!
//! `S_L = S_L0(φ) (T_u/T0)^α (p/p0)^β (1 − 2.06 x_dil^0.77)`, with
//! `S_L0 = B_m + B_φ (φ − φ_m)²`, `α = 2.18 − 0.8(φ − 1)`, `β = −0.16 + 0.22(φ − 1)`.
//!
//! Coefficients for iso-octane (Metghalchi and Keck 1982, Combust. Flame 48; values in cm/s,
//! value to verify against the paper): `B_m = 26.32`, `B_φ = −84.72`, `φ_m = 1.13`.
//!
//! Validity [SE]: roughly φ ∈ 0.8–1.3, unburned temperature 300–700 K, pressure up to about
//! 10 atm, residual/EGR dilution up to about 0.2 mole fraction. Inputs outside these ranges are
//! clamped (φ to `[0.6, 1.6]`, `x_dil` to `[0, 0.6]`) and the result is floored at
//! [`MIN_LAMINAR_SPEED`] to keep the entrainment model finite.

/// Lower bound of the returned laminar speed (m/s) [S]; keeps `τ_b = λ/S_L` finite.
pub const MIN_LAMINAR_SPEED: f64 = 0.01;

/// Reference temperature of the correlation (K).
const T0: f64 = 298.0;
/// Reference pressure of the correlation (Pa), one standard atmosphere.
const P0: f64 = 101_325.0;
/// Peak coefficient `B_m` (cm/s), Metghalchi and Keck 1982 (iso-octane, to verify).
const B_M: f64 = 26.32;
/// Curvature coefficient `B_φ` (cm/s), Metghalchi and Keck 1982 (iso-octane, to verify).
const B_PHI: f64 = -84.72;
/// Richness at the speed peak `φ_m`, Metghalchi and Keck 1982 (to verify).
const PHI_M: f64 = 1.13;

/// Laminar flame speed (m/s) of iso-octane/air at equivalence ratio `phi`, unburned temperature
/// `t_u` (K), pressure `p` (Pa) and diluent mole fraction `x_dil` (residual gas, [SE] Rhodes and
/// Keck 1985, SAE 850047).
///
/// Reference point φ = 1, 298 K, 1 atm, no dilution gives about 0.249 m/s.
pub fn laminar_flame_speed_isooctane(phi: f64, t_u: f64, p: f64, x_dil: f64) -> f64 {
    laminar_flame_speed_raw(phi, t_u, p, x_dil).max(MIN_LAMINAR_SPEED)
}

/// Same correlation without the floor: zero or negative when the dilution term
/// `1 − 2.06 x_dil^0.77` is (x_dil ≥ 0.39), i.e. when the diluted mixture cannot propagate a flame
/// according to the correlation (extrapolated beyond its fitted range).
pub fn laminar_flame_speed_raw(phi: f64, t_u: f64, p: f64, x_dil: f64) -> f64 {
    let phi = phi.clamp(0.6, 1.6);
    let x_dil = x_dil.clamp(0.0, 0.6);
    let dphi = phi - 1.0;

    let s_l0_cm = B_M + B_PHI * (phi - PHI_M) * (phi - PHI_M);
    let alpha = 2.18 - 0.8 * dphi;
    let beta = -0.16 + 0.22 * dphi;
    let s_l0 = s_l0_cm * 1e-2; // cm/s -> m/s
    let dilution = 1.0 - 2.06 * x_dil.powf(0.77);

    s_l0 * (t_u / T0).powf(alpha) * (p / P0).powf(beta) * dilution
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stoichiometric_reference_value() {
        // φ = 1, 298 K, 1 atm: S_L0 = 26.32 − 84.72·(0.13)² = 24.89 cm/s.
        let s = laminar_flame_speed_isooctane(1.0, 298.0, P0, 0.0);
        assert!((s - 0.2489).abs() < 5e-4, "s = {s}");
    }

    #[test]
    fn temperature_and_pressure_trends() {
        let base = laminar_flame_speed_isooctane(1.0, 298.0, P0, 0.0);
        // α = 2.18 at φ = 1: hotter mixture burns faster.
        assert!(laminar_flame_speed_isooctane(1.0, 400.0, P0, 0.0) > base);
        // β = −0.16 at φ = 1: higher pressure burns slower.
        assert!(laminar_flame_speed_isooctane(1.0, 298.0, 5.0 * P0, 0.0) < base);
    }

    #[test]
    fn dilution_reduces_speed_and_is_floored() {
        let base = laminar_flame_speed_isooctane(1.0, 400.0, P0, 0.0);
        let diluted = laminar_flame_speed_isooctane(1.0, 400.0, P0, 0.1);
        assert!(diluted < base);
        // Extreme dilution would make the factor negative: the floor keeps the speed positive.
        let extreme = laminar_flame_speed_isooctane(1.0, 298.0, P0, 0.6);
        assert!(extreme >= MIN_LAMINAR_SPEED);
    }

    #[test]
    fn richness_peak_is_near_phi_m() {
        let s_peak = laminar_flame_speed_isooctane(PHI_M, 298.0, P0, 0.0);
        let s_lean = laminar_flame_speed_isooctane(0.8, 298.0, P0, 0.0);
        let s_rich = laminar_flame_speed_isooctane(1.4, 298.0, P0, 0.0);
        assert!(s_peak > s_lean && s_peak > s_rich);
    }
}
