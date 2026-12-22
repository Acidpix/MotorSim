//! Compressible one-dimensional flow through an orifice (architecture §4.5, Heywood 1988 appendix C).
//!
//! The mass flow from a stagnation state `(p₀, T₀)` to a sink at `p_T` is, with `A = C_D A_R`
//! the effective flow area, `R` the specific gas constant and `γ` the ratio of specific heats:
//!
//! - subsonic (`p_T / p₀ > p*/p₀`): `ṁ = A p₀/√(R T₀) · (p_T/p₀)^(1/γ) · {2γ/(γ−1) [1 − (p_T/p₀)^((γ−1)/γ)]}^½`
//! - choked (`p_T / p₀ ≤ p*/p₀`): `ṁ = A p₀/√(R T₀) · √γ · (2/(γ+1))^((γ+1)/(2(γ−1)))`
//!
//! with `p*/p₀ = (2/(γ+1))^(γ/(γ−1))` (Heywood eq. C.5–C.8). Both branches are equal at the
//! critical ratio. The subsonic branch has an infinite slope `dṁ/dΔp` at `Δp = 0`, which is
//! regularised as described on [`mass_flow`] **[S]**.
//!
//! All functions take raw `f64` in SI units: `cd_area` in m², pressures in Pa, temperatures in K,
//! `r` in J/(kg·K), mass flow in kg/s.

/// Stagnation gas state, SI units.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GasState {
    /// Stagnation pressure (Pa).
    pub p: f64,
    /// Stagnation temperature (K).
    pub t: f64,
    /// Specific gas constant (J/(kg·K)).
    pub r: f64,
    /// Ratio of specific heats γ (−).
    pub gamma: f64,
}

/// Relative pressure difference `(p₀ − p_T)/p₀` below which the subsonic branch is replaced by a
/// linear branch through the origin, matched in value at the threshold **[S]**.
///
/// The exact subsonic law behaves as `sqrt(Δp)` near `Δp = 0`, so its slope is infinite there,
/// which makes implicit or stiff integrators unstable. A linear branch of 1 % pressure difference
/// keeps the slope finite; the flow error it introduces is below the scatter of the discharge
/// coefficients themselves (Heywood §6.3 quotes ±5 % or more).
const REGULARISATION_DP_REL: f64 = 0.01;

/// Critical pressure ratio `p*/p₀ = (2/(γ+1))^(γ/(γ−1))` (Heywood eq. C.7).
///
/// For air (`γ = 1.4`) this is about 0.528.
#[inline]
pub fn critical_pressure_ratio(gamma: f64) -> f64 {
    (2.0 / (gamma + 1.0)).powf(gamma / (gamma - 1.0))
}

/// Mass flow for a given flow shape factor, subsonic or choked, at pressure ratio `ratio = p_T/p₀`.
/// Returns `ṁ / (C_D A p₀/√(R T₀))`, the dimensionless part of the Heywood formula.
#[inline]
fn shape_factor(ratio: f64, gamma: f64) -> f64 {
    if ratio <= critical_pressure_ratio(gamma) {
        gamma.sqrt() * (2.0 / (gamma + 1.0)).powf((gamma + 1.0) / (2.0 * (gamma - 1.0)))
    } else {
        let term = 1.0 - ratio.powf((gamma - 1.0) / gamma);
        ratio.powf(1.0 / gamma) * (2.0 * gamma / (gamma - 1.0) * term).sqrt()
    }
}

/// Mass flow in kg/s from the stagnation state `up` to a sink at `p_down`, Heywood appendix C.
///
/// Returns 0 when `p_down ≥ up.p` (no flow towards the sink), and is non-negative otherwise.
/// Subsonic and choked regimes are selected from the pressure ratio. Near `Δp = 0`, with
/// `Δp_rel = (p₀ − p_T)/p₀ < 0.01`, the flow is linear in `Δp_rel` and matched in value at
/// `Δp_rel = 0.01` **[S]**. The result is continuous, monotonic in `p_down`, and has a finite slope.
pub fn mass_flow(cd_area: f64, up: &GasState, p_down: f64) -> f64 {
    if cd_area.is_nan() || cd_area <= 0.0 || up.p.is_nan() || up.p <= 0.0 || p_down >= up.p {
        return 0.0;
    }
    let ratio = (p_down / up.p).max(0.0);
    let base = cd_area * up.p / (up.r * up.t).sqrt();
    let dp_rel = 1.0 - ratio;
    if dp_rel >= REGULARISATION_DP_REL {
        base * shape_factor(ratio, up.gamma)
    } else {
        let ratio_th = 1.0 - REGULARISATION_DP_REL;
        base * shape_factor(ratio_th, up.gamma) * (dp_rel / REGULARISATION_DP_REL)
    }
}

/// Signed mass flow in kg/s between two states, positive when the flow goes from `a` to `b`.
///
/// The upstream state is always the higher-pressure side, so reverse flow (back-flow into the
/// cylinder during valve overlap) takes the stagnation properties of `b`. Antisymmetric by
/// construction: `signed_mass_flow(c, a, b) = −signed_mass_flow(c, b, a)`.
pub fn signed_mass_flow(cd_area: f64, a: &GasState, b: &GasState) -> f64 {
    if a.p >= b.p {
        mass_flow(cd_area, a, b.p)
    } else {
        -mass_flow(cd_area, b, a.p)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const AIR_GAMMA: f64 = 1.4;

    fn state(p: f64) -> GasState {
        GasState {
            p,
            t: 300.0,
            r: 287.0,
            gamma: AIR_GAMMA,
        }
    }

    #[test]
    fn critical_ratio_for_air() {
        // Heywood: 0.528 for gamma = 1.4.
        assert!((critical_pressure_ratio(1.4) - 0.5283).abs() < 1e-4);
    }

    #[test]
    fn continuity_at_critical_ratio() {
        let up = state(2.0e5);
        let crit = critical_pressure_ratio(AIR_GAMMA);
        let below = mass_flow(1e-4, &up, up.p * (crit - 1e-9));
        let above = mass_flow(1e-4, &up, up.p * (crit + 1e-9));
        assert!((below - above).abs() / below < 1e-6);
    }

    #[test]
    fn choked_value_matches_closed_form() {
        let (cd_a, up) = (5e-4, state(3.0e5));
        let g = AIR_GAMMA;
        let closed = cd_a * up.p / (up.r * up.t).sqrt()
            * g.sqrt()
            * (2.0 / (g + 1.0)).powf((g + 1.0) / (2.0 * (g - 1.0)));
        let got = mass_flow(cd_a, &up, 0.1 * up.p);
        assert!((got - closed).abs() / closed < 1e-12, "{got} vs {closed}");
        // Choked flow does not depend on the sink pressure.
        assert!((mass_flow(cd_a, &up, 0.3 * up.p) - closed).abs() / closed < 1e-12);
    }

    #[test]
    fn subsonic_value_matches_heywood_formula() {
        let (cd_a, up) = (5e-4, state(3.0e5));
        let g = AIR_GAMMA;
        let ratio: f64 = 0.8;
        let expected = cd_a * up.p / (up.r * up.t).sqrt()
            * ratio.powf(1.0 / g)
            * (2.0 * g / (g - 1.0) * (1.0 - ratio.powf((g - 1.0) / g))).sqrt();
        let got = mass_flow(cd_a, &up, ratio * up.p);
        assert!((got - expected).abs() / expected < 1e-12);
    }

    #[test]
    fn antisymmetry_of_signed_flow() {
        let a = state(2.0e5);
        let b = state(1.2e5);
        let fwd = signed_mass_flow(2e-4, &a, &b);
        let rev = signed_mass_flow(2e-4, &b, &a);
        assert!(fwd > 0.0);
        assert!((fwd + rev).abs() < 1e-15);
        assert_eq!(signed_mass_flow(2e-4, &a, &a), 0.0);
    }

    #[test]
    fn reverse_flow_uses_higher_pressure_upstream() {
        // Reverse flow from a low-temperature sink into a hot high-pressure side must take the
        // hot side's stagnation temperature.
        let hot = GasState {
            p: 2.0e5,
            t: 900.0,
            r: 287.0,
            gamma: AIR_GAMMA,
        };
        let cold = state(1.0e5);
        let back = signed_mass_flow(2e-4, &cold, &hot);
        let expected = -mass_flow(2e-4, &hot, cold.p);
        assert!((back - expected).abs() < 1e-15);
        assert!(back < 0.0);
    }

    #[test]
    fn monotonic_in_sink_pressure() {
        let up = state(2.5e5);
        let mut prev = f64::MAX;
        for k in 0..=400 {
            let p_down = up.p * (k as f64 / 400.0) * 0.9999;
            let m = mass_flow(1e-4, &up, p_down);
            assert!(m <= prev + 1e-18, "not monotonic at k={k}");
            assert!(m >= 0.0);
            prev = m;
        }
    }

    #[test]
    fn continuity_at_regularisation_threshold() {
        let up = state(1.5e5);
        let p_th = up.p * (1.0 - REGULARISATION_DP_REL);
        let below = mass_flow(1e-4, &up, p_th * (1.0 + 1e-12));
        let above = mass_flow(1e-4, &up, p_th * (1.0 - 1e-12));
        assert!((below - above).abs() / below < 1e-9);
        // Slope is finite and positive at zero pressure difference: linear branch.
        let eps = 1e-6 * up.p;
        let slope = mass_flow(1e-4, &up, up.p - eps) / eps;
        assert!(slope.is_finite() && slope > 0.0);
    }

    #[test]
    fn zero_for_no_pressure_difference() {
        let up = state(1e5);
        assert_eq!(mass_flow(1e-4, &up, 1e5), 0.0);
        assert_eq!(mass_flow(1e-4, &up, 2e5), 0.0);
        assert_eq!(mass_flow(0.0, &up, 5e4), 0.0);
    }
}
