//! Transport properties of air-like gases (viscosity, thermal conductivity).
//!
//! Burned gas and fuel vapour are approximated by air transport properties **[S]**: in the
//! correlations that use them (Reynolds numbers in turbulence and heat transfer models) the
//! difference is within the scatter of those correlations.

/// Dynamic viscosity of air, Sutherland's law.
///
/// μ = μ_ref (T/T_ref)^(3/2) (T_ref + S)/(T + S) with μ_ref = 1.716e-5 Pa·s, T_ref = 273.15 K,
/// S = 110.4 K (F.M. White, *Viscous Fluid Flow*, 3rd ed., 2006, Table 1-2). Returns Pa·s.
#[inline]
pub fn air_viscosity(t: f64) -> f64 {
    const MU_REF: f64 = 1.716e-5; // Pa·s, White 2006, Table 1-2
    const T_REF: f64 = 273.15; // K
    const S: f64 = 110.4; // K, Sutherland constant for air, White 2006
    MU_REF * (t / T_REF).powf(1.5) * (T_REF + S) / (t + S)
}

/// Thermal conductivity of air, Sutherland-type law.
///
/// k = k_ref (T/T_ref)^(3/2) (T_ref + S)/(T + S) with k_ref = 0.0241 W/(m·K), T_ref = 273.15 K,
/// S = 194 K (F.M. White, *Viscous Fluid Flow*, 3rd ed., 2006, Table 1-3). Returns W/(m·K).
#[inline]
pub fn air_conductivity(t: f64) -> f64 {
    const K_REF: f64 = 0.0241; // W/(m·K), White 2006, Table 1-3
    const T_REF: f64 = 273.15; // K
    const S: f64 = 194.0; // K, White 2006, Table 1-3
    K_REF * (t / T_REF).powf(1.5) * (T_REF + S) / (t + S)
}

/// Prandtl number Pr = c_p μ / k for a gas of specific heat `cp` (J/(kg·K)) at temperature `t` (K).
#[inline]
pub fn prandtl(cp: f64, t: f64) -> f64 {
    cp * air_viscosity(t) / air_conductivity(t)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn air_at_300k_matches_tables() {
        // Incropera et al. 2011, Table A.4, air at 300 K: μ = 184.6e-7 Pa·s, k = 26.3e-3 W/(m·K), Pr = 0.707.
        assert!((air_viscosity(300.0) - 184.6e-7).abs() / 184.6e-7 < 0.01);
        assert!((air_conductivity(300.0) - 26.3e-3).abs() / 26.3e-3 < 0.02);
        assert!((prandtl(1007.0, 300.0) - 0.707).abs() < 0.02);
    }
}
