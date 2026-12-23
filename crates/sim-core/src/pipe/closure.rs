//! Wall friction factors and gas-side heat transfer coefficients of the pipe (architecture §7.1).

use super::{FrictionModel, WallHeatModel};
use crate::thermal::convection::nusselt_to_h;

/// Reynolds number below which the flow is treated as laminar **[S]** (pipe transition, Incropera 2011 §8.4).
pub(super) const RE_LAMINAR_LIMIT: f64 = 2300.0;

/// Blasius (1913) Fanning friction factor, `f = 0.0791 Re^−0.25` for turbulent flow, `16/Re` below
/// [`RE_LAMINAR_LIMIT`] (Winterbone and Pearson 2000, §2.4). Valid roughly for 4·10³ ≤ Re ≤ 10⁵ **[SE]**.
pub(super) fn blasius(re: f64) -> f64 {
    if re < RE_LAMINAR_LIMIT {
        16.0 / re.max(1.0)
    } else {
        // Re^−0.25 as two square roots (equal to `powf(-0.25)` to round-off, several times cheaper).
        0.0791 / re.sqrt().sqrt()
    }
}

/// Sutherland viscosity of air, Pa·s: the law of `thermo::transport::air_viscosity` with `T^1.5` written
/// as `T·√T` (round-off identical, no `powf`).
#[cfg(test)]
#[inline]
pub(super) fn viscosity(t: f64) -> f64 {
    const MU_REF: f64 = 1.716e-5; // Pa·s, White 2006, Table 1-2
    const T_REF: f64 = 273.15; // K
    const S: f64 = 110.4; // K
    // Constants folded: MU_REF (T_REF+S) / T_REF^1.5 · T^1.5 / (T+S).
    MU_REF * (T_REF + S) / (T_REF * T_REF.sqrt()) * (t * t.sqrt()) / (t + S)
}

/// Thermal conductivity of air, W/(m·K): `thermo::transport::air_conductivity` without `powf`.
#[inline]
pub(super) fn conductivity(t: f64) -> f64 {
    const K_REF: f64 = 0.0241; // W/(m·K), White 2006, Table 1-3
    const T_REF: f64 = 273.15; // K
    const S: f64 = 194.0; // K
    K_REF * (T_REF + S) / (T_REF * T_REF.sqrt()) * (t * t.sqrt()) / (t + S)
}

/// Prandtl number `c_p μ / k` of the air-like gas: the `T^1.5` factors cancel, so no `powf` is needed
/// (equal to `thermo::transport::prandtl` to round-off).
#[inline]
pub(super) fn prandtl(cp: f64, t: f64) -> f64 {
    const MU_REF: f64 = 1.716e-5;
    const K_REF: f64 = 0.0241;
    const S_MU: f64 = 110.4;
    const S_K: f64 = 194.0;
    cp * (MU_REF / K_REF) * (t + S_K) / (t + S_MU) * ((273.15 + S_MU) / (273.15 + S_K))
}

/// Reynolds number `ρ|u|D/μ` as a fraction `(num, den)` (one square root, no division): with Sutherland's
/// law μ = MU_REF (T_REF+S)/(T_REF √T_REF) · T√T / (T + S) it is `ρ|u|D (T + S) / (C · T√T)`.
#[inline]
pub(super) fn reynolds_parts(rho_speed_d: f64, t: f64) -> (f64, f64) {
    const MU_REF: f64 = 1.716e-5;
    const T_REF: f64 = 273.15;
    const S: f64 = 110.4;
    (rho_speed_d * (t + S), MU_REF * (T_REF + S) / (T_REF * T_REF.sqrt()) * (t * t.sqrt()))
}

/// [`blasius`] of the Reynolds number `num/den` (`den > 0`) with a single division: `16/max(Re, 1)` below
/// [`RE_LAMINAR_LIMIT`], else `0.0791 (den/num)^¼`.
#[inline]
pub(super) fn blasius_parts(num: f64, den: f64) -> f64 {
    let inv_re = den / num;
    if num < RE_LAMINAR_LIMIT * den {
        16.0 * if inv_re < 1.0 { inv_re } else { 1.0 }
    } else {
        0.0791 * inv_re.sqrt().sqrt()
    }
}

/// `Pr^(−2/3)` without `cbrt`: Newton iteration `z ← z (4 − x z³)/3` for `z = x^(−1/3)`, `x = Pr²`, from a
/// linear seed good to a few percent around Pr = 0.7 (four iterations give full precision), with a `cbrt`
/// fallback if the residual shows the seed was too far off (Pr far from the gas range).
#[inline]
pub(super) fn pr_pow_m23(pr: f64) -> f64 {
    let x = pr * pr;
    let mut z = 2.2 - 1.3 * pr;
    for _ in 0..4 {
        let z3 = z * z * z;
        z *= (4.0 - x * z3) * (1.0 / 3.0);
    }
    let res = x * z * z * z - 1.0;
    if res.abs() < 1e-13 {
        z
    } else {
        let c = pr.cbrt();
        1.0 / (c * c)
    }
}

/// Colburn analogy `h = (f/2) ρ|u| c_p Pr^(−2/3)` (Colburn 1933) **[SE]**.
#[inline]
pub(super) fn colburn_h(rho: f64, speed: f64, cp: f64, pr: f64, f: f64) -> f64 {
    rho * speed * cp * (0.5 * f * pr_pow_m23(pr))
}

/// Fanning friction factor of the selected model; zero for [`FrictionModel::Inviscid`].
/// Haaland (1983): `1/√f_D = −1.8 log10[(ε/D/3.7)^1.11 + 6.9/Re]`, Fanning `f = f_D/4` **[SE]**.
pub(super) fn fanning_friction(model: &FrictionModel, re: f64, d: f64) -> f64 {
    match *model {
        FrictionModel::Inviscid => 0.0,
        FrictionModel::Blasius => blasius(re),
        FrictionModel::Haaland { roughness } => {
            if re < RE_LAMINAR_LIMIT {
                16.0 / re.max(1.0)
            } else {
                let term = (roughness / d / 3.7).powf(1.11) + 6.9 / re;
                let x = -1.8 * term.log10();
                0.25 / (x * x)
            }
        }
    }
}

/// Local gas state needed by the gas-side heat transfer models.
pub(super) struct GasSide {
    /// Density, kg/m³.
    pub rho: f64,
    /// Speed magnitude, m/s.
    pub speed: f64,
    /// Local diameter, m.
    pub d: f64,
    /// Reynolds number based on `d` (-).
    pub re: f64,
    /// Specific heat at constant pressure, J/(kg·K).
    pub cp: f64,
    /// Prandtl number (-).
    pub pr: f64,
    /// Thermal conductivity of the gas, W/(m·K).
    pub k: f64,
    /// Fanning friction factor used by the Colburn analogy (-).
    pub f: f64,
    /// Gas temperature, K.
    pub t_gas: f64,
}

/// Gas-side convective coefficient h, W/(m²·K) (architecture §6.4, §7.1).
pub(super) fn gas_side_h(model: &WallHeatModel, g: &GasSide, t_wall: f64) -> f64 {
    match *model {
        WallHeatModel::Adiabatic => 0.0,
        WallHeatModel::Constant { h } => h,
        // Colburn analogy h = (f/2) ρ|u| c_p Pr^−2/3 (Colburn 1933) [SE]; the constants are those of
        // `thermal::convection::colburn_h`.
        // Pr^(−2/3) is evaluated as 1/∛Pr² (no `powf`).
        WallHeatModel::Colburn => {
            colburn_h(g.rho, g.speed, g.cp, g.pr, g.f)
        }
        // STAND-IN [SE], to verify: the Caton and Heywood (1981, Int. J. Heat Mass Transfer 24) port
        // correlation could not be checked against the primary source; Dittus-Boelter (Incropera 2011,
        // eq. 8.60, heated/cooled exponent) is used instead, with the same Nu k/D conversion.
        WallHeatModel::CatonHeywood => {
            if g.re <= 0.0 {
                0.0
            } else {
                // Same as `nusselt_to_h(dittus_boelter(..))` (Nu = 0.023 Re^0.8 Pr^n, n = 0.4 heating / 0.3 cooling
                // the fluid): the two powers are merged into one `exp` of a sum of logarithms (≈2× cheaper
                // than two `powf`, equal to round-off).
                let n = if t_wall > g.t_gas { 0.4 } else { 0.3 };
                nusselt_to_h(0.023 * (0.8 * g.re.ln() + n * g.pr.ln()).exp(), g.k, g.d)
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::thermo::transport;

    #[test]
    fn caton_heywood_matches_dittus_boelter() {
        use crate::thermal::convection::dittus_boelter;
        for (re, pr, tw, tg) in [(1e3, 0.7, 300.0, 600.0), (5e4, 0.75, 800.0, 600.0), (3e6, 0.68, 500.0, 1200.0)] {
            let g = GasSide { rho: 1.0, speed: 1.0, d: 0.04, re, cp: 1100.0, pr, k: 0.05, f: 0.0, t_gas: tg };
            let h = gas_side_h(&WallHeatModel::CatonHeywood, &g, tw);
            let exact = nusselt_to_h(dittus_boelter(re, pr, tw > tg), 0.05, 0.04);
            assert!(((h - exact) / exact).abs() < 1e-13);
        }
    }

    #[test]
    fn pr_power_matches_cbrt() {
        for pr in [0.05_f64, 0.3, 0.55, 0.65, 0.7, 0.72, 0.8, 0.9, 1.0, 1.3, 2.0, 7.0] {
            let c = pr.cbrt();
            let exact = 1.0 / (c * c);
            assert!(((pr_pow_m23(pr) - exact) / exact).abs() < 1e-12, "{pr}");
        }
    }

    #[test]
    fn reynolds_parts_match_viscosity() {
        for t in [200.0, 300.0, 650.0, 1200.0, 2400.0] {
            let x = 3.7;
            let (num, den) = reynolds_parts(x, t);
            assert!((num / den - x / viscosity(t)).abs() / (x / viscosity(t)) < 1e-13);
        }
        for (num, den) in [(0.0, 1.0), (5.0, 1.0), (2299.0, 1.0), (2301.0, 1.0), (1e5, 3.0), (3e6, 1.0)] {
            let re: f64 = num / den;
            assert!(((blasius_parts(num, den) - blasius(re)) / blasius(re)).abs() < 1e-14, "{re}");
        }
    }

    #[test]
    fn fast_properties_match_transport_module() {
        for t in [200.0, 300.0, 650.0, 1200.0, 2400.0] {
            let rel = |a: f64, b: f64| ((a - b) / b).abs();
            assert!(rel(viscosity(t), transport::air_viscosity(t)) < 1e-13);
            assert!(rel(conductivity(t), transport::air_conductivity(t)) < 1e-13);
            assert!(rel(prandtl(1100.0, t), transport::prandtl(1100.0, t)) < 1e-13);
        }
        for re in [10.0, 3000.0, 5e4, 2e6] {
            let exact = if re < RE_LAMINAR_LIMIT { 16.0 / re } else { 0.0791 * re.powf(-0.25) };
            assert!(((blasius(re) - exact) / exact).abs() < 1e-14);
        }
    }
}
