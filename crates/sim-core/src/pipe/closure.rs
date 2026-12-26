//! Wall friction factors and gas-side heat transfer coefficients of the pipe (architecture §7.1).

use super::FrictionModel;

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
#[inline]
pub(crate) fn viscosity(t: f64) -> f64 {
    const MU_REF: f64 = 1.716e-5; // Pa·s, White 2006, Table 1-2
    const T_REF: f64 = 273.15; // K
    const S: f64 = 110.4; // K
    // Constants folded: MU_REF (T_REF+S) / T_REF^1.5 · T^1.5 / (T+S).
    MU_REF * (T_REF + S) / (T_REF * T_REF.sqrt()) * (t * t.sqrt()) / (t + S)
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

/// Closures of four cells at a time.
///
/// The transport properties are the Sutherland laws of [`crate::thermo::transport`] with `T^1.5` written
/// `T·√T`. The correlations are those of [`crate::thermal::convection`], arranged so as to need few
/// divisions and no `powf` (equal to round-off, see the tests).
pub(super) mod x4 {
    use super::RE_LAMINAR_LIMIT;
    use wide::{f64x4, CmpGt, CmpLt};

    const MU_REF: f64 = 1.716e-5; // Pa·s, White 2006, Table 1-2
    const K_REF: f64 = 0.0241; // W/(m·K), White 2006, Table 1-3
    const T_REF: f64 = 273.15; // K
    const S_MU: f64 = 110.4; // K
    const S_K: f64 = 194.0; // K

    #[inline(always)]
    fn k(x: f64) -> f64x4 {
        f64x4::splat(x)
    }

    /// Prandtl number `c_p μ / k`: the `T^1.5` factors cancel.
    #[inline(always)]
    pub(in crate::pipe) fn prandtl(cp: f64x4, t: f64x4) -> f64x4 {
        cp * k(MU_REF / K_REF * ((T_REF + S_MU) / (T_REF + S_K))) * (t + k(S_K)) / (t + k(S_MU))
    }

    /// Thermal conductivity, W/(m·K).
    #[inline(always)]
    pub(in crate::pipe) fn conductivity(t: f64x4) -> f64x4 {
        k(K_REF * (T_REF + S_K) / (T_REF * T_REF.sqrt())) * (t * t.sqrt()) / (t + k(S_K))
    }

    /// Reynolds number `ρ|u|D/μ` as a fraction `(num, den)`: with Sutherland's law
    /// `μ = C·T√T/(T + S)` it is `ρ|u|D (T + S) / (C·T√T)`.
    #[inline(always)]
    pub(in crate::pipe) fn reynolds_parts(rho_speed_d: f64x4, t: f64x4) -> (f64x4, f64x4) {
        (rho_speed_d * (t + k(S_MU)), k(MU_REF * (T_REF + S_MU) / (T_REF * T_REF.sqrt())) * (t * t.sqrt()))
    }

    /// [`super::blasius`] of the Reynolds number `num/den` (`den > 0`): `16/max(Re, 1)` below
    /// [`RE_LAMINAR_LIMIT`], else `0.0791 (den/num)^¼`.
    #[inline(always)]
    pub(in crate::pipe) fn blasius_parts(num: f64x4, den: f64x4) -> f64x4 {
        let inv_re = den / num;
        let laminar = k(16.0) * inv_re.cmp_lt(k(1.0)).blend(inv_re, k(1.0));
        let turbulent = k(0.0791) * inv_re.sqrt().sqrt();
        num.cmp_lt(k(RE_LAMINAR_LIMIT) * den).blend(laminar, turbulent)
    }

    /// `Pr^(−2/3)` by Newton iteration `z ← z (4 − x z³)/3` for `z = x^(−1/3)`, `x = Pr²`, from a linear seed
    /// good to a few percent around Pr = 0.7 (four iterations give full precision), with a `cbrt` fallback
    /// if the residual shows the seed was too far off (Pr far from the gas range).
    #[inline(always)]
    pub(in crate::pipe) fn pr_pow_m23(pr: f64x4) -> f64x4 {
        let x = pr * pr;
        let mut z = k(2.2) - k(1.3) * pr;
        for _ in 0..4 {
            z *= (k(4.0) - x * (z * z * z)) * k(1.0 / 3.0);
        }
        let good = (x * z * z * z - k(1.0)).abs().cmp_lt(k(1e-13));
        if good.all() {
            return z;
        }
        // Lane by lane: a cell never depends on its neighbours in the batch.
        good.blend(z, f64x4::new(pr.to_array().map(|p| p.cbrt().powi(-2))))
    }

    /// Colburn analogy `h = (f/2) ρ|u| c_p Pr^(−2/3)` (Colburn 1933) **[SE]**.
    #[inline(always)]
    pub(in crate::pipe) fn colburn_h(rho: f64x4, speed: f64x4, cp: f64x4, pr: f64x4, f: f64x4) -> f64x4 {
        rho * speed * cp * (k(0.5) * f * pr_pow_m23(pr))
    }

    // Coefficients of the three laws below: source code of OpenWAM (CMT, Universitat Politècnica de València),
    // `TTubo::CalculaCoeficientePeliculaInterior`, https://github.com/CMT-UPV/OpenWAM.

    /// `h` of [`super::super::WallHeatModel::IntakeFlow`], W/(m²·K).
    #[inline(always)]
    pub(in crate::pipe) fn intake_h(re: f64x4, t: f64x4, inv_d: f64x4) -> f64x4 {
        let root = re.sqrt();
        k(0.0694) * root * root.sqrt() * conductivity(t) * inv_d
    }

    /// `h` of [`super::super::WallHeatModel::ExhaustPort`], W/(m²·K). The two powers are merged into one exponential.
    #[inline(always)]
    pub(in crate::pipe) fn exhaust_port_h(re: f64x4, pr: f64x4, t: f64x4, t_wall: f64x4, inv_d: f64x4) -> f64x4 {
        // μ/μ_wall with Sutherland's law, μ ∝ T√T/(T + S).
        let r = t / t_wall;
        let visc = r * r.sqrt() * (t_wall + k(S_MU)) / (t + k(S_MU));
        let nu = k(0.1) * pr * (k(0.8) * re.max(k(1e-300)).ln() + k(0.14) * visc.ln()).exp();
        re.cmp_gt(k(0.0)).blend(nu, k(0.0)) * conductivity(t) * inv_d
    }

    /// `h` of [`super::super::WallHeatModel::ExhaustPipe`] far from the valves, W/(m²·K).
    #[inline(always)]
    pub(in crate::pipe) fn exhaust_pipe_h(re: f64x4, t: f64x4, inv_d: f64x4) -> f64x4 {
        let nu = k(1.6) * (k(0.4) * re.max(k(1e-300)).ln()).exp();
        re.cmp_gt(k(0.0)).blend(nu, k(0.0)) * conductivity(t) * inv_d
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::thermo::transport;

    fn all(f: impl Fn(wide::f64x4) -> wide::f64x4, x: f64) -> f64 {
        let v = f(wide::f64x4::splat(x)).to_array();
        assert!(v.iter().all(|a| a.to_bits() == v[0].to_bits()));
        v[0]
    }

    fn rel(a: f64, b: f64) -> f64 {
        ((a - b) / b).abs()
    }

    #[test]
    fn engine_laws_match_their_formulas() {
        use crate::thermal::convection::{dittus_boelter, nusselt_to_h};
        use wide::f64x4;
        let k = f64x4::splat;
        for (re, pr, tw, tg) in [(1e3_f64, 0.7, 300.0, 600.0), (5e4, 0.75, 800.0, 600.0), (3e6, 0.68, 500.0, 1200.0)] {
            let h = |nu: f64| nusselt_to_h(nu, transport::air_conductivity(tg), 0.04);
            let one = |v: f64x4| v.to_array()[2];
            let inv_d = k(1.0 / 0.04);
            let port = h(0.1 * re.powf(0.8) * pr * (viscosity(tg) / viscosity(tw)).powf(0.14));
            // The logarithm of `wide` is good to 5e-14 per power of two of its argument.
            assert!(rel(one(x4::exhaust_port_h(k(re), k(pr), k(tg), k(tw), inv_d)), port) < 1e-12);
            assert!(rel(one(x4::intake_h(k(re), k(tg), inv_d)), h(0.0694 * re.powf(0.75))) < 1e-12);
            assert!(rel(one(x4::exhaust_pipe_h(k(re), k(tg), inv_d)), h(1.6 * re.powf(0.4))) < 1e-12);
        }
        // Against a smooth pipe (Dittus-Boelter): the exhaust port exchanges about 3.5 times more.
        let smooth = nusselt_to_h(dittus_boelter(3e4, 0.7, false), transport::air_conductivity(900.0), 0.04);
        let ratio = x4::exhaust_port_h(k(3e4), k(0.7), k(900.0), k(500.0), k(25.0)).to_array()[0] / smooth;
        assert!((3.0..4.0).contains(&ratio), "{ratio}");
        for zero in [x4::exhaust_port_h(k(0.0), k(0.7), k(300.0), k(400.0), k(25.0)), x4::intake_h(k(0.0), k(300.0), k(25.0)), x4::exhaust_pipe_h(k(0.0), k(300.0), k(25.0))] {
            assert_eq!(zero.to_array(), [0.0; 4]);
        }
    }

    #[test]
    fn pr_power_matches_cbrt() {
        for pr in [0.05_f64, 0.3, 0.55, 0.65, 0.7, 0.72, 0.8, 0.9, 1.0, 1.3, 2.0, 7.0] {
            let c = pr.cbrt();
            assert!(rel(all(x4::pr_pow_m23, pr), 1.0 / (c * c)) < 1e-12, "{pr}");
        }
    }

    #[test]
    fn friction_factor_of_a_fraction_matches_blasius() {
        use wide::f64x4;
        for (num, den) in [(0.0, 1.0), (5.0, 1.0), (2299.0, 1.0), (2301.0, 1.0), (1e5, 3.0), (3e6, 1.0)] {
            let re: f64 = num / den;
            assert!(rel(all(|n| x4::blasius_parts(n, f64x4::splat(den)), num), blasius(re)) < 1e-14, "{re}");
        }
    }

    #[test]
    fn fast_properties_match_transport_module() {
        use wide::f64x4;
        for t in [200.0, 300.0, 650.0, 1200.0, 2400.0] {
            assert!(rel(viscosity(t), transport::air_viscosity(t)) < 1e-13);
            assert!(rel(all(x4::conductivity, t), transport::air_conductivity(t)) < 1e-13);
            assert!(rel(all(|t| x4::prandtl(f64x4::splat(1100.0), t), t), transport::prandtl(1100.0, t)) < 1e-13);
            let (num, den) = x4::reynolds_parts(f64x4::splat(3.7), f64x4::splat(t));
            assert!(rel((num / den).to_array()[1], 3.7 / transport::air_viscosity(t)) < 1e-13);
        }
        for re in [10.0, 3000.0, 5e4, 2e6] {
            let exact = if re < RE_LAMINAR_LIMIT { 16.0 / re } else { 0.0791 * re.powf(-0.25) };
            assert!(rel(blasius(re), exact) < 1e-14);
        }
    }
}
