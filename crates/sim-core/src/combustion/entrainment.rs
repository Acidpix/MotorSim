//! Turbulent entrainment and burning model of the flame front (architecture §5.2): Blizard and Keck
//! (1974, SAE 740191), Tabaczynski, Ferguson and Radhakrishnan (1977, SAE 770647), Heywood
//! (1988) §14.4.3 [SE].
//!
//! - Entrainment: `dm_e/dt = ρ_u A_f (U_t + S_L)`, with the turbulent flame speed `U_t` of [`turbulent_flame_speed`]
//!   instead of the bare `u′` of the original model: it also depends on the mixture.
//! - Burning: `dm_b/dt = (m_e − m_b)/τ_b`, `τ_b = λ/S_L`.
//! - Turbulence: `u′ = C_u S̄_p (ρ_u/ρ_ref)^(1/3)` (rapid distortion, Heywood §8.2 [SE]);
//!   integral scale `l_T` of [`integral_scale`]; Taylor microscale `λ = l_T (15/Re_T)^½`
//!   (Tennekes and Lumley 1972), `Re_T = u′ l_T / ν`.

/// Algebraic turbulence model parameters [SE].
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct TurbulenceModel {
    /// Rapid-distortion coefficient `C_u` on the mean piston speed (dimensionless).
    /// Default 0.5: gives `u′ ≈ 0.5 S̄_p` at TDC, as measured without swirl: 0.45 to 0.6 from low to high speed
    /// (SAE 860023).
    pub c_u: f64,
}

impl Default for TurbulenceModel {
    fn default() -> Self {
        Self { c_u: 0.5 }
    }
}

impl TurbulenceModel {
    /// Turbulence intensity `u′` (m/s) from the mean piston speed `mean_piston_speed` (m/s),
    /// unburned density `rho_u` and reference density `rho_ref` (kg/m³, typically the density at
    /// TDC so that `u′ = C_u S̄_p` there).
    pub fn u_prime(&self, mean_piston_speed: f64, rho_u: f64, rho_ref: f64) -> f64 {
        self.c_u * mean_piston_speed * (rho_u / rho_ref).cbrt()
    }

    /// Taylor microscale `λ = l_T (15/Re_T)^½` (m), Tennekes and Lumley (1972), with
    /// `Re_T = u′ l_T / ν`. Returns 0 when there is no turbulence (`Re_T ≤ 0`), which makes the
    /// burning time zero (instant burning of the entrained mass).
    pub fn taylor_microscale(l_t: f64, u_prime: f64, kinematic_viscosity: f64) -> f64 {
        let re_t = u_prime * l_t / kinematic_viscosity;
        if re_t <= 0.0 {
            0.0
        } else {
            l_t * (15.0 / re_t).sqrt()
        }
    }
}

/// Integral length scale of the turbulence (m) in a chamber of mean height `height` and bore `bore` (m): one fifth of the
/// height, the smallest value measured near TDC (two-point LDV: Fraser, Felton and Bracco 1986, SAE 860021), and at
/// most one tenth of the bore when the piston is far **[S]**.
pub fn integral_scale(height: f64, bore: f64) -> f64 {
    0.2 * height.min(0.5 * bore)
}

/// Leading constant of the turbulent flame speed. Published values: 0.52 (best fit of stirred-bomb measurements of many
/// fuels, Zimont and Lipatnikov 1995), 0.6 to 0.7 (direct injection engine) and 0.84 (port injection engine), all in
/// R. Schulz, Diss. ETH 17477, 2007, §4.3.1 and §7.3.1. 0.84 gives the smallest error on the 1750 rpm points of the
/// engine measured by the EPA (architecture §39) **[identified]**, together with [`TURBULENT_PRANDTL`].
pub const ZIMONT_CONSTANT: f64 = 0.84;

/// Turbulent flame speed (m/s) of Zimont and Lipatnikov **[SE]**: `U_t = A u′^¾ S_L^½ a^−¼ l_t^¼`, with the thermal
/// diffusivity of the unburned gas `a = ν/Pr`, `Pr = 0.7`, and `l_t = k^{3/2}/ε = 1.5^{3/2} l_T` (same source, eqs. 4.17
/// and 4.21; here `ε = u′³/l_T`).
///
/// `l_t`: integral scale of [`integral_scale`], m. `viscosity`: kinematic viscosity of the unburned gas, m²/s.
pub fn turbulent_flame_speed(constant: f64, u_prime: f64, laminar_speed: f64, l_t: f64, viscosity: f64) -> f64 {
    let diffusivity = viscosity / 0.7;
    // A √(S_L) (u′³ l/a)^¼, without the three calls to powf.
    let scale = 1.5f64.powf(1.5) * l_t;
    constant * laminar_speed.max(0.0).sqrt() * (u_prime.max(0.0).powi(3) * scale / diffusivity).sqrt().sqrt()
}

/// Turbulent Prandtl number of [`development_time`]. Published: 1.0, then 0.3 to 0.9, in the engine simulations of C. Huang; 0.3
/// in the validation of the same model by E. Yasari (Chalmers, licentiate thesis, 2013). 0.3 is the value that agrees best
/// with the measured consumption at part load, where the spark comes early **[identified]**.
pub const TURBULENT_PRANDTL: f64 = 0.3;

/// Time scale of the development of a turbulent flame after the spark (s): Lagrangian time scale of the turbulence
/// `τ_L = D_t/u′²`, with `D_t = C_μ k²/(Pr_t ε)`, `C_μ = 0.09` (flame speed closure of Lipatnikov and Chomiak 1997, SAE
/// 972993, as given by C. Huang, Chalmers thesis 2014, eqs. 4.22 to 4.24); here `k = 3/2 u′²` and `ε = u′³/l_T`.
pub fn development_time(prandtl: f64, u_prime: f64, l_t: f64) -> f64 {
    0.09 * 2.25 / prandtl * l_t / u_prime.max(1e-3)
}

/// Share of the fully developed turbulent flame speed reached at the age `s = ∫dt/τ_L` after the spark (same source,
/// eq. 4.23): `[1 − (1 − e^−s)/s]^½`. The spark leaves a smooth kernel, wrinkled little by little by the turbulence.
pub fn development_factor(s: f64) -> f64 {
    if s < 1e-3 {
        return (0.5 * s.max(0.0)).sqrt();
    }
    (1.0 + (-s).exp_m1() / s).sqrt()
}

/// Inputs of the entrainment and burning rates for one time step.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EntrainmentInputs {
    /// Unburned gas density `ρ_u` (kg/m³).
    pub rho_u: f64,
    /// Free flame-front area `A_f` (m²), from `FlameTables::area`.
    pub flame_area: f64,
    /// Turbulent flame speed `U_t` (m/s).
    pub turbulent_speed: f64,
    /// Laminar flame speed `S_L` (m/s).
    pub laminar_speed: f64,
    /// Taylor microscale `λ` (m).
    pub taylor_microscale: f64,
}

/// Entrainment and burning rates `(dm_e/dt, dm_b/dt)` in kg/s.
///
/// `m_e` is the entrained (unburned mass that has passed the front) and `m_b` the burned mass,
/// both in kg. With no flame area there is no entrainment; with `m_e = m_b` there is no burning;
/// with `S_L = 0` the burning rate is zero (the burning time is infinite).
pub fn entrainment_rates(m_e: f64, m_b: f64, inp: &EntrainmentInputs) -> (f64, f64) {
    let dm_e = inp.rho_u * inp.flame_area * (inp.turbulent_speed + inp.laminar_speed);
    let dm_b = if inp.laminar_speed > 0.0 {
        let tau_b = inp.taylor_microscale / inp.laminar_speed;
        if tau_b > 0.0 { (m_e - m_b) / tau_b } else { m_e - m_b }
    } else {
        0.0
    };
    (dm_e, dm_b)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn inputs() -> EntrainmentInputs {
        EntrainmentInputs {
            rho_u: 1.2,
            flame_area: 4e-3,
            turbulent_speed: 2.0,
            laminar_speed: 0.25,
            taylor_microscale: 1e-4,
        }
    }

    #[test]
    fn no_area_no_entrainment() {
        let mut inp = inputs();
        inp.flame_area = 0.0;
        let (dm_e, _) = entrainment_rates(1e-4, 0.0, &inp);
        assert_eq!(dm_e, 0.0);
    }

    #[test]
    fn equal_masses_no_burning() {
        let (_, dm_b) = entrainment_rates(2e-4, 2e-4, &inputs());
        assert_eq!(dm_b, 0.0);
    }

    #[test]
    fn entrainment_formula() {
        let inp = inputs();
        let (dm_e, dm_b) = entrainment_rates(1e-4, 0.0, &inp);
        assert!((dm_e - 1.2 * 4e-3 * (2.0 + 0.25)).abs() < 1e-15);
        // τ_b = λ / S_L = 1e-4 / 0.25 = 4e-4 s.
        assert!((dm_b - 1e-4 / 4e-4).abs() < 1e-12);
    }

    /// Full load near TDC (u′ = 2.8 m/s, S_L = 1 m/s, l_T = 1.5 mm, ν = 2.8e-6 m²/s): 9.3 m/s for a fully developed
    /// flame, a third more than the 6.9 m/s of the correlation of Bradley et al. 1992 (same source, eq. 4.25:
    /// `1.5336 u′^0.55 S_L^0.6 (l_T/ν)^0.15`, Le = 1); a flame that still develops is slower ([`development_factor`]).
    #[test]
    fn turbulent_speed_agrees_with_another_correlation() {
        let (u, s, l, nu) = (2.8, 1.0, 1.5e-3, 2.8e-6);
        let z = turbulent_flame_speed(ZIMONT_CONSTANT, u, s, l, nu);
        assert!((z - 9.32).abs() < 0.05, "{z}");
        let b = 1.5336 * f64::powf(u, 0.55) * f64::powf(s, 0.6) * (l / nu).powf(0.15);
        assert!((z / b - 1.0).abs() < 0.4, "{z} vs {b}");
        // Slower mixture: proportional to the root of its laminar speed.
        assert!((turbulent_flame_speed(ZIMONT_CONSTANT, u, 0.25, l, nu) / z - 0.5).abs() < 1e-12);
        assert_eq!(turbulent_flame_speed(ZIMONT_CONSTANT, 0.0, s, l, nu), 0.0);
    }

    #[test]
    fn burn_time_formula() {
        let l_t = 5e-3;
        let u = 2.0;
        let nu = 1.5e-5;
        let re = u * l_t / nu;
        let lambda = TurbulenceModel::taylor_microscale(l_t, u, nu);
        assert!((lambda - l_t * (15.0 / re).sqrt()).abs() < 1e-15);
        assert_eq!(TurbulenceModel::taylor_microscale(l_t, 0.0, nu), 0.0);
    }

    #[test]
    fn flame_develops_after_the_spark() {
        assert_eq!(development_factor(0.0), 0.0);
        // Continuous across the series used near zero.
        assert!((development_factor(0.999e-3) / development_factor(1.001e-3) - 1.0).abs() < 2e-3);
        assert!((development_factor(1.0) - (-1.0f64).exp().sqrt()).abs() < 1e-12);
        assert!((1.0 - development_factor(100.0) - 0.005).abs() < 1e-4);
        // 3 m/s and 3 mm, turbulent Prandtl number of 1: 0.2 ms.
        assert!((development_time(1.0, 3.0, 3e-3) - 2.025e-4).abs() < 1e-12);
    }

    #[test]
    fn turbulence_scaling() {
        let m = TurbulenceModel::default();
        // At TDC (ρ_u = ρ_ref) u′ = C_u · S̄_p.
        assert!((m.u_prime(10.0, 1.0, 1.0) - 5.0).abs() < 1e-12);
        // Denser unburned gas: (ρ_u/ρ_ref)^(1/3) factor.
        assert!((m.u_prime(10.0, 8.0, 1.0) - 10.0).abs() < 1e-12);
        // Length scale: a fifth of the height near TDC, a tenth of the bore with the piston down.
        assert!((integral_scale(0.0075, 0.086) - 0.0015).abs() < 1e-15);
        assert!((integral_scale(0.1, 0.086) - 0.0086).abs() < 1e-15);
    }
}
