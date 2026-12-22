//! Turbulent entrainment and burning model of the flame front (architecture §5.2): Blizard and Keck
//! (1974, SAE 740191), Tabaczynski, Ferguson and Radhakrishnan (1977, SAE 770647), Heywood
//! (1988) §14.4.3 [SE].
//!
//! - Entrainment: `dm_e/dt = ρ_u A_f (u′ + S_L)`.
//! - Burning: `dm_b/dt = (m_e − m_b)/τ_b`, `τ_b = λ/S_L`.
//! - Turbulence: `u′ = C_u S̄_p (ρ_u/ρ_ref)^(1/3)` (rapid distortion, Heywood §8.2 [SE]);
//!   integral scale `l_T = C_l · H` [S]; Taylor microscale `λ = l_T (15/Re_T)^½`
//!   (Tennekes and Lumley 1972), `Re_T = u′ l_T / ν`.

/// Algebraic turbulence model parameters [SE].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TurbulenceModel {
    /// Rapid-distortion coefficient `C_u` on the mean piston speed (dimensionless).
    /// Default 0.5: gives `u′ ≈ 0.5 S̄_p` at TDC (Heywood §8.2, value to verify).
    pub c_u: f64,
    /// Integral length scale as a fraction of the chamber height `C_l` (dimensionless).
    /// Default 0.1 [S] (value to verify against Heywood §14.4.3 / Tabaczynski et al. 1977).
    pub c_l: f64,
}

impl Default for TurbulenceModel {
    fn default() -> Self {
        Self { c_u: 0.5, c_l: 0.1 }
    }
}

impl TurbulenceModel {
    /// Turbulence intensity `u′` (m/s) from the mean piston speed `mean_piston_speed` (m/s),
    /// unburned density `rho_u` and reference density `rho_ref` (kg/m³, typically the density at
    /// TDC so that `u′ = C_u S̄_p` there).
    pub fn u_prime(&self, mean_piston_speed: f64, rho_u: f64, rho_ref: f64) -> f64 {
        self.c_u * mean_piston_speed * (rho_u / rho_ref).cbrt()
    }

    /// Integral length scale `l_T` (m) for a chamber height `chamber_height` (m) [S].
    ///
    /// The scale is proportional to the chamber height and independent of density [S]; the
    /// density arguments are accepted so that callers can switch to a density-dependent law.
    pub fn integral_scale(&self, chamber_height: f64, rho_u: f64, rho_ref: f64) -> f64 {
        let _ = (rho_u, rho_ref);
        self.c_l * chamber_height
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

/// Inputs of the entrainment and burning rates for one time step.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EntrainmentInputs {
    /// Unburned gas density `ρ_u` (kg/m³).
    pub rho_u: f64,
    /// Free flame-front area `A_f` (m²), from `FlameTables::area`.
    pub flame_area: f64,
    /// Turbulence intensity `u′` (m/s).
    pub u_prime: f64,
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
    let dm_e = inp.rho_u * inp.flame_area * (inp.u_prime + inp.laminar_speed);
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
            u_prime: 2.0,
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
    fn turbulence_scaling() {
        let m = TurbulenceModel::default();
        // At TDC (ρ_u = ρ_ref) u′ = C_u · S̄_p.
        assert!((m.u_prime(10.0, 1.0, 1.0) - 5.0).abs() < 1e-12);
        // Denser unburned gas: (ρ_u/ρ_ref)^(1/3) factor.
        assert!((m.u_prime(10.0, 8.0, 1.0) - 10.0).abs() < 1e-12);
        assert!((m.integral_scale(0.1, 1.0, 1.0) - 0.01).abs() < 1e-15);
    }
}
