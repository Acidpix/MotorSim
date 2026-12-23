//! Primitive states with frozen per-cell EOS, conservative flux vectors and the HLLC Riemann solver
//! with passive lump transport (Toro 2009, ch. 10).
//!
//! Conserved vector order: `[ρ, ρu, E_tot, ρY_FUEL, ρY_BURNED]`, with `E_tot = ρ(a + u²/2) + p/(γ−1)`
//! per unit volume, where `a` is the per-cell energy offset of the frozen linear EOS (see the parent
//! module). All quantities SI.

/// Primitive state of one side of a face, with its frozen EOS.
#[derive(Debug, Clone, Copy)]
pub(super) struct Prim {
    /// Density, kg/m³.
    pub rho: f64,
    /// Velocity, m/s.
    pub u: f64,
    /// Pressure, Pa.
    pub p: f64,
    /// Mass fraction of fuel vapour (-).
    pub yf: f64,
    /// Mass fraction of burned gas (-).
    pub yb: f64,
    /// Frozen ratio of specific heats **[S]**.
    pub gamma: f64,
    /// Frozen absolute energy offset, J/kg: `e_abs = a + p/((γ−1)ρ)` **[S]**.
    pub a: f64,
}

impl Prim {
    /// Total absolute energy per unit volume, J/m³.
    pub fn etot(&self) -> f64 {
        self.rho * (self.a + 0.5 * self.u * self.u) + self.p / (self.gamma - 1.0)
    }

    /// Speed of sound, m/s.
    pub fn sound(&self) -> f64 {
        (self.gamma * self.p / self.rho).sqrt()
    }

    /// Conserved vector of this state.
    pub fn cons(&self) -> [f64; 5] {
        [self.rho, self.rho * self.u, self.etot(), self.rho * self.yf, self.rho * self.yb]
    }

    /// Physical flux in the x direction (per unit area), same ordering as [`Prim::cons`].
    pub fn flux(&self) -> [f64; 5] {
        let m = self.rho * self.u;
        [m, m * self.u + self.p, self.u * (self.etot() + self.p), m * self.yf, m * self.yb]
    }
}

/// Primitive state from a conserved vector, or `None` if density or pressure are not positive.
pub(super) fn prim_from_cons(c: &[f64; 5], gamma: f64, a: f64) -> Option<Prim> {
    let rho = c[0];
    if rho.is_nan() || rho <= 0.0 {
        return None;
    }
    let u = c[1] / rho;
    let p = (gamma - 1.0) * (c[2] - rho * (a + 0.5 * u * u));
    if p.is_nan() || p <= 0.0 || !p.is_finite() {
        return None;
    }
    Some(Prim { rho, u, p, yf: c[3] / rho, yb: c[4] / rho, gamma, a })
}

/// HLLC flux between left and right states, per unit area. Wave speeds: Einfeldt (1988) bounds with
/// Roe-averaged velocity and sound speed; contact speed from the Toro (2009, eq. 10.37) formula
/// (PVRS not used **[S]**). Species fluxes are the mass flux times the upwind lump fraction.
pub(super) fn hllc(l: &Prim, r: &Prim) -> [f64; 5] {
    let cl = l.sound();
    let cr = r.sound();
    let sql = l.rho.sqrt();
    let sqr = r.rho.sqrt();
    let inv = 1.0 / (sql + sqr);
    let ut = (sql * l.u + sqr * r.u) * inv;
    // Relative enthalpy (absolute offset removed) so that wave speeds ignore formation energies.
    let hl = (l.etot() + l.p) / l.rho - l.a;
    let hr = (r.etot() + r.p) / r.rho - r.a;
    let ht = (sql * hl + sqr * hr) * inv;
    let gt = 0.5 * (l.gamma + r.gamma);
    let ct = ((gt - 1.0) * (ht - 0.5 * ut * ut)).max(0.0).sqrt();
    let sl = (l.u - cl).min(ut - ct);
    let sr = (r.u + cr).max(ut + ct);

    if sl >= 0.0 {
        return l.flux();
    }
    if sr <= 0.0 {
        return r.flux();
    }
    let den = l.rho * (sl - l.u) - r.rho * (sr - r.u);
    let sm = (r.p - l.p + l.rho * l.u * (sl - l.u) - r.rho * r.u * (sr - r.u)) / den;
    if sm >= 0.0 {
        star(l, &l.flux(), sl, sm)
    } else {
        star(r, &r.flux(), sr, sm)
    }
}

/// Flux in the star region adjacent to side `k` (Toro 2009, eqs. 10.38–10.40).
fn star(k: &Prim, fk: &[f64; 5], sk: f64, sm: f64) -> [f64; 5] {
    let uk = k.cons();
    let fac = k.rho * (sk - k.u) / (sk - sm);
    let e_star = fac * (k.etot() / k.rho + (sm - k.u) * (sm + k.p / (k.rho * (sk - k.u))));
    let us = [fac, fac * sm, e_star, fac * k.yf, fac * k.yb];
    let mut f = [0.0; 5];
    for v in 0..5 {
        f[v] = fk[v] + sk * (us[v] - uk[v]);
    }
    // Passive lumps are transported with the upwind (contact-preserving) fraction.
    f[3] = f[0] * k.yf;
    f[4] = f[0] * k.yb;
    f
}

#[cfg(test)]
mod tests {
    use super::*;

    fn air(rho: f64, u: f64, p: f64) -> Prim {
        Prim { rho, u, p, yf: 0.0, yb: 0.0, gamma: 1.4, a: 0.0 }
    }

    #[test]
    fn uniform_state_gives_physical_flux() {
        let w = air(1.2, 10.0, 1e5);
        let f = hllc(&w, &w);
        let e = w.flux();
        for v in 0..5 {
            assert!((f[v] - e[v]).abs() < 1e-9 * e[v].abs().max(1.0));
        }
    }

    #[test]
    fn stationary_contact_has_no_mass_flux() {
        let l = Prim { yf: 0.3, ..air(1.0, 0.0, 1e5) };
        let r = Prim { yf: 0.0, ..air(0.5, 0.0, 1e5) };
        let f = hllc(&l, &r);
        assert!(f[0].abs() < 1e-12);
        assert!((f[1] - 1e5).abs() < 1e-7);
        assert!(f[2].abs() < 1e-7);
    }
}
