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

    /// Physical flux in the x direction (per unit area), same ordering as [`Prim::cons`].
    #[cfg(test)]
    pub fn flux(&self) -> [f64; 5] {
        self.flux_with(self.etot())
    }

    /// [`Prim::flux`] with the total energy `e` (= [`Prim::etot`]) already known.
    #[inline]
    pub fn flux_with(&self, e: f64) -> [f64; 5] {
        let m = self.rho * self.u;
        [m, m * self.u + self.p, self.u * (e + self.p), m * self.yf, m * self.yb]
    }
}

/// HLLC flux between left and right states, per unit area. Wave speeds: Einfeldt (1988) bounds with
/// Roe-averaged velocity and sound speed; contact speed from the Toro (2009, eq. 10.37) formula
/// (PVRS not used **[S]**). Species fluxes are the mass flux times the upwind lump fraction.
pub(super) fn hllc(l: &Prim, r: &Prim) -> [f64; 5] {
    // Total energy per volume of both sides, computed once and shared by the wave speeds and fluxes.
    let el = l.etot();
    let er = r.etot();
    let inv_rl = 1.0 / l.rho;
    let inv_rr = 1.0 / r.rho;
    let cl = (l.gamma * l.p * inv_rl).sqrt();
    let cr = (r.gamma * r.p * inv_rr).sqrt();
    let sql = l.rho.sqrt();
    let sqr = r.rho.sqrt();
    let inv = 1.0 / (sql + sqr);
    let ut = (sql * l.u + sqr * r.u) * inv;
    // Relative enthalpy (absolute offset removed) so that wave speeds ignore formation energies.
    let hl = (el + l.p) * inv_rl - l.a;
    let hr = (er + r.p) * inv_rr - r.a;
    let ht = (sql * hl + sqr * hr) * inv;
    let gt = 0.5 * (l.gamma + r.gamma);
    let ct = ((gt - 1.0) * (ht - 0.5 * ut * ut)).max(0.0).sqrt();
    let sl = (l.u - cl).min(ut - ct);
    let sr = (r.u + cr).max(ut + ct);

    if sl >= 0.0 {
        return l.flux_with(el);
    }
    if sr <= 0.0 {
        return r.flux_with(er);
    }
    let dl = sl - l.u;
    let dr = sr - r.u;
    let den = l.rho * dl - r.rho * dr;
    let sm = (r.p - l.p + l.rho * l.u * dl - r.rho * r.u * dr) / den;
    if sm >= 0.0 {
        star(l, el, inv_rl, sl, sm)
    } else {
        star(r, er, inv_rr, sr, sm)
    }
}

/// Flux in the star region adjacent to side `k` with total energy `ek` and `inv_rho = 1/ρ_k` (Toro 2009,
/// eqs. 10.38–10.40).
fn star(k: &Prim, ek: f64, inv_rho: f64, sk: f64, sm: f64) -> [f64; 5] {
    let fk = k.flux_with(ek);
    let dk = sk - k.u;
    let fac = k.rho * dk / (sk - sm);
    let e_star = fac * (ek * inv_rho + (sm - k.u) * (sm + k.p * inv_rho / dk));
    let mass = fk[0] + sk * (fac - k.rho);
    let mom = fk[1] + sk * (fac * sm - k.rho * k.u);
    let en = fk[2] + sk * (e_star - ek);
    // Passive lumps are transported with the upwind (contact-preserving) fraction.
    [mass, mom, en, mass * k.yf, mass * k.yb]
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
