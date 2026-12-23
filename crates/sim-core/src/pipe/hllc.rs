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
    /// `1/ρ`, kept with the state so that the Riemann solver needs no division for it.
    pub inv_rho: f64,
    /// `1/(γ−1)`, kept with the state for the same reason.
    pub inv_gm1: f64,
}

impl Prim {
    /// State with the cached reciprocals filled in.
    #[cfg(test)]
    pub fn new(rho: f64, u: f64, p: f64, yf: f64, yb: f64, gamma: f64, a: f64) -> Self {
        Prim { rho, u, p, yf, yb, gamma, a, inv_rho: 1.0 / rho, inv_gm1: 1.0 / (gamma - 1.0) }
    }

    /// Physical flux in the x direction (per unit area).
    #[cfg(test)]
    pub fn flux(&self) -> [f64; 5] {
        self.flux_with(self.etot())
    }

    /// Total absolute energy per unit volume, J/m³.
    #[inline(always)]
    pub fn etot(&self) -> f64 {
        self.rho * (self.a + 0.5 * self.u * self.u) + self.p * self.inv_gm1
    }

    /// Physical flux in the x direction (per unit area) with the total energy `e` (= [`Prim::etot`]) known.
    #[inline(always)]
    pub fn flux_with(&self, e: f64) -> [f64; 5] {
        let m = self.rho * self.u;
        [m, m * self.u + self.p, self.u * (e + self.p), m * self.yf, m * self.yb]
    }
}

/// `min`/`max`/select written as compare-and-select (`minsd`/`maxsd`/blends, no NaN special cases).
#[inline(always)]
fn fmin(a: f64, b: f64) -> f64 {
    if a < b { a } else { b }
}

#[inline(always)]
fn fmax(a: f64, b: f64) -> f64 {
    if a > b { a } else { b }
}

#[inline(always)]
fn sel(c: bool, a: f64, b: f64) -> f64 {
    if c { a } else { b }
}

/// HLLC flux between left and right states, per unit area. Wave speeds: Einfeldt (1988) bounds with
/// Roe-averaged velocity and sound speed; contact speed from the Toro (2009, eq. 10.37) formula
/// (PVRS not used **[S]**). Species fluxes are the mass flux times the upwind lump fraction.
///
/// The body has no data-dependent branch: both star states and both physical fluxes are evaluated and the
/// result is selected, which keeps the face loop free of mispredicted branches.
#[inline(always)]
pub(super) fn hllc(l: &Prim, r: &Prim) -> [f64; 5] {
    // Total energy per volume of both sides, computed once and shared by the wave speeds and fluxes.
    let el = l.etot();
    let er = r.etot();
    let inv_rl = l.inv_rho;
    let inv_rr = r.inv_rho;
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
    let ct = fmax((gt - 1.0) * (ht - 0.5 * ut * ut), 0.0).sqrt();
    let sl = fmin(l.u - cl, ut - ct);
    let sr = fmax(r.u + cr, ut + ct);

    let fl = l.flux_with(el);
    let fr = r.flux_with(er);
    let dl = sl - l.u;
    let dr = sr - r.u;
    let den = l.rho * dl - r.rho * dr;
    let sm = (r.p - l.p + l.rho * l.u * dl - r.rho * r.u * dr) / den;
    // Star region adjacent to the side the contact moves away from.
    let left = sm >= 0.0;
    let k_rho = sel(left, l.rho, r.rho);
    let k_u = sel(left, l.u, r.u);
    let k_p = sel(left, l.p, r.p);
    let k_e = sel(left, el, er);
    let k_inv = sel(left, inv_rl, inv_rr);
    let k_yf = sel(left, l.yf, r.yf);
    let k_yb = sel(left, l.yb, r.yb);
    let sk = sel(left, sl, sr);
    let fk = [sel(left, fl[0], fr[0]), sel(left, fl[1], fr[1]), sel(left, fl[2], fr[2])];
    // Toro 2009, eqs. 10.38-10.40, with one division shared by 1/dk and 1/(sk - sm).
    let dk = sk - k_u;
    let skm = sk - sm;
    let q = 1.0 / (dk * skm);
    let fac = k_rho * dk * dk * q;
    let e_star = fac * (k_e * k_inv + (sm - k_u) * (sm + k_p * k_inv * (skm * q)));
    let mass = fk[0] + sk * (fac - k_rho);
    let mom = fk[1] + sk * (fac * sm - k_rho * k_u);
    let en = fk[2] + sk * (e_star - k_e);
    // Passive lumps are transported with the upwind (contact-preserving) fraction.
    let star = [mass, mom, en, mass * k_yf, mass * k_yb];
    let use_l = sl >= 0.0;
    let use_r = sr <= 0.0;
    std::array::from_fn(|v| sel(use_l, fl[v], sel(use_r, fr[v], star[v])))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn air(rho: f64, u: f64, p: f64) -> Prim {
        Prim::new(rho, u, p, 0.0, 0.0, 1.4, 0.0)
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
