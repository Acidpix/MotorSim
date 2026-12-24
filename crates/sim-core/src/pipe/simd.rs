//! Four-cell versions of the face kernels (`wide::f64x4`, AVX2 when available). Every lane performs
//! exactly the scalar operations, in the same order (IEEE add, multiply, divide and square root are
//! correctly rounded and the compiler forms no fused multiply-add on its own), so the results are
//! bit-for-bit those of [`super::hllc::hllc`]; a unit test checks it on random states.

use wide::{f64x4, CmpGe, CmpGt, CmpLe, CmpLt};

/// Four primitive face states (see [`super::hllc::Prim`]).
#[derive(Clone, Copy)]
pub(super) struct PrimX4 {
    pub rho: f64x4,
    pub u: f64x4,
    pub p: f64x4,
    pub yf: f64x4,
    pub yb: f64x4,
    pub gamma: f64x4,
    pub a: f64x4,
    pub inv_rho: f64x4,
    pub inv_gm1: f64x4,
}

#[inline(always)]
fn s(x: f64) -> f64x4 {
    f64x4::splat(x)
}

/// `if a < b { a } else { b }` lane by lane.
#[inline(always)]
fn fmin(a: f64x4, b: f64x4) -> f64x4 {
    a.cmp_lt(b).blend(a, b)
}

/// `if a > b { a } else { b }` lane by lane.
#[inline(always)]
fn fmax(a: f64x4, b: f64x4) -> f64x4 {
    a.cmp_gt(b).blend(a, b)
}

/// Lump-linear EOS of four cells (see `LinEos::at`): energy offset, `1/(γ−1)`, `γ − 1`.
#[inline(always)]
#[allow(clippy::too_many_arguments)]
pub(super) fn lin_eos_at(a: f64x4, da_f: f64x4, da_b: f64x4, cv: f64x4, dcv_f: f64x4, dcv_b: f64x4, r_lin: [f64; 3], yf: f64x4, yb: f64x4) -> (f64x4, f64x4, f64x4) {
    let a = a + yf * da_f + yb * da_b;
    let cv = cv + yf * dcv_f + yb * dcv_b;
    let r = s(r_lin[0]) + yf * s(r_lin[1]) + yb * s(r_lin[2]);
    let d = s(1.0) / (cv * r);
    (a, cv * cv * d, r * r * d)
}

/// HLLC flux of four faces (operation for operation [`super::hllc::hllc`]).
#[inline(always)]
pub(super) fn hllc_x4(l: &PrimX4, r: &PrimX4) -> [f64x4; 5] {
    let half = s(0.5);
    let el = l.rho * (l.a + half * l.u * l.u) + l.p * l.inv_gm1;
    let er = r.rho * (r.a + half * r.u * r.u) + r.p * r.inv_gm1;
    let inv_rl = l.inv_rho;
    let inv_rr = r.inv_rho;
    let cl = (l.gamma * l.p * inv_rl).sqrt();
    let cr = (r.gamma * r.p * inv_rr).sqrt();
    let sql = l.rho.sqrt();
    let sqr = r.rho.sqrt();
    let inv = s(1.0) / (sql + sqr);
    let ut = (sql * l.u + sqr * r.u) * inv;
    let hl = (el + l.p) * inv_rl - l.a;
    let hr = (er + r.p) * inv_rr - r.a;
    let ht = (sql * hl + sqr * hr) * inv;
    let gt = half * (l.gamma + r.gamma);
    let ct = fmax((gt - s(1.0)) * (ht - half * ut * ut), s(0.0)).sqrt();
    let sl = fmin(l.u - cl, ut - ct);
    let sr = fmax(r.u + cr, ut + ct);

    let ml = l.rho * l.u;
    let mr = r.rho * r.u;
    let fl = [ml, ml * l.u + l.p, l.u * (el + l.p), ml * l.yf, ml * l.yb];
    let fr = [mr, mr * r.u + r.p, r.u * (er + r.p), mr * r.yf, mr * r.yb];
    let dl = sl - l.u;
    let dr = sr - r.u;
    let den = l.rho * dl - r.rho * dr;
    let sm = (r.p - l.p + l.rho * l.u * dl - r.rho * r.u * dr) / den;
    let left = sm.cmp_ge(s(0.0));
    let sel = |a: f64x4, b: f64x4| left.blend(a, b);
    let k_rho = sel(l.rho, r.rho);
    let k_u = sel(l.u, r.u);
    let k_p = sel(l.p, r.p);
    let k_e = sel(el, er);
    let k_inv = sel(inv_rl, inv_rr);
    let k_yf = sel(l.yf, r.yf);
    let k_yb = sel(l.yb, r.yb);
    let sk = sel(sl, sr);
    let fk = [sel(fl[0], fr[0]), sel(fl[1], fr[1]), sel(fl[2], fr[2])];
    let dk = sk - k_u;
    let skm = sk - sm;
    let q = s(1.0) / (dk * skm);
    let fac = k_rho * dk * dk * q;
    let e_star = fac * (k_e * k_inv + (sm - k_u) * (sm + k_p * k_inv * (skm * q)));
    let mass = fk[0] + sk * (fac - k_rho);
    let mom = fk[1] + sk * (fac * sm - k_rho * k_u);
    let en = fk[2] + sk * (e_star - k_e);
    let star = [mass, mom, en, mass * k_yf, mass * k_yb];
    let use_l = sl.cmp_ge(s(0.0));
    let use_r = sr.cmp_le(s(0.0));
    std::array::from_fn(|v| use_l.blend(fl[v], use_r.blend(fr[v], star[v])))
}

/// Primitive state `[ρ, u, p, Y_F, Y_B, 1/ρ]` of four advanced conserved vectors with the cells'
/// EOS, the unadvanced edge state `fb` where the result is not physical (operation for operation
/// `to_prim` of the parent module).
#[inline(always)]
pub(super) fn to_prim_x4(c: &[f64x4; 5], fb: &[f64x4; 5], eos: &EosX4) -> [f64x4; 6] {
    let rho = c[0];
    let inv_rho = s(1.0) / rho;
    let u = c[1] * inv_rho;
    let (yf, yb) = (c[3] * inv_rho, c[4] * inv_rho);
    let (a, _, gm1) = eos.at(yf, yb);
    let p = (c[2] - rho * (a + s(0.5) * u * u)) * gm1;
    // Physical when ρ > 0 and 0 < p < ∞ (false for NaN): the scalar test, negated.
    let ok = rho.cmp_gt(s(0.0)) & p.cmp_gt(s(0.0)) & p.cmp_lt(s(f64::INFINITY));
    let fb_inv = s(1.0) / fb[0];
    [ok.blend(rho, fb[0]), ok.blend(u, fb[1]), ok.blend(p, fb[2]), ok.blend(yf, fb[3]), ok.blend(yb, fb[4]), ok.blend(inv_rho, fb_inv)]
}

/// Lump-linear EOS of four cells.
#[derive(Clone, Copy)]
pub(super) struct EosX4 {
    pub a: f64x4,
    pub da_f: f64x4,
    pub da_b: f64x4,
    pub cv: f64x4,
    pub dcv_f: f64x4,
    pub dcv_b: f64x4,
    pub r: [f64; 3],
}

impl EosX4 {
    #[inline(always)]
    pub(super) fn at(&self, yf: f64x4, yb: f64x4) -> (f64x4, f64x4, f64x4) {
        lin_eos_at(self.a, self.da_f, self.da_b, self.cv, self.dcv_f, self.dcv_b, self.r, yf, yb)
    }
}

/// Conserved vector and physical flux of four edge states (operation for operation `cons_flux`).
#[inline(always)]
pub(super) fn cons_flux_x4(v: &[f64x4; 5], a: f64x4, inv_gm1: f64x4) -> ([f64x4; 5], [f64x4; 5]) {
    let m = v[0] * v[1];
    let e = v[0] * (a + s(0.5) * v[1] * v[1]) + v[2] * inv_gm1;
    ([v[0], m, e, v[0] * v[3], v[0] * v[4]], [m, m * v[1] + v[2], v[1] * (e + v[2]), m * v[3], m * v[4]])
}

/// `x` limited to `[lo, hi]` (as `f64::clamp`).
#[inline(always)]
pub(super) fn clamp(x: f64x4, lo: f64x4, hi: f64x4) -> f64x4 {
    let a = x.cmp_lt(lo).blend(lo, x);
    a.cmp_gt(hi).blend(hi, a)
}

/// Four values of a column from index `j`.
#[inline(always)]
pub(super) fn load(c: &[f64], j: usize) -> f64x4 {
    let v: [f64; 4] = c[j..j + 4].try_into().expect("four values");
    f64x4::new(v)
}

/// Stores four values at index `j`.
#[inline(always)]
pub(super) fn store(c: &mut [f64], j: usize, v: f64x4) {
    c[j..j + 4].copy_from_slice(&v.to_array());
}

#[cfg(test)]
mod tests {
    use super::super::hllc::{hllc, Prim};
    use super::*;

    /// Deterministic pseudo-random sequence (no dependency).
    struct Lcg(u64);
    impl Lcg {
        fn next(&mut self) -> f64 {
            self.0 = self.0.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            (self.0 >> 11) as f64 / (1u64 << 53) as f64
        }
    }

    fn prim(g: &mut Lcg) -> Prim {
        let rho = 0.05 + 5.0 * g.next();
        let gamma = 1.25 + 0.15 * g.next();
        Prim { rho, u: 600.0 * (g.next() - 0.5), p: 2e4 + 5e5 * g.next(), yf: 0.1 * g.next(), yb: g.next(), gamma, a: 1e5 * (g.next() - 0.5), inv_rho: 1.0 / rho, inv_gm1: 1.0 / (gamma - 1.0) }
    }

    fn x4(p: &[Prim; 4]) -> PrimX4 {
        let f = |g: fn(&Prim) -> f64| f64x4::new([g(&p[0]), g(&p[1]), g(&p[2]), g(&p[3])]);
        PrimX4 { rho: f(|p| p.rho), u: f(|p| p.u), p: f(|p| p.p), yf: f(|p| p.yf), yb: f(|p| p.yb), gamma: f(|p| p.gamma), a: f(|p| p.a), inv_rho: f(|p| p.inv_rho), inv_gm1: f(|p| p.inv_gm1) }
    }

    #[test]
    fn four_lane_hllc_is_bit_identical_to_scalar() {
        let mut g = Lcg(42);
        for _ in 0..20_000 {
            let l: [Prim; 4] = std::array::from_fn(|_| prim(&mut g));
            let r: [Prim; 4] = std::array::from_fn(|_| prim(&mut g));
            let v = hllc_x4(&x4(&l), &x4(&r));
            for k in 0..4 {
                let sc = hllc(&l[k], &r[k]);
                for c in 0..5 {
                    assert_eq!(v[c].to_array()[k].to_bits(), sc[c].to_bits(), "lane {k} component {c}");
                }
            }
        }
    }
}
