//! Lanes of the pipe kernels: several cells at a time in double (`wide::f64x4`) or single precision
//! (`wide::f32x8`), and the HLLC solver written once for both.
//!
//! Every lane performs exactly the scalar operations, in the same order (IEEE add, multiply, divide and
//! square root are correctly rounded and the compiler forms no fused multiply-add on its own): in double
//! precision the results are bit for bit those of the scalar [`super::hllc::hllc`], which a unit test
//! checks on random states.

use std::ops::{Add, Div, Mul, Neg, Sub};
use wide::{f32x8, f64x4, CmpGe, CmpGt, CmpLe, CmpLt};

/// Several real numbers handled by one instruction. Comparisons give a mask for [`Lane::pick`].
pub(super) trait Lane: Copy + Send + Sync + 'static + Add<Output = Self> + Sub<Output = Self> + Mul<Output = Self> + Div<Output = Self> + Neg<Output = Self> {
    /// Scalar type of a lane.
    type S: Copy + Default + Send + Sync + 'static;
    /// Number of lanes.
    const N: usize;
    fn splat(x: f64) -> Self;
    /// `N` values of a column from index `j`.
    fn load(c: &[Self::S], j: usize) -> Self;
    fn store(self, c: &mut [Self::S], j: usize);
    /// A value rounded to the precision of the lanes.
    fn narrow(x: f64) -> Self::S;
    /// Four values of a column from index `j`, in double precision.
    fn widen(c: &[Self::S], j: usize) -> f64x4;
    fn sqrt(self) -> Self;
    fn abs(self) -> Self;
    fn lt(self, o: Self) -> Self;
    fn gt(self, o: Self) -> Self;
    fn le(self, o: Self) -> Self;
    fn ge(self, o: Self) -> Self;
    /// `self` (a mask) `? t : f`.
    fn pick(self, t: Self, f: Self) -> Self;
    /// Both masks.
    fn and(self, o: Self) -> Self;
    /// Smallest positive normal number.
    fn tiny() -> Self;
}

macro_rules! lane {
    ($v:ident, $s:ident, $n:literal) => {
        impl Lane for $v {
            type S = $s;
            const N: usize = $n;
            #[inline(always)]
            fn splat(x: f64) -> Self {
                $v::splat(x as $s)
            }
            #[inline(always)]
            fn load(c: &[$s], j: usize) -> Self {
                let v: [$s; $n] = c[j..j + $n].try_into().expect("a full lane");
                $v::new(v)
            }
            #[inline(always)]
            fn store(self, c: &mut [$s], j: usize) {
                c[j..j + $n].copy_from_slice(&self.to_array());
            }
            #[inline(always)]
            fn narrow(x: f64) -> $s {
                x as $s
            }
            #[inline(always)]
            fn widen(c: &[$s], j: usize) -> f64x4 {
                let v: [$s; 4] = c[j..j + 4].try_into().expect("four values");
                f64x4::new([v[0] as f64, v[1] as f64, v[2] as f64, v[3] as f64])
            }
            #[inline(always)]
            fn sqrt(self) -> Self {
                $v::sqrt(self)
            }
            #[inline(always)]
            fn abs(self) -> Self {
                $v::abs(self)
            }
            #[inline(always)]
            fn lt(self, o: Self) -> Self {
                self.cmp_lt(o)
            }
            #[inline(always)]
            fn gt(self, o: Self) -> Self {
                self.cmp_gt(o)
            }
            #[inline(always)]
            fn le(self, o: Self) -> Self {
                self.cmp_le(o)
            }
            #[inline(always)]
            fn ge(self, o: Self) -> Self {
                self.cmp_ge(o)
            }
            #[inline(always)]
            fn pick(self, t: Self, f: Self) -> Self {
                self.blend(t, f)
            }
            #[inline(always)]
            fn and(self, o: Self) -> Self {
                self & o
            }
            #[inline(always)]
            fn tiny() -> Self {
                $v::splat($s::MIN_POSITIVE)
            }
        }
    };
}
lane!(f64x4, f64, 4);
lane!(f32x8, f32, 8);

/// Primitive states of one side of several faces (see [`super::hllc::Prim`]). The energies exclude the
/// formation part `ρ Σ Y_k a_k`, which [`super::faces`] adds to the energy flux.
#[derive(Clone, Copy)]
pub(super) struct Side<V> {
    pub rho: V,
    pub u: V,
    pub p: V,
    pub yf: V,
    pub yb: V,
    pub inv_rho: V,
    /// `γ − 1` and `1/(γ − 1)`.
    pub gm1: V,
    pub inv_gm1: V,
}

/// `if a < b { a } else { b }` lane by lane.
#[inline(always)]
fn fmin<V: Lane>(a: V, b: V) -> V {
    a.lt(b).pick(a, b)
}

/// `if a > b { a } else { b }` lane by lane.
#[inline(always)]
fn fmax<V: Lane>(a: V, b: V) -> V {
    a.gt(b).pick(a, b)
}

/// HLLC flux (Toro 2009, ch. 10): operation for operation [`super::hllc::hllc`] with a zero energy offset.
#[inline(always)]
pub(super) fn hllc<V: Lane>(l: &Side<V>, r: &Side<V>) -> [V; 5] {
    let s = V::splat;
    let half = s(0.5);
    let (gl, gr) = (s(1.0) + l.gm1, s(1.0) + r.gm1);
    let el = l.rho * (half * l.u * l.u) + l.p * l.inv_gm1;
    let er = r.rho * (half * r.u * r.u) + r.p * r.inv_gm1;
    let inv_rl = l.inv_rho;
    let inv_rr = r.inv_rho;
    let cl = (gl * l.p * inv_rl).sqrt();
    let cr = (gr * r.p * inv_rr).sqrt();
    let sql = l.rho.sqrt();
    let sqr = r.rho.sqrt();
    let inv = s(1.0) / (sql + sqr);
    let ut = (sql * l.u + sqr * r.u) * inv;
    let hl = (el + l.p) * inv_rl;
    let hr = (er + r.p) * inv_rr;
    let ht = (sql * hl + sqr * hr) * inv;
    let gt = half * (gl + gr);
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
    // Star region adjacent to the side the contact moves away from.
    let left = sm.ge(s(0.0));
    let sel = |a: V, b: V| left.pick(a, b);
    let k_rho = sel(l.rho, r.rho);
    let k_u = sel(l.u, r.u);
    let k_p = sel(l.p, r.p);
    let k_e = sel(el, er);
    let k_inv = sel(inv_rl, inv_rr);
    let k_yf = sel(l.yf, r.yf);
    let k_yb = sel(l.yb, r.yb);
    let sk = sel(sl, sr);
    let fk = [sel(fl[0], fr[0]), sel(fl[1], fr[1]), sel(fl[2], fr[2])];
    // Toro 2009, eqs. 10.38-10.40, with one division shared by 1/dk and 1/(sk - sm).
    let dk = sk - k_u;
    let skm = sk - sm;
    let q = s(1.0) / (dk * skm);
    let fac = k_rho * dk * dk * q;
    let e_star = fac * (k_e * k_inv + (sm - k_u) * (sm + k_p * k_inv * (skm * q)));
    let mass = fk[0] + sk * (fac - k_rho);
    let mom = fk[1] + sk * (fac * sm - k_rho * k_u);
    let en = fk[2] + sk * (e_star - k_e);
    let star = [mass, mom, en, mass * k_yf, mass * k_yb];
    let use_l = sl.ge(s(0.0));
    let use_r = sr.le(s(0.0));
    std::array::from_fn(|v| use_l.pick(fl[v], use_r.pick(fr[v], star[v])))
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
    <f64x4 as Lane>::load(c, j)
}

/// Stores four values at index `j`.
#[inline(always)]
pub(super) fn store(c: &mut [f64], j: usize, v: f64x4) {
    Lane::store(v, c, j);
}

#[cfg(test)]
mod tests {
    use super::super::hllc::{hllc as scalar, Prim};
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
        let gm1 = 0.25 + 0.15 * g.next();
        Prim { rho, u: 600.0 * (g.next() - 0.5), p: 2e4 + 5e5 * g.next(), yf: 0.1 * g.next(), yb: g.next(), gamma: 1.0 + gm1, a: 0.0, inv_rho: 1.0 / rho, inv_gm1: 1.0 / gm1 }
    }

    /// `N` states side by side.
    fn side<V: Lane>(p: &[Prim]) -> Side<V> {
        let f = |g: fn(&Prim) -> f64| {
            let v: Vec<V::S> = p[..V::N].iter().map(|p| V::narrow(g(p))).collect();
            V::load(&v, 0)
        };
        Side { rho: f(|p| p.rho), u: f(|p| p.u), p: f(|p| p.p), yf: f(|p| p.yf), yb: f(|p| p.yb), inv_rho: f(|p| p.inv_rho), gm1: f(|p| p.gamma - 1.0), inv_gm1: f(|p| p.inv_gm1) }
    }

    #[test]
    fn four_lane_hllc_is_bit_identical_to_scalar() {
        let mut g = Lcg(42);
        for _ in 0..20_000 {
            let mut p = || -> [Prim; 4] { std::array::from_fn(|_| prim(&mut g)) };
            let (l, r) = (p(), p());
            // The lanes hold γ − 1: use the same rounded value in the scalar states.
            let round = |p: [Prim; 4]| p.map(|p| Prim { gamma: 1.0 + (p.gamma - 1.0), ..p });
            let (l, r) = (round(l), round(r));
            let v = hllc::<f64x4>(&side(&l), &side(&r));
            for k in 0..4 {
                let sc = scalar(&l[k], &r[k]);
                for c in 0..5 {
                    assert_eq!(v[c].to_array()[k].to_bits(), sc[c].to_bits(), "lane {k} component {c}");
                }
            }
        }
    }

    /// Single precision: the fluxes differ from double precision by a few units of the last place of the
    /// largest term (sound speed × conserved quantity).
    #[test]
    fn single_precision_hllc_error_is_round_off() {
        let mut g = Lcg(5);
        let mut worst = [0.0_f64; 5];
        for _ in 0..5_000 {
            let l: [Prim; 8] = std::array::from_fn(|_| prim(&mut g));
            let r: [Prim; 8] = std::array::from_fn(|_| prim(&mut g));
            let v = hllc::<f32x8>(&side(&l), &side(&r)).map(|v| v.to_array());
            for k in 0..8 {
                let sc = scalar(&l[k], &r[k]);
                let (l, r) = (&l[k], &r[k]);
                let rho = l.rho.max(r.rho);
                let c = (l.p.max(r.p) / l.rho.min(r.rho)).sqrt() + l.u.abs().max(r.u.abs());
                let scale = [rho * c, rho * c * c, rho * c * c * c, rho * c, rho * c];
                for i in 0..5 {
                    worst[i] = worst[i].max((v[i][k] as f64 - sc[i]).abs() / scale[i]);
                }
            }
        }
        assert!(worst.iter().all(|w| *w < 1e-5), "{worst:?}");
    }
}
