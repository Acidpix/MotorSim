//! Constant-pressure junction of pipe ends (Benson 1982).
//!
//! All branches share one static pressure `p_j`. Each branch velocity follows from its outgoing
//! characteristic and the isentrope of its own end cell at `p_j`; the common pressure is the root of
//! `Σ ṁ_k = 0`, which is monotone for subsonic branches. The gas leaving the junction into the
//! outflowing-from-the-junction branches is the mixture of the gas entering it, in total enthalpy and
//! composition, so `Σ ṁ_k·h_k = 0` holds to round-off as well.
//!
//! Directional losses [SE] are not implemented (off by default in the architecture).

use super::common::{flux, isentropic_pair, outgoing_invariant, supersonic_outflow};
use super::solve::illinois;
use crate::flow::face::{EndState, FaceFlux};
use crate::thermo::mixture::GasModel;

/// Relative tolerance of the junction-pressure root.
const ROOT_TOL: f64 = 1e-11;

/// Mass flow into the pipe of one branch at junction pressure `p`, and its face velocity.
fn branch(e: &EndState, p: f64) -> (f64, f64) {
    let (m, u, _) = branch_d(e, p);
    (m, u)
}

/// [`branch`] plus the derivative `dṁ/dp` of the branch mass flow (closed form: with `u = 2a/(γ−1) − R`,
/// `ρ ∝ p^(1/γ)` and `a ∝ p^((γ−1)/2γ)`, `d(ρuA)/dp = ρ(u + a)A/(γp)`).
///
/// Compression limit: gas leaving the pipe cannot be drawn out faster than it arrives, `|ṁ| ≤ ρ|u|A`
/// of the end cell, when the face is compressed (`p > p_end`). Along the outgoing characteristic a
/// compression lowers the mass flux of a subsonic outflow (`d(ρu)/(ρu) = dp/(ρa²)·(1 − a/u)`), so the
/// limit never acts there; for a supersonic outflow the isentropic law would raise it, while the real
/// flow forms a shock that moves into the pipe. Without the limit a cold, fast parcel (fresh charge
/// blown through to the exhaust of a boosted engine) was drained out of its cell in a few steps.
#[inline]
pub(super) fn branch_d(e: &EndState, p: f64) -> (f64, f64, f64) {
    let g = e.gamma;
    let (a, rho) = isentropic_pair(e.sound_speed(), e.rho, e.p, p, g);
    let u = 2.0 * a / (g - 1.0) - outgoing_invariant(e);
    let m = rho * u * e.area;
    if p > e.p && m < 0.0 {
        let cap = e.rho * e.u_in.min(0.0) * e.area;
        if m < cap {
            return (cap, cap / (rho * e.area), 0.0);
        }
    }
    (m, u, rho * (u + a) * e.area / (g * p))
}

/// Root of `Σ ṁ_k(p) = 0` by safeguarded Newton iteration from `p0` (the sum increases with `p`);
/// `None` if it does not converge, in which case the caller falls back to bracketing.
fn newton_root(ends: &[EndState], p0: f64) -> Option<f64> {
    let (mut lo, mut hi) = (0.0_f64, f64::INFINITY);
    let mut p = p0;
    for _ in 0..40 {
        let (mut f, mut df) = (0.0, 0.0);
        for e in ends {
            let (m, _, d) = branch_d(e, p);
            f += m;
            df += d;
        }
        if f == 0.0 {
            return Some(p);
        }
        if f > 0.0 {
            hi = p;
        } else {
            lo = p;
        }
        if df <= 0.0 {
            return None;
        }
        let mut pn = p - f / df;
        if !(pn > lo && pn < hi) {
            pn = if hi.is_finite() { 0.5 * (lo + hi) } else { 2.0 * lo.max(p) };
        }
        let dp = (pn - p).abs();
        p = pn;
        if dp <= ROOT_TOL * p {
            return Some(p);
        }
    }
    None
}

/// Fluxes into each pipe end of a constant-pressure junction.
///
/// `ends` are the states of the adjacent pipe ends and `out[k]` receives the flux into end `k`. The
/// fluxes satisfy `Σ mass = 0` and `Σ energy = 0` to round-off. With fewer than two branches, or when
/// the balance has no root (no flow possible), all fluxes are the closed-end pressure force only.
pub fn junction_fluxes(gas: &GasModel, ends: &[EndState], out: &mut [FaceFlux]) {
    junction_fluxes_hinted(gas, ends, out, &mut 0.0);
}

/// [`junction_fluxes`] with the Newton iteration started from `hint` (the junction pressure of the
/// previous solve, Pa; 0 for none), which is updated. The root is the same; only the number of
/// iterations changes (two or three instead of four or five from the mean end pressure).
pub fn junction_fluxes_hinted(_gas: &GasModel, ends: &[EndState], out: &mut [FaceFlux], hint: &mut f64) {
    let n = ends.len().min(out.len());
    if n == 0 {
        return;
    }
    let p_ref = ends[..n].iter().map(|e| e.p).sum::<f64>() / n as f64;
    let sum_mass = |p: f64| ends[..n].iter().map(|e| branch(e, p).0).sum::<f64>();
    let p0 = if *hint > 0.0 && hint.is_finite() { *hint } else { p_ref };
    if let Some(p_j) = newton_root(&ends[..n], p0) {
        *hint = p_j;
        return assemble(&ends[..n], &mut out[..n], p_j);
    }
    *hint = 0.0;

    let mut lo = 1e-3 * p_ref;
    let mut f_lo = sum_mass(lo);
    for _ in 0..40 {
        if f_lo < 0.0 {
            break;
        }
        lo *= 0.1;
        f_lo = sum_mass(lo);
    }
    let mut hi = 2.0 * p_ref;
    let mut f_hi = sum_mass(hi);
    for _ in 0..60 {
        if f_hi > 0.0 {
            break;
        }
        hi *= 2.0;
        f_hi = sum_mass(hi);
    }
    if f_lo > 0.0 || f_hi < 0.0 {
        for (o, e) in out[..n].iter_mut().zip(&ends[..n]) {
            *o = FaceFlux::wall(p_ref, e.area);
        }
        return;
    }
    let p_j = illinois(sum_mass, lo, hi, f_lo, f_hi, ROOT_TOL);
    assemble(&ends[..n], &mut out[..n], p_j);
}

/// Fluxes into the branches of a junction at pressure `p_j`.
fn assemble(ends: &[EndState], out: &mut [FaceFlux], p_j: f64) {
    // Branch flows are evaluated once (the first 8 are cached; larger junctions recompute).
    let mut cache = [(0.0, 0.0); 8];
    for (c, e) in cache.iter_mut().zip(ends) {
        *c = branch(e, p_j);
    }
    let get = |k: usize| if k < cache.len() { cache[k] } else { branch(&ends[k], p_j) };
    // Mixture of the gas leaving the pipes (into the junction).
    let mut leaving = 0.0;
    let mut h_sum = 0.0;
    let mut y_sum = [0.0; 3];
    let mut entering = 0.0;
    for (k, e) in ends.iter().enumerate() {
        let (m, _) = get(k);
        if m < 0.0 {
            let w = -m;
            leaving += w;
            h_sum += w * (e.h + 0.5 * e.u_in * e.u_in);
            for (s, y) in y_sum.iter_mut().zip(e.y.iter()) {
                *s += w * y;
            }
        } else {
            entering += m;
        }
    }
    let (h_mix, y_mix) = if leaving > 0.0 {
        (h_sum / leaving, [y_sum[0] / leaving, y_sum[1] / leaving, y_sum[2] / leaving])
    } else {
        (0.0, [0.0; 3])
    };
    // Scale the entering flows so that they balance the leaving ones exactly.
    let scale = if entering > 0.0 && leaving > 0.0 { leaving / entering } else { 0.0 };

    for (k, (o, e)) in out.iter_mut().zip(ends).enumerate() {
        let (m, u) = get(k);
        let h_total = e.h + 0.5 * e.u_in * e.u_in;
        *o = if m < 0.0 {
            supersonic_outflow(flux(m, &e.y, h_total, u, p_j, e.area), e)
        } else if leaving > 0.0 {
            flux(m * scale, &y_mix, h_mix, u, p_j, e.area)
        } else {
            flux(0.0, &e.y, h_total, u, p_j, e.area)
        };
    }
}
