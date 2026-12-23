//! Constant-pressure junction of pipe ends (Benson 1982).
//!
//! All branches share one static pressure `p_j`. Each branch velocity follows from its outgoing
//! characteristic and the isentrope of its own end cell at `p_j`; the common pressure is the root of
//! `Σ ṁ_k = 0`, which is monotone for subsonic branches. The gas leaving the junction into the
//! outflowing-from-the-junction branches is the mixture of the gas entering it, in total enthalpy and
//! composition, so `Σ ṁ_k·h_k = 0` holds to round-off as well.
//!
//! Directional losses [SE] are not implemented (off by default in the architecture).

use super::common::{flux, isentropic_density, isentropic_sound, outgoing_invariant};
use super::solve::illinois;
use crate::flow::face::{EndState, FaceFlux};
use crate::thermo::mixture::GasModel;

/// Relative tolerance of the junction-pressure root.
const ROOT_TOL: f64 = 1e-11;

/// Mass flow into the pipe of one branch at junction pressure `p`, and its face velocity.
fn branch(e: &EndState, p: f64) -> (f64, f64) {
    let g = e.gamma;
    let a = isentropic_sound(e.sound_speed(), e.p, p, g);
    let rho = isentropic_density(e.rho, e.p, p, g);
    let u = 2.0 * a / (g - 1.0) - outgoing_invariant(e);
    (rho * u * e.area, u)
}

/// Fluxes into each pipe end of a constant-pressure junction.
///
/// `ends` are the states of the adjacent pipe ends and `out[k]` receives the flux into end `k`. The
/// fluxes satisfy `Σ mass = 0` and `Σ energy = 0` to round-off. With fewer than two branches, or when
/// the balance has no root (no flow possible), all fluxes are the closed-end pressure force only.
pub fn junction_fluxes(_gas: &GasModel, ends: &[EndState], out: &mut [FaceFlux]) {
    let n = ends.len().min(out.len());
    if n == 0 {
        return;
    }
    let p_ref = ends[..n].iter().map(|e| e.p).sum::<f64>() / n as f64;
    let sum_mass = |p: f64| ends[..n].iter().map(|e| branch(e, p).0).sum::<f64>();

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

    // Mixture of the gas leaving the pipes (into the junction).
    let mut leaving = 0.0;
    let mut h_sum = 0.0;
    let mut y_sum = [0.0; 3];
    let mut entering = 0.0;
    for e in &ends[..n] {
        let (m, _) = branch(e, p_j);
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

    for (o, e) in out[..n].iter_mut().zip(&ends[..n]) {
        let (m, u) = branch(e, p_j);
        let h_total = e.h + 0.5 * e.u_in * e.u_in;
        *o = if m < 0.0 {
            flux(m, &e.y, h_total, u, p_j, e.area)
        } else if leaving > 0.0 {
            flux(m * scale, &y_mix, h_mix, u, p_j, e.area)
        } else {
            flux(0.0, &e.y, h_total, u, p_j, e.area)
        };
    }
}
