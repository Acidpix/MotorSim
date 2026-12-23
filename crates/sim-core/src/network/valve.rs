//! Valve or port between a 0D volume and a pipe end (architecture §4.5, §7.3; Benson 1982;
//! Winterbone & Pearson 2000).
//!
//! The orifice (Heywood App. C, [`crate::flow::orifice`]) connects the volume to the face. The face
//! pressure `p_f` is the unknown of a bracketed 1D solve: the orifice mass flow must equal the mass
//! flux `ρ_f·u_f·A_pipe` that the face carries into the pipe. The face state lies on the isentrope of
//! the pipe end cell and its velocity follows from the outgoing characteristic of the pipe, which is the
//! only pipe-side information. The face entropy is therefore the pipe's **[S]**: taking the volume's
//! isentrope instead would make the large-pipe limit (`p_f → p_pipe`) inconsistent.
//!
//! Upstream gas: the volume when `p_f < p_vol` (inflow to the pipe; the orifice sink is `p_f`), the pipe
//! end when `p_f ≥ p_vol` (outflow; the orifice sink is `p_vol`, the upstream is the face stagnation
//! state). The transported composition and total enthalpy are those of the upstream gas.
//!
//! The flow area is `min(cd_area, A_pipe)`. For `cd_area → 0` the face velocity tends to zero and the
//! face pressure to the reflecting-wall value of [`super::boundary::closed_end`].

use super::boundary::closed_end;
use super::common::{flux, isentropic_density, isentropic_sound, outgoing_invariant, stagnation_of};
use super::solve::illinois;
use crate::flow::face::{EndState, FaceFlux, VolumeState};
use crate::flow::orifice::mass_flow;
use crate::thermo::mixture::GasModel;

/// Relative tolerance of the face-pressure root.
const ROOT_TOL: f64 = 1e-10;

/// Flux into a pipe end from a 0D volume through a valve or port of effective area `cd_area`.
///
/// `cd_area` is `C_D·A_R` in m² (use `C_D = 1` for a plain area). Returns the flux **into the pipe**;
/// the volume receives the negated mass, energy and species.
pub fn valve_flux(_gas: &GasModel, cd_area: f64, vol: &VolumeState, end: &EndState) -> FaceFlux {
    let a_eff = if cd_area.is_nan() { 0.0 } else { cd_area.clamp(0.0, end.area) };
    if a_eff <= 0.0 {
        return closed_end(end);
    }
    let face = ValveFace { vol, end, a_eff, r_out: outgoing_invariant(end) };
    let residual = |p: f64| face.eval(p).residual;

    // Bracket: the residual decreases with the face pressure, positive near zero and negative at
    // large pressure (both shown by the monotonicity of the orifice and the characteristic terms).
    let mut lo = 1e-6 * vol.p;
    let mut f_lo = residual(lo);
    for _ in 0..40 {
        if f_lo > 0.0 {
            break;
        }
        lo *= 0.1;
        f_lo = residual(lo);
    }
    let mut hi = 2.0 * vol.p.max(end.p);
    let mut f_hi = residual(hi);
    for _ in 0..60 {
        if f_hi < 0.0 {
            break;
        }
        hi *= 2.0;
        f_hi = residual(hi);
    }
    let p = illinois(residual, lo, hi, f_lo, f_hi, ROOT_TOL);

    let ev = face.eval(p);
    let (y, h_total) = if ev.from_volume { (vol.y, vol.h) } else { (end.y, end.h + 0.5 * end.u_in * end.u_in) };
    flux(ev.mass, &y, h_total, ev.u, p, end.area)
}

/// Result of one residual evaluation at a trial face pressure.
struct Eval {
    /// Mass-balance residual: orifice mass into the pipe minus the face mass flux, kg/s.
    residual: f64,
    /// Orifice mass flow into the pipe, kg/s (sign as flux into the pipe).
    mass: f64,
    /// Face velocity into the pipe, m/s.
    u: f64,
    /// Whether the upstream gas is the volume.
    from_volume: bool,
}

struct ValveFace<'a> {
    vol: &'a VolumeState,
    end: &'a EndState,
    a_eff: f64,
    r_out: f64,
}

impl ValveFace<'_> {
    fn eval(&self, p: f64) -> Eval {
        let (vol, end) = (self.vol, self.end);
        let g = end.gamma;
        let a = isentropic_sound(end.sound_speed(), end.p, p, g);
        let rho = isentropic_density(end.rho, end.p, p, g);
        let u = 2.0 * a / (g - 1.0) - self.r_out;
        let ap = end.area;
        if p < vol.p {
            let m = mass_flow(self.a_eff, &vol.gas(), p);
            Eval { residual: m - rho * u * ap, mass: m, u, from_volume: true }
        } else {
            let stag = stagnation_of(p, a, u, end.r, g);
            let m = mass_flow(self.a_eff, &stag, vol.p);
            Eval { residual: -m - rho * u * ap, mass: -m, u, from_volume: false }
        }
    }
}
