//! Closed and open ends of a pipe (architecture §7.3; Winterbone & Pearson 2000 ch. 3; Levine &
//! Schwinger 1948 for the end correction).

use super::common::{flux, isentropic_pair, outgoing_invariant};
use super::valve::{valve_flux_hinted, FaceHint};
use crate::flow::face::{EndState, FaceFlux, VolumeState};
use crate::thermo::mixture::{Composition, GasModel};
use std::f64::consts::PI;

/// Coefficient of the unflanged open-end length correction `δ = 0.6·r`: 0.6133 at low frequency without a flange
/// (Levine & Schwinger 1948, Phys. Rev. 73, 383), decreasing with the frequency; 0.82 with an infinite flange.
pub const END_CORRECTION_COEFF: f64 = 0.6;

/// Closed end (reflecting wall).
///
/// Zero mass flow. The ghost-cell pressure is the one of a reflecting wall: the outgoing characteristic
/// of the pipe is reflected with `w_face = 0`, so `a_face = a_e − (γ−1)/2·u_in` on the isentrope of the
/// end cell (two-rarefaction / two-shock approximation **[S]**). Moving gas towards the wall gives a
/// higher wall pressure than the cell pressure, gas moving away a lower one.
pub fn closed_end(end: &EndState) -> FaceFlux {
    let a_e = end.sound_speed();
    let a_face = (a_e - 0.5 * (end.gamma - 1.0) * end.u_in).max(1e-9 * a_e);
    let p_wall = end.p * (a_face / a_e).powf(2.0 * end.gamma / (end.gamma - 1.0));
    FaceFlux::wall(p_wall, end.area)
}

/// Open end of a pipe discharging to, or drawing from, an ambient stagnation reservoir.
#[derive(Debug, Clone, PartialEq)]
pub struct OpenEnd {
    /// Ambient static pressure = reservoir stagnation pressure for inflow, Pa.
    pub p_amb: f64,
    /// Ambient temperature (reservoir stagnation temperature), K.
    pub t_amb: f64,
    /// Ambient lump mass fractions.
    pub y_amb: Composition,
    /// Adds the acoustic end correction `δ = 0.6·r` to the pipe length (see
    /// [`OpenEnd::length_correction`]) **[S]**.
    pub end_correction: bool,
}

impl OpenEnd {
    /// Acoustic length correction to add to the pipe length, m. Zero when `end_correction` is off.
    ///
    /// The correction is applied by the integrator as extra length of the pipe (equivalent to an
    /// inertance at the end); the flux returned by [`OpenEnd::flux`] is unaffected by it.
    pub fn length_correction(&self, area: f64) -> f64 {
        if self.end_correction {
            END_CORRECTION_COEFF * (area / PI).sqrt()
        } else {
            0.0
        }
    }

    /// Flux into the pipe through the open end.
    ///
    /// - Subsonic outflow: face pressure `p_amb`, face velocity from the outgoing characteristic.
    /// - Choked outflow (exit Mach ≥ 1 at `p_amb`): sonic exit, face pressure above `p_amb`.
    /// - Inflow: isentropic acceleration from the ambient reservoir with the outgoing characteristic
    ///   as the only pipe-side condition. Stagnation state of the inflowing gas = ambient.
    pub fn flux(&self, gas: &GasModel, end: &EndState) -> FaceFlux {
        self.flux_hinted(gas, end, &mut FaceHint::default())
    }

    /// [`OpenEnd::flux`] with the inflow face solve warm-started from `hint` (see [`FaceHint`]).
    pub fn flux_hinted(&self, gas: &GasModel, end: &EndState, hint: &mut FaceHint) -> FaceFlux {
        let g = end.gamma;
        let a_e = end.sound_speed();
        let r_out = outgoing_invariant(end);
        let (a_sub, rho_sub) = isentropic_pair(a_e, end.rho, end.p, self.p_amb, g);
        let w_sub = r_out - 2.0 * a_sub / (g - 1.0);

        if w_sub >= a_sub {
            let u_out = -end.u_in;
            if u_out >= a_e {
                // Supersonic outflow: nothing travels upstream, the face carries the cell state.
                let mass = -end.rho * u_out * end.area;
                return flux(mass, &end.y, end.h + 0.5 * u_out * u_out, end.u_in, end.p, end.area);
            }
            // Choked subsonic cell: sonic face on the outgoing characteristic (Benson 1982),
            // u_f = a_f = (γ−1)/(γ+1)·(u_out + 2a/(γ−1)), isentropic from the cell. a_f lies between
            // u_out and a, so the face pressure stays below the cell pressure (bounded) **[S]**.
            let a_s = (g - 1.0) / (g + 1.0) * r_out;
            let p_s = end.p * (a_s / a_e).powf(2.0 * g / (g - 1.0));
            let rho_s = g * p_s / (a_s * a_s);
            let mass = -rho_s * a_s * end.area;
            // Energy: stagnation enthalpy of the cell gas is conserved along the steady nozzle.
            let h_tot = end.h + 0.5 * end.u_in * end.u_in;
            flux(mass, &end.y, h_tot, -a_s, p_s, end.area)
        } else if w_sub >= 0.0 {
            let mass = -rho_sub * w_sub * end.area;
            let h_tot = end.h + 0.5 * end.u_in * end.u_in;
            flux(mass, &end.y, h_tot, -w_sub, self.p_amb, end.area)
        } else {
            // Inflow: the atmosphere is a stagnation reservoir feeding the end through a loss-free
            // orifice of the pipe area, coupled to the pipe's outgoing characteristic by the same
            // bracketed face solve as a valve. This stays consistent when the pipe gas and the
            // ambient air have different entropies (hot exhaust drawing in cold air), where the
            // closed-form single-isentrope solution does not exist.
            let y = self.y_amb;
            let amb = VolumeState {
                p: self.p_amb,
                t: self.t_amb,
                y,
                r: gas.r(&y),
                gamma: gas.gamma(&y, self.t_amb),
                h: gas.h(&y, self.t_amb),
            };
            valve_flux_hinted(gas, end.area, &amb, end, hint)
        }
    }
}
