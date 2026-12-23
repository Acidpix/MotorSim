//! Closed and open ends of a pipe (architecture §7.3; Winterbone & Pearson 2000 ch. 3; Levine &
//! Schwinger 1948 for the end correction).

use super::common::{flux, isentropic_density, isentropic_sound, outgoing_invariant};
use crate::flow::face::{EndState, FaceFlux};
use crate::thermo::mixture::{Composition, GasModel};
use std::f64::consts::PI;

/// Coefficient of the unflanged open-end length correction `δ = 0.6·r` (Levine & Schwinger 1948).
/// The exact value depends on the flange; 0.6 is the usual unflanged approximation (to verify).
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
        let g = end.gamma;
        let r = end.r;
        let a_e = end.sound_speed();
        let r_out = outgoing_invariant(end);
        let a_sub = isentropic_sound(a_e, end.p, self.p_amb, g);
        let rho_sub = isentropic_density(end.rho, end.p, self.p_amb, g);
        let w_sub = r_out - 2.0 * a_sub / (g - 1.0);

        if w_sub >= a_sub {
            // Choked exit: sonic state from the stagnation of the end cell, a* = a0·√(2/(γ+1)) **[S]**.
            // The characteristic at M = 1 would give a different sonic speed (steady flow is not a simple
            // wave), so the critical state is taken from the steady isentropic relation.
            let u_e = end.u_in;
            let a0 = (end.sound_speed().powi(2) + 0.5 * (g - 1.0) * u_e * u_e).sqrt();
            let a_s = a0 * (2.0 / (g + 1.0)).sqrt();
            let p_s = end.p * (a_s / end.sound_speed()).powf(2.0 * g / (g - 1.0));
            let rho_s = g * p_s / (a_s * a_s);
            let mass = -rho_s * a_s * end.area;
            let h_tot = end.h + 0.5 * u_e * u_e;
            flux(mass, &end.y, h_tot, -a_s, p_s, end.area)
        } else if w_sub >= 0.0 {
            let mass = -rho_sub * w_sub * end.area;
            let h_tot = end.h + 0.5 * end.u_in * end.u_in;
            flux(mass, &end.y, h_tot, -w_sub, self.p_amb, end.area)
        } else {
            // Inflow: isentropic from the reservoir (a0, p_amb) and outgoing invariant R. Solving
            // a² + (γ−1)/2·w² = a0² with w = R − 2a/(γ−1) gives a closed quadratic in a.
            let a0 = (g * r * self.t_amb).sqrt();
            let disc = ((1.0 - g) * r * r / 2.0 + (g + 1.0) * a0 * a0 / (g - 1.0)).max(0.0);
            let s = disc.sqrt();
            let a_f = (g - 1.0) / (g + 1.0) * (r_out + s);
            let u_in = ((2.0 * s - (g - 1.0) * r_out) / (g + 1.0)).max(0.0);
            let p_f = self.p_amb * (a_f / a0).powf(2.0 * g / (g - 1.0));
            let rho_f = g * p_f / (a_f * a_f);
            let mass = rho_f * u_in * end.area;
            let h_amb = gas.h(&self.y_amb, self.t_amb);
            flux(mass, &self.y_amb, h_amb, u_in, p_f, end.area)
        }
    }
}
