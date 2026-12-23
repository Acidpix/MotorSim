//! Helpers shared by the boundary models: characteristics, isentropic faces and flux assembly.

use crate::flow::face::{EndState, FaceFlux};
use crate::flow::orifice::GasState;
use crate::thermo::mixture::Composition;

/// Outgoing Riemann invariant of a pipe end, `R = w + 2a/(γ−1)` with `w = −u_in` the velocity towards
/// the face. It is carried from the cell centre to the face (Benson 1982).
pub(crate) fn outgoing_invariant(end: &EndState) -> f64 {
    -end.u_in + 2.0 * end.sound_speed() / (end.gamma - 1.0)
}

/// Sound speed on the isentrope through `(a_ref, p_ref)`, evaluated at pressure `p`.
#[inline]
pub(crate) fn isentropic_sound(a_ref: f64, p_ref: f64, p: f64, gamma: f64) -> f64 {
    a_ref * (p / p_ref).max(1e-300).powf((gamma - 1.0) / (2.0 * gamma))
}

/// Density on the isentrope through `(rho_ref, p_ref)`, evaluated at pressure `p`.
#[inline]
pub(crate) fn isentropic_density(rho_ref: f64, p_ref: f64, p: f64, gamma: f64) -> f64 {
    rho_ref * (p / p_ref).max(1e-300).powf(1.0 / gamma)
}

/// Isentropic stagnation state of a face with static pressure `p`, sound speed `a` and velocity `u`
/// (frozen γ and c_p **[S]**).
pub(crate) fn stagnation_of(p: f64, a: f64, u: f64, r: f64, gamma: f64) -> GasState {
    let t = a * a / (gamma * r);
    let cp = gamma * r / (gamma - 1.0);
    let t0 = t + 0.5 * u * u / cp;
    let p0 = p * (t0 / t).powf(gamma / (gamma - 1.0));
    GasState { p: p0, t: t0, r, gamma }
}

/// Assembles the flux of a mass flow `mass` (positive into the pipe) carrying composition `y` and total
/// absolute enthalpy `h_total` (`h + u²/2`), with face velocity `u_in` and face pressure `p` on `area`.
#[inline]
pub(crate) fn flux(mass: f64, y: &Composition, h_total: f64, u_in: f64, p: f64, area: f64) -> FaceFlux {
    FaceFlux {
        mass,
        momentum: mass * u_in + p * area,
        energy: mass * h_total,
        species: [mass * y[0], mass * y[1], mass * y[2]],
    }
}
