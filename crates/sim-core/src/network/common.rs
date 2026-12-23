//! Helpers shared by the boundary models: characteristics, isentropic faces and flux assembly.

use crate::flow::face::{EndState, FaceFlux};
use crate::thermo::mixture::Composition;

/// Outgoing Riemann invariant of a pipe end, `R = w + 2a/(γ−1)` with `w = −u_in` the velocity towards
/// the face. It is carried from the cell centre to the face (Benson 1982).
pub(crate) fn outgoing_invariant(end: &EndState) -> f64 {
    -end.u_in + 2.0 * end.sound_speed() / (end.gamma - 1.0)
}

/// Sound speed and density on the isentrope through `(a_ref, rho_ref, p_ref)` at pressure `p`, from a
/// single logarithm (`exp(k·ln(p/p_ref))` for both powers: cheaper than two `powf`).
#[inline]
pub(crate) fn isentropic_pair(a_ref: f64, rho_ref: f64, p_ref: f64, p: f64, gamma: f64) -> (f64, f64) {
    let lr = (p / p_ref).max(1e-300).ln();
    (a_ref * ((gamma - 1.0) / (2.0 * gamma) * lr).exp(), rho_ref * (lr / gamma).exp())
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
