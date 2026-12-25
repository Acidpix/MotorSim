//! Helpers shared by the boundary models: characteristics, isentropic faces and flux assembly.

use crate::flow::face::{EndState, FaceFlux};
use crate::thermo::mixture::Composition;

/// Outgoing Riemann invariant of a pipe end, `R = w + 2a/(γ−1)` with `w = −u_in` the velocity towards
/// the face. It is carried from the cell centre to the face (Benson 1982).
pub(crate) fn outgoing_invariant(end: &EndState) -> f64 {
    -end.u_in + 2.0 * end.sound_speed() / (end.gamma - 1.0)
}

/// Sound speed and density on the isentrope through `(a_ref, rho_ref, p_ref)` at pressure `p`, from one
/// logarithm and one exponential: `ρ = ρ_ref (p/p_ref)^(1/γ)`, then `a² ∝ p/ρ`.
#[inline]
pub(crate) fn isentropic_pair(a_ref: f64, rho_ref: f64, p_ref: f64, p: f64, gamma: f64) -> (f64, f64) {
    let r = (p / p_ref).max(1e-300);
    let d = (r.ln() / gamma).exp();
    (a_ref * (r / d).sqrt(), rho_ref * d)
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

/// Flux at the end of a pipe whose gas leaves it faster than sound: its thrust `ρu²A + pA` is at least that of the
/// gas arriving, whatever the pressure beyond. Pressure waves cannot enter such a flow, and a back-pressure can
/// only hold it back (shock). The isentropic face of the boundary models does the opposite: at a constant mass
/// flow, `d(ṁu + pA)/dp = A(1 − M²)` is negative, so a back-pressure drew the last cell out faster and faster until
/// its internal energy was gone (blowdown into the exhaust manifold, M ≈ 1.2 at the port outlet).
#[inline]
pub(crate) fn supersonic_outflow(mut f: FaceFlux, end: &EndState) -> FaceFlux {
    let dynamic = end.rho * end.u_in * end.u_in;
    if f.mass < 0.0 && end.u_in < 0.0 && dynamic > end.gamma * end.p {
        f.momentum = f.momentum.max((dynamic + end.p) * end.area);
    }
    f
}
