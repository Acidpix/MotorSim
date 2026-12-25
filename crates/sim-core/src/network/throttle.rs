//! Butterfly throttle and orifices between two pipe ends (architecture §7.3, Heywood 1988 §7).
//!
//! Angles are radians. The plate opening `ψ` is measured from the flow axis: `ψ = π/2` is fully open
//! (the plate parallel to the flow) and `ψ = ψ₀` the closed position.

use super::valve::{valve_flux_hinted, FaceHint};
use crate::flow::face::{EndState, FaceFlux, VolumeState};
use crate::thermo::mixture::GasModel;
use std::f64::consts::FRAC_PI_2;

/// Enables the discharge-coefficient table [SE]. When `false`, [`Throttle::cd`] returns 1.
pub const CD_TABLE_ENABLED: bool = true;

/// Discharge coefficient of a butterfly as a function of the opening in degrees **[SE]**, indicative. Published tests
/// give 0.7 to 1 and a dependence on the pressure ratio too (Holmbom and Eriksson 2018, SAE 2018-01-0876), but no
/// table was found: it only moves the angle that gives a manifold pressure, not the engine at that pressure.
const CD_TABLE: [(f64, f64); 7] =
    [(10.0, 0.35), (20.0, 0.50), (30.0, 0.60), (45.0, 0.70), (60.0, 0.76), (75.0, 0.79), (90.0, 0.80)];

/// Butterfly throttle geometry.
#[derive(Debug, Clone, PartialEq)]
pub struct Throttle {
    /// Bore diameter, m.
    pub bore: f64,
    /// Shaft (spindle) diameter, m.
    pub shaft_diameter: f64,
    /// Closed position of the plate, rad (`ψ₀`, the plate is sealed at this angle).
    pub closed_angle: f64,
}

impl Throttle {
    /// Geometric flow area at opening `opening` (rad), m².
    ///
    /// Exact projection of a thin plate with its spindle (the configuration of Harrington and Bolt 1970, SAE 700150):
    /// the bore, minus the union of the ellipse of the plate (half axes `R` and `kR`, `k = cos ψ/cos ψ₀`) and of the
    /// strip of the spindle (half width `aR`, `a = d_s/D`), for `ψ ∈ [ψ₀, π/2]`. With `F(x) = ½(x√(1−x²) + asin x)`,
    /// `x₁ = √(1−(a/k)²)` the end of the part where the plate hides the spindle (0 when `k ≤ a`) and `x₂ = √(1−a²)`:
    /// `A = D² [F(x₂) − k F(x₁) − a (x₂ − x₁)]`. Zero at the closed angle, monotonic.
    pub fn area(&self, opening: f64) -> f64 {
        let psi = opening.clamp(self.closed_angle, FRAC_PI_2);
        let k = (psi.cos() / self.closed_angle.cos()).clamp(0.0, 1.0);
        let a = (self.shaft_diameter / self.bore).clamp(0.0, 1.0);
        let segment = |x: f64| 0.5 * (x * (1.0 - x * x).sqrt() + x.asin());
        let x1 = if k > a { (1.0 - (a / k).powi(2)).sqrt() } else { 0.0 };
        let x2 = (1.0 - a * a).sqrt();
        (self.bore * self.bore * (segment(x2) - k * segment(x1) - a * (x2 - x1))).max(0.0)
    }

    /// Discharge coefficient at opening `opening` (rad) [SE]: linear interpolation of [`CD_TABLE`],
    /// constant outside it; 1 when the table is disabled.
    pub fn cd(&self, opening: f64) -> f64 {
        if !CD_TABLE_ENABLED {
            return 1.0;
        }
        let deg = opening.to_degrees();
        let first = CD_TABLE[0];
        let last = CD_TABLE[CD_TABLE.len() - 1];
        if deg <= first.0 {
            return first.1;
        }
        if deg >= last.0 {
            return last.1;
        }
        for w in CD_TABLE.windows(2) {
            let (x0, y0) = w[0];
            let (x1, y1) = w[1];
            if deg <= x1 {
                return y0 + (y1 - y0) * (deg - x0) / (x1 - x0);
            }
        }
        last.1
    }
}

/// Orifice of effective area `cd_area` between the ends `a` and `b` of two pipes.
///
/// Returns `(flux into pipe a, flux into pipe b)`; the two are exactly opposite in mass, energy and
/// species. The flow goes from the higher to the lower pressure.
///
/// Coupling: side `a` is characteristic-coupled through [`valve_flux_hinted`]. Side `b` enters through its
/// stagnation state (the gas it can supply), not through its own outgoing characteristic. Full two-sided
/// coupling is not implemented **[S]**; its momentum uses the static pressure of end `b` and a velocity
/// limited to the speed of sound of `b`.
pub fn orifice_between(gas: &GasModel, cd_area: f64, a: &EndState, b: &EndState) -> (FaceFlux, FaceFlux) {
    orifice_between_hinted(gas, cd_area, a, b, &mut FaceHint::default())
}

/// [`orifice_between`] with the face solve warm-started from `hint` (see [`FaceHint`]).
pub fn orifice_between_hinted(gas: &GasModel, cd_area: f64, a: &EndState, b: &EndState, hint: &mut FaceHint) -> (FaceFlux, FaceFlux) {
    let stag_b = b.stagnation_gas();
    let h0_b = b.h + 0.5 * b.u_in * b.u_in;
    let vol_b = VolumeState { p: stag_b.p, t: stag_b.t, y: b.y, r: b.r, gamma: b.gamma, h: h0_b };
    let into_a = valve_flux_hinted(gas, cd_area, &vol_b, a, hint);
    let mass_b = -into_a.mass;
    // Velocity carried into `b`: the mass flux over the end density, at most sonic (a jet entering
    // a pipe from a choked restriction is at most sonic there; the rest of its momentum is lost in
    // the Borda-Carnot mixing) **[S]**. Without the cap a deep vacuum downstream (tip-in from a
    // closed throttle) gives non-physical inflow speeds and an unstable boundary.
    let u_b = (mass_b / (b.rho * b.area)).clamp(-b.sound_speed(), b.sound_speed());
    let into_b = FaceFlux {
        mass: mass_b,
        momentum: mass_b * u_b + b.p * b.area,
        energy: -into_a.energy,
        species: [-into_a.species[0], -into_a.species[1], -into_a.species[2]],
    };
    (into_a, into_b)
}
