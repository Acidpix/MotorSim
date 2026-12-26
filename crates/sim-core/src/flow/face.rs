//! Interface types shared by the 1D pipe solver, its boundary conditions and the 0D volumes
//! (architecture §3.2).
//!
//! Every boundary of the gas network is a *face* between a pipe end and something else (a 0D volume
//! through a valve, the atmosphere, a junction with other pipe ends, a throttle, a closed end). A
//! boundary model reads the [`EndState`] of the pipe cell adjacent to the face (and the
//! [`VolumeState`] of a 0D volume if any) and returns one [`FaceFlux`]. The flux is computed once and
//! applied with opposite signs on both sides, so mass, energy and species are conserved to round-off.
//!
//! Sign convention: everything is expressed along the **inward normal of the pipe end** (pointing
//! from the face into the pipe). For the left end the inward normal is +x, for the right end −x.
//! A positive `FaceFlux::mass` therefore always means "gas enters the pipe through this end".
//!
//! Energies are **absolute** (formation enthalpies included, see `thermo::mixture`), so the energy
//! flux of a mass flow `ṁ` is `ṁ · (h_abs + v²/2)` and combustion stays a species conversion.

use crate::flow::orifice::GasState;
use crate::thermo::mixture::Composition;

/// Which end of a pipe.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, serde::Serialize, serde::Deserialize)]
pub enum End {
    /// x = 0, inward normal +x.
    Left,
    /// x = L, inward normal −x.
    Right,
}

impl End {
    /// Inward normal along the pipe axis: +1 for the left end, −1 for the right end.
    pub fn normal(self) -> f64 {
        match self {
            End::Left => 1.0,
            End::Right => -1.0,
        }
    }
}

/// Primitive gas state of the pipe cell adjacent to a boundary face.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EndState {
    /// Density, kg/m³.
    pub rho: f64,
    /// Velocity along the inward normal of the end, m/s (> 0: gas moving into the pipe, away from
    /// the face).
    pub u_in: f64,
    /// Static pressure, Pa.
    pub p: f64,
    /// Static temperature, K.
    pub t: f64,
    /// Lump mass fractions (air, fuel vapour, burned gas), summing to 1.
    pub y: Composition,
    /// Specific gas constant, J/(kg·K).
    pub r: f64,
    /// Ratio of specific heats at `t`, frozen over the step **[S]** (architecture §7.1).
    pub gamma: f64,
    /// Absolute specific enthalpy at `t`, J/kg.
    pub h: f64,
    /// Cross-section of the boundary face, m².
    pub area: f64,
    /// Length of the end cell, m.
    pub dx: f64,
}

impl EndState {
    /// Speed of sound, m/s.
    pub fn sound_speed(&self) -> f64 {
        (self.gamma * self.p / self.rho).sqrt()
    }

    /// Static state as seen by the orifice equations.
    pub fn static_gas(&self) -> GasState {
        GasState { p: self.p, t: self.t, r: self.r, gamma: self.gamma }
    }

    /// Isentropic stagnation state with frozen γ and c_p **[S]**.
    pub fn stagnation_gas(&self) -> GasState {
        let cp = self.gamma * self.r / (self.gamma - 1.0);
        let t0 = self.t + 0.5 * self.u_in * self.u_in / cp;
        let p0 = self.p * (t0 / self.t).powf(self.gamma / (self.gamma - 1.0));
        GasState { p: p0, t: t0, r: self.r, gamma: self.gamma }
    }
}

/// Thermodynamic state of a 0D volume (cylinder, plenum, airbox, muffler chamber…) seen by a
/// boundary: velocity is zero, so static = stagnation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct VolumeState {
    /// Pressure, Pa.
    pub p: f64,
    /// Temperature, K.
    pub t: f64,
    /// Lump mass fractions.
    pub y: Composition,
    /// Specific gas constant, J/(kg·K).
    pub r: f64,
    /// Ratio of specific heats at `t`.
    pub gamma: f64,
    /// Absolute specific enthalpy at `t`, J/kg.
    pub h: f64,
}

impl VolumeState {
    /// State as seen by the orifice equations.
    pub fn gas(&self) -> GasState {
        GasState { p: self.p, t: self.t, r: self.r, gamma: self.gamma }
    }

    /// Density, kg/m³.
    pub fn rho(&self) -> f64 {
        self.p / (self.r * self.t)
    }
}

/// Fluxes through a boundary face, along the inward normal of the pipe end (see the module doc).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct FaceFlux {
    /// Mass flow into the pipe, kg/s.
    pub mass: f64,
    /// Rate of inward-normal momentum entering the pipe, including the pressure force:
    /// `ṁ·u_in + p_face·A`, N. The pipe converts it to axial momentum with [`End::normal`].
    pub momentum: f64,
    /// Total (absolute) energy flow into the pipe, `ṁ·(h + u²/2)`, W.
    pub energy: f64,
    /// Lump mass flows into the pipe, kg/s (sum = `mass`).
    pub species: Composition,
}

impl FaceFlux {
    /// No flow at all (also no pressure force: use [`FaceFlux::wall`] for a closed end).
    pub fn zero() -> Self {
        Self::default()
    }

    /// Closed end (reflecting wall): only the pressure force `p·A`.
    pub fn wall(p: f64, area: f64) -> Self {
        FaceFlux { momentum: p * area, ..Self::default() }
    }

    /// Advective flux of a mass flow `mass` (> 0 into the pipe) carrying gas of composition `y`,
    /// absolute enthalpy `h` and inward velocity `u_in`, with face pressure `p` on area `area`.
    pub fn advective(mass: f64, y: &Composition, h: f64, u_in: f64, p: f64, area: f64) -> Self {
        FaceFlux {
            mass,
            momentum: mass * u_in + p * area,
            energy: mass * (h + 0.5 * u_in * u_in),
            species: [mass * y[0], mass * y[1], mass * y[2]],
        }
    }

    /// `self + k·other`.
    pub fn axpy(&self, k: f64, other: &FaceFlux) -> Self {
        FaceFlux {
            mass: self.mass + k * other.mass,
            momentum: self.momentum + k * other.momentum,
            energy: self.energy + k * other.energy,
            species: [
                self.species[0] + k * other.species[0],
                self.species[1] + k * other.species[1],
                self.species[2] + k * other.species[2],
            ],
        }
    }

    /// Flux scaled by `k`.
    pub fn scaled(&self, k: f64) -> Self {
        FaceFlux::zero().axpy(k, self)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn advective_flux_is_consistent() {
        let y = [0.9, 0.06, 0.04];
        let f = FaceFlux::advective(0.02, &y, 3.0e5, 40.0, 1.1e5, 1e-3);
        assert!((f.species.iter().sum::<f64>() - f.mass).abs() < 1e-15);
        assert!((f.momentum - (0.02 * 40.0 + 110.0)).abs() < 1e-12);
        let g = f.axpy(-1.0, &f);
        assert_eq!(g.mass, 0.0);
    }

    #[test]
    fn stagnation_at_rest_equals_static() {
        let e = EndState { rho: 1.2, u_in: 0.0, p: 1e5, t: 290.0, y: [1.0, 0.0, 0.0], r: 287.0, gamma: 1.4, h: 0.0, area: 1e-3, dx: 0.01 };
        let s = e.stagnation_gas();
        assert_eq!(s.p, 1e5);
        assert_eq!(s.t, 290.0);
    }
}
