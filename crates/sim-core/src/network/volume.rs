//! Fixed-volume 0D nodes (plenum, cylinder-like chamber, airbox, muffler) and their connection to a
//! pipe end (architecture §4.3, §3.2).
//!
//! State: lump masses `m_k` (air, fuel vapour, burned gas) and absolute internal energy `U`. Mass and
//! energy are advanced with the fluxes of the boundaries (`dm_k/dt = Σ ṁ·Y_k`, `dU/dt = Σ ṁ·h_0`),
//! the temperature follows from `U` by Newton on [`GasModel::u`], warm-started from the last state.

use crate::flow::face::{EndState, FaceFlux, VolumeState};
use crate::thermo::mixture::{fractions, total, Composition, GasModel};

/// Fixed-volume 0D node.
#[derive(Debug, Clone)]
pub struct Volume0D {
    volume: f64,
    masses: Composition,
    energy: f64,
    t_guess: f64,
    /// Lumped wall conductance `h·A`, W/K **[S]** (zero disables heat transfer).
    pub wall_ha: f64,
    /// Wall temperature imposed from outside, K.
    pub wall_temperature: f64,
    /// Heat given to the walls since construction, J (positive: out of the gas).
    pub heat_out: f64,
}

impl Volume0D {
    /// Volume of `volume` m³ at pressure `p` (Pa), temperature `t` (K) and composition `y`.
    pub fn new(gas: &GasModel, volume: f64, p: f64, t: f64, y: Composition) -> Self {
        let y = fractions(&y);
        let r = gas.r(&y);
        let m_tot = p * volume / (r * t);
        let masses = [m_tot * y[0], m_tot * y[1], m_tot * y[2]];
        let energy = m_tot * gas.u(&y, t);
        Self { volume, masses, energy, t_guess: t, wall_ha: 0.0, wall_temperature: t, heat_out: 0.0 }
    }

    /// Thermodynamic state (pressure, temperature, composition, properties). Updates the temperature
    /// guess used by the next call.
    pub fn state(&mut self, gas: &GasModel) -> VolumeState {
        let m = self.mass();
        let y = fractions(&self.masses);
        let t = gas.t_from_u(&y, self.energy / m, self.t_guess);
        self.t_guess = t;
        let r = gas.r(&y);
        VolumeState { p: m * r * t / self.volume, t, y, r, gamma: gas.gamma(&y, t), h: gas.h(&y, t) }
    }

    /// Advances the state by `dt` with the net flux `net_in` into the volume (the negative of the
    /// flux seen by the pipe end). Masses change by the species fluxes, energy by the energy flux.
    ///
    /// The wall heat, if enabled, uses the last temperature from [`Volume0D::state`] or the previous
    /// step (one-step lag **[S]**). Masses are not clipped: the caller keeps `dt` small enough.
    pub fn apply(&mut self, dt: f64, net_in: &FaceFlux) {
        for (m, s) in self.masses.iter_mut().zip(net_in.species.iter()) {
            *m += dt * s;
        }
        self.energy += dt * net_in.energy;
        if self.wall_ha != 0.0 {
            let q = self.wall_ha * (self.t_guess - self.wall_temperature);
            self.energy -= dt * q;
            self.heat_out += dt * q;
        }
    }

    /// Burns `fuel` kg of the fuel lump with its stoichiometric air at constant energy (complete
    /// combustion, architecture §4.3).
    pub fn burn(&mut self, gas: &GasModel, fuel: f64) {
        if fuel > 0.0 {
            self.masses[1] -= fuel;
            self.masses[2] += fuel * (1.0 + gas.afr_st);
            self.masses[0] -= fuel * gas.afr_st;
        }
    }

    /// Last temperature (from [`Volume0D::state`]), K.
    pub fn temperature(&self) -> f64 {
        self.t_guess
    }

    /// Total gas mass, kg.
    pub fn mass(&self) -> f64 {
        total(&self.masses)
    }

    /// Lump masses, kg.
    pub fn masses(&self) -> Composition {
        self.masses
    }

    /// Absolute internal energy, J.
    pub fn energy(&self) -> f64 {
        self.energy
    }

    /// Volume, m³.
    pub fn volume(&self) -> f64 {
        self.volume
    }
}

/// Flux into a pipe end that opens directly into a 0D volume (no orifice, flow area = pipe area).
///
/// - Volume pressure above the end pressure: inflow to the pipe through the valve coupling of
///   [`super::valve_flux`] (orifice from the volume stagnation state, face on the outgoing
///   characteristic of the pipe), with the effective area `A/√(1+ζ)` of the loss coefficient `loss`
///   (total-pressure loss `ζ·½ρu²` **[SE]**). The transported gas has the volume's total enthalpy.
/// - Otherwise: sudden expansion into the volume (Benson 1982, constant-pressure boundary). The face
///   static pressure is the volume pressure; the face velocity and density follow from the outgoing
///   characteristic of the pipe and the isentrope of its end cell, as in the constant-pressure junction.
///   The outflowing gas carries its total enthalpy, whose kinetic part is dissipated in the volume
///   (energy is conserved). A pipe at rest above the volume pressure therefore starts to discharge, and
///   pressure waves reflect as at an open end. If the characteristic asks for inflow at that pressure
///   (pipe gas moving away from the volume), the face is a wall for this step **[S]**.
///
/// Both branches are characteristic-coupled: the earlier nozzle-only inflow ignored what the pipe
/// end could accept and made small, stiff volumes oscillate from step to step.
pub fn volume_pipe_flux(gas: &GasModel, vol: &VolumeState, end: &EndState, loss: f64) -> FaceFlux {
    volume_pipe_flux_hinted(gas, vol, end, loss, &mut super::valve::FaceHint::default())
}

/// [`volume_pipe_flux`] with the inflow face solve warm-started from `hint` (see
/// [`super::valve::FaceHint`]).
pub fn volume_pipe_flux_hinted(gas: &GasModel, vol: &VolumeState, end: &EndState, loss: f64, hint: &mut super::valve::FaceHint) -> FaceFlux {
    let ap = end.area;
    // Inflow only if the face velocity points into the pipe at the volume pressure: the inflow residual
    // then has its root below it. Otherwise the pipe gas arrives fast enough to enter the volume against
    // the pressure difference; without this test the bracketed solve ended on the discontinuity of its
    // residual at the volume pressure and returned a nearly zero flow, i.e. a wall in front of gas moving
    // at up to 300 m/s, from one step to the next.
    if vol.p > end.p && super::junction::branch_d(end, vol.p).1 > 0.0 {
        let f = super::valve::valve_flux_hinted(gas, ap / (1.0 + loss.max(0.0)).sqrt(), vol, end, hint);
        if f.mass > 0.0 {
            return f;
        }
    }
    let (m, u, _) = super::junction::branch_d(end, vol.p);
    if m.is_nan() || m >= 0.0 {
        return super::boundary::closed_end(end);
    }
    let h0 = end.h + 0.5 * end.u_in * end.u_in;
    super::common::supersonic_outflow(FaceFlux { mass: m, momentum: m * u + ap * vol.p, energy: m * h0, species: [m * end.y[0], m * end.y[1], m * end.y[2]] }, end)
}
