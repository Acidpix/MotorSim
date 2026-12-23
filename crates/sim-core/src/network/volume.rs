//! Fixed-volume 0D nodes (plenum, cylinder-like chamber, airbox, muffler) and their connection to a
//! pipe end (architecture §4.3, §3.2).
//!
//! State: lump masses `m_k` (air, fuel vapour, burned gas) and absolute internal energy `U`. Mass and
//! energy are advanced with the fluxes of the boundaries (`dm_k/dt = Σ ṁ·Y_k`, `dU/dt = Σ ṁ·h_0`),
//! the temperature follows from `U` by Newton on [`GasModel::u`], warm-started from the last state.

use crate::flow::face::{EndState, FaceFlux, VolumeState};
use crate::flow::orifice::{critical_pressure_ratio, mass_flow};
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
/// - Inflow to the pipe: isentropic nozzle from the volume to the end static pressure, with the
///   loss coefficient `loss` (total-pressure loss `ζ·½ρu²`, area factor `1/√(1+ζ)` **[SE]**). The
///   face pressure is the end static pressure and the transported gas has the volume's total enthalpy.
/// - Outflow from the pipe: sudden expansion into the volume. The face pressure is the volume pressure
///   and the kinetic energy of the outflowing gas is dissipated into the volume (energy is conserved).
///
/// The two one-way parts are added, which is continuous at the switch between them; their simultaneous
/// action (pipe gas pushing out against a higher volume pressure) is approximate **[S]**.
pub fn volume_pipe_flux(gas: &GasModel, vol: &VolumeState, end: &EndState, loss: f64) -> FaceFlux {
    let _ = gas;
    let ap = end.area;
    let a_nozzle = ap / (1.0 + loss.max(0.0)).sqrt();
    let m_in = mass_flow(a_nozzle, &vol.gas(), end.p);
    let w_e = -end.u_in;
    let m_out = if w_e > 0.0 { end.rho * w_e * ap } else { 0.0 };

    // Exit speed of the nozzle (isentropic from the volume, choked exit pressure at most).
    let g = vol.gamma;
    let u_nozzle = if m_in > 0.0 {
        let p_exit = end.p.max(critical_pressure_ratio(g) * vol.p);
        let cp = g * vol.r / (g - 1.0);
        let t_exit = vol.t * (p_exit / vol.p).powf((g - 1.0) / g);
        (2.0 * cp * (vol.t - t_exit)).max(0.0).sqrt()
    } else {
        0.0
    };

    let mass = m_in - m_out;
    // Face pressure: the end pressure while the volume feeds the pipe; otherwise (outflow, or pipe
    // gas at rest against a lower volume pressure) the volume pressure of the sudden expansion, so
    // that a pipe at rest above the volume pressure starts discharging.
    let p_face = if m_out > 0.0 || m_in <= 0.0 { vol.p } else { end.p };
    let momentum = m_in * u_nozzle + m_out * w_e + ap * p_face;
    let energy = m_in * vol.h - m_out * (end.h + 0.5 * w_e * w_e);
    let species =
        [m_in * vol.y[0] - m_out * end.y[0], m_in * vol.y[1] - m_out * end.y[1], m_in * vol.y[2] - m_out * end.y[2]];
    FaceFlux { mass, momentum, energy, species }
}
