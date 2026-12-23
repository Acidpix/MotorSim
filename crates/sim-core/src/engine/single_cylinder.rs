//! Single-cylinder four-stroke spark-ignition engine with constant-pressure port reservoirs
//! (milestone 1).
//!
//! One fixed step `dt = 1/(N·48 kHz)` advances, with Heun's method (RK2), the cylinder gas
//! (lump masses, total internal energy, unburned entropy), the entrained flame mass, the crank angle
//! and speed. Fluxes (valves, wall heat) are evaluated from the stage states and their Heun average
//! is applied identically to the cylinder and to the bookkeeping accumulators, so mass and energy
//! balances close to round-off. Wall temperatures are frozen during a gas step and the wall network
//! advances every millisecond with the heat actually exchanged (architecture §3.3, §6.1).
//!
//! Milestone-1 simplifications **[S]**: no ducts (ports open onto infinite reservoirs; gas flowing
//! back into a reservoir is lost and the reservoir always supplies its own fixed state); the head
//! port walls exchange heat only by conduction (gas-side port heat transfer arrives with ducts in
//! milestone 2); all plugs of a cylinder fire together (one common flame radius).

use std::f64::consts::{PI, TAU};

use super::config::{CombustionKind, EngineConfig, Reservoir, ThermalStart};
use super::duct_runtime::{DuctRuntime, Mouth};
use super::starter::Starter;
use crate::flow::face::{FaceFlux, VolumeState};
use crate::combustion::entrainment::{entrainment_rates, EntrainmentInputs, TurbulenceModel};
use crate::combustion::flame_geometry::FlameTables;
use crate::combustion::knock::KnockIntegrator;
use crate::combustion::laminar_speed::laminar_flame_speed_isooctane;
use crate::combustion::wiebe::Wiebe;
use crate::cylinder::{CylinderState, Thermo, ZoneError, ZoneMode};
use crate::flow::orifice::{signed_mass_flow, GasState};
use crate::flow::valve::ValveKind;
use crate::friction::chen_flynn::ChenFlynn;
use crate::heat::woschni::{WoschniPhase, WoschniReference};
use crate::load::Load;
use crate::network;
use crate::thermal::engine_walls::{EngineWalls, EngineWallsSpec, WallValveSpec};
use crate::thermal::network::NodeId;
use crate::thermo::mixture::{fractions, total, Composition, GasModel, AIR, BURNED, FUEL};
use crate::thermo::transport::air_viscosity;
use crate::units::{Angle, P_STD};

/// Base audio rate, Hz (architecture §3.3).
pub const BASE_RATE: f64 = 48_000.0;
/// Four-stroke cycle angle, rad.
pub const CYCLE: f64 = 4.0 * PI;
/// Initial flame-kernel radius at each plug, m **[S]** (architecture §5.2).
pub const KERNEL_RADIUS: f64 = 1.0e-3;
/// Time constant with which end gas is consumed once knock starts, s **[SE]**: knock releases the
/// remaining charge within a fraction of a millisecond (Heywood 1988 §9.6.2, order of magnitude).
pub const KNOCK_BURN_TIME: f64 = 1.0e-4;
/// Wall network time step, s (architecture §3.3).
pub const THERMAL_STEP: f64 = 1.0e-3;
/// Crankcase pressure acting under the piston, Pa (ventilated crankcase at ambient) **[S]**.
pub const CRANKCASE_PRESSURE: f64 = P_STD.0;

/// Simulation error.
#[derive(Debug, thiserror::Error)]
pub enum SimError {
    /// Two-zone thermodynamic solver failure.
    #[error(transparent)]
    Zone(#[from] ZoneError),
    /// Invalid configuration.
    #[error("invalid configuration: {0}")]
    Config(String),
}

/// Integrated state.
#[derive(Debug, Clone, Copy, PartialEq)]
struct X {
    st: CylinderState,
    /// Entrained mass of the flame model, kg.
    m_e: f64,
    /// Unwrapped crank angle, rad (0 = firing TDC of the first cycle).
    theta: f64,
    /// Crank speed, rad/s.
    omega: f64,
}

impl X {
    fn axpy(&self, k: f64, d: &X) -> X {
        let mut r = *self;
        for i in 0..3 {
            r.st.mu[i] += k * d.st.mu[i];
            r.st.mb[i] += k * d.st.mb[i];
        }
        r.st.u += k * d.st.u;
        r.st.s_u += k * d.st.s_u;
        r.m_e += k * d.m_e;
        r.theta += k * d.theta;
        r.omega += k * d.omega;
        r
    }

    fn zero() -> X {
        X { st: CylinderState { mu: [0.0; 3], mb: [0.0; 3], u: 0.0, s_u: 0.0 }, m_e: 0.0, theta: 0.0, omega: 0.0 }
    }
}

/// Which side of the cylinder a valve connects to.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Side {
    Intake,
    Exhaust,
}

/// Wall surface of the combustion chamber and the thermal node that receives its heat.
#[derive(Debug, Clone, Copy)]
enum Surface {
    HeadFace,
    Valve(usize),
    Piston,
    Liner(usize),
}

const MAX_SURFACES: usize = 32;

/// Rates (per second) produced by one derivative evaluation, used for bookkeeping.
#[derive(Debug, Clone, Copy)]
struct Aux {
    /// Lump mass rates into the cylinder through intake / exhaust valves, kg/s.
    m_in: [Composition; 2],
    /// Enthalpy rates into the cylinder through intake / exhaust valves, W.
    h_in: [f64; 2],
    /// Mass rate × temperature of gas leaving through the exhaust (for the mean exhaust temperature).
    mt_exhaust_out: f64,
    /// Mass rate leaving through the exhaust, kg/s.
    m_exhaust_out: f64,
    /// Piston work rate p·dV/dt, W.
    work: f64,
    /// Heat rate to each surface, W.
    q: [f64; MAX_SURFACES],
    /// Total wall heat rate, W.
    q_total: f64,
    /// Gas torque, N·m.
    torque_gas: f64,
    /// Friction power, W.
    friction: f64,
    /// Flux into the intake / exhaust port pipes (ducted engines), along the pipe inward normal.
    port_flux: [FaceFlux; 2],
}

impl Aux {
    fn zero() -> Self {
        Aux { m_in: [[0.0; 3]; 2], h_in: [0.0; 2], mt_exhaust_out: 0.0, m_exhaust_out: 0.0, work: 0.0, q: [0.0; MAX_SURFACES], q_total: 0.0, torque_gas: 0.0, friction: 0.0, port_flux: [FaceFlux::zero(); 2] }
    }

    fn avg(a: &Aux, b: &Aux) -> Aux {
        let mut r = Aux::zero();
        for s in 0..2 {
            for k in 0..3 {
                r.m_in[s][k] = 0.5 * (a.m_in[s][k] + b.m_in[s][k]);
            }
            r.h_in[s] = 0.5 * (a.h_in[s] + b.h_in[s]);
        }
        r.mt_exhaust_out = 0.5 * (a.mt_exhaust_out + b.mt_exhaust_out);
        r.m_exhaust_out = 0.5 * (a.m_exhaust_out + b.m_exhaust_out);
        r.work = 0.5 * (a.work + b.work);
        for i in 0..MAX_SURFACES {
            r.q[i] = 0.5 * (a.q[i] + b.q[i]);
        }
        r.q_total = 0.5 * (a.q_total + b.q_total);
        r.torque_gas = 0.5 * (a.torque_gas + b.torque_gas);
        r.friction = 0.5 * (a.friction + b.friction);
        for s in 0..2 {
            r.port_flux[s] = a.port_flux[s].scaled(0.5).axpy(0.5, &b.port_flux[s]);
        }
        r
    }
}

/// Cumulative bookkeeping since construction (for conservation checks).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Totals {
    /// Lump masses that entered the cylinder (net, both sides), kg.
    pub mass_in: Composition,
    /// Enthalpy that entered the cylinder (net, absolute), J.
    pub enthalpy_in: f64,
    /// Piston work done by the gas, J.
    pub work: f64,
    /// Heat lost to the walls, J.
    pub wall_heat: f64,
    /// Friction work, J.
    pub friction: f64,
}

/// One point of the recorded in-cylinder trace.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TracePoint {
    /// Crank angle relative to firing TDC, degrees in (−360, 360].
    pub angle_deg: f64,
    /// Cylinder pressure, Pa.
    pub p: f64,
    /// Cylinder volume, m³.
    pub v: f64,
    /// Unburned (or single-zone) temperature, K.
    pub t_u: f64,
    /// Burned-zone temperature, K.
    pub t_b: f64,
    /// Burned mass fraction of the charge.
    pub x_b: f64,
    /// Flame radius, m.
    pub flame_radius: f64,
    /// Lift of the first intake valve, m.
    pub lift_intake: f64,
    /// Lift of the first exhaust valve, m.
    pub lift_exhaust: f64,
    /// Mass flow into the cylinder through the intake valves, kg/s.
    pub mdot_intake: f64,
    /// Mass flow into the cylinder through the exhaust valves, kg/s (negative when exhausting).
    pub mdot_exhaust: f64,
}

/// Kind of a mechanical impact (structure-borne noise source, architecture §13.3).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ImpactKind {
    /// Valve landing on its seat.
    ValveSeat,
    /// Piston slap: reversal of the piston side force.
    PistonSlap,
}

/// One mechanical impact during the last step.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ImpactEvent {
    /// Kind.
    pub kind: ImpactKind,
    /// Moving mass, kg.
    pub mass: f64,
    /// Normal impact velocity, m/s.
    pub velocity: f64,
}

/// Gas state at an open pipe end during the last step (acoustic sources).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MouthState {
    /// Mass flow out of the duct, kg/s.
    pub mdot_out: f64,
    /// Axial velocity, positive outward, m/s.
    pub velocity: f64,
    /// Density, kg/m³.
    pub density: f64,
    /// Temperature, K.
    pub temperature: f64,
    /// Mouth diameter, m.
    pub diameter: f64,
}

/// Radial clearance between piston skirt and liner used for the slap impact velocity, m **[SE]**
/// (typical cold clearance 20–50 µm; Heywood 1988 §13.x, to verify).
pub const PISTON_CLEARANCE: f64 = 30e-6;
/// Share of the reciprocating mass carried by the piston assembly (the rest is the rod small end) **[S]**.
pub const PISTON_MASS_SHARE: f64 = 0.7;

/// Results of one complete cycle.
#[derive(Debug, Clone, PartialEq)]
pub struct CycleResult {
    /// Mean engine speed, rpm.
    pub rpm: f64,
    /// Net indicated mean effective pressure, Pa.
    pub imep: f64,
    /// Friction mean effective pressure, Pa.
    pub fmep: f64,
    /// Brake mean effective pressure, Pa.
    pub bmep: f64,
    /// Brake torque, N·m.
    pub torque: f64,
    /// Brake power, W.
    pub power: f64,
    /// Volumetric efficiency (air basis, intake reservoir density; Heywood 1988 eq. 2.27).
    pub volumetric_efficiency: f64,
    /// Brake specific fuel consumption, g/kWh (∞ if no brake work).
    pub bsfc: f64,
    /// Brake fuel conversion efficiency.
    pub brake_efficiency: f64,
    /// Peak cylinder pressure, Pa.
    pub p_max: f64,
    /// Angle of peak pressure, deg ATDC.
    pub angle_p_max: f64,
    /// Angles at 10 / 50 / 90 % burned mass, deg ATDC.
    pub burn_angles: [Option<f64>; 3],
    /// Knock onset angle, deg ATDC.
    pub knock_angle: Option<f64>,
    /// Fuel mass inducted, kg.
    pub fuel_mass: f64,
    /// Air mass inducted, kg.
    pub air_mass: f64,
    /// Residual (burned) mass fraction at intake valve closing.
    pub residual_fraction: f64,
    /// Mass-averaged temperature of the gas leaving through the exhaust valves, K.
    pub exhaust_temperature: f64,
    /// Fractions of the fuel energy (m_f·LHV): brake work, friction, wall heat, exhaust and rest.
    pub energy_split: [f64; 4],
    /// Wall temperatures at the end of the cycle, K: head face, hottest exhaust valve, piston,
    /// top liner segment, coolant, oil.
    pub wall_temperatures: [f64; 6],
}

#[derive(Debug, Clone, Default)]
struct CycleAcc {
    start_time: f64,
    angle_sum: f64,
    work: f64,
    friction: f64,
    wall_heat: f64,
    m_in_intake: Composition,
    m_in_exhaust: Composition,
    mt_out: f64,
    m_out: f64,
    p_max: f64,
    angle_p_max: f64,
    burn_angles: [Option<f64>; 3],
    knock_angle: Option<f64>,
    residual: f64,
    u_start: f64,
}

#[derive(Debug, Clone, Default)]
struct Combustion {
    active: bool,
    /// Charge mass when the spark fired, kg.
    m_charge: f64,
    knocking: bool,
    wiebe: Wiebe,
    /// Cycle-to-cycle multiplier of the turbulence intensity u′ (1 without variability).
    u_factor: f64,
}

/// The single-cylinder engine simulation.
#[derive(Clone)]
pub struct SingleCylinderEngine {
    /// Configuration.
    pub cfg: EngineConfig,
    /// Gas model.
    pub gas: GasModel,
    /// Thermal model of the structure.
    pub walls: EngineWalls,
    /// Load on the crankshaft.
    pub load: Load,
    flame: Option<FlameTables>,
    x: X,
    mode: ZoneMode,
    th: Thermo,
    dt: f64,
    time: f64,
    deck_gap: f64,
    y_intake: Composition,
    h_intake: f64,
    y_exhaust: Composition,
    h_exhaust: f64,
    surfaces: Vec<(Surface, NodeId)>,
    valve_seated: Vec<bool>,
    ivc_ref: Option<WoschniReference>,
    rho_ivc: f64,
    after_spark: bool,
    knock: KnockIntegrator,
    comb: Combustion,
    fmep: f64,
    p_max_prev: f64,
    thermal_counter: usize,
    thermal_every: usize,
    totals: Totals,
    acc: CycleAcc,
    /// Results of the last completed cycle.
    pub last_cycle: Option<CycleResult>,
    /// Number of completed cycles.
    pub cycles: usize,
    /// Record the in-cylinder trace of each cycle.
    pub record_trace: bool,
    trace: Vec<TracePoint>,
    /// Trace of the last completed cycle (if recording).
    pub last_trace: Vec<TracePoint>,
    node_energy: Vec<f64>,
    friction_energy: f64,
    /// Intake and exhaust ducts (milestone 2); `None` with constant-pressure reservoirs.
    pub ducts: Option<DuctRuntime>,
    /// Head-port pipes of each side and the share of their wall heat received by the valve backs.
    head_ports: [Vec<usize>; 2],
    valve_back_share: [f64; 2],
    /// Cumulative heat from the head-port gas to the engine structure, J.
    port_heat: f64,
    /// Electric starter.
    pub starter: Starter,
    /// Ignition switched on (sparks fire).
    pub ignition: bool,
    /// Impacts that happened during the last step.
    pub impacts: Vec<ImpactEvent>,
    rng: u64,
    side_force_prev: f64,
    decompressor_valve: usize,
}

impl SingleCylinderEngine {
    /// Builds the engine at `speed` (rad/s), held by an ideal dynamometer.
    pub fn new(cfg: EngineConfig, speed: f64) -> Result<Self, SimError> {
        let gas = GasModel::new(cfg.fuel.clone());
        let deck_gap = cfg
            .chamber
            .gap_for_volume(cfg.kin.clearance_volume())
            .ok_or_else(|| SimError::Config("compression ratio too high for the chamber".into()))?;
        cfg.layout.validate(cfg.min_bridge).map_err(|e| SimError::Config(e.to_string()))?;

        // Flame tables (for both flame and Wiebe models: the Wiebe model uses them for wetted areas).
        let points: Vec<[f64; 3]> = cfg
            .layout
            .plugs
            .iter()
            .map(|p| cfg.chamber.plug_point(p.x.si(), p.y.si(), p.protrusion.si()))
            .collect();
        let stroke = cfg.kin.s_max() - cfg.kin.s_min();
        let flame = (!points.is_empty()).then(|| {
            FlameTables::compute(&cfg.chamber, &points, deck_gap, deck_gap + stroke, cfg.flame_table_size.0, cfg.flame_table_size.1)
        });
        let mut comb = Combustion::default();
        if cfg.combustion == CombustionKind::Wiebe && !points.is_empty() {
            let protrusion = cfg.layout.plugs[0].protrusion.si();
            let l_n = FlameTables::max_travel_distance(&cfg.chamber, &points, deck_gap);
            let l_ref = FlameTables::max_travel_distance(&cfg.chamber, &[cfg.chamber.plug_point(0.0, 0.0, protrusion)], deck_gap);
            comb.wiebe = Wiebe { duration: Angle::new(cfg.wiebe_duration), ..Wiebe::default() }.scaled_for_travel(l_n, l_ref);
        }

        // Thermal model.
        let valves: Vec<WallValveSpec> = cfg
            .layout
            .valves
            .iter()
            .map(|v| WallValveSpec {
                exhaust: matches!(v.kind, ValveKind::Exhaust),
                mass: v.mass.si(),
                face_area: v.face_area(),
                seat_contact_area: v.seat_contact_area(),
                stem_diameter: v.stem_diameter.si(),
            })
            .collect();
        let mut spec = EngineWallsSpec::typical(cfg.kin.bore.si(), stroke, valves);
        spec.deck_clearance = deck_gap;
        spec.ambient_temperature = cfg.ambient_temperature;
        spec.initial_temperature = cfg.ambient_temperature;
        let mut walls = EngineWalls::build(&spec);
        walls.net.set_capacity_scale(cfg.thermal_acceleration);
        let mut surfaces = vec![(Surface::HeadFace, walls.head_face), (Surface::Piston, walls.piston)];
        for (i, &n) in walls.valves.iter().enumerate() {
            surfaces.push((Surface::Valve(i), n));
        }
        for (i, &n) in walls.liner.iter().enumerate() {
            surfaces.push((Surface::Liner(i), n));
        }
        if surfaces.len() > MAX_SURFACES {
            return Err(SimError::Config("too many wall surfaces".into()));
        }

        // With ducts, the reference intake state (volumetric efficiency, initial charge) is ambient.
        let mut cfg = cfg;
        if cfg.ducts.is_some() {
            cfg.intake = Reservoir { p: cfg.ambient_pressure, t: cfg.ambient_temperature };
        }
        // Ports and initial charge: cylinder at BDC-like intake conditions with some residual.
        let y_intake = gas.fresh_mixture(cfg.phi, 0.0);
        let y_exhaust = fractions(&gas.burn(&y_intake));
        let h_intake = gas.h(&y_intake, cfg.intake.t);
        let h_exhaust = gas.h(&y_exhaust, cfg.exhaust.t);
        let theta0 = -PI; // start at BDC before the firing TDC: compression stroke, valves closed
        let v0 = cfg.kin.volume(theta0);
        let y0 = gas.fresh_mixture(cfg.phi, 0.08);
        let t0 = 330.0;
        let m0 = cfg.intake.p * v0 / (gas.r(&y0) * t0);
        let st = CylinderState::single(&gas, [y0[0] * m0, y0[1] * m0, y0[2] * m0], t0);
        let th = Thermo { p: cfg.intake.p, t_u: t0, t_b: t0, t_mean: t0, iterations: 0 };
        let dt = 1.0 / (cfg.rate_multiplier as f64 * BASE_RATE);
        let n_valves = cfg.layout.valves.len();
        let ducts = cfg.ducts.clone().map(|sys| {
            let mut d = DuctRuntime::new(sys, &gas, cfg.ambient_pressure, cfg.ambient_temperature, y_intake, y_exhaust, [1.0, 0.0, 0.0]);
            d.set_capacity_scale(cfg.thermal_acceleration);
            d.throttle = cfg.throttle;
            d.idle = cfg.idle_throttle;
            d
        });
        let mut head_ports = [Vec::new(), Vec::new()];
        let mut valve_back_share = [0.0; 2];
        if let Some(d) = &ducts {
            for (s, kind) in [ValveKind::Intake, ValveKind::Exhaust].into_iter().enumerate() {
                head_ports[s] = d.head_ports(kind);
                // Share of the port gas heat taken by the valve tulips and stems: their wetted area
                // (≈ face area, back of the tulip) over the total wetted area of the port **[S]**.
                let backs: f64 = cfg.layout.valves.iter().filter(|v| v.kind == kind).map(|v| v.face_area()).sum();
                let wall: f64 = head_ports[s]
                    .iter()
                    .map(|&i| {
                        let p = &d.sys.pipes[i];
                        PI * 0.5 * (p.d_left + p.d_right) * p.length
                    })
                    .sum();
                valve_back_share[s] = if wall + backs > 0.0 { backs / (wall + backs) } else { 0.0 };
            }
        }

        let mut e = Self {
            gas,
            walls,
            load: Load::ImposedSpeed { omega: speed },
            flame,
            x: X { st, m_e: 0.0, theta: theta0, omega: speed },
            mode: ZoneMode::Single,
            th,
            dt,
            time: 0.0,
            deck_gap,
            y_intake,
            h_intake,
            y_exhaust,
            h_exhaust,
            surfaces,
            valve_seated: vec![true; n_valves],
            ivc_ref: None,
            rho_ivc: m0 / v0,
            after_spark: false,
            knock: KnockIntegrator::new(),
            comb,
            fmep: 0.0,
            p_max_prev: 40e5,
            thermal_counter: 0,
            thermal_every: (THERMAL_STEP / dt).round().max(1.0) as usize,
            totals: Totals::default(),
            acc: CycleAcc::default(),
            last_cycle: None,
            cycles: 0,
            record_trace: false,
            trace: Vec::new(),
            last_trace: Vec::new(),
            node_energy: Vec::new(),
            friction_energy: 0.0,
            ducts,
            head_ports,
            valve_back_share,
            port_heat: 0.0,
            starter: cfg.starter,
            ignition: true,
            impacts: Vec::with_capacity(8),
            rng: cfg.seed ^ 0x9E37_79B9_7F4A_7C15,
            side_force_prev: 0.0,
            decompressor_valve: cfg.layout.valves.iter().position(|v| v.kind == ValveKind::Exhaust).unwrap_or(usize::MAX),
            cfg,
        };
        e.node_energy = vec![0.0; e.walls.net.node_count()];
        e.th = e.x.st.thermo(&e.gas, ZoneMode::Single, v0, &th)?;
        e.fmep = e.cfg.friction.fmep(e.p_max_prev, e.cfg.kin.mean_piston_speed(speed));
        e.acc.start_time = 0.0;
        e.acc.u_start = e.x.st.u;
        // Mid-cycle start: the first "cycle" is partial and is discarded.
        e.acc.angle_sum = f64::NAN;
        if e.cfg.thermal_start == ThermalStart::Warm {
            // Typical warm temperatures as a starting guess, refined by `warm_up`.
            for (i, n) in [(e.walls.coolant, 363.0), (e.walls.oil, 370.0)] {
                e.walls.net.set_temperature(i, n);
            }
        }
        Ok(e)
    }

    /// Internal time step, s.
    pub fn dt(&self) -> f64 {
        self.dt
    }

    /// Simulated time, s.
    pub fn time(&self) -> f64 {
        self.time
    }

    /// Unwrapped crank angle, rad.
    pub fn theta(&self) -> f64 {
        self.x.theta
    }

    /// Crank speed, rad/s.
    pub fn omega(&self) -> f64 {
        self.x.omega
    }

    /// Current pressure / temperatures.
    pub fn thermo(&self) -> Thermo {
        self.th
    }

    /// Current zone mode.
    pub fn zone_mode(&self) -> ZoneMode {
        self.mode
    }

    /// Cylinder state (masses, energy).
    pub fn cylinder(&self) -> &CylinderState {
        &self.x.st
    }

    /// Cumulative bookkeeping.
    pub fn totals(&self) -> Totals {
        self.totals
    }

    /// Sets the speed held by the dynamometer (switches to an imposed-speed load).
    pub fn set_speed(&mut self, omega: f64) {
        self.load = Load::ImposedSpeed { omega };
        self.x.omega = omega;
    }

    /// Crank angle relative to firing TDC, deg in (−360, 360].
    pub fn angle_atdc_deg(theta: f64) -> f64 {
        let mut a = theta.rem_euclid(CYCLE);
        if a > PI * 2.0 {
            a -= CYCLE;
        }
        a.to_degrees()
    }

    fn lift(&self, valve: usize, theta: f64) -> f64 {
        let v = &self.cfg.layout.valves[valve];
        let law = match v.kind {
            ValveKind::Intake => &self.cfg.intake_law,
            ValveKind::Exhaust => &self.cfg.exhaust_law,
        };
        let base = v.lift(law, theta);
        if valve == self.decompressor_valve {
            let a = Self::angle_atdc_deg(theta).to_radians();
            base.max(self.cfg.decompressor.lift_at(a, self.x.omega))
        } else {
            base
        }
    }

    /// Current lift of valve `i`, m (decompressor included).
    pub fn valve_lift(&self, i: usize) -> f64 {
        self.lift(i, self.x.theta)
    }

    /// Gap between piston crown and deck plane at TDC, m.
    pub fn deck_gap(&self) -> f64 {
        self.deck_gap
    }

    /// Burned fraction of the charge given the burned-zone mass (0 outside combustion).
    pub(crate) fn burned_fraction(&self, burned: f64) -> f64 {
        if self.comb.active && self.comb.m_charge > 0.0 { (burned / self.comb.m_charge).clamp(0.0, 1.0) } else { 0.0 }
    }

    /// Flame radius around each plug, m (0 outside combustion).
    pub fn current_flame_radius(&self) -> f64 {
        self.flame_radius(&self.x.st, &self.th, self.x.m_e, self.gap(self.x.theta))
    }

    fn any_valve_open(&self, theta: f64) -> bool {
        (0..self.cfg.layout.valves.len()).any(|i| self.lift(i, theta) > 0.0)
    }

    fn gap(&self, theta: f64) -> f64 {
        self.deck_gap + self.cfg.kin.distance_from_tdc(theta)
    }

    /// Flame radius for the current zone split (0 in single-zone mode).
    fn flame_radius(&self, st: &CylinderState, th: &Thermo, m_e: f64, gap: f64) -> f64 {
        match (&self.flame, self.mode) {
            (Some(f), ZoneMode::Two) => {
                let rho_u = st.unburned_density(&self.gas, th);
                let v_e = st.burned_volume(&self.gas, th) + (m_e - total(&st.mb)).max(0.0) / rho_u;
                f.radius_for_volume(v_e, gap)
            }
            _ => 0.0,
        }
    }

    /// Time derivative of the integrated state.
    fn deriv(&self, x: &X, guess: &Thermo) -> Result<(X, Aux, Thermo), SimError> {
        let kin = &self.cfg.kin;
        let gas = &self.gas;
        let (theta, omega) = (x.theta, x.omega);
        let v = kin.volume(theta);
        let dvdt = kin.dvolume_dtheta(theta) * omega;
        let th = x.st.thermo(gas, self.mode, v, guess)?;
        let mut d = X::zero();
        let mut aux = Aux::zero();
        let sp = kin.mean_piston_speed(omega.abs());

        // --- Gas exchange (single-zone only; two zones are collapsed before any valve opens) ---
        if let Some(ducts) = &self.ducts {
            // All valves of a side open onto one port pipe end: one face solve with their summed
            // effective area (the face pressure is common, so fluxes cannot be added per valve).
            let y = fractions(&x.st.mu);
            let vs = VolumeState { p: th.p, t: th.t_u, y, r: gas.r(&y), gamma: gas.gamma(&y, th.t_u), h: gas.h(&y, th.t_u) };
            for (s, kind) in [ValveKind::Intake, ValveKind::Exhaust].into_iter().enumerate() {
                let end = ducts.valve_end(kind);
                let area: f64 = if self.mode == ZoneMode::Single {
                    let cd = if s == 0 { &self.cfg.cd_intake } else { &self.cfg.cd_exhaust };
                    self.cfg
                        .layout
                        .valves
                        .iter()
                        .enumerate()
                        .filter(|(_, v)| v.kind == kind)
                        .map(|(i, v)| {
                            let l = self.lift(i, theta);
                            if l > 0.0 { v.effective_area(l, cd) } else { 0.0 }
                        })
                        .sum()
                } else {
                    0.0
                };
                let f = if area > 0.0 { network::valve_flux(gas, area, &vs, end) } else { network::closed_end(end) };
                aux.port_flux[s] = f;
                for k in 0..3 {
                    aux.m_in[s][k] -= f.species[k];
                    d.st.mu[k] -= f.species[k];
                }
                aux.h_in[s] -= f.energy;
                if s == 1 && f.mass > 0.0 {
                    aux.m_exhaust_out += f.mass;
                    aux.mt_exhaust_out += f.mass * th.t_u;
                }
            }
        } else if self.mode == ZoneMode::Single {
            let y = fractions(&x.st.mu);
            let cyl = GasState { p: th.p, t: th.t_u, r: gas.r(&y), gamma: gas.gamma(&y, th.t_u) };
            let h_cyl = gas.h(&y, th.t_u);
            for (i, valve) in self.cfg.layout.valves.iter().enumerate() {
                let lift = self.lift(i, theta);
                if lift <= 0.0 {
                    continue;
                }
                let (side, res, y_res, h_res, cd) = match valve.kind {
                    ValveKind::Intake => (Side::Intake, &self.cfg.intake, &self.y_intake, self.h_intake, &self.cfg.cd_intake),
                    ValveKind::Exhaust => (Side::Exhaust, &self.cfg.exhaust, &self.y_exhaust, self.h_exhaust, &self.cfg.cd_exhaust),
                };
                let area = valve.effective_area(lift, cd);
                let rs = GasState { p: res.p, t: res.t, r: gas.r(y_res), gamma: gas.gamma(y_res, res.t) };
                let mdot = signed_mass_flow(area, &rs, &cyl); // > 0 into the cylinder
                let (yf, hf) = if mdot > 0.0 { (y_res, h_res) } else { (&y, h_cyl) };
                let s = side as usize;
                for k in 0..3 {
                    aux.m_in[s][k] += mdot * yf[k];
                    d.st.mu[k] += mdot * yf[k];
                }
                aux.h_in[s] += mdot * hf;
                if side == Side::Exhaust && mdot < 0.0 {
                    aux.m_exhaust_out -= mdot;
                    aux.mt_exhaust_out -= mdot * th.t_u;
                }
            }
        }

        // --- Combustion ---
        let gap = self.gap(theta);
        let mut r_f = 0.0;
        if self.mode == ZoneMode::Two {
            let mu = total(&x.st.mu);
            let yu = fractions(&x.st.mu);
            let mb = total(&x.st.mb);
            let mut dmb;
            let mut dme = 0.0;
            match self.cfg.combustion {
                CombustionKind::Flame => {
                    let fl = self.flame.as_ref().expect("flame tables exist with plugs");
                    r_f = self.flame_radius(&x.st, &th, x.m_e, gap);
                    let rho_u = x.st.unburned_density(gas, &th);
                    let s_l = laminar_flame_speed_isooctane(gas.phi(&yu), th.t_u, th.p, yu[BURNED]);
                    let turb: &TurbulenceModel = &self.cfg.turbulence;
                    let u_p = turb.u_prime(sp, rho_u, self.rho_ivc) * self.comb.u_factor;
                    let l_t = turb.integral_scale(v / kin.piston_area(), rho_u, self.rho_ivc);
                    let lambda = TurbulenceModel::taylor_microscale(l_t, u_p, air_viscosity(th.t_u) / rho_u);
                    let inp = EntrainmentInputs { rho_u, flame_area: fl.area(r_f, gap), u_prime: u_p, laminar_speed: s_l, taylor_microscale: lambda };
                    let (a, b) = entrainment_rates(x.m_e, mb, &inp);
                    dme = if x.m_e >= x.st.mass() { 0.0 } else { a };
                    dmb = b;
                }
                CombustionKind::Wiebe => {
                    r_f = self.flame_radius(&x.st, &th, mb, gap);
                    dmb = self.comb.wiebe.rate(theta) * omega * self.comb.m_charge;
                    dme = dmb;
                }
                CombustionKind::Motoring => dmb = 0.0,
            }
            if self.comb.knocking {
                dmb += mu / KNOCK_BURN_TIME;
            }
            if mu <= 1e-14 {
                dmb = 0.0;
            }
            let prod = gas.burn(&yu);
            for k in 0..3 {
                d.st.mu[k] -= yu[k] * dmb;
                d.st.mb[k] += prod[k] * dmb;
            }
            d.m_e = dme;
        }

        // --- Wall heat (Woschni) ---
        let phase = if self.mode == ZoneMode::Single && self.any_valve_open(theta) {
            WoschniPhase::GasExchange
        } else if self.after_spark {
            WoschniPhase::CombustionExpansion
        } else {
            WoschniPhase::Compression
        };
        let bore = kin.bore.si();
        let h = self.cfg.woschni.h(bore, th.p, th.t_mean, sp, phase, kin.displacement(), v, self.ivc_ref.as_ref());
        let sa = self.cfg.chamber.surface_areas(gap);
        let wet = match (self.mode, &self.flame) {
            (ZoneMode::Two, Some(f)) => {
                let w = f.wetted(r_f, gap);
                let liner_total = PI * bore * gap;
                [
                    (w.head / sa.head.max(1e-12)).clamp(0.0, 1.0),
                    (w.piston / sa.piston.max(1e-12)).clamp(0.0, 1.0),
                    (w.liner / liner_total.max(1e-12)).clamp(0.0, 1.0),
                ]
            }
            _ => [0.0; 3],
        };
        let valve_faces: f64 = (0..self.cfg.layout.valves.len()).map(|i| self.walls.valve_face_area(i)).sum();
        let mut q_u = 0.0;
        for (j, &(surf, node)) in self.surfaces.iter().enumerate() {
            let (area, f) = match surf {
                Surface::HeadFace => ((sa.head - valve_faces).max(0.0), wet[0]),
                Surface::Valve(i) => (self.walls.valve_face_area(i), wet[0]),
                Surface::Piston => (sa.piston, wet[1]),
                Surface::Liner(s) => (self.walls.liner_segment_exposed_area(s, gap), wet[2]),
            };
            let tw = self.walls.net.temperature(node);
            let (qu, qb) = match self.mode {
                ZoneMode::Single => (h * area * (th.t_u - tw), 0.0),
                ZoneMode::Two => (h * area * (1.0 - f) * (th.t_u - tw), h * area * f * (th.t_b - tw)),
            };
            aux.q[j] = qu + qb;
            aux.q_total += qu + qb;
            q_u += qu;
        }

        // --- Energy, entropy ---
        aux.work = th.p * dvdt;
        d.st.u = -aux.work - aux.q_total + aux.h_in[0] + aux.h_in[1];
        if self.mode == ZoneMode::Two {
            let mu = total(&x.st.mu);
            if mu > 0.0 {
                d.st.s_u = -q_u / (mu * th.t_u);
            }
        }

        // --- Crank ---
        aux.torque_gas = (th.p - CRANKCASE_PRESSURE) * kin.piston_area() * (-kin.ds_dtheta(theta));
        let t_fric = ChenFlynn::mean_torque(self.fmep, kin.displacement(), 2.0);
        aux.friction = t_fric * (omega / 1.0).tanh() * omega;
        d.theta = omega;
        d.omega = match self.load.imposed_speed() {
            Some(_) => 0.0,
            None => {
                // Friction opposes the motion; tanh smooths the sign change at standstill (1 rad/s) [S].
                let net = aux.torque_gas - t_fric * (omega / 1.0).tanh() + self.starter.torque(omega) - self.load.torque_peek(omega);
                self.cfg.crank.acceleration(kin, theta, omega, net, &[0.0], self.load.extra_inertia())
            }
        };
        Ok((d, aux, th))
    }

    /// Advances the simulation by one internal step.
    pub fn step(&mut self) -> Result<(), SimError> {
        self.impacts.clear();
        if let Some(w) = self.load.imposed_speed() {
            self.x.omega = w;
        }
        let dt = self.dt;
        if let Some(d) = &mut self.ducts {
            d.snapshot(&self.gas);
        }
        let (d1, a1, th1) = self.deriv(&self.x, &self.th)?;
        let x1 = self.x.axpy(dt, &d1);
        let (d2, a2, _) = self.deriv(&x1, &th1)?;
        let prev = self.x;
        self.x = self.x.axpy(0.5 * dt, &d1).axpy(0.5 * dt, &d2);
        let a = Aux::avg(&a1, &a2);
        if let Some(d) = &mut self.ducts {
            d.step(&self.gas, dt, a.port_flux);
        }
        self.time += dt;
        if self.load.imposed_speed().is_none() {
            self.load.torque(self.x.omega, dt); // advance controller state
        }
        let v = self.cfg.kin.volume(self.x.theta);
        self.th = self.x.st.thermo(&self.gas, self.mode, v, &th1)?;

        self.book(&a, dt);
        self.events(&prev, &a)?;
        Ok(())
    }

    fn book(&mut self, a: &Aux, dt: f64) {
        for k in 0..3 {
            self.totals.mass_in[k] += (a.m_in[0][k] + a.m_in[1][k]) * dt;
            self.acc.m_in_intake[k] += a.m_in[0][k] * dt;
            self.acc.m_in_exhaust[k] += a.m_in[1][k] * dt;
        }
        self.totals.enthalpy_in += (a.h_in[0] + a.h_in[1]) * dt;
        self.totals.work += a.work * dt;
        self.totals.wall_heat += a.q_total * dt;
        self.totals.friction += a.friction * dt;
        self.acc.work += a.work * dt;
        self.acc.wall_heat += a.q_total * dt;
        self.acc.friction += a.friction * dt;
        self.acc.mt_out += a.mt_exhaust_out * dt;
        self.acc.m_out += a.m_exhaust_out * dt;
        // Heat to the walls: deposited on the nodes, applied at the next thermal step.
        for (j, &(_, node)) in self.surfaces.iter().enumerate() {
            let e = a.q[j] * dt;
            self.walls.net.deposit(node, e);
            self.node_energy[node] += e;
        }
        self.walls.deposit_friction_heat(a.friction * dt);
        self.friction_energy += a.friction * dt;
        self.thermal_counter += 1;
        if self.thermal_counter >= self.thermal_every {
            let span = self.thermal_counter as f64 * dt;
            self.port_heat_exchange();
            let air = self.load.air_speed(self.x.omega);
            self.walls.step(span, self.x.omega, air);
            self.sync_port_walls();
            if let Some(d) = &mut self.ducts {
                d.step_walls(span);
            }
            self.thermal_counter = 0;
        }
        if self.th.p > self.acc.p_max {
            self.acc.p_max = self.th.p;
            self.acc.angle_p_max = Self::angle_atdc_deg(self.x.theta);
        }
    }

    fn crossed(prev: f64, cur: f64, target: f64) -> bool {
        ((cur - target) / CYCLE).floor() > ((prev - target) / CYCLE).floor()
    }

    fn events(&mut self, prev: &X, a: &Aux) -> Result<(), SimError> {
        let (t0, t1) = (prev.theta, self.x.theta);
        let v = self.cfg.kin.volume(t1);

        // Valve seating (thermal contact, seating impact).
        for i in 0..self.valve_seated.len() {
            let seated = self.lift(i, t1) <= 0.0;
            if seated != self.valve_seated[i] {
                self.valve_seated[i] = seated;
                self.walls.set_valve_seated(i, seated);
                if seated {
                    let v = &self.cfg.layout.valves[i];
                    let law = if v.kind == ValveKind::Intake { &self.cfg.intake_law } else { &self.cfg.exhaust_law };
                    let velocity = law.seating_velocity() * self.x.omega.abs();
                    self.impacts.push(ImpactEvent { kind: ImpactKind::ValveSeat, mass: v.mass.si(), velocity });
                }
            }
        }

        // Piston slap: the side force F_lat = (F_gas + m_alt·s̈)·tan β changes sign; the skirt crosses
        // the clearance c under that force: v = √(2·|F_lat|·c/m_piston) **[SE]** (Ungar & Ross 1965
        // treat slap as such an impact; the clearance-crossing energy estimate is a simplification).
        {
            let kin = &self.cfg.kin;
            let accel = kin.d2s_dtheta2(t1) * self.x.omega * self.x.omega;
            let f_axial = (self.th.p - CRANKCASE_PRESSURE) * kin.piston_area() + self.cfg.crank.m_alt * accel;
            let f_lat = f_axial * kin.rod_angle(t1).tan();
            if f_lat * self.side_force_prev < 0.0 {
                let m_p = PISTON_MASS_SHARE * self.cfg.crank.m_alt;
                let velocity = (2.0 * f_lat.abs() * PISTON_CLEARANCE / m_p).sqrt();
                self.impacts.push(ImpactEvent { kind: ImpactKind::PistonSlap, mass: m_p, velocity });
            }
            if f_lat != 0.0 {
                self.side_force_prev = f_lat;
            }
        }

        // A valve opens while two zones exist: merge them (remaining charge leaves unburned).
        if self.mode == ZoneMode::Two && self.any_valve_open(t1) {
            self.end_combustion(v)?;
        }

        // Intake valve closing: Woschni reference state, density for turbulence, knock integral reset.
        if Self::crossed(t0, t1, self.cfg.intake_law.closing().si()) {
            let y = fractions(&self.x.st.mu);
            self.ivc_ref = Some(WoschniReference { p_r: self.th.p, t_r: self.th.t_mean, v_r: v, gamma: self.gas.gamma(&y, self.th.t_mean) });
            self.rho_ivc = self.x.st.mass() / v;
            self.knock.reset();
            self.after_spark = false;
            self.acc.residual = y[BURNED];
        }

        // Spark.
        if self.cfg.combustion != CombustionKind::Motoring
            && self.ignition
            && self.x.omega < self.cfg.rev_limit
            && Self::crossed(t0, t1, CYCLE - self.cfg.effective_advance(self.x.omega))
            && self.mode == ZoneMode::Single
            && !self.any_valve_open(t1)
        {
            self.start_combustion(v)?;
        }

        // Knock integral during the closed part of the cycle.
        if self.cfg.knock && self.comb.active && !self.comb.knocking {
            let onset = self.knock.step(self.dt, self.th.p, self.th.t_u, self.cfg.octane, t1);
            if onset || self.knock.integral >= 1.0 {
                self.comb.knocking = true;
                self.acc.knock_angle = Some(Self::angle_atdc_deg(t1));
            }
        } else if self.cfg.knock && !self.comb.active && self.ivc_ref.is_some() && !self.any_valve_open(t1) {
            // Pre-spark chemistry also counts towards the Livengood-Wu integral.
            self.knock.step(self.dt, self.th.p, self.th.t_u, self.cfg.octane, t1);
        }

        // Burn progress and end of combustion.
        if self.comb.active {
            let xb = total(&self.x.st.mb) / self.comb.m_charge;
            for (i, lim) in [0.1, 0.5, 0.9].iter().enumerate() {
                if self.acc.burn_angles[i].is_none() && xb >= *lim {
                    self.acc.burn_angles[i] = Some(Self::angle_atdc_deg(t1));
                }
            }
            let mu = &self.x.st.mu;
            let burnable = mu[FUEL].min(mu[AIR] / self.gas.afr_st);
            let fuel_charge = self.comb.m_charge * self.gas.phi(&self.y_intake).min(1.0) / (1.0 + self.gas.afr_st);
            if burnable <= 1e-4 * fuel_charge {
                self.end_combustion(v)?;
            }
        }

        // Cycle boundary at the gas-exchange TDC (360° after firing TDC), before recording the
        // trace point so that the step crossing it starts the new trace.
        if Self::crossed(t0, t1, 2.0 * PI) {
            self.finish_cycle();
        }

        if self.record_trace {
            let r = self.flame_radius(&self.x.st, &self.th, self.x.m_e, self.gap(t1));
            let first = |k: ValveKind| self.cfg.layout.valves.iter().position(|vv| std::mem::discriminant(&vv.kind) == std::mem::discriminant(&k));
            let li = first(ValveKind::Intake).map(|i| self.lift(i, t1)).unwrap_or(0.0);
            let le = first(ValveKind::Exhaust).map(|i| self.lift(i, t1)).unwrap_or(0.0);
            self.trace.push(TracePoint {
                angle_deg: Self::angle_atdc_deg(t1),
                p: self.th.p,
                v,
                t_u: self.th.t_u,
                t_b: self.th.t_b,
                x_b: if self.comb.m_charge > 0.0 { total(&self.x.st.mb) / self.comb.m_charge } else { 0.0 },
                flame_radius: r,
                lift_intake: li,
                lift_exhaust: le,
                mdot_intake: total(&a.m_in[0]),
                mdot_exhaust: total(&a.m_in[1]),
            });
        }

        Ok(())
    }

    fn start_combustion(&mut self, v: f64) -> Result<(), SimError> {
        let gap = self.gap(self.x.theta);
        let th = self.th;
        let rho_u = self.x.st.unburned_density(&self.gas, &th);
        let v_k = self.flame.as_ref().map(|f| f.volume(KERNEL_RADIUS, gap)).unwrap_or(0.0);
        let m_k = (rho_u * v_k).max(1e-9 * self.x.st.mass());
        self.comb.m_charge = self.x.st.mass();
        self.comb.active = true;
        self.comb.u_factor = (self.cfg.cyclic_variability * self.normal()).exp();
        self.comb.knocking = false;
        if self.cfg.combustion == CombustionKind::Wiebe {
            self.comb.wiebe.start = Angle::new(self.x.theta);
        }
        let yu = fractions(&self.x.st.mu);
        self.x.st.enter_two_zone(&self.gas, &th);
        self.x.st.transfer_to_burned(&self.gas, m_k);
        self.x.m_e = m_k;
        // Burned-gas guess: isobaric adiabatic combustion of the kernel.
        let yb = fractions(&self.x.st.mb);
        let t_b = self.gas.t_from_h(&yb, self.gas.h(&yu, th.t_u), 2300.0);
        self.mode = ZoneMode::Two;
        self.after_spark = true;
        self.th = self.x.st.thermo(&self.gas, ZoneMode::Two, v, &Thermo { t_b, ..th })?;
        Ok(())
    }

    fn end_combustion(&mut self, v: f64) -> Result<(), SimError> {
        self.x.st.collapse();
        self.mode = ZoneMode::Single;
        self.comb.active = false;
        self.comb.knocking = false;
        self.x.m_e = 0.0;
        let guess = Thermo { t_u: self.th.t_mean, ..self.th };
        self.th = self.x.st.thermo(&self.gas, ZoneMode::Single, v, &guess)?;
        Ok(())
    }

    /// Moves the gas heat collected by the head-port pipes to the engine structure: the valve backs
    /// of that side get `valve_back_share`, the port wall node the rest **[S]**.
    fn port_heat_exchange(&mut self) {
        let Some(d) = &mut self.ducts else { return };
        for (s, kind) in [ValveKind::Intake, ValveKind::Exhaust].into_iter().enumerate() {
            let q: f64 = self.head_ports[s].iter().map(|&i| d.pipes[i].take_wall_heat()).sum();
            if q == 0.0 {
                continue;
            }
            self.port_heat += q;
            let valves: Vec<usize> = (0..self.cfg.layout.valves.len()).filter(|&i| self.cfg.layout.valves[i].kind == kind).collect();
            let q_v = q * self.valve_back_share[s] / valves.len().max(1) as f64;
            for &i in &valves {
                let n = self.walls.valves[i];
                self.walls.net.deposit(n, q_v);
                self.node_energy[n] += q_v;
            }
            let port = if s == 0 { self.walls.intake_port } else { self.walls.exhaust_port };
            let q_p = q - q_v * valves.len() as f64;
            self.walls.net.deposit(port, q_p);
            self.node_energy[port] += q_p;
        }
    }

    /// Head-port pipe walls follow the engine's port wall nodes.
    fn sync_port_walls(&mut self) {
        let Some(d) = &mut self.ducts else { return };
        for (s, node) in [self.walls.intake_port, self.walls.exhaust_port].into_iter().enumerate() {
            let t = self.walls.net.temperature(node);
            for &i in &self.head_ports[s] {
                d.pipes[i].set_wall_temperature(t);
            }
        }
    }

    /// Standard normal deviate (Box–Muller on a SplitMix64 sequence: deterministic for a given seed).
    fn normal(&mut self) -> f64 {
        let mut next = || {
            self.rng = self.rng.wrapping_add(0x9E37_79B9_7F4A_7C15);
            let mut z = self.rng;
            z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
            z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
            z ^= z >> 31;
            ((z >> 11) as f64 + 0.5) / (1u64 << 53) as f64
        };
        let (u1, u2) = (next(), next());
        (-2.0 * u1.ln()).sqrt() * (TAU * u2).cos()
    }

    /// Gas state at each mouth during the last step (same order as [`Self::mouths`]).
    pub fn mouth_states(&self, out: &mut Vec<MouthState>) {
        out.clear();
        let Some(d) = &self.ducts else { return };
        for (m, &mdot) in d.mouths.iter().zip(&d.mouth_flow) {
            let e = d.end(m.port);
            out.push(MouthState {
                mdot_out: mdot,
                velocity: -e.u_in,
                density: e.rho,
                temperature: e.t,
                diameter: (4.0 * e.area / PI).sqrt(),
            });
        }
    }

    /// Mouths (open pipe ends) and the mass flow leaving through each during the last step, kg/s.
    pub fn mouths(&self) -> (&[Mouth], &[f64]) {
        match &self.ducts {
            Some(d) => (&d.mouths, &d.mouth_flow),
            None => (&[], &[]),
        }
    }

    /// Cumulative heat given by the head-port gas to the engine structure, J.
    pub fn port_heat(&self) -> f64 {
        self.port_heat
    }

    fn finish_cycle(&mut self) {
        let acc = std::mem::take(&mut self.acc);
        self.acc.start_time = self.time;
        self.acc.u_start = self.x.st.u;
        if self.record_trace {
            self.last_trace = std::mem::take(&mut self.trace);
        }
        self.p_max_prev = acc.p_max.max(1e5);
        let duration = self.time - acc.start_time;
        if acc.angle_sum.is_nan() || duration <= 0.0 {
            return; // partial first cycle
        }
        let kin = &self.cfg.kin;
        let vd = kin.displacement();
        let omega_mean = CYCLE / duration;
        self.fmep = self.cfg.friction.fmep(self.p_max_prev, kin.mean_piston_speed(omega_mean));
        let imep = acc.work / vd;
        let bmep = imep - self.fmep;
        let torque = bmep * vd / CYCLE;
        let power = torque * omega_mean;
        let fuel = acc.m_in_intake[FUEL];
        let air = acc.m_in_intake[AIR];
        let rho_air = self.cfg.intake.p / (self.gas.r(&self.y_intake) * self.cfg.intake.t) * self.y_intake[AIR];
        let brake_work = bmep * vd;
        let e_fuel = fuel * self.gas.fuel.lhv;
        let friction = self.fmep * vd;
        let split = if e_fuel > 0.0 {
            let du = self.x.st.u - acc.u_start;
            let brake = brake_work / e_fuel;
            let fric = friction / e_fuel;
            let wall = acc.wall_heat / e_fuel;
            [brake, fric, wall, 1.0 - brake - fric - wall - du / e_fuel]
        } else {
            [0.0; 4]
        };
        let w = &self.walls;
        let exhaust_valve_t = w
            .valves
            .iter()
            .zip(&self.cfg.layout.valves)
            .filter(|(_, v)| matches!(v.kind, ValveKind::Exhaust))
            .map(|(n, _)| w.net.temperature(*n))
            .fold(0.0, f64::max);
        self.last_cycle = Some(CycleResult {
            rpm: omega_mean * 60.0 / TAU,
            imep,
            fmep: self.fmep,
            bmep,
            torque,
            power,
            volumetric_efficiency: air / (rho_air * vd),
            bsfc: if brake_work > 0.0 { fuel / brake_work * 3.6e9 } else { f64::INFINITY },
            brake_efficiency: if e_fuel > 0.0 { brake_work / e_fuel } else { 0.0 },
            p_max: acc.p_max,
            angle_p_max: acc.angle_p_max,
            burn_angles: acc.burn_angles,
            knock_angle: acc.knock_angle,
            fuel_mass: fuel,
            air_mass: air,
            residual_fraction: acc.residual,
            exhaust_temperature: if acc.m_out > 0.0 { acc.mt_out / acc.m_out } else { 0.0 },
            energy_split: split,
            wall_temperatures: [
                w.net.temperature(w.head_face),
                exhaust_valve_t,
                w.net.temperature(w.piston),
                w.net.temperature(w.liner[0]),
                w.coolant_temperature(),
                w.oil_temperature(),
            ],
        });
        self.cycles += 1;
        self.acc.angle_sum = 0.0;
    }

    /// Runs `n` complete cycles and returns the last result.
    pub fn run_cycles(&mut self, n: usize) -> Result<Option<CycleResult>, SimError> {
        let target = self.cycles + n;
        let max_steps = ((n as f64 + 2.0) * CYCLE / self.x.omega.abs().max(10.0) / self.dt) as usize + 10;
        let mut steps = 0;
        while self.cycles < target && steps < max_steps {
            self.step()?;
            steps += 1;
        }
        Ok(self.last_cycle.clone())
    }

    /// Runs until IMEP and trapped mass vary by less than `tol` between consecutive cycles
    /// (at most `max_cycles`); returns the last result.
    pub fn run_until_converged(&mut self, tol: f64, max_cycles: usize) -> Result<Option<CycleResult>, SimError> {
        let mut prev: Option<CycleResult> = None;
        let mut stable = 0;
        for _ in 0..max_cycles {
            let r = self.run_cycles(1)?;
            if let (Some(a), Some(b)) = (&prev, &r) {
                let d_imep = ((b.imep - a.imep) / a.imep.abs().max(1e3)).abs();
                let d_air = ((b.air_mass - a.air_mass) / a.air_mass.max(1e-9)).abs();
                stable = if d_imep < tol && d_air < tol { stable + 1 } else { 0 };
                if stable >= 3 {
                    return Ok(r);
                }
            }
            prev = r;
        }
        Ok(prev)
    }

    /// Brings the walls, coolant and oil to the thermal steady state of the current operating point
    /// (architecture §6.5): alternate gas cycles (mean heat flux to each node) and long thermal-only
    /// integrations with those mean fluxes.
    pub fn warm_up(&mut self, iterations: usize) -> Result<(), SimError> {
        // Pipe walls (time constants of minutes) warm up during the gas cycles with their capacity
        // divided by this factor; the steady state does not depend on it.
        const PIPE_WARMUP_SCALE: f64 = 3000.0;
        if let Some(d) = &mut self.ducts {
            d.set_capacity_scale(PIPE_WARMUP_SCALE);
        }
        self.run_cycles(2)?;
        for _ in 0..iterations {
            self.node_energy.iter_mut().for_each(|e| *e = 0.0);
            self.friction_energy = 0.0;
            let t_start = self.time;
            self.run_cycles(2)?;
            let span = self.time - t_start;
            let powers: Vec<(NodeId, f64)> =
                self.node_energy.iter().enumerate().filter(|(_, e)| **e != 0.0).map(|(n, e)| (n, e / span)).collect();
            let p_fric = self.friction_energy / span;
            let air = self.load.air_speed(self.x.omega);
            let omega = self.x.omega;
            // Thermal-only integration over 2 h of simulated time in 1 s steps (implicit, stable).
            for _ in 0..7200 {
                for &(n, p) in &powers {
                    self.walls.net.deposit(n, p);
                }
                self.walls.deposit_friction_heat(p_fric);
                self.walls.step(1.0, omega, air);
            }
        }
        let k = self.cfg.thermal_acceleration;
        if let Some(d) = &mut self.ducts {
            d.set_capacity_scale(k);
        }
        self.run_cycles(2)?;
        Ok(())
    }

    /// Wall-node temperatures with their names.
    pub fn wall_temperatures(&self) -> Vec<(&'static str, f64)> {
        (0..self.walls.net.node_count()).map(|n| (self.walls.net.name(n), self.walls.net.temperature(n))).collect()
    }
}
