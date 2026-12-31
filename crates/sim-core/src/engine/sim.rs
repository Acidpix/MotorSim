//! Four-stroke spark-ignition engine with one or more identical cylinders on a rigid crankshaft
//! (milestones 1, 2 and 5).
//!
//! One fixed step `dt = 1/(N·48 kHz)` advances, with Heun's method (RK2), the gas of every
//! cylinder (lump masses, total internal energy, unburned entropy), each entrained flame mass, the
//! crank angle and speed. The cylinders are coupled through the crankshaft (sum of the gas torques,
//! inertia J(θ) of all reciprocating masses, architecture §4.2), the duct graph (manifolds) and the
//! engine structure (shared block, coolant and oil). Cylinder `c` sees the local crank angle
//! θ − φ_c, φ_c being its firing angle.
//!
//! Fluxes (valves, wall heat) are evaluated from the stage states and their Heun average is applied
//! identically to the cylinders and to the bookkeeping accumulators, so mass and energy balances
//! close to round-off. Wall temperatures are frozen during a gas step and the wall network advances
//! every millisecond with the heat actually exchanged (architecture §3.3, §6.1).
//!
//! Simplifications **[S]**: without ducts the ports open onto infinite reservoirs (gas flowing back
//! into a reservoir is lost and the reservoir always supplies its own fixed state); all plugs of a
//! cylinder fire together (one common flame radius); the crankshaft is rigid (no torsional modes).

use crate::{t, tf};
use std::f64::consts::{PI, TAU};
use std::sync::Arc;

use super::config::{CombustionKind, EngineConfig, Reservoir, ThermalStart};
use super::duct_runtime::{DuctRuntime, Mouth, ValveCoupling};
use super::starter::Starter;
use crate::combustion::entrainment::{development_factor, development_time, entrainment_rates, integral_scale, turbulent_flame_speed, EntrainmentInputs, TurbulenceModel};
use crate::combustion::flammability::{is_flammable, phi_limits};
use crate::combustion::flame_geometry::FlameTables;
use crate::combustion::knock::KnockIntegrator;
use crate::combustion::laminar_speed::{laminar_flame_speed, laminar_flame_speed_raw, DilutionLaw};
use crate::combustion::wiebe::Wiebe;
use crate::cylinder::charge_motion::{ChamberShape, ChargeMotion, Inflow, REFERENCE_LIFT};
use crate::cylinder::{CylinderState, Thermo, ZoneError, ZoneMode};
use crate::ecu::{Ecu, EcuInputs};
use crate::flow::face::{FaceFlux, VolumeState};
use crate::flow::orifice::{signed_mass_flow, GasState};
use crate::flow::valve::{LiftLaw, ValveKind};
use crate::friction::chen_flynn::ChenFlynn;
use crate::fuel::{jet_flow_step, orifice_area, FuelSystemKind, Pulse};
use crate::head::chamber::{PistonCrown, SurfaceAreas};
use crate::heat::bargende::{self, WallHeatLaw};
use crate::heat::woschni::{WoschniPhase, WoschniReference};
use crate::load::Load;
use crate::network;
use crate::network::valve::FaceHint;
use crate::parallel::{Alone, SharedMut, Stage};
use crate::prof::{time, Mark, Slot};
use crate::pipe::CellSource;
use crate::thermal::engine_walls::{EngineWalls, EngineWallsSpec, WallValveSpec};
use crate::thermal::network::NodeId;
use crate::thermo::equilibrium::FREEZE;
use crate::thermo::mixture::{fractions, total, Composition, GasModel, AIR, BURNED, FUEL};
use crate::thermo::transport::air_viscosity;
use crate::units::{wrap, Angle, P_STD};

/// Base audio rate, Hz (architecture §3.3).
pub const BASE_RATE: f64 = 48_000.0;

/// Phases of [`Engine::step`], for [`StepProfile`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Phase {
    /// Fuel delivery and start of the step (and end states of the pipes, if the last step did not leave them).
    Prepare = 0,
    /// Cylinders, links, pipes and volumes, in parallel.
    Parallel,
    /// Serial bookkeeping of the energy and mass balances (and the wall thermal step every ~1 ms).
    Book,
    /// Serial tail: seat changes, impacts, trace, end of cycle.
    Tail,
}

/// Number of [`Phase`]s.
pub const N_PHASES: usize = 4;

/// Accumulated wall-clock time per phase of [`Engine::step`] (one clock read per phase, about 25 ns
/// each).
#[derive(Debug, Clone, Default)]
pub struct StepProfile {
    /// Seconds per phase, indexed by [`Phase`].
    pub seconds: [f64; N_PHASES],
    /// Steps measured.
    pub steps: u64,
}

impl StepProfile {
    /// Mean time per step of each phase, µs.
    pub fn micros_per_step(&self) -> [f64; N_PHASES] {
        let n = self.steps.max(1) as f64;
        self.seconds.map(|t| t / n * 1e6)
    }
}

struct PhaseClock(std::time::Instant);

impl PhaseClock {
    fn start() -> Self {
        Self(std::time::Instant::now())
    }
    fn lap(&mut self, p: &mut StepProfile, phase: Phase) {
        let now = std::time::Instant::now();
        p.seconds[phase as usize] += (now - self.0).as_secs_f64();
        self.0 = now;
    }
}
/// Four-stroke cycle angle, rad.
pub const CYCLE: f64 = 4.0 * PI;
/// Initial flame-kernel radius at each plug, m **[S]** (architecture §5.2).
pub const KERNEL_RADIUS: f64 = 1.0e-3;
/// Time constant with which end gas is consumed once knock starts, s **[SE]**: knock releases the
/// remaining charge within a fraction of a millisecond (Heywood 1988 §9.6.2, order of magnitude).
pub const KNOCK_BURN_TIME: f64 = 1.0e-4;
/// Wall network time step of the real-time profile, s (architecture §3.3); see
/// [`EngineConfig::thermal_step`].
pub const THERMAL_STEP: f64 = 1.0e-3;

/// Counters of the numerical safeguards since construction or [`Engine::reset_numerics`]: a result
/// computed with none of them active owes nothing to them.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Numerics {
    /// Steps taken.
    pub steps: u64,
    /// Cylinder-steps where the burn-rate limiter acted (one step never burns more than half of the
    /// unburned mass) **[S]**.
    pub burn_limited: u64,
    /// Cylinder-steps where the valve outflow positivity limiter acted at stage level **[S]**.
    pub outflow_limited: u64,
    /// Extra CFL sub-steps taken by all pipes (0: every face re-solved at every step).
    pub cfl_substeps: u64,
}
/// Crankcase pressure acting under the pistons, Pa (ventilated crankcase at ambient) **[S]**.
pub const CRANKCASE_PRESSURE: f64 = P_STD.0;

/// Simulation error.
#[derive(Debug, Clone, thiserror::Error)]
pub enum SimError {
    /// Two-zone thermodynamic solver failure.
    #[error(transparent)]
    Zone(#[from] ZoneError),
    /// Invalid configuration.
    #[error("{}", tf!("invalid configuration: {e}", e = .0))]
    Config(String),
}

/// Integrated state of one cylinder.
#[derive(Debug, Clone, Copy, PartialEq)]
struct CylX {
    st: CylinderState,
    /// Entrained mass of the flame model, kg.
    m_e: f64,
    /// Two-stroke crankcase: lump masses (kg) and absolute internal energy (J).
    cc: Composition,
    cc_u: f64,
}

impl CylX {
    fn axpy(&self, k: f64, d: &CylX) -> CylX {
        let mut r = *self;
        for i in 0..3 {
            r.st.mu[i] += k * d.st.mu[i];
            r.st.mb[i] += k * d.st.mb[i];
        }
        r.st.u += k * d.st.u;
        r.st.s_u += k * d.st.s_u;
        r.m_e += k * d.m_e;
        for i in 0..3 {
            r.cc[i] += k * d.cc[i];
        }
        r.cc_u += k * d.cc_u;
        r
    }

    fn zero() -> CylX {
        CylX { st: CylinderState { mu: [0.0; 3], mb: [0.0; 3], u: 0.0, s_u: 0.0 }, m_e: 0.0, cc: [0.0; 3], cc_u: 0.0 }
    }
}

/// Wall surface of the combustion chamber and the thermal node that receives its heat.
#[derive(Debug, Clone, Copy)]
enum Surface {
    HeadFace,
    Valve(usize),
    Piston,
    Liner(usize),
}

impl Surface {
    /// Group of the surface split (0 head with valves, 1 piston, 2 liner).
    fn group(self) -> usize {
        match self {
            Surface::HeadFace | Surface::Valve(_) => 0,
            Surface::Piston => 1,
            Surface::Liner(_) => 2,
        }
    }
}

const MAX_SURFACES: usize = 32;

/// Rates (per second) of one cylinder produced by one derivative evaluation, used for bookkeeping.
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
    /// Gas-side conductance `h·A` of each surface, W/K.
    ha: [f64; MAX_SURFACES],
    /// Total wall heat rate, W.
    q_total: f64,
    /// Gas torque, N·m.
    torque_gas: f64,
    /// Terms of the cylinder in the crank inertia and its derivative (see `CrankTrain::cylinder_inertia`).
    inertia: [f64; 2],
    /// Flux into the intake / exhaust port pipes (ducted engines), along the pipe inward normal.
    port_flux: [FaceFlux; 2],
    /// Gas seen by the intake / exhaust faces (ducted engines): the cylinder, or for a two-stroke the
    /// crankcase on the intake side and the exhaust-port mixture on the exhaust side.
    port_gas: [VolumeState; 2],
    /// Two-stroke: transfer flow into the cylinder (kg/s) and its volume scavenge-ratio rate (1/s).
    transfer_in: f64,
    sr_rate: f64,
    /// Two-stroke crankcase pressure, Pa.
    p_cc: f64,
    /// Two-stroke: work rate of the piston on the crankcase gas, `p_cc dV/dt`, W.
    cc_work: f64,
    /// Compression ignition: fuel burning rate, kg/s.
    diesel_burn: f64,
    /// Effective intake / exhaust valve area, m² (ducted engines).
    port_area: [f64; 2],
    /// Burn-rate limiter active (count).
    burn_limited: u32,
    /// Outflow limiter active (count).
    outflow_limited: u32,
    /// Fuel injected into the cylinder (direct injection), kg/s.
    fuel_in: f64,
    /// Enthalpy of that fuel (liquid), W.
    fuel_h: f64,
    /// Warm starts of the intake / exhaust face solves after this evaluation.
    hints: [FaceHint; 2],
}

impl Aux {
    fn zero() -> Self {
        Aux {
            m_in: [[0.0; 3]; 2],
            h_in: [0.0; 2],
            mt_exhaust_out: 0.0,
            m_exhaust_out: 0.0,
            work: 0.0,
            q: [0.0; MAX_SURFACES],
            ha: [0.0; MAX_SURFACES],
            q_total: 0.0,
            torque_gas: 0.0,
            inertia: [0.0; 2],
            port_flux: [FaceFlux::zero(); 2],
            port_gas: [ValveCoupling::default().gas[0][0]; 2],
            transfer_in: 0.0,
            sr_rate: 0.0,
            p_cc: CRANKCASE_PRESSURE,
            cc_work: 0.0,
            diesel_burn: 0.0,
            port_area: [0.0; 2],
            burn_limited: 0,
            outflow_limited: 0,
            fuel_in: 0.0,
            fuel_h: 0.0,
            hints: [FaceHint::default(); 2],
        }
    }

    fn avg(a: &Aux, b: &Aux) -> Aux {
        let mut r = Aux::zero();
        for s in 0..2 {
            for k in 0..3 {
                r.m_in[s][k] = 0.5 * (a.m_in[s][k] + b.m_in[s][k]);
            }
            r.h_in[s] = 0.5 * (a.h_in[s] + b.h_in[s]);
            r.port_flux[s] = a.port_flux[s].scaled(0.5).axpy(0.5, &b.port_flux[s]);
        }
        r.mt_exhaust_out = 0.5 * (a.mt_exhaust_out + b.mt_exhaust_out);
        r.m_exhaust_out = 0.5 * (a.m_exhaust_out + b.m_exhaust_out);
        r.work = 0.5 * (a.work + b.work);
        for i in 0..MAX_SURFACES {
            r.q[i] = 0.5 * (a.q[i] + b.q[i]);
            r.ha[i] = 0.5 * (a.ha[i] + b.ha[i]);
        }
        r.q_total = 0.5 * (a.q_total + b.q_total);
        r.torque_gas = 0.5 * (a.torque_gas + b.torque_gas);
        r.burn_limited = a.burn_limited.max(b.burn_limited);
        r.outflow_limited = a.outflow_limited.max(b.outflow_limited);
        r.fuel_in = 0.5 * (a.fuel_in + b.fuel_in);
        r.transfer_in = 0.5 * (a.transfer_in + b.transfer_in);
        r.sr_rate = 0.5 * (a.sr_rate + b.sr_rate);
        r.p_cc = 0.5 * (a.p_cc + b.p_cc);
        r.cc_work = 0.5 * (a.cc_work + b.cc_work);
        r.diesel_burn = 0.5 * (a.diesel_burn + b.diesel_burn);
        r.fuel_h = 0.5 * (a.fuel_h + b.fuel_h);
        r.hints = b.hints;
        r
    }
}

/// Cumulative bookkeeping since construction, all cylinders (for conservation checks).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Totals {
    /// Lump masses that entered the cylinders (net, both sides), kg.
    pub mass_in: Composition,
    /// Enthalpy that entered the cylinders (net, absolute), J.
    pub enthalpy_in: f64,
    /// Piston work done by the gas, J.
    pub work: f64,
    /// Heat lost to the walls, J.
    pub wall_heat: f64,
    /// Friction work, J.
    pub friction: f64,
    /// Work done by the pistons on the two-stroke crankcase gas, `∫ p_cc dV` (J; zero for a
    /// four-stroke): the shaft receives `work − crankcase_work`.
    pub crankcase_work: f64,
    /// Chemical energy of the carbon monoxide, hydrogen and other species of the products when they froze (J): it leaves
    /// with the exhaust gas, where the lumps do not represent it.
    pub chemical_loss: f64,
}

impl Totals {
    fn add(&mut self, o: &Totals) {
        for (m, d) in self.mass_in.iter_mut().zip(o.mass_in) {
            *m += d;
        }
        self.enthalpy_in += o.enthalpy_in;
        self.work += o.work;
        self.wall_heat += o.wall_heat;
        self.friction += o.friction;
        self.crankcase_work += o.crankcase_work;
        self.chemical_loss += o.chemical_loss;
    }
}

/// One point of the recorded in-cylinder trace.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TracePoint {
    /// Crank angle relative to the traced cylinder's firing TDC, degrees in (−360, 360].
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
    /// Swirl and tumble ratios: angular speeds of the charge over the crank speed.
    pub swirl_ratio: f64,
    /// See `swirl_ratio`.
    pub tumble_ratio: f64,
    /// Turbulence intensity, m/s.
    pub u_prime: f64,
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
    /// Cylinder, 0-based.
    pub cylinder: usize,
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

/// Results of one complete cycle of one cylinder (from its gas-exchange TDC to the next).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct CylinderCycle {
    /// Net indicated mean effective pressure, Pa.
    pub imep: f64,
    /// Piston work, J.
    pub work: f64,
    /// Peak pressure, Pa.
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
    /// Mass that left through the exhaust valves, kg.
    pub exhaust_mass: f64,
    /// Heat lost to the walls, J.
    pub wall_heat: f64,
    /// Change of the cylinder gas energy over the cycle, J.
    pub energy_change: f64,
    /// The spark found a charge outside the flammability limits (misfire).
    pub misfire: bool,
    /// Fresh charge (air and fuel lumps) in the cylinder at trapping (intake valve or exhaust port
    /// closing), kg.
    pub trapped_fresh: f64,
    /// Two-stroke crankcase pumping work `∮ p_cc dV` (J; zero for a four-stroke).
    pub pumping_work: f64,
    /// Chemical energy of the carbon monoxide and hydrogen of the products, J.
    pub chemical_loss: f64,
}

/// Results of one complete engine cycle (all cylinders).
#[derive(Debug, Clone, PartialEq)]
pub struct CycleResult {
    /// Mean engine speed, rpm.
    pub rpm: f64,
    /// Net indicated mean effective pressure (mean over the cylinders), Pa.
    pub imep: f64,
    /// Friction mean effective pressure, Pa.
    pub fmep: f64,
    /// Two-stroke crankcase pumping mean effective pressure, Pa (zero for a four-stroke).
    pub pmep: f64,
    /// Brake mean effective pressure, Pa.
    pub bmep: f64,
    /// Brake torque, N·m.
    pub torque: f64,
    /// Brake power, W.
    pub power: f64,
    /// Volumetric efficiency (air basis, intake reference density, total displacement;
    /// Heywood 1988 eq. 2.27).
    pub volumetric_efficiency: f64,
    /// Brake specific fuel consumption, g/kWh (∞ if no brake work).
    pub bsfc: f64,
    /// Brake fuel conversion efficiency.
    pub brake_efficiency: f64,
    /// Highest peak cylinder pressure, Pa.
    pub p_max: f64,
    /// Angle of that peak, deg ATDC of its cylinder.
    pub angle_p_max: f64,
    /// Angles at 10 / 50 / 90 % burned mass of cylinder 1, deg ATDC.
    pub burn_angles: [Option<f64>; 3],
    /// Earliest knock onset over the cylinders, deg ATDC.
    pub knock_angle: Option<f64>,
    /// Fuel mass inducted, all cylinders, kg.
    pub fuel_mass: f64,
    /// Air mass inducted, all cylinders, kg.
    pub air_mass: f64,
    /// Mean residual (burned) mass fraction at intake valve closing.
    pub residual_fraction: f64,
    /// Mass-averaged temperature of the gas leaving through the exhaust valves, K.
    pub exhaust_temperature: f64,
    /// Fractions of the fuel energy (m_f·LHV): brake work, friction, wall heat, exhaust and rest.
    pub energy_split: [f64; 4],
    /// Wall temperatures at the end of the cycle, K: head face, hottest exhaust valve, piston,
    /// top liner segment (cylinder 1), coolant (NaN when air cooled), oil.
    pub wall_temperatures: [f64; 6],
    /// Per-cylinder results.
    pub cylinders: Vec<CylinderCycle>,
    /// Misfired cylinders in this cycle.
    pub misfires: usize,
    /// Trapping efficiency: fresh charge trapped over fresh charge delivered (air + fuel) (Blair 1990
    /// §1.5; meaningful for a two-stroke).
    pub trapping_efficiency: f64,
    /// Fuel burned in the intake and exhaust ducts during this cycle (backfire, afterfire), kg.
    pub duct_fuel_burned: [f64; 2],
    /// Share of the fuel energy left in the carbon monoxide and hydrogen of the products.
    pub chemical_loss: f64,
}

#[derive(Debug, Clone, Default)]
struct CycleAcc {
    /// The accumulation started mid-cycle (first partial cycle, discarded).
    partial: bool,
    work: f64,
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
    misfire: bool,
    /// Fuel injected directly into the cylinder, kg.
    fuel_direct: f64,
    /// Fresh charge (air + fuel lumps) in the cylinder at trapping, kg.
    trapped_fresh: f64,
    /// Two-stroke crankcase pumping work, `∮ p_cc dV`, J.
    pumping: f64,
    /// Chemical energy of the frozen products, J.
    chemical_loss: f64,
}

#[derive(Debug, Clone, Default)]
struct Combustion {
    active: bool,
    /// Charge mass when the spark fired, kg.
    m_charge: f64,
    /// Burnable fuel mass when the spark fired, kg.
    burnable0: f64,
    knocking: bool,
    wiebe: Wiebe,
    /// Cycle-to-cycle multiplier of the turbulence intensity u′ (1 without variability).
    u_factor: f64,
    /// Age of the flame over the time scale of its development, `∫dt/τ_L` since the spark.
    age: f64,
}

/// State of one cylinder.
#[derive(Clone)]
struct Cyl {
    /// Cylinder index, 0-based.
    index: usize,
    /// Firing angle φ (local angle = θ − φ), rad.
    phase: f64,
    x: CylX,
    mode: ZoneMode,
    th: Thermo,
    /// Warm starts of the intake / exhaust face solves (pressure and slope of the last solve).
    hints: [FaceHint; 2],
    surfaces: Vec<(Surface, NodeId)>,
    valve_seated: Vec<bool>,
    ivc_ref: Option<WoschniReference>,
    rho_ivc: f64,
    after_spark: bool,
    knock: KnockIntegrator,
    comb: Combustion,
    side_force_prev: f64,
    acc: CycleAcc,
    last: Option<CylinderCycle>,
    /// Head-port pipes of each side.
    head_ports: [Vec<usize>; 2],
    /// Random sequence of the cyclic variability of this cylinder (SplitMix64 state).
    rng: u64,
    /// Outputs of the last parallel event pass, applied serially by `step`: impacts, valve seat
    /// changes (valve, seated), and whether the cylinder closed its cycle.
    impacts: Vec<ImpactEvent>,
    seat_changes: Vec<(usize, bool)>,
    cycle_closed: bool,
    /// Chemical energy lost by the products that froze in this event pass, J (see [`Totals::chemical_loss`]).
    chemical_loss: f64,
    /// Injection pulse in progress (port or direct injection).
    pulse: Pulse,
    /// Electrical width of the last main pulse, s.
    pulse_width: f64,
    /// Spark advance of this cycle with the control unit, rad: read from the map once, well before the
    /// spark, so that a change of the map cannot skip it.
    map_advance: f64,
    /// Direct-injection fuel rate over the current step, kg/s.
    fuel_rate: f64,
    /// A flame left the cylinder through the valves of this side (0 intake, 1 exhaust) during the
    /// last event pass.
    escape: Option<usize>,
    /// A flame is still alive in the unburned charge left after the valves opened during combustion
    /// (very slow or late burns): it lights the intake port when the intake valves open **[S]**.
    flame_alive: bool,
    /// Two-stroke: crankcase temperature guess (K), crankcase pressure of the last step (Pa), reed
    /// petal state, and the scavenge process: active, volume scavenge ratio, net transfer mass (kg)
    /// and the cylinder composition when the transfers opened.
    cc_t: f64,
    p_cc: f64,
    reed: crate::twostroke::ReedState,
    scav_active: bool,
    scav_sr: f64,
    scav_net: f64,
    scav_res: Composition,
    /// Two-stroke, for display only, never read by the calculation: mass gone from the intake duct to the crankcase, from
    /// there to the cylinder and on to the exhaust duct since the start, what came back taken off, kg; composition of the
    /// gas at the exhaust port.
    passed: [f64; 3],
    port_out: Composition,
    /// Second injection pulse (diesel pilot) and the compression-ignition state.
    pulse2: Pulse,
    dsl: crate::combustion::diesel::DieselState,
    /// Swirl, tumble and turbulence of the charge.
    motion: ChargeMotion,
    /// Last openings of the injector (ring), for display, their number, and the entry of each of the two pulses
    /// once open.
    sprays: [SprayPulse; SPRAYS],
    spray_count: usize,
    spray_of: [Option<usize>; 2],
    /// Last sparks (ring), for display; their numbers count from 1.
    sparks: [Spark; SPARKS],
}

/// Injector openings kept for display: as many as a slow image rate needs at high engine speed.
pub const SPRAYS: usize = 4;

/// One opening of an injector.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct SprayPulse {
    /// Simulated time of the opening, s.
    pub start: f64,
    /// Simulated time of the closing, or of the last step while it is open, s.
    pub end: f64,
    /// Fuel delivered so far, kg.
    pub mass: f64,
    /// Pressure difference across the nozzle at the opening, Pa.
    pub dp: f64,
}

/// Sparks kept for display: as many as a slow image rate needs at high engine speed.
pub const SPARKS: usize = 4;

/// One spark of the plugs of a cylinder.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Spark {
    /// Number of the spark since the engine was built, from 1 (0: none yet).
    pub number: u32,
    /// Simulated time of the discharge, s.
    pub time: f64,
    /// Crank angle of the discharge from the firing TDC, degrees (negative before it).
    pub angle_deg: f64,
    /// It lit the charge (no misfire).
    pub lit: bool,
}

/// Crank angle before firing TDC at which the advance of the next spark is read from the map, rad.
const ADVANCE_LATCH: f64 = 2.0 * PI / 3.0;

/// Fuel delivery state of the engine.
#[derive(Clone, Default)]
struct FuelState {
    /// Port injection: (pipe, cell) of each cylinder's injector.
    injector_cell: Vec<(usize, usize)>,
    /// Each carburettor: (pipe, cell) of the venturi throat, of the inlet and of the idle port.
    carb_cells: Vec<[(usize, usize); 3]>,
    /// Fuel delivered by each carburettor since construction, kg.
    carb_delivered: Vec<f64>,
    /// Liquid film mass per delivery point (one per injector; two per carburettor: venturi, idle), kg.
    film: Vec<f64>,
    /// Throttle at the previous step (accelerator pump).
    prev_throttle: f64,
    /// Main and idle jet flows of each carburettor, kg/s (fuel column state).
    jet_flow: Vec<[f64; 2]>,
    /// Absolute enthalpy of the liquid fuel at its temperature, J/kg.
    h_liquid: f64,
    /// Fuel delivered by the fuel system since construction, kg.
    delivered: f64,
    /// Duct-burned fuel at the end of the previous engine cycle (intake, exhaust), kg.
    duct_burned_prev: [f64; 2],
    /// Lateral sources of the current step (work buffer).
    sources: Vec<(usize, usize, CellSource)>,
    /// Flammable equivalence-ratio range.
    limits: (f64, f64),
}

/// Angles at which a cam law lifts its valve off the seat and puts it back, rad (found by bisection on the
/// lift: kept instead of being computed at every step), with the law they belong to.
#[derive(Clone)]
struct CamTiming {
    law: LiftLaw,
    opening: f64,
    closing: f64,
}

impl CamTiming {
    fn new(law: &LiftLaw) -> Self {
        CamTiming { law: *law, opening: law.valve_opening().si(), closing: law.closing().si() }
    }
}

/// Work buffers of one cylinder during a step, alone on their cache lines: the cylinders are advanced by
/// different threads.
#[derive(Clone)]
#[repr(align(128))]
struct CylWork {
    err: Option<SimError>,
    /// First stage: derivative, predicted state and thermodynamic state.
    d1: CylX,
    x1: CylX,
    th1: Thermo,
    /// Rates of the first stage, then their Heun average.
    a: Aux,
    /// Gas torque of the second stage, N·m.
    torque2: f64,
    /// Terms of the cylinder in the crank inertia and its derivative, at the last stage run.
    inertia: [f64; 2],
    /// Heun-averaged fluxes of the valves into their pipes.
    flux: [FaceFlux; 2],
    couple: ValveCoupling,
    shared: SharedRates,
    /// Heat given to each surface (J) and gas-side conductance integrated over time (J/K), since the last
    /// [`Engine::flush_wall_heat`].
    wall_heat: [f64; MAX_SURFACES],
    wall_ha: [f64; MAX_SURFACES],
    /// The cylinder had two zones since then.
    two_zones: bool,
}

/// What a cylinder adds during a step to the engine totals: gathered by its thread on its own cache lines,
/// summed serially.
#[derive(Clone, Copy, Default)]
struct SharedRates {
    totals: Totals,
    burn_limited: bool,
    outflow_limited: bool,
}

/// Crank angles and speeds of the stages of a step.
#[derive(Clone, Copy, Default)]
struct CrankStep {
    /// Acceleration at the start, rad/s².
    acc1: f64,
    /// Predicted end (second stage).
    theta1: f64,
    omega1: f64,
    /// End of the step.
    theta: f64,
    omega: f64,
}

/// The engine simulation.
#[derive(Clone)]
pub struct Engine {
    profile: StepProfile,
    numerics: Numerics,
    numerics_sub0: u64,
    /// Woschni multipliers per surface group (head with valves, piston, liner).
    split_mult: [f64; 3],
    /// Gas-side heat per surface group over the current engine cycle, J.
    split_acc: [f64; 3],
    /// A cylinder burned during the current engine cycle.
    split_fired: bool,
    split_last: [f64; 3],
    /// Exponential mean of the unmultiplied gas-side heat per group over fired cycles, J.
    split_raw: [f64; 3],
    /// Configuration.
    pub cfg: EngineConfig,
    /// Gas model.
    pub gas: GasModel,
    /// Thermal model of the structure.
    pub walls: EngineWalls,
    /// Load on the crankshaft.
    pub load: Load,
    /// Shared by the copies of the engine (a checkpoint at every cycle): it never changes.
    flame: Option<Arc<FlameTables>>,
    cyl: Vec<Cyl>,
    phases: Vec<f64>,
    theta: f64,
    omega: f64,
    dt: f64,
    time: f64,
    deck_gap: f64,
    /// Lift-off and seating angles of the intake cam law.
    intake_timing: CamTiming,
    /// Wall areas of the chamber at zero gap (the liner area grows linearly with the gap).
    areas_at_deck: SurfaceAreas,
    /// Chamber seen by the charge motion.
    shape: ChamberShape,
    y_intake: Composition,
    h_intake: f64,
    y_exhaust: Composition,
    h_exhaust: f64,
    fmep: f64,
    p_max_prev: f64,
    thermal_counter: usize,
    thermal_every: usize,
    totals: Totals,
    cycle_start: f64,
    cycle_partial: bool,
    /// Results of the last completed engine cycle.
    pub last_cycle: Option<CycleResult>,
    /// Number of completed engine cycles.
    pub cycles: usize,
    /// Record the in-cylinder trace of cylinder `trace_cylinder` each cycle.
    pub record_trace: bool,
    /// Cylinder whose trace is recorded (0-based).
    pub trace_cylinder: usize,
    trace: Vec<TracePoint>,
    /// Trace of the last completed cycle (if recording), shared by the copies of the engine.
    pub last_trace: Arc<Vec<TracePoint>>,
    node_energy: Vec<f64>,
    /// Per wall node, since the last reset in `warm_up`: in-cylinder gas heat (J), `∫h·A dt` (J/K) and
    /// `∫h·A·T_gas dt` (J), for the effective gas temperature and conductance.
    wall_gas: Vec<(f64, f64, f64)>,
    /// Time each valve of each cylinder was seated since the last reset in `warm_up`, s.
    seated_time: Vec<Vec<f64>>,
    friction_energy: f64,
    /// Intake and exhaust ducts (milestone 2); `None` with constant-pressure reservoirs.
    pub ducts: Option<DuctRuntime>,
    /// Share of the head-port gas heat received by the valve backs, per side.
    valve_back_share: [f64; 2],
    /// Cumulative heat from the head-port gas to the engine structure, J.
    port_heat: f64,
    /// Electric starter.
    pub starter: Starter,
    /// Ignition switched on (sparks fire).
    pub ignition: bool,
    /// Impacts that happened during the last step.
    pub impacts: Vec<ImpactEvent>,
    decompressor_valve: usize,
    work: Vec<CylWork>,
    fuel: FuelState,
    /// Control unit (only runs when `cfg.ecu.enabled`).
    pub ecu: Ecu,
    /// Length of one engine cycle (4π or 2π) and the angle that closes a cycle (gas-exchange TDC of a
    /// four-stroke, BDC of a two-stroke), rad.
    cycle: f64,
    cycle_boundary: f64,
    /// Two-stroke transfer opening and exhaust closing angles (rad after TDC), precomputed.
    ts_angles: (f64, f64),
}

impl Engine {
    /// Builds the engine at `speed` (rad/s), held by an ideal dynamometer.
    pub fn new(cfg: EngineConfig, speed: f64) -> Result<Self, SimError> {
        let mut gas = GasModel::new(cfg.fuel.clone());
        // Not with the single zone of the diesel combustion, whose mean temperature hides the hot burned gas **[S]**.
        if cfg.dissociation && matches!(cfg.combustion, CombustionKind::Flame | CombustionKind::Wiebe) {
            gas = gas.with_equilibrium();
        }
        let deck_gap = cfg
            .chamber
            .gap_for_volume(cfg.kin.clearance_volume())
            .ok_or_else(|| SimError::Config(crate::engine::config::clearance_message(&cfg.chamber, cfg.kin.clearance_volume())))?;
        // The plug electrode must stay in the gas at TDC (a piston dome can reach it).
        for p in &cfg.layout.plugs {
            let tip = cfg.chamber.plug_point(p.x.si(), p.y.si(), p.protrusion.si());
            if !cfg.chamber.contains(tip, deck_gap) {
                return Err(SimError::Config(t!("the piston dome hits the spark plug at TDC: lower the dome or the compression ratio").into()));
            }
        }
        cfg.layout.validate(cfg.min_bridge).map_err(|e| SimError::Config(e.to_string()))?;
        let n_cyl = cfg.cylinders.len();
        if n_cyl == 0 {
            return Err(SimError::Config(t!("at least one cylinder is required").into()));
        }

        // Flame tables (for both flame and Wiebe models: the Wiebe model uses them for wetted areas).
        let points: Vec<[f64; 3]> = cfg
            .layout
            .plugs
            .iter()
            .map(|p| cfg.chamber.plug_point(p.x.si(), p.y.si(), p.protrusion.si()))
            .collect();
        let stroke = cfg.kin.s_max() - cfg.kin.s_min();
        let flame = (!points.is_empty()).then(|| {
            Arc::new(FlameTables::compute(&cfg.chamber, &points, deck_gap, deck_gap + stroke, cfg.flame_table_size.0, cfg.flame_table_size.1))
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
        spec.cylinders = n_cyl;
        spec.deck_clearance = deck_gap;
        spec.ambient_temperature = cfg.ambient_temperature;
        spec.initial_temperature = cfg.ambient_temperature;
        cfg.cooling.apply(&mut spec);
        let mut walls = EngineWalls::build(&spec);
        walls.net.set_capacity_scale(cfg.thermal_acceleration);

        // With ducts, the reference intake state (volumetric efficiency, initial charge) is ambient.
        let mut cfg = cfg;
        if cfg.ducts.is_some() {
            cfg.intake = Reservoir { p: cfg.ambient_pressure, t: cfg.ambient_temperature };
        }
        // Ports and initial charge: each cylinder at intake conditions with some residual.
        // With a fuel system the intake draws air; fuel is delivered by the system (architecture §23.3).
        let y_premixed = gas.fresh_mixture(cfg.phi, 0.0);
        let y_intake = if cfg.fuel_system.delivers() { [1.0, 0.0, 0.0] } else { y_premixed };
        let y_exhaust = fractions(&gas.burn(&y_premixed));
        let h_intake = gas.h(&y_intake, cfg.intake.t);
        let h_exhaust = gas.h(&y_exhaust, cfg.exhaust.t);
        let theta0 = -PI; // cylinder 1 at BDC before its firing TDC: compression stroke, valves closed
        let y0 = gas.fresh_mixture(cfg.phi, 0.08);
        let t0 = 330.0;
        let dt = 1.0 / (cfg.rate_multiplier * BASE_RATE);
        let ducts = cfg.ducts.clone().map(|mut sys| {
            for p in &mut sys.pipes {
                p.dx = cfg.scaled_dx(p.length, p.dx);
            }
            let mut d = DuctRuntime::new(sys, &gas, cfg.ambient_pressure, cfg.ambient_temperature, y_intake, y_exhaust, [1.0, 0.0, 0.0]);
            // Its schedule also runs the cylinders: none may be missing (the preset loader checks it).
            assert_eq!(d.cylinders(), cfg.cylinders.len(), "every cylinder must be connected to the ducts");
            d.set_capacity_scale(cfg.thermal_acceleration);
            d.throttle = cfg.throttle;
            d.idle = cfg.idle_throttle;
            d.plate_open = cfg.fuel_system.quantity.is_some();
            d.set_double_precision(cfg.double_precision);
            d.set_multirate(cfg.multirate, dt, cfg.double_precision);
            d.set_threads(Self::pipe_threads(cfg.threads, d.pipes.iter().map(|p| p.n_cells()).sum(), d.pipes.len() + cfg.cylinders.len()));
            if cfg.duct_combustion {
                d.flame_limits = Some(phi_limits(&gas));
            }
            d
        });
        let mut fuel = FuelState {
            prev_throttle: cfg.throttle,
            h_liquid: gas.fuel_h_delivered(cfg.fuel_system.fuel_temperature, cfg.ambient_temperature),
            limits: phi_limits(&gas),
            ..FuelState::default()
        };
        if let Some(d) = &ducts {
            // Cell of pipe end `port` (`dist` m into the pipe from that end).
            let cell = |port: super::ducts::PortRef, dist: f64| {
                let p = &d.pipes[port.pipe];
                let n = p.n_cells();
                let k = ((dist / p.dx()) as usize).min(n - 1);
                (port.pipe, if port.end == crate::flow::face::End::Left { k } else { n - 1 - k })
            };
            match &cfg.fuel_system.kind {
                FuelSystemKind::PortInjection => {
                    fuel.injector_cell = (0..n_cyl).map(|c| cell(cfg.fuel_system.injector_port(&d.sys, c).unwrap_or(d.valve_port[c][0]), cfg.fuel_system.injector_distance)).collect();
                    fuel.film = vec![0.0; n_cyl];
                }
                FuelSystemKind::Carburettor(list) => {
                    fuel.carb_cells = list.iter().map(|k| [cell(k.venturi, 0.0), cell(k.inlet, 0.0), cell(k.idle_port, 0.0)]).collect();
                    fuel.film = vec![0.0; 2 * list.len()];
                    fuel.jet_flow = vec![[0.0; 2]; list.len()];
                    fuel.carb_delivered = vec![0.0; list.len()];
                }
                _ => {}
            }
        }
        let mut valve_back_share = [0.0; 2];
        let mut cyl = Vec::with_capacity(n_cyl);
        for (c, place) in cfg.cylinders.iter().enumerate() {
            let cw = &walls.cylinders[c];
            let mut surfaces = vec![(Surface::HeadFace, cw.head_face), (Surface::Piston, cw.piston)];
            for (i, &n) in cw.valves.iter().enumerate() {
                surfaces.push((Surface::Valve(i), n));
            }
            for (i, &n) in cw.liner.iter().enumerate() {
                surfaces.push((Surface::Liner(i), n));
            }
            if surfaces.len() > MAX_SURFACES {
                return Err(SimError::Config(t!("too many wall surfaces").into()));
            }
            let mut head_ports = [Vec::new(), Vec::new()];
            if let Some(d) = &ducts {
                for (s, kind) in [ValveKind::Intake, ValveKind::Exhaust].into_iter().enumerate() {
                    head_ports[s] = d.head_ports(c, kind);
                    if c == 0 {
                        // Share of the port gas heat taken by the valve tulips and stems: their
                        // wetted area (≈ face area, back of the tulip) over the total wetted area of
                        // the port **[S]**.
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
            }
            let local = theta0 - place.firing_angle;
            let v0 = cfg.kin.volume(local);
            // Two-stroke crankcase: ambient state, intake composition.
            let cc0 = y_intake;
            let cc_mass0 = cfg.two_stroke.as_ref().map(|ts| cfg.ambient_pressure * ts.crankcase.volume(&cfg.kin, local) / (gas.r(&cc0) * cfg.ambient_temperature)).unwrap_or(0.0);
            let m0 = cfg.intake.p * v0 / (gas.r(&y0) * t0);
            let st = CylinderState::single(&gas, [y0[0] * m0, y0[1] * m0, y0[2] * m0], t0);
            let guess = Thermo { p: cfg.intake.p, t_u: t0, t_b: t0, t_mean: t0, iterations: 0 };
            let th = st.thermo(&gas, ZoneMode::Single, v0, &guess)?;
            cyl.push(Cyl {
                index: c,
                hints: [FaceHint::default(); 2],
                phase: place.firing_angle,
                x: CylX {
                    st,
                    m_e: 0.0,
                    cc: cc0.map(|v| v * cc_mass0),
                    cc_u: cc_mass0 * gas.u(&cc0, cfg.ambient_temperature),
                },
                mode: ZoneMode::Single,
                th,
                surfaces,
                valve_seated: vec![true; cfg.layout.valves.len()],
                ivc_ref: None,
                rho_ivc: m0 / v0,
                motion: ChargeMotion::initial(cfg.kin.mean_piston_speed(speed.abs())),
                sprays: Default::default(),
                spray_count: 0,
                sparks: Default::default(),
                spray_of: [None; 2],
                after_spark: false,
                knock: KnockIntegrator::new(),
                comb: comb.clone(),
                side_force_prev: 0.0,
                acc: CycleAcc { partial: true, u_start: st.u, ..CycleAcc::default() },
                last: None,
                head_ports,
                // One deterministic stream per cylinder (seed and cylinder index mixed).
                rng: cfg.seed ^ 0x9E37_79B9_7F4A_7C15 ^ (c as u64 + 1).wrapping_mul(0xD1B5_4A32_D192_ED03),
                impacts: Vec::with_capacity(8),
                seat_changes: Vec::with_capacity(8),
                cycle_closed: false,
                chemical_loss: 0.0,
                pulse: Pulse::default(),
                pulse_width: 0.0,
                map_advance: cfg.advance,
                fuel_rate: 0.0,
                escape: None,
                flame_alive: false,
                cc_t: cfg.ambient_temperature,
                p_cc: cfg.ambient_pressure,
                reed: Default::default(),
                scav_active: false,
                scav_sr: 0.0,
                scav_net: 0.0,
                scav_res: [0.0, 0.0, 1.0],
                passed: [0.0; 3],
                port_out: [0.0, 0.0, 1.0],
                pulse2: Pulse::default(),
                dsl: Default::default(),
            });
        }
        let ecu = Ecu::new(&cfg, ducts.as_ref(), cfg.thermal_start == ThermalStart::Warm);
        let phases: Vec<f64> = cyl.iter().map(|c| c.phase).collect();
        let work = cyl
            .iter()
            .map(|cy| CylWork {
                err: None,
                d1: CylX::zero(),
                x1: CylX::zero(),
                th1: cy.th,
                a: Aux::zero(),
                torque2: 0.0,
                inertia: [0.0; 2],
                flux: [FaceFlux::zero(); 2],
                couple: ValveCoupling::default(),
                shared: SharedRates::default(),
                wall_heat: [0.0; MAX_SURFACES],
                wall_ha: [0.0; MAX_SURFACES],
                two_zones: false,
            })
            .collect();

        let mut e = Self {
            gas,
            walls,
            load: Load::ImposedSpeed { omega: speed },
            flame,
            cyl,
            phases,
            theta: theta0,
            omega: speed,
            dt,
            time: 0.0,
            deck_gap,
            intake_timing: CamTiming::new(&cfg.intake_law),
            areas_at_deck: cfg.chamber.surface_areas(0.0),
            shape: ChamberShape {
                bore: cfg.kin.bore.si(),
                bowl: match cfg.chamber.crown {
                    PistonCrown::Bowl { diameter, .. } => (diameter.si(), cfg.chamber.bowl_volume()),
                    _ => (0.0, 0.0),
                },
            },
            y_intake,
            h_intake,
            y_exhaust,
            h_exhaust,
            fmep: 0.0,
            p_max_prev: 40e5,
            thermal_counter: 0,
            thermal_every: (cfg.thermal_step / dt).round().max(1.0) as usize,
            totals: Totals::default(),
            cycle_start: 0.0,
            cycle_partial: true,
            last_cycle: None,
            cycles: 0,
            record_trace: false,
            trace_cylinder: 0,
            trace: Vec::new(),
            last_trace: Arc::default(),
            node_energy: Vec::new(),
            wall_gas: Vec::new(),
            seated_time: vec![vec![0.0; cfg.layout.valves.len()]; n_cyl],
            friction_energy: 0.0,
            ducts,
            valve_back_share,
            port_heat: 0.0,
            starter: cfg.starter,
            ignition: true,
            impacts: Vec::with_capacity(8),
            decompressor_valve: cfg.layout.valves.iter().position(|v| v.kind == ValveKind::Exhaust).unwrap_or(usize::MAX),
            work,
            profile: StepProfile::default(),
            numerics: Numerics::default(),
            numerics_sub0: 0,
            split_mult: [1.0; 3],
            split_acc: [0.0; 3],
            split_fired: false,
            split_last: [0.0; 3],
            split_raw: [0.0; 3],
            fuel,
            ecu,
            cycle: cfg.cycle_angle(),
            cycle_boundary: if cfg.two_stroke.is_some() { PI } else { 2.0 * PI },
            ts_angles: cfg.two_stroke.as_ref().map(|ts| (ts.transfer_opening(&cfg.kin), ts.exhaust_closing(&cfg.kin))).unwrap_or((0.0, 0.0)),
            cfg,
        };
        e.node_energy = vec![0.0; e.walls.net.node_count()];
        e.wall_gas = vec![(0.0, 0.0, 0.0); e.walls.net.node_count()];
        e.fmep = e.cfg.friction.fmep(e.p_max_prev, e.cfg.kin.mean_piston_speed(speed));
        if e.cfg.thermal_start == ThermalStart::Warm {
            // Typical warm temperatures as a starting guess, refined by `warm_up`.
            if let Some(n) = e.walls.coolant {
                e.walls.net.set_temperature(n, 363.0);
            }
            e.walls.net.set_temperature(e.walls.oil, 370.0);
        }
        Ok(e)
    }

    /// Threads for the duct and cylinder work: `requested`, or automatically one per 40 cells, at least
    /// 3 and at most 7, no more than there are pipes and cylinders to share out, and leaving two
    /// logical cores to the audio and UI threads. Measured on 6 cores / 12 threads (best cycle of three runs, µs
    /// per step at 2, 3, 4, 5, 6, 8 threads): ducted single cylinder 4.6, 3.4, 3.2, 3.3, 3.3, 4.5; inline four
    /// 12.7, 9.0, 7.9, 7.3, 6.9, 7.7; V8 22.6, 16.2, 13.0, 11.9, 11.2, 11.2; V24 (from 5) 25.7, 24.4, 25.9.
    /// In the application (architecture §42), 7 instead of 6 keep the V8 in real time without a gap in the sound; 8
    /// starve the interface.
    fn pipe_threads(requested: usize, cells: usize, items: usize) -> usize {
        if requested > 0 {
            return requested;
        }
        let cores = std::thread::available_parallelism().map(|n| n.get()).unwrap_or(1);
        cells.div_ceil(40).clamp(3, 7).min(items.max(1)).min(cores.saturating_sub(2).max(1))
    }

    /// Runs the duct and cylinder work on `threads` participants (0: the automatic choice of the
    /// configuration). Results do not depend on it.
    pub fn set_threads(&mut self, threads: usize) {
        let cells = self.ducts.as_ref().map(|d| d.pipes.iter().map(|p| p.n_cells()).sum()).unwrap_or(0);
        let items = self.ducts.as_ref().map(|d| d.pipes.len()).unwrap_or(0) + self.cyl.len();
        if let Some(d) = &mut self.ducts {
            d.set_threads(Self::pipe_threads(threads, cells, items));
        }
    }

    /// Internal time step, s.
    pub fn dt(&self) -> f64 {
        self.dt
    }

    /// Simulated time, s.
    pub fn time(&self) -> f64 {
        self.time
    }

    /// Unwrapped crank angle, rad (0 = firing TDC of cylinder 1 in the first cycle).
    pub fn theta(&self) -> f64 {
        self.theta
    }

    /// Crank speed, rad/s.
    pub fn omega(&self) -> f64 {
        self.omega
    }

    /// Number of cylinders.
    pub fn n_cylinders(&self) -> usize {
        self.cyl.len()
    }

    /// Firing angle of cylinder `c`, rad.
    pub fn firing_angle(&self, c: usize) -> f64 {
        self.cyl[c].phase
    }

    /// Local crank angle of cylinder `c` (θ − φ_c), rad.
    pub fn local_theta(&self, c: usize) -> f64 {
        self.theta - self.cyl[c].phase
    }

    /// Pressure / temperatures of cylinder 1.
    pub fn thermo(&self) -> Thermo {
        self.cyl[0].th
    }

    /// Pressure / temperatures of cylinder `c`.
    pub fn cylinder_thermo(&self, c: usize) -> Thermo {
        self.cyl[c].th
    }

    /// Zone mode of cylinder 1.
    pub fn zone_mode(&self) -> ZoneMode {
        self.cyl[0].mode
    }

    /// Zone mode of cylinder `c`.
    pub fn cylinder_zone_mode(&self, c: usize) -> ZoneMode {
        self.cyl[c].mode
    }

    /// Gas state of cylinder 1 (masses, energy).
    pub fn cylinder(&self) -> &CylinderState {
        &self.cyl[0].x.st
    }

    /// Gas state of cylinder `c`.
    pub fn cylinder_state(&self, c: usize) -> &CylinderState {
        &self.cyl[c].x.st
    }

    /// Total gas mass in all cylinders, kg.
    pub fn cylinders_mass(&self) -> f64 {
        self.cyl.iter().map(|c| c.x.st.mass()).sum()
    }

    /// Total internal energy of the gas in all cylinders, J.
    pub fn cylinders_energy(&self) -> f64 {
        self.cyl.iter().map(|c| c.x.st.u).sum()
    }

    /// Cumulative bookkeeping.
    pub fn totals(&self) -> Totals {
        self.totals
    }

    /// Sets the speed held by the dynamometer (switches to an imposed-speed load).
    pub fn set_speed(&mut self, omega: f64) {
        self.load = Load::ImposedSpeed { omega };
        self.omega = omega;
    }

    /// Length of one engine cycle, rad.
    pub fn cycle_angle(&self) -> f64 {
        self.cycle
    }

    /// Crank angle `theta` relative to firing TDC in degrees, within one engine cycle centred on it
    /// ((−360, 360] for a four-stroke, (−180, 180] for a two-stroke).
    pub fn angle_deg_pub(&self, theta: f64) -> f64 {
        self.angle_deg(theta)
    }

    /// Two-stroke crankcase of cylinder `c`: gas mass (kg), absolute internal energy (J), pressure
    /// (Pa) of the last step; zeros for a four-stroke.
    pub fn crankcase_state(&self, c: usize) -> (f64, f64, f64) {
        let cy = &self.cyl[c];
        (total(&cy.x.cc), cy.x.cc_u, if self.cfg.two_stroke.is_some() { cy.p_cc } else { 0.0 })
    }

    /// Two-stroke: what the display shows of the gas under the piston of cylinder `c`; `None` for a four-stroke.
    pub fn crankcase_sample(&self, c: usize) -> Option<super::snapshot::CrankcaseSample> {
        let ts = self.cfg.two_stroke.as_ref()?;
        let cy = &self.cyl[c];
        let y = fractions(&cy.x.cc);
        let volume = ts.crankcase.volume(&self.cfg.kin, self.local_theta(c));
        Some(super::snapshot::CrankcaseSample {
            p: cy.p_cc,
            t: cy.cc_t,
            volume,
            density: total(&cy.x.cc) / volume.max(1e-9),
            y_fuel: y[1],
            y_burned: y[2],
            passed: cy.passed,
            leaving: [cy.port_out[1], cy.port_out[2]],
            edge_shift: ts.power_valve.as_ref().map_or(0.0, |v| v.edge_shift(self.omega())),
        })
    }

    /// Two-stroke reed petal tip lift of cylinder `c`, m.
    pub fn reed_lift(&self, c: usize) -> f64 {
        self.cyl[c].reed.y
    }

    /// Crank angle relative to firing TDC, deg in (−360, 360] (four-stroke convention).
    pub fn angle_atdc_deg(theta: f64) -> f64 {
        let mut a = theta.rem_euclid(CYCLE);
        if a > PI * 2.0 {
            a -= CYCLE;
        }
        a.to_degrees()
    }

    /// Lift of valve `valve` of a cylinder at local angle `local`, m (decompressor included).
    fn lift_local(&self, valve: usize, local: f64, omega: f64) -> f64 {
        let v = &self.cfg.layout.valves[valve];
        let law = match v.kind {
            ValveKind::Intake => &self.cfg.intake_law,
            ValveKind::Exhaust => &self.cfg.exhaust_law,
        };
        let base = v.lift(law, local);
        let dec = &self.cfg.decompressor;
        if valve == self.decompressor_valve && dec.enabled && omega.abs() < dec.cut_out_speed {
            let a = self.angle_deg(local).to_radians();
            base.max(dec.lift_at(a, omega))
        } else {
            base
        }
    }

    /// Current lift of valve `i` of cylinder 1, m (decompressor included).
    pub fn valve_lift(&self, i: usize) -> f64 {
        self.cylinder_valve_lift(0, i)
    }

    /// Current lift of valve `i` of cylinder `c`, m.
    pub fn cylinder_valve_lift(&self, c: usize, i: usize) -> f64 {
        self.lift_local(i, self.local_theta(c), self.omega)
    }

    /// Gap between piston crown and deck plane at TDC, m.
    pub fn deck_gap(&self) -> f64 {
        self.deck_gap
    }

    /// Burned fraction of the charge of cylinder `c` (0 outside combustion).
    pub fn burned_fraction(&self, c: usize) -> f64 {
        let cy = &self.cyl[c];
        let burned = total(&cy.x.st.mb);
        if cy.comb.active && cy.comb.m_charge > 0.0 { (burned / cy.comb.m_charge).clamp(0.0, 1.0) } else { 0.0 }
    }

    /// Flame radius around each plug of cylinder `c`, m (0 outside combustion).
    pub fn flame_radius_of(&self, c: usize) -> f64 {
        let cy = &self.cyl[c];
        self.flame_radius(cy.mode, &cy.x.st, &cy.th, cy.x.m_e, self.gap(self.local_theta(c)))
    }

    /// Flame radius of cylinder 1, m.
    pub fn current_flame_radius(&self) -> f64 {
        self.flame_radius_of(0)
    }

    fn any_valve_open(&self, local: f64, omega: f64) -> bool {
        if let Some(ts) = &self.cfg.two_stroke {
            use crate::twostroke::PortKind;
            let x = self.cfg.kin.distance_from_tdc(local);
            return ts.port_area(PortKind::Exhaust, x, omega) > 0.0 || ts.port_area(PortKind::Transfer, x, omega) > 0.0;
        }
        (0..self.cfg.layout.valves.len()).any(|i| self.lift_local(i, local, omega) > 0.0)
    }

    fn gap(&self, local: f64) -> f64 {
        self.deck_gap + self.cfg.kin.distance_from_tdc(local)
    }

    /// Flame radius for the current zone split (0 in single-zone mode).
    fn flame_radius(&self, mode: ZoneMode, st: &CylinderState, th: &Thermo, m_e: f64, gap: f64) -> f64 {
        match (&self.flame, mode) {
            (Some(f), ZoneMode::Two) => {
                let rho_u = st.unburned_density(&self.gas, th);
                let v_e = st.burned_volume(&self.gas, th) + (m_e - total(&st.mb)).max(0.0) / rho_u;
                f.radius_for_volume(v_e, gap)
            }
            _ => 0.0,
        }
    }

    /// Time derivative of the state `x` of cylinder `cy` at crank angle `theta` and speed `omega`. `first`: the
    /// result of the first stage of the same step, for the second one.
    fn cyl_deriv(&self, cy: &Cyl, x: &CylX, theta: f64, omega: f64, guess: &Thermo, first: Option<&Aux>) -> Result<(CylX, Aux, Thermo), SimError> {
        let kin = &self.cfg.kin;
        let gas = &self.gas;
        let local = theta - cy.phase;
        let mut mark = Mark::start();
        let hints = first.map_or(&cy.hints, |a| &a.hints);
        let motion = kin.motion(local);
        let v = motion.volume;
        let dvdt = motion.dvolume * omega;
        let th = x.st.thermo(gas, cy.mode, v, guess)?;
        mark.lap(Slot::CylThermo);
        let mut d = CylX::zero();
        let mut aux = Aux::zero();
        let sp = kin.mean_piston_speed(omega.abs());

        // Valve lifts, once for the flow areas and the heat transfer regime.
        const MAX_VALVES: usize = 8;
        let valves = &self.cfg.layout.valves;
        let mut lifts = [0.0; MAX_VALVES];
        let any_open = if self.cfg.two_stroke.is_some() || valves.len() > MAX_VALVES {
            self.any_valve_open(local, omega)
        } else {
            for (i, l) in lifts.iter_mut().enumerate().take(valves.len()) {
                *l = self.lift_local(i, local, omega);
            }
            lifts.iter().any(|l| *l > 0.0)
        };
        let lift = |i: usize| if i < MAX_VALVES { lifts[i] } else { self.lift_local(i, local, omega) };

        // --- Gas exchange (single-zone only; two zones are collapsed before any valve opens) ---
        let mut cc_work = 0.0;
        let mut h_cc = 0.0; // enthalpy rate into the crankcase through its inlet (two-stroke)
        let mut h_tr = 0.0; // enthalpy rate from the crankcase into the cylinder (two-stroke)
        if let Some(ts) = &self.cfg.two_stroke {
            use crate::twostroke::PortKind;
            let xp = motion.distance;
            // Crankcase state.
            let vcc = ts.crankcase.volume(kin, local);
            let ycc = fractions(&x.cc);
            let mcc = total(&x.cc);
            let tcc = gas.t_from_u(&ycc, x.cc_u / mcc, cy.cc_t);
            let rcc = gas.r(&ycc);
            let pcc = mcc * rcc * tcc / vcc;
            cc_work = pcc * ts.crankcase.dvolume_dtheta(kin, local) * omega;
            aux.cc_work = -cc_work;
            let ccg = GasState { p: pcc, t: tcc, r: rcc, gamma: gas.gamma(&ycc, tcc) };
            let cc_vs = VolumeState { p: pcc, t: tcc, y: ycc, r: rcc, gamma: ccg.gamma, h: gas.h(&ycc, tcc) };
            aux.p_cc = pcc;
            let y = fractions(&x.st.mu);
            let cylg = GasState { p: th.p, t: th.t_u, r: gas.r(&y), gamma: gas.gamma(&y, th.t_u) };
            let single = cy.mode == ZoneMode::Single;
            // Transfer ports: orifice crankcase ↔ cylinder (transfer ducts lumped into the crankcase **[S]**).
            let a_tr = if single { ts.port_area(PortKind::Transfer, xp, omega) } else { 0.0 };
            if a_tr > 0.0 {
                let mdot = signed_mass_flow(a_tr, &ccg, &cylg); // > 0 into the cylinder
                let (yd, hd) = if mdot > 0.0 { (ycc, cc_vs.h) } else { (y, gas.h(&y, th.t_u)) };
                for k in 0..3 {
                    d.st.mu[k] += mdot * yd[k];
                    d.cc[k] -= mdot * yd[k];
                }
                h_tr = mdot * hd;
                aux.transfer_in = mdot;
                if mdot > 0.0 {
                    // Volume scavenge ratio (Blair 1990 eqs. 5.1.10–5.1.12): delivered volume at the
                    // crankcase density, expanded by the pressure ratio p_cc / p_cyl, over the
                    // instantaneous cylinder volume.
                    aux.sr_rate = mdot / (pcc / (rcc * tcc)) * (pcc / th.p) / v;
                }
            }
            // Exhaust gas: the scavenging model sets its composition during the scavenge process.
            let y_ex = match (cy.scav_active, ts.scavenging.exhaust_purity(cy.scav_sr)) {
                (true, Some(pi)) => {
                    let mut yo = [0.0; 3];
                    for k in 0..3 {
                        yo[k] = pi * ycc[k] + (1.0 - pi) * cy.scav_res[k];
                    }
                    // The cylinder must hold what leaves: otherwise the mixture leaves **[S]**.
                    if (0..3).any(|k| yo[k] > 1e-9 && y[k] < 0.5 * yo[k]) { y } else { yo }
                }
                _ => y,
            };
            let ex_vs = VolumeState { p: th.p, t: th.t_u, y: y_ex, r: gas.r(&y_ex), gamma: gas.gamma(&y_ex, th.t_u), h: gas.h(&y_ex, th.t_u) };
            // Reeds and a skirt-controlled port are crossed one after the other; without either, the
            // other alone. The reeds see the crankcase pressure even while the port is shut [S].
            let a_in = match &ts.reed {
                Some(r) if ts.ports.iter().any(|p| p.kind == PortKind::Intake) => crate::fuel::series_area(r.effective_area(cy.reed.y), ts.port_area(PortKind::Intake, xp, omega)),
                Some(r) => r.effective_area(cy.reed.y),
                None => ts.port_area(PortKind::Intake, xp, omega),
            };
            let a_ex = if single { ts.port_area(PortKind::Exhaust, xp, omega) } else { 0.0 };
            if let Some(ducts) = &self.ducts {
                for (s, kind, area, vs) in [(0, ValveKind::Intake, a_in, cc_vs), (1, ValveKind::Exhaust, a_ex, ex_vs)] {
                    let end = ducts.valve_end(cy.index, kind);
                    let f = if area > 0.0 {
                        let mut h = hints[s];
                        let raw = network::valve_flux_hinted(gas, area, &vs, end, &mut h);
                        aux.hints[s] = h;
                        let lim = network::limit_outflow(raw, end, self.dt);
                        if lim.mass != raw.mass {
                            aux.outflow_limited += 1;
                        }
                        lim
                    } else {
                        match first {
                            Some(a) if a.port_area[s] <= 0.0 => a.port_flux[s],
                            _ => network::closed_end(end),
                        }
                    };
                    aux.port_flux[s] = f;
                    aux.port_gas[s] = vs;
                    aux.port_area[s] = area;
                    for k in 0..3 {
                        aux.m_in[s][k] -= f.species[k];
                        if s == 0 {
                            d.cc[k] -= f.species[k];
                        } else {
                            d.st.mu[k] -= f.species[k];
                        }
                    }
                    aux.h_in[s] -= f.energy;
                    if s == 1 && f.mass > 0.0 {
                        aux.m_exhaust_out += f.mass;
                        aux.mt_exhaust_out += f.mass * th.t_u;
                    }
                }
            } else {
                // Constant-pressure reservoirs: inlet reservoir → crankcase, cylinder ↔ exhaust reservoir.
                let ri = GasState { p: self.cfg.intake.p, t: self.cfg.intake.t, r: gas.r(&self.y_intake), gamma: gas.gamma(&self.y_intake, self.cfg.intake.t) };
                if a_in > 0.0 {
                    let mdot = signed_mass_flow(a_in, &ri, &ccg);
                    let (yd, hd) = if mdot > 0.0 { (self.y_intake, self.h_intake) } else { (ycc, cc_vs.h) };
                    for k in 0..3 {
                        aux.m_in[0][k] += mdot * yd[k];
                        d.cc[k] += mdot * yd[k];
                    }
                    aux.h_in[0] += mdot * hd;
                }
                if a_ex > 0.0 {
                    let re = GasState { p: self.cfg.exhaust.p, t: self.cfg.exhaust.t, r: gas.r(&self.y_exhaust), gamma: gas.gamma(&self.y_exhaust, self.cfg.exhaust.t) };
                    let exg = GasState { p: th.p, t: th.t_u, r: ex_vs.r, gamma: ex_vs.gamma };
                    let mdot = signed_mass_flow(a_ex, &re, &exg);
                    let (yd, hd) = if mdot > 0.0 { (self.y_exhaust, self.h_exhaust) } else { (y_ex, ex_vs.h) };
                    for k in 0..3 {
                        aux.m_in[1][k] += mdot * yd[k];
                        d.st.mu[k] += mdot * yd[k];
                    }
                    aux.h_in[1] += mdot * hd;
                    if mdot < 0.0 {
                        aux.m_exhaust_out -= mdot;
                        aux.mt_exhaust_out -= mdot * th.t_u;
                    }
                }
            }
            h_cc = aux.h_in[0];
        } else if let Some(ducts) = &self.ducts {
            // All valves of a side open onto one port pipe end: one face solve with their summed
            // effective area (the face pressure is common, so fluxes cannot be added per valve).
            let y = fractions(&x.st.mu);
            let vs = VolumeState { p: th.p, t: th.t_u, y, r: gas.r(&y), gamma: gas.gamma(&y, th.t_u), h: gas.h(&y, th.t_u) };
            for (s, kind) in [ValveKind::Intake, ValveKind::Exhaust].into_iter().enumerate() {
                let end = ducts.valve_end(cy.index, kind);
                let area: f64 = if cy.mode == ZoneMode::Single && any_open {
                    let cd = if s == 0 { &self.cfg.flow_intake } else { &self.cfg.flow_exhaust };
                    self.cfg
                        .layout
                        .valves
                        .iter()
                        .enumerate()
                        .filter(|(_, v)| v.kind == kind)
                        .map(|(i, v)| {
                            let l = lift(i);
                            if l > 0.0 { v.effective_area(l, cd) } else { 0.0 }
                        })
                        .sum()
                } else {
                    0.0
                };
                let f = if area > 0.0 {
                    let mut h = hints[s];
                    let raw = network::valve_flux_hinted(gas, area, &vs, end, &mut h);
                    aux.hints[s] = h;
                    let lim = network::limit_outflow(raw, end, self.dt);
                    if lim.mass != raw.mass {
                        aux.outflow_limited += 1;
                    }
                    lim
                } else {
                    // The pipe end is frozen over the step: so is the flux of a closed face.
                    match first {
                        Some(a) if a.port_area[s] <= 0.0 => a.port_flux[s],
                        _ => network::closed_end(end),
                    }
                };
                aux.port_flux[s] = f;
                aux.port_gas[s] = vs;
                aux.port_area[s] = area;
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
        } else if cy.mode == ZoneMode::Single {
            let y = fractions(&x.st.mu);
            let cylg = GasState { p: th.p, t: th.t_u, r: gas.r(&y), gamma: gas.gamma(&y, th.t_u) };
            let h_cyl = gas.h(&y, th.t_u);
            for (i, valve) in self.cfg.layout.valves.iter().enumerate() {
                let lift = lift(i);
                if lift <= 0.0 {
                    continue;
                }
                let (s, res, y_res, h_res, cd) = match valve.kind {
                    ValveKind::Intake => (0, &self.cfg.intake, &self.y_intake, self.h_intake, &self.cfg.flow_intake),
                    ValveKind::Exhaust => (1, &self.cfg.exhaust, &self.y_exhaust, self.h_exhaust, &self.cfg.flow_exhaust),
                };
                let area = valve.effective_area(lift, cd);
                let rs = GasState { p: res.p, t: res.t, r: gas.r(y_res), gamma: gas.gamma(y_res, res.t) };
                let mdot = signed_mass_flow(area, &rs, &cylg); // > 0 into the cylinder
                let (yf, hf) = if mdot > 0.0 { (y_res, h_res) } else { (&y, h_cyl) };
                for k in 0..3 {
                    aux.m_in[s][k] += mdot * yf[k];
                    d.st.mu[k] += mdot * yf[k];
                }
                aux.h_in[s] += mdot * hf;
                if s == 1 && mdot < 0.0 {
                    aux.m_exhaust_out -= mdot;
                    aux.mt_exhaust_out -= mdot * th.t_u;
                }
            }
        }

        mark.lap(Slot::CylGasExchange);

        // --- Combustion ---
        let gap = self.deck_gap + motion.distance;
        let mut r_f = 0.0;
        if cy.mode == ZoneMode::Two {
            let mu = total(&x.st.mu);
            let yu = fractions(&x.st.mu);
            let mb = total(&x.st.mb);
            let mut dmb;
            let mut dme = 0.0;
            match self.cfg.combustion {
                CombustionKind::Flame => {
                    let fl = self.flame.as_ref().expect("flame tables exist with plugs");
                    r_f = self.flame_radius(cy.mode, &x.st, &th, x.m_e, gap);
                    let rho_u = x.st.unburned_density(gas, &th);
                    let s_l = laminar_flame_speed(&gas.fuel.flame, gas.phi(&yu), th.t_u, th.p, yu[BURNED], self.cfg.dilution);
                    let u_p = self.turbulence(cy, sp, rho_u, v);
                    let l_t = self.integral_scale(cy, v);
                    let nu = air_viscosity(th.t_u) / rho_u;
                    let lambda = TurbulenceModel::taylor_microscale(l_t, u_p, nu);
                    let turbulent_speed = turbulent_flame_speed(self.cfg.flame_constant, u_p, s_l, l_t, nu) * development_factor(cy.comb.age);
                    let inp = EntrainmentInputs { rho_u, flame_area: fl.area(r_f, gap), turbulent_speed, laminar_speed: s_l, taylor_microscale: lambda };
                    let (a, b) = entrainment_rates(x.m_e, mb, &inp);
                    dme = if x.m_e >= x.st.mass() { 0.0 } else { a };
                    dmb = b;
                }
                CombustionKind::Wiebe => {
                    r_f = self.flame_radius(cy.mode, &x.st, &th, mb, gap);
                    dmb = cy.comb.wiebe.rate(local) * omega * cy.comb.m_charge;
                    dme = dmb;
                }
                CombustionKind::Motoring | CombustionKind::Diesel => dmb = 0.0,
            }
            if cy.comb.knocking {
                dmb += mu / KNOCK_BURN_TIME;
            }
            // Numerical limiter **[S]**: one step never burns more than half of the unburned mass left
            // (explicit integration of the end of combustion with large steps). It acts on a few steps
            // per cycle at 48 kHz (about 0.5 % of the steps on the inline-4 at 4000 rpm) and never at
            // 96 kHz or above; counted in `Numerics::burn_limited`.
            if dmb > 0.5 * mu / self.dt {
                dmb = 0.5 * mu / self.dt;
                aux.burn_limited += 1;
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

        // --- Compression ignition: premixed and mixing-controlled burning (single zone) ---
        if self.cfg.combustion == CombustionKind::Diesel && cy.dsl.ignited {
            let dm = &self.cfg.diesel;
            let mu = &x.st.mu;
            let afr = gas.afr_st;
            // Premixed charge along its Wiebe law from the start of combustion.
            let wiebe = Wiebe { start: Angle::new(cy.dsl.soc), duration: Angle::new(dm.premixed_duration), ..Wiebe::default() };
            let pre_left = (cy.dsl.premixed - x.m_e).max(0.0);
            let mut r_pre = (cy.dsl.premixed * wiebe.rate(local) * omega).max(0.0);
            if pre_left <= 0.0 {
                r_pre = 0.0;
            }
            // Mixing-controlled: fuel outside the premixed pool.
            let u_p = self.turbulence(cy, sp, x.st.mass() / v, v);
            let vortices = if self.cfg.charge_motion.enabled { cy.motion.ordered(&self.shape, v) } else { 0.0 };
            let avail = (mu[FUEL] - pre_left).max(0.0).min(mu[AIR] / afr);
            let r_mix = dm.mixing * (1.5 * u_p * u_p + vortices).sqrt() / v.cbrt() * avail;
            let mut r = r_pre + r_mix;
            // Never more than the burnable fuel, and at most half of it per step (as the SI limiter).
            let burnable = mu[FUEL].min(mu[AIR] / afr).max(0.0);
            if r > 0.5 * burnable / self.dt {
                r = 0.5 * burnable / self.dt;
                aux.burn_limited += 1;
            }
            d.st.mu[AIR] -= r * afr;
            d.st.mu[FUEL] -= r;
            d.st.mu[BURNED] += r * (1.0 + afr);
            d.m_e = r_pre.min(r);
            aux.diesel_burn = r;
        }

        mark.lap(Slot::CylCombustion);

        // --- Wall heat ---
        let phase = if cy.mode == ZoneMode::Single && any_open {
            WoschniPhase::GasExchange
        } else if cy.after_spark {
            WoschniPhase::CombustionExpansion
        } else {
            WoschniPhase::Compression
        };
        let bore = kin.bore.si();
        let swirl = if self.cfg.charge_motion.enabled { 0.5 * bore * cy.motion.swirl_speed(&self.shape, v).abs() } else { 0.0 };
        // Both laws are written for the mean gas temperature; the heat is shared between the two zones below.
        let t_wall = if cy.mode == ZoneMode::Two || phase != WoschniPhase::GasExchange {
            cy.surfaces.iter().map(|s| self.walls.net.temperature(s.1)).sum::<f64>() / cy.surfaces.len().max(1) as f64
        } else {
            0.0
        };
        let zones = if cy.mode == ZoneMode::Two {
            bargende::zone_factor((x.st.burned_volume(gas, &th) / v).clamp(0.0, 1.0), th.t_b, th.t_u, th.t_mean, t_wall)
        } else {
            1.0
        };
        let h = if self.cfg.wall_heat == WallHeatLaw::Woschni || phase == WoschniPhase::GasExchange {
            self.cfg.woschni.h_swirl(bore, th.p, th.t_mean, sp, swirl, phase, kin.displacement(), v, cy.ivc_ref.as_ref()) / zones
        } else if self.cfg.wall_heat == WallHeatLaw::Hohenberg {
            self.cfg.woschni.scale * bargende::hohenberg(v, th.p, th.t_mean, sp) / zones
        } else {
            let k = 1.5 * self.turbulence(cy, sp, x.st.mass() / v, v).powi(2);
            self.cfg.woschni.scale * bargende::h(v, th.p, th.t_mean, t_wall, k, motion.ds * omega) * zones
        };
        let sa = SurfaceAreas { liner: self.areas_at_deck.liner + PI * bore * gap, ..self.areas_at_deck };
        let wet = match (cy.mode, &self.flame) {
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
        for (j, &(surf, node)) in cy.surfaces.iter().enumerate() {
            let (area, f) = match surf {
                Surface::HeadFace => ((sa.head - valve_faces).max(0.0), wet[0]),
                Surface::Valve(i) => (self.walls.valve_face_area(i), wet[0]),
                Surface::Piston => (sa.piston, wet[1]),
                Surface::Liner(s) => (self.walls.liner_segment_exposed_area(s, gap), wet[2]),
            };
            let tw = self.walls.net.temperature(node);
            let hs = h * self.split_mult[surf.group()];
            let (qu, qb) = match cy.mode {
                ZoneMode::Single | ZoneMode::Products => (hs * area * (th.t_u - tw), 0.0),
                ZoneMode::Two => (hs * area * (1.0 - f) * (th.t_u - tw), hs * area * f * (th.t_b - tw)),
            };
            aux.q[j] = qu + qb;
            aux.ha[j] = hs * area;
            aux.q_total += qu + qb;
            q_u += qu;
        }

        mark.lap(Slot::CylWallHeat);

        // --- Direct injection: liquid fuel into the unburned charge ---
        if cy.fuel_rate > 0.0 {
            d.st.mu[FUEL] += cy.fuel_rate;
            aux.fuel_in = cy.fuel_rate;
            aux.fuel_h = cy.fuel_rate * self.fuel.h_liquid;
        }

        // --- Energy, entropy ---
        aux.work = th.p * dvdt;
        if self.cfg.two_stroke.is_some() {
            // Cylinder: transfer and exhaust flows; crankcase: inlet and transfer flows, piston work
            // under the piston (adiabatic crankcase **[S]**).
            d.st.u = -aux.work - aux.q_total + h_tr + aux.h_in[1] + aux.fuel_h;
            d.cc_u = -cc_work + h_cc - h_tr;
        } else {
            d.st.u = -aux.work - aux.q_total + aux.h_in[0] + aux.h_in[1] + aux.fuel_h;
        }
        if cy.mode == ZoneMode::Two {
            let mu = total(&x.st.mu);
            if mu > 0.0 {
                d.st.s_u = -q_u / (mu * th.t_u);
            }
        }

        // --- Torque on the crank ---
        aux.torque_gas = (th.p - aux.p_cc) * kin.piston_area() * (-motion.ds);
        aux.inertia = self.cfg.crank.cylinder_inertia(motion.ds, motion.d2s);
        Ok((d, aux, th))
    }

    /// Fuel delivered over the coming step `dt`: direct-injection rates of the cylinders, and the
    /// lateral sources (pipe, cell, source) of port injectors and carburettor jets in
    /// `self.fuel.sources`. The fuel enters as vapour at the liquid enthalpy (architecture §23.3).
    fn fuel_delivery(&mut self, dt: f64) {
        self.fuel.sources.clear();
        let fs = &self.cfg.fuel_system;
        let h = self.fuel.h_liquid;
        let rho_f = self.gas.fuel.rho_liquid;
        let fuel_only = [0.0, 1.0, 0.0];
        let mut direct_in = 0.0;
        match &fs.kind {
            FuelSystemKind::Premixed => {}
            FuelSystemKind::PortInjection | FuelSystemKind::DirectInjection => {
                let direct = matches!(fs.kind, FuelSystemKind::DirectInjection);
                for (c, cy) in self.cyl.iter_mut().enumerate() {
                    let delays = [cy.pulse.delay, cy.pulse2.delay];
                    let opens = [cy.pulse.advance(dt), cy.pulse2.advance(dt)];
                    let open = opens[0] + opens[1];
                    let dp = if direct { fs.rail_pressure - cy.th.p } else { fs.rail_pressure };
                    for k in 0..2 {
                        if opens[k] > 0.0 {
                            let start = self.time + delays[k];
                            let i = *cy.spray_of[k].get_or_insert_with(|| {
                                let i = cy.spray_count % SPRAYS;
                                cy.spray_count += 1;
                                cy.sprays[i] = SprayPulse { start, dp: dp.max(0.0), ..Default::default() };
                                i
                            });
                            cy.sprays[i].end = start + opens[k];
                            cy.sprays[i].mass += fs.injector.mass_rate(dp) * opens[k];
                        }
                    }
                    let m = fs.injector.mass_rate(dp) * open;
                    self.fuel.delivered += m;
                    if direct {
                        cy.fuel_rate = m / dt;
                        direct_in += m;
                    } else if let Some(&(pipe, cell)) = self.fuel.injector_cell.get(c) {
                        let vap = fs.film.step(&mut self.fuel.film[c], m, dt);
                        if vap > 0.0 {
                            self.fuel.sources.push((pipe, cell, CellSource::inflow(vap / dt, &fuel_only, h)));
                        }
                    }
                }
            }
            FuelSystemKind::Carburettor(list) => {
                let Some(d) = &self.ducts else { return };
                let opening = d.throttle.clamp(0.0, 1.0);
                let plate = d.idle + (1.0 - d.idle) * opening;
                // The accelerator pumps share the throttle linkage.
                let opened = (opening - self.fuel.prev_throttle).max(0.0);
                self.fuel.prev_throttle = opening;
                // An alcohol evaporates on the walls downstream (see `GasModel::fuel_h_delivered`): it crosses the
                // throat as a liquid, without changing the depression that meters it.
                let downstream = self.gas.fuel.boiling_point.is_some();
                for (i, (k, cells)) in list.iter().zip(&self.fuel.carb_cells).enumerate() {
                    let cs = |(pipe, cell): (usize, usize)| d.pipes[pipe].cell_state(cell);
                    let (throat, inlet, idle) = (cs(cells[0]), cs(cells[1]), cs(cells[2]));
                    // Float bowl vented to the inlet stagnation pressure [S].
                    let p_bowl = inlet.p + 0.5 * inlet.rho * inlet.u * inlet.u;
                    let jf = &mut self.fuel.jet_flow[i];
                    jf[0] = jet_flow_step(jf[0], k.jet_cd, orifice_area(k.main_jet), k.jet_length, rho_f, p_bowl - throat.p, k.float_head, dt);
                    jf[1] = jet_flow_step(jf[1], k.jet_cd, k.idle_area(plate), k.jet_length, rho_f, p_bowl - idle.p, k.float_head, dt);
                    let (main, idle_m) = (jf[0] * dt, jf[1] * dt);
                    let pump = rho_f * k.pump_volume * opened;
                    self.fuel.delivered += main + idle_m + pump;
                    self.fuel.carb_delivered[i] += main + idle_m + pump;
                    let v0 = fs.film.step(&mut self.fuel.film[2 * i], main + pump, dt);
                    let v1 = fs.film.step(&mut self.fuel.film[2 * i + 1], idle_m, dt);
                    let main_cell = if downstream { cells[2] } else { cells[0] };
                    for (cell, v) in [(main_cell, v0), (cells[2], v1)] {
                        if v > 0.0 {
                            self.fuel.sources.push((cell.0, cell.1, CellSource::inflow(v / dt, &fuel_only, h)));
                        }
                    }
                }
            }
        }
        // Fuel enters the gas system from outside: counted with the open-end exchanges.
        if let Some(d) = &mut self.ducts {
            for (_, _, src) in &self.fuel.sources {
                d.boundary_mass[FUEL] += src.mass * dt;
                d.boundary_energy += src.energy * dt;
            }
            d.boundary_mass[FUEL] += direct_in;
            d.boundary_energy += direct_in * h;
        }
    }

    /// Fuel delivered by the fuel system since construction (injectors, carburettor jets), kg.
    pub fn fuel_delivered(&self) -> f64 {
        self.fuel.delivered
    }

    /// Fuel that leaves the jets of each carburettor, kg/s.
    pub fn jet_flows(&self) -> Vec<f64> {
        self.fuel.jet_flow.iter().map(|j| j[0] + j[1]).collect()
    }

    /// Fuel delivered by carburettor `k` since construction, kg.
    pub fn carburettor_fuel(&self, k: usize) -> f64 {
        self.fuel.carb_delivered.get(k).copied().unwrap_or(0.0)
    }

    /// Air inducted by cylinder `c` over its last cycle, kg.
    pub fn cylinder_air(&self, c: usize) -> f64 {
        self.cyl[c].last.map_or(0.0, |l| l.air_mass)
    }

    /// Electrical width of the last main injection of cylinder `c`, s.
    pub fn injection_width(&self, c: usize) -> f64 {
        self.cyl[c].pulse_width
    }

    /// Spark advance in use, rad before TDC (the one read for the last cylinder shown with the control unit).
    pub fn spark_advance(&self) -> f64 {
        if self.cfg.ecu.enabled { self.cyl[self.trace_cylinder.min(self.cyl.len() - 1)].map_advance } else { self.cfg.effective_advance(self.omega) }
    }

    /// Liquid fuel held in the wall films, kg.
    pub fn film_mass(&self) -> f64 {
        self.fuel.film.iter().sum()
    }

    /// Mean friction torque (Chen-Flynn FMEP over the total displacement), N·m.
    fn friction_torque(&self) -> f64 {
        ChenFlynn::mean_torque(self.fmep, self.cfg.kin.displacement() * self.phases.len() as f64, self.cfg.revolutions_per_cycle())
    }

    /// Crank acceleration for the summed gas torque `torque_gas` at speed `omega`; `inertia`: terms of the
    /// cylinders at the same angle.
    fn crank_accel(&self, omega: f64, torque_gas: f64, inertia: impl Iterator<Item = [f64; 2]> + Clone) -> f64 {
        match self.load.imposed_speed() {
            Some(_) => 0.0,
            None => {
                // Friction opposes the motion; tanh smooths the sign change at standstill (1 rad/s) [S].
                let net = torque_gas - self.friction_torque() * omega.tanh() + self.starter.torque(omega) - self.load.torque_peek(omega);
                self.cfg.crank.acceleration_from(omega, net, inertia)
            }
        }
    }

    /// Advances the simulation by one internal step.
    pub fn step(&mut self) -> Result<(), SimError> {
        let mut clock = PhaseClock::start();
        self.impacts.clear();
        if let Some(w) = self.load.imposed_speed() {
            self.omega = w;
        }
        if self.intake_timing.law != self.cfg.intake_law {
            self.intake_timing = CamTiming::new(&self.cfg.intake_law);
        }
        let dt = self.dt;
        if let Some(d) = &mut self.ducts {
            d.snapshot(&self.gas);
        }
        if self.cfg.ecu.enabled {
            let i = EcuInputs { ducts: self.ducts.as_ref(), dt, omega: self.omega, ignition: self.ignition, afr_st: self.gas.afr_st, r_air: self.gas.r(&[1.0, 0.0, 0.0]) };
            self.ecu.step(&self.cfg, i);
        } else {
            self.ecu.switched_off();
        }
        let n = self.cyl.len();
        let (theta0, omega0) = (self.theta, self.omega);
        self.fuel_delivery(dt);
        let mut duct_step = self.ducts.as_mut().map(|d| d.begin_step());
        if let Some(st) = &mut duct_step {
            for (pipe, cell, src) in &self.fuel.sources {
                st.add_lateral(*pipe, *cell, src);
            }
            // The step that ends with the thermal step of the engine walls (see `book_engine`).
            if self.thermal_counter + 1 >= self.thermal_every {
                st.advance_walls((self.thermal_counter + 1) as f64 * dt);
            }
        }
        clock.lap(&mut self.profile, Phase::Prepare);

        // The step proper, on the duct worker pool: Heun's method for the cylinders and the crank, the duct
        // links from the state at the start of the step, then the pipes (see `DuctRuntime::plan`).
        let mut cyls = std::mem::take(&mut self.cyl);
        let mut work = std::mem::take(&mut self.work);
        let mut seated_time = std::mem::take(&mut self.seated_time);
        let mut crank = [Alone(CrankStep::default())];
        {
            let (cp, wp, seated, kp) = (SharedMut::new(&mut cyls), SharedMut::new(&mut work), SharedMut::new(&mut seated_time), SharedMut::new(&mut crank));
            let this = &*self;
            let (gas, kin) = (&this.gas, &this.cfg.kin);
            // SAFETY, for all the closures below: cylinder `c` and its entries are used by one item of each
            // stage, and the stages that use them follow each other; `crank` is written by the end of a stage
            // and read by the stages after it.
            let stage1 = |c: usize| unsafe {
                let (cy, w) = (cp.read(c), wp.get(c));
                match this.cyl_deriv(cy, &cy.x, theta0, omega0, &cy.th, None) {
                    Ok((d, a, th)) => {
                        w.x1 = cy.x.axpy(dt, &d);
                        (w.d1, w.a, w.th1, w.inertia) = (d, a, th, a.inertia);
                    }
                    Err(e) => w.err = Some(e),
                }
            };
            let end1 = || unsafe {
                let torque: f64 = (0..n).map(|c| wp.read(c).a.torque_gas).sum();
                let k = &mut kp.get(0).0;
                k.acc1 = time(Slot::Crank, || this.crank_accel(omega0, torque, (0..n).map(|c| wp.read(c).inertia)));
                (k.theta1, k.omega1) = (theta0 + dt * omega0, omega0 + dt * k.acc1);
            };
            let stage2 = |c: usize| unsafe {
                let (cy, w, k) = (cp.get(c), wp.get(c), kp.read(0).0);
                if w.err.is_some() {
                    return;
                }
                match this.cyl_deriv(cy, &w.x1, k.theta1, k.omega1, &w.th1, Some(&w.a)) {
                    Ok((d2, a2, _)) => time(Slot::HeunUpdate, || {
                        let a1 = &w.a;
                        w.couple = ValveCoupling {
                            gas: [[a1.port_gas[0], a2.port_gas[0]], [a1.port_gas[1], a2.port_gas[1]]],
                            area: [[a1.port_area[0], a2.port_area[0]], [a1.port_area[1], a2.port_area[1]]],
                            hints: a2.hints,
                        };
                        (w.torque2, w.inertia) = (a2.torque_gas, a2.inertia);
                        w.a = Aux::avg(a1, &a2);
                        w.flux = w.a.port_flux;
                        cy.x = cy.x.axpy(0.5 * dt, &w.d1).axpy(0.5 * dt, &d2);
                    }),
                    Err(e) => w.err = Some(e),
                }
            };
            let end2 = || unsafe {
                let torque: f64 = (0..n).map(|c| wp.read(c).torque2).sum();
                let k = &mut kp.get(0).0;
                let acc2 = time(Slot::Crank, || this.crank_accel(k.omega1, torque, (0..n).map(|c| wp.read(c).inertia)));
                k.theta = theta0 + 0.5 * dt * (omega0 + k.omega1);
                k.omega = omega0 + 0.5 * dt * (k.acc1 + acc2);
            };
            // End of the step of a cylinder, after its valve pipes: thermodynamic state, own bookkeeping and
            // events (what the cylinders share is booked afterwards, in a fixed order).
            let end_cylinder = |c: usize| unsafe {
                let (cy, w, k) = (cp.get(c), wp.get(c), kp.read(0).0);
                if w.err.is_some() {
                    return;
                }
                let mut end = || -> Result<(), SimError> {
                    time(Slot::CylThermoEnd, || -> Result<(), SimError> {
                        let v = kin.volume(k.theta - cy.phase);
                        cy.th = cy.x.st.thermo(gas, cy.mode, v, &w.th1)?;
                        if let Some(st) = &duct_step {
                            // Valve faces re-solved at the pipe sub-steps: the cylinder receives the
                            // difference with the held fluxes (exact conservation).
                            if this.correct_valve_fluxes(cy, w, &st.valve_flux_mean(c), dt) {
                                cy.th = cy.x.st.thermo(gas, cy.mode, v, &cy.th)?;
                            }
                        }
                        Ok(())
                    })?;
                    cy.hints = w.a.hints;
                    time(Slot::CylEvents, || {
                        time(Slot::ChargeMotion, || this.charge_motion(cy, &w.a, k.theta - cy.phase, k.omega, dt));
                        this.book_cylinder(cy, w, k.theta, dt, seated.get(c));
                        let p_in = match (&this.ducts, &duct_step) {
                            (Some(d), Some(st)) => st.new_end(d.valve_port[c][0]).p,
                            _ => this.cfg.intake.p,
                        };
                        this.cyl_events(cy, theta0, k.theta, k.omega, p_in)
                    })
                };
                if let Err(e) = end() {
                    w.err = Some(e);
                }
            };
            match (&this.ducts, &duct_step) {
                (Some(d), Some(st)) => {
                    let flux = |c: usize| unsafe { wp.read(c).flux };
                    let couple = |c: usize| unsafe { &wp.read(c).couple };
                    d.run_stages(&[
                        Stage { after: 0, item: &stage1, end: &end1 },
                        Stage { after: 0, item: &|j| d.job(st, j, gas, dt), end: &|| d.finish_links(st, dt) },
                        Stage { after: 0b1, item: &stage2, end: &end2 },
                        Stage {
                            after: 0b110,
                            item: &|j| {
                                d.step_ports(st, j, gas, dt, &flux, if this.cfg.valve_substeps { Some(&couple) } else { None });
                                d.port_cylinders(j).iter().for_each(|&c| end_cylinder(c));
                            },
                            end: &|| {},
                        },
                        Stage { after: 0b10, item: &|j| d.step_free(st, j, gas, dt), end: &|| {} },
                    ]);
                }
                _ => {
                    (0..n).for_each(stage1);
                    end1();
                    (0..n).for_each(stage2);
                    end2();
                    (0..n).for_each(end_cylinder);
                }
            }
        }
        (self.cyl, self.seated_time) = (cyls, seated_time);
        clock.lap(&mut self.profile, Phase::Parallel);
        if let (Some(d), Some(st)) = (&mut self.ducts, duct_step) {
            d.finish_step(st, &self.gas, dt);
        }
        if let Some(e) = work.iter_mut().find_map(|w| w.err.take()) {
            self.work = work;
            return Err(e);
        }
        let [Alone(CrankStep { omega1, theta, omega, .. })] = crank;
        (self.theta, self.omega) = (theta, omega);
        self.time += dt;
        if self.load.imposed_speed().is_none() {
            self.load.torque(self.omega, dt); // advance controller state
        }
        // Friction power, Heun average of the two stage speeds (as the crank acceleration).
        let friction = self.friction_torque() * 0.5 * (omega0 * omega0.tanh() + omega1 * omega1.tanh());
        for w in &work {
            self.totals.add(&w.shared.totals);
            self.numerics.burn_limited += u64::from(w.shared.burn_limited);
            self.numerics.outflow_limited += u64::from(w.shared.outflow_limited);
        }
        self.work = work;
        self.book_engine(friction, dt);
        clock.lap(&mut self.profile, Phase::Book);
        let mut result = Ok(());
        for c in 0..n {
            let cy = &mut self.cyl[c];
            for &(i, seated) in &cy.seat_changes {
                self.walls.set_valve_seated(c, i, seated);
            }
            if cy.cycle_closed {
                self.ecu.cycle_done(c, cy.last.is_some_and(|l| l.misfire));
            }
            self.impacts.extend_from_slice(&cy.impacts);
            self.totals.chemical_loss += cy.chemical_loss;
            if let (Some(side), Some(d)) = (cy.escape.take(), &mut self.ducts) {
                let port = d.valve_port[c][side];
                d.ignite_port(port);
            }
        }
        if result.is_ok() && self.record_trace && self.trace_cylinder < n {
            result = self.trace_point();
        }
        if result.is_ok() && self.crossed(theta0, self.theta, self.cycle_boundary) {
            self.finish_cycle();
        }
        clock.lap(&mut self.profile, Phase::Tail);
        self.profile.steps += 1;
        self.numerics.steps += 1;
        result
    }

    /// Wall-clock time spent in each phase of [`Engine::step`] since construction or the last
    /// [`Engine::reset_profile`].
    pub fn profile(&self) -> &StepProfile {
        &self.profile
    }

    /// Numerical safeguard counters (see [`Numerics`]).
    pub fn numerics(&self) -> Numerics {
        let sub = self.ducts.as_ref().map_or(0, |d| d.pipes.iter().map(|p| p.substeps()).sum::<u64>());
        Numerics { cfl_substeps: sub - self.numerics_sub0, ..self.numerics }
    }

    /// Clears the [`Numerics`] counters.
    pub fn reset_numerics(&mut self) {
        self.numerics = Numerics::default();
        self.numerics_sub0 = self.ducts.as_ref().map_or(0, |d| d.pipes.iter().map(|p| p.substeps()).sum::<u64>());
    }

    /// Clears the accumulated [`StepProfile`].
    pub fn reset_profile(&mut self) {
        self.profile = StepProfile::default();
    }

    /// Replaces the held fluxes `w.flux` of the valves by their means `mean` over the pipe sub-steps: the
    /// state of the cylinder and its rates `w.a` receive the difference. Returns whether there is one.
    fn correct_valve_fluxes(&self, cy: &mut Cyl, w: &mut CylWork, mean: &[FaceFlux; 2], dt: f64) -> bool {
        let two = self.cfg.two_stroke.is_some();
        let a = &mut w.a;
        let mut changed = false;
        for side in 0..2 {
            let diff = mean[side].axpy(-1.0, &w.flux[side]);
            if diff.mass == 0.0 && diff.energy == 0.0 {
                continue;
            }
            changed = true;
            for k in 0..3 {
                if two && side == 0 {
                    cy.x.cc[k] -= diff.species[k] * dt;
                } else {
                    cy.x.st.mu[k] -= diff.species[k] * dt;
                }
                a.m_in[side][k] -= diff.species[k];
            }
            if two && side == 0 {
                cy.x.cc_u -= diff.energy * dt;
            } else {
                cy.x.st.u -= diff.energy * dt;
            }
            a.h_in[side] -= diff.energy;
            a.port_flux[side] = mean[side];
            if side == 1 {
                let out_new = mean[1].mass.max(0.0);
                a.mt_exhaust_out += (out_new - a.m_exhaust_out) * cy.th.t_u;
                a.m_exhaust_out = out_new;
            }
            w.flux[side] = mean[side];
        }
        changed
    }

    /// Books the rates `w.a` of a step in the accumulators of cylinder `cy` and in `w`; `theta` is the new
    /// crank angle, `seated` the time its valves spent seated. Touches nothing shared between the cylinders.
    fn book_cylinder(&self, cy: &mut Cyl, w: &mut CylWork, theta: f64, dt: f64, seated: &mut [f64]) {
        let a = &w.a;
        let mut mass_in: Composition = std::array::from_fn(|k| (a.m_in[0][k] + a.m_in[1][k]) * dt);
        mass_in[FUEL] += a.fuel_in * dt;
        w.shared = SharedRates {
            totals: Totals {
                mass_in,
                enthalpy_in: (a.h_in[0] + a.h_in[1] + a.fuel_h) * dt,
                work: a.work * dt,
                wall_heat: a.q_total * dt,
                crankcase_work: a.cc_work * dt,
                friction: 0.0,
                chemical_loss: 0.0,
            },
            burn_limited: a.burn_limited > 0,
            outflow_limited: a.outflow_limited > 0,
        };
        for j in 0..MAX_SURFACES {
            w.wall_heat[j] += a.q[j] * dt;
            w.wall_ha[j] += a.ha[j] * dt;
        }
        w.two_zones |= cy.mode == ZoneMode::Two;
        for k in 0..3 {
            cy.acc.m_in_intake[k] += a.m_in[0][k] * dt;
            cy.acc.m_in_exhaust[k] += a.m_in[1][k] * dt;
        }
        cy.acc.fuel_direct += a.fuel_in * dt;
        cy.dsl.injected += a.fuel_in * dt;
        cy.dsl.burned += a.diesel_burn * dt;
        cy.acc.work += a.work * dt;
        cy.acc.wall_heat += a.q_total * dt;
        if self.cfg.two_stroke.is_some() {
            cy.acc.pumping += a.cc_work * dt;
            cy.p_cc = a.p_cc;
            let sum = |m: &Composition| m.iter().sum::<f64>() * dt;
            cy.passed[0] += sum(&a.m_in[0]);
            cy.passed[1] += a.transfer_in * dt;
            cy.passed[2] -= sum(&a.m_in[1]);
            cy.port_out = w.couple.gas[1][1].y;
            let m = total(&cy.x.cc);
            if m > 0.0 {
                cy.cc_t = self.gas.t_from_u(&fractions(&cy.x.cc), cy.x.cc_u / m, cy.cc_t);
            }
            if cy.scav_active {
                // Backflow into the transfers must return before scavenging counts (Blair 1990 §5.1.5).
                cy.scav_net += a.transfer_in * dt;
                if cy.scav_net > 0.0 && a.transfer_in > 0.0 {
                    cy.scav_sr += a.sr_rate * dt;
                }
            }
        }
        cy.acc.mt_out += a.mt_exhaust_out * dt;
        cy.acc.m_out += a.m_exhaust_out * dt;
        for (time, _) in seated.iter_mut().zip(&cy.valve_seated).filter(|(_, seated)| **seated) {
            *time += dt;
        }
        if cy.th.p > cy.acc.p_max {
            cy.acc.p_max = cy.th.p;
            let mut deg = wrap(theta - cy.phase, self.cycle);
            if deg > 0.5 * self.cycle {
                deg -= self.cycle;
            }
            cy.acc.angle_p_max = deg.to_degrees();
        }
    }

    /// Heat given by the cylinder gas to the walls and not yet deposited on their nodes (this is done at the
    /// thermal steps), J.
    pub fn undeposited_wall_heat(&self) -> f64 {
        self.work.iter().map(|w| w.wall_heat.iter().sum::<f64>()).sum()
    }

    /// Deposits the heat given by the cylinder gas since the last call on the wall nodes. Their temperatures
    /// only change at the thermal steps: calling this just before one loses nothing.
    fn flush_wall_heat(&mut self) {
        for (cy, w) in self.cyl.iter().zip(&mut self.work) {
            let (heat, ha) = (std::mem::take(&mut w.wall_heat), std::mem::take(&mut w.wall_ha));
            for ((&(surface, node), e), ha) in cy.surfaces.iter().zip(heat).zip(ha) {
                self.walls.net.deposit(node, e);
                self.node_energy[node] += e;
                let tw = self.walls.net.temperature(node);
                let g = &mut self.wall_gas[node];
                g.0 += e;
                g.1 += ha;
                g.2 += e + ha * tw;
                self.split_acc[surface.group()] += e;
            }
            self.split_fired |= std::mem::take(&mut w.two_zones);
        }
    }

    fn book_engine(&mut self, friction: f64, dt: f64) {
        self.totals.friction += friction * dt;
        self.walls.deposit_friction_heat(friction * dt);
        self.friction_energy += friction * dt;
        self.thermal_counter += 1;
        if self.thermal_counter >= self.thermal_every {
            let span = self.thermal_counter as f64 * dt;
            self.flush_wall_heat();
            self.port_heat_exchange();
            let air = self.load.air_speed();
            time(Slot::Walls, || self.walls.step(span, self.omega, air));
            self.sync_port_walls();
            self.thermal_counter = 0;
        }
    }

    fn crossed_in(cycle: f64, prev: f64, cur: f64, target: f64) -> bool {
        ((cur - target) / cycle).floor() > ((prev - target) / cycle).floor()
    }

    /// Whether the angle `target` (mod one engine cycle) was crossed between `prev` and `cur`.
    fn crossed(&self, prev: f64, cur: f64, target: f64) -> bool {
        Self::crossed_in(self.cycle, prev, cur, target)
    }

    /// Crank angle relative to firing TDC in degrees, within one engine cycle centred on it.
    fn angle_deg(&self, theta: f64) -> f64 {
        let mut a = wrap(theta, self.cycle);
        if a > 0.5 * self.cycle {
            a -= self.cycle;
        }
        a.to_degrees()
    }

    /// Events of one cylinder after a step (valve seating, slap, IVC, spark, knock, end of
    /// combustion, end of its cycle). Touches only `cy`; the shared effects are left in its output
    /// buffers for `step`, so the cylinders run in parallel. `theta` and `omega` are the new crank angle and
    /// speed, `p_intake` the new pressure at the intake port.
    fn cyl_events(&self, cy: &mut Cyl, theta_prev: f64, theta: f64, omega: f64, p_intake: f64) -> Result<(), SimError> {
        let c_index = cy.index;
        let phase = cy.phase;
        let (t0, t1) = (theta_prev - phase, theta - phase);
        let v = self.cfg.kin.volume(t1);
        cy.impacts.clear();
        cy.seat_changes.clear();
        cy.cycle_closed = false;
        cy.chemical_loss = 0.0;

        // Valve seating (thermal contact, seating impact).
        for i in 0..cy.valve_seated.len() {
            let seated = self.lift_local(i, t1, omega) <= 0.0;
            if seated != cy.valve_seated[i] {
                cy.valve_seated[i] = seated;
                cy.seat_changes.push((i, seated));
                if seated {
                    let v = &self.cfg.layout.valves[i];
                    let law = if v.kind == ValveKind::Intake { &self.cfg.intake_law } else { &self.cfg.exhaust_law };
                    let velocity = law.seating_velocity() * omega.abs();
                    cy.impacts.push(ImpactEvent { kind: ImpactKind::ValveSeat, cylinder: c_index, mass: v.mass.si(), velocity });
                }
            }
        }

        // Piston slap: the side force F_lat = (F_gas + m_alt·s̈)·tan β changes sign; the skirt crosses
        // the clearance c under that force: v = √(2·|F_lat|·c/m_piston) **[SE]** (Ungar & Ross 1965
        // treat slap as such an impact; the clearance-crossing energy estimate is a simplification).
        {
            let kin = &self.cfg.kin;
            let accel = kin.d2s_dtheta2(t1) * omega * omega;
            let p_under = if self.cfg.two_stroke.is_some() { cy.p_cc } else { CRANKCASE_PRESSURE };
            let f_axial = (cy.th.p - p_under) * kin.piston_area() + self.cfg.crank.m_alt * accel;
            let f_lat = f_axial * kin.rod_angle(t1).tan();
            if f_lat * cy.side_force_prev < 0.0 {
                let m_p = PISTON_MASS_SHARE * self.cfg.crank.m_alt;
                let velocity = (2.0 * f_lat.abs() * PISTON_CLEARANCE / m_p).sqrt();
                cy.impacts.push(ImpactEvent { kind: ImpactKind::PistonSlap, cylinder: c_index, mass: m_p, velocity });
            }
            if f_lat != 0.0 {
                cy.side_force_prev = f_lat;
            }
        }

        let open = self.any_valve_open(t1, omega);
        // A valve opens while two zones exist: merge them (the remaining charge leaves unburned). If
        // that charge is still flammable, the flame follows it into the port (architecture §23.4).
        if cy.mode == ZoneMode::Two && open {
            let mu = cy.x.st.mu;
            let burnable = mu[FUEL].min(mu[AIR] / self.gas.afr_st);
            if self.cfg.duct_combustion && burnable > 1e-3 * cy.comb.burnable0 && is_flammable(&self.gas, &fractions(&mu), self.fuel.limits) {
                let intake_open = self.cfg.layout.valves.iter().enumerate().any(|(i, vv)| vv.kind == ValveKind::Intake && self.lift_local(i, t1, omega) > 0.0);
                cy.escape = Some(if intake_open { 0 } else { 1 });
                // Two-stroke: a surviving flame would meet the crankcase at the transfer opening; not
                // represented **[S]**.
                cy.flame_alive = !intake_open && self.cfg.two_stroke.is_none();
            }
            self.end_combustion(cy, v, true)?;
        }
        // Products of a finished flame: a valve opens, or the reactions stop.
        if cy.mode == ZoneMode::Products && (open || cy.th.t_u < FREEZE) {
            self.end_equilibrium(cy, v)?;
        }
        // Intake valve opening with a flame still alive in a flammable charge: intake backfire. The
        // cylinder gas is then the mean of burned and unburned gas: it must also be able to propagate
        // a flame despite its dilution (law of Rhodes & Keck, measured near atmospheric pressure, above
        // zero, i.e. burned fraction below 0.39; extrapolated **[SE]**).
        if cy.flame_alive && self.crossed(t0, t1, self.intake_timing.opening) {
            cy.flame_alive = false;
            let y = fractions(&cy.x.st.mu);
            if is_flammable(&self.gas, &y, self.fuel.limits) && laminar_flame_speed_raw(&self.gas.fuel.flame, self.gas.phi(&y), cy.th.t_u, cy.th.p, y[BURNED], DilutionLaw::RhodesKeck) > 0.0 {
                cy.escape = Some(0);
            }
        }

        // Start of injection: pulse width from the control unit (or the open-loop setting).
        let fs = &self.cfg.fuel_system;
        if matches!(fs.kind, FuelSystemKind::PortInjection | FuelSystemKind::DirectInjection) && self.crossed(t0, t1, fs.start_of_injection) {
            let throttle = self.ducts.as_ref().map(|d| d.throttle).unwrap_or(self.cfg.throttle);
            let cut = fs.fuel_cut && throttle <= 0.0 && omega.abs() > fs.fuel_cut_speed;
            let maps = self.cfg.ecu.enabled && crate::ecu::has_injection(&self.cfg);
            if cut {
                cy.pulse_width = 0.0;
            } else {
                let direct = matches!(fs.kind, FuelSystemKind::DirectInjection);
                // Air of this cylinder's previous cycle (ideal air estimate [S]); first cycle: 80 % of
                // the displacement at intake density [S].
                let air = cy.last.map(|l| l.air_mass).filter(|m| *m > 0.0).unwrap_or_else(|| {
                    0.8 * self.cfg.intake.p / (self.gas.r(&[1.0, 0.0, 0.0]) * self.cfg.intake.t) * self.cfg.kin.displacement()
                });
                let dp = if direct { fs.rail_pressure - cy.th.p } else { fs.rail_pressure };
                let mass = match &fs.quantity {
                    Some(q) => {
                        let pedal = self.ducts.as_ref().map(|d| d.throttle).unwrap_or(self.cfg.throttle);
                        let total = q.quantity(pedal, omega, cy.last.map(|l| l.air_mass).unwrap_or(0.0), self.gas.afr_st);
                        (total - fs.pilot.map(|p| p.1).unwrap_or(0.0)).max(0.0)
                    }
                    None if maps => self.ecu.fuel_mass(c_index, &self.cfg, omega, self.gas.afr_st, self.gas.r(&[1.0, 0.0, 0.0])) * self.cfg.ecu.injector_error,
                    None => air * self.cfg.phi / self.gas.afr_st,
                };
                // After a cycle without fuel (overrun cut), the gas left in the cylinder and drawn back
                // from the exhaust is air: fuel it too, or the charge is too lean to ever fire again.
                let residual_air = cy.last.filter(|l| l.air_mass > 0.0 && l.fuel_mass * self.gas.afr_st < 0.5 * l.air_mass);
                let mass = match residual_air {
                    Some(l) if fs.quantity.is_none() => mass * (l.trapped_fresh / l.air_mass).clamp(1.0, 2.0),
                    _ => mass,
                };
                let width = fs.pulse_width.filter(|_| !maps).unwrap_or_else(|| fs.injector.pulse_width(mass, dp));
                cy.pulse_width = width;
                cy.pulse = Pulse::start(width, fs.injector.dead_time);
                cy.spray_of[0] = None;
                if width > 0.0 {
                    cy.dsl.delay_active = true;
                    cy.dsl.commanded += mass;
                }
            }
        }
        // Pilot injection (direct injection), ahead of the main start.
        if let (FuelSystemKind::DirectInjection, Some((sep, m_pilot))) = (&fs.kind, fs.pilot) {
            if self.crossed(t0, t1, fs.start_of_injection - sep) && m_pilot > 0.0 {
                let width = fs.injector.pulse_width(m_pilot, fs.rail_pressure - cy.th.p);
                cy.pulse2 = Pulse::start(width, fs.injector.dead_time);
                cy.spray_of[1] = None;
                cy.dsl.commanded += m_pilot;
                cy.dsl.delay_active = true;
            }
        }
        // Compression ignition: Hardenberg & Hase delay integral from the start of injection.
        if self.cfg.combustion == CombustionKind::Diesel && cy.dsl.delay_active && !cy.dsl.ignited && cy.dsl.injected > 0.0 {
            let rpm = omega.abs() * 60.0 / TAU;
            let sp = self.cfg.kin.mean_piston_speed(omega.abs());
            cy.dsl.delay += self.dt / crate::combustion::diesel::hardenberg_hase_delay(cy.th.p, cy.th.t_u, sp, rpm, self.cfg.diesel.cetane);
            if cy.dsl.delay >= 1.0 && self.ignition {
                cy.dsl.ignited = true;
                cy.dsl.soc = t1; // same (unwrapped) local frame as the derivative's angle
                cy.dsl.premixed = cy.dsl.injected;
                cy.x.m_e = 0.0;
                cy.after_spark = true;
                cy.comb.u_factor = (self.cfg.cyclic_variability * normal(&mut cy.rng)).exp();
            }
        }

        // Two-stroke scavenge process: from transfer opening to transfer closing; reed petals.
        if let Some(ts) = &self.cfg.two_stroke {
            let tpo = self.ts_angles.0;
            if self.crossed(t0, t1, tpo) {
                cy.scav_active = true;
                cy.scav_sr = 0.0;
                cy.scav_net = 0.0;
                cy.scav_res = fractions(&cy.x.st.mu);
            }
            if self.crossed(t0, t1, 2.0 * PI - tpo) {
                cy.scav_active = false;
            }
            if let Some(reed) = &ts.reed {
                reed.step(&mut cy.reed, p_intake - cy.p_cc, self.dt);
            }
        }
        // Intake valve closing (two-stroke: exhaust port closing): Woschni reference state, density for
        // turbulence, knock integral reset.
        let trapping = match &self.cfg.two_stroke {
            Some(_) => self.ts_angles.1,
            None => self.intake_timing.closing,
        };
        if self.crossed(t0, t1, trapping) {
            let m = cy.x.st.mu;
            cy.acc.trapped_fresh = m[AIR] + m[FUEL];
            let y = fractions(&cy.x.st.mu);
            let gamma = self.gas.gamma(&y, cy.th.t_mean);
            cy.ivc_ref = Some(WoschniReference { p_r: cy.th.p, t_r: cy.th.t_mean, v_r: v, gamma });
            cy.rho_ivc = cy.x.st.mass() / v;
            cy.knock.reset();
            cy.after_spark = false;
            cy.flame_alive = false;
            cy.dsl = Default::default();
            cy.acc.residual = y[BURNED];
        }

        // Spark. With the control unit, its advance is latched 120° before TDC (or when the unit is switched
        // on, at the latest at the previous spark).
        if self.cfg.ecu.enabled && self.crossed(t0, t1, self.cycle - ADVANCE_LATCH) {
            cy.map_advance = self.ecu.advance(&self.cfg, omega).min(0.99 * ADVANCE_LATCH);
        }
        let advance = if self.cfg.ecu.enabled { cy.map_advance } else { self.cfg.effective_advance(omega) };
        if !matches!(self.cfg.combustion, CombustionKind::Motoring | CombustionKind::Diesel)
            && self.ignition
            && omega < self.cfg.rev_limit
            && self.crossed(t0, t1, self.cycle - advance)
            && cy.mode == ZoneMode::Single
            && !open
        {
            let lit = !self.cfg.misfire || is_flammable(&self.gas, &fractions(&cy.x.st.mu), self.fuel.limits);
            // The place of the crossing inside the step; the clock is still at its start.
            let late = wrap(t1 - (self.cycle - advance), self.cycle);
            let part = (1.0 - late / (t1 - t0).abs().max(1e-12)).clamp(0.0, 1.0);
            let last = cy.sparks.iter().map(|s| s.number).max().unwrap_or(0);
            cy.sparks[last as usize % SPARKS] = Spark { number: last + 1, time: self.time + part * self.dt, angle_deg: -advance.to_degrees(), lit };
            if lit {
                self.start_combustion(cy, t1, v)?;
            } else {
                cy.acc.misfire = true;
            }
        }

        if cy.comb.active && self.cfg.combustion == CombustionKind::Flame {
            let rho_u = cy.x.st.unburned_density(&self.gas, &cy.th);
            let u_p = self.turbulence(cy, self.cfg.kin.mean_piston_speed(omega.abs()), rho_u, v);
            cy.comb.age += self.dt / development_time(self.cfg.flame_prandtl, u_p, self.integral_scale(cy, v));
        }

        // Knock integral during the closed part of the cycle.
        if self.cfg.knock {
            let (dt, octane) = (self.dt, self.cfg.octane);
            if cy.comb.active && !cy.comb.knocking {
                let onset = cy.knock.step(dt, cy.th.p, cy.th.t_u, octane, t1);
                if onset || cy.knock.integral >= 1.0 {
                    cy.comb.knocking = true;
                    cy.acc.knock_angle = Some(self.angle_deg(t1));
                }
            } else if !cy.comb.active && cy.ivc_ref.is_some() && !open {
                // Pre-spark chemistry also counts towards the Livengood-Wu integral.
                cy.knock.step(dt, cy.th.p, cy.th.t_u, octane, t1);
            }
        }

        // Burn progress and end of combustion.
        if cy.comb.active {
            let xb = total(&cy.x.st.mb) / cy.comb.m_charge;
            for (i, lim) in [0.1, 0.5, 0.9].iter().enumerate() {
                if cy.acc.burn_angles[i].is_none() && xb >= *lim {
                    cy.acc.burn_angles[i] = Some(self.angle_deg(t1));
                }
            }
            let mu = &cy.x.st.mu;
            let burnable = mu[FUEL].min(mu[AIR] / self.gas.afr_st);
            if burnable <= self.cfg.unburned_fuel.max(1e-4) * cy.comb.burnable0 {
                self.end_combustion(cy, v, open)?;
            }
        }

        // Cylinder cycle boundary at its gas-exchange TDC (360° after its firing TDC); the trace of
        // the step crossing it starts the new cycle trace (see `trace_point`).
        if self.cfg.combustion == CombustionKind::Diesel && cy.dsl.ignited && cy.dsl.injected > 0.0 && t1 - cy.dsl.soc < PI {
            let xb = cy.dsl.burned / cy.dsl.commanded.max(cy.dsl.injected);
            for (i, lim) in [0.1, 0.5, 0.9].iter().enumerate() {
                if cy.acc.burn_angles[i].is_none() && xb >= *lim {
                    cy.acc.burn_angles[i] = Some(self.angle_deg(t1));
                }
            }
        }
        if self.crossed(t0, t1, self.cycle_boundary) {
            if self.cfg.combustion == CombustionKind::Diesel && cy.dsl.injected > 0.0 && !cy.dsl.ignited {
                cy.acc.misfire = true;
            }
            self.finish_cylinder_cycle(cy);
            cy.cycle_closed = true;
        }
        Ok(())
    }

    /// Records the trace point of the traced cylinder (serial, after the parallel events).
    fn trace_point(&mut self) -> Result<(), SimError> {
        let c = self.trace_cylinder;
        let m_in = self.work[c].a.m_in;
        if self.cyl[c].cycle_closed {
            // Room for a cycle as long as the last one.
            let next = Vec::with_capacity(self.trace.len() + self.trace.len() / 16);
            self.last_trace = Arc::new(std::mem::replace(&mut self.trace, next));
        }
        let omega = self.omega;
        let t1 = self.theta - self.cyl[c].phase;
        let v = self.cfg.kin.volume(t1);
        let cy = &self.cyl[c];
        let r = self.flame_radius(cy.mode, &cy.x.st, &cy.th, cy.x.m_e, self.gap(t1));
        let first = |k: ValveKind| self.cfg.layout.valves.iter().position(|vv| vv.kind == k);
        let li = first(ValveKind::Intake).map(|i| self.lift_local(i, t1, omega)).unwrap_or(0.0);
        let le = first(ValveKind::Exhaust).map(|i| self.lift_local(i, t1, omega)).unwrap_or(0.0);
        let [swirl_ratio, tumble_ratio, u_prime] = self.charge_motion_of(c);
        let point = TracePoint {
            angle_deg: self.angle_deg(t1),
            p: cy.th.p,
            v,
            t_u: cy.th.t_u,
            t_b: cy.th.t_b,
            x_b: if cy.comb.m_charge > 0.0 { total(&cy.x.st.mb) / cy.comb.m_charge } else { 0.0 },
            flame_radius: r,
            lift_intake: li,
            lift_exhaust: le,
            mdot_intake: total(&m_in[0]),
            mdot_exhaust: total(&m_in[1]),
            swirl_ratio,
            tumble_ratio,
            u_prime,
        };
        self.trace.push(point);
        Ok(())
    }

    /// Turbulence intensity of the unburned gas of density `rho_u`, m/s, with the cyclic scatter.
    fn turbulence(&self, cy: &Cyl, sp: f64, rho_u: f64, v: f64) -> f64 {
        let u = if self.cfg.charge_motion.enabled {
            cy.motion.u_prime_unburned(rho_u, cy.x.st.mass(), v)
        } else {
            self.cfg.turbulence.u_prime(sp, rho_u, cy.rho_ivc)
        };
        u * cy.comb.u_factor
    }

    /// Integral length scale of the turbulence at volume `v`, m.
    fn integral_scale(&self, cy: &Cyl, v: f64) -> f64 {
        if self.cfg.charge_motion.enabled {
            cy.motion.integral_scale()
        } else {
            integral_scale(v / self.cfg.kin.piston_area(), self.cfg.kin.bore.si())
        }
    }

    /// Advances swirl, tumble and turbulence over the step `dt` that ends at `local`, with its mean flows.
    fn charge_motion(&self, cy: &mut Cyl, a: &Aux, local: f64, omega: f64, dt: f64) {
        let cfg = &self.cfg.charge_motion;
        if !cfg.enabled {
            return;
        }
        let v = self.cfg.kin.volume(local);
        let m = cy.x.st.mass();
        let mdot = [total(&a.m_in[0]), total(&a.m_in[1])];
        let half = 0.5 * self.shape.bore;
        // Jet through the effective area at the cylinder pressure, at most sonic.
        let jet = |flow: f64, area: f64, y: &Composition, t: f64| {
            let r = self.gas.r(y);
            (flow * r * t / (cy.th.p * area.max(1e-9))).min((self.gas.gamma(y, t) * r * t).sqrt())
        };
        let mut inflows = [Inflow::default(); 3];
        if let Some(ts) = &self.cfg.two_stroke {
            // Loop scavenging: the transfer jets turn the charge over like tumble ports **[S]**.
            if a.transfer_in > 0.0 {
                let area = ts.port_area(crate::twostroke::PortKind::Transfer, self.cfg.kin.motion(local).distance, omega);
                let speed = jet(a.transfer_in, area, &fractions(&cy.x.cc), cy.cc_t);
                inflows[0] = Inflow { mass: a.transfer_in * dt, speed, tumble_arm: cfg.tumble * half, swirl_arm: cfg.swirl * half, scale: 0.0 };
            }
        } else {
            for (s, kind) in [ValveKind::Intake, ValveKind::Exhaust].into_iter().enumerate() {
                if mdot[s] <= 0.0 {
                    continue;
                }
                let cd = if s == 0 { &self.cfg.flow_intake } else { &self.cfg.flow_exhaust };
                let (mut area, mut tumble, mut swirl) = (0.0, 0.0, 0.0);
                for (i, valve) in self.cfg.layout.valves.iter().enumerate().filter(|(_, v)| v.kind == kind) {
                    let lift = self.lift_local(i, local, omega);
                    if lift <= 0.0 {
                        continue;
                    }
                    let part = valve.effective_area(lift, cd);
                    area += part;
                    if s == 0 {
                        let grown = (lift / (valve.head_diameter.si() * REFERENCE_LIFT)).min(1.0);
                        // Directed momentum `C ṁ v` along +x, at the offset y of the valve.
                        tumble += part * grown * cfg.tumble * half;
                        swirl += part * grown * (cfg.swirl * half - cfg.tumble * valve.y.si());
                    }
                }
                if area <= 0.0 {
                    continue;
                }
                let (y, t) = match &self.ducts {
                    Some(d) => (d.valve_end(cy.index, kind).y, d.valve_end(cy.index, kind).t),
                    None if s == 0 => (self.y_intake, self.cfg.intake.t),
                    None => (self.y_exhaust, self.cfg.exhaust.t),
                };
                let (mass, speed) = (mdot[s] * dt, jet(mdot[s], area, &y, t));
                inflows[s] = Inflow { mass, speed, tumble_arm: tumble / area, swirl_arm: swirl / area, scale: 0.0 };
            }
        }
        if a.fuel_in > 0.0 {
            let dp = (self.cfg.fuel_system.rail_pressure - cy.th.p).max(0.0);
            inflows[2] = Inflow { mass: a.fuel_in * dt, speed: (2.0 * dp / self.gas.fuel.rho_liquid).sqrt(), scale: crate::cylinder::charge_motion::C_LEN * v.cbrt(), ..Inflow::default() };
        }
        let nu = air_viscosity(cy.th.t_mean) * v / m;
        cy.motion.step(&self.shape, m, v, nu, self.cfg.kin.mean_piston_speed(omega.abs()), &inflows, dt);
    }

    /// Swirl ratio, tumble ratio (angular speeds over the crank speed) and turbulence intensity (m/s) of
    /// cylinder `c`; zero with the algebraic correlation.
    pub fn charge_motion_of(&self, c: usize) -> [f64; 3] {
        let cy = &self.cyl[c];
        if !self.cfg.charge_motion.enabled {
            return [0.0; 3];
        }
        let v = self.cfg.kin.volume(self.theta - cy.phase);
        let w = self.omega.abs().max(1.0);
        [cy.motion.swirl_speed(&self.shape, v) / w, cy.motion.tumble_speed(&self.shape, v) / w, cy.motion.u_prime()]
    }

    /// Motion of the charge of cylinder `c` for display: angular speed of the swirl (rad/s), amplitude of the stream
    /// function of the tumble cell (m²/s), turbulence intensity (m/s) and eddy viscosity (m²/s). With the algebraic
    /// correlation there are no vortices.
    pub(crate) fn charge_flow(&self, c: usize) -> [f64; 4] {
        let cy = &self.cyl[c];
        let v = self.cfg.kin.volume(self.theta - cy.phase);
        if self.cfg.charge_motion.enabled {
            let m = &cy.motion;
            [m.swirl_speed(&self.shape, v), m.cell_amplitude(&self.shape, v), m.u_prime(), m.eddy_viscosity()]
        } else {
            let sp = self.cfg.kin.mean_piston_speed(self.omega.abs());
            let u = self.turbulence(cy, sp, cy.x.st.mass() / v, v);
            // k–ε with l_T = u′³/ε: ν_t = 0.09 · 9/4 · u′ l_T.
            [0.0, 0.0, u, 0.2025 * u * self.integral_scale(cy, v)]
        }
    }

    /// Mean gas speed through the valves of each side of cylinder `c` over the last step, m/s: the mass flow in the
    /// effective area, at most sonic; positive into the cylinder. Zero for a closed side and for a two-stroke.
    pub(crate) fn valve_jets(&self, c: usize) -> [f64; 2] {
        let cy = &self.cyl[c];
        let a = &self.work[c].a;
        let local = self.theta - cy.phase;
        let mut out = [0.0; 2];
        for (s, kind) in [ValveKind::Intake, ValveKind::Exhaust].into_iter().enumerate() {
            let flow = total(&a.m_in[s]);
            let cd = if s == 0 { &self.cfg.flow_intake } else { &self.cfg.flow_exhaust };
            let area: f64 = self.cfg.layout.valves.iter().enumerate().filter(|(_, v)| v.kind == kind).map(|(i, v)| v.effective_area(self.lift_local(i, local, self.omega).max(0.0), cd)).sum();
            if area <= 1e-9 || flow == 0.0 {
                continue;
            }
            let (y, t) = match &self.ducts {
                _ if flow < 0.0 => (fractions(&cy.x.st.mu), cy.th.t_mean),
                Some(d) => (d.valve_end(c, kind).y, d.valve_end(c, kind).t),
                None if s == 0 => (self.y_intake, self.cfg.intake.t),
                None => (self.y_exhaust, self.cfg.exhaust.t),
            };
            let r = self.gas.r(&y);
            let sonic = (self.gas.gamma(&y, t) * r * t).sqrt();
            out[s] = (flow * r * t / (cy.th.p * area)).clamp(-sonic, sonic);
        }
        out
    }

    /// Stoichiometric air-fuel ratio of the fuel.
    pub(crate) fn stoichiometric_air(&self) -> f64 {
        self.gas.afr_st
    }

    /// Last openings of the injector of cylinder `c`, oldest first; unused entries have no mass.
    pub(crate) fn sprays(&self, c: usize) -> [SprayPulse; SPRAYS] {
        let cy = &self.cyl[c];
        std::array::from_fn(|k| cy.sprays[(cy.spray_count + k) % SPRAYS])
    }

    /// Last sparks of cylinder `c`, oldest first; unused entries have the number 0.
    pub(crate) fn sparks(&self, c: usize) -> [Spark; SPARKS] {
        let mut s = self.cyl[c].sparks;
        s.sort_by_key(|s| s.number);
        s
    }

    fn start_combustion(&self, cy: &mut Cyl, local: f64, v: f64) -> Result<(), SimError> {
        let u_factor = (self.cfg.cyclic_variability * normal(&mut cy.rng)).exp();
        let gap = self.gap(local);
        let v_k = self.flame.as_ref().map(|f| f.volume(KERNEL_RADIUS, gap)).unwrap_or(0.0);
        let wiebe = self.cfg.combustion == CombustionKind::Wiebe;
        let gas = &self.gas;
        let th = cy.th;
        let rho_u = cy.x.st.unburned_density(gas, &th);
        let m_k = (rho_u * v_k).max(1e-9 * cy.x.st.mass());
        cy.comb.m_charge = cy.x.st.mass();
        let mu = cy.x.st.mu;
        cy.comb.burnable0 = mu[FUEL].min(mu[AIR] / gas.afr_st);
        cy.comb.active = true;
        cy.comb.u_factor = u_factor;
        cy.comb.age = 0.0;
        cy.comb.knocking = false;
        if wiebe {
            cy.comb.wiebe.start = Angle::new(local);
        }
        let yu = fractions(&cy.x.st.mu);
        cy.x.st.enter_two_zone(gas, &th);
        cy.x.st.transfer_to_burned(gas, m_k);
        cy.x.m_e = m_k;
        // Burned-gas guess: isobaric adiabatic combustion of the kernel.
        let yb = fractions(&cy.x.st.mb);
        let t_b = gas.t_from_h(&yb, gas.h(&yu, th.t_u), 2300.0);
        cy.mode = ZoneMode::Two;
        cy.after_spark = true;
        cy.th = cy.x.st.thermo(gas, ZoneMode::Two, v, &Thermo { t_b, ..th })?;
        Ok(())
    }

    /// Merges the zones at the end of the flame. The products stay at chemical equilibrium until a valve opens
    /// (`open`: it is the case already).
    fn end_combustion(&self, cy: &mut Cyl, v: f64, open: bool) -> Result<(), SimError> {
        let equilibrium = self.gas.has_equilibrium() && !open;
        if self.gas.has_equilibrium() && open {
            let lost = cy.x.st.freeze(&self.gas, ZoneMode::Two, &cy.th);
            cy.chemical_loss += lost;
            cy.acc.chemical_loss += lost;
        }
        cy.x.st.collapse();
        cy.mode = if equilibrium { ZoneMode::Products } else { ZoneMode::Single };
        cy.comb.active = false;
        cy.comb.knocking = false;
        cy.x.m_e = 0.0;
        let guess = Thermo { t_u: cy.th.t_mean, ..cy.th };
        cy.th = cy.x.st.thermo(&self.gas, cy.mode, v, &guess)?;
        Ok(())
    }

    /// Freezes the products: back to the lumps, without the chemical energy of their carbon monoxide and hydrogen.
    fn end_equilibrium(&self, cy: &mut Cyl, v: f64) -> Result<(), SimError> {
        let lost = cy.x.st.freeze(&self.gas, ZoneMode::Products, &cy.th);
        cy.chemical_loss += lost;
        cy.acc.chemical_loss += lost;
        cy.mode = ZoneMode::Single;
        cy.th = cy.x.st.thermo(&self.gas, ZoneMode::Single, v, &cy.th)?;
        Ok(())
    }

    /// Adjusts the per-group Woschni multipliers once per engine cycle so that the mean split of the
    /// gas-side heat over head, piston and liner follows `cfg.surface_split`, at the total heat of plain
    /// Woschni **[SE]**. With `Q_g` the heat of group g over a fired cycle and `m_g` its multiplier, the
    /// unmultiplied heats `R_g = Q_g / m_g` are averaged exponentially over the fired cycles (weight
    /// 0.2 per cycle: the net liner heat changes by ±10 % from one cycle to the next, mostly through the
    /// intake stroke where the liner heats the fresh charge), and the multipliers are
    /// `m_g = target_g Σ R̄ / R̄_g` (within 0.1–10). Only fired cycles count: the published split is
    /// for fired operation.
    fn update_surface_split(&mut self) {
        self.flush_wall_heat();
        const W: f64 = 0.2;
        let acc = std::mem::take(&mut self.split_acc);
        let fired = std::mem::replace(&mut self.split_fired, false);
        if !fired || acc.iter().any(|&q| q.is_nan() || q <= 0.0) {
            return;
        }
        let raw = [acc[0] / self.split_mult[0], acc[1] / self.split_mult[1], acc[2] / self.split_mult[2]];
        let sum: f64 = acc.iter().sum();
        let frac = acc.map(|q| q / sum);
        if self.split_raw[0] == 0.0 {
            self.split_raw = raw;
            self.split_last = frac;
        } else {
            for g in 0..3 {
                self.split_raw[g] += W * (raw[g] - self.split_raw[g]);
                self.split_last[g] += W * (frac[g] - self.split_last[g]);
            }
        }
        let Some(target) = self.cfg.surface_split else { return };
        let total: f64 = self.split_raw.iter().sum();
        for g in 0..3 {
            self.split_mult[g] = (target[g] * total / self.split_raw[g]).clamp(0.1, 10.0);
        }
    }

    /// Split of the gas-side wall heat over head (with valves), piston and liner, exponential mean over
    /// the fired engine cycles (weight 0.2 per cycle; zeros before the first one).
    pub fn surface_split(&self) -> [f64; 3] {
        self.split_last
    }

    /// Per-group multipliers of the Woschni coefficient (head with valves, piston, liner).
    pub fn surface_split_multipliers(&self) -> [f64; 3] {
        self.split_mult
    }

    /// Moves the gas heat collected by the head-port pipes to the engine structure: the valve backs
    /// of that side get `valve_back_share`, the port wall node the rest **[S]**.
    fn port_heat_exchange(&mut self) {
        let Some(d) = &mut self.ducts else { return };
        for (c, cy) in self.cyl.iter().enumerate() {
            let cw = &self.walls.cylinders[c];
            for (s, kind) in [ValveKind::Intake, ValveKind::Exhaust].into_iter().enumerate() {
                let q: f64 = cy.head_ports[s].iter().map(|&i| d.pipes[i].take_wall_heat()).sum();
                if q == 0.0 {
                    continue;
                }
                self.port_heat += q;
                let valves: Vec<usize> = (0..self.cfg.layout.valves.len()).filter(|&i| self.cfg.layout.valves[i].kind == kind).collect();
                let q_v = q * self.valve_back_share[s] / valves.len().max(1) as f64;
                for &i in &valves {
                    let n = cw.valves[i];
                    self.walls.net.deposit(n, q_v);
                    self.node_energy[n] += q_v;
                }
                let port = if s == 0 { cw.intake_port } else { cw.exhaust_port };
                let q_p = q - q_v * valves.len() as f64;
                self.walls.net.deposit(port, q_p);
                self.node_energy[port] += q_p;
            }
        }
    }

    /// Head-port pipe walls follow the engine's port wall nodes.
    fn sync_port_walls(&mut self) {
        let Some(d) = &mut self.ducts else { return };
        for (c, cy) in self.cyl.iter().enumerate() {
            let cw = &self.walls.cylinders[c];
            for (s, node) in [cw.intake_port, cw.exhaust_port].into_iter().enumerate() {
                let t = self.walls.net.temperature(node);
                for &i in &cy.head_ports[s] {
                    d.pipes[i].set_wall_temperature(t);
                }
            }
        }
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

    /// Closes the cycle of a cylinder at its gas-exchange TDC.
    fn finish_cylinder_cycle(&self, cy: &mut Cyl) {
        let vd = self.cfg.kin.displacement();
        let acc = std::mem::take(&mut cy.acc);
        cy.acc.u_start = cy.x.st.u;
        if acc.partial {
            return; // partial first cycle
        }
        cy.last = Some(CylinderCycle {
            imep: acc.work / vd,
            work: acc.work,
            p_max: acc.p_max,
            angle_p_max: acc.angle_p_max,
            burn_angles: acc.burn_angles,
            knock_angle: acc.knock_angle,
            fuel_mass: acc.m_in_intake[FUEL] + acc.fuel_direct,
            air_mass: acc.m_in_intake[AIR],
            residual_fraction: acc.residual,
            exhaust_temperature: if acc.m_out > 0.0 { acc.mt_out / acc.m_out } else { 0.0 },
            exhaust_mass: acc.m_out,
            wall_heat: acc.wall_heat,
            energy_change: cy.x.st.u - acc.u_start,
            misfire: acc.misfire,
            trapped_fresh: acc.trapped_fresh,
            pumping_work: acc.pumping,
            chemical_loss: acc.chemical_loss,
        });
    }

    /// Closes the engine cycle at the gas-exchange TDC of cylinder 1.
    fn finish_cycle(&mut self) {
        self.update_surface_split();
        let duration = self.time - self.cycle_start;
        self.cycle_start = self.time;
        let partial = std::mem::replace(&mut self.cycle_partial, false);
        let cyls: Vec<CylinderCycle> = self.cyl.iter().filter_map(|c| c.last).collect();
        if cyls.len() == self.cyl.len() {
            self.p_max_prev = cyls.iter().map(|c| c.p_max).fold(1e5, f64::max);
        }
        if partial || duration <= 0.0 || cyls.len() < self.cyl.len() {
            return;
        }
        let duct_fuel_burned = match &self.ducts {
            Some(d) => {
                let b = d.burned_fuel();
                let prev = std::mem::replace(&mut self.fuel.duct_burned_prev, b);
                [b[0] - prev[0], b[1] - prev[1]]
            }
            None => [0.0; 2],
        };
        let n = cyls.len() as f64;
        let kin = &self.cfg.kin;
        let vd = kin.displacement() * n;
        let omega_mean = self.cycle / duration;
        self.fmep = self.cfg.friction.fmep(self.p_max_prev, kin.mean_piston_speed(omega_mean));
        let work: f64 = cyls.iter().map(|c| c.work).sum();
        let imep = work / vd;
        // Two-stroke: the crankcase pumping loss is taken from the indicated work (Blair 1990 §5.1.6:
        // BMEP = IMEP − PMEP − FMEP).
        let pmep = cyls.iter().map(|c| c.pumping_work).sum::<f64>() / vd;
        let bmep = imep - pmep - self.fmep;
        let torque = bmep * vd / self.cycle;
        let power = torque * omega_mean;
        let fuel: f64 = cyls.iter().map(|c| c.fuel_mass).sum();
        let air: f64 = cyls.iter().map(|c| c.air_mass).sum();
        let rho_air = self.cfg.intake.p / (self.gas.r(&self.y_intake) * self.cfg.intake.t) * self.y_intake[AIR];
        let brake_work = bmep * vd;
        let e_fuel = fuel * self.gas.fuel.lhv;
        let wall_heat: f64 = cyls.iter().map(|c| c.wall_heat).sum();
        let du: f64 = cyls.iter().map(|c| c.energy_change).sum();
        let friction = self.fmep * vd;
        let split = if e_fuel > 0.0 {
            let brake = brake_work / e_fuel;
            let fric = friction / e_fuel;
            let wall = wall_heat / e_fuel;
            [brake, fric, wall, 1.0 - brake - fric - wall - du / e_fuel]
        } else {
            [0.0; 4]
        };
        let (m_out, mt_out) = cyls.iter().fold((0.0, 0.0), |(m, mt), c| (m + c.exhaust_mass, mt + c.exhaust_mass * c.exhaust_temperature));
        let peak = cyls.iter().fold(&cyls[0], |a, b| if b.p_max > a.p_max { b } else { a });
        let knock_angle = cyls.iter().filter_map(|c| c.knock_angle).reduce(f64::min);
        let w = &self.walls;
        let cw = &w.cylinders[0];
        let exhaust_valve_t = cw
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
            pmep,
            bmep,
            torque,
            power,
            volumetric_efficiency: air / (rho_air * vd),
            bsfc: if brake_work > 0.0 { fuel / brake_work * 3.6e9 } else { f64::INFINITY },
            brake_efficiency: if e_fuel > 0.0 { brake_work / e_fuel } else { 0.0 },
            p_max: peak.p_max,
            angle_p_max: peak.angle_p_max,
            burn_angles: cyls[0].burn_angles,
            knock_angle,
            fuel_mass: fuel,
            air_mass: air,
            residual_fraction: cyls.iter().map(|c| c.residual_fraction).sum::<f64>() / n,
            exhaust_temperature: if m_out > 0.0 { mt_out / m_out } else { 0.0 },
            energy_split: split,
            wall_temperatures: [
                w.net.temperature(cw.head_face),
                exhaust_valve_t,
                w.net.temperature(cw.piston),
                w.net.temperature(cw.liner[0]),
                w.coolant_temperature().unwrap_or(f64::NAN),
                w.oil_temperature(),
            ],
            misfires: cyls.iter().filter(|c| c.misfire).count(),
            trapping_efficiency: {
                let delivered = air + fuel;
                if delivered > 0.0 { cyls.iter().map(|c| c.trapped_fresh).sum::<f64>() / delivered } else { 0.0 }
            },
            duct_fuel_burned,
            chemical_loss: if e_fuel > 0.0 { cyls.iter().map(|c| c.chemical_loss).sum::<f64>() / e_fuel } else { 0.0 },
            cylinders: cyls,
        });
        self.cycles += 1;
    }

    /// Runs `n` complete cycles and returns the last result.
    pub fn run_cycles(&mut self, n: usize) -> Result<Option<CycleResult>, SimError> {
        let target = self.cycles + n;
        let max_steps = ((n as f64 + 3.0) * self.cycle / self.omega.abs().max(10.0) / self.dt) as usize + 10;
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
            self.flush_wall_heat();
            self.node_energy.iter_mut().for_each(|e| *e = 0.0);
            self.wall_gas.iter_mut().for_each(|w| *w = (0.0, 0.0, 0.0));
            self.seated_time.iter_mut().for_each(|v| v.iter_mut().for_each(|t| *t = 0.0));
            self.friction_energy = 0.0;
            let t_start = self.time;
            self.run_cycles(2)?;
            self.flush_wall_heat();
            let span = self.time - t_start;
            // Heat from the cylinder gas follows the wall temperature: `G (T_eff − T_w)` with the
            // cycle-mean conductance `G = <h A>` and the h-weighted effective gas temperature
            // `T_eff = <h A T_gas> / <h A>` (Heywood 1988 §12.4, cycle-averaged heat transfer). The other
            // deposits (port gas heat, friction) are held at their mean power.
            let mut held: Vec<(NodeId, f64)> = Vec::new();
            let mut live: Vec<(NodeId, f64, f64)> = Vec::new();
            for (n, (&e_all, &(e_cyl, ha, hat))) in self.node_energy.iter().zip(&self.wall_gas).enumerate() {
                let other = e_all - e_cyl;
                if other != 0.0 {
                    held.push((n, other / span));
                }
                if ha > 0.0 {
                    live.push((n, ha / span, hat / ha));
                }
            }
            let p_fric = self.friction_energy / span;
            let air = self.load.air_speed();
            let omega = self.omega;
            // Seat contact averaged over the cycle (fraction of the time each valve is seated).
            for c in 0..self.cyl.len() {
                for i in 0..self.seated_time[c].len() {
                    self.walls.set_valve_seat_fraction(c, i, self.seated_time[c][i] / span);
                }
            }
            // Thermal-only integration over 2 h of simulated time. The network step is implicit; the
            // gas-side term is explicit, so the step keeps `G dt / C` at most 0.2 on every node (at most
            // 1 s, at least 1 ms).
            let dt_max = live.iter().map(|&(n, g, _)| 0.2 * self.walls.net.effective_capacity(n) / g).fold(1.0, f64::min);
            let dt_th = dt_max.max(1e-3);
            let n_steps = (7200.0 / dt_th).ceil() as usize;
            for _ in 0..n_steps {
                for &(n, p) in &held {
                    self.walls.net.deposit(n, p * dt_th);
                }
                for &(n, g, t_eff) in &live {
                    let tw = self.walls.net.temperature(n);
                    self.walls.net.deposit(n, g * (t_eff - tw) * dt_th);
                }
                self.walls.deposit_friction_heat(p_fric * dt_th);
                self.walls.step(dt_th, omega, air);
            }
            for c in 0..self.cyl.len() {
                for i in 0..self.cyl[c].valve_seated.len() {
                    let seated = self.cyl[c].valve_seated[i];
                    self.walls.set_valve_seated(c, i, seated);
                }
            }
            // The walls jumped to a new state: restart the surface-split averages from the next cycle
            // (the multipliers are kept).
            self.split_raw = [0.0; 3];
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

/// Standard normal deviate (Box–Muller on a SplitMix64 sequence: deterministic for a given seed).
fn normal(rng: &mut u64) -> f64 {
    let mut next = || {
        *rng = rng.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = *rng;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^= z >> 31;
        ((z >> 11) as f64 + 0.5) / (1u64 << 53) as f64
    };
    let (u1, u2) = (next(), next());
    (-2.0 * u1.ln()).sqrt() * (TAU * u2).cos()
}
