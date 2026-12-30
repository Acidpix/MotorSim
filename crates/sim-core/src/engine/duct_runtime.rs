//! Runtime of the duct system: pipes, 0D volumes and boundary links stepped together
//! (architecture §3.2, §3.3).
//!
//! Order within one internal step (the cylinders are integrated by the engine):
//! 1. [`DuctRuntime::snapshot`] freezes the end state of every pipe and the state of every volume;
//! 2. [`DuctRuntime::job`] computes every boundary flux but those of the valves from these frozen states;
//!    meanwhile the engine integrates the cylinders, with valve fluxes computed against the frozen port end
//!    states;
//! 3. [`DuctRuntime::step_free`] advances the pipes without valves and the volumes, and
//!    [`DuctRuntime::step_ports`] the pipes of a cylinder's valves with the Heun-averaged valve fluxes;
//! 4. [`DuctRuntime::finish_step`] books the exchanges with the outside.
//!
//! Each flux is applied with opposite signs on both sides. The items of 2 and 3 are independent and run on
//! the worker pool with the work of the cylinders (`Engine::step`).
//!
//! Every flux is computed once and applied to both sides, so mass, energy and species are conserved
//! to round-off; only open ends (atmosphere) and walls exchange with the outside.

use super::ducts::{Discharge, DuctFriction, DuctHeat, DuctLink, DuctSystem, PerforateTarget, PortRef, Sense};
use crate::flow::face::{End, EndState, FaceFlux, VolumeState};
use crate::flow::valve::ValveKind;
use crate::network::batch::{self, Warm, LANES};
use crate::network::valve::FaceHint;
use crate::network::{self, Characteristic, OpenEnd, Throttle, Volume0D};
use crate::parallel::{balance, run_stages_serial, Schedule, SharedMut, Stage, StepPool};
use crate::pipe::{Boundary, CellSource, ExternalConvection, FrictionModel, Pipe, PipeGroup, PipeSpec, MAX_GROUP, PipeWallSpec, WallHeatModel};
use crate::combustion::duct_flame::{PipeFlame, VolumeFlame};
use crate::prof::{time, Mark, Slot};
use crate::thermo::mixture::{Composition, GasModel};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;

/// Side of the engine a pipe belongs to (found from the graph).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DuctSide {
    /// Connected to the intake valves.
    Intake,
    /// Connected to the exhaust valves.
    Exhaust,
}

/// An open pipe end radiating sound.
#[derive(Debug, Clone, PartialEq)]
pub struct Mouth {
    /// Pipe name.
    pub pipe: String,
    /// Sound track.
    pub track: String,
    /// Position relative to the crankshaft centre, m.
    pub position: [f64; 3],
    /// Pipe end.
    pub port: PortRef,
}

/// Equivalent orifice area of an in-line restriction with pressure recovery downstream.
///
/// The orifice law of `network::orifice_between` drives the flow from the upstream stagnation
/// pressure to the downstream *static* pressure, so used with the bare vena-contracta area `a_c` it
/// loses the whole jet dynamic head. In a duct of area `a_p` the jet re-expands and recovers part of
/// it: the stagnation loss is the Borda–Carnot loss `K·½ρu_p²` with `K = (a_p/a_c − 1)²` (Idelchik,
/// Handbook of Hydraulic Resistance, §4; White, Fluid Mechanics §6.9). An orifice of area
/// `a_p/√(1+K)` between stagnation and static pressure gives exactly that loss. Tends to `a_c` for
/// small openings and to `a_p` (no loss) when the restriction fills the duct **[S]**.
fn recovered_area(a_c: f64, a_p: f64) -> f64 {
    if a_c <= 0.0 {
        return 0.0;
    }
    let k = (a_p / a_c.min(a_p) - 1.0).powi(2);
    a_p / (1.0 + k).sqrt()
}

fn idx(end: End) -> usize {
    match end {
        End::Left => 0,
        End::Right => 1,
    }
}

/// Live duct system.
#[derive(Clone)]
pub struct DuctRuntime {
    /// Description, shared by the copies of the runtime (a checkpoint at every engine cycle).
    pub sys: Arc<DuctSystem>,
    /// Pipes, in the order of `sys.pipes`.
    pub pipes: Vec<Pipe>,
    /// Volumes, in the order of `sys.volumes`.
    pub volumes: Vec<Volume0D>,
    /// Side of each pipe.
    pub side: Vec<DuctSide>,
    /// Pipe end receiving the intake / exhaust valves of each cylinder.
    pub valve_port: Vec<[PortRef; 2]>,
    /// Mean flux into each valve port pipe over the last step (per cylinder, intake / exhaust): the
    /// held valve flux, or the time average of the faces re-solved at each CFL sub-step (see
    /// [`ValveCoupling`]).
    pub valve_flux_mean: Vec<[FaceFlux; 2]>,
    /// Cylinder and side (0 intake, 1 exhaust) of the valves at each end of each pipe.
    valve_end_of: Vec<[Option<(usize, usize)>; 2]>,
    /// Open ends (sound sources), in link order.
    pub mouths: Vec<Mouth>,
    /// Mass flow out of the ducts at each mouth during the last step, kg/s.
    pub mouth_flow: Vec<f64>,
    /// Throttle opening, 0..1.
    pub throttle: f64,
    /// Opening left by the idle stop when the throttle is released, 0..1.
    pub idle: f64,
    /// The throttle plates stay wide open: the pedal of a diesel sets the injected quantity only.
    pub plate_open: bool,
    /// Cumulative lump masses that entered through the open ends and the fuel system, kg.
    pub boundary_mass: Composition,
    /// Cumulative energy that entered through the open ends and the fuel system, J.
    pub boundary_energy: f64,
    /// Way the gas has gone since the start at every cell of every pipe, m: `∫u dt`. Only shown, never read by the
    /// simulation.
    pub ways: Vec<Vec<f64>>,
    /// Combustion state of each pipe (intake backfire, exhaust afterfire, architecture §23.4).
    pub flames: Vec<PipeFlame>,
    /// Combustion state of each volume.
    pub volume_flames: Vec<VolumeFlame>,
    /// Flammable equivalence-ratio range; `None` disables combustion in the ducts.
    pub flame_limits: Option<(f64, f64)>,
    /// Link using each pipe end (left, right).
    port_link: Vec<[usize; 2]>,
    /// Turbochargers, in the order of `sys.turbos`.
    pub turbos: Vec<TurboState>,
    /// Their compressor characteristics.
    compressors: Vec<Characteristic>,
    /// Energy lost by the turbocharger shafts (bearing friction, with the integration residual that
    /// closes the shaft energy balance exactly), J.
    pub turbo_loss: f64,
    /// Opening fraction of each pressure-actuated valve link (0 for other links).
    pub valve_opening: Vec<f64>,
    /// Open ends (in the order of `mouths`) and pressure-actuated valves among the links.
    open_links: Vec<usize>,
    valve_links: Vec<usize>,
    p_amb: f64,
    ends: Vec<[EndState; 2]>,
    flux: Vec<[FaceFlux; 2]>,
    vol_state: Vec<VolumeState>,
    vol_net: Vec<FaceFlux>,
    /// Buffers of the states at the end of the step (exchanged with `ends` and `vol_state`).
    next_ends: Vec<[EndState; 2]>,
    next_vol_state: Vec<VolumeState>,
    open: Vec<Option<OpenEnd>>,
    throttles: Vec<Option<Throttle>>,
    link_out: Vec<LinkOut>,
    /// Cells of the volume-coupled perforated sections: (section, cell), and their results of the
    /// current step (lateral source of the cell, flux into the volume).
    perf_cells: Vec<(usize, usize)>,
    /// Number of cells of each perforated section (0 for pipe-to-pipe sections).
    perf_count: Vec<usize>,
    perf_out: Vec<(CellSource, FaceFlux)>,
    ends_fresh: bool,
    /// Pipes stepped together, one parallel item per group: first those without valves
    /// ([`DuctRuntime::step_free`]), the slow ones last, then those of the valves
    /// ([`DuctRuntime::step_ports`]).
    groups: Vec<PipeGroup>,
    /// Number of groups of the first kind, and of the slow ones among them.
    n_free_groups: usize,
    n_slow_groups: usize,
    /// Slow pipes, advanced every second step by twice its length (see [`DuctRuntime::set_multirate`]).
    slow: Vec<bool>,
    /// The slow pipes are one step behind the rest: length of that step, s. Their boundary fluxes over it are
    /// still in `flux`, their lateral sources in the pipes.
    behind: Option<f64>,
    /// Boundary fluxes of the slow pipes over the first of their two steps.
    first_flux: Vec<[FaceFlux; 2]>,
    /// Wall step the slow pipes have still to make, s.
    late_walls: f64,
    /// Whether each side of each cylinder opens into a pipe (`valve_port`).
    has_valve_link: Vec<[bool; 2]>,
    /// Cylinders whose valves open into each group of the second kind.
    port_cylinders: Vec<Vec<usize>>,
    /// Shares the items of a step out between the participants (see [`DuctRuntime::plan`]): a step that leaves
    /// the slow pipes behind, and one that advances them.
    schedule: Arc<[Schedule; 2]>,
    /// Jobs of [`DuctRuntime::job`]: links solved alone or four at a time. The last `n_slow_jobs` only join slow
    /// pipes: solved every second step.
    link_jobs: Arc<[LinkJob]>,
    n_slow_jobs: usize,
    /// Warm starts of the batched jobs (by job index).
    warm: Vec<Warm>,
    pool: PoolSlot,
}

/// Independent job of the links. Batches shorter than [`LANES`] repeat their last
/// entry (solved several times, written with the same values).
#[derive(Debug, Clone)]
enum LinkJob {
    /// One link, scalar model.
    Single(usize),
    /// Junctions of two pipes: the two ports of each.
    Junctions([[PortRef; 2]; LANES]),
    /// Pipe ends opening into volumes: link, volume, port, loss coefficient, and inflow area of each.
    Volumes { link: [usize; LANES], volume: [usize; LANES], port: [PortRef; LANES], loss: [f64; LANES], a_eff: [f64; LANES] },
    /// Cells of the perforated section `section`, entries `at` of `perf_cells`.
    Perforated { section: usize, at: [usize; LANES] },
}

/// Splits `v` into batches of [`LANES`], the last one filled with its last entry.
fn batches<T: Copy>(v: &[T]) -> impl Iterator<Item = [T; LANES]> + '_ {
    v.chunks(LANES).map(|c| std::array::from_fn(|i| c[i.min(c.len() - 1)]))
}

/// Worker pool of the duct and cylinder work: the participant count, and the pool itself, started on
/// first use. A clone (checkpoint, copy handed to the real-time runtime, offline render) keeps the
/// count and starts its own pool when it first steps: a checkpoint that is never restored costs no
/// thread. (Clones used to restart serial, so the copy running in the application was serial.)
#[derive(Default)]
struct PoolSlot {
    threads: usize,
    pool: std::sync::OnceLock<StepPool>,
}

impl PoolSlot {
    fn new(threads: usize) -> Self {
        PoolSlot { threads, pool: std::sync::OnceLock::new() }
    }

    /// The pool, started if needed; `None` when serial.
    fn get(&self) -> Option<&StepPool> {
        (self.threads > 1).then(|| self.pool.get_or_init(|| StepPool::new(self.threads - 1)))
    }
}

/// Work buffers and gas state of the ducts during one step, out of the runtime between
/// [`DuctRuntime::begin_step`] and [`DuctRuntime::finish_step`]. The items of the step reach them through
/// shared pointers, each its own entries.
pub struct DuctStep {
    pipes: Vec<Pipe>,
    volumes: Vec<Volume0D>,
    flux: Vec<[FaceFlux; 2]>,
    link_out: Vec<LinkOut>,
    perf_out: Vec<(CellSource, FaceFlux)>,
    warm: Vec<Warm>,
    flames: Vec<PipeFlame>,
    volume_flames: Vec<VolumeFlame>,
    vol_net: Vec<FaceFlux>,
    /// States at the end of the step.
    ends: Vec<[EndState; 2]>,
    vol_state: Vec<VolumeState>,
    groups: Vec<PipeGroup>,
    valve_flux_mean: Vec<[FaceFlux; 2]>,
    /// Time over which each item also advances the walls of its pipes, s, and the same for the slow pipes.
    wall_step: Option<f64>,
    slow_wall_step: Option<f64>,
    /// Slow pipes (empty: none).
    slow: Vec<bool>,
    /// A flame front left a pipe during the step.
    fronts: AtomicBool,
    at: StepPtr,
}

/// Pointers to the buffers of a [`DuctStep`] (stable: the vectors are neither resized nor dropped before
/// [`DuctRuntime::finish_step`]).
struct StepPtr {
    pipes: SharedMut<Pipe>,
    volumes: SharedMut<Volume0D>,
    flux: SharedMut<[FaceFlux; 2]>,
    link_out: SharedMut<LinkOut>,
    perf_out: SharedMut<(CellSource, FaceFlux)>,
    warm: SharedMut<Warm>,
    flames: SharedMut<PipeFlame>,
    volume_flames: SharedMut<VolumeFlame>,
    vol_net: SharedMut<FaceFlux>,
    ends: SharedMut<[EndState; 2]>,
    vol_state: SharedMut<VolumeState>,
    groups: SharedMut<PipeGroup>,
    valve_flux_mean: SharedMut<[FaceFlux; 2]>,
}

impl DuctStep {
    /// Adds a lateral source to cell `cell` of pipe `pipe` for this step (fuel delivery), before any item of
    /// the step runs.
    pub fn add_lateral(&mut self, pipe: usize, cell: usize, src: &CellSource) {
        // SAFETY: exclusive access.
        unsafe { self.at.pipes.get(pipe) }.add_lateral(cell, &src.scaled(lateral_weight(&self.slow, pipe)));
    }

    /// Has the pipe walls (except head ports, owned by the engine) advanced by `dt` too, after the gas.
    pub fn advance_walls(&mut self, dt: f64) {
        self.wall_step = Some(dt);
        self.slow_wall_step = Some(self.slow_wall_step.unwrap_or(0.0) + dt);
    }

    /// Mean flux of the valve faces of cylinder `cyl` (intake, exhaust) over the step, into the pipes.
    ///
    /// # Safety
    /// After [`DuctRuntime::step_ports`] for this cylinder, on the same participant or after its stage.
    pub unsafe fn valve_flux_mean(&self, cyl: usize) -> [FaceFlux; 2] {
        // SAFETY: guaranteed by the caller.
        *unsafe { self.at.valve_flux_mean.read(cyl) }
    }

    /// State at the end of the step of the pipe end `port`.
    ///
    /// # Safety
    /// After the step of this pipe, on the same participant or after its stage.
    pub unsafe fn new_end(&self, port: PortRef) -> EndState {
        // SAFETY: guaranteed by the caller.
        unsafe { self.at.ends.read(port.pipe)[idx(port.end)] }
    }
}

/// Per-link results of phase A that are summed serially afterwards.
#[derive(Debug, Clone, Copy)]
struct LinkOut {
    /// Warm start of the face solve of a volume link.
    hint: FaceHint,
    /// Flux into the volume of a volume link.
    volume: FaceFlux,
    /// Flux into the pipe through an open end.
    boundary: FaceFlux,
    /// Solver state carried to the next step (air filter: mass flow, warm start; compressor: mass
    /// flow).
    state: f64,
    /// Power given to the gas by a turbomachine (compressor > 0, turbine < 0), W.
    power: f64,
    /// Torque on the turbocharger shaft (turbine > 0, compressor < 0), N·m.
    torque: f64,
    /// Compressor pressure ratio of the characteristic.
    ratio: f64,
}

impl Default for LinkOut {
    fn default() -> Self {
        LinkOut { hint: FaceHint::default(), volume: FaceFlux::zero(), boundary: FaceFlux::zero(), state: 0.0, power: 0.0, torque: 0.0, ratio: 1.0 }
    }
}

/// Live state of a turbocharger.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct TurboState {
    /// Shaft speed, rad/s.
    pub omega: f64,
    /// Compressor mass flow, kg/s.
    pub mdot_compressor: f64,
    /// Compressor pressure ratio of the characteristic at the last step.
    pub pressure_ratio: f64,
    /// Compressor and turbine powers of the last step (to / from the gas), W.
    pub power: [f64; 2],
}

impl Clone for PoolSlot {
    fn clone(&self) -> Self {
        PoolSlot::new(self.threads)
    }
}

impl DuctRuntime {
    /// Changes the gas outside the open end `link` of the graph.
    pub fn set_outside_gas(&mut self, link: usize, y: Composition) {
        if let Some(Some(open)) = self.open.get_mut(link) {
            open.y_amb = y;
        }
    }

    /// Builds the ducts at rest at ambient pressure; intake-side gas is the fresh mixture
    /// `y_fresh`, exhaust-side gas the burned mixture `y_burned`.
    pub fn new(sys: DuctSystem, gas: &GasModel, p_amb: f64, t_amb: f64, y_fresh: Composition, y_burned: Composition, y_air: Composition) -> Self {
        let side = Self::sides(&sys);
        let from_valves = Self::exhaust_valve_distance(&sys);
        let n_cyl = sys.links.iter().filter_map(|l| if let DuctLink::Valves { cylinder, .. } = l { Some(cylinder + 1) } else { None }).max().unwrap_or(0);
        let n_pipes = sys.pipes.len();
        let mut valve_port = vec![[PortRef { pipe: 0, end: End::Left }; 2]; n_cyl];
        let mut has_valve_link = vec![[false; 2]; n_cyl];
        for l in &sys.links {
            if let DuctLink::Valves { cylinder, kind, port } = l {
                has_valve_link[*cylinder][matches!(kind, ValveKind::Exhaust) as usize] = true;
                valve_port[*cylinder][matches!(kind, ValveKind::Exhaust) as usize] = *port;
            }
        }
        // Acoustic end correction of open ends: extra pipe length 0.6 r (Levine & Schwinger 1948) [S].
        let mut lengths: Vec<f64> = sys.pipes.iter().map(|p| p.length).collect();
        for l in &sys.links {
            if let DuctLink::Open { port, end_correction: true, .. } = l {
                let p = &sys.pipes[port.pipe];
                let d = if port.end == End::Left { p.d_left } else { p.d_right };
                let oe = OpenEnd { p_amb, t_amb, y_amb: y_air, end_correction: true };
                lengths[port.pipe] += oe.length_correction(std::f64::consts::PI * d * d / 4.0);
            }
        }
        let pipes: Vec<Pipe> = sys
            .pipes
            .iter()
            .zip(&lengths)
            .map(|(d, &length)| (d, length))
            .zip(&side)
            .zip(&from_valves)
            .map(|(((d, length), s), &distance)| {
                let spec = PipeSpec {
                    name: d.name.clone(),
                    length,
                    d_left: d.d_left,
                    d_right: d.d_right,
                    dx_target: d.dx,
                    friction: match d.friction {
                        DuctFriction::Inviscid => FrictionModel::Inviscid,
                        DuctFriction::Blasius => FrictionModel::Blasius,
                        DuctFriction::Haaland(r) => FrictionModel::Haaland { roughness: r },
                    },
                    heat: match d.heat {
                        DuctHeat::Adiabatic => WallHeatModel::Adiabatic,
                        DuctHeat::Constant(h) => WallHeatModel::Constant { h },
                        DuctHeat::Colburn => WallHeatModel::Colburn,
                        DuctHeat::Engine => match (s, d.head_port) {
                            (DuctSide::Intake, _) => WallHeatModel::IntakeFlow,
                            (_, Some(ValveKind::Exhaust)) => WallHeatModel::ExhaustPort,
                            _ => WallHeatModel::ExhaustPipe { distance },
                        },
                    },
                    wall: PipeWallSpec {
                        material: d.wall,
                        thickness: d.wall_thickness,
                        insulation: d.insulation,
                        emissivity: d.emissivity,
                        // One wall node per ~5 cm of pipe (architecture §6.4).
                        segment_length: 0.05,
                        external: ExternalConvection::Natural,
                        ambient_temperature: t_amb,
                        initial_temperature: d.initial_temperature,
                    },
                    external_wall: d.head_port.is_some(),
                };
                let y = if *s == DuctSide::Intake { y_fresh } else { y_burned };
                Pipe::new(&spec, gas, p_amb, d.initial_temperature, y)
            })
            .collect();
        let volumes: Vec<Volume0D> = sys
            .volumes
            .iter()
            .map(|v| {
                let mut vol = Volume0D::new(gas, v.volume, p_amb, v.initial_temperature, y_fresh);
                // Intercooler-like volumes exchange with ambient air through their conductance **[S]**.
                vol.wall_ha = v.heat_conductance;
                vol.wall_temperature = t_amb;
                vol
            })
            .collect();
        let mut mouths = Vec::new();
        let mut open = Vec::new();
        let mut throttles = Vec::new();
        for l in &sys.links {
            open.push(match l {
                DuctLink::Open { port, end_correction, track, position, outside } => {
                    mouths.push(Mouth { pipe: sys.pipes[port.pipe].name.clone(), track: track.clone(), position: *position, port: *port });
                    let clean = if side[port.pipe] == DuctSide::Intake { y_fresh } else { y_air };
                    let y_amb = std::array::from_fn(|i| clean[i] + outside.burned * (y_burned[i] - clean[i]));
                    Some(OpenEnd { p_amb: outside.pressure.unwrap_or(p_amb), t_amb: outside.temperature.unwrap_or(t_amb), y_amb, end_correction: *end_correction })
                }
                _ => None,
            });
            throttles.push(match l {
                DuctLink::Throttle { bore, shaft_diameter, closed_angle, .. } => {
                    Some(Throttle { bore: *bore, shaft_diameter: *shaft_diameter, closed_angle: *closed_angle })
                }
                _ => None,
            });
        }
        let n = pipes.len();
        let n_volumes = volumes.len();
        let turbos0: Vec<TurboState> = sys.turbos.iter().map(|t| TurboState { omega: t.initial_speed, ..Default::default() }).collect();
        let compressors = sys.turbos.iter().map(|t| t.compressor.characteristic()).collect();
        let sys_links_len = sys.links.len();
        let links = |kind: &dyn Fn(&DuctLink) -> bool| sys.links.iter().enumerate().filter(|(_, l)| kind(l)).map(|(i, _)| i).collect();
        let ways = pipes.iter().map(|p| vec![0.0; p.n_cells()]).collect();
        let mut rt = DuctRuntime {
            ends: pipes.iter().map(|p| [p.end_state(End::Left), p.end_state(End::Right)]).collect(),
            flux: vec![[FaceFlux::zero(); 2]; n],
            vol_state: Vec::new(),
            vol_net: vec![FaceFlux::zero(); volumes.len()],
            mouth_flow: vec![0.0; mouths.len()],
            open_links: links(&|l| matches!(l, DuctLink::Open { .. })),
            valve_links: links(&|l| matches!(l, DuctLink::Valve { .. })),
            sys: Arc::new(sys),
            pipes,
            volumes,
            side,
            valve_end_of: {
                let mut v = vec![[None; 2]; n_pipes];
                for (c, ports) in valve_port.iter().enumerate() {
                    for (side, port) in ports.iter().enumerate() {
                        v[port.pipe][idx(port.end)] = Some((c, side));
                    }
                }
                v
            },
            valve_flux_mean: vec![[FaceFlux::zero(); 2]; valve_port.len()],
            valve_port,
            mouths,
            throttle: 1.0,
            idle: 0.0,
            plate_open: false,
            boundary_mass: [0.0; 3],
            boundary_energy: 0.0,
            ways,
            flames: vec![PipeFlame::default(); n_pipes],
            volume_flames: vec![VolumeFlame::default(); n_volumes],
            flame_limits: None,
            port_link: Vec::new(),
            turbos: turbos0,
            compressors,
            turbo_loss: 0.0,
            valve_opening: vec![0.0; sys_links_len],
            p_amb,
            open,
            throttles,
            link_out: vec![LinkOut::default(); sys_links_len],
            perf_cells: Vec::new(),
            perf_count: Vec::new(),
            perf_out: Vec::new(),
            ends_fresh: false,
            groups: Vec::new(),
            n_free_groups: 0,
            n_slow_groups: 0,
            slow: vec![false; n_pipes],
            behind: None,
            first_flux: vec![[FaceFlux::zero(); 2]; n_pipes],
            late_walls: 0.0,
            n_slow_jobs: 0,
            has_valve_link: has_valve_link.clone(),
            port_cylinders: Vec::new(),
            schedule: Default::default(),
            next_ends: Vec::new(),
            next_vol_state: Vec::new(),
            link_jobs: Vec::new().into(),
            warm: Vec::new(),
            pool: PoolSlot::new(1),
        };
        for (k, pf) in rt.sys.perforates.iter().enumerate() {
            if matches!(pf.target, PerforateTarget::Volume(_)) {
                for i in Self::perforated_cells(&rt.pipes[pf.pipe], pf.range) {
                    rt.perf_cells.push((k, i));
                }
            }
            rt.perf_count.push(rt.perf_cells.iter().filter(|(kk, _)| *kk == k).count());
        }
        rt.perf_out = vec![(CellSource::default(), FaceFlux::zero()); rt.perf_cells.len()];
        rt.port_link = vec![[usize::MAX; 2]; rt.pipes.len()];
        for (li, l) in rt.sys.links.iter().enumerate() {
            for p in DuctSystem::link_ports(l) {
                rt.port_link[p.pipe][idx(p.end)] = li;
            }
        }
        rt.plan_link_jobs();
        rt.plan_groups(false);
        rt.plan();
        rt.snapshot(gas);
        rt.next_ends = rt.ends.clone();
        rt.next_vol_state = rt.vol_state.clone();
        rt
    }

    /// Groups the links into jobs: the two-pipe junctions, the volume openings and the cells of each
    /// volume-coupled perforated section four at a time, the other links alone. By decreasing cost, the
    /// junctions between slow pipes last.
    fn plan_link_jobs(&mut self) {
        let mut jobs = Vec::new();
        let (mut junctions, mut volumes) = (Vec::new(), Vec::new());
        let (mut slow_jobs, mut slow_junctions) = (Vec::new(), Vec::new());
        let all_slow = |ports: &[PortRef]| ports.iter().all(|p| self.slow[p.pipe]);
        for (li, l) in self.sys.links.iter().enumerate() {
            match l {
                DuctLink::Valves { .. } => {} // filled in by `finish_step`
                DuctLink::Junction { ports } if ports.len() == 2 => (if all_slow(ports) { &mut slow_junctions } else { &mut junctions }).push([ports[0], ports[1]]),
                DuctLink::Junction { ports } if all_slow(ports) => slow_jobs.push(LinkJob::Single(li)),
                DuctLink::Volume { volume, port, loss } => {
                    let area = self.end(*port).area;
                    volumes.push((li, *volume, *port, *loss, area / (1.0 + loss.max(0.0)).sqrt()));
                }
                // The air filter solve is the longest: claimed first.
                DuctLink::Filter { .. } | DuctLink::Compressor { .. } | DuctLink::Turbine { .. } => jobs.insert(0, LinkJob::Single(li)),
                _ => jobs.push(LinkJob::Single(li)),
            }
        }
        jobs.extend(batches(&junctions).map(LinkJob::Junctions));
        jobs.extend(batches(&volumes).map(|b| LinkJob::Volumes {
            link: b.map(|v| v.0),
            volume: b.map(|v| v.1),
            port: b.map(|v| v.2),
            loss: b.map(|v| v.3),
            a_eff: b.map(|v| v.4),
        }));
        for section in 0..self.sys.perforates.len() {
            let cells: Vec<usize> = (0..self.perf_cells.len()).filter(|&j| self.perf_cells[j].0 == section).collect();
            jobs.extend(batches(&cells).map(|at| LinkJob::Perforated { section, at }));
        }
        slow_jobs.extend(batches(&slow_junctions).map(LinkJob::Junctions));
        self.n_slow_jobs = slow_jobs.len();
        jobs.extend(slow_jobs);
        self.warm = vec![Warm::default(); jobs.len()];
        self.link_jobs = jobs.into();
    }

    /// Advances the pipes where a wave needs more than two steps `dt` to cross a cell only every second step,
    /// by `2 dt` (`on`), or all the pipes at every step.
    ///
    /// The links are still solved at every step with the last known end state of the slow pipes (except the
    /// junctions between two of them, whose two sides are frozen); a slow pipe then receives the mean of the
    /// fluxes of both steps, so what leaves one side of a link enters the other exactly **[S]**. The end
    /// states seen by the links are first order in time in both cases.
    ///
    /// The pipes of the valves (whose coupling with the cylinder is the most sensitive to the step), those with
    /// an open end (the sound is taken there) and those coupled to another pipe by a perforated section are
    /// never slow. The choice is made once, from the highest wave speed expected on each side: the results do
    /// not depend on the thread count. A slow pipe that exceeds the CFL limit all the same takes sub-steps.
    pub fn set_multirate(&mut self, on: bool, dt: f64, double: bool) {
        assert!(self.behind.is_none(), "the slow pipes are between two steps");
        /// `|u| + a` expected in full load, m/s: air up to about 90 °C and 100 m/s; exhaust gas at about
        /// 1300 K and 300 m/s.
        const INTAKE_SPEED: f64 = 480.0;
        const EXHAUST_SPEED: f64 = 1000.0;
        let mut slow: Vec<bool> = self
            .pipes
            .iter()
            .zip(&self.side)
            .map(|(p, side)| {
                let speed = if *side == DuctSide::Intake { INTAKE_SPEED } else { EXHAUST_SPEED };
                on && 2.0 * dt * speed <= crate::pipe::CFL * p.dx()
            })
            .collect();
        for l in &self.sys.links {
            if let DuctLink::Valves { port, .. } | DuctLink::Open { port, .. } = l {
                slow[port.pipe] = false;
            }
        }
        for pf in &self.sys.perforates {
            if let PerforateTarget::Pipe(o) = pf.target {
                slow[pf.pipe] = false;
                slow[o] = false;
            }
        }
        self.slow = slow;
        self.plan_link_jobs();
        self.plan_groups(double);
        self.plan();
    }

    /// Whether each pipe is advanced every second step only.
    pub fn slow_pipes(&self) -> &[bool] {
        &self.slow
    }

    /// Shortest way along the pipes from the exhaust valves to the two ends of every pipe, m (infinite when there is none).
    /// Links have no length.
    fn exhaust_valve_distance(sys: &DuctSystem) -> Vec<[f64; 2]> {
        let mut d = vec![[f64::INFINITY; 2]; sys.pipes.len()];
        for l in &sys.links {
            if let DuctLink::Valves { kind: ValveKind::Exhaust, port, .. } = l {
                d[port.pipe][idx(port.end)] = 0.0;
            }
        }
        // Ends that touch: the ports of a link, all the pipes of a volume.
        let mut groups: Vec<Vec<PortRef>> = sys.links.iter().map(DuctSystem::link_ports).collect();
        groups.extend((0..sys.volumes.len()).map(|v| sys.links.iter().filter_map(|l| if let DuctLink::Volume { volume, port, .. } = l { (*volume == v).then_some(*port) } else { None }).collect()));
        for _ in 0..2 * sys.pipes.len() {
            for (e, p) in d.iter_mut().zip(&sys.pipes) {
                *e = [e[0].min(e[1] + p.length), e[1].min(e[0] + p.length)];
            }
            for g in &groups {
                let near = g.iter().map(|p| d[p.pipe][idx(p.end)]).fold(f64::INFINITY, f64::min);
                for p in g {
                    d[p.pipe][idx(p.end)] = near;
                }
            }
        }
        d
    }

    /// Side of every pipe, by flood fill from the valve ports through junctions, volumes and
    /// throttles.
    fn sides(sys: &DuctSystem) -> Vec<DuctSide> {
        let n = sys.pipes.len();
        let mut side: Vec<Option<DuctSide>> = vec![None; n];
        for l in &sys.links {
            if let DuctLink::Valves { kind, port, .. } = l {
                side[port.pipe] = Some(if matches!(kind, ValveKind::Exhaust) { DuctSide::Exhaust } else { DuctSide::Intake });
            }
        }
        // Groups of pipes connected by a link (volumes connect all pipes opening into them).
        let mut groups: Vec<Vec<usize>> = Vec::new();
        for l in &sys.links {
            match l {
                DuctLink::Junction { ports } => groups.push(ports.iter().map(|p| p.pipe).collect()),
                DuctLink::Throttle { a, b, .. }
                | DuctLink::Orifice { a, b, .. }
                | DuctLink::Filter { a, b, .. }
                | DuctLink::Compressor { a, b, .. }
                | DuctLink::Turbine { a, b, .. }
                | DuctLink::Valve { a, b, .. } => groups.push(vec![a.pipe, b.pipe]),
                _ => {}
            }
        }
        for v in 0..sys.volumes.len() {
            groups.push(
                sys.links
                    .iter()
                    .filter_map(|l| match l {
                        DuctLink::Volume { volume, port, .. } if *volume == v => Some(port.pipe),
                        _ => None,
                    })
                    .collect(),
            );
        }
        for _ in 0..n {
            for g in &groups {
                if let Some(s) = g.iter().find_map(|&p| side[p]) {
                    for &p in g {
                        side[p].get_or_insert(s);
                    }
                }
            }
        }
        side.into_iter().map(|s| s.unwrap_or(DuctSide::Exhaust)).collect()
    }

    /// Freezes pipe end states and volume states for the coming step. They are already current after
    /// [`DuctRuntime::step`] (computed by the thread that stepped each pipe or the volumes); they are
    /// recomputed only if the gas may have changed since.
    pub fn snapshot(&mut self, gas: &GasModel) {
        if !self.ends_fresh {
            for (e, p) in self.ends.iter_mut().zip(&self.pipes) {
                *e = [p.end_state(End::Left), p.end_state(End::Right)];
            }
            self.vol_state.clear();
            for v in &mut self.volumes {
                self.vol_state.push(v.state(gas));
            }
        }
        self.ends_fresh = false;
    }

    /// Frozen end state of a pipe end.
    pub fn end(&self, port: PortRef) -> &EndState {
        &self.ends[port.pipe][idx(port.end)]
    }

    /// Frozen state of the pipe end receiving the valves of `kind` of cylinder `cyl`.
    pub fn valve_end(&self, cyl: usize, kind: ValveKind) -> &EndState {
        self.end(self.valve_port[cyl][matches!(kind, ValveKind::Exhaust) as usize])
    }

    /// Pressure (Pa) and temperature (K) of volume `k`.
    pub fn volume_state(&self, k: usize) -> (f64, f64) {
        (self.vol_state[k].p, self.vol_state[k].t)
    }

    /// Pressure and temperature of every volume (last snapshot), Pa and K.
    pub fn volume_states(&self) -> Vec<(f64, f64)> {
        self.vol_state.iter().map(|v| (v.p, v.t)).collect()
    }

    /// Smallest stable step of all pipes, s.
    pub fn max_stable_dt(&self) -> f64 {
        self.pipes.iter().map(Pipe::max_stable_dt).fold(f64::INFINITY, f64::min)
    }

    /// Flux of link `li` from the frozen states, written into `flux` (raw, one pipe end per entry
    /// owned by this link); returns the link's contributions to the volumes and the boundary.
    #[allow(clippy::too_many_arguments)]
    fn link_flux(&self, gas: &GasModel, li: usize, flux: SharedMut<[FaceFlux; 2]>, prev: &LinkOut, warm: &mut Warm, slow: &[bool], dt: f64) -> LinkOut {
        let ends = &self.ends;
        let end = |p: &PortRef| &ends[p.pipe][idx(p.end)];
        let put = |p: &PortRef, f: FaceFlux| put_flux(flux, *p, f);
        // A slow pipe keeps its end state, and the mean flux, over two steps.
        let held = |p: &PortRef| if slow[p.pipe] { 2.0 * dt } else { dt };
        let mut out = LinkOut { hint: prev.hint, ..LinkOut::default() };
        match &self.sys.links[li] {
            // Filled in by `finish_step`; solved in batches.
            DuctLink::Valves { .. } | DuctLink::Volume { .. } => {}
            DuctLink::Open { port, .. } => {
                let f = self.open[li].as_ref().expect("open link has an OpenEnd").flux_hinted(gas, end(port), &mut out.hint);
                out.boundary = f;
                put(port, f);
            }
            DuctLink::Closed { port } => put(port, network::closed_end(end(port))),
            DuctLink::Junction { ports } => {
                const N: usize = 8;
                if ports.len() <= N {
                    let mut buf = [*end(&ports[0]); N];
                    for (b, p) in buf.iter_mut().zip(ports) {
                        *b = *end(p);
                    }
                    let mut res = [FaceFlux::zero(); N];
                    let mut hint = prev.hint.p;
                    network::junction::junction_fluxes_hinted(gas, &buf[..ports.len()], &mut res[..ports.len()], &mut hint);
                    out.hint.p = hint;
                    for (p, f) in ports.iter().zip(res) {
                        put(p, f);
                    }
                } else {
                    let buf: Vec<EndState> = ports.iter().map(|p| *end(p)).collect();
                    let mut res = vec![FaceFlux::zero(); ports.len()];
                    network::junction_fluxes(gas, &buf, &mut res);
                    for (p, f) in ports.iter().zip(res) {
                        put(p, f);
                    }
                }
            }
            DuctLink::Orifice { a, b, diameter, cd } => {
                let cd_area = recovered_area(cd * std::f64::consts::PI * diameter * diameter / 4.0, end(a).area.min(end(b).area));
                let (fa, fb) = network::orifice_between_hinted(gas, cd_area, end(a), end(b), &mut out.hint);
                let (fa, fb) = network::limit_exchange(fa, fb, end(a), end(b), [held(a), held(b)]);
                put(a, fa);
                put(b, fb);
            }
            DuctLink::Filter { a, b, filter } => {
                let (fa, fb, m) = batch::filter(filter, end(a), end(b), warm)
                    .unwrap_or_else(|| network::air_filter_between_from(gas, filter, end(a), end(b), prev.state));
                out.state = m;
                put(a, fa);
                put(b, fb);
            }
            DuctLink::Compressor { a, b, turbo } => {
                let c = &self.compressors[*turbo];
                let r = network::compressor_between(gas, c, end(a), end(b), self.turbos[*turbo].omega, prev.state, dt);
                out.state = r.mdot;
                out.power = r.power;
                let w = self.turbos[*turbo].omega;
                out.torque = if w > 1e-9 { -r.power / w } else { 0.0 };
                out.ratio = r.pressure_ratio;
                put(a, r.into_a);
                put(b, r.into_b);
            }
            DuctLink::Turbine { a, b, turbo } => {
                let t = &self.sys.turbos[*turbo].turbine;
                let r = network::turbine_between(gas, t, end(a), end(b), self.turbos[*turbo].omega, &mut out.hint);
                out.power = -r.power;
                out.torque = r.torque;
                put(a, r.into_a);
                put(b, r.into_b);
            }
            DuctLink::Valve { a, b, diameter, cd, sense, reference, threshold, span, discharge } => {
                let read = |s: &Sense| match s {
                    Sense::Port(p) => end(p).p,
                    Sense::Volume(v) => self.vol_state[*v].p,
                };
                let p_ref = reference.as_ref().map(read).unwrap_or(self.p_amb);
                let open = if *discharge == Discharge::None { 0.0 } else { ((read(sense) - p_ref - threshold) / span).clamp(0.0, 1.0) };
                out.state = open;
                let cd_area = recovered_area(open * cd * std::f64::consts::PI * diameter * diameter / 4.0, end(a).area.min(end(b).area));
                let (fa, fb) = if cd_area > 0.0 { network::orifice_between_hinted(gas, cd_area, end(a), end(b), &mut out.hint) } else { (network::closed_end(end(a)), network::closed_end(end(b))) };
                let (fa, fb) = network::limit_exchange(fa, fb, end(a), end(b), [held(a), held(b)]);
                put(a, fa);
                put(b, fb);
            }
            DuctLink::Throttle { a, b, .. } => {
                let th = self.throttles[li].as_ref().expect("throttle link has a Throttle");
                let x = if self.plate_open { 1.0 } else { self.idle + (1.0 - self.idle) * self.throttle.clamp(0.0, 1.0) };
                let opening = th.closed_angle + x * (std::f64::consts::FRAC_PI_2 - th.closed_angle);
                let cd_area = recovered_area(th.cd(opening) * th.area(opening), end(a).area.min(end(b).area));
                let (fa, fb) = network::orifice_between_hinted(gas, cd_area, end(a), end(b), &mut out.hint);
                let (fa, fb) = network::limit_exchange(fa, fb, end(a), end(b), [held(a), held(b)]);
                put(a, fa);
                put(b, fb);
            }
        }
        out
    }

    /// Cells of a pipe covered by the section `(from, to)` (m).
    fn perforated_cells(p: &Pipe, (a, b): (f64, f64)) -> std::ops::Range<usize> {
        let dx = p.dx();
        let n = p.n_cells();
        let i0 = ((a / dx).floor() as usize).min(n - 1);
        let i1 = ((b / dx).ceil() as usize).clamp(i0 + 1, n);
        i0..i1
    }

    /// Computes all boundary fluxes (valve fluxes given per cylinder, into the pipe) and advances
    /// pipes and volumes by `dt` (serial; `Engine::step` runs the same items on the worker pool).
    pub fn step(&mut self, gas: &GasModel, dt: f64, valve_flux: &[[FaceFlux; 2]]) {
        let st = self.begin_step();
        (0..self.jobs()).for_each(|j| self.job(&st, j, gas, dt));
        self.finish_links(&st, dt);
        (0..self.free_items()).for_each(|j| self.step_free(&st, j, gas, dt));
        for j in 0..self.port_items() {
            self.step_ports(&st, j, gas, dt, &|c| valve_flux[c], None);
        }
        self.finish_step(st, gas, dt);
    }

    /// Starts a step: takes the work buffers and the gas out of the runtime (the frozen end and volume states
    /// of [`DuctRuntime::snapshot`] stay readable).
    pub fn begin_step(&mut self) -> DuctStep {
        use std::mem::take;
        let (mut pipes, mut volumes, mut flux) = (take(&mut self.pipes), take(&mut self.volumes), take(&mut self.flux));
        let (mut link_out, mut perf_out, mut warm) = (take(&mut self.link_out), take(&mut self.perf_out), take(&mut self.warm));
        let (mut flames, mut volume_flames, mut vol_net) = (take(&mut self.flames), take(&mut self.volume_flames), take(&mut self.vol_net));
        let (mut ends, mut vol_state) = (take(&mut self.next_ends), take(&mut self.next_vol_state));
        let (mut groups, mut valve_flux_mean) = (take(&mut self.groups), take(&mut self.valve_flux_mean));
        let slow = take(&mut self.slow);
        for i in (0..slow.len()).filter(|&i| slow[i]) {
            if self.behind.is_some() {
                self.first_flux[i] = flux[i];
            } else {
                // Not advanced by this step: its ends stay as they are.
                ends[i] = self.ends[i];
            }
        }
        let at = StepPtr {
            pipes: SharedMut::new(&mut pipes),
            volumes: SharedMut::new(&mut volumes),
            flux: SharedMut::new(&mut flux),
            link_out: SharedMut::new(&mut link_out),
            perf_out: SharedMut::new(&mut perf_out),
            warm: SharedMut::new(&mut warm),
            flames: SharedMut::new(&mut flames),
            volume_flames: SharedMut::new(&mut volume_flames),
            vol_net: SharedMut::new(&mut vol_net),
            ends: SharedMut::new(&mut ends),
            vol_state: SharedMut::new(&mut vol_state),
            groups: SharedMut::new(&mut groups),
            valve_flux_mean: SharedMut::new(&mut valve_flux_mean),
        };
        DuctStep { pipes, volumes, flux, link_out, perf_out, warm, flames, volume_flames, vol_net, ends, vol_state, groups, valve_flux_mean, wall_step: None, slow_wall_step: (self.late_walls > 0.0).then_some(self.late_walls), slow, fronts: AtomicBool::new(false), at }
    }

    /// Number of items of [`DuctRuntime::job`] (links and perforated sections).
    pub fn jobs(&self) -> usize {
        self.link_jobs.len() - if self.behind.is_some() { self.n_slow_jobs } else { 0 }
    }

    /// Link job `j` (any order, any thread): the fluxes of one link or of four similar ones from the frozen
    /// states, or the lateral sources of four perforated cells. Valve links are filled in by
    /// [`DuctRuntime::step_ports`].
    pub fn job(&self, st: &DuctStep, j: usize, gas: &GasModel, dt: f64) {
        // SAFETY: job `j` owns `warm[j]`, the outputs of its links or cells and the flux entries of their
        // ports: each link, cell and pipe end belongs to one job.
        let put = |p: PortRef, f: FaceFlux| put_flux(st.at.flux, p, f);
        let warm = unsafe { st.at.warm.get(j) };
        match &self.link_jobs[j] {
            LinkJob::Single(k) => time(Slot::LinkOther, || {
                // SAFETY: as above.
                let slot = unsafe { st.at.link_out.get(*k) };
                *slot = self.link_flux(gas, *k, st.at.flux, slot, warm, &st.slow, dt);
            }),
            LinkJob::Junctions(ports) => time(Slot::LinkJunction, || {
                let a: [&EndState; LANES] = std::array::from_fn(|i| self.end(ports[i][0]));
                let b: [&EndState; LANES] = std::array::from_fn(|i| self.end(ports[i][1]));
                let f = batch::junctions(gas, &a, &b, warm);
                for (p, f) in ports.iter().zip(&f) {
                    put(p[0], f[0]);
                    put(p[1], f[1]);
                }
            }),
            LinkJob::Volumes { link, volume, port, loss, a_eff } => time(Slot::LinkVolume, || {
                let v: [&VolumeState; LANES] = volume.map(|v| &self.vol_state[v]);
                let e: [&EndState; LANES] = port.map(|p| self.end(p));
                let f = batch::volume_ends(gas, &v, &e, a_eff, loss, warm);
                for i in 0..LANES {
                    put(port[i], f[i]);
                    // SAFETY: as above.
                    unsafe { st.at.link_out.get(link[i]) }.volume = FaceFlux::zero().axpy(-1.0, &f[i]);
                }
            }),
            LinkJob::Perforated { section, at } => time(Slot::Perforate, || {
                let pf = &self.sys.perforates[*section];
                let PerforateTarget::Volume(v) = pf.target else { return };
                // SAFETY: pipes and volumes are only read by the link jobs.
                let (pipe, volume) = unsafe { (st.at.pipes.read(pf.pipe), st.at.volumes.read(v)) };
                let vs = network::volume_as_cell(&self.vol_state[v], volume.mass(), self.perf_count[*section]);
                let cells = at.map(|j| pipe.cell_state(self.perf_cells[j].1));
                let out = batch::perforated_cells(&pf.perforate, &cells.each_ref(), pipe.dx(), &self.vol_state[v], &vs, dt, warm);
                for (&j, o) in at.iter().zip(&out) {
                    // SAFETY: as above.
                    unsafe { *st.at.perf_out.get(j) = *o };
                }
            }),
        }
    }

    /// Joins the link jobs, once after the last one: applies the lateral sources of the perforated sections,
    /// in a fixed order.
    pub fn finish_links(&self, st: &DuctStep, dt: f64) {
        let mut mark = Mark::start();
        // SAFETY: no other item of the step runs on the pipes or the results of the link jobs meanwhile.
        for (j, &(k, i)) in self.perf_cells.iter().enumerate() {
            unsafe { st.at.pipes.get(self.sys.perforates[k].pipe).add_lateral(i, &st.at.perf_out.read(j).0.scaled(lateral_weight(&st.slow, self.sys.perforates[k].pipe))) };
        }
        for pf in &self.sys.perforates {
            // Sections between two pipes: both receive lateral sources.
            let PerforateTarget::Pipe(o) = pf.target else { continue };
            assert_ne!(pf.pipe, o, "perforated section between a pipe and itself");
            // SAFETY: as above, two different pipes.
            let (pa, pb) = unsafe { (st.at.pipes.get(pf.pipe), st.at.pipes.get(o)) };
            let r = Self::perforated_cells(pa, pf.range);
            let n = r.len().min(pb.n_cells());
            network::perforate_between(&pf.perforate, pa, r.start..r.start + n, pb, 0..n, false, dt);
        }
        mark.lap(Slot::DuctBefore);
    }

    /// Number of items of [`DuctRuntime::step_free`].
    pub fn free_items(&self) -> usize {
        self.fast_free_items() + if self.behind.is_some() { self.n_slow_groups } else { 0 }
    }

    /// Items of [`DuctRuntime::step_free`] that run at every step: groups of fast pipes, then the volumes.
    fn fast_free_items(&self) -> usize {
        self.n_free_groups - self.n_slow_groups + usize::from(!self.vol_state.is_empty())
    }

    /// Item `j` of the pipes without valves and of the volumes (after [`DuctRuntime::finish_links`], any
    /// order, any thread): the step of a group of pipes, or of all the volumes, with their new end states.
    pub fn step_free(&self, st: &DuctStep, j: usize, gas: &GasModel, dt: f64) {
        let fast = self.n_free_groups - self.n_slow_groups;
        if j < fast {
            self.step_group(st, j, gas, dt, None, &mut |_, _, _| false);
        } else if j < self.fast_free_items() {
            self.step_volumes(st, gas, dt);
        } else {
            self.step_group(st, fast + j - self.fast_free_items(), gas, 2.0 * dt, Some(&self.first_flux), &mut |_, _, _| false);
        }
    }

    /// Number of items of [`DuctRuntime::step_ports`].
    pub fn port_items(&self) -> usize {
        self.port_cylinders.len()
    }

    /// Cylinders whose valve pipes are stepped by item `j` of [`DuctRuntime::step_ports`].
    pub fn port_cylinders(&self, j: usize) -> &[usize] {
        &self.port_cylinders[j]
    }

    /// Item `j` of the pipes connected to valves (after [`DuctRuntime::finish_links`], any order, any
    /// thread): `valve_flux(c)` are the fluxes (intake, exhaust) of cylinder `c` into its pipes, `coupling(c)`
    /// its state to solve the valve faces again at each CFL sub-step. Both are called for the cylinders of
    /// the item only.
    pub fn step_ports<'a>(
        &self,
        st: &DuctStep,
        j: usize,
        gas: &GasModel,
        dt: f64,
        valve_flux: &dyn Fn(usize) -> [FaceFlux; 2],
        coupling: Option<&dyn Fn(usize) -> &'a ValveCoupling>,
    ) {
        for &c in &self.port_cylinders[j] {
            let f = valve_flux(c);
            // SAFETY: a cylinder, and the pipe ends of its valves, belong to one item.
            unsafe { *st.at.valve_flux_mean.get(c) = f };
            for side in 0..2 {
                if self.has_valve_link[c][side] {
                    put_flux(st.at.flux, self.valve_port[c][side], f[side]);
                }
            }
        }
        // A pipe that needs CFL sub-steps, with its valve faces re-solved at each of them.
        self.step_group(st, self.n_free_groups + j, gas, dt, None, &mut |i, p, flux| {
            let (Some(cp), [l, r]) = (coupling, self.valve_end_of[i]) else { return false };
            if l.is_none() && r.is_none() {
                return false;
            }
            let (mut acc_l, mut acc_r) = ((FaceFlux::zero(), false), (FaceFlux::zero(), false));
            {
                let mut rule_l = l.map(|(c, side)| valve_rule(cp(c), side, gas, &mut acc_l));
                let mut rule_r = r.map(|(c, side)| valve_rule(cp(c), side, gas, &mut acc_r));
                let lb = match rule_l.as_mut() {
                    Some(rule) => Boundary::PerSubstep { held: flux[0], rule },
                    None => Boundary::Fixed(flux[0]),
                };
                let rb = match rule_r.as_mut() {
                    Some(rule) => Boundary::PerSubstep { held: flux[1], rule },
                    None => Boundary::Fixed(flux[1]),
                };
                p.step_with(gas, dt, lb, rb);
            }
            for (end, acc) in [(l, acc_l), (r, acc_r)] {
                if let (Some((c, side)), (sum, true)) = (end, acc) {
                    // SAFETY: as above.
                    unsafe { st.at.valve_flux_mean.get(c)[side] = sum.scaled(1.0 / dt) };
                }
            }
            true
        });
    }

    /// Steps the pipes of group `g`, their flames and their walls when due, and computes their new end states. `alone(i, pipe,
    /// flux)` steps pipe `i` if it needs CFL sub-steps, or returns `false` to have it stepped at constant
    /// boundary fluxes. `first`: for slow pipes, the fluxes of the first half of `dt`.
    #[allow(clippy::too_many_arguments)]
    fn step_group(&self, st: &DuctStep, g: usize, gas: &GasModel, dt: f64, first: Option<&[[FaceFlux; 2]]>, alone: &mut dyn FnMut(usize, &mut Pipe, &[FaceFlux; 2]) -> bool) {
        // SAFETY: group `g` and its pipes, with their fluxes, flames and new end states, belong to this item
        // only (each pipe is in one group); the link jobs are finished.
        let group = unsafe { st.at.groups.get(g) };
        let members: [usize; MAX_GROUP] = std::array::from_fn(|k| *group.members().get(k).unwrap_or(&usize::MAX));
        let members = &members[..group.members().len()];
        let mut refs: [Option<&mut Pipe>; MAX_GROUP] = std::array::from_fn(|k| members.get(k).map(|&i| unsafe { st.at.pipes.get(i) }));
        let faces: [[FaceFlux; 2]; MAX_GROUP] = std::array::from_fn(|k| {
            members.get(k).map_or([FaceFlux::zero(); 2], |&i| {
                let f = *unsafe { st.at.flux.read(i) };
                first.map_or(f, |first| std::array::from_fn(|e| first[i][e].axpy(1.0, &f[e]).scaled(0.5)))
            })
        });
        group.step(&mut refs[..members.len()], &faces, gas, dt, &mut |k, p| {
            if !alone(members[k], p, &faces[k]) {
                p.step(gas, dt, &faces[k][0], &faces[k][1]);
            }
        });
        for (&i, p) in members.iter().zip(refs.iter_mut().flatten()) {
            if let Some(lim) = self.flame_limits {
                // SAFETY: as above.
                let flame = unsafe { st.at.flames.get(i) };
                time(Slot::DuctFlames, || flame.step(p, gas, dt, lim));
                if !flame.exits.is_empty() {
                    st.fronts.store(true, Ordering::Relaxed);
                }
            }
            time(Slot::PipeEnds, || unsafe { *st.at.ends.get(i) = [p.end_state(End::Left), p.end_state(End::Right)] });
            if let Some(dt) = if first.is_some() { st.slow_wall_step } else { st.wall_step } {
                p.step_walls(dt);
            }
        }
    }

    /// Steps the volumes: net fluxes summed in link order, combustion and new state.
    fn step_volumes(&self, st: &DuctStep, gas: &GasModel, dt: f64) {
        let n = self.vol_state.len();
        // SAFETY: the volumes belong to one item, and the results of the link jobs are only read since
        // `finish_links`.
        unsafe {
            (0..n).for_each(|v| *st.at.vol_net.get(v) = FaceFlux::zero());
            let add = |v: usize, f: &FaceFlux| {
                let net = st.at.vol_net.get(v);
                *net = net.axpy(1.0, f);
            };
            for (li, link) in self.sys.links.iter().enumerate() {
                if let DuctLink::Volume { volume, .. } = link {
                    add(*volume, &st.at.link_out.read(li).volume);
                }
            }
            for (j, &(k, _)) in self.perf_cells.iter().enumerate() {
                if let PerforateTarget::Volume(v) = self.sys.perforates[k].target {
                    add(v, &st.at.perf_out.read(j).1);
                }
            }
            for i in 0..n {
                let v = st.at.volumes.get(i);
                v.apply(dt, st.at.vol_net.get(i));
                if let Some(lim) = self.flame_limits {
                    st.at.volume_flames.get(i).step(v, gas, dt, lim);
                }
                *st.at.vol_state.get(i) = v.state(gas);
            }
        }
    }

    /// Ends a step, after all its items: takes the gas back and sums the exchanges with the outside, serially
    /// in link order so that the result does not depend on the thread count.
    pub fn finish_step(&mut self, st: DuctStep, gas: &GasModel, dt: f64) {
        let mut mark = Mark::start();
        let DuctStep { mut pipes, volumes, flux, link_out, perf_out, warm, mut flames, volume_flames, vol_net, ends, vol_state, groups, valve_flux_mean, wall_step: _, slow_wall_step, slow, fronts, at: _ } = st;
        self.next_ends = std::mem::replace(&mut self.ends, ends);
        self.next_vol_state = std::mem::replace(&mut self.vol_state, vol_state);
        (self.volumes, self.volume_flames, self.vol_net) = (volumes, volume_flames, vol_net);
        (self.warm, self.groups, self.valve_flux_mean) = (warm, groups, valve_flux_mean);
        self.slow = slow;
        if self.n_slow_groups > 0 {
            let stepped = self.behind.is_some();
            self.behind = (!stepped).then_some(dt);
            self.late_walls = if stepped { 0.0 } else { slow_wall_step.unwrap_or(0.0) };
        }
        for (flow, &li) in self.mouth_flow.iter_mut().zip(&self.open_links) {
            let f = &link_out[li].boundary;
            *flow = -f.mass;
            for k in 0..3 {
                self.boundary_mass[k] += f.species[k] * dt;
            }
            self.boundary_energy += f.energy * dt;
        }
        // Turbocharger shafts: J ω̇ = Σ torques − c_b ω (explicit); the energy given by the gas minus the
        // change of rotor kinetic energy is booked as shaft loss, so the balance closes exactly.
        for (ti, ts) in self.turbos.iter_mut().enumerate() {
            let spec = &self.sys.turbos[ti];
            let (mut torque, mut gas_power, mut pc, mut pt) = (0.0, 0.0, 0.0, 0.0);
            for (li, l) in self.sys.links.iter().enumerate() {
                match l {
                    DuctLink::Compressor { turbo, .. } if *turbo == ti => {
                        torque += link_out[li].torque;
                        gas_power += link_out[li].power;
                        pc = link_out[li].power;
                        ts.mdot_compressor = link_out[li].state;
                        ts.pressure_ratio = link_out[li].ratio;
                    }
                    DuctLink::Turbine { turbo, .. } if *turbo == ti => {
                        torque += link_out[li].torque;
                        gas_power += link_out[li].power;
                        pt = -link_out[li].power;
                    }
                    _ => {}
                }
            }
            let w0 = ts.omega;
            let w1 = (w0 + dt * (torque - spec.bearing * w0) / spec.inertia).max(0.0);
            self.turbo_loss += -gas_power * dt - 0.5 * spec.inertia * (w1 * w1 - w0 * w0);
            ts.omega = w1;
            ts.power = [pc, pt];
        }
        for &li in &self.valve_links {
            self.valve_opening[li] = link_out[li].state;
        }
        if let (Some(lim), true) = (self.flame_limits, fronts.into_inner()) {
            // Fronts that left a pipe, in pipe order (deterministic).
            for i in 0..pipes.len() {
                let exits = std::mem::take(&mut flames[i].exits);
                for &end in &exits {
                    self.pass_front(&mut pipes, &mut flames, PortRef { pipe: i, end }, gas, lim);
                }
                // Emptied: a slow pipe is not stepped (nor its list renewed) at every step.
                flames[i].exits = exits;
                flames[i].exits.clear();
            }
        }
        for (way, p) in self.ways.iter_mut().zip(&pipes) {
            p.add_way(way, dt);
        }
        self.flames = flames;
        self.flux = flux;
        self.pipes = pipes;
        self.link_out = link_out;
        self.perf_out = perf_out;
        self.ends_fresh = true;
        mark.lap(Slot::DuctAfter);
    }

    /// A flame front leaves pipe end `from`: it enters the pipes on the other side of a junction,
    /// throttle, orifice or filter, lights a volume holding a flammable mixture (and through it the
    /// other pipes opening into it), and dies at open ends, closed ends and valves **[S]**.
    fn pass_front(&mut self, pipes: &mut [Pipe], flames: &mut [PipeFlame], from: PortRef, gas: &GasModel, lim: (f64, f64)) {
        let li = self.port_link[from.pipe][idx(from.end)];
        if li == usize::MAX {
            return;
        }
        let enter = |q: PortRef, pipes: &mut [Pipe], flames: &mut [PipeFlame]| {
            let p = &pipes[q.pipe];
            flames[q.pipe].spawn_at_end(q.end, p.dx() * p.n_cells() as f64, p.dx());
        };
        match &self.sys.links[li] {
            DuctLink::Junction { ports } => {
                for q in ports.iter().filter(|q| **q != from) {
                    enter(*q, pipes, flames);
                }
            }
            DuctLink::Throttle { a, b, .. }
            | DuctLink::Orifice { a, b, .. }
            | DuctLink::Filter { a, b, .. }
            | DuctLink::Compressor { a, b, .. }
            | DuctLink::Turbine { a, b, .. }
            | DuctLink::Valve { a, b, .. } => {
                enter(if *a == from { *b } else { *a }, pipes, flames);
            }
            DuctLink::Volume { volume, .. } => {
                let v = *volume;
                if !self.volume_flames[v].active && VolumeFlame::can_ignite(&self.volumes[v], gas, lim) {
                    self.volume_flames[v].active = true;
                    for l in &self.sys.links {
                        if let DuctLink::Volume { volume, port, .. } = l {
                            if *volume == v && *port != from {
                                enter(*port, pipes, flames);
                            }
                        }
                    }
                }
            }
            _ => {}
        }
    }

    /// Starts a flame front at pipe end `port`, moving into the pipe (a flame leaving a cylinder
    /// through an opening valve).
    pub fn ignite_port(&mut self, port: PortRef) {
        if self.flame_limits.is_none() {
            return;
        }
        let p = &self.pipes[port.pipe];
        self.flames[port.pipe].spawn_at_end(port.end, p.dx() * p.n_cells() as f64, p.dx());
    }

    /// Fuel burned in the ducts since construction, kg: (intake side, exhaust side).
    pub fn burned_fuel(&self) -> [f64; 2] {
        let mut out = [0.0; 2];
        for (f, s) in self.flames.iter().zip(&self.side) {
            out[(*s == DuctSide::Exhaust) as usize] += f.burned_fuel;
        }
        // Volumes: side of the first pipe opening into them.
        for (v, vf) in self.volume_flames.iter().enumerate() {
            let side = self.sys.links.iter().find_map(|l| match l {
                DuctLink::Volume { volume, port, .. } if *volume == v => Some(self.side[port.pipe]),
                _ => None,
            });
            out[(side == Some(DuctSide::Exhaust)) as usize] += vf.burned_fuel;
        }
        out
    }

    /// Autoignitions in the ducts since construction.
    pub fn autoignitions(&self) -> u64 {
        self.flames.iter().map(|f| f.autoignitions).sum()
    }

    /// Runs the ducts on `threads` participants (the calling thread included); 1 = serial.
    /// The result is identical whatever the thread count.
    pub fn set_threads(&mut self, threads: usize) {
        self.pool = PoolSlot::new(threads.max(1));
        self.plan();
    }

    /// Computes the interior face fluxes of the pipes in double precision (`true`) or in single precision
    /// (see `pipe::faces`: the state and its update are in double precision in both cases).
    pub fn set_double_precision(&mut self, double: bool) {
        self.plan_groups(double);
    }

    /// Number of participants stepping the ducts (1 = serial).
    pub fn threads(&self) -> usize {
        self.pool.threads.max(1)
    }

    /// Number of cylinders whose work the schedule of the step shares out.
    pub fn cylinders(&self) -> usize {
        self.valve_port.len()
    }

    /// Runs the stages of a step on the worker pool (serially without one): see [`DuctRuntime::plan`].
    pub fn run_stages(&self, stages: &[Stage]) {
        let schedule = &self.schedule[usize::from(self.behind.is_some())];
        match self.pool.get() {
            Some(pool) => pool.run_stages(schedule, stages),
            None => run_stages_serial(schedule, stages),
        }
    }

    /// Groups the pipes: those of the valves of each cylinder together, so that they follow it, and the
    /// others by [`PipeGroup::plan`]. `double`: fluxes in double precision.
    fn plan_groups(&mut self, double: bool) {
        // Cylinders sharing a pipe (valves at both its ends) stay together.
        let mut sets: Vec<(Vec<usize>, Vec<usize>)> = Vec::new();
        for (c, ports) in self.valve_port.iter().enumerate() {
            let (mut cylinders, mut pipes) = (vec![c], Vec::new());
            for side in 0..2 {
                if self.has_valve_link[c][side] && !pipes.contains(&ports[side].pipe) {
                    pipes.push(ports[side].pipe);
                }
            }
            while let Some(k) = sets.iter().position(|(_, p)| p.iter().any(|i| pipes.contains(i))) {
                let (c2, p2) = sets.remove(k);
                cylinders.extend(c2);
                pipes.extend(p2);
            }
            cylinders.sort_unstable();
            pipes.sort_unstable();
            pipes.dedup();
            assert!(pipes.len() <= MAX_GROUP, "too many pipes between the valves of the same cylinders");
            sets.push((cylinders, pipes));
        }
        sets.sort_unstable();
        let ports: Vec<usize> = sets.iter().flat_map(|(_, p)| p).copied().collect();
        let (slow, free): (Vec<usize>, Vec<usize>) = (0..self.pipes.len()).filter(|i| !ports.contains(i)).partition(|&i| self.slow[i]);
        self.groups = PipeGroup::plan(&self.pipes, &free, double);
        self.groups.extend(PipeGroup::plan(&self.pipes, &slow, double));
        self.n_free_groups = self.groups.len();
        self.n_slow_groups = self.groups[..].iter().filter(|g| self.slow[g.members()[0]]).count();
        self.groups.extend(sets.iter().map(|(_, p)| PipeGroup::new(&self.pipes, p.clone(), double)));
        self.port_cylinders = sets.into_iter().map(|(c, _)| c).collect();
    }

    /// Shares the items of a step out between the participants. Its stages, as run by `Engine::step`: the
    /// first stage of the cylinders, the link jobs, the second stage of the cylinders, the valve pipes with
    /// the end of their cylinders ([`DuctRuntime::step_ports`]), the other pipes with the volumes
    /// ([`DuctRuntime::step_free`]).
    ///
    /// A cylinder and its pipes stay on one participant; the others items complete the load of each, before
    /// and after the links are finished. The costs (ns, Ryzen 5 5600X) only affect the speed.
    fn plan(&mut self) {
        const CYLINDER_STAGE: usize = 480;
        const CYLINDER_END: usize = 450;
        let threads = self.threads();
        let pipes = |g: &PipeGroup| g.members().iter().map(|&i| 60 + 45 * self.pipes[i].n_cells().next_multiple_of(4)).sum::<usize>();
        let (free, ports) = self.groups.split_at(self.n_free_groups);
        let port_cost: Vec<usize> = ports.iter().zip(&self.port_cylinders).map(|(g, c)| pipes(g) + c.len() * CYLINDER_END).collect();
        let whole: Vec<usize> = port_cost.iter().zip(&self.port_cylinders).map(|(p, c)| p + 2 * CYLINDER_STAGE * c.len()).collect();
        let port_home = balance(&whole, &mut vec![0; threads]);
        let mut cylinder_home = vec![0; self.valve_port.len()];
        let (mut before, mut after) = (vec![0; threads], vec![0; threads]);
        for ((&home, cylinders), cost) in port_home.iter().zip(&self.port_cylinders).zip(&port_cost) {
            cylinders.iter().for_each(|&c| cylinder_home[c] = home);
            before[home] += CYLINDER_STAGE * cylinders.len();
            after[home] += CYLINDER_STAGE * cylinders.len() + cost;
        }
        let links: Vec<usize> = self
            .link_jobs
            .iter()
            .map(|j| match j {
                LinkJob::Single(_) => 300,
                LinkJob::Junctions(_) => 160,
                LinkJob::Volumes { .. } | LinkJob::Perforated { .. } => 200,
            })
            .collect();
        let volumes = (!self.volumes.is_empty()).then_some(100 * self.volumes.len());
        let (fast, slow) = free.split_at(free.len() - self.n_slow_groups);
        self.schedule = Arc::new([false, true].map(|slow_step| {
            // The junctions between slow pipes are solved at the first of their two steps, the pipes advanced at
            // the second one.
            let (jobs, slow) = if slow_step { (links.len() - self.n_slow_jobs, slow) } else { (links.len(), &[][..]) };
            let link_home = balance(&links[..jobs], &mut before.clone());
            let items: Vec<usize> = fast.iter().map(pipes).chain(volumes).chain(slow.iter().map(pipes)).collect();
            let free_home = balance(&items, &mut after.clone());
            Schedule::new(&[cylinder_home.clone(), link_home, cylinder_home.clone(), port_home.clone(), free_home], threads)
        }));
    }

    /// Pipes whose wall belongs to the head port of `kind` of cylinder `cyl`.
    pub fn head_ports(&self, cyl: usize, kind: ValveKind) -> Vec<usize> {
        self.sys
            .pipes
            .iter()
            .enumerate()
            .filter(|(_, d)| d.cylinder == cyl && d.head_port == Some(kind))
            .map(|(i, _)| i)
            .collect()
    }

    /// Thermal capacity scale of every pipe wall (warm-up acceleration).
    pub fn set_capacity_scale(&mut self, k: f64) {
        for p in &mut self.pipes {
            p.set_capacity_scale(k);
        }
    }

    /// Total gas mass in pipes and volumes, kg.
    pub fn gas_mass(&self) -> f64 {
        self.pipes.iter().map(Pipe::mass).sum::<f64>() + self.volumes.iter().map(Volume0D::mass).sum::<f64>() + self.owed().0
    }

    /// Mass (kg) and energy (J) that entered the slow pipes over the step they have not made yet.
    fn owed(&self) -> (f64, f64) {
        let Some(dt) = self.behind else { return (0.0, 0.0) };
        let mut sum = (0.0, 0.0);
        for i in (0..self.pipes.len()).filter(|&i| self.slow[i]) {
            let lateral = self.pipes[i].requested_lateral();
            sum.0 += dt * (self.flux[i][0].mass + self.flux[i][1].mass) + 2.0 * dt * lateral.mass;
            sum.1 += dt * (self.flux[i][0].energy + self.flux[i][1].energy) + 2.0 * dt * lateral.energy;
        }
        sum
    }

    /// Total gas energy (absolute, kinetic included) in pipes and volumes, J.
    pub fn gas_energy(&self) -> f64 {
        self.pipes.iter().map(Pipe::energy).sum::<f64>() + self.volumes.iter().map(Volume0D::energy).sum::<f64>() + self.owed().1
    }

    /// Energy stored in the pipe walls plus heat lost to ambient and heat not yet applied, plus the
    /// turbocharger rotor kinetic energy and shaft losses and the heat given by the volumes, J.
    /// For head ports only the heat not yet taken by the engine counts (their wall belongs to the
    /// engine thermal model).
    pub fn wall_side_energy(&self) -> f64 {
        let shafts: f64 = self.turbos.iter().zip(&self.sys.turbos).map(|(t, s)| 0.5 * s.inertia * t.omega * t.omega).sum();
        let volumes: f64 = self.volumes.iter().map(|v| v.heat_out).sum();
        shafts + self.turbo_loss + volumes + self.pipes
            .iter()
            .zip(&self.sys.pipes)
            .map(|(p, d)| if d.head_port.is_some() { p.pending_wall_heat() } else { p.wall_energy() + p.heat_to_ambient() + p.pending_wall_heat() })
            .sum::<f64>()
    }
}

/// Share of a lateral source of one step in the double step of a slow pipe (1 for the other pipes).
fn lateral_weight(slow: &[bool], pipe: usize) -> f64 {
    if slow[pipe] { 0.5 } else { 1.0 }
}

/// Writes the flux of pipe end `p`. Each pipe end is used by exactly one link (validated), so by one item of a
/// step.
fn put_flux(flux: SharedMut<[FaceFlux; 2]>, p: PortRef, f: FaceFlux) {
    // SAFETY: one writer per entry, see above, and the entries are read only after the stage that writes them.
    unsafe { flux.get_raw(p.pipe).cast::<FaceFlux>().add(idx(p.end)).write(f) };
}

/// Cylinder side of the valve faces over one step, for re-solving them at each CFL sub-step of the
/// port pipes **[S]**.
///
/// The cylinder is integrated by Heun's method with the valve flux of its two stages; the port pipe
/// then holds the mean of those fluxes over its CFL sub-steps. With several sub-steps (large steps,
/// below about 48 kHz) the held face force and mass flow no longer follow the end cell, which costs
/// accuracy and, below 20 kHz, stability. With a coupling, each sub-step re-solves the face from the
/// current end state and from the cylinder state and valve area interpolated linearly between the
/// start of the step (stage 1) and its predicted end (stage 2). The time average of those fluxes is
/// returned in [`DuctRuntime::valve_flux_mean`], and the engine corrects the cylinder by the difference
/// with the held flux, so the exchange stays exactly conservative.
#[derive(Debug, Clone, Copy)]
pub struct ValveCoupling {
    /// Gas behind each side's faces (intake, exhaust) at the start of the step and at its predicted
    /// end: the cylinder, or for a two-stroke the crankcase (intake) and the exhaust-port mixture.
    pub gas: [[VolumeState; 2]; 2],
    /// Effective valve area (`C_D A`), per side (intake, exhaust), at the start and at the end, m².
    pub area: [[f64; 2]; 2],
    /// Warm starts of the face solves (intake, exhaust).
    pub hints: [FaceHint; 2],
}

impl Default for ValveCoupling {
    fn default() -> Self {
        let v = VolumeState { p: 1e5, t: 300.0, y: [1.0, 0.0, 0.0], r: 287.0, gamma: 1.4, h: 0.0 };
        Self { gas: [[v; 2]; 2], area: [[0.0; 2]; 2], hints: [FaceHint::default(); 2] }
    }
}

/// Face solve of one valve side at a sub-step: interpolated cylinder state and area, positivity limit
/// over the sub-step, flux accumulated (times the sub-step length) into `acc`.
fn valve_rule<'a>(cp: &'a ValveCoupling, side: usize, gas: &'a GasModel, acc: &'a mut (FaceFlux, bool)) -> impl FnMut(&EndState, f64, f64) -> FaceFlux + 'a {
    let mut hint = cp.hints[side];
    move |e: &EndState, tau: f64, h: f64| {
        let [a, b] = &cp.gas[side];
        let lerp = |x: f64, y: f64| x + (y - x) * tau;
        let vs = VolumeState {
            p: lerp(a.p, b.p),
            t: lerp(a.t, b.t),
            y: [lerp(a.y[0], b.y[0]), lerp(a.y[1], b.y[1]), lerp(a.y[2], b.y[2])],
            r: lerp(a.r, b.r),
            gamma: lerp(a.gamma, b.gamma),
            h: lerp(a.h, b.h),
        };
        let area = lerp(cp.area[side][0], cp.area[side][1]);
        let f = if area > 0.0 { network::limit_outflow(network::valve::valve_flux_hinted(gas, area, &vs, e, &mut hint), e, h) } else { network::closed_end(e) };
        acc.0 = acc.0.axpy(h, &f);
        acc.1 = true;
        f
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::engine::ducts::DuctPipe;
    use crate::thermal::materials::Material;
    use crate::thermo::mixture::FuelSpec;

    const DT: f64 = 1e-5;
    const P0: f64 = 1e5;

    /// Three pipes in a row: open end, fast; two slow ones; closed end.
    fn ducts(gas: &GasModel, multirate: bool) -> DuctRuntime {
        let pipe = |name: &str| DuctPipe {
            name: name.into(),
            length: 0.6,
            d_left: 0.04,
            d_right: 0.04,
            dx: 0.03,
            friction: DuctFriction::Inviscid,
            heat: DuctHeat::Adiabatic,
            wall: Material::CarbonSteel,
            wall_thickness: 1e-3,
            insulation: None,
            emissivity: 0.0,
            head_port: None,
            cylinder: 0,
            initial_temperature: 300.0,
        };
        let port = |pipe: usize, end: End| PortRef { pipe, end };
        let sys = DuctSystem {
            pipes: vec![pipe("a"), pipe("b"), pipe("c")],
            links: vec![
                DuctLink::Open { port: port(0, End::Left), end_correction: false, track: "t".into(), position: [0.0; 3], outside: Default::default() },
                DuctLink::Junction { ports: vec![port(0, End::Right), port(1, End::Left)] },
                DuctLink::Junction { ports: vec![port(1, End::Right), port(2, End::Left)] },
                DuctLink::Closed { port: port(2, End::Right) },
            ],
            ..Default::default()
        };
        let y = [1.0, 0.0, 0.0];
        let mut d = DuctRuntime::new(sys, gas, P0, 300.0, y, y, y);
        d.set_multirate(multirate, DT, false);
        d
    }

    fn step(d: &mut DuctRuntime, gas: &GasModel) {
        d.snapshot(gas);
        d.step(gas, DT, &[]);
    }

    /// A smooth pressure wave starting in a slow pipe crosses the link with a fast one as if all the pipes
    /// advanced at every step, without a reflection of its own.
    #[test]
    fn a_wave_crosses_the_link_between_the_two_rates() {
        let gas = GasModel::new(FuelSpec::isooctane());
        let run = |multirate: bool| {
            let mut d = ducts(&gas, multirate);
            assert_eq!(d.slow_pipes(), [false, multirate, multirate]);
            for i in 0..d.pipes[2].n_cells() {
                // About ten cells per wavelength, the resolution asked of the ducts (architecture §7.4).
                let x = (i as f64 - 10.0) / 5.0;
                d.pipes[2].set_cell_primitive(i, P0 * (1.0 + 0.05 * (-x * x).exp()), 0.0, 300.0, [1.0, 0.0, 0.0]);
            }
            // Pressure in the middle of the fast and of the first slow pipe: the wave, then its echoes.
            (0..600).map(|_| {
                step(&mut d, &gas);
                [d.pipes[0].cell(10).p - P0, d.pipes[1].cell(10).p - P0]
            }).collect::<Vec<_>>()
        };
        let (plain, two) = (run(false), run(true));
        for k in 0..2 {
            let peak = plain.iter().map(|p| p[k].abs()).fold(0.0, f64::max);
            // The slow pipe is one step late every second step: compared when both are up to date.
            let worst = plain.iter().zip(&two).skip(1).step_by(2).map(|(a, b)| (a[k] - b[k]).abs()).fold(0.0, f64::max);
            assert!(peak > 1000.0 && worst < 0.03 * peak, "probe {k}: difference {worst} Pa, wave {peak} Pa");
        }
    }

    /// Mass and energy are exact after every step, also when the slow pipes are behind and when one of them
    /// needs CFL sub-steps.
    #[test]
    fn two_rates_conserve_at_every_step() {
        let gas = GasModel::new(FuelSpec::isooctane());
        let mut d = ducts(&gas, true);
        // Burning-like pocket: too fast for the double step.
        for i in 5..12 {
            d.pipes[1].set_cell_primitive(i, 6.0 * P0, 0.0, 2800.0, [0.0, 0.0, 1.0]);
        }
        let balance = |d: &DuctRuntime| (d.gas_mass() - d.boundary_mass.iter().sum::<f64>(), d.gas_energy() + d.wall_side_energy() - d.boundary_energy);
        d.snapshot(&gas);
        let (m0, e0) = balance(&d);
        let scale = d.pipes.iter().map(|p| p.columns()[2].iter().map(|e| e.abs()).sum::<f64>()).sum::<f64>();
        for _ in 0..401 {
            step(&mut d, &gas);
            let (m, e) = balance(&d);
            assert!((m - m0).abs() < 1e-12 * m0 && (e - e0).abs() < 1e-11 * scale, "mass {m0} -> {m}, energy {e0} -> {e}");
        }
        assert!(d.pipes[1].substeps() > 0, "no sub-step was needed");
    }
}
