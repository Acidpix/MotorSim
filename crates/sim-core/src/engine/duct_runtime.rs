//! Runtime of the duct system: pipes, 0D volumes and boundary links stepped together
//! (architecture §3.2, §3.3).
//!
//! Order within one internal step (the cylinder is integrated by the engine):
//! 1. [`DuctRuntime::snapshot`] freezes the end state of every pipe and the state of every volume;
//! 2. the engine integrates the cylinder with valve fluxes computed against the frozen port end
//!    states, and hands over the Heun-averaged valve fluxes;
//! 3. [`DuctRuntime::step`] computes every other boundary flux from the same frozen states, applies
//!    each flux with opposite signs on both sides and advances pipes and volumes.
//!
//! Every flux is computed once and applied to both sides, so mass, energy and species are conserved
//! to round-off; only open ends (atmosphere) and walls exchange with the outside.

use super::ducts::{DuctFriction, DuctHeat, DuctLink, DuctSystem, PerforateTarget, PortRef, Sense};
use crate::flow::face::{End, EndState, FaceFlux, VolumeState};
use crate::flow::valve::ValveKind;
use crate::network::batch::{self, Warm, LANES};
use crate::network::valve::FaceHint;
use crate::network::{self, OpenEnd, Throttle, Volume0D};
use crate::parallel::{balance, SharedMut, StepPool};
use crate::pipe::{Boundary, CellSource, ExternalConvection, FrictionModel, Pipe, PipeGroup, PipeSpec, MAX_GROUP, PipeWallSpec, WallHeatModel};
use crate::combustion::duct_flame::{PipeFlame, VolumeFlame};
use crate::prof::{time, Mark, Slot};
use crate::thermo::mixture::{Composition, GasModel};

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
    /// Description.
    pub sys: DuctSystem,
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
    /// Cumulative lump masses that entered through the open ends and the fuel system, kg.
    pub boundary_mass: Composition,
    /// Cumulative energy that entered through the open ends and the fuel system, J.
    pub boundary_energy: f64,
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
    /// Energy lost by the turbocharger shafts (bearing friction, with the integration residual that
    /// closes the shaft energy balance exactly), J.
    pub turbo_loss: f64,
    /// Opening fraction of each pressure-actuated valve link (0 for other links).
    pub valve_opening: Vec<f64>,
    p_amb: f64,
    ends: Vec<[EndState; 2]>,
    flux: Vec<[FaceFlux; 2]>,
    vol_state: Vec<VolumeState>,
    vol_net: Vec<FaceFlux>,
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
    /// Pipes stepped together, one parallel job per group, and the precision of their fluxes.
    groups: Vec<PipeGroup>,
    /// Preferred participant of each item of the two parallel phases (see [`DuctRuntime::plan_homes`]).
    home_links: Vec<usize>,
    home_pipes: Vec<usize>,
    /// Pipes by decreasing cell count: the claiming order of the wall steps.
    pipe_order: Vec<usize>,
    /// Jobs of the first phase, by decreasing cost: links solved alone or four at a time.
    link_jobs: Vec<LinkJob>,
    /// Warm starts of the batched jobs (by job index).
    warm: Vec<Warm>,
    pool: PoolSlot,
}

/// Independent job of the first phase of a step. Batches shorter than [`LANES`] repeat their last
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

/// Work buffers of one duct step, out of the runtime between [`DuctRuntime::begin_step`] and
/// [`DuctRuntime::finish_step`]; jobs reach them through raw pointers (each its own entries).
pub struct DuctStep {
    flux: Vec<[FaceFlux; 2]>,
    pipes: Vec<Pipe>,
    flames: Vec<PipeFlame>,
    link_out: Vec<LinkOut>,
    perf_out: Vec<(CellSource, FaceFlux)>,
    flux_ptr: FluxPtr,
    link_ptr: LinkOutPtr,
    perf_ptr: PerfPtr,
    warm: Vec<Warm>,
    warm_ptr: SharedMut<Warm>,
}

impl DuctStep {
    /// Adds a lateral source to cell `cell` of pipe `pipe` for this step (fuel delivery).
    pub fn add_lateral(&mut self, pipe: usize, cell: usize, src: &CellSource) {
        self.pipes[pipe].add_lateral(cell, src);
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

#[derive(Clone, Copy)]
struct FluxPtr(*mut FaceFlux);
#[derive(Clone, Copy)]
struct LinkOutPtr(*mut LinkOut);
#[derive(Clone, Copy)]
struct PerfPtr(*mut (CellSource, FaceFlux));
impl PerfPtr {
    fn get(self) -> *mut (CellSource, FaceFlux) {
        self.0
    }
}
// SAFETY: as the other pointers, disjoint elements per job.
unsafe impl Send for PerfPtr {}
unsafe impl Sync for PerfPtr {}
#[derive(Clone, Copy)]
struct EndsPtr(*mut [EndState; 2]);
impl FluxPtr {
    fn get(self) -> *mut FaceFlux {
        self.0
    }
}
impl LinkOutPtr {
    fn get(self) -> *mut LinkOut {
        self.0
    }
}
impl EndsPtr {
    fn get(self) -> *mut [EndState; 2] {
        self.0
    }
}
impl PipesPtr {
    fn get(self) -> *mut Pipe {
        self.0
    }
}
// SAFETY: used only inside one `step`, with disjoint indices per participant.
unsafe impl Send for FluxPtr {}
unsafe impl Sync for FluxPtr {}
unsafe impl Send for LinkOutPtr {}
unsafe impl Sync for LinkOutPtr {}
unsafe impl Send for EndsPtr {}
unsafe impl Sync for EndsPtr {}

impl Clone for PoolSlot {
    fn clone(&self) -> Self {
        PoolSlot::new(self.threads)
    }
}

/// Raw pointer to the pipes handed to the workers (each touches only its own pipes).
#[derive(Clone, Copy)]
struct PipesPtr(*mut Pipe);
// SAFETY: used only inside `StepPool::run`, with disjoint pipe indices per participant.
unsafe impl Send for PipesPtr {}
unsafe impl Sync for PipesPtr {}

impl DuctRuntime {
    /// Builds the ducts at rest at ambient pressure; intake-side gas is the fresh mixture
    /// `y_fresh`, exhaust-side gas the burned mixture `y_burned`.
    pub fn new(sys: DuctSystem, gas: &GasModel, p_amb: f64, t_amb: f64, y_fresh: Composition, y_burned: Composition, y_air: Composition) -> Self {
        let side = Self::sides(&sys);
        let n_cyl = sys.links.iter().filter_map(|l| if let DuctLink::Valves { cylinder, .. } = l { Some(cylinder + 1) } else { None }).max().unwrap_or(0);
        let n_pipes = sys.pipes.len();
        let mut valve_port = vec![[PortRef { pipe: 0, end: End::Left }; 2]; n_cyl];
        for l in &sys.links {
            if let DuctLink::Valves { cylinder, kind, port } = l {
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
            .map(|((d, length), s)| {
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
                        DuctHeat::CatonHeywood => WallHeatModel::CatonHeywood,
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
                DuctLink::Open { port, end_correction, track, position } => {
                    mouths.push(Mouth { pipe: sys.pipes[port.pipe].name.clone(), track: track.clone(), position: *position, port: *port });
                    let y_amb = if side[port.pipe] == DuctSide::Intake { y_fresh } else { y_air };
                    Some(OpenEnd { p_amb, t_amb, y_amb, end_correction: *end_correction })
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
        let sys_links_len = sys.links.len();
        let mut rt = DuctRuntime {
            ends: pipes.iter().map(|p| [p.end_state(End::Left), p.end_state(End::Right)]).collect(),
            flux: vec![[FaceFlux::zero(); 2]; n],
            vol_state: Vec::new(),
            vol_net: vec![FaceFlux::zero(); volumes.len()],
            mouth_flow: vec![0.0; mouths.len()],
            sys,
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
            boundary_mass: [0.0; 3],
            boundary_energy: 0.0,
            flames: vec![PipeFlame::default(); n_pipes],
            volume_flames: vec![VolumeFlame::default(); n_volumes],
            flame_limits: None,
            port_link: Vec::new(),
            turbos: turbos0,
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
            home_links: Vec::new(),
            home_pipes: Vec::new(),
            pipe_order: Vec::new(),
            link_jobs: Vec::new(),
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
        rt.pipe_order = (0..rt.pipes.len()).collect();
        rt.pipe_order.sort_by_key(|&i| std::cmp::Reverse(rt.pipes[i].n_cells()));
        rt.groups = PipeGroup::plan(&rt.pipes, false);
        rt.link_jobs = rt.plan_link_jobs();
        rt.warm = vec![Warm::default(); rt.link_jobs.len()];
        rt.plan_homes();
        rt.snapshot(gas);
        rt
    }

    /// Groups the links into jobs: the two-pipe junctions, the volume openings and the cells of each
    /// volume-coupled perforated section four at a time, the other links alone. By decreasing cost.
    fn plan_link_jobs(&self) -> Vec<LinkJob> {
        let mut jobs = Vec::new();
        let (mut junctions, mut volumes) = (Vec::new(), Vec::new());
        for (li, l) in self.sys.links.iter().enumerate() {
            match l {
                DuctLink::Valves { .. } => {} // filled in by `finish_step`
                DuctLink::Junction { ports } if ports.len() == 2 => junctions.push([ports[0], ports[1]]),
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
        jobs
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
    fn link_flux(&self, gas: &GasModel, li: usize, flux: FluxPtr, prev: &LinkOut, warm: &mut Warm, dt: f64) -> LinkOut {
        let ends = &self.ends;
        let end = |p: &PortRef| &ends[p.pipe][idx(p.end)];
        // SAFETY: each pipe end is used by exactly one link (validated), so links write disjoint
        // entries; see `step`.
        let put = |p: &PortRef, f: FaceFlux| unsafe { *flux.get().add(2 * p.pipe + idx(p.end)) = f };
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
                let c = &self.sys.turbos[*turbo].compressor;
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
                let r = network::turbine_between(gas, t, end(a), end(b), self.turbos[*turbo].omega);
                out.power = -r.power;
                out.torque = r.torque;
                put(a, r.into_a);
                put(b, r.into_b);
            }
            DuctLink::Valve { a, b, diameter, cd, sense, reference, threshold, span } => {
                let read = |s: &Sense| match s {
                    Sense::Port(p) => end(p).p,
                    Sense::Volume(v) => self.vol_state[*v].p,
                };
                let p_ref = reference.as_ref().map(read).unwrap_or(self.p_amb);
                let open = ((read(sense) - p_ref - threshold) / span).clamp(0.0, 1.0);
                out.state = open;
                let cd_area = recovered_area(open * cd * std::f64::consts::PI * diameter * diameter / 4.0, end(a).area.min(end(b).area));
                let (fa, fb) = if cd_area > 0.0 { network::orifice_between_hinted(gas, cd_area, end(a), end(b), &mut out.hint) } else { (network::closed_end(end(a)), network::closed_end(end(b))) };
                put(a, fa);
                put(b, fb);
            }
            DuctLink::Throttle { a, b, .. } => {
                let th = self.throttles[li].as_ref().expect("throttle link has a Throttle");
                let x = self.idle + (1.0 - self.idle) * self.throttle.clamp(0.0, 1.0);
                let opening = th.closed_angle + x * (std::f64::consts::FRAC_PI_2 - th.closed_angle);
                let cd_area = recovered_area(th.cd(opening) * th.area(opening), end(a).area.min(end(b).area));
                let (fa, fb) = network::orifice_between_hinted(gas, cd_area, end(a), end(b), &mut out.hint);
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

    /// Perforated sections between two pipes (serial: both pipes receive lateral sources).
    fn perforate_pipe_pairs(&self, pipes: &mut [Pipe], dt: f64) {
        for pf in &self.sys.perforates {
            let PerforateTarget::Pipe(o) = pf.target else { continue };
            let r = Self::perforated_cells(&pipes[pf.pipe], pf.range);
            let n = r.len().min(pipes[o].n_cells());
            let r = r.start..r.start + n;
            let (pa, pb) = if pf.pipe < o {
                let (l, h) = pipes.split_at_mut(o);
                (&mut l[pf.pipe], &mut h[0])
            } else {
                let (l, h) = pipes.split_at_mut(pf.pipe);
                (&mut h[0], &mut l[o])
            };
            network::perforate_between(&pf.perforate, pa, r, pb, 0..n, false, dt);
        }
    }

    /// Computes all boundary fluxes (valve fluxes given per cylinder, into the pipe) and advances
    /// pipes and volumes by `dt`: [`DuctRuntime::begin_step`], every [`DuctRuntime::job`], then
    /// [`DuctRuntime::finish_step`].
    pub fn step(&mut self, gas: &GasModel, dt: f64, valve_flux: &[[FaceFlux; 2]]) {
        let st = self.begin_step();
        let this = &*self;
        this.run_items(this.jobs(), &[], &|j| this.job(&st, j, gas, dt));
        self.finish_step(st, gas, dt, valve_flux, None, (0, &|_| {}));
    }

    /// Starts a step: takes the work buffers out of the runtime (the frozen end and volume states
    /// of [`DuctRuntime::snapshot`] stay readable).
    pub fn begin_step(&mut self) -> DuctStep {
        let mut flux = std::mem::take(&mut self.flux);
        let pipes = std::mem::take(&mut self.pipes);
        let mut link_out = std::mem::take(&mut self.link_out);
        let mut perf_out = std::mem::take(&mut self.perf_out);
        let mut warm = std::mem::take(&mut self.warm);
        let flames = std::mem::take(&mut self.flames);
        DuctStep {
            flames,
            flux_ptr: FluxPtr(flux.as_mut_ptr() as *mut FaceFlux),
            link_ptr: LinkOutPtr(link_out.as_mut_ptr()),
            perf_ptr: PerfPtr(perf_out.as_mut_ptr()),
            warm_ptr: SharedMut::new(&mut warm),
            warm,
            flux,
            pipes,
            link_out,
            perf_out,
        }
    }

    /// Number of independent jobs of the first phase of a step (links and perforated sections).
    pub fn jobs(&self) -> usize {
        self.link_jobs.len()
    }

    /// Job `j` of the first phase (any order, any thread): the fluxes of one link or of four similar
    /// ones from the frozen states, or the lateral sources of four perforated cells. Valve links are
    /// filled in by [`DuctRuntime::finish_step`].
    pub fn job(&self, st: &DuctStep, j: usize, gas: &GasModel, dt: f64) {
        // SAFETY: job `j` owns `warm[j]`, the outputs of its links or cells and the flux entries of their
        // ports: each link, cell and pipe end belongs to one job.
        let put = |p: PortRef, f: FaceFlux| unsafe { *st.flux_ptr.get().add(2 * p.pipe + idx(p.end)) = f };
        let warm = unsafe { st.warm_ptr.get(j) };
        match &self.link_jobs[j] {
            LinkJob::Single(k) => time(Slot::LinkOther, || {
                // SAFETY: as above.
                let slot = unsafe { &mut *st.link_ptr.get().add(*k) };
                *slot = self.link_flux(gas, *k, st.flux_ptr, slot, warm, dt);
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
                    unsafe { (*st.link_ptr.get().add(link[i])).volume = FaceFlux::zero().axpy(-1.0, &f[i]) };
                }
            }),
            LinkJob::Perforated { section, at } => time(Slot::Perforate, || {
                let pf = &self.sys.perforates[*section];
                let PerforateTarget::Volume(v) = pf.target else { return };
                let pipe = &st.pipes[pf.pipe];
                let vs = network::volume_as_cell(&self.vol_state[v], self.volumes[v].mass(), self.perf_count[*section]);
                let cells = at.map(|j| pipe.cell_state(self.perf_cells[j].1));
                let out = batch::perforated_cells(&pf.perforate, &cells.each_ref(), pipe.dx(), &self.vol_state[v], &vs, dt, warm);
                for (&j, o) in at.iter().zip(&out) {
                    // SAFETY: as above.
                    unsafe { *st.perf_ptr.get().add(j) = *o };
                }
            }),
        }
    }

    /// Ends a step: valve fluxes, pipe steps with their new end states (in parallel), then the volumes
    /// and boundary sums, accumulated serially in link order so that the result does not depend on
    /// the thread count.
    ///
    /// `extra = (n, f)`: `f(i)` for `i` in `0..n` runs in the same parallel pass as the pipe steps
    /// (independent work of the caller, e.g. the cylinders' thermodynamic state).
    pub fn finish_step(
        &mut self,
        st: DuctStep,
        gas: &GasModel,
        dt: f64,
        valve_flux: &[[FaceFlux; 2]],
        coupling: Option<&[ValveCoupling]>,
        extra: (usize, &(dyn Fn(usize) + Sync)),
    ) {
        let mut mark = Mark::start();
        let DuctStep { mut flux, mut pipes, mut flames, link_out, perf_out, warm, .. } = st;
        self.warm = warm;
        // Lateral sources of the perforated sections, applied in a fixed order.
        for (&(k, i), (src, _)) in self.perf_cells.iter().zip(&perf_out) {
            pipes[self.sys.perforates[k].pipe].add_lateral(i, src);
        }
        self.perforate_pipe_pairs(&mut pipes, dt);
        for link in &self.sys.links {
            if let DuctLink::Valves { cylinder, kind, port } = link {
                flux[port.pipe][idx(port.end)] = valve_flux[*cylinder][matches!(kind, ValveKind::Exhaust) as usize];
            }
        }
        let mut ends = std::mem::take(&mut self.ends);
        let mut means = std::mem::take(&mut self.valve_flux_mean);
        for (m, v) in means.iter_mut().zip(valve_flux) {
            *m = *v;
        }
        {
            mark.lap(Slot::DuctBefore);
            let pipes_ptr = PipesPtr(pipes.as_mut_ptr());
            let flames_ptr = SharedMut::new(&mut flames);
            let limits = self.flame_limits;
            let ends_ptr = EndsPtr(ends.as_mut_ptr());
            let means_ptr = SharedMut::new(&mut means);
            let mut groups = std::mem::take(&mut self.groups);
            let groups_ptr = SharedMut::new(&mut groups);
            let n_groups = groups.len();
            let valve_end_of = &self.valve_end_of;
            let flux = &flux;
            let (n_extra, f_extra) = extra;
            // The volumes do not depend on the pipe steps either: their net fluxes (summed in link order),
            // their combustion and their new state are one more item.
            let mut vols = (std::mem::take(&mut self.volumes), std::mem::take(&mut self.volume_flames), std::mem::take(&mut self.vol_net), std::mem::take(&mut self.vol_state));
            let n_vol = usize::from(!vols.0.is_empty());
            let vols_ptr = SharedMut::new(std::slice::from_mut(&mut vols));
            let step_volumes = || {
                // SAFETY: run by one item only.
                let (volumes, flames, net, state) = unsafe { vols_ptr.get(0) };
                net.fill(FaceFlux::zero());
                for (link, out) in self.sys.links.iter().zip(&link_out) {
                    if let DuctLink::Volume { volume, .. } = link {
                        net[*volume] = net[*volume].axpy(1.0, &out.volume);
                    }
                }
                for (&(k, _), (_, f)) in self.perf_cells.iter().zip(&perf_out) {
                    if let PerforateTarget::Volume(v) = self.sys.perforates[k].target {
                        net[v] = net[v].axpy(1.0, f);
                    }
                }
                state.clear();
                for ((v, vf), f) in volumes.iter_mut().zip(flames.iter_mut()).zip(net.iter()) {
                    v.apply(dt, f);
                    if let Some(lim) = limits {
                        vf.step(v, gas, dt, lim);
                    }
                    state.push(v.state(gas));
                }
            };
            // A pipe that needs CFL sub-steps, with its valve faces re-solved at each of them.
            let alone = |i: usize, p: &mut Pipe| match (coupling, valve_end_of[i]) {
                (Some(cp), [l, r]) if l.is_some() || r.is_some() => {
                    let (mut acc_l, mut acc_r) = ((FaceFlux::zero(), false), (FaceFlux::zero(), false));
                    {
                        let mut rule_l = l.map(|(c, side)| valve_rule(&cp[c], side, gas, &mut acc_l));
                        let mut rule_r = r.map(|(c, side)| valve_rule(&cp[c], side, gas, &mut acc_r));
                        let lb = match rule_l.as_mut() {
                            Some(rule) => Boundary::PerSubstep { held: flux[i][0], rule },
                            None => Boundary::Fixed(flux[i][0]),
                        };
                        let rb = match rule_r.as_mut() {
                            Some(rule) => Boundary::PerSubstep { held: flux[i][1], rule },
                            None => Boundary::Fixed(flux[i][1]),
                        };
                        p.step_with(gas, dt, lb, rb);
                    }
                    for (end, acc) in [(l, acc_l), (r, acc_r)] {
                        if let (Some((c, side)), (sum, true)) = (end, acc) {
                            // SAFETY: each valve port end belongs to one pipe, so to one item.
                            unsafe { means_ptr.get(c)[side] = sum.scaled(1.0 / dt) };
                        }
                    }
                }
                _ => p.step(gas, dt, &flux[i][0], &flux[i][1]),
            };
            self.run_items(n_groups + n_vol + n_extra, &self.home_pipes, &|j| {
                if j >= n_groups + n_vol {
                    f_extra(j - n_groups - n_vol);
                    return;
                }
                if j >= n_groups {
                    step_volumes();
                    return;
                }
                // SAFETY: group `j` and its pipes, flames and end states belong to this item only (each
                // pipe is in one group); `run_items` returns after every item is done.
                let group = unsafe { groups_ptr.get(j) };
                let members: [usize; MAX_GROUP] = std::array::from_fn(|k| *group.members().get(k).unwrap_or(&usize::MAX));
                let members = &members[..group.members().len()];
                let mut refs: [Option<&mut Pipe>; MAX_GROUP] = std::array::from_fn(|k| members.get(k).map(|&i| unsafe { &mut *pipes_ptr.get().add(i) }));
                let faces: [[FaceFlux; 2]; MAX_GROUP] = std::array::from_fn(|k| members.get(k).map_or([FaceFlux::zero(); 2], |&i| flux[i]));
                group.step(&mut refs[..members.len()], &faces, gas, dt, &mut |k, p| alone(members[k], p));
                for (&i, p) in members.iter().zip(refs.iter_mut().flatten()) {
                    if let Some(lim) = limits {
                        // SAFETY: as above.
                        time(Slot::DuctFlames, || unsafe { flames_ptr.get(i).step(p, gas, dt, lim) });
                    }
                    time(Slot::PipeEnds, || unsafe { *ends_ptr.get().add(i) = [p.end_state(End::Left), p.end_state(End::Right)] });
                }
            });
            self.groups = groups;
            (self.volumes, self.volume_flames, self.vol_net, self.vol_state) = vols;
        }
        mark = Mark::start();
        self.valve_flux_mean = means;
        let mut mouth = 0;
        for (link, out) in self.sys.links.iter().zip(&link_out) {
            if let DuctLink::Open { .. } = link {
                let f = &out.boundary;
                self.mouth_flow[mouth] = -f.mass;
                mouth += 1;
                for k in 0..3 {
                    self.boundary_mass[k] += f.species[k] * dt;
                }
                self.boundary_energy += f.energy * dt;
            }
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
        for (li, l) in self.sys.links.iter().enumerate() {
            if matches!(l, DuctLink::Valve { .. }) {
                self.valve_opening[li] = link_out[li].state;
            }
        }
        if let Some(lim) = self.flame_limits {
            // Fronts that left a pipe, in pipe order (deterministic).
            for i in 0..pipes.len() {
                let exits = std::mem::take(&mut flames[i].exits);
                for &end in &exits {
                    self.pass_front(&mut pipes, &mut flames, PortRef { pipe: i, end }, gas, lim);
                }
                flames[i].exits = exits;
            }
        }
        self.flames = flames;
        self.flux = flux;
        self.pipes = pipes;
        self.link_out = link_out;
        self.perf_out = perf_out;
        self.ends = ends;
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
        self.plan_homes();
    }

    /// Computes the interior face fluxes of the pipes in double precision (`true`) or in single precision
    /// (see `pipe::faces`: the state and its update are in double precision in both cases).
    pub fn set_double_precision(&mut self, double: bool) {
        self.groups = PipeGroup::plan(&self.pipes, double);
        self.plan_homes();
    }

    /// Number of participants stepping the ducts (1 = serial).
    pub fn threads(&self) -> usize {
        self.pool.threads.max(1)
    }

    /// Runs `f(i)` for every `i` in `0..n` on the worker pool (serially without one), item `i` preferably
    /// on participant `home[i]` (item modulo the participants past the end of `home`; see
    /// [`StepPool::run_homed`]). Items must be independent; each writes only its own outputs, so the result
    /// does not depend on which thread ran it.
    pub fn run_items(&self, n: usize, home: &[usize], f: &(dyn Fn(usize) + Sync)) {
        match self.pool.get() {
            Some(pool) if n > 1 => {
                let all = pool.participants();
                pool.run_homed(n, &|i| home.get(i).copied().unwrap_or(i % all), f);
            }
            _ => (0..n).for_each(f),
        }
    }

    /// Shares the items of the two duct phases out between the participants, by decreasing cost to the
    /// least loaded one. The costs (ns) are measured on a Ryzen 5 5600X; they only affect the speed.
    fn plan_homes(&mut self) {
        let threads = self.threads();
        let cylinders = self.valve_port.len();
        let home = |costs: &[usize]| {
            let mut home = vec![0; costs.len()];
            for (t, items) in balance(costs, threads).into_iter().enumerate() {
                items.into_iter().for_each(|i| home[i] = t);
            }
            home
        };
        // First phase: cylinder derivatives, then the link jobs.
        let link = self.link_jobs.iter().map(|j| match j {
            LinkJob::Single(_) => 300,
            LinkJob::Junctions(_) => 160,
            LinkJob::Volumes { .. } | LinkJob::Perforated { .. } => 200,
        });
        self.home_links = home(&std::iter::repeat_n(450, cylinders).chain(link).collect::<Vec<_>>());
        // Second phase: pipe groups, the volumes, then the (cheap) cylinder states on the participants that
        // hold the cylinders.
        let groups = self.groups.iter().map(|g| g.members().iter().map(|&i| 60 + 45 * self.pipes[i].n_cells().next_multiple_of(4)).sum());
        let volumes = (!self.volumes.is_empty()).then_some(100 * self.volumes.len());
        self.home_pipes = home(&groups.chain(volumes).collect::<Vec<_>>());
        self.home_pipes.extend_from_slice(&self.home_links[..cylinders]);
    }

    /// Preferred participant of the items of the first phase (cylinders, then [`DuctRuntime::jobs`]).
    pub fn home_links(&self) -> &[usize] {
        &self.home_links
    }

    /// Advances the pipe walls (except head ports, owned by the engine) by `dt`.
    pub fn step_walls(&mut self, dt: f64) {
        let ptr = PipesPtr(self.pipes.as_mut_ptr());
        let order = &self.pipe_order;
        self.run_items(order.len(), &[], &|j| {
            // SAFETY: one pipe per item (`pipe_order` is a permutation); `run_items` returns after
            // every item, while `self.pipes` is mutably borrowed.
            unsafe { (*ptr.get().add(order[j])).step_walls(dt) };
        });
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
        self.pipes.iter().map(Pipe::mass).sum::<f64>() + self.volumes.iter().map(Volume0D::mass).sum::<f64>()
    }

    /// Total gas energy (absolute, kinetic included) in pipes and volumes, J.
    pub fn gas_energy(&self) -> f64 {
        self.pipes.iter().map(Pipe::energy).sum::<f64>() + self.volumes.iter().map(Volume0D::energy).sum::<f64>()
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
