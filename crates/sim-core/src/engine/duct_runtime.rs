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

use super::ducts::{DuctFriction, DuctHeat, DuctLink, DuctSystem, PortRef};
use crate::flow::face::{End, EndState, FaceFlux, VolumeState};
use crate::flow::valve::ValveKind;
use crate::network::{self, OpenEnd, Throttle, Volume0D};
use crate::pipe::{ExternalConvection, FrictionModel, Pipe, PipeSpec, PipeWallSpec, WallHeatModel};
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
    /// Open ends (sound sources), in link order.
    pub mouths: Vec<Mouth>,
    /// Mass flow out of the ducts at each mouth during the last step, kg/s.
    pub mouth_flow: Vec<f64>,
    /// Throttle opening, 0..1.
    pub throttle: f64,
    /// Opening left by the idle stop when the throttle is released, 0..1.
    pub idle: f64,
    /// Cumulative lump masses that entered through the open ends, kg.
    pub boundary_mass: Composition,
    /// Cumulative energy that entered through the open ends, J.
    pub boundary_energy: f64,
    ends: Vec<[EndState; 2]>,
    flux: Vec<[FaceFlux; 2]>,
    vol_state: Vec<VolumeState>,
    vol_net: Vec<FaceFlux>,
    open: Vec<Option<OpenEnd>>,
    throttles: Vec<Option<Throttle>>,
    jbuf: Vec<EndState>,
    jout: Vec<FaceFlux>,
}

impl DuctRuntime {
    /// Builds the ducts at rest at ambient pressure; intake-side gas is the fresh mixture
    /// `y_fresh`, exhaust-side gas the burned mixture `y_burned`.
    pub fn new(sys: DuctSystem, gas: &GasModel, p_amb: f64, t_amb: f64, y_fresh: Composition, y_burned: Composition, y_air: Composition) -> Self {
        let side = Self::sides(&sys);
        let n_cyl = sys.links.iter().filter_map(|l| if let DuctLink::Valves { cylinder, .. } = l { Some(cylinder + 1) } else { None }).max().unwrap_or(0);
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
        let volumes: Vec<Volume0D> =
            sys.volumes.iter().map(|v| Volume0D::new(gas, v.volume, p_amb, v.initial_temperature, y_fresh)).collect();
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
            valve_port,
            mouths,
            throttle: 1.0,
            idle: 0.0,
            boundary_mass: [0.0; 3],
            boundary_energy: 0.0,
            open,
            throttles,
            jbuf: Vec::with_capacity(8),
            jout: Vec::with_capacity(8),
        };
        rt.snapshot(gas);
        rt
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
                DuctLink::Throttle { a, b, .. } | DuctLink::Orifice { a, b, .. } => groups.push(vec![a.pipe, b.pipe]),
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

    /// Freezes pipe end states and volume states for the coming step.
    pub fn snapshot(&mut self, gas: &GasModel) {
        for (e, p) in self.ends.iter_mut().zip(&self.pipes) {
            *e = [p.end_state(End::Left), p.end_state(End::Right)];
        }
        self.vol_state.clear();
        for v in &mut self.volumes {
            self.vol_state.push(v.state(gas));
        }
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

    /// Computes all boundary fluxes (valve fluxes given per cylinder, into the pipe) and advances
    /// pipes and volumes by `dt`.
    pub fn step(&mut self, gas: &GasModel, dt: f64, valve_flux: &[[FaceFlux; 2]]) {
        for f in &mut self.vol_net {
            *f = FaceFlux::zero();
        }
        let mut mouth = 0;
        for (li, link) in self.sys.links.iter().enumerate() {
            match link {
                DuctLink::Valves { cylinder, kind, port } => {
                    self.flux[port.pipe][idx(port.end)] = valve_flux[*cylinder][matches!(kind, ValveKind::Exhaust) as usize];
                }
                DuctLink::Open { port, .. } => {
                    let e = &self.ends[port.pipe][idx(port.end)];
                    let f = self.open[li].as_ref().expect("open link has an OpenEnd").flux(gas, e);
                    self.mouth_flow[mouth] = -f.mass;
                    mouth += 1;
                    for k in 0..3 {
                        self.boundary_mass[k] += f.species[k] * dt;
                    }
                    self.boundary_energy += f.energy * dt;
                    self.flux[port.pipe][idx(port.end)] = f;
                }
                DuctLink::Closed { port } => {
                    self.flux[port.pipe][idx(port.end)] = network::closed_end(&self.ends[port.pipe][idx(port.end)]);
                }
                DuctLink::Junction { ports } => {
                    self.jbuf.clear();
                    self.jbuf.extend(ports.iter().map(|p| self.ends[p.pipe][idx(p.end)]));
                    self.jout.clear();
                    self.jout.resize(ports.len(), FaceFlux::zero());
                    network::junction_fluxes(gas, &self.jbuf, &mut self.jout);
                    for (p, f) in ports.iter().zip(&self.jout) {
                        self.flux[p.pipe][idx(p.end)] = *f;
                    }
                }
                DuctLink::Volume { volume, port, loss } => {
                    let e = &self.ends[port.pipe][idx(port.end)];
                    let f = network::volume_pipe_flux(gas, &self.vol_state[*volume], e, *loss);
                    self.vol_net[*volume] = self.vol_net[*volume].axpy(-1.0, &f);
                    self.flux[port.pipe][idx(port.end)] = f;
                }
                DuctLink::Orifice { a, b, diameter, cd } => {
                    let (ea, eb) = (&self.ends[a.pipe][idx(a.end)], &self.ends[b.pipe][idx(b.end)]);
                    let cd_area = recovered_area(cd * std::f64::consts::PI * diameter * diameter / 4.0, ea.area.min(eb.area));
                    let (fa, fb) = network::orifice_between(gas, cd_area, &self.ends[a.pipe][idx(a.end)], &self.ends[b.pipe][idx(b.end)]);
                    self.flux[a.pipe][idx(a.end)] = fa;
                    self.flux[b.pipe][idx(b.end)] = fb;
                }
                DuctLink::Throttle { a, b, .. } => {
                    let th = self.throttles[li].as_ref().expect("throttle link has a Throttle");
                    let x = self.idle + (1.0 - self.idle) * self.throttle.clamp(0.0, 1.0);
                    let opening = th.closed_angle + x * (std::f64::consts::FRAC_PI_2 - th.closed_angle);
                    let (ea, eb) = (&self.ends[a.pipe][idx(a.end)], &self.ends[b.pipe][idx(b.end)]);
                    let cd_area = recovered_area(th.cd(opening) * th.area(opening), ea.area.min(eb.area));
                    let (fa, fb) = network::orifice_between(gas, cd_area, &self.ends[a.pipe][idx(a.end)], &self.ends[b.pipe][idx(b.end)]);
                    self.flux[a.pipe][idx(a.end)] = fa;
                    self.flux[b.pipe][idx(b.end)] = fb;
                }
            }
        }
        for (p, f) in self.pipes.iter_mut().zip(&self.flux) {
            p.step(gas, dt, &f[0], &f[1]);
        }
        for (v, f) in self.volumes.iter_mut().zip(&self.vol_net) {
            v.apply(dt, f);
        }
    }

    /// Advances the pipe walls (except head ports, owned by the engine) by `dt`.
    pub fn step_walls(&mut self, dt: f64) {
        for p in &mut self.pipes {
            p.step_walls(dt);
        }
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

    /// Energy stored in the pipe walls plus heat lost to ambient and heat not yet applied, J.
    /// For head ports only the heat not yet taken by the engine counts (their wall belongs to the
    /// engine thermal model).
    pub fn wall_side_energy(&self) -> f64 {
        self.pipes
            .iter()
            .zip(&self.sys.pipes)
            .map(|(p, d)| if d.head_port.is_some() { p.pending_wall_heat() } else { p.wall_energy() + p.heat_to_ambient() + p.pending_wall_heat() })
            .sum()
    }
}
