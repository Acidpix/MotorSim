//! [`SimModel`] adapter for the `sim-core` engine.

use crate::model::{AcousticFrame, DischargeSample, DischargeSource, Impact, ImpactKind, ModelCommand, MouthSample, ShellSource, SimModel, SourceLayout, TurboSample, TurboSource};
use sim_core::engine::duct_runtime::DuctSide;
use sim_core::engine::ducts::{DuctLink, PortRef};
use sim_core::engine::dyno::{DynoEnd, DynoRun};
use sim_core::engine::sim::{ImpactKind as CoreImpact, MouthState};
use sim_core::engine::snapshot::{EngineGeometry, EngineSnapshot};
use sim_core::engine::{EngineConfig, Engine, TracePoint};
use std::sync::Arc;
use sim_core::load::Load;
use sim_core::thermal::materials::Material;

/// Height of the cylinder head above the crankshaft centre, used as the structure-borne radiation
/// centre, m (order of magnitude for a 500 cc single) **[S]**.
const HEAD_HEIGHT: f64 = 0.25;

/// Parameter id selecting the cylinder shown in detail and traced (0-based), handled by the model.
pub const FOCUS_CYLINDER: &str = "focus_cylinder";

/// State published to the UI (about 60 times per second).
#[derive(Debug, Clone, PartialEq)]
pub struct EngineTelemetry {
    /// Instantaneous state.
    pub snapshot: EngineSnapshot,
    /// In-cylinder trace of the last completed cycle (shared, replaced once per cycle).
    pub trace: Arc<Vec<TracePoint>>,
    /// Simulation error that stopped the model, if any.
    pub error: Option<String>,
    /// Automatic power-dyno sequence, under way or finished.
    pub dyno: Option<DynoRun>,
}

/// The single-cylinder engine as a real-time model.
#[derive(Clone)]
pub struct EngineModel {
    /// The simulated engine.
    pub engine: Engine,
    mouths: Vec<MouthState>,
    /// Blow-off valves with a mouth: link and pipe end in front of the valve.
    vents: Vec<(usize, PortRef)>,
    /// Exhaust ducts of a two-stroke whose sheet metal is heard.
    shells: Vec<usize>,
    error: Option<String>,
    trace: Arc<Vec<TracePoint>>,
    trace_cycle: usize,
    dyno: Option<DynoRun>,
}

impl EngineModel {
    /// Builds the engine from a configuration, at rest, ignition on, crank free (no load).
    pub fn new(cfg: EngineConfig) -> Result<Self, String> {
        let mut engine = Engine::new(cfg, 0.0).map_err(|e| e.to_string())?;
        engine.load = Load::Free;
        Ok(Self::from_engine(engine))
    }

    /// Wraps an existing engine (e.g. warmed up and already running).
    pub fn from_engine(mut engine: Engine) -> Self {
        engine.record_trace = true;
        let vents = engine.ducts.as_ref().map_or(Vec::new(), |d| {
            let vent = |(i, l): (usize, &DuctLink)| if let DuctLink::Valve { a, .. } = l { d.sys.vent_mouth(i).map(|_| (i, *a)) } else { None };
            d.sys.links.iter().enumerate().filter_map(vent).collect()
        });
        let two_stroke = engine.cfg.two_stroke.is_some();
        let shells = engine.ducts.as_ref().filter(|_| two_stroke).map_or(Vec::new(), |d| {
            // The head port is cast, not sheet metal.
            (0..d.pipes.len()).filter(|&i| d.side[i] == DuctSide::Exhaust && d.sys.pipes[i].head_port.is_none()).collect()
        });
        EngineModel { engine, mouths: Vec::new(), vents, shells, error: None, trace: Arc::new(Vec::new()), trace_cycle: usize::MAX, dyno: None }
    }

    /// Automatic power-dyno sequence on an engine made ready by [`DynoRun::prepare`]. While it runs, the pedal belongs
    /// to it; another load or a changed setting interrupts it.
    pub fn on_dyno(mut engine: Engine) -> Self {
        let run = DynoRun::start(&mut engine);
        EngineModel { dyno: Some(run), ..Self::from_engine(engine) }
    }

    /// Whether `cmd` reaches the engine during a sequence, which it may interrupt.
    fn passes_dyno(&mut self, cmd: &ModelCommand) -> bool {
        let Some(run) = self.dyno.as_mut().filter(|r| r.is_running()) else { return true };
        match cmd {
            ModelCommand::Throttle(_) | ModelCommand::Starter(_) => false,
            // Without a spark the engine stalls, which the sequence sees.
            ModelCommand::Ignition(_) => true,
            ModelCommand::Param(id, _) if id == FOCUS_CYLINDER => true,
            _ => {
                run.finish(&mut self.engine, DynoEnd::Stopped);
                true
            }
        }
    }

    /// Static geometry for drawing.
    pub fn geometry(&self) -> EngineGeometry {
        self.engine.geometry()
    }
}

impl SimModel for EngineModel {
    type Telemetry = EngineTelemetry;

    fn telemetry(&self) -> EngineTelemetry {
        EngineTelemetry { snapshot: self.engine.snapshot(), trace: self.trace.clone(), error: self.error.clone(), dyno: self.dyno.clone() }
    }

    fn dt(&self) -> f64 {
        self.engine.dt()
    }

    fn layout(&self) -> SourceLayout {
        let (mouths, _) = self.engine.mouths();
        // Compressor noise and recirculated gas leave through the intake: heard at the first intake mouth.
        let intake = mouths.iter().find(|m| m.track == "intake").or(mouths.first()).map(|m| m.position).unwrap_or([0.0; 3]);
        let sys = self.engine.ducts.as_ref().map(|d| &d.sys);
        // The ducts have no coordinates: heard half way between the engine and the exhaust outlet **[S]**.
        let outlet = mouths.iter().find(|m| m.track == "exhaust").or(mouths.first()).map(|m| m.position).unwrap_or([0.0; 3]);
        let shell_position = [0.5 * outlet[0], 0.5 * outlet[1], 0.5 * (outlet[2] + HEAD_HEIGHT)];
        SourceLayout {
            shells: sys.map_or(Vec::new(), |s| {
                let source = |&i: &usize| {
                    let p = &s.pipes[i];
                    // Young's modulus of each wall metal, Pa (Incropera materials, handbook values) **[S]**.
                    let young = match p.wall {
                        Material::CastIron => 110.0e9,
                        Material::AluminiumAlloy => 70.0e9,
                        Material::CarbonSteel => 205.0e9,
                        Material::StainlessSteel => 193.0e9,
                    };
                    ShellSource { length: p.length, diameter_left: p.d_left, diameter_right: p.d_right, thickness: p.wall_thickness, young, density: p.wall.density().si(), position: shell_position }
                };
                self.shells.iter().map(source).collect()
            }),
            mouths: mouths.iter().map(|m| (m.track.clone(), m.position)).collect(),
            cylinders: {
                // Head of each cylinder: along the crankshaft (x), tilted by half the bank angle
                // on each side for V and flat engines.
                let g = self.engine.geometry();
                g.cylinders
                    .iter()
                    .map(|c| {
                        let tilt = if g.bank_angle > 0.0 { (if c.bank == 0 { -0.5 } else { 0.5 }) * g.bank_angle } else { 0.0 };
                        [c.axial, HEAD_HEIGHT * tilt.sin(), HEAD_HEIGHT * tilt.cos()]
                    })
                    .collect()
            },
            bores: vec![self.engine.cfg.kin.bore.si(); self.engine.n_cylinders()],
            turbos: sys.map_or(Vec::new(), |s| {
                let source = |c: &sim_core::network::Compressor| TurboSource { blades: c.blades, tip_diameter: c.tip_diameter, inducer_diameter: c.inducer_diameter, position: intake };
                s.turbos.iter().map(|t| source(&t.compressor)).collect()
            }),
            discharges: sys.map_or(Vec::new(), |s| {
                let source = |&(li, _): &(usize, PortRef)| match &s.links[li] {
                    DuctLink::Valve { b, diameter, .. } => {
                        s.vent_mouth(li).map(|mouth| DischargeSource { mouth, diameter: *diameter, outlet_length: s.pipes[b.pipe].length, intake })
                    }
                    _ => None,
                };
                self.vents.iter().filter_map(source).collect()
            }),
        }
    }

    fn step(&mut self, frame: &mut AcousticFrame) {
        frame.impacts.clear();
        if self.error.is_none() {
            if let Err(err) = self.engine.step() {
                self.error = Some(err.to_string());
            } else if let Some(run) = &mut self.dyno {
                run.step(&mut self.engine);
            }
        }
        let stopped = self.error.is_some();
        self.engine.mouth_states(&mut self.mouths);
        frame.mouths.resize(self.mouths.len(), MouthSample::default());
        for (f, m) in frame.mouths.iter_mut().zip(&self.mouths) {
            *f = if stopped {
                MouthSample::default()
            } else {
                MouthSample { mdot_out: m.mdot_out, velocity: m.velocity, density: m.density, temperature: m.temperature, diameter: m.diameter }
            };
        }
        let n = self.engine.n_cylinders();
        frame.cylinder_pressure.resize(n, 0.0);
        for (c, p) in frame.cylinder_pressure.iter_mut().enumerate() {
            *p = if stopped { sim_core::units::P_STD.0 } else { self.engine.cylinder_thermo(c).p };
        }
        if !stopped {
            for i in &self.engine.impacts {
                frame.impacts.push(Impact {
                    kind: match i.kind {
                        CoreImpact::ValveSeat => ImpactKind::ValveSeat,
                        CoreImpact::PistonSlap => ImpactKind::PistonSlap,
                    },
                    cylinder: i.cylinder,
                    mass: i.mass,
                    velocity: i.velocity,
                    // Events are detected at the end of the step **[S]** (sub-step timing not resolved).
                    fraction: 0.5,
                });
            }
        }
        // A stopped simulation is a still engine: a kept speed would hold its tones forever.
        frame.omega = if stopped { 0.0 } else { self.engine.omega() };
        frame.turbos.clear();
        if let Some(d) = self.engine.ducts.as_ref() {
            frame.turbos.extend(d.turbos.iter().map(|t| {
                if stopped { TurboSample::default() } else { TurboSample { omega: t.omega, mdot: t.mdot_compressor, pressure_ratio: t.pressure_ratio } }
            }));
        }
        frame.discharges.clear();
        if let Some(d) = self.engine.ducts.as_ref() {
            frame.discharges.extend(self.vents.iter().map(|&(li, port)| match &d.sys.links[li] {
                DuctLink::Valve { discharge, .. } if !stopped => {
                    let gas = d.end(port);
                    DischargeSample { kind: *discharge, opening: d.valve_opening[li], pressure: gas.p, temperature: gas.t }
                }
                _ => DischargeSample::default(),
            }));
        }
        frame.shell_pressure.clear();
        if let Some(d) = self.engine.ducts.as_ref().filter(|_| !stopped) {
            frame.shell_pressure.extend(self.shells.iter().map(|&i| d.pipes[i].cell(d.pipes[i].n_cells() / 2).p));
        }
        if self.engine.cycles != self.trace_cycle {
            self.trace_cycle = self.engine.cycles;
            self.trace = self.engine.last_trace.clone();
        }
    }

    fn command(&mut self, cmd: &ModelCommand) {
        if !self.passes_dyno(cmd) {
            return;
        }
        let e = &mut self.engine;
        match cmd {
            ModelCommand::StopDyno => {} // done by `passes_dyno`
            ModelCommand::Throttle(x) => {
                if let Some(d) = &mut e.ducts {
                    d.throttle = x.clamp(0.0, 1.0);
                }
            }
            ModelCommand::Advance(a) => e.cfg.advance = *a,
            ModelCommand::Starter(on) => e.starter.engaged = *on,
            ModelCommand::Ignition(on) => e.ignition = *on,
            ModelCommand::HoldSpeed(Some(w)) => e.set_speed(*w),
            ModelCommand::HoldSpeed(None) => e.load = Load::Free,
            ModelCommand::Load(new) => {
                let mut new = *new;
                if let (Load::Vehicle(d), Load::Vehicle(old)) = (&mut new, &e.load) {
                    d.resume(old);
                }
                e.load = new;
            }
            ModelCommand::Ecu(c) => {
                if c.check().is_ok() {
                    e.cfg.ecu = (**c).clone();
                }
            }
            ModelCommand::EcuLearned(m) => e.ecu.reset(m.clone()),
            ModelCommand::Param(id, v) if id == FOCUS_CYLINDER => {
                e.trace_cylinder = (v.max(0.0) as usize).min(e.n_cylinders() - 1);
            }
            ModelCommand::Param(id, v) => {
                // Hot parameters of the registry (`sim_core::params`); others need a rebuild by the UI.
                sim_core::params::apply_hot(e, id, *v);
            }
        }
    }

    fn crank_angle(&self) -> f64 {
        self.engine.theta()
    }

    fn cycle_angle(&self) -> f64 {
        self.engine.cycle_angle()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim_core::engine::dyno::DynoPhase;

    #[test]
    fn a_stopped_simulation_sends_a_still_engine() {
        let cfg = EngineConfig::load(concat!(env!("CARGO_MANIFEST_DIR"), "/../../presets/single_cylinder_4t_si_ducts.toml")).unwrap();
        let mut m = EngineModel::from_engine(Engine::new(cfg, 300.0).unwrap());
        let mut f = AcousticFrame::default();
        m.step(&mut f);
        assert!(f.omega != 0.0);
        m.error = Some("stopped".into());
        m.step(&mut f);
        assert_eq!(f.omega, 0.0);
        assert!(f.mouths.iter().all(|m| *m == MouthSample::default()));
    }

    /// The sequence keeps the pedal, publishes its points as they come, and gives way to another load.
    #[test]
    #[cfg_attr(debug_assertions, ignore)]
    fn dyno_sequence_keeps_the_pedal_and_can_be_interrupted() {
        let cfg = EngineConfig::load(concat!(env!("CARGO_MANIFEST_DIR"), "/../../presets/single_cylinder_4t_si_ducts.toml")).unwrap();
        let mut m = EngineModel::on_dyno(DynoRun::prepare(&cfg, &Default::default()).unwrap().unwrap());
        let mut f = AcousticFrame::default();
        let throttle = |m: &EngineModel| m.engine.ducts.as_ref().unwrap().throttle;
        m.command(&ModelCommand::Throttle(0.2));
        let mut seen = 0;
        while seen < 3 {
            m.step(&mut f);
            seen = m.telemetry().dyno.unwrap().points().len();
        }
        assert_eq!(throttle(&m), 1.0);
        let mut other = m.clone();
        m.command(&ModelCommand::StopDyno);
        let run = m.telemetry().dyno.unwrap();
        assert_eq!((run.phase(), run.points().len(), throttle(&m)), (DynoPhase::Finished(DynoEnd::Stopped), 3, 0.0));
        m.command(&ModelCommand::Throttle(0.2));
        assert_eq!(throttle(&m), 0.2);
        other.command(&ModelCommand::Load(Load::Brake { torque: 5.0 }));
        assert!(!other.telemetry().dyno.unwrap().is_running() && other.engine.load == Load::Brake { torque: 5.0 });
    }
}
