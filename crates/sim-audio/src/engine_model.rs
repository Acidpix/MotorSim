//! [`SimModel`] adapter for the `sim-core` single-cylinder engine.

use crate::model::{AcousticFrame, Impact, ImpactKind, ModelCommand, MouthSample, SimModel, SourceLayout};
use sim_core::engine::single_cylinder::{ImpactKind as CoreImpact, MouthState, CYCLE};
use sim_core::engine::{CycleResult, EngineConfig, SingleCylinderEngine};
use sim_core::load::Load;

/// Height of the cylinder head above the crankshaft centre, used as the structure-borne radiation
/// centre, m (order of magnitude for a 500 cc single) **[S]**.
const HEAD_HEIGHT: f64 = 0.25;

/// State published to the UI.
#[derive(Debug, Clone, PartialEq)]
pub struct EngineTelemetry {
    /// Simulated time, s.
    pub time: f64,
    /// Crank speed, rpm.
    pub rpm: f64,
    /// Crank angle relative to firing TDC, degrees.
    pub crank_angle_deg: f64,
    /// Cylinder pressure, Pa.
    pub cylinder_pressure: f64,
    /// Throttle command, 0..1.
    pub throttle: f64,
    /// Starter engaged.
    pub starter: bool,
    /// Battery terminal voltage, V.
    pub battery_voltage: f64,
    /// Ignition on.
    pub ignition: bool,
    /// Coolant temperature, K.
    pub coolant: f64,
    /// Oil temperature, K.
    pub oil: f64,
    /// Last completed cycle.
    pub last_cycle: Option<CycleResult>,
    /// Simulation error that stopped the model, if any.
    pub error: Option<String>,
}

/// The single-cylinder engine as a real-time model.
#[derive(Clone)]
pub struct EngineModel {
    /// The simulated engine.
    pub engine: SingleCylinderEngine,
    mouths: Vec<MouthState>,
    error: Option<String>,
}

impl EngineModel {
    /// Builds the engine from a configuration, at rest, ignition on, crank free (no load).
    pub fn new(cfg: EngineConfig) -> Result<Self, String> {
        let mut engine = SingleCylinderEngine::new(cfg, 0.0).map_err(|e| e.to_string())?;
        engine.load = Load::Free;
        Ok(EngineModel { engine, mouths: Vec::new(), error: None })
    }

    /// Wraps an existing engine (e.g. warmed up and already running).
    pub fn from_engine(engine: SingleCylinderEngine) -> Self {
        EngineModel { engine, mouths: Vec::new(), error: None }
    }
}

impl SimModel for EngineModel {
    type Telemetry = EngineTelemetry;

    fn telemetry(&self) -> EngineTelemetry {
        let e = &self.engine;
        EngineTelemetry {
            time: e.time(),
            rpm: e.omega() * 60.0 / std::f64::consts::TAU,
            crank_angle_deg: SingleCylinderEngine::angle_atdc_deg(e.theta()),
            cylinder_pressure: e.thermo().p,
            throttle: e.ducts.as_ref().map(|d| d.throttle).unwrap_or(1.0),
            starter: e.starter.engaged,
            battery_voltage: e.starter.terminal_voltage(e.omega()),
            ignition: e.ignition,
            coolant: e.walls.coolant_temperature(),
            oil: e.walls.oil_temperature(),
            last_cycle: e.last_cycle.clone(),
            error: self.error.clone(),
        }
    }

    fn dt(&self) -> f64 {
        self.engine.dt()
    }

    fn layout(&self) -> SourceLayout {
        let (mouths, _) = self.engine.mouths();
        SourceLayout {
            mouths: mouths.iter().map(|m| (m.track.clone(), m.position)).collect(),
            cylinders: vec![[0.0, 0.0, HEAD_HEIGHT]],
            bores: vec![self.engine.cfg.kin.bore.si()],
        }
    }

    fn step(&mut self, frame: &mut AcousticFrame) {
        frame.impacts.clear();
        if self.error.is_none() {
            if let Err(err) = self.engine.step() {
                self.error = Some(err.to_string());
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
        frame.cylinder_pressure.resize(1, 0.0);
        frame.cylinder_pressure[0] = if stopped { sim_core::units::P_STD.0 } else { self.engine.thermo().p };
        if !stopped {
            for i in &self.engine.impacts {
                frame.impacts.push(Impact {
                    kind: match i.kind {
                        CoreImpact::ValveSeat => ImpactKind::ValveSeat,
                        CoreImpact::PistonSlap => ImpactKind::PistonSlap,
                    },
                    cylinder: 0,
                    mass: i.mass,
                    velocity: i.velocity,
                    // Events are detected at the end of the step **[S]** (sub-step timing not resolved).
                    fraction: 0.5,
                });
            }
        }
        frame.omega = self.engine.omega();
    }

    fn command(&mut self, cmd: &ModelCommand) {
        let e = &mut self.engine;
        match cmd {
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
            ModelCommand::Param(name, v) => match name.as_str() {
                "battery_voltage" => e.starter.battery_voltage = *v,
                "starter_free_speed" => e.starter.free_speed = *v,
                "starter_stall_torque" => e.starter.stall_torque = *v,
                "idle_throttle" => {
                    if let Some(d) = &mut e.ducts {
                        d.idle = v.clamp(0.0, 1.0);
                    }
                }
                _ => {}
            },
        }
    }

    fn crank_angle(&self) -> f64 {
        self.engine.theta()
    }

    fn cycle_angle(&self) -> f64 {
        CYCLE
    }
}
