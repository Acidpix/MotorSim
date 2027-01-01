//! Engine control unit: injection and ignition maps, with a correction loop on lambda sensors
//! (architecture §36).
//!
//! The unit only knows what its sensors tell: engine speed, intake pressure and temperature, throttle
//! position, λ in the exhaust. The fuel mass per cylinder and cycle is the "speed-density" estimate
//!
//! `m_f = VE(N, load) · p V_d / (R_air T) / (λ_target AFR_st) · (1 + learned) · (1 + correction)`
//!
//! where `VE`, the volumetric efficiency referred to the intake manifold, is a calibration map. Off (the
//! default), the engine keeps its ideal control: injection from the exact air of the previous cycle,
//! advance from the speed alone.

pub mod calibrate;
pub mod map;
pub mod sensor;

pub use map::Map2;
pub use sensor::{ExhaustTap, IntakeTap, LAMBDA_MAX, gas_lambda, switching_voltage};

use crate::{t, tf};
use crate::engine::config::{CombustionKind, EngineConfig};
use crate::engine::duct_runtime::DuctRuntime;
use crate::engine::ducts::DuctLink;
use crate::fuel::FuelSystemKind;
use crate::preset::{PresetError, Table};
use crate::units::Dim;
use std::f64::consts::TAU;

const RPM: f64 = TAU / 60.0;

/// Load axis of the maps.
#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum LoadAxis {
    /// Intake manifold pressure, Pa.
    Pressure,
    /// Throttle opening, idle stop included, 0..1.
    Throttle,
}

/// Lambda sensor type.
#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum LambdaSensor {
    /// Wideband: measures λ.
    Wideband,
    /// Switching (zirconia): tells rich from lean around λ = 1 only.
    Switching,
}

/// Settings and maps of the control unit.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct EcuConfig {
    /// The maps drive the engine; otherwise the ideal control.
    pub enabled: bool,
    /// Load axis of the maps.
    pub load_axis: LoadAxis,
    /// Volumetric efficiency referred to the intake manifold (1 = the swept volume at manifold density).
    pub ve: Map2,
    /// Target λ.
    pub lambda: Map2,
    /// Spark advance, rad before TDC.
    pub advance: Map2,
    /// Learned fuel correction the engine starts with (0.05 = 5 % more fuel), on the axes of `ve`. The live
    /// one is in the engine: [`Ecu::learned`].
    pub learned: Map2,
    /// Correction from the lambda sensors.
    pub closed_loop: bool,
    /// Slow transfer of the correction into the learned map.
    pub learning: bool,
    /// Loop speed (1 normal; higher reacts faster and ends up oscillating).
    pub gain: f64,
    /// Largest correction, and largest learned value (fraction).
    pub limit: f64,
    /// Learning speed (1 normal).
    pub learning_rate: f64,
    /// Sensor type.
    pub sensor: LambdaSensor,
    /// First-order response time of the sensors, s **[SE]** (0.06 s by default: no data sheet value could be
    /// checked).
    pub sensor_time: f64,
    /// Time the heater needs from cold, s **[SE]** (15 s by default, not checked either).
    pub sensor_heating: f64,
    /// Real injector flow over the flow the unit was told (1 = exact): an error for the loop to find.
    pub injector_error: f64,
    /// Pipes to put the sensors in, by name (their place is found automatically in the other lines).
    pub sensor_pipes: Vec<String>,
    /// Speed between two columns of the maps, rad/s: for new columns, the existing ones may be elsewhere.
    #[serde(default = "default_speed_step")]
    pub speed_step: f64,
    /// Share of the full load between two rows of the maps (0.05 = 5 %): the rows of the load axis follow it.
    #[serde(default = "default_load_step")]
    pub load_step: f64,
}

/// Speed between two columns by default, rad/s.
pub const SPEED_STEP: f64 = 500.0 * RPM;

/// For engines saved before the step was kept.
fn default_speed_step() -> f64 {
    SPEED_STEP
}
/// Lowest speed of the maps, rpm: the engine hardly runs below.
const LOWEST: f64 = 500.0;

/// Highest speed the maps of an engine must know, rad/s: its limiter, 7000 rpm without one **[S]**.
pub fn map_top(cfg: &EngineConfig) -> f64 {
    if cfg.rev_limit.is_finite() { cfg.rev_limit } else { 7000.0 * RPM }
}

/// Least speed step (rad/s) for maps up to `top`: at most [`map::MAX_AXIS`] columns, and 100 rpm.
pub fn least_speed_step(top: f64) -> f64 {
    ((top / RPM / map::MAX_AXIS as f64 / 50.0).ceil() * 50.0).max(100.0) * RPM
}

/// Multiples of `step` from 500 rpm to the first one that covers `top`, rad/s.
pub fn regular_speeds(top: f64, step: f64) -> Vec<f64> {
    let step = (step.max(least_speed_step(top)) / RPM).round();
    let first = (LOWEST / step).ceil() as usize;
    let last = ((top / RPM / step - 1e-6).ceil() as usize).max(first + 1);
    (first..=last).map(|k| k as f64 * step * RPM).collect()
}

/// Share of the full load between two rows of the maps by default.
pub const LOAD_STEP: f64 = 0.05;

fn default_load_step() -> f64 {
    LOAD_STEP
}

/// Lowest row of the load axis: 20 kPa, or the closed throttle of the idle stop.
fn load_lowest(axis: LoadAxis) -> f64 {
    match axis {
        LoadAxis::Pressure => 20e3,
        LoadAxis::Throttle => 0.02,
    }
}

/// Highest load of the maps: the highest intake pressure (the ambient one, or the boost set by the wastegate, rounded
/// up to 5 kPa), or full throttle.
fn load_top(cfg: &EngineConfig, axis: LoadAxis) -> f64 {
    match axis {
        LoadAxis::Pressure => {
            let boost = cfg.ducts.as_ref().filter(|d| !d.turbos.is_empty()).map_or(0.0, |d| {
                d.links.iter().filter_map(|l| if let DuctLink::Valve { threshold, span, .. } = l { Some(threshold + span) } else { None }).fold(0.5e5, f64::max)
            });
            ((cfg.ambient_pressure + boost) / 5e3).ceil() * 5e3
        }
        LoadAxis::Throttle => 1.0,
    }
}

/// Rows of the load axis: the lowest, then every `step` (a share of the top) up to the top, which ends the axis.
pub fn regular_loads(lowest: f64, top: f64, step: f64) -> Vec<f64> {
    let step = step.clamp(0.01, 0.25) * top;
    let mut v = vec![lowest];
    for k in 1.. {
        let l = k as f64 * step;
        if l >= top - 1e-9 {
            v.push(top);
            break;
        }
        if l > lowest + 1e-9 {
            v.push(l);
        }
    }
    v
}

impl EcuConfig {
    /// Maps to start an engine with before any calibration: constant volumetric efficiency (0.85 **[S]**),
    /// λ = 1 enriched to 0.9 near full load **[S]**, and the advance of the ideal control.
    pub fn estimate(cfg: &EngineConfig, axis: LoadAxis) -> EcuConfig {
        let speeds = regular_speeds(map_top(cfg), cfg.ecu.speed_step);
        let loads = regular_loads(load_lowest(axis), load_top(cfg, axis), cfg.ecu.load_step);
        let full = match axis {
            LoadAxis::Pressure => 0.92 * cfg.ambient_pressure,
            LoadAxis::Throttle => 0.7,
        };
        EcuConfig {
            enabled: false,
            load_axis: axis,
            ve: Map2::from_fn(&speeds, &loads, |_, _| 0.85),
            lambda: Map2::from_fn(&speeds, &loads, |_, l| if l >= full { 0.9 } else { 1.0 }),
            advance: Map2::from_fn(&speeds, &loads, |s, _| cfg.effective_advance(s)),
            learned: Map2::from_fn(&speeds, &loads, |_, _| 0.0),
            closed_loop: true,
            learning: true,
            gain: 1.0,
            limit: 0.25,
            learning_rate: 1.0,
            sensor: LambdaSensor::Wideband,
            sensor_time: 0.06,
            sensor_heating: 15.0,
            injector_error: 1.0,
            sensor_pipes: Vec::new(),
            speed_step: cfg.ecu.speed_step,
            load_step: cfg.ecu.load_step,
        }
    }

    /// One-node maps, while a configuration is being built.
    pub(crate) fn placeholder() -> EcuConfig {
        let one = |v: f64| Map2::from_fn(&[0.0], &[0.0], |_, _| v);
        EcuConfig {
            enabled: false,
            load_axis: LoadAxis::Pressure,
            ve: one(1.0),
            lambda: one(1.0),
            advance: one(0.0),
            learned: one(0.0),
            closed_loop: false,
            learning: false,
            gain: 1.0,
            limit: 0.25,
            learning_rate: 1.0,
            sensor: LambdaSensor::Wideband,
            sensor_time: 0.06,
            sensor_heating: 15.0,
            injector_error: 1.0,
            sensor_pipes: Vec::new(),
            speed_step: SPEED_STEP,
            load_step: LOAD_STEP,
        }
    }

    /// Puts every map on other axes, along the same surfaces.
    pub fn set_axes(&mut self, speeds: &[f64], loads: &[f64]) {
        for m in [&mut self.ve, &mut self.lambda, &mut self.advance, &mut self.learned] {
            *m = m.resampled(speeds, loads);
        }
    }

    /// Regular columns every `step` (rad/s) up to `top`.
    pub fn set_speed_step(&mut self, step: f64, top: f64) {
        self.speed_step = step.max(least_speed_step(top));
        let loads = self.ve.loads().to_vec();
        self.set_axes(&regular_speeds(top, self.speed_step), &loads);
    }

    /// Rows of the load axis every `step` of the full load (0.05 = 5 %), the maps interpolated onto them.
    pub fn set_load_step(&mut self, cfg: &EngineConfig, step: f64) {
        self.load_step = step.clamp(0.01, 0.25);
        let loads = regular_loads(load_lowest(self.load_axis), load_top(cfg, self.load_axis), self.load_step);
        let speeds = self.ve.speeds().to_vec();
        self.set_axes(&speeds, &loads);
    }

    /// Brings the columns to an engine that turns up to `top` (rad/s): new ones at the end when they stop short, and
    /// those above that only repeat the last value removed. The surfaces do not change.
    pub fn fit_speeds(&mut self, top: f64) {
        let mut speeds = self.ve.speeds().to_vec();
        // Within a rounding of the file.
        let top = top - 0.6 * RPM;
        let repeats = |k: usize| {
            [&self.ve, &self.lambda, &self.advance, &self.learned].iter().all(|m| (0..m.loads().len()).all(|j| (m.values()[m.index(j, k)] - m.values()[m.index(j, k - 1)]).abs() < 1e-9))
        };
        while speeds.len() > 2 && speeds[speeds.len() - 2] >= top && repeats(speeds.len() - 1) {
            speeds.pop();
        }
        if speeds[speeds.len() - 1] < top {
            let step = self.speed_step.max(least_speed_step(top));
            let last = (speeds[speeds.len() - 1] / step + 1e-3).floor() as usize;
            speeds.extend((last + 1..).map(|k| k as f64 * step).take_while(|&w| w < top + step));
            if speeds.len() > map::MAX_AXIS {
                speeds = regular_speeds(top, step);
            }
        }
        if speeds != self.ve.speeds() {
            let loads = self.ve.loads().to_vec();
            self.set_axes(&speeds, &loads);
        }
    }

    /// Reads the `[ecu]` section over the estimate for `cfg`.
    pub fn from_table(t: &Table, cfg: &EngineConfig) -> Result<EcuConfig, PresetError> {
        // Without a plenum the intake pipe refills between two strokes: its mean pressure says little about what the
        // cylinder takes, and the throttle says more (as on engines with individual throttles).
        let plenum = cfg.ducts.as_ref().is_none_or(|d| !matches!(sensor::intake_tap(d), IntakeTap::Pipes(_)));
        let axis = match t.choice_or("ecu.load_axis", &["pressure", "throttle"], if plenum { "pressure" } else { "throttle" })?.as_str() {
            "throttle" => LoadAxis::Throttle,
            _ => LoadAxis::Pressure,
        };
        let mut e = EcuConfig::estimate(cfg, axis);
        if !t.has("ecu") {
            return Ok(e);
        }
        let flag = |k: &str, d: bool| if t.has(k) { t.boolean(k) } else { Ok(d) };
        e.enabled = flag("ecu.enabled", e.enabled)?;
        e.closed_loop = flag("ecu.closed_loop", e.closed_loop)?;
        e.learning = flag("ecu.learning", e.learning)?;
        e.gain = t.number_or("ecu.gain", e.gain)?.clamp(0.0, 10.0);
        e.limit = t.number_or("ecu.correction_limit", e.limit)?.clamp(0.0, 0.5);
        e.learning_rate = t.number_or("ecu.learning_rate", e.learning_rate)?.clamp(0.0, 10.0);
        e.injector_error = t.number_or("ecu.injector_error", e.injector_error)?.clamp(0.5, 2.0);
        if t.choice_or("ecu.sensor", &["wideband", "switching"], "wideband")? == "switching" {
            e.sensor = LambdaSensor::Switching;
        }
        e.sensor_time = t.quantity_or("ecu.sensor_time", Dim::Time, e.sensor_time)?.max(1e-3);
        e.sensor_heating = t.quantity_or("ecu.sensor_heating", Dim::Time, e.sensor_heating)?.max(0.0);
        if t.has("ecu.sensor_pipes") {
            e.sensor_pipes = t.strings("ecu.sensor_pipes")?;
        }
        if t.has("ecu.speed_step_rpm") {
            e.set_speed_step(t.number("ecu.speed_step_rpm")?.clamp(50.0, 5000.0) * RPM, map_top(cfg));
        }
        if t.has("ecu.load_step_percent") {
            e.set_load_step(cfg, t.number("ecu.load_step_percent")?.clamp(1.0, 25.0) * 1e-2);
        }
        if t.has("ecu.speed_rpm") {
            let speeds: Vec<f64> = t.numbers("ecu.speed_rpm")?.into_iter().map(|v| v * RPM).collect();
            let (key, k) = match axis {
                LoadAxis::Pressure => ("ecu.load_kpa", 1e3),
                LoadAxis::Throttle => ("ecu.load_percent", 1e-2),
            };
            let loads: Vec<f64> = t.numbers(key)?.into_iter().map(|v| v * k).collect();
            let read = |key: &str, k: f64, default: &Map2| -> Result<Map2, PresetError> {
                if !t.has(key) {
                    // The axes were checked by the first map.
                    return Ok(default.resampled(&speeds, &loads));
                }
                let v = t.rows(key)?.concat().into_iter().map(|v| v * k).collect();
                Map2::new(speeds.clone(), loads.clone(), v).map_err(|msg| PresetError::Invalid { key: key.into(), msg })
            };
            Map2::new(speeds.clone(), loads.clone(), vec![0.0; speeds.len() * loads.len()]).map_err(|msg| PresetError::Invalid { key: "ecu.speed_rpm".into(), msg })?;
            e.ve = read("ecu.ve_percent", 1e-2, &e.ve)?;
            e.lambda = read("ecu.lambda", 1.0, &e.lambda)?;
            e.advance = read("ecu.advance_deg", 1f64.to_radians(), &e.advance)?;
            e.learned = read("ecu.learned_percent", 1e-2, &e.learned)?;
            // Maps written for a lower limiter.
            e.fit_speeds(map_top(cfg));
        }
        e.check().map_err(|msg| PresetError::Invalid { key: "ecu".into(), msg })?;
        Ok(e)
    }

    /// Refuses values no engine could run with.
    pub fn check(&self) -> Result<(), String> {
        let within = |m: &Map2, lo: f64, hi: f64, what: &str| if m.values().iter().all(|v| (lo..=hi).contains(v)) { Ok(()) } else { Err(tf!("{what} must stay between {lo} and {hi}")) };
        within(&self.ve, 0.01, 3.0, t!("volumetric efficiency"))?;
        within(&self.lambda, 0.5, 2.0, t!("target lambda"))?;
        within(&self.advance, -0.8, 1.4, "advance (rad)")?;
        within(&self.learned, -0.5, 0.5, t!("learned correction"))
    }

    /// The `[ecu]` section of a preset, or a map file.
    pub fn to_toml(&self) -> String {
        use std::fmt::Write;
        let row = |v: &[f64], k: f64, prec: usize| v.iter().map(|x| format!("{:.prec$}", x * k + 0.0)).collect::<Vec<_>>().join(", ");
        let table = |m: &Map2, k: f64, prec: usize| m.values().chunks(m.speeds().len()).map(|r| format!("  [{}],\n", row(r, k, prec))).collect::<String>();
        let mut s = String::from("[ecu]\n");
        let _ = writeln!(s, "enabled = {}", self.enabled);
        let _ = writeln!(s, "closed_loop = {}\nlearning = {}", self.closed_loop, self.learning);
        let _ = writeln!(s, "gain = {:.3}\ncorrection_limit = {:.3}\nlearning_rate = {:.3}\ninjector_error = {:.3}", self.gain, self.limit, self.learning_rate, self.injector_error);
        let _ = writeln!(s, "sensor = \"{}\"", if self.sensor == LambdaSensor::Switching { "switching" } else { "wideband" });
        let _ = writeln!(s, "sensor_time = \"{:.1} ms\"\nsensor_heating = \"{:.1} s\"", self.sensor_time * 1e3, self.sensor_heating);
        if !self.sensor_pipes.is_empty() {
            let _ = writeln!(s, "sensor_pipes = {:?}", self.sensor_pipes);
        }
        let (axis, key, k) = match self.load_axis {
            LoadAxis::Pressure => ("pressure", "load_kpa", 1e-3),
            LoadAxis::Throttle => ("throttle", "load_percent", 1e2),
        };
        let _ = writeln!(s, "load_axis = \"{axis}\"\nspeed_step_rpm = {:.0}\nload_step_percent = {:.1}\nspeed_rpm = [{}]\n{key} = [{}]", self.speed_step / RPM, self.load_step * 100.0, row(self.ve.speeds(), 1.0 / RPM, 0), row(self.ve.loads(), k, 2));
        let _ = write!(s, "# One row per load, one column per speed.\nve_percent = [\n{}]\nlambda = [\n{}]\n", table(&self.ve, 100.0, 1), table(&self.lambda, 1.0, 3));
        let _ = write!(s, "advance_deg = [\n{}]\n", table(&self.advance, 1f64.to_degrees(), 1));
        if self.learned.values().iter().any(|v| v.abs() > 5e-4) {
            let _ = write!(s, "learned_percent = [\n{}]\n", table(&self.learned, 100.0, 1));
        }
        s
    }
}

/// Whether the injection maps apply to this engine: electronic injectors metering for a λ target.
pub fn has_injection(cfg: &EngineConfig) -> bool {
    cfg.combustion != CombustionKind::Diesel && cfg.fuel_system.quantity.is_none() && matches!(cfg.fuel_system.kind, FuelSystemKind::PortInjection | FuelSystemKind::DirectInjection)
}

/// Whether the ignition map applies to this engine.
pub fn has_ignition(cfg: &EngineConfig) -> bool {
    !matches!(cfg.combustion, CombustionKind::Diesel | CombustionKind::Motoring)
}

/// Why an engine cannot get port injection in place of its premixed charge.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NoConversion {
    /// It already has injectors.
    Injected,
    /// Diesel, or not fired.
    NotSpark,
    /// It has a carburettor.
    Carburettor,
    /// No intake ducts to inject into.
    NoDucts,
}

/// Gives port injection to an engine with a premixed charge: one injector per cylinder, 60 mm from the intake
/// valves (in front of the crankcase inlet of a two-stroke), sized for 80 % of the cycle at the rev limiter,
/// with full cylinders **[S]**.
pub fn convert_to_injection(cfg: &mut EngineConfig) -> Result<(), NoConversion> {
    match cfg.fuel_system.kind {
        _ if !has_ignition(cfg) => return Err(NoConversion::NotSpark),
        FuelSystemKind::Carburettor(_) => return Err(NoConversion::Carburettor),
        FuelSystemKind::PortInjection | FuelSystemKind::DirectInjection => return Err(NoConversion::Injected),
        FuelSystemKind::Premixed if cfg.ducts.is_none() => return Err(NoConversion::NoDucts),
        FuelSystemKind::Premixed => {}
    }
    let top = if cfg.rev_limit.is_finite() { cfg.rev_limit } else { 8000.0 * RPM };
    // Densest charge the maps know, and a mixture 15 % rich.
    let p = cfg.ecu.ve.loads().last().copied().filter(|_| cfg.ecu.load_axis == LoadAxis::Pressure).unwrap_or(cfg.ambient_pressure).max(cfg.ambient_pressure);
    let gas = crate::thermo::mixture::GasModel::new(cfg.fuel.clone());
    let air = 1.1 * p * cfg.kin.displacement() / (gas.r(&[1.0, 0.0, 0.0]) * cfg.ambient_temperature);
    let dead_time = 0.8e-3;
    let open = (0.8 * cfg.cycle_angle() / top - dead_time).max(1e-3);
    let dp = 3e5;
    let mut fs = crate::fuel::FuelSystem::premixed(cfg.ambient_temperature);
    fs.kind = FuelSystemKind::PortInjection;
    fs.injector = crate::fuel::Injector { static_flow: 1.15 * air / gas.afr_st / open, dp_rated: dp, dead_time };
    fs.rail_pressure = dp;
    fs.injector_distance = 0.06;
    fs.fuel_cut = true;
    fs.fuel_cut_speed = 1500.0 * RPM;
    cfg.fuel_system = fs;
    Ok(())
}

/// State of the correction loop of a sensor.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum LoopStatus {
    /// Switched off, or no injection to correct.
    #[default]
    Off,
    /// The sensor is still heating.
    SensorCold,
    /// Below the running speed.
    Cranking,
    /// Deceleration fuel cut, or the gas after it.
    FuelCut,
    /// Ignition off or cut by the rev limiter.
    NoSpark,
    /// Misfires: the sensor cannot tell the mixture.
    Misfire,
    /// Target out of the range of a switching sensor.
    OutOfRange,
    /// Correcting.
    Active,
}

/// One lambda sensor and its loop.
#[derive(Debug, Clone, PartialEq)]
pub struct Bank {
    /// Its place.
    pub tap: ExhaustTap,
    cell: usize,
    /// λ given by a wideband sensor (the gas after the response time of the sensor).
    pub lambda: f64,
    /// Voltage given by a switching sensor, V.
    pub voltage: f64,
    /// Target λ.
    pub target: f64,
    /// Fuel correction (0.05 = 5 % more fuel).
    pub correction: f64,
    integral: f64,
    /// Time left before the gas made in better conditions reaches the sensor, s.
    hold: f64,
    held_by: LoopStatus,
    /// State of the loop.
    pub status: LoopStatus,
}

/// What the engine tells the unit at each step.
#[derive(Clone, Copy)]
pub struct EcuInputs<'a> {
    /// Ducts.
    pub ducts: Option<&'a DuctRuntime>,
    /// Step, s, and crank speed, rad/s.
    pub dt: f64,
    /// Crank speed, rad/s.
    pub omega: f64,
    /// Ignition on.
    pub ignition: bool,
    /// Stoichiometric air/fuel ratio and gas constant of air, J/(kg·K).
    pub afr_st: f64,
    /// Gas constant of air, J/(kg·K).
    pub r_air: f64,
}

/// Running control unit.
#[derive(Debug, Clone, PartialEq)]
pub struct Ecu {
    intake: IntakeTap,
    /// Sensors, one per exhaust line.
    pub banks: Vec<Bank>,
    bank_of: Vec<Option<usize>>,
    /// Intake pressure (Pa) and temperature (K): means over the last firing interval.
    pub pressure: f64,
    /// See `pressure`.
    pub temperature: f64,
    acc: [f64; 3],
    acc_angle: f64,
    /// Throttle opening, idle stop included.
    pub throttle: f64,
    /// Live learned correction, on the axes of the volumetric efficiency.
    pub learned: Map2,
    /// Cylinders that misfired in their last cycle.
    misfired: Vec<bool>,
    heating: f64,
    tick: f64,
    /// Slow speed and load, and the time they have been steady, s.
    slow: [f64; 2],
    steady: f64,
    was_enabled: bool,
}

/// Period of the slow part of the unit (sensors and loops), s.
const TICK: f64 = 1e-3;
/// Speed from which the loops run, rad/s.
const RUNNING: f64 = 500.0 * RPM;

impl Ecu {
    /// The unit of an engine, warm if `warm`.
    pub fn new(cfg: &EngineConfig, ducts: Option<&DuctRuntime>, warm: bool) -> Ecu {
        let (intake, taps) = match ducts {
            Some(d) => (sensor::intake_tap(&d.sys), sensor::exhaust_taps(&d.sys, &cfg.ecu.sensor_pipes)),
            None => (IntakeTap::Reservoir, Vec::new()),
        };
        let mut bank_of = vec![None; cfg.cylinders.len()];
        let banks: Vec<Bank> = taps
            .into_iter()
            .enumerate()
            .map(|(k, tap)| {
                tap.cylinders.iter().for_each(|&c| bank_of[c] = Some(k));
                let p = &ducts.unwrap().pipes[tap.pipe];
                Bank { cell: sensor::tap_cell(&tap, p.n_cells(), p.dx()), tap, lambda: 1.0, voltage: 0.45, target: 1.0, correction: 0.0, integral: 0.0, hold: 0.0, held_by: LoopStatus::Off, status: LoopStatus::Off }
            })
            .collect();
        let idle = cfg.idle_throttle;
        Ecu {
            intake,
            banks,
            bank_of,
            pressure: cfg.intake.p,
            temperature: cfg.intake.t,
            acc: [0.0; 3],
            acc_angle: 0.0,
            throttle: idle + (1.0 - idle) * cfg.throttle,
            learned: cfg.ecu.learned.clone(),
            misfired: vec![false; cfg.cylinders.len()],
            heating: if warm { f64::INFINITY } else { 0.0 },
            tick: 0.0,
            slow: [0.0; 2],
            steady: 0.0,
            was_enabled: false,
        }
    }

    /// Load on the axis of the maps.
    pub fn load(&self, cfg: &EcuConfig) -> f64 {
        match cfg.load_axis {
            LoadAxis::Pressure => self.pressure,
            LoadAxis::Throttle => self.throttle,
        }
    }

    /// Fuel mass for the next cycle of cylinder `c`, kg.
    pub fn fuel_mass(&self, c: usize, cfg: &EngineConfig, omega: f64, afr_st: f64, r_air: f64) -> f64 {
        let e = &cfg.ecu;
        let (w, l) = (omega.abs(), self.load(e));
        let air = e.ve.at(w, l) * self.pressure * cfg.kin.displacement() / (r_air * self.temperature);
        let k = self.bank_of.get(c).copied().flatten().map_or(0.0, |b| self.banks[b].correction);
        (air / (afr_st * e.lambda.at(w, l)) * (1.0 + self.learned.at(w, l)) * (1.0 + k)).max(0.0)
    }

    /// Spark advance now, rad before TDC: the map, or the cranking advance below the speed at which the
    /// ignition system leaves it.
    pub fn advance(&self, cfg: &EngineConfig, omega: f64) -> f64 {
        let w = omega.abs();
        if w <= cfg.advance_start_speed { cfg.cranking_advance } else { cfg.ecu.advance.at(w, self.load(&cfg.ecu)) }
    }

    /// Tells how the last cycle of a cylinder went.
    pub fn cycle_done(&mut self, c: usize, misfire: bool) {
        if let Some(m) = self.misfired.get_mut(c) {
            *m = misfire;
        }
    }

    /// Forgets the corrections and, with `learned`, starts from another learned map.
    pub fn reset(&mut self, learned: Map2) {
        self.learned = learned;
        for b in &mut self.banks {
            (b.correction, b.integral) = (0.0, 0.0);
        }
    }

    /// Transport and response delay of the loop of a bank, s: two cycles between the injection and the gas
    /// that leaves the cylinder, then the volume up to the sensor at the estimated exhaust flow (900 K
    /// **[S]**), then the sensor. A calibration value: it only sets the speed of the loop.
    fn delay(&self, b: &Bank, cfg: &EngineConfig, i: &EcuInputs) -> f64 {
        let w = i.omega.abs().max(RUNNING);
        let cycle = cfg.cycle_angle() / w;
        let e = &cfg.ecu;
        let air = e.ve.at(w, self.load(e)) * self.pressure * cfg.kin.displacement() / (i.r_air * self.temperature) * b.tap.cylinders.len() as f64;
        let gas = b.tap.volume * cfg.ambient_pressure / (287.0 * 900.0);
        2.0 * cycle + gas / (air / cycle).max(1e-6) + e.sensor_time
    }

    /// Advances the unit by one simulation step.
    pub fn step(&mut self, cfg: &EngineConfig, i: EcuInputs) {
        let e = &cfg.ecu;
        if !self.was_enabled {
            // Just switched on: start from what the sensors read now.
            self.was_enabled = true;
            self.acc = [0.0; 3];
            self.acc_angle = f64::INFINITY;
        }
        if !self.learned.same_axes(&e.ve) {
            self.learned = self.learned.resampled(e.ve.speeds(), e.ve.loads());
        }
        // Intake pressure and temperature over a firing interval.
        let (p, t) = match (&self.intake, i.ducts) {
            (IntakeTap::Volumes(v), Some(d)) => {
                let n = v.len() as f64;
                v.iter().map(|&k| d.volume_state(k)).fold((0.0, 0.0), |a, s| (a.0 + s.0 / n, a.1 + s.1 / n))
            }
            (IntakeTap::Pipes(v), Some(d)) => {
                let n = v.len() as f64;
                v.iter().map(|&k| { let q = &d.pipes[k]; q.cell(q.n_cells() / 2) }).fold((0.0, 0.0), |a, s| (a.0 + s.p / n, a.1 + s.t / n))
            }
            _ => (cfg.intake.p, cfg.intake.t),
        };
        self.acc = [self.acc[0] + p * i.dt, self.acc[1] + t * i.dt, self.acc[2] + i.dt];
        self.acc_angle += i.omega.abs() * i.dt;
        // The interval, or a tenth of a second when the engine hardly turns.
        if self.acc_angle >= cfg.cycle_angle() / cfg.cylinders.len() as f64 || self.acc[2] > 0.1 {
            (self.pressure, self.temperature) = (self.acc[0] / self.acc[2], self.acc[1] / self.acc[2]);
            (self.acc, self.acc_angle) = ([0.0; 3], 0.0);
        }
        if let Some(d) = i.ducts {
            self.throttle = d.idle + (1.0 - d.idle) * d.throttle.clamp(0.0, 1.0);
        }
        self.tick += i.dt;
        if self.tick >= TICK - 1e-12 {
            let dt = std::mem::take(&mut self.tick);
            self.loops(cfg, &i, dt);
        }
    }

    /// Forget that the unit was running (it was switched off).
    pub fn switched_off(&mut self) {
        if std::mem::take(&mut self.was_enabled) {
            for b in &mut self.banks {
                b.status = LoopStatus::Off;
            }
        }
    }

    fn loops(&mut self, cfg: &EngineConfig, i: &EcuInputs, dt: f64) {
        let e = &cfg.ecu;
        let Some(d) = i.ducts else { return };
        let (w, load) = (i.omega.abs(), self.load(e));
        self.heating += dt * cfg.thermal_acceleration;
        let injecting = has_injection(cfg);
        let fs = &cfg.fuel_system;
        let cut = fs.fuel_cut && d.throttle <= 0.0 && w > fs.fuel_cut_speed;
        // Time over which the operating point must hold before anything is learned.
        let slowest = self.banks.iter().map(|b| self.delay(b, cfg, i)).fold(0.0, f64::max);
        let k = 1.0 - (-dt / (1.5 * slowest).max(dt)).exp();
        self.slow = [self.slow[0] + k * (w - self.slow[0]), self.slow[1] + k * (load - self.slow[1])];
        let still = (w - self.slow[0]).abs() < 0.03 * w && (load - self.slow[1]).abs() < 0.04 * load;
        self.steady = if still { self.steady + dt } else { 0.0 };
        let steady = self.steady > 1.5 * slowest;
        let mut taught = (0.0, 0usize);
        for n in 0..self.banks.len() {
            let delay = self.delay(&self.banks[n], cfg, i);
            let target = e.lambda.at(w, load);
            let misfire = self.banks[n].tap.cylinders.iter().any(|&c| self.misfired[c]);
            let hot = self.heating >= e.sensor_heating;
            let b = &mut self.banks[n];
            let gas = gas_lambda(&d.pipes[b.tap.pipe].cell(b.cell).y, i.afr_st);
            let a = 1.0 - (-dt / e.sensor_time).exp();
            b.lambda += a * (gas - b.lambda);
            b.voltage += a * (switching_voltage(gas) - b.voltage);
            b.target = target;
            // What prevents the correction now; its gas must also have gone past the sensor.
            let cause = if w < RUNNING {
                Some(LoopStatus::Cranking)
            } else if cut {
                Some(LoopStatus::FuelCut)
            } else if !i.ignition || w >= cfg.rev_limit {
                Some(LoopStatus::NoSpark)
            } else if misfire {
                Some(LoopStatus::Misfire)
            } else {
                None
            };
            if let Some(c) = cause {
                (b.hold, b.held_by) = (1.5 * delay, c);
            } else {
                b.hold = (b.hold - dt).max(0.0);
            }
            b.status = if !injecting || !e.closed_loop {
                LoopStatus::Off
            } else if !hot {
                LoopStatus::SensorCold
            } else if b.hold > 0.0 {
                b.held_by
            } else if e.sensor == LambdaSensor::Switching && (target - 1.0).abs() > 0.015 {
                LoopStatus::OutOfRange
            } else {
                LoopStatus::Active
            };
            match b.status {
                LoopStatus::Off => (b.integral, b.correction) = (0.0, 0.0),
                LoopStatus::Active => {
                    // Relative lean error. A switching sensor only gives its sign: the correction then ramps up and
                    // down around the target, as it does on a real engine.
                    let err = match e.sensor {
                        LambdaSensor::Wideband => (b.lambda / target - 1.0).clamp(-0.3, 0.3),
                        LambdaSensor::Switching => 0.02 * (0.5 - b.voltage).signum(),
                    };
                    // The plant is a gain near −1 behind a dead time θ: an integral action of time constant 3θ is
                    // well damped (it would oscillate below 2θ/π), with a little proportional action.
                    b.integral = (b.integral + e.gain * err * dt / (3.0 * delay)).clamp(-e.limit, e.limit);
                    b.correction = (b.integral + 0.15 * e.gain.min(2.0) * err).clamp(-e.limit, e.limit);
                    taught = (taught.0 + b.integral, taught.1 + 1);
                }
                // Out of the loop's reach, and rich or lean on purpose: the map alone.
                LoopStatus::OutOfRange => (b.integral, b.correction) = (0.0, 0.0),
                // Suspended: the last correction stays.
                _ => b.correction = b.integral,
            }
        }
        if e.learning && steady && taught.1 == self.banks.len() && taught.1 > 0 {
            let mean = taught.0 / taught.1 as f64;
            let moved = self.learned.nudge(w, load, mean * (e.learning_rate * dt / (8.0 * slowest)).min(0.5), e.limit);
            // What is learned leaves the correction: the fuel does not change.
            let l = self.learned.at(w, load);
            for b in &mut self.banks {
                let c = (1.0 + b.integral) * (1.0 + l - moved) / (1.0 + l) - 1.0;
                b.correction += c - b.integral;
                b.integral = c;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn four() -> EngineConfig {
        EngineConfig::load(concat!(env!("CARGO_MANIFEST_DIR"), "/../../presets/inline4_4t_si.toml")).unwrap()
    }

    #[test]
    fn columns_reach_the_limiter_every_500_rpm() {
        for limit in [6800.0, 7000.0, 12_000.0, 20_000.0] {
            let mut c = four();
            c.rev_limit = limit * RPM;
            let e = EcuConfig::estimate(&c, LoadAxis::Pressure);
            let s: Vec<f64> = e.ve.speeds().iter().map(|w| w / RPM).collect();
            assert!((s[0] - 500.0).abs() < 1e-6 && s.windows(2).all(|w| (w[1] - w[0] - 500.0).abs() < 1e-6), "{s:?}");
            assert!(s[s.len() - 1] >= limit - 1e-6 && s[s.len() - 1] < limit + 500.0 && e.check().is_ok(), "{s:?}");
        }
        assert!(regular_speeds(20_000.0 * RPM, 10.0 * RPM).len() <= map::MAX_AXIS);
    }

    #[test]
    fn engines_saved_without_the_speed_step_still_open() {
        let saved = four().to_saved().unwrap();
        let former: String = saved.lines().filter(|l| !l.starts_with("speed_step =")).map(|l| format!("{l}\n")).collect();
        assert_ne!(former, saved);
        assert_eq!(EngineConfig::from_toml(&former).unwrap().ecu.speed_step, SPEED_STEP);
    }

    #[test]
    fn rows_every_5_percent_of_the_load() {
        let c = four();
        for axis in [LoadAxis::Pressure, LoadAxis::Throttle] {
            let l = EcuConfig::estimate(&c, axis).ve.loads().to_vec();
            let top = *l.last().unwrap();
            assert!(l.len() >= 16 && l.len() <= map::MAX_AXIS && l.windows(2).all(|w| w[1] > w[0]), "{axis:?} {l:?}");
            // Between the lowest row and the top, each row is 5 % of the top further than the one before.
            let mid = &l[1..l.len() - 1];
            assert!(mid.windows(2).all(|w| (w[1] - w[0] - 0.05 * top).abs() < 1e-6 * top), "{axis:?} {l:?}");
        }
    }

    #[test]
    fn engines_saved_without_the_load_step_still_open() {
        let saved = four().to_saved().unwrap();
        let former: String = saved.lines().filter(|l| !l.starts_with("load_step =")).map(|l| format!("{l}\n")).collect();
        assert_ne!(former, saved);
        assert_eq!(EngineConfig::from_toml(&former).unwrap().ecu.load_step, LOAD_STEP);
    }

    #[test]
    fn a_higher_limiter_adds_columns_and_keeps_the_surfaces() {
        let mut c = four();
        // As written by an earlier version: irregular columns that stop at 8000 rpm.
        let speeds = [600.0, 1700.0, 4100.0, 8000.0].map(|v| v * RPM);
        let loads = c.ecu.ve.loads().to_vec();
        c.ecu.set_axes(&speeds, &loads);
        let old = c.ecu.clone();
        crate::params::set(&mut c, "ignition.rev_limit", 12_000.0 * RPM).unwrap();
        let s = c.ecu.ve.speeds();
        assert_eq!(s[..4], speeds);
        assert!((s[4] / RPM - 8500.0).abs() < 1e-6 && (s[s.len() - 1] / RPM - 12_000.0).abs() < 1e-6);
        for w in [500.0, 3000.0, 7999.0, 11_000.0] {
            assert!((c.ecu.advance.at(w * RPM, 70e3) - old.advance.at(w * RPM, 70e3)).abs() < 1e-12);
        }
        // The file keeps them, and one with the old columns only opens with the new ones.
        let read = |text: &str| EcuConfig::from_table(&Table::parse(text).unwrap(), &c).unwrap();
        assert_eq!(read(&c.ecu.to_toml()).ve.speeds().len(), s.len());
        assert_eq!(read(&old.to_toml()).ve.speeds().len(), s.len());
        // A saved engine too.
        let mut short = c.clone();
        short.ecu = old.clone();
        let opened = EngineConfig::from_toml(&short.to_saved().unwrap()).unwrap();
        assert_eq!(opened.ecu.ve.speeds().len(), s.len());
        // Back down: the columns that hold nothing go away.
        crate::params::set(&mut c, "ignition.rev_limit", 8000.0 * RPM).unwrap();
        assert_eq!(c.ecu, old);
    }
}
