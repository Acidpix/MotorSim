//! Power dynamometer at full load: steady operating points ([`Bench`]) and the automatic sequence ([`DynoRun`]).
//!
//! Torque is the brake torque of complete engine cycles (indicated work − pumping − friction over the cycle angle,
//! see `Engine::finish_cycle`), never the instantaneous one; power is that torque times the mean speed. The crank
//! inertia takes no part in it: a sweep needs no inertia correction. Nothing is clamped: a negative torque is
//! an engine that is motored.

use super::config::{CombustionKind, EngineConfig, ThermalStart};
use super::sim::{CycleResult, Engine, SimError};
use crate::load::Load;
use crate::t;
use std::f64::consts::TAU;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};

const RPM: f64 = 60.0 / TAU;

/// How much lighter the turbocharger shafts are while a point settles: same equilibrium of powers, in a few cycles.
pub(crate) const SHAFT_LIGHTER: f64 = 15.0;

/// How much faster the duct walls follow the gas while a point settles (minutes otherwise): they reach the
/// temperatures of each point, which set the density of the air drawn.
pub(crate) const PIPE_WALLS_FASTER: f64 = 3000.0;

/// Relative change between cycles below which a point is settled.
const TOL: f64 = 0.004;

/// Most cycles for a point to settle.
const SETTLE_CYCLES: usize = 60;

/// The engine as a power bench runs it: pedal down, whatever the driver does, and settled temperatures.
pub fn full_load(cfg: &EngineConfig) -> EngineConfig {
    EngineConfig { throttle: 1.0, thermal_start: ThermalStart::Warm, ..cfg.clone() }
}

/// Highest useful speed, rad/s: the rev limiter, or the speed from which the governor of a diesel cuts the fuel;
/// 5000 rpm for an engine with neither **[S]**.
pub fn top_speed(cfg: &EngineConfig) -> f64 {
    let governor = cfg.fuel_system.quantity.filter(|_| cfg.combustion == CombustionKind::Diesel).map_or(f64::INFINITY, |q| q.rated_speed);
    let top = cfg.rev_limit.min(governor);
    if top.is_finite() { top } else { 5000.0 / RPM }
}

/// Speeds a full-load curve covers, rad/s: up to [`top_speed`], from a fifth of it (at least 1000 rpm) for a
/// four-stroke. A two-stroke tuned by its exhaust gives nothing far below its power band: from half **[S]**.
pub fn speed_range(cfg: &EngineConfig) -> (f64, f64) {
    let top = top_speed(cfg);
    let low = if cfg.two_stroke.is_some() { 0.5 * top } else { (0.2 * top).max(1000.0 / RPM).min(0.5 * top) };
    (low, top)
}

/// Runs until torque, air and turbocharger speeds settle, `most` cycles at most; whether they did.
pub(crate) fn settle(e: &mut Engine, most: usize) -> Result<(CycleResult, bool), SimError> {
    let shaft = |e: &Engine| e.ducts.as_ref().map_or(0.0, |d| d.turbos.iter().map(|t| t.omega).sum::<f64>());
    let mut calm = 0;
    e.run_cycles(1)?;
    let (mut last, mut w) = (e.last_cycle.clone(), shaft(e));
    for _ in 0..most {
        e.run_cycles(1)?;
        let (r, w1) = (e.last_cycle.clone(), shaft(e));
        if let (Some(a), Some(b)) = (&last, &r) {
            let near = |x: f64, y: f64, scale: f64| (x - y).abs() <= TOL * scale.max(1e-12);
            let still = near(a.air_mass, b.air_mass, b.air_mass) && near(a.imep, b.imep, b.imep.abs().max(0.5e5)) && (w1 - w).abs() <= TOL * w1.max(1.0);
            calm = if still { calm + 1 } else { 0 };
        }
        (last, w) = (r, w1);
        if calm >= 2 {
            break;
        }
    }
    let last = last.ok_or_else(|| SimError::Config(t!("no completed cycle").into()))?;
    Ok((last, calm >= 2))
}

/// Mean effective pressure below which an engine with its pedal down only smoulders, Pa **[S]**: a two-stroke that
/// went out still burns a little of what it traps (0.1 to 0.5 bar), where it gives 6 to 9 bar when it runs.
const RUNS: f64 = 1.5e5;

/// Whether the engine, pedal down, really runs once settled.
fn runs(e: &mut Engine) -> Result<bool, SimError> {
    let (last, settled) = settle(e, SETTLE_CYCLES)?;
    let mut imep = last.imep;
    if !settled {
        imep = 0.0;
        for _ in 0..16 {
            imep += e.run_cycles(1)?.map_or(0.0, |c| c.imep) / 16.0;
        }
    }
    Ok(imep > RUNS)
}

/// Lights `e`, held at `omega`, if it does not run there: a two-stroke near the top of its range is only filled by the
/// waves of its own exhaust, which are not there when it starts at that speed. As on a real bench, it then comes from a
/// lower speed where it runs (`make`: a new engine at a speed). Left as it is when it runs nowhere.
pub(crate) fn run_up(e: &mut Engine, omega: f64, make: impl Fn(f64) -> Result<Engine, SimError>) -> Result<(), SimError> {
    if e.cfg.combustion == CombustionKind::Motoring || runs(e)? {
        return Ok(());
    }
    for part in [0.95, 0.9, 0.8, 0.65] {
        let mut low = make(part * omega)?;
        if !runs(&mut low)? {
            continue;
        }
        let steps = ((1.0 - part) / 0.01).round() as usize;
        for k in 1..=steps {
            low.load = Load::ImposedSpeed { omega: omega * (part + (1.0 - part) * k as f64 / steps as f64) };
            low.run_cycles(3)?;
        }
        if runs(&mut low)? {
            *e = low;
            return Ok(());
        }
    }
    Ok(())
}

/// A warm engine held at one speed, pedal down, whose every cycle is alike.
pub struct Bench {
    /// The engine; hot settings (advance) may be changed between two calls of [`Bench::settle`].
    pub engine: Engine,
}

impl Bench {
    /// Engine of `cfg` held at `omega` (rad/s), walls at the temperatures of that point.
    pub fn new(cfg: &EngineConfig, omega: f64) -> Result<Self, SimError> {
        let mut cfg = full_load(cfg);
        for t in cfg.ducts.iter_mut().flat_map(|d| &mut d.turbos) {
            t.inertia /= SHAFT_LIGHTER;
        }
        // Random cycles never settle, and one of them would stand for the mean.
        cfg.cyclic_variability = 0.0;
        let make = |w: f64| Engine::new(cfg.clone(), w);
        let mut engine = make(omega)?;
        run_up(&mut engine, omega, make)?;
        // The turbocharger first: the walls take the temperatures of the boosted engine.
        if engine.ducts.as_ref().is_some_and(|d| !d.turbos.is_empty()) {
            settle(&mut engine, SETTLE_CYCLES)?;
        }
        engine.warm_up(2)?;
        if let Some(d) = &mut engine.ducts {
            d.set_capacity_scale(PIPE_WALLS_FASTER);
        }
        Ok(Bench { engine })
    }

    /// Settled cycle, and whether it did settle.
    pub fn settle(&mut self) -> Result<(CycleResult, bool), SimError> {
        let (mut r, settled) = settle(&mut self.engine, SETTLE_CYCLES)?;
        // The speed is held: known exactly, whereas a cycle lasts a whole number of steps (0.5 % at 13 000 rpm).
        let w = self.engine.omega();
        (r.rpm, r.power) = (w * RPM, r.torque * w);
        Ok((r, settled))
    }
}

/// One point of the curve of a sequence: mean of several complete cycles.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DynoPoint {
    /// Mean speed, rpm.
    pub rpm: f64,
    /// Brake torque, N·m.
    pub torque: f64,
    /// Brake power, W.
    pub power: f64,
}

/// How a sequence ended.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DynoEnd {
    /// The whole range was measured.
    Complete,
    /// The rev limiter was reached.
    RevLimiter,
    /// The engine gives no more torque to go faster, brake released.
    NoTorque,
    /// The engine stalled.
    Stalled,
    /// Stopped by the user.
    Stopped,
}

/// Progress of a sequence.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DynoPhase {
    /// Held at the first speed until brake and engine agree.
    Settling,
    /// The brake lets the speed rise.
    Sweeping,
    /// Over.
    Finished(DynoEnd),
}

/// Duration of the sweep, s.
const SWEEP_TIME: f64 = 40.0;
/// Cycles at the first speed before the sweep.
const HOLD_CYCLES: usize = 12;
/// Fewest cycles in a point.
const POINT_CYCLES: usize = 4;
/// Points over the whole range, about.
const POINTS: f64 = 100.0;
/// Bandwidth of the speed controller of the brake, rad/s: slower than the firing of a single at low speed, so that the
/// brake does not follow each stroke.
const BRAKE_BANDWIDTH: f64 = 6.0;

/// Automatic full-load sequence: a brake that only absorbs lets the engine accelerate slowly from the bottom to the
/// top of its range, and every group of complete cycles gives a point.
///
/// It advances with the simulated time, call [`DynoRun::step`] after every engine step: the result depends neither
/// on the computer nor on the display. Two runs from the same prepared engine are identical.
#[derive(Debug, Clone, PartialEq)]
pub struct DynoRun {
    from: f64,
    to: f64,
    /// Speed asked from the brake, rad/s.
    target: f64,
    /// Speed between two points, rad/s.
    spacing: f64,
    /// Speed asked at which the point under way is complete, rad/s.
    next: f64,
    phase: DynoPhase,
    points: Arc<Vec<DynoPoint>>,
    /// Engine cycles already read, and at the start.
    cycles: usize,
    held: usize,
    /// Cycles of the point under way: number, sum of the torques (N·m), sum of the durations (s).
    sum: (usize, f64, f64),
    /// Mean speed of the last cycle, rad/s.
    speed: f64,
    /// Time the engine has been lagging behind the brake, s.
    lag: f64,
}

impl DynoRun {
    /// Engine ready for a sequence: warm, pedal down, turbocharger settled, held at the first speed. Takes seconds of
    /// computing; `None` if `cancel` was set.
    pub fn prepare(cfg: &EngineConfig, cancel: &AtomicBool) -> Result<Option<Engine>, SimError> {
        let stopped = || cancel.load(Ordering::Relaxed);
        let mut b = Bench::new(cfg, speed_range(cfg).0)?;
        if stopped() {
            return Ok(None);
        }
        b.settle()?;
        let mut e = b.engine;
        // Back to the real engine.
        e.cfg.cyclic_variability = cfg.cyclic_variability;
        if let Some(d) = &mut e.ducts {
            for t in &mut std::sync::Arc::make_mut(&mut d.sys).turbos {
                t.inertia *= SHAFT_LIGHTER;
            }
            d.set_capacity_scale(cfg.thermal_acceleration);
        }
        Ok((!stopped()).then_some(e))
    }

    /// Starts the sequence on `e` (see [`DynoRun::prepare`]), from the speed it turns at: pedal down, ignition on, and the
    /// brake in place of its load.
    pub fn start(e: &mut Engine) -> Self {
        let from = e.omega();
        let to = top_speed(&e.cfg).max(from);
        let torque = e.last_cycle.as_ref().map_or(0.0, |c| c.torque).max(0.0);
        let j = e.cfg.crank.inertia(&e.cfg.kin, 0.0, &[], 0.0);
        // Mean pressure no engine reaches (40 bar): the brake never runs out of torque.
        let vd = e.cfg.kin.displacement() * e.n_cylinders() as f64;
        e.load = Load::SpeedPi {
            target: from,
            kp: 2.0 * j * BRAKE_BANDWIDTH,
            ki: j * BRAKE_BANDWIDTH * BRAKE_BANDWIDTH,
            integral: torque,
            max_torque: 40e5 * vd / e.cycle_angle(),
        };
        e.ignition = true;
        e.starter.engaged = false;
        pedal(e, 1.0);
        let spacing = ((to - from) * RPM / POINTS / 10.0).round().max(1.0) * 10.0 / RPM;
        DynoRun { from, to, target: from, spacing, next: from + spacing, phase: DynoPhase::Settling, points: Arc::default(), cycles: e.cycles, held: 0, sum: (0, 0.0, 0.0), speed: from, lag: 0.0 }
    }

    /// Where the sequence is.
    pub fn phase(&self) -> DynoPhase {
        self.phase
    }

    /// Still measuring.
    pub fn is_running(&self) -> bool {
        !matches!(self.phase, DynoPhase::Finished(_))
    }

    /// Speeds covered, rpm.
    pub fn range_rpm(&self) -> (f64, f64) {
        (self.from * RPM, self.to * RPM)
    }

    /// Points measured so far, by rising speed.
    pub fn points(&self) -> &Arc<Vec<DynoPoint>> {
        &self.points
    }

    /// Ends the sequence: pedal and brake released, so that the engine goes back to idle. The points stay.
    pub fn finish(&mut self, e: &mut Engine, end: DynoEnd) {
        if self.is_running() {
            self.phase = DynoPhase::Finished(end);
            e.load = Load::Free;
            pedal(e, 0.0);
        }
    }

    /// The engine is gone (rebuilt): the sequence ends there, as interrupted.
    pub fn abandon(&mut self) {
        if self.is_running() {
            self.phase = DynoPhase::Finished(DynoEnd::Stopped);
        }
    }

    /// Follows one step of the engine.
    pub fn step(&mut self, e: &mut Engine) {
        if !self.is_running() {
            return;
        }
        let (w, dt) = (e.omega(), e.dt());
        if w < 0.5 * self.from {
            return self.finish(e, DynoEnd::Stalled);
        }
        if e.cycles != self.cycles {
            self.cycles = e.cycles;
            self.cycle_done(e);
        }
        if self.phase != DynoPhase::Sweeping {
            return;
        }
        // From here the ignition is cut: the cycle under way is not a full-load one.
        if w >= e.cfg.rev_limit {
            self.close_point();
            return self.finish(e, DynoEnd::RevLimiter);
        }
        self.target += (self.to - self.from) / SWEEP_TIME * dt;
        if self.target >= self.to + self.spacing {
            self.close_point();
            return self.finish(e, DynoEnd::Complete);
        }
        self.lag = if self.speed < 0.95 * self.target { self.lag + dt } else { 0.0 };
        if self.lag > 1.0 {
            return self.finish(e, DynoEnd::NoTorque);
        }
        if let Load::SpeedPi { target, .. } = &mut e.load {
            *target = self.target;
        }
    }

    fn cycle_done(&mut self, e: &Engine) {
        let Some(c) = &e.last_cycle else { return };
        self.speed = c.rpm / RPM;
        if self.phase == DynoPhase::Settling {
            self.held += 1;
            if self.held >= HOLD_CYCLES {
                self.phase = DynoPhase::Sweeping;
            }
            return;
        }
        let (n, torque, time) = &mut self.sum;
        *n += 1;
        *torque += c.torque;
        *time += 60.0 / c.rpm;
        if *n >= POINT_CYCLES && self.target >= self.next {
            self.close_point();
            self.next = self.target + self.spacing;
        }
    }

    /// Adds the cycles gathered as a point: mean torque over the crank angle, mean speed over the time.
    fn close_point(&mut self) {
        let (n, torque, time) = std::mem::take(&mut self.sum);
        if n < POINT_CYCLES {
            return;
        }
        let (torque, rpm) = (torque / n as f64, 60.0 * n as f64 / time);
        Arc::make_mut(&mut self.points).push(DynoPoint { rpm, torque, power: torque * rpm / RPM });
    }
}

fn pedal(e: &mut Engine, x: f64) {
    e.cfg.throttle = x;
    if let Some(d) = &mut e.ducts {
        d.throttle = x;
    }
}
