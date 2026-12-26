//! Automatic calibration on a virtual bench: the engine is held at each speed of the maps while the throttle
//! goes through the loads; the volumetric efficiency is measured, and the best spark advance searched.

use crate::t;
use super::{EcuConfig, LoadAxis, has_injection};
use crate::engine::config::ThermalStart;
use crate::engine::sim::SimError;
use crate::engine::{CycleResult, Engine, EngineConfig};
use std::sync::atomic::{AtomicBool, Ordering};

/// What to calibrate.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Options {
    /// Volumetric efficiency (engines with injectors).
    pub ve: bool,
    /// Spark advance: best torque without knock.
    pub advance: bool,
    /// Advance taken off where knock limits it, rad.
    pub knock_margin: f64,
}

/// Result at one node of the maps.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Node {
    /// The engine reached this load at this speed; otherwise the value of the nearest load it reached.
    pub reached: bool,
    /// Volumetric efficiency.
    pub ve: Option<f64>,
    /// Spark advance, rad.
    pub advance: Option<f64>,
    /// The advance is limited by knock.
    pub knock: bool,
}

/// A stabilised operating point.
#[derive(Clone, Copy)]
struct Point {
    load: f64,
    throttle: f64,
    ve: f64,
}

/// How much lighter the turbocharger shafts are during a calibration.
const SHAFT_LIGHTER: f64 = 15.0;

/// How much faster the duct walls follow the gas during a calibration (minutes otherwise): they reach the temperatures of
/// each point, which set the density of the air drawn.
const PIPE_WALLS_FASTER: f64 = 3000.0;

/// Relative change between cycles below which a point is settled.
const TOL: f64 = 0.004;

/// Most cycles for a new throttle position to settle, and for a change of fuel or advance, which acts at once.
const MOVE: usize = 40;
const TRIM: usize = 8;

/// Runs until torque, air and turbocharger speeds settle, `most` cycles at most.
fn settle(e: &mut Engine, most: usize) -> Result<CycleResult, SimError> {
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
    last.ok_or_else(|| SimError::Config(t!("no completed cycle").into()))
}

/// Calibrates the column `speed` (index) of the maps of `cfg`, on a warm engine. `done` is called after every
/// operating point. `None` if cancelled.
pub fn column(cfg: &EngineConfig, speed: usize, opt: &Options, cancel: &AtomicBool, done: impl Fn()) -> Result<Option<Vec<Node>>, SimError> {
    let mut cfg = cfg.clone();
    let base: EcuConfig = cfg.ecu.clone();
    let w = base.ve.speeds()[speed];
    let loads = base.ve.loads().to_vec();
    cfg.thermal_start = ThermalStart::Warm;
    cfg.threads = 1;
    // The maps go past the rev limiter: no cut there.
    cfg.rev_limit = f64::INFINITY;
    // Light turbocharger shafts: they settle in a few cycles, at the same equilibrium of powers.
    for t in cfg.ducts.iter_mut().flat_map(|d| &mut d.turbos) {
        t.inertia /= SHAFT_LIGHTER;
    }
    // Every cycle alike, so that a few of them are enough.
    cfg.cyclic_variability = 0.0;
    cfg.ecu.enabled = true;
    (cfg.ecu.closed_loop, cfg.ecu.learning) = (false, false);
    cfg.ecu.injector_error = 1.0;
    cfg.ecu.learned.values_mut().fill(0.0);
    cfg.throttle = 1.0;
    let idle = cfg.idle_throttle;
    let mut e = Engine::new(cfg, w)?;
    let warm = |e: &mut Engine, n: usize| -> Result<(), SimError> {
        e.warm_up(n)?;
        if let Some(d) = &mut e.ducts {
            d.set_capacity_scale(PIPE_WALLS_FASTER);
        }
        Ok(())
    };
    warm(&mut e, 1)?;
    let displacement = e.cfg.kin.displacement() * e.n_cylinders() as f64;
    let r_air = e.gas.r(&[1.0, 0.0, 0.0]);
    let measure = |e: &Engine, r: &CycleResult| r.air_mass * r_air * e.ecu.temperature / (e.ecu.pressure * displacement);
    // One stabilised point at a throttle command. The map is filled with the value measured, so that the mixture
    // is the target one whatever the map was.
    let point = |e: &mut Engine, throttle: f64| -> Result<Point, SimError> {
        let throttle = throttle.clamp(0.0, 1.0);
        if let Some(d) = &mut e.ducts {
            d.throttle = throttle;
        }
        // The walls take the temperatures of this load, not those of the one before.
        warm(e, 1)?;
        let mut r = settle(e, MOVE)?;
        if has_injection(&e.cfg) {
            let ve = measure(e, &r).clamp(0.05, 3.0);
            e.cfg.ecu.ve.values_mut().fill(ve);
            r = settle(e, TRIM)?;
        }
        done();
        Ok(Point { load: e.ecu.load(&base), throttle, ve: measure(e, &r) })
    };
    let stopped = || cancel.load(Ordering::Relaxed);
    let sparks = opt.advance && w > e.cfg.advance_start_speed;
    let start = base.advance.at(w, loads[loads.len() - 1]);
    e.cfg.ecu.advance.values_mut().fill(start);
    // Three percent of the largest load is the same node (the values are interpolated from where they were taken).
    let slack = 0.03 * loads[loads.len() - 1];
    let mut points = vec![point(&mut e, 1.0)?];
    // Best advances: load, advance, limited by knock.
    let mut best: Vec<(f64, f64, bool)> = Vec::new();
    let mut from = start;
    let mut spark = |e: &mut Engine, load: f64, best: &mut Vec<(f64, f64, bool)>| -> Result<(), SimError> {
        if sparks && let Some((a, k)) = best_advance(e, from, opt.knock_margin, cancel)? {
            // From full load down: the advance of the load above is a good start for the next one.
            from = a;
            best.push((load, a, k));
            done();
        }
        Ok(())
    };
    let full = points[0].load;
    spark(&mut e, full, &mut best)?;
    if e.ducts.is_some() {
        let command = |plate: f64| ((plate - idle) / (1.0 - idle).max(1e-6)).clamp(0.0, 1.0);
        for &l in loads.iter().rev() {
            if stopped() {
                return Ok(None);
            }
            let known = |points: &[Point]| points.iter().find(|p| (p.load - l).abs() <= slack).copied();
            let found = match base.load_axis {
                LoadAxis::Throttle => {
                    let t = command(l);
                    if t < 1.0 && points.iter().all(|p| (p.throttle - t).abs() > 1e-9) {
                        points.push(point(&mut e, t)?);
                        points.last().copied()
                    } else {
                        None
                    }
                }
                _ if l > points[0].load || known(&points).is_some() => {
                    // Out of reach, or already there: only the advance is missing, at that throttle.
                    known(&points).filter(|p| sparks && best.iter().all(|b| (b.0 - p.load).abs() > slack))
                }
                LoadAxis::Pressure => {
                    // The pressure rises with the throttle, steeply when it is nearly closed: bracketed and halved (in
                    // proportion) or interpolated, whichever is safer.
                    let mut hit = None;
                    for n in 0..4 {
                        if stopped() {
                            return Ok(None);
                        }
                        let above = points.iter().filter(|p| p.load > l).min_by(|a, b| a.throttle.total_cmp(&b.throttle)).copied();
                        let below = points.iter().filter(|p| p.load < l).max_by(|a, b| a.throttle.total_cmp(&b.throttle)).copied();
                        let t = match (below, above) {
                            (Some(a), Some(b)) => {
                                let x = ((l - a.load) / (b.load - a.load)).clamp(0.12, 0.88);
                                let x = if n % 2 == 0 { x } else { 0.5 * (x + 0.4) };
                                a.throttle + (b.throttle - a.throttle) * x
                            }
                            // Below that, closed throttle: the least load of this speed.
                            (None, Some(b)) if b.throttle > 0.02 => 0.5 * b.throttle,
                            (None, Some(b)) if b.throttle > 0.0 => 0.0,
                            _ => break,
                        };
                        let p = point(&mut e, t)?;
                        points.push(p);
                        if (p.load - l).abs() <= slack {
                            hit = Some(p);
                            break;
                        }
                    }
                    hit
                }
            };
            if let Some(p) = found {
                if e.ducts.as_ref().is_some_and(|d| (d.throttle - p.throttle).abs() > 1e-9) && sparks {
                    let _ = point(&mut e, p.throttle)?;
                }
                spark(&mut e, p.load, &mut best)?;
            }
        }
        // The least load the engine can take at this speed also needs its advance.
        if let Some(p) = points.iter().min_by(|a, b| a.load.total_cmp(&b.load)).copied()
            && sparks
            && best.iter().all(|b| b.0 > p.load + slack)
        {
            point(&mut e, p.throttle)?;
            spark(&mut e, p.load, &mut best)?;
        }
    }
    if stopped() {
        return Ok(None);
    }
    points.sort_by(|a, b| a.load.total_cmp(&b.load));
    best.sort_by(|a, b| a.0.total_cmp(&b.0));
    let (lo, hi) = (points[0].load, points[points.len() - 1].load);
    // Linear between the measured loads, constant beyond them.
    let between = |x: &dyn Fn(usize) -> f64, n: usize, l: f64| {
        let i = (0..n).take_while(|&i| x(i) <= l).count().clamp(1, n.max(2) - 1);
        let (a, b) = (i - 1, i.min(n - 1));
        (a, b, if x(b) > x(a) { ((l - x(a)) / (x(b) - x(a))).clamp(0.0, 1.0) } else { 0.0 })
    };
    let nodes = loads
        .iter()
        .map(|&l| {
            let (a, b, x) = between(&|i| points[i].load, points.len(), l);
            let ve = points[a].ve + (points[b].ve - points[a].ve) * x;
            let spark = (!best.is_empty()).then(|| {
                let (a, b, x) = between(&|i| best[i].0, best.len(), l);
                (best[a].1 + (best[b].1 - best[a].1) * x, best[if x < 0.5 { a } else { b }].2)
            });
            Node {
                reached: l >= lo - slack && l <= hi + slack,
                ve: (opt.ve && has_injection(&e.cfg)).then_some(ve.clamp(0.05, 3.0)),
                advance: spark.map(|s| s.0),
                knock: spark.is_some_and(|s| s.1),
            }
        })
        .collect();
    Ok(Some(nodes))
}

/// Best torque without knock around `guess` (rad): steps of 4° uphill, then a parabola through the best three.
/// Returns the advance and whether knock limits it.
fn best_advance(e: &mut Engine, guess: f64, margin: f64, cancel: &AtomicBool) -> Result<Option<(f64, bool)>, SimError> {
    let step = 4f64.to_radians();
    let (low, high) = (-2.0 * step, 15.0 * step);
    let mut seen: Vec<(i32, f64, bool)> = Vec::new();
    let origin = guess.clamp(low, high);
    let mut run = |e: &mut Engine, k: i32| -> Result<(f64, bool), SimError> {
        if let Some(s) = seen.iter().find(|s| s.0 == k) {
            return Ok((s.1, s.2));
        }
        e.cfg.ecu.advance.values_mut().fill(origin + k as f64 * step);
        let r = settle(e, TRIM)?;
        let s = (r.imep, r.knock_angle.is_some());
        seen.push((k, s.0, s.1));
        Ok(s)
    };
    let mut k = 0;
    // Out of the knock first.
    while run(e, k)?.1 && origin + (k - 1) as f64 * step > low {
        k -= 1;
        if cancel.load(Ordering::Relaxed) {
            return Ok(None);
        }
    }
    let mut knock = run(e, k)?.1 || (k < 0 && run(e, k + 1)?.1);
    // Uphill, one way then the other.
    for dir in [1, -1] {
        while (low..=high).contains(&(origin + (k + dir) as f64 * step)) {
            if cancel.load(Ordering::Relaxed) {
                return Ok(None);
            }
            let (here, next) = (run(e, k)?, run(e, k + dir)?);
            if next.1 {
                knock = true;
                break;
            }
            if next.0 <= here.0 {
                if dir == 1 {
                    knock = false;
                }
                break;
            }
            k += dir;
        }
    }
    let here = run(e, k)?;
    let side = |d: i32| seen.iter().find(|s| s.0 == k + d).copied();
    let mut best = origin + k as f64 * step;
    if let (Some(a), Some(b), false) = (side(-1), side(1), knock) {
        let curve = a.1 - 2.0 * here.0 + b.1;
        if curve < 0.0 {
            best += (0.5 * (a.1 - b.1) / curve).clamp(-0.5, 0.5) * step;
        }
    }
    if knock {
        best -= margin;
    }
    e.cfg.ecu.advance.values_mut().fill(best);
    settle(e, TRIM)?;
    Ok(Some((best, knock)))
}
