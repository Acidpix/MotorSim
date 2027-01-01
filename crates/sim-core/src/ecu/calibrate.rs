//! Automatic calibration on a virtual bench: the engine is held at each speed of the maps while the throttle
//! goes through the loads; the volumetric efficiency is measured, and the best spark advance searched.

use super::{EcuConfig, LoadAxis, has_injection};
use crate::engine::config::ThermalStart;
use crate::engine::dyno::{PIPE_WALLS_FASTER, SHAFT_LIGHTER, run_up, settle};
use crate::engine::sim::SimError;
use crate::engine::{Engine, EngineConfig};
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
    /// Target λ: the mixture of best torque without knock, at every measured point (engines with injectors).
    pub lambda: bool,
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
    /// Advances that cost next to no torque, without knock, rad: see [`Spark::range`].
    pub range: Option<[f64; 2]>,
    /// Target λ of best torque without knock, where it was searched.
    pub lambda: Option<f64>,
}

/// Means of the cycles of a settled point.
#[derive(Clone, Copy)]
struct Steady {
    /// Mean effective pressure, Pa.
    imep: f64,
    /// Air per cycle and cylinder, kg.
    air: f64,
    /// One of the cycles knocked.
    knock: bool,
    /// Most cycles burn in every cylinder.
    fires: bool,
    /// Standard error of `imep`, Pa.
    error: f64,
}

/// Cycles averaged once the engine has settled, and when it never does: at low load a two-stroke fires strong and
/// weak cycles in turn, and one of them says nothing about the mean.
const MEAN: usize = 2;
const MEAN_UNSETTLED: usize = 16;

/// Lets the engine settle (`most` cycles at most), then averages.
fn steady(e: &mut Engine, most: usize) -> Result<Steady, SimError> {
    let (last, settled) = settle(e, most)?;
    let mut s = Steady { imep: 0.0, air: 0.0, knock: last.knock_angle.is_some(), fires: false, error: 0.0 };
    let (mut misfires, mut square) = (0, 0.0);
    let n = if settled { MEAN } else { MEAN_UNSETTLED };
    for _ in 0..n {
        let r = e.run_cycles(1)?.unwrap_or_else(|| last.clone());
        s.imep += r.imep / n as f64;
        square += r.imep * r.imep / n as f64;
        s.air += r.air_mass / n as f64;
        s.knock |= r.knock_angle.is_some();
        misfires += usize::from(r.misfires > 0);
    }
    s.fires = 2 * misfires < n;
    s.error = ((square - s.imep * s.imep).max(0.0) / n as f64).sqrt();
    Ok(s)
}

/// A stabilised operating point.
#[derive(Clone, Copy)]
struct Point {
    load: f64,
    throttle: f64,
    ve: f64,
}

/// Most cycles for a new throttle position to settle, and for a change of fuel or advance, which acts at once.
const MOVE: usize = 40;
const TRIM: usize = 8;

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
    let make = |w: f64| Engine::new(cfg.clone(), w);
    let mut e = make(w)?;
    run_up(&mut e, w, make)?;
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
    let measure = |e: &Engine, r: &Steady| r.air * r_air * e.ecu.temperature / (e.ecu.pressure * displacement);
    // One stabilised point at a throttle command. The map is filled with the value measured, so that the mixture
    // is the target one whatever the map was. An engine that went out does not always light again by itself (a two-stroke
    // needs the waves of its pipe): the next point starts from the last one that ran.
    let (mut lit, mut out) = (None::<Engine>, false);
    let mut point = |e: &mut Engine, throttle: f64| -> Result<Point, SimError> {
        let throttle = throttle.clamp(0.0, 1.0);
        if let Some(l) = lit.as_ref().filter(|_| out) {
            *e = l.clone();
        }
        if let Some(d) = &mut e.ducts {
            d.throttle = throttle;
        }
        // The walls take the temperatures of this load, not those of the one before.
        warm(e, 1)?;
        let mut r = steady(e, MOVE)?;
        if has_injection(&e.cfg) {
            let ve = measure(e, &r).clamp(0.05, 3.0);
            e.cfg.ecu.ve.values_mut().fill(ve);
            r = steady(e, TRIM)?;
        }
        // Hardly any work: closed throttle, or an engine about to go out. Not a state to go on from.
        out = !r.fires || r.imep < 0.5e5;
        if !out {
            lit = Some(e.clone());
        }
        done();
        Ok(Point { load: e.ecu.load(&base), throttle, ve: measure(e, &r) })
    };
    let stopped = || cancel.load(Ordering::Relaxed);
    let sparks = opt.advance && w > e.cfg.advance_start_speed;
    let start = base.advance.at(w, loads[loads.len() - 1]);
    set_advance(&mut e, start);
    // Three percent of the largest load is the same node (the values are interpolated from where they were taken).
    let slack = 0.03 * loads[loads.len() - 1];
    let mut points = vec![point(&mut e, 1.0)?];
    // Best advances by load.
    let mut best: Vec<(f64, Spark)> = Vec::new();
    let mut from = start;
    let mut spark = |e: &mut Engine, load: f64, best: &mut Vec<(f64, Spark)>| -> Result<(), SimError> {
        // Where nothing burns there is nothing to choose: the value of the nearest load is taken.
        if sparks && let Some(s) = best_advance(e, from, opt.knock_margin, TRIM, cancel)?.filter(|s| s.fires) {
            // From full load down: the advance of the load above is a good start for the next one.
            from = s.advance;
            best.push((load, s));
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
    // Target λ: at every measured point, the mixture of best torque without knock.
    let mut lam: Vec<(f64, f64)> = Vec::new();
    if opt.lambda && has_injection(&e.cfg) && w > e.cfg.advance_start_speed {
        for p in points.clone() {
            if stopped() {
                return Ok(None);
            }
            point(&mut e, p.throttle)?;
            if let Some(l) = best_lambda(&mut e, TRIM)? {
                lam.push((p.load, l));
                done();
            }
        }
        lam.sort_by(|a, b| a.0.total_cmp(&b.0));
    }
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
                let (p, q) = (best[a].1, best[b].1);
                let mix = |u: f64, v: f64| u + (v - u) * x;
                (mix(p.advance, q.advance), if x < 0.5 { p.knock } else { q.knock }, [0, 1].map(|i| mix(p.range[i], q.range[i])))
            });
            Node {
                reached: l >= lo - slack && l <= hi + slack,
                ve: (opt.ve && has_injection(&e.cfg)).then_some(ve.clamp(0.05, 3.0)),
                advance: spark.map(|s| s.0),
                knock: spark.is_some_and(|s| s.1),
                range: spark.map(|s| s.2),
                lambda: (!lam.is_empty()).then(|| {
                    let (a, b, x) = between(&|i| lam[i].0, lam.len(), l);
                    lam[a].1 + (lam[b].1 - lam[a].1) * x
                }),
            }
        })
        .collect();
    Ok(Some(nodes))
}

/// Target λ of best torque without knock, at the present throttle and advance: seven mixtures from 0.80 to 1.10, then a
/// parabola through the best. Rich mixtures cool the charge and keep it from knocking; lean ones lose torque and knock.
/// `None` when no mixture runs.
fn best_lambda(e: &mut Engine, most: usize) -> Result<Option<f64>, SimError> {
    const STEP: f64 = 0.05;
    let mut seen: Vec<(f64, Steady)> = Vec::new();
    for k in 0..7 {
        let l = 0.80 + k as f64 * STEP;
        e.cfg.ecu.lambda.values_mut().fill(l);
        seen.push((l, steady(e, most)?));
    }
    // Without knock where a mixture allows it; where the advance knocks at every mixture, the best torque of those that run.
    let runs: Vec<&(f64, Steady)> = seen.iter().filter(|s| s.1.fires).collect();
    let free: Vec<&(f64, Steady)> = runs.iter().copied().filter(|s| !s.1.knock).collect();
    let pool = if free.is_empty() { runs.clone() } else { free };
    let Some(best) = pool.iter().max_by(|a, b| a.1.imep.total_cmp(&b.1.imep)).map(|s| s.0) else {
        return Ok(None);
    };
    let near: Vec<(f64, f64)> = runs.iter().filter(|s| (s.0 - best).abs() < 1.5 * STEP).map(|s| ((s.0 - best) / STEP, s.1.imep)).collect();
    let top = parabola(&near).map_or(0.0, |(a, b, _)| (-0.5 * b / a).clamp(-1.0, 1.0));
    Ok(Some(best + top * STEP))
}

/// Step of the search, rad, and range of the advances tried.
const STEP: f64 = 4.0 * std::f64::consts::PI / 180.0;
const LOWEST: f64 = -2.0 * STEP;
const HIGHEST: f64 = 15.0 * STEP;
/// Torque given up for the least advance: near its top the curve is so flat that the place of the highest point is
/// chance. The *minimum* advance for best torque is what is mapped on a real bench too; the share is a choice **[S]**.
const FLAT: f64 = 0.002;

/// Torque the smoothing of the map may cost **[S]**.
const LOSS: f64 = 0.005;

/// Same advance at every speed and load, with the maps or without them.
fn set_advance(e: &mut Engine, a: f64) {
    e.cfg.ecu.advance.values_mut().fill(a);
    (e.cfg.advance, e.cfg.advance_full_speed) = (a, e.cfg.advance_start_speed);
}

/// Result of a search of the advance.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Spark {
    /// Advance, rad.
    pub advance: f64,
    /// Knock limits it.
    pub knock: bool,
    /// The engine runs there; otherwise the advance means nothing.
    pub fires: bool,
    /// Advances around it, among those tried, that lose less than [`LOSS`] of the torque (or what the scatter of the
    /// cycles hides) and do not knock, rad.
    pub range: [f64; 2],
}

/// Trials of a search: every one starts from the best engine so far, never from one that went out.
struct Trials {
    origin: f64,
    most: usize,
    /// Place in steps from the origin, and what was measured there.
    seen: Vec<(f64, Steady)>,
    top: Option<(f64, Engine)>,
}

impl Trials {
    fn run(&mut self, e: &mut Engine, k: f64) -> Result<Steady, SimError> {
        if let Some(s) = self.seen.iter().find(|s| s.0 == k) {
            return Ok(s.1);
        }
        // Gone out, or on its way: without misfires, but with half of the work lost.
        if let (Some((imep, top)), Some((_, last))) = (&self.top, self.seen.last())
            && (!last.fires || last.imep < imep - 0.5 * imep.abs())
        {
            *e = top.clone();
        }
        set_advance(e, self.origin + k * STEP);
        let r = steady(e, self.most)?;
        if r.fires && self.top.as_ref().is_none_or(|t| r.imep > t.0) {
            self.top = Some((r.imep, e.clone()));
        }
        self.seen.push((k, r));
        Ok(r)
    }

    fn within(&self, k: f64) -> bool {
        (LOWEST - 1e-9..=HIGHEST + 1e-9).contains(&(self.origin + k * STEP))
    }
}

/// Least advance that gives the best torque without knock, searched from `guess` (rad): steps of 4° uphill, a parabola
/// through the points around the top, and the knock limit found to 1°, less `margin`. `most`: cycles for a change of
/// advance to settle. The engine is left at that advance. `None` if cancelled.
pub fn best_advance(e: &mut Engine, guess: f64, margin: f64, most: usize, cancel: &AtomicBool) -> Result<Option<Spark>, SimError> {
    let stopped = || cancel.load(Ordering::Relaxed);
    let mut t = Trials { origin: guess.clamp(LOWEST, HIGHEST), most, seen: Vec::new(), top: None };
    let mut k = 0.0;
    // Lit first: a slow charge needs more advance, sometimes less.
    if !t.run(e, k)?.fires {
        for d in [2.0, 4.0, 6.0, 8.0, -2.0, -4.0] {
            if stopped() {
                return Ok(None);
            }
            if t.within(d) && t.run(e, d)?.fires {
                k = d;
                break;
            }
        }
        if t.top.is_none() {
            return Ok(Some(Spark { advance: guess, knock: false, fires: false, range: [guess; 2] }));
        }
    }
    // Out of the knock.
    while t.run(e, k)?.knock && t.within(k - 1.0) && t.run(e, k - 1.0)?.fires {
        k -= 1.0;
        if stopped() {
            return Ok(None);
        }
    }
    // Uphill, one way then the other.
    for dir in [1.0, -1.0] {
        while t.within(k + dir) {
            if stopped() {
                return Ok(None);
            }
            let (here, next) = (t.run(e, k)?, t.run(e, k + dir)?);
            if next.knock || !next.fires || next.imep <= here.imep {
                break;
            }
            k += dir;
        }
    }
    // The step above knocks: where, by halves.
    let mut limit = f64::INFINITY;
    if t.run(e, k)?.knock {
        limit = k;
    } else if t.within(k + 1.0) && t.run(e, k + 1.0)?.knock {
        let (mut free, mut knocks) = (k, k + 1.0);
        for _ in 0..2 {
            if stopped() {
                return Ok(None);
            }
            let mid = 0.5 * (free + knocks);
            if t.run(e, mid)?.knock { knocks = mid } else { free = mid }
        }
        limit = free;
    }
    // At an end of the range the top has a neighbour on one side only: one more there.
    let near = |t: &Trials| -> Vec<(f64, f64)> { t.seen.iter().filter(|s| s.1.fires && (s.0 - k).abs() <= 2.0).map(|s| (s.0 - k, s.1.imep)).collect() };
    for d in [-2.0, -1.0, 2.0] {
        if near(&t).len() < 3 && t.within(k + d) {
            t.run(e, k + d)?;
        }
    }
    // Knocking cycles count in the shape: knock costs no torque in the model.
    let best = k + parabola(&near(&t)).map_or(0.0, |(a, b, c)| {
        let top = (-0.5 * b / a).clamp(-1.0, 1.0);
        let most = c + b * top + a * top * top;
        top - (FLAT * most.abs().max(0.5e5) / -a).sqrt().min(1.5)
    });
    let allowed = limit - margin / STEP;
    let knock = allowed < best;
    let advance = (t.origin + best.min(allowed) * STEP).clamp(LOWEST, HIGHEST);
    // Widest stretch around it that loses next to nothing.
    t.seen.retain(|s| s.1.fires);
    t.seen.sort_by(|a, b| a.0.total_cmp(&b.0));
    let place = (advance - t.origin) / STEP;
    let top = t.seen.iter().filter(|s| !s.1.knock).max_by(|a, b| a.1.imep.total_cmp(&b.1.imep)).map_or((0.0, 0.0), |s| (s.1.imep, s.1.error));
    let floor = top.0 - (LOSS * top.0.abs()).max(2.0 * top.1);
    let end = |side: Vec<&(f64, Steady)>| {
        let mut x = place;
        let mut last: Option<(f64, f64)> = None;
        for (k, s) in side {
            if s.imep < floor {
                // Between the last good one and this one.
                if let Some((k0, v0)) = last {
                    x = k0 + (k - k0) * ((v0 - floor) / (v0 - s.imep)).clamp(0.0, 1.0);
                }
                break;
            }
            (x, last) = (*k, Some((*k, s.imep)));
        }
        x
    };
    let from = t.seen.iter().map(|s| s.0).filter(|k| *k <= place).fold(f64::NEG_INFINITY, f64::max);
    let to = t.seen.iter().map(|s| s.0).filter(|k| *k >= place).fold(f64::INFINITY, f64::min);
    let high = end(t.seen.iter().filter(|s| s.0 >= from).collect()).min(allowed).max(place);
    let low = end(t.seen.iter().rev().filter(|s| s.0 <= to).collect()).min(place);
    let range = [low, high].map(|k| (t.origin + k * STEP).clamp(LOWEST, HIGHEST));
    if let Some((_, top)) = t.top {
        *e = top;
    }
    set_advance(e, advance);
    settle(e, most)?;
    Ok(Some(Spark { advance, knock, fires: true, range }))
}

/// `a x² + b x + c` closest to the points, if it has a top.
fn parabola(p: &[(f64, f64)]) -> Option<(f64, f64, f64)> {
    if p.len() < 3 {
        return None;
    }
    let s = |i: i32| p.iter().map(|q| q.0.powi(i)).sum::<f64>();
    let t = |i: i32| p.iter().map(|q| q.0.powi(i) * q.1).sum::<f64>();
    let (s0, s1, s2, s3, s4) = (p.len() as f64, s(1), s(2), s(3), s(4));
    let (t0, t1, t2) = (t(0), t(1), t(2));
    let det = |m: [[f64; 3]; 3]| m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
    let d = det([[s4, s3, s2], [s3, s2, s1], [s2, s1, s0]]);
    if d.abs() < 1e-9 {
        return None;
    }
    let a = det([[t2, s3, s2], [t1, s2, s1], [t0, s1, s0]]) / d;
    let b = det([[s4, t2, s2], [s3, t1, s1], [s2, t0, s0]]) / d;
    let c = det([[s4, s3, t2], [s3, s2, t1], [s2, s1, t0]]) / d;
    (a < 0.0).then_some((a, b, c))
}

/// Last touch once every column is there (`nodes`: one list per speed). Where two advances give nearly the same
/// torque the search may take one here and the other next door: each value moves towards its neighbours within its
/// range. The advance is not searched at cranking speeds: these columns take the first one that was, since only the
/// way up from it is ever read. `start_speed`: [`EngineConfig::advance_start_speed`].
pub fn finish(start_speed: f64, ecu: &mut EcuConfig, nodes: &[Vec<Node>]) {
    // The target λ is not searched at cranking speeds either: these columns take the first one that was.
    let cranking = ecu.ve.speeds().iter().filter(|&&w| w <= start_speed).count();
    if let Some(first) = nodes.iter().position(|n| n.iter().any(|n| n.lambda.is_some())) {
        for k in 0..cranking.min(first) {
            for j in 0..ecu.lambda.loads().len() {
                let (to, from) = (ecu.lambda.index(j, k), ecu.lambda.index(j, first));
                let v = ecu.lambda.values()[from];
                ecu.lambda.values_mut()[to] = v;
            }
        }
    }
    let Some(first) = nodes.iter().position(|n| n.iter().any(|n| n.advance.is_some())) else { return };
    let (nc, nr) = (nodes.len(), ecu.advance.loads().len());
    for _ in 0..12 {
        let old = ecu.advance.clone();
        for (c, column) in nodes.iter().enumerate() {
            for (j, node) in column.iter().enumerate() {
                let Some([lo, hi]) = node.range else { continue };
                let around = [(j.wrapping_sub(1), c), (j + 1, c), (j, c.wrapping_sub(1)), (j, c + 1)];
                let v: Vec<f64> = around.into_iter().filter(|&(j, c)| j < nr && c < nc && nodes[c].get(j).is_some_and(|n| n.range.is_some())).map(|(j, c)| old.values()[old.index(j, c)]).collect();
                if !v.is_empty() {
                    let k = old.index(j, c);
                    let mean = v.iter().sum::<f64>() / v.len() as f64;
                    ecu.advance.values_mut()[k] = (0.5 * (old.values()[k] + mean)).clamp(lo.min(hi), hi);
                }
            }
        }
    }
    let cranking = ecu.advance.speeds()[..first].iter().filter(|&&w| w <= start_speed).count();
    for k in 0..cranking {
        for j in 0..nr {
            let (to, from) = (ecu.advance.index(j, k), ecu.advance.index(j, first));
            let v = ecu.advance.values()[from];
            ecu.advance.values_mut()[to] = v;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_parabola_goes_through_its_points() {
        let f = |x: f64| -2.0 * x * x + 3.0 * x + 5.0;
        let (a, b, c) = parabola(&[-2.0, -1.0, 0.0, 1.0].map(|x| (x, f(x)))).unwrap();
        assert!((a + 2.0).abs() < 1e-9 && (b - 3.0).abs() < 1e-9 && (c - 5.0).abs() < 1e-9);
        assert!(parabola(&[(0.0, 1.0), (1.0, 2.0), (2.0, 5.0)]).is_none());
    }
}
