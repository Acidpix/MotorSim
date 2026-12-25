//! Discretisation error of an operating point by systematic refinement (scientific use).
//!
//! The same converged, thermally steady cycle is computed on three resolutions, each refining time
//! and space together by `r = 2` (internal rate × 2, pipe cells / 2: the CFL number of the pipes is
//! unchanged). For each quantity, with `f1` the finest, `f2` the medium and `f3` the coarsest value
//! (Celik, Ghia, Roache, Freitas, Coleman, Raad, "Procedure for estimation and reporting of
//! uncertainty due to discretization in CFD applications", J. Fluids Eng. 130, 078001, 2008, eqs.
//! 2–6, constant ratio):
//!
//! - observed order `p = |ln |e32 / e21|| / ln r`, `e21 = f2 - f1`, `e32 = f3 - f2`; when `e32/e21 < 0`
//!   the convergence is oscillatory and no order is reported;
//! - Richardson extrapolation `f_ext = (r^p f1 - f2) / (r^p - 1)`;
//! - grid convergence index of the fine solution `GCI = 1.25 |(f1 - f2)/f1| / (r^p - 1)` (Roache,
//!   "Perspective: a method for uniform reporting of grid refinement studies", J. Fluids Eng. 116,
//!   405–413, 1994; safety factor 1.25 for three-level studies).
//!
//! An order far from the scheme's nominal one (first order in time at the explicit boundary
//! couplings, second order inside the pipes and in the cylinder integration) means the levels are
//! not in the asymptotic range: the index is then indicative only. Two limits of the method here
//! **[S]**: pipes that keep their three-cell minimum (see [`EngineConfig::scaled_dx`]) are not refined
//! in space, and the wall network and flame tables keep the settings of `cfg` on every level.

use crate::{t, tf};
use std::sync::atomic::{AtomicBool, Ordering};

use super::config::{snap_rate, EngineConfig, ThermalStart};
use super::sim::{CycleResult, Engine, Numerics};
use crate::units::AngularVelocity;

/// Refinement ratio between levels.
pub const RATIO: f64 = 2.0;

/// Numerical resolution of one level.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Level {
    /// Internal rate multiplier of 48 kHz.
    pub rate_multiplier: f64,
    /// Factor on the pipe cell sizes.
    pub cell_scale: f64,
}

/// Estimate of one quantity.
#[derive(Debug, Clone, PartialEq)]
pub struct Estimate {
    /// Quantity name.
    pub name: &'static str,
    /// Display unit.
    pub unit: &'static str,
    /// Values from fine to coarse, display unit.
    pub values: [f64; 3],
    /// Observed order of convergence (`None`: oscillatory or already converged to round-off).
    pub order: Option<f64>,
    /// Richardson extrapolation to zero step, display unit.
    pub extrapolated: Option<f64>,
    /// Grid convergence index of the fine value, relative.
    pub gci: Option<f64>,
}

/// Result of a study.
#[derive(Debug, Clone)]
pub struct Study {
    /// Levels from fine to coarse.
    pub levels: [Level; 3],
    /// Converged cycles from fine to coarse.
    pub results: Vec<CycleResult>,
    /// Numerical safeguard counters over the converged cycles, fine to coarse.
    pub numerics: Vec<Numerics>,
    /// Wall-clock time of each level, s.
    pub seconds: Vec<f64>,
    /// Estimates per quantity.
    pub estimates: Vec<Estimate>,
}

/// Three-level estimate from fine `f1`, medium `f2`, coarse `f3` (see the module documentation).
pub fn richardson(f1: f64, f2: f64, f3: f64) -> (Option<f64>, Option<f64>, Option<f64>) {
    let (e21, e32) = (f2 - f1, f3 - f2);
    let scale = f1.abs().max(f2.abs()).max(f3.abs()).max(1e-300);
    if e21.abs() <= 1e-12 * scale {
        // Fine and medium agree to round-off: nothing left to extrapolate.
        return (None, Some(f1), Some(0.0));
    }
    if e32 / e21 <= 0.0 {
        return (None, None, None);
    }
    let p = (e32 / e21).abs().ln().abs() / RATIO.ln();
    let rp = RATIO.powf(p);
    if rp.is_nan() || rp <= 1.0 + 1e-9 {
        return (Some(p), None, None);
    }
    let ext = (rp * f1 - f2) / (rp - 1.0);
    let gci = 1.25 * ((f1 - f2) / f1).abs() / (rp - 1.0);
    (Some(p), Some(ext), Some(gci))
}

/// Runs the study at `rpm` with `finest` as the finest level; the other levels coarsen it by
/// [`RATIO`] twice. Each level runs on a clone of `cfg` from a warm thermal state, converges its
/// cycle to `tol` (relative change of IMEP and trapped mass, at most `max_cycles`) and reports the
/// mean of the converged cycle. `cancel` stops between levels and cycles.
///
/// # Errors
/// A message if a level fails to build, to run or to converge, or if a coarse level falls outside
/// the allowed rate and cell ranges.
pub fn study(cfg: &EngineConfig, rpm: f64, finest: Level, tol: f64, max_cycles: usize, cancel: Option<&AtomicBool>) -> Result<Study, String> {
    let levels = [
        finest,
        Level { rate_multiplier: finest.rate_multiplier / RATIO, cell_scale: finest.cell_scale * RATIO },
        Level { rate_multiplier: finest.rate_multiplier / (RATIO * RATIO), cell_scale: finest.cell_scale * RATIO * RATIO },
    ];
    for l in &levels {
        if (snap_rate(l.rate_multiplier) - l.rate_multiplier).abs() > 1e-12 {
            return Err(tf!("{:.1} kHz est hors de la plage de fréquence interne", "{:.1} kHz is outside the internal rate range", l.rate_multiplier * 48.0));
        }
        if !(super::config::MIN_CELL_SCALE..=super::config::MAX_CELL_SCALE).contains(&l.cell_scale) {
            return Err(tf!("mailles × {} hors de la plage", "cells × {} out of range", l.cell_scale));
        }
    }
    let mut results = Vec::new();
    let mut numerics = Vec::new();
    let mut seconds = Vec::new();
    for l in &levels {
        if cancel.is_some_and(|c| c.load(Ordering::Relaxed)) {
            return Err(t!("annulé", "cancelled").into());
        }
        let t0 = std::time::Instant::now();
        let mut c = cfg.clone();
        c.rate_multiplier = l.rate_multiplier;
        c.double_precision = true;
        c.multirate = false;
        // Random cycles would hide the discretisation error.
        c.cyclic_variability = 0.0;
        c.cell_scale = l.cell_scale;
        c.thermal_start = ThermalStart::Warm;
        let mut e = Engine::new(c, AngularVelocity::from_rpm(rpm).si()).map_err(|e| e.to_string())?;
        e.warm_up(2).map_err(|e| e.to_string())?;
        e.reset_numerics();
        let r = e.run_until_converged(tol, max_cycles).map_err(|e| e.to_string())?;
        let r = r.ok_or_else(|| tf!("pas de convergence en {max_cycles} cycles à {:.0} kHz", "no convergence in {max_cycles} cycles at {:.0} kHz", l.rate_multiplier * 48.0))?;
        numerics.push(e.numerics());
        results.push(r);
        seconds.push(t0.elapsed().as_secs_f64());
    }
    type Getter = fn(&CycleResult) -> f64;
    let quantities: [(&'static str, &'static str, Getter); 8] = [
        (t!("PMI", "IMEP"), "bar", |r| r.imep / 1e5),
        (t!("PME", "BMEP"), "bar", |r| r.bmep / 1e5),
        (t!("Couple", "Torque"), "N·m", |r| r.torque),
        (t!("Remplissage", "Volumetric efficiency"), "", |r| r.volumetric_efficiency),
        (t!("CSE", "BSFC"), "g/kWh", |r| r.bsfc),
        ("p max", "bar", |r| r.p_max / 1e5),
        (t!("Angle de p max", "Angle of p max"), "°", |r| r.angle_p_max),
        (t!("T échappement", "Exhaust T"), "K", |r| r.exhaust_temperature),
    ];
    let estimates = quantities
        .iter()
        .map(|(name, unit, get)| {
            let values = [get(&results[0]), get(&results[1]), get(&results[2])];
            let (order, extrapolated, gci) = richardson(values[0], values[1], values[2]);
            Estimate { name, unit, values, order, extrapolated, gci }
        })
        .collect();
    Ok(Study { levels, results, numerics, seconds, estimates })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn richardson_recovers_a_second_order_sequence() {
        // f(h) = 10 + 3 h², h = 1, 2, 4.
        let f = |h: f64| 10.0 + 3.0 * h * h;
        let (p, ext, gci) = richardson(f(1.0), f(2.0), f(4.0));
        assert!((p.unwrap() - 2.0).abs() < 1e-12);
        assert!((ext.unwrap() - 10.0).abs() < 1e-12);
        // GCI = 1.25 |(13 - 22)/13| / 3.
        assert!((gci.unwrap() - 1.25 * 9.0 / 13.0 / 3.0).abs() < 1e-12);
    }

    #[test]
    fn oscillatory_and_converged_sequences() {
        assert_eq!(richardson(1.0, 1.1, 1.05), (None, None, None));
        assert_eq!(richardson(2.0, 2.0, 2.3), (None, Some(2.0), Some(0.0)));
    }
}
