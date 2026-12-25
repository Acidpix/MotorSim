//! Crank pin phasing and firing sequence (architecture §37.6).
//!
//! The angle at which each cylinder fires, after cylinder 1, carries both: a piston passes top dead centre once per
//! turn at the phase of its crank pin, and fires at one of the two passages of a four-stroke cycle. Uneven firing
//! follows by itself in the torque, the gas dynamics and the sound.
//!
//! The *crank phase* of a cylinder is how far its pin follows that of cylinder 1 (0 to 360°), the banks being taken
//! into account: the two cylinders of a common pin have the same phase.

use super::config::{Arrangement, EngineConfig};
use super::conversion::firing_order;
use crate::t;
use std::f64::consts::TAU;

/// Two angles equal on a circle of `period`, to 0.01°.
fn same(a: f64, b: f64, period: f64) -> bool {
    let d = (a - b).rem_euclid(period);
    d.min(period - d) < 2e-4
}

/// Direction of the bank of cylinder `c` after that of cylinder 1, rad.
fn bank_offset(cfg: &EngineConfig, c: usize) -> f64 {
    let angle = match cfg.arrangement {
        Arrangement::Inline => 0.0,
        Arrangement::V { bank_angle } => bank_angle,
        Arrangement::Flat => std::f64::consts::PI,
    };
    (cfg.cylinders[c].bank as f64 - cfg.cylinders[0].bank as f64) * angle
}

/// Crank phase of cylinder `c` (0-based), rad, in ]0, 2π]: an in-phase pin reads 360°, as twins are named.
pub fn crank_phase(cfg: &EngineConfig, c: usize) -> f64 {
    let p = (cfg.cylinders[c].firing_angle - bank_offset(cfg, c)).rem_euclid(TAU);
    if p < 1e-6 { TAU } else { p }
}

/// Moves the crank pin of cylinder `c`; it keeps firing on the turn nearest to the present one.
pub fn set_crank_phase(cfg: &mut EngineConfig, c: usize, phase: f64) {
    let cycle = cfg.cycle_angle();
    let now = cfg.cylinders[c].firing_angle;
    let first = (phase + bank_offset(cfg, c)).rem_euclid(TAU);
    let gap = |f: f64| { let d = (f - now).rem_euclid(cycle); d.min(cycle - d) };
    let turns = cfg.revolutions_per_cycle().round() as usize;
    let best = (0..turns).map(|k| first + k as f64 * TAU).min_by(|a, b| (gap(*a) + 1e-9 * a).total_cmp(&(gap(*b) + 1e-9 * b)));
    cfg.cylinders[c].firing_angle = best.unwrap_or(first).rem_euclid(cycle);
}

/// Sets the firing angle of cylinder `c` after cylinder 1.
pub fn set_firing_angle(cfg: &mut EngineConfig, c: usize, angle: f64) {
    cfg.cylinders[c].firing_angle = angle.rem_euclid(cfg.cycle_angle());
}

/// Present firing sequence, 1-based, from cylinder 1 (cylinders firing together: in numbering order).
pub fn sequence(cfg: &EngineConfig) -> Vec<usize> {
    let mut v: Vec<usize> = (0..cfg.cylinders.len()).collect();
    v.sort_by(|a, b| cfg.cylinders[*a].firing_angle.total_cmp(&cfg.cylinders[*b].firing_angle));
    v.into_iter().map(|c| c + 1).collect()
}

/// Makes the cylinders fire in `order` (1-based), at the present intervals. The crank follows.
pub fn set_sequence(cfg: &mut EngineConfig, order: &[usize]) -> Result<(), String> {
    let n = cfg.cylinders.len();
    let mut sorted = order.to_vec();
    sorted.sort_unstable();
    if sorted != (1..=n).collect::<Vec<_>>() {
        return Err(crate::tf!("l'ordre d'allumage doit citer une fois chaque cylindre de 1 à {n}", "the firing order must name each cylinder from 1 to {n} once"));
    }
    let slots: Vec<f64> = sequence(cfg).iter().map(|c| cfg.cylinders[c - 1].firing_angle).collect();
    let first = order.iter().position(|c| *c == 1).unwrap_or(0);
    for (k, slot) in slots.into_iter().enumerate() {
        cfg.cylinders[order[(first + k) % n] - 1].firing_angle = slot;
    }
    Ok(())
}

/// A usual crankshaft of an engine: its name and the firing angles it gives, rad.
pub type Crank = (&'static str, Vec<f64>);

/// Usual crankshafts for the arrangement and cylinder count of `cfg`; the first one fires evenly.
pub fn usual_cranks(cfg: &EngineConfig) -> Vec<Crank> {
    let n = cfg.cylinders.len();
    let cycle = cfg.cycle_angle();
    let two_stroke = cfg.two_stroke.is_some();
    let deg = |v: &[f64]| v.iter().map(|a| a.to_radians()).collect::<Vec<f64>>();
    let ordered = |order: &[usize], step: f64| {
        let mut f = vec![0.0; order.len()];
        order.iter().enumerate().for_each(|(k, c)| f[c - 1] = k as f64 * step);
        f
    };
    let even = ordered(&firing_order(cfg.arrangement, n), cycle / n as f64);
    // Both cylinders of a pair on one pin: the right one follows by the angle between the banks.
    let common = |angle: f64| {
        let left = ordered(&firing_order(Arrangement::Inline, n / 2), cycle / (n / 2) as f64);
        // A V-twin fires on the next turn: 270° then 450° at 90°.
        let turn = if n == 2 && !two_stroke { TAU } else { 0.0 };
        (0..n).map(|c| (left[c / 2] + (c % 2) as f64 * (angle + turn)).rem_euclid(cycle)).collect::<Vec<f64>>()
    };
    let mut v: Vec<Crank> = match (cfg.arrangement, n, two_stroke) {
        (Arrangement::Inline, 2, false) => vec![(t!("360° (réguliers)", "360° (even)"), even), ("180°", deg(&[0.0, 180.0])), ("270°", deg(&[0.0, 270.0]))],
        (Arrangement::Inline, 2, true) => vec![(t!("180° (réguliers)", "180° (even)"), even), (t!("360° (simultanés)", "360° (together)"), vec![0.0; 2])],
        // T crank of recent triples: pins at 90°, firing every 180°, 270°, 270°.
        (Arrangement::Inline, 3, false) => vec![(t!("120° (réguliers)", "120° (even)"), even), (t!("en T, 90°", "T, 90°"), deg(&[0.0, 180.0, 450.0]))],
        // Cross-plane four: 1-3-2-4 every 270°, 180°, 90°, 180°.
        (Arrangement::Inline, 4, false) => vec![(t!("plan, 180°", "flat, 180°"), even), (t!("croisé, 90°", "cross, 90°"), deg(&[0.0, 450.0, 270.0, 540.0]))],
        (Arrangement::Inline, ..) => vec![(t!("réguliers", "even"), even)],
        (Arrangement::V { bank_angle }, ..) => {
            let mut v = vec![(t!("réguliers", "even"), even), (t!("manetons communs", "common pins"), common(bank_angle))];
            // Cross-plane V8: even firing, two successive firings on the same bank. The mirror image of
            // 1-8-4-3-6-5-7-2, for a crankshaft that goes from the odd bank to the even one.
            if n == 8 && !two_stroke && same(bank_angle, TAU / 4.0, TAU) {
                v.push((t!("croisé, 90°", "cross, 90°"), ordered(&[1, 2, 7, 5, 6, 3, 4, 8], cycle / 8.0)));
            }
            v
        }
        (Arrangement::Flat, ..) => {
            let mut v = vec![(t!("réguliers", "even"), even), (t!("manetons communs", "common pins"), common(std::f64::consts::PI))];
            // Boxer: the two pistons of a facing pair reach top dead centre together and fire one turn apart.
            if !two_stroke {
                let left = ordered(&firing_order(Arrangement::Inline, n / 2), cycle / n as f64);
                v.push(("boxer", (0..n).map(|c| (left[c / 2] + (c % 2) as f64 * TAU).rem_euclid(cycle)).collect()));
            }
            v
        }
    };
    // Same firing angles under two names (a V whose even firing already has common pins): one entry.
    let mut seen: Vec<Vec<f64>> = Vec::new();
    v.retain(|c| {
        let new = !seen.iter().any(|s| s.iter().zip(&c.1).all(|(a, b)| same(*a, *b, cycle)));
        seen.push(c.1.clone());
        new
    });
    v
}

/// Place in [`usual_cranks`] of the present crankshaft; their number when it is none of them.
pub fn crank_index(cfg: &EngineConfig) -> usize {
    let all = usual_cranks(cfg);
    all.iter().position(|c| c.1.iter().zip(&cfg.cylinders).all(|(a, p)| same(*a, p.firing_angle, cfg.cycle_angle()))).unwrap_or(all.len())
}

/// Fits a usual crankshaft; the index after the last one (custom) keeps the present one.
pub fn set_crank(cfg: &mut EngineConfig, index: usize) {
    if let Some(c) = usual_cranks(cfg).get(index) {
        cfg.cylinders.iter_mut().zip(&c.1).for_each(|(p, a)| p.firing_angle = *a);
    }
}

/// Changes the angle between the banks. Common crank pins stay common, so the firing intervals follow the angle.
pub fn set_bank_angle(cfg: &mut EngineConfig, angle: f64) -> Result<(), String> {
    let Arrangement::V { bank_angle } = cfg.arrangement else { return Err("not a V engine".into()) };
    let shared = (0..cfg.cylinders.len()).step_by(2).all(|c| c + 1 < cfg.cylinders.len() && same(crank_phase(cfg, c), crank_phase(cfg, c + 1), TAU));
    if shared && crank_index(cfg) != 0 {
        let cycle = cfg.cycle_angle();
        cfg.cylinders.iter_mut().filter(|c| c.bank == 1).for_each(|c| c.firing_angle = (c.firing_angle + angle - bank_angle).rem_euclid(cycle));
    }
    cfg.arrangement = Arrangement::V { bank_angle: angle };
    Ok(())
}
