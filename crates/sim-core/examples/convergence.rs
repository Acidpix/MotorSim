//! Discretisation error of an operating point: three-level refinement study with Richardson
//! extrapolation and grid convergence index (see `sim_core::engine::convergence`).
//!
//! `cargo run --release -p sim-core --example convergence -- <preset> [rpm] [finest_rate_khz] [finest_cell_scale]`
//! (defaults: 4000 rpm, the precision profile 192 kHz and cells × 0.5).

use sim_core::engine::config::PRECISION;
use sim_core::engine::convergence::{study, Level};
use sim_core::engine::EngineConfig;

fn main() {
    let path = std::env::args().nth(1).expect("usage: convergence <preset> [rpm] [rate_khz] [cell_scale]");
    let rpm: f64 = std::env::args().nth(2).and_then(|s| s.parse().ok()).unwrap_or(4000.0);
    let rate = std::env::args().nth(3).and_then(|s| s.parse::<f64>().ok()).map_or(PRECISION.rate_multiplier, |k| k / 48.0);
    let cells = std::env::args().nth(4).and_then(|s| s.parse().ok()).unwrap_or(PRECISION.cell_scale);
    let cfg = EngineConfig::load(&path).expect("preset");
    let s = study(&cfg, rpm, Level { rate_multiplier: rate, cell_scale: cells }, 1e-3, 40, None).expect("study");
    println!("{} at {rpm:.0} rpm", cfg.name);
    for ((l, n), t) in s.levels.iter().zip(&s.numerics).zip(&s.seconds) {
        println!(
            "  level {:5.1} kHz, cells x{:.2}: {t:6.1} s, {} steps, CFL sub-steps {}, burn limiter {}, outflow limiter {}",
            l.rate_multiplier * 48.0,
            l.cell_scale,
            n.steps,
            n.cfl_substeps,
            n.burn_limited,
            n.outflow_limited
        );
    }
    println!("\n  quantity           fine     medium     coarse   order   extrapolated   GCI(fine)");
    for e in &s.estimates {
        let o = e.order.map_or("    -".into(), |p| format!("{p:5.2}"));
        let x = e.extrapolated.map_or("           -".into(), |v| format!("{v:12.4}"));
        let g = e.gci.map_or("       -".into(), |g| format!("{:7.3} %", g * 100.0));
        println!("  {:14} {:10.4} {:10.4} {:10.4}   {o}   {x}   {g}   {}", e.name, e.values[0], e.values[1], e.values[2], e.unit);
    }
}
