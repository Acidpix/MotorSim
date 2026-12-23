//! Milestone 5: inline-4 with plenum, 4-2-1 manifold and silencer.
//!
//! `cargo run --release -p sim-core --example multicylinder [preset]`

use std::time::Instant;

use sim_core::engine::{Engine, EngineConfig};
use sim_core::units::AngularVelocity;

fn main() {
    let path = std::env::args().nth(1).unwrap_or_else(|| concat!(env!("CARGO_MANIFEST_DIR"), "/../../presets/inline4_4t_si.toml").into());
    let cfg = EngineConfig::load(&path).expect("preset");
    println!("{}", cfg.name);
    println!(
        "firing angles: {:?} deg",
        cfg.cylinders.iter().map(|c| c.firing_angle.to_degrees().round()).collect::<Vec<_>>()
    );

    // Real-time factor at 3000 rpm.
    let mut e = Engine::new(cfg.clone(), AngularVelocity::from_rpm(3000.0).0).unwrap();
    let cells: usize = e.ducts.as_ref().map(|d| d.pipes.iter().map(|p| p.n_cells()).sum()).unwrap_or(0);
    let threads = e.ducts.as_ref().map(|d| d.threads()).unwrap_or(1);
    e.run_cycles(3).unwrap(); // past the start-up transient
    let substeps = |e: &Engine| e.ducts.as_ref().map(|d| d.pipes.iter().map(|p| p.substeps()).sum::<u64>()).unwrap_or(0);
    let s0 = substeps(&e);
    let t = Instant::now();
    let steps = 48_000;
    for _ in 0..steps {
        e.step().unwrap();
    }
    let per_step = t.elapsed().as_secs_f64() / steps as f64;
    println!(
        "{cells} cells, {threads} threads: {:.1} µs/step, real-time factor x{:.2} ({} CFL sub-steps)",
        per_step * 1e6,
        e.dt() / per_step,
        substeps(&e) - s0
    );

    println!("\n  rpm   IMEP   BMEP  torque  power    VE   BSFC  p_max  T_exh  cyl IMEP (bar)");
    for rpm in [1500.0, 2500.0, 3500.0, 4500.0, 5500.0, 6500.0] {
        let mut e = Engine::new(cfg.clone(), AngularVelocity::from_rpm(rpm).0).unwrap();
        e.warm_up(2).unwrap();
        let r = e.run_until_converged(0.005, 25).unwrap().unwrap();
        let per: Vec<String> = r.cylinders.iter().map(|c| format!("{:.2}", c.imep / 1e5)).collect();
        println!(
            "{:5.0} {:6.2} {:6.2} {:7.1} {:6.1} {:5.2} {:6.0} {:6.1} {:6.0}  [{}]",
            r.rpm,
            r.imep / 1e5,
            r.bmep / 1e5,
            r.torque,
            r.power / 1e3,
            r.volumetric_efficiency,
            r.bsfc,
            r.p_max / 1e5,
            r.exhaust_temperature,
            per.join(" ")
        );
    }
}
