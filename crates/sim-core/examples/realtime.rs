//! Real-time factor of a preset: cost of one internal step at 4000 rpm.
//!
//! `cargo run --release -p sim-core --example realtime -- <preset> [threads] [rate_khz] [cell_scale] [held|-] [multi|single|-] [free|imposed]`
//! (`threads` 0 = automatic; `rate_khz` from 20 to 192, default the preset's; `cell_scale` factor
//! on the pipe cell sizes, default the preset's). With `--features fine-profile`, a finer breakdown (use it
//! on 1 thread). `free`: the crank is integrated, as in the application, with a flywheel heavy enough to keep
//! the speed; otherwise the speed is imposed, which skips the crank dynamics.

use sim_core::engine::{config::snap_rate, Engine, EngineConfig};

fn main() {
    // As the simulation thread of the application.
    sim_core::threads::raise_priority();
    let path = std::env::args().nth(1).expect("usage: realtime <preset> [threads] [rate_khz]");
    let mut cfg = EngineConfig::load(path).expect("preset");
    cfg.threads = std::env::args().nth(2).and_then(|s| s.parse().ok()).unwrap_or(0);
    if let Some(khz) = std::env::args().nth(3).and_then(|s| s.parse::<f64>().ok()) {
        cfg.rate_multiplier = snap_rate(khz / 48.0);
    }
    if let Some(k) = std::env::args().nth(4).and_then(|s| s.parse::<f64>().ok()) {
        cfg.cell_scale = k;
    }
    if std::env::args().nth(5).as_deref() == Some("held") {
        cfg.valve_substeps = false;
    }
    if let Some(s) = std::env::args().nth(6) {
        cfg.multirate = s == "multi";
    }
    let t = std::time::Instant::now();
    let free = std::env::args().nth(7).as_deref() == Some("free");
    if free {
        cfg.crank.j0 *= 1e4;
    }
    let mut e = Engine::new(cfg, 4000.0 * std::f64::consts::TAU / 60.0).expect("engine");
    if free {
        e.load = sim_core::load::Load::Free;
    }
    let build = t.elapsed().as_secs_f64();
    let substeps = |e: &Engine| e.ducts.as_ref().map_or(0, |d| d.pipes.iter().map(|p| p.substeps()).sum::<u64>());
    let cells: usize = e.ducts.as_ref().map_or(0, |d| d.pipes.iter().map(|p| p.n_cells()).sum());
    let slow: usize = e.ducts.as_ref().map_or(0, |d| d.pipes.iter().zip(d.slow_pipes()).filter(|(_, s)| **s).map(|(p, _)| p.n_cells()).sum());
    let threads = e.ducts.as_ref().map_or(1, |d| d.threads());
    for _ in 0..2000 {
        e.step().expect("step");
    }
    let s0 = substeps(&e);
    e.reset_profile();
    // Whole engine cycles, each timed: the best one is the least disturbed by the other programs.
    let cycle = (e.cycle_angle() / (e.omega() * e.dt())).round() as usize;
    let cycles = 20;
    let n = cycles * cycle;
    #[cfg(all(feature = "fine-profile", target_arch = "x86_64"))]
    let c0 = {
        sim_core::prof::reset();
        sim_core::prof::counter()
    };
    let t = std::time::Instant::now();
    let mut best = f64::INFINITY;
    for _ in 0..cycles {
        let t = std::time::Instant::now();
        for _ in 0..cycle {
            e.step().expect("step");
        }
        best = best.min(t.elapsed().as_secs_f64() / cycle as f64);
    }
    let per_step = t.elapsed().as_secs_f64() / n as f64;
    #[cfg(all(feature = "fine-profile", target_arch = "x86_64"))]
    let (fine_total, fine) = (sim_core::prof::counter() - c0, sim_core::prof::cycles());
    println!(
        "{} cyl, {cells} cells ({slow} slow), {threads} threads, {:.1} kHz: {:.1} µs/step, real-time factor x{:.2} \
         (build {build:.2} s, {:.2} CFL sub-steps per step)",
        e.n_cylinders(),
        1e-3 / e.dt(),
        per_step * 1e6,
        e.dt() / per_step,
        (substeps(&e) - s0) as f64 / n as f64
    );
    #[cfg(all(feature = "fine-profile", target_arch = "x86_64"))]
    {
        // The counter runs at a constant rate: calibrated on the run itself.
        let us = per_step * 1e6 / fine_total as f64;
        for (name, c) in sim_core::prof::NAMES.iter().zip(fine) {
            println!("  {name:<20} {:6.2} µs/step", c as f64 * us);
        }
    }
    let names = ["prepare", "parallel", "book", "tail"];
    let parts: Vec<String> = names.iter().zip(e.profile().micros_per_step()).map(|(n, t)| format!("{n} {t:.1}")).collect();
    println!("  best cycle: {:.2} µs/step", best * 1e6);
    println!("  µs/step by phase: {}", parts.join(", "));
    // Work the real-time runtime does on the simulation thread besides the steps: a checkpoint
    // clone at every cycle start, a telemetry snapshot at 60 Hz.
    let t = std::time::Instant::now();
    for _ in 0..20 {
        std::hint::black_box(e.clone());
    }
    let clone = t.elapsed().as_secs_f64() / 20.0;
    let t = std::time::Instant::now();
    for _ in 0..20 {
        std::hint::black_box(e.snapshot());
    }
    let snap = t.elapsed().as_secs_f64() / 20.0;
    println!("  checkpoint clone {:.0} µs, telemetry snapshot {:.0} µs", clone * 1e6, snap * 1e6);
}
