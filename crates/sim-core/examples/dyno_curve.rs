//! Full-load curve of a preset at full precision, to compare two builds of the solver.
//!
//! `cargo run --release -p sim-core --example dyno_curve -- <preset> <out.csv> [points]`: the operating points
//! of the bench of the application (settled cycles, `engine::dyno::Bench`) over the range of the engine. The numbers
//! are written so that they read back exactly: two builds with the same results give the same file.

use sim_core::engine::EngineConfig;
use sim_core::engine::dyno::{Bench, speed_range};

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let mut cfg = EngineConfig::load(&args[0]).expect("preset");
    // One point per core: the results do not depend on the number of threads of an engine.
    cfg.threads = 1;
    let n = args.get(2).and_then(|s| s.parse::<usize>().ok()).unwrap_or(6).max(2);
    let (lo, hi) = speed_range(&cfg);
    let cfg = &cfg;
    let rows: Vec<String> = std::thread::scope(|s| {
        let points: Vec<_> = (0..n)
            .map(|k| {
                // Just below the limiter, which cuts the spark.
                let omega = lo + (0.99 * hi - lo) * k as f64 / (n - 1) as f64;
                s.spawn(move || {
                    let (r, settled) = Bench::new(cfg, omega).and_then(|mut b| b.settle()).expect("point");
                    format!("{:?},{settled},{:?},{:?},{:?},{:?},{:?},{:?},{:?},{:?},{:?}", r.rpm, r.torque, r.power, r.imep, r.bmep, r.volumetric_efficiency, r.bsfc, r.p_max, r.exhaust_temperature, r.knock_angle)
                })
            })
            .collect();
        points.into_iter().map(|p| p.join().expect("thread")).collect()
    });
    let head = "rpm,settled,torque_nm,power_w,imep_pa,bmep_pa,ve,bsfc_g_kwh,p_max_pa,egt_k,knock";
    std::fs::write(&args[1], format!("{head}\n{}\n", rows.join("\n"))).expect("write");
}
