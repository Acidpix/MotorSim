//! Calibrates the maps of a preset and prints its `[ecu]` section.
//!
//! `cargo run --release -p sim-core --example ecu_calibrate -- <preset> [ve|all] [threads] [speed step, rpm] [load step, %]`

use sim_core::ecu::calibrate::{Options, column, finish};
use sim_core::engine::EngineConfig;
use std::sync::{Mutex, atomic::{AtomicBool, AtomicUsize, Ordering}};

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let mut cfg = EngineConfig::load(args.get(1).expect("usage: ecu_calibrate <preset> [ve|all] [threads]")).expect("preset");
    let all = args.get(2).is_none_or(|a| a == "all");
    let threads = args.get(3).and_then(|s| s.parse().ok()).unwrap_or(8);
    if let Some(step) = args.get(4).and_then(|s| s.parse::<f64>().ok()) {
        let top = sim_core::ecu::map_top(&cfg);
        cfg.ecu.set_speed_step(step * std::f64::consts::TAU / 60.0, top);
    }
    if let Some(step) = args.get(5).and_then(|s| s.parse::<f64>().ok()) {
        let c = cfg.clone();
        cfg.ecu.set_load_step(&c, step * 1e-2);
    }
    let opt = Options { ve: true, advance: all, knock_margin: 2f64.to_radians(), lambda: all };
    let (t, next, points, cancel) = (std::time::Instant::now(), AtomicUsize::new(0), AtomicUsize::new(0), AtomicBool::new(false));
    let out = Mutex::new(Vec::new());
    std::thread::scope(|s| {
        for _ in 0..threads {
            s.spawn(|| loop {
                let k = next.fetch_add(1, Ordering::Relaxed);
                if k >= cfg.ecu.ve.speeds().len() {
                    break;
                }
                let c = column(&cfg, k, &opt, &cancel, || { points.fetch_add(1, Ordering::Relaxed); }).expect("engine").unwrap();
                out.lock().unwrap().push((k, c));
            });
        }
    });
    let (mut missed, mut knock) = (0, 0);
    let mut columns = out.into_inner().unwrap();
    columns.sort_by_key(|c| c.0);
    for (k, c) in &columns {
        for (j, n) in c.iter().enumerate() {
            let i = cfg.ecu.ve.index(j, *k);
            if let Some(v) = n.ve { cfg.ecu.ve.values_mut()[i] = v }
            if let Some(v) = n.advance { cfg.ecu.advance.values_mut()[i] = v }
            if let Some(v) = n.lambda { cfg.ecu.lambda.values_mut()[i] = v }
            missed += usize::from(!n.reached);
            knock += usize::from(n.knock);
        }
    }
    let nodes: Vec<_> = columns.into_iter().map(|c| c.1).collect();
    finish(cfg.advance_start_speed, &mut cfg.ecu, &nodes);
    eprintln!("{:.0} s, {} points, {missed} nodes out of reach, {knock} limited by knock", t.elapsed().as_secs_f64(), points.load(Ordering::Relaxed));
    println!("{}", cfg.ecu.to_toml());
}
