//! Trajectory of a preset, to compare two builds or two settings of the solver.
//!
//! `cargo run --release -p sim-core --example trace -- <preset> <out.bin> [cycles] [rpm] [threads] [rate_khz] [cell_scale] [double|single] [free|imposed] [multi|single]`
//! writes, as little-endian `f64`, one row per 48 kHz sample: time (s), pressure of every cylinder (Pa),
//! mass flow at every mouth (kg/s). The first word is the row length. `free`: no brake, the speed follows from the
//! torque (instead of being imposed). `multi`: slow pipes advanced every second step (`simulation.multirate`).
//!
//! `… --example trace -- diff <a.bin> <b.bin>` prints the largest and RMS differences, relative to the
//! RMS of each signal of `a`.

use sim_core::engine::{config::snap_rate, Engine, EngineConfig};
use std::io::Write;

fn read(path: &str) -> (usize, Vec<f64>) {
    let b = std::fs::read(path).expect("trace file");
    let v: Vec<f64> = b.chunks_exact(8).map(|c| f64::from_le_bytes(c.try_into().unwrap())).collect();
    (v[0] as usize, v[1..].to_vec())
}

fn diff(a: &str, b: &str) {
    let ((n, a), (nb, b)) = (read(a), read(b));
    assert_eq!(n, nb, "traces of different engines");
    let rows = (a.len() / n).min(b.len() / n);
    for k in 1..n {
        let (mut mean, mut worst, mut sq) = (0.0, 0.0_f64, 0.0);
        for r in 0..rows {
            mean += a[r * n + k] / rows as f64;
        }
        let mut var = 0.0;
        for r in 0..rows {
            let d = b[r * n + k] - a[r * n + k];
            worst = worst.max(d.abs());
            sq += d * d;
            var += (a[r * n + k] - mean).powi(2);
        }
        let rms = (var / rows as f64).sqrt().max(1e-300);
        println!("  signal {k:2}: mean {mean:12.5e}, max diff {:9.2e}, rms diff {:9.2e} (relative to its rms variation)", worst / rms, (sq / rows as f64).sqrt() / rms);
    }
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    if args.first().map(String::as_str) == Some("diff") {
        return diff(&args[1], &args[2]);
    }
    let num = |i: usize, d: f64| args.get(i).and_then(|s| s.parse::<f64>().ok()).unwrap_or(d);
    let mut cfg = EngineConfig::load(&args[0]).expect("preset");
    cfg.threads = num(4, 1.0) as usize;
    if let Some(khz) = args.get(5).and_then(|s| s.parse::<f64>().ok()) {
        cfg.rate_multiplier = snap_rate(khz / 48.0);
    }
    cfg.cell_scale = num(6, cfg.cell_scale);
    if args.get(7).is_some_and(|s| s == "double") {
        cfg.double_precision = true;
    }
    if let Some(s) = args.get(9) {
        cfg.multirate = s == "multi";
    }
    let omega = num(3, 4000.0) * std::f64::consts::TAU / 60.0;
    let mut e = Engine::new(cfg, omega).expect("engine");
    if args.get(8).is_some_and(|s| s == "free") {
        e.load = sim_core::load::Load::Free;
    }
    let end = num(2, 6.0) * e.cycle_angle() / omega;
    let every = (1.0 / (48_000.0 * e.dt())).round().max(1.0) as u64;
    let n = e.n_cylinders();
    let mouths = e.ducts.as_ref().map_or(0, |d| d.mouth_flow.len());
    let mut out = vec![(1 + n + mouths) as f64];
    let mut k = 0u64;
    while e.time() < end {
        e.step().expect("step");
        k += 1;
        if k % every == 0 {
            out.push(e.time());
            out.extend((0..n).map(|c| e.cylinder_thermo(c).p));
            if let Some(d) = &e.ducts {
                out.extend_from_slice(&d.mouth_flow);
            }
        }
    }
    let bytes: Vec<u8> = out.iter().flat_map(|v| v.to_le_bytes()).collect();
    std::fs::File::create(&args[1]).and_then(|mut f| f.write_all(&bytes)).expect("write trace");
}
