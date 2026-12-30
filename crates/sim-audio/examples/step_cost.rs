//! Cost of what the simulation thread does at each step in real time: engine step, sound rendering, checkpoint.
//!
//! `cargo run --release -p sim-audio --example step_cost -- <preset> [threads]` (4000 rpm, wide open, no sound card).

use sim_audio::engine_model::EngineModel;
use sim_audio::model::{AcousticFrame, FrameRenderer, SimModel};
use sim_audio::physical::{AcousticOptions, PhysicalRenderer};
use sim_core::engine::{Engine, EngineConfig};
use std::time::Instant;

fn main() {
    sim_core::threads::raise_priority();
    let mut cfg = EngineConfig::load(std::env::args().nth(1).expect("preset")).expect("preset");
    cfg.threads = std::env::args().nth(2).and_then(|s| s.parse().ok()).unwrap_or(0);
    let omega = 4000.0 * std::f64::consts::TAU / 60.0;
    let mut model = EngineModel::from_engine(Engine::new(cfg, omega).expect("engine"));
    let mut renderer = PhysicalRenderer::new(&model.layout(), 1.0 / model.dt(), AcousticOptions::default()).expect("renderer");
    let mut out = vec![0.0; renderer.track_names().len()];
    let mut frame = AcousticFrame::default();
    let cycle = (model.cycle_angle() / (omega * model.dt())).round() as usize;
    let mut kept = std::collections::VecDeque::from(vec![model.clone(); 20]);
    (0..2000).for_each(|_| model.step(&mut frame));
    let (cycles, mut parts) = (30, [0.0; 3]);
    let start = Instant::now();
    for _ in 0..cycles {
        for _ in 0..cycle {
            let t0 = Instant::now();
            model.step(&mut frame);
            let t1 = Instant::now();
            std::hint::black_box(renderer.push(&frame, &mut out));
            parts[0] += (t1 - t0).as_secs_f64();
            parts[1] += t1.elapsed().as_secs_f64();
        }
        let t = Instant::now();
        kept.push_back(model.clone());
        kept.pop_front();
        parts[2] += t.elapsed().as_secs_f64();
    }
    let n = (cycles * cycle) as f64;
    let total = start.elapsed().as_secs_f64() / n;
    let [step, sound, copy] = parts.map(|p| p / n * 1e6);
    println!("µs per step: engine {step:.2}, sound {sound:.2}, checkpoint {copy:.2}, all {:.2} (real time x{:.2})", total * 1e6, model.dt() / total);
}
