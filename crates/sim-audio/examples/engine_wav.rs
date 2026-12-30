//! Renders a driving scenario of an engine to WAV files (excerpts of the web site).
//!
//! Scenario `drive`: the engine is started (not recorded), then idle, three sharp blips, a full-throttle
//! run-up under load (speed imposed as on a dyno, up to 90 % of the top speed) and a lift-off back to idle.
//! The physical renderer turns the simulated mouth flows, jet state, cylinder pressure and impacts into
//! pressure at a microphone; the mix then goes through the output stage of the application (fixed gain of
//! the engine, tone, compressor, limiter). No sample, loop or pitch shifting is involved.
//!
//! Usage: `cargo run --release -p sim-audio --example engine_wav [-- seconds [preset [rate_khz [cell_scale [scenario [discharge]]]]]]`
//! (`-` keeps the default of an argument). Scenarios: `drive` (above), or `lift`: speed held at 4000 rpm,
//! full throttle for 3 s, then short releases (turbocharged engines).
//! A turbocharged engine is heard from the driver's place, the others from 1.5 m behind and to the side.
//! `discharge`: `atmosphere`, `recirculated` or `none`, for the blow-off valves (default: the preset's).
//! Output: `out/scenario_<preset>_<track>.wav` (physical tracks) and `out/scenario_<preset>_mix.wav` (as heard
//! in the application). `_<rate>k` is appended to `<preset>` when a rate is given, and the scenario when it is
//! not `drive`.

use rtrb::RingBuffer;
use sim_audio::engine_model::EngineModel;
use sim_audio::loudness::{full_load_levels, gain_for};
use sim_audio::model::{AcousticFrame, FrameRenderer, ModelCommand, SimModel};
use sim_audio::physical::{AcousticOptions, PhysicalRenderer};
use sim_audio::runtime::{CallbackMixer, MixerShared};
use sim_audio::wav::write_mono_f32;
use sim_core::engine::{EngineConfig, dyno};
use sim_core::engine::ducts::{Discharge, DuctLink};
use std::sync::Arc;

const RPM: f64 = 60.0 / std::f64::consts::TAU;
/// Time the engine takes to start and settle before the recording of `drive`, s.
const WARM_UP: f64 = 6.0;
/// Sharp blips of `drive`: start of each, then their common length, s.
const BLIPS: [f64; 3] = [3.0, 4.3, 5.6];
const BLIP: f64 = 0.22;
/// Run-up under load of `drive`: start and end, s.
const RUN_UP: (f64, f64) = (8.5, 14.0);

/// Throttle of the `drive` scenario (recorded time, s → 0..1).
fn throttle(t: f64) -> f64 {
    let blip = BLIPS.iter().any(|&b| t >= b && t < b + BLIP);
    if blip || (t >= RUN_UP.0 && t < RUN_UP.1) { 1.0 } else { 0.0 }
}

/// The mix in Pa through the output stage of the application, with the gain `level` (full scale per Pa).
fn output_stage(mix: &[f32], level: f32) -> Vec<f32> {
    const BLOCK: usize = 480;
    let (mut prod, cons) = RingBuffer::<f32>::new(4 * BLOCK);
    let shared = Arc::new(MixerShared::new(1, 200.0));
    let mut mixer = CallbackMixer::new(cons, Arc::clone(&shared), 1, 48_000);
    shared.set_level_gain(level);
    shared.open_gate();
    let mut y = Vec::with_capacity(mix.len());
    for block in mix.chunks_exact(BLOCK) {
        block.iter().for_each(|&x| prod.push(x).expect("ring"));
        let mut out = [0f32; BLOCK];
        mixer.process(&mut out);
        y.extend_from_slice(&out);
    }
    y
}

/// Throttle of the `lift` scenario: boost, then releases of 0.8 s.
fn throttle_lift(t: f64) -> f64 {
    match t {
        t if t < 3.0 => 1.0,
        t if t < 3.8 => 0.0,
        t if t < 5.3 => 1.0,
        t if t < 6.1 => 0.0,
        t if t < 7.6 => 1.0,
        _ => 0.0,
    }
}

fn main() {
    let seconds: f64 = std::env::args().nth(1).and_then(|s| s.parse().ok()).unwrap_or(20.0);
    let preset = std::env::args()
        .nth(2)
        .filter(|p| p != "-")
        .unwrap_or_else(|| concat!(env!("CARGO_MANIFEST_DIR"), "/../../presets/single_cylinder_4t_si_ducts.toml").into());
    let mut cfg = EngineConfig::load(&preset).expect("preset");
    let mut stem = std::path::Path::new(&preset).file_stem().map(|s| s.to_string_lossy().into_owned()).unwrap_or_default();
    if let Some(khz) = std::env::args().nth(3).and_then(|s| s.parse::<f64>().ok()) {
        cfg.rate_multiplier = sim_core::engine::config::snap_rate(khz / 48.0);
        stem += &format!("_{khz}k");
    }
    if let Some(k) = std::env::args().nth(4).and_then(|s| s.parse::<f64>().ok()) {
        cfg.cell_scale = k;
        stem += &format!("_x{k}");
    }
    let lift = std::env::args().nth(5).as_deref() == Some("lift");
    if lift {
        stem += "_lift";
    }
    if let Some(kind) = std::env::args().nth(6) {
        let to = Discharge::from_key(&kind).expect("discharge: atmosphere, recirculated or none");
        if let Some(d) = &mut cfg.ducts {
            for li in 0..d.links.len() {
                if let (Some(_), DuctLink::Valve { discharge, .. }) = (d.vent_mouth(li), &mut d.links[li]) {
                    *discharge = to;
                }
            }
        }
        stem += &format!("_{kind}");
    }
    let driver = lift || stem.contains("turbo");
    cfg.throttle = 0.0;
    cfg.thermal_start = sim_core::engine::ThermalStart::Cold;
    let options = AcousticOptions {
        mic: if driver { [-0.3, 0.0, 0.9] } else { [-1.5, 1.5, 0.3] },
        ambient_t: cfg.ambient_temperature,
        ambient_p: cfg.ambient_pressure,
        ground_z: -0.6,
        ..AcousticOptions::default()
    };
    let level = full_load_levels(&cfg, |_| vec![options.clone()]).expect("level")[0];
    let top = dyno::top_speed(&cfg);
    let mut model = EngineModel::new(cfg).expect("engine");
    let rate = 1.0 / model.dt();
    let mut r = PhysicalRenderer::new(&model.layout(), rate, options).expect("renderer");
    let names = r.track_names();
    let mut tracks: Vec<Vec<f32>> = vec![Vec::new(); names.len()];
    let mut out = vec![0f32; names.len()];
    let mut frame = AcousticFrame::default();

    let mut starter = !lift;
    if lift {
        model.command(&ModelCommand::HoldSpeed(Some(4000.0 * std::f64::consts::TAU / 60.0)));
    } else {
        model.command(&ModelCommand::Starter(true));
    }
    let mut last_throttle = -1.0;
    let warm_up = if lift { 0.0 } else { WARM_UP };
    let (mut idle, mut held) = (0.0, false);
    let steps = ((warm_up + seconds) * rate) as usize;
    let t0 = std::time::Instant::now();
    let (mut t_model, mut t_render) = (0.0f64, 0.0f64);
    for n in 0..steps {
        // Recorded time: negative during the warm-up.
        let t = n as f64 / rate - warm_up;
        let th = if lift { throttle_lift(t) } else { throttle(t) };
        if th != last_throttle {
            model.command(&ModelCommand::Throttle(th));
            last_throttle = th;
        }
        if starter && (model.engine.omega() * RPM > 1500.0 || t > -1.0) {
            model.command(&ModelCommand::Starter(false));
            starter = false;
        }
        if !lift {
            if t < RUN_UP.0 {
                idle = model.engine.omega();
            } else if t < RUN_UP.1 {
                let s = (t - RUN_UP.0) / (RUN_UP.1 - RUN_UP.0);
                model.command(&ModelCommand::HoldSpeed(Some(idle + (0.9 * top - idle) * s)));
                held = true;
            } else if held {
                model.command(&ModelCommand::HoldSpeed(None));
                held = false;
            }
        }
        let ts = std::time::Instant::now();
        model.step(&mut frame);
        let tr = std::time::Instant::now();
        t_model += (tr - ts).as_secs_f64();
        let produced = r.push(&frame, &mut out);
        t_render += tr.elapsed().as_secs_f64();
        let keep = t >= 0.0;
        if produced && keep {
            for (k, v) in out.iter().enumerate() {
                tracks[k].push(*v);
            }
        }
        while r.pull(&mut out) {
            if keep {
                for (k, v) in out.iter().enumerate() {
                    tracks[k].push(*v);
                }
            }
        }
        if n % (rate as usize / 2) == 0 {
            println!("{t:5.2} s  {:6.0} rpm  throttle {th:.1}", model.engine.omega() * RPM);
        }
    }
    println!(
        "simulated {seconds} s in {:.1} s: engine {:.1} µs/step, renderer {:.1} µs/step (budget {:.1} µs)",
        t0.elapsed().as_secs_f64(),
        t_model / steps as f64 * 1e6,
        t_render / steps as f64 * 1e6,
        1e6 / rate
    );

    let len = tracks[0].len();
    let mix: Vec<f32> = (0..len).map(|i| tracks.iter().map(|t| t[i]).sum()).collect();
    let peak = mix.iter().fold(0f32, |m, v| m.max(v.abs())).max(1e-6);
    std::fs::create_dir_all("out").expect("out dir");
    let path = std::path::PathBuf::from(format!("out/scenario_{stem}_mix.wav"));
    write_mono_f32(&path, &output_stage(&mix, gain_for(level))).expect("wav");
    println!("        mix: {level:.1} LUFS at full load -> {}", path.display());
    for (name, data) in names.iter().zip(&tracks) {
        let rms = (data.iter().map(|v| (*v as f64).powi(2)).sum::<f64>() / data.len() as f64).sqrt();
        let scaled: Vec<f32> = data.iter().map(|v| v / peak * 0.9).collect();
        let path = std::path::PathBuf::from(format!("out/scenario_{stem}_{name}.wav"));
        write_mono_f32(&path, &scaled).expect("wav");
        println!("{:>11}: {:6.1} dB SPL rms  -> {}", name, 20.0 * (rms.max(1e-9) / 20e-6).log10(), path.display());
    }
    println!("full scale = {:.0} Pa (shared by all files)", peak / 0.9);
}
