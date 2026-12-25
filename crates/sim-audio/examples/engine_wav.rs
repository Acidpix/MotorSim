//! Renders a driving scenario of the ducted single-cylinder engine to WAV files (milestones 2–3).
//!
//! Scenario: electric start from rest (decompressor, starter released above 1000 rpm), idle, two
//! throttle blips, then a full-throttle run-up held by the free crank (no load) and a release.
//! The physical renderer turns the simulated mouth flows, jet state, cylinder pressure and impacts
//! into pressure at a microphone 1.5 m behind and to the side of the engine, above a hard ground.
//! No sample, loop or pitch shifting is involved.
//!
//! Usage: `cargo run --release -p sim-audio --example engine_wav [-- seconds [preset [rate_khz [cell_scale [scenario [discharge]]]]]]`
//! (`-` keeps the default of an argument). Scenarios: `drive` (above), or `lift`: speed held at 4000 rpm,
//! full throttle for 3 s, then short releases, heard from the driver's place (turbocharged engines).
//! `discharge`: `atmosphere`, `recirculated` or `none`, for the blow-off valves (default: the preset's).
//! Output: `out/scenario_<preset>_<track>.wav` and `out/scenario_<preset>_mix.wav` (`_<rate>k` is
//! appended to `<preset>` when a rate is given, and the scenario when it is not `drive`).

use sim_audio::engine_model::EngineModel;
use sim_audio::model::{AcousticFrame, FrameRenderer, ModelCommand, SimModel};
use sim_audio::physical::{AcousticOptions, PhysicalRenderer};
use sim_audio::wav::write_mono_f32;
use sim_core::engine::EngineConfig;
use sim_core::engine::ducts::{Discharge, DuctLink};

/// Throttle command along the scenario (s → 0..1).
fn throttle(t: f64) -> f64 {
    match t {
        t if t < 3.5 => 0.0,
        t if t < 3.8 => 0.6,
        t if t < 5.0 => 0.0,
        t if t < 5.4 => 1.0,
        t if t < 6.5 => 0.0,
        t if t < 9.0 => 1.0,
        _ => 0.0,
    }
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
    let seconds: f64 = std::env::args().nth(1).and_then(|s| s.parse().ok()).unwrap_or(11.0);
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
    cfg.throttle = 0.0;
    cfg.thermal_start = sim_core::engine::ThermalStart::Cold;
    let options = AcousticOptions {
        mic: if lift { [-0.3, 0.0, 0.9] } else { [-1.5, 1.5, 0.3] },
        ambient_t: cfg.ambient_temperature,
        ambient_p: cfg.ambient_pressure,
        ground_z: -0.6,
        ..AcousticOptions::default()
    };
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
    let steps = (seconds * rate) as usize;
    let t0 = std::time::Instant::now();
    let (mut t_model, mut t_render) = (0.0f64, 0.0f64);
    for n in 0..steps {
        let t = n as f64 / rate;
        let th = if lift { throttle_lift(t) } else { throttle(t) };
        if th != last_throttle {
            model.command(&ModelCommand::Throttle(th));
            last_throttle = th;
        }
        if starter && (model.engine.omega() > 1000.0 * std::f64::consts::TAU / 60.0 || t > 5.0) {
            model.command(&ModelCommand::Starter(false));
            starter = false;
            println!("{t:5.2} s  starter released at {:.0} rpm", model.engine.omega() * 60.0 / std::f64::consts::TAU);
        }
        let ts = std::time::Instant::now();
        model.step(&mut frame);
        let tr = std::time::Instant::now();
        t_model += (tr - ts).as_secs_f64();
        let produced = r.push(&frame, &mut out);
        t_render += tr.elapsed().as_secs_f64();
        if produced {
            for (k, v) in out.iter().enumerate() {
                tracks[k].push(*v);
            }
        }
        while r.pull(&mut out) {
            for (k, v) in out.iter().enumerate() {
                tracks[k].push(*v);
            }
        }
        if n % (rate as usize / 2) == 0 {
            println!("{t:5.2} s  {:6.0} rpm  throttle {th:.1}", model.engine.omega() * 60.0 / std::f64::consts::TAU);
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
    for (name, data) in names.iter().zip(&tracks).chain(std::iter::once((&"mix".to_string(), &mix))) {
        let rms = (data.iter().map(|v| (*v as f64).powi(2)).sum::<f64>() / data.len() as f64).sqrt();
        let scaled: Vec<f32> = data.iter().map(|v| v / peak * 0.9).collect();
        let path = std::path::PathBuf::from(format!("out/scenario_{stem}_{name}.wav"));
        write_mono_f32(&path, &scaled).expect("wav");
        println!("{:>11}: {:6.1} dB SPL rms  -> {}", name, 20.0 * (rms.max(1e-9) / 20e-6).log10(), path.display());
    }
    println!("full scale = {:.0} Pa (shared by all files)", peak / 0.9);
}
