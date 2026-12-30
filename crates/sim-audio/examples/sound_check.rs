//! Sound of every engine of the library through the real output stage, offline: levels, gain, WAV files.
//!
//! Usage: `cargo run --release -p sim-audio --example sound_check -- <out dir> [filter [rate_khz [reuse]]]`
//! (`-` keeps the default).
//! `rt` as fourth argument: no file; every engine runs in real time on a silent output, at idle then at 90 % of
//! its top speed, and the dropouts are counted.
//!
//! Each engine goes through the same scenario, heard from the rider's place: electric
//! start and idle, full-throttle run-up to 90 % of the top speed, hold, lift, then half speed at full and at part
//! throttle. The tracks (Pa, 48 kHz) are kept in `<out dir>/tracks`; `reuse` runs only the output stage on them.

use rtrb::RingBuffer;
use sim_audio::engine_model::EngineModel;
use sim_audio::loudness::{full_load_levels, gain_for, lufs};
use sim_audio::model::{AcousticFrame, FrameRenderer, ModelCommand, SimModel};
use sim_audio::physical::{AcousticOptions, PhysicalRenderer};
use sim_audio::runtime::{CallbackMixer, MixerShared, NullOutput, Runtime, RuntimeConfig};
use sim_audio::wav::write_mono_f32;
use sim_core::engine::{EngineConfig, dyno};
use std::path::Path;
use std::sync::Arc;

const RPM: f64 = 60.0 / std::f64::consts::TAU;
const FS: usize = 48_000;
/// Length of the scenario, s.
const SECONDS: f64 = 17.0;
/// Steady parts: name, start and end, s.
const POINTS: [(&str, f64, f64); 5] = [("idle", 3.5, 5.0), ("high", 9.5, 11.0), ("half", 13.5, 15.0), ("part", 15.7, 17.0), ("run-up", 5.0, 9.0)];

/// Pedal and imposed speed (rad/s) at time `t`; `idle` is the speed reached at 5 s.
fn drive(t: f64, idle: f64, top: f64) -> (f64, Option<f64>) {
    let (high, half) = (0.9 * top, 0.5 * top);
    match t {
        t if t < 5.0 => (0.0, None),
        t if t < 9.0 => (1.0, Some(idle + (high - idle) * (t - 5.0) / 4.0)),
        t if t < 11.0 => (1.0, Some(high)),
        t if t < 12.5 => (0.0, Some(high + (half - high) * (t - 11.0) / 1.5)),
        t if t < 15.0 => (1.0, Some(half)),
        _ => (0.3, Some(half)),
    }
}

/// Simulates the scenario: track names and interleaved frames in Pa.
fn simulate(path: &Path, rate_khz: Option<f64>) -> (Vec<String>, Vec<f32>) {
    let mut cfg = EngineConfig::load(path).expect("preset");
    if let Some(k) = rate_khz {
        cfg.rate_multiplier = sim_core::engine::config::snap_rate(k / 48.0);
    }
    cfg.throttle = 0.0;
    cfg.threads = 1;
    cfg.thermal_start = sim_core::engine::ThermalStart::Cold;
    let options = AcousticOptions { mic: [-0.3, 0.0, 0.9], ambient_t: cfg.ambient_temperature, ambient_p: cfg.ambient_pressure, ground_z: -0.6, ..AcousticOptions::default() };
    let top = dyno::top_speed(&cfg);
    let mut model = EngineModel::new(cfg).expect("engine");
    let rate = 1.0 / model.dt();
    let mut r = PhysicalRenderer::new(&model.layout(), rate, options).expect("renderer");
    let names = r.track_names();
    let (mut out, mut frame, mut all) = (vec![0f32; names.len()], AcousticFrame::default(), Vec::new());
    let (mut idle, mut cranking, mut pedal) = (0.0, false, -1.0);
    for n in 0..(SECONDS * rate) as usize {
        let t = n as f64 / rate;
        if t < 5.0 {
            idle = model.engine.omega();
            let crank = t > 0.3 && (cranking || t < 0.4) && idle * RPM < 1000.0;
            if crank != cranking {
                model.command(&ModelCommand::Starter(crank));
                cranking = crank;
            }
        } else if cranking {
            model.command(&ModelCommand::Starter(false));
            cranking = false;
        }
        let (th, speed) = drive(t, idle, top);
        if th != pedal {
            model.command(&ModelCommand::Throttle(th));
            pedal = th;
        }
        if speed.is_some() {
            model.command(&ModelCommand::HoldSpeed(speed));
        }
        model.step(&mut frame);
        if r.push(&frame, &mut out) {
            all.extend_from_slice(&out);
        }
        while r.pull(&mut out) {
            all.extend_from_slice(&out);
        }
    }
    eprintln!("{}: idle {:.0} rpm, top {:.0} rpm, error {:?}", path.display(), idle * RPM, top * RPM, model.telemetry().error);
    (names, all)
}

/// Runs one engine in real time on a silent output and prints its dropouts.
fn real_time(path: &Path) {
    let mut cfg = EngineConfig::load(path).expect("preset");
    cfg.throttle = 0.0;
    let top = dyno::top_speed(&cfg);
    let options = AcousticOptions { mic: [-0.3, 0.0, 0.9], ground_z: -0.6, ..AcousticOptions::default() };
    let model = EngineModel::new(cfg).expect("engine");
    let r = PhysicalRenderer::new(&model.layout(), 1.0 / model.dt(), options).expect("renderer");
    let mut rt = Runtime::start(model, Box::new(r), Box::new(NullOutput::default()), RuntimeConfig::default()).expect("runtime");
    let wait = |s: f64| std::thread::sleep(std::time::Duration::from_secs_f64(s));
    let _ = rt.send(ModelCommand::Starter(true));
    wait(1.0);
    let start = rt.stats().underruns;
    let _ = rt.send(ModelCommand::Starter(false));
    wait(1.5);
    let idle = rt.stats();
    let _ = rt.send(ModelCommand::Throttle(1.0));
    let _ = rt.send(ModelCommand::HoldSpeed(Some(0.9 * top)));
    wait(2.0);
    let high = rt.stats();
    println!("{}\tstart {start}\tidle {} (x{:.2})\thigh {} (x{:.2})", path.file_stem().expect("name").to_string_lossy(), idle.underruns - start, idle.rtf_achieved, high.underruns - idle.underruns, high.rtf_achieved);
}

/// Runs the output stage with the level gain `level` (full scale per Pa): samples at the device, and the gain of
/// the limiter (dB) for each block of 10 ms.
fn play(tracks: usize, frames: &[f32], level: f32) -> (Vec<f32>, Vec<f64>, Vec<f64>) {
    const BLOCK: usize = FS / 100;
    let (mut prod, cons) = RingBuffer::<f32>::new(4 * BLOCK * tracks);
    let shared = Arc::new(MixerShared::new(tracks, 200.0));
    let mut mixer = CallbackMixer::new(cons, Arc::clone(&shared), 1, FS as u32);
    shared.set_level_gain(level);
    shared.open_gate();
    let (mut y, mut gains, mut raised) = (Vec::new(), Vec::new(), Vec::new());
    for block in frames.chunks_exact(BLOCK * tracks) {
        block.iter().for_each(|&x| prod.push(x).expect("ring"));
        let mut out = [0f32; BLOCK];
        mixer.process(&mut out);
        y.extend_from_slice(&out);
        gains.push(20.0 * f64::from(shared.limiter_gain()).log10());
        raised.push(f64::from(shared.compressor_db()));
    }
    (y, gains, raised)
}

fn main() {
    let arg = |n: usize| std::env::args().nth(n).filter(|a| a != "-");
    let dir = std::path::PathBuf::from(arg(1).expect("output directory"));
    let (filter, rate, mode) = (arg(2).unwrap_or_default(), arg(3).and_then(|s| s.parse().ok()), arg(4).unwrap_or_default());
    let reuse = mode == "reuse";
    std::fs::create_dir_all(dir.join("tracks")).expect("output directory");
    let mut presets: Vec<_> = std::fs::read_dir(concat!(env!("CARGO_MANIFEST_DIR"), "/../../presets")).expect("presets").map(|e| e.expect("preset").path()).collect();
    presets.sort();
    if mode == "rt" {
        // One engine at a time: each takes the threads it would take in the application.
        presets.iter().filter(|p| p.to_string_lossy().contains(&filter)).for_each(|p| real_time(p));
        return;
    }
    println!("engine\tpoint\tmix_Pa_lufs\tout_lufs\tout_peak\tabove_0.7_%\tlimiter_min_dB\tlimiter_max_dB\tlimited_%\tcomp_min_dB\tcomp_max_dB");
    // One thread per engine (the result does not depend on the number of threads), a few engines at a time.
    let next = std::sync::Mutex::new(presets.into_iter());
    let workers = std::thread::available_parallelism().map_or(4, |n| n.get()).saturating_sub(4).clamp(1, 8);
    std::thread::scope(|scope| {
        for _ in 0..workers {
            scope.spawn(|| {
                while let Some(path) = { let mut n = next.lock().expect("queue"); n.next() } {
                    check(&path, &dir, &filter, rate, reuse);
                }
            });
        }
    });
}

/// One engine: tracks, output, WAV file and one line per steady part.
fn check(path: &Path, dir: &Path, filter: &str, rate: Option<f64>, reuse: bool) {
    let stem = path.file_stem().expect("name").to_string_lossy().into_owned();
    if !stem.contains(filter) {
        return;
    }
    let (raw, list) = (dir.join("tracks").join(format!("{stem}.f32")), dir.join("tracks").join(format!("{stem}.txt")));
    let (names, frames) = if reuse {
        let bytes = std::fs::read(&raw).expect("tracks of a former run");
        let names = std::fs::read_to_string(&list).expect("track names").lines().map(String::from).collect();
        (names, bytes.chunks_exact(4).map(|b| f32::from_le_bytes([b[0], b[1], b[2], b[3]])).collect())
    } else {
        let (names, frames) = simulate(path, rate);
        std::fs::write(&raw, frames.iter().flat_map(|v| v.to_le_bytes()).collect::<Vec<u8>>()).expect("tracks");
        std::fs::write(&list, names.join("\n")).expect("track names");
        (names, frames)
    };
    let mix: Vec<f32> = frames.chunks_exact(names.len()).map(|f| f.iter().sum()).collect();
    // Rider's place, as the frames were rendered; measured on a run of its own.
    let rider = |_: &_| vec![AcousticOptions { mic: [-0.3, 0.0, 0.9], ground_z: -0.6, ..AcousticOptions::default() }];
    let level = full_load_levels(&EngineConfig::load(path).expect("preset"), rider).expect("level")[0];
    let (y, gains, raised) = play(names.len(), &frames, gain_for(level));
    eprintln!("{stem}: full load {level:.1} LUFS re 1 Pa, gain {:.1} dB re 1/200 Pa", 20.0 * (f64::from(gain_for(level)) * 200.0).log10());
    write_mono_f32(&dir.join(format!("{stem}.wav")), &y).expect("wav");
    let mut report = String::new();
    for (name, a, b) in [("start", 0.3, 2.0)].into_iter().chain(POINTS) {
        let cut = |s: f64, rate: f64, len: usize| ((s * rate) as usize).min(len);
        let part = &y[cut(a, FS as f64, y.len())..cut(b, FS as f64, y.len())];
        let source = &mix[cut(a, FS as f64, mix.len())..cut(b, FS as f64, mix.len())];
        let g = &gains[cut(a, 100.0, gains.len())..cut(b, 100.0, gains.len())];
        let peak = part.iter().fold(0f32, |m, v| m.max(v.abs()));
        let loud = 100.0 * part.iter().filter(|v| v.abs() > 0.7).count() as f64 / part.len() as f64;
        let (lo, hi) = g.iter().fold((f64::MAX, f64::MIN), |(l, h), &x| (l.min(x), h.max(x)));
        let limited = 100.0 * g.iter().filter(|&&x| x < -0.5).count() as f64 / g.len().max(1) as f64;
        let c = &raised[cut(a, 100.0, raised.len())..cut(b, 100.0, raised.len())];
        let (cl, ch) = c.iter().fold((f64::MAX, f64::MIN), |(l, h), &x| (l.min(x), h.max(x)));
        report += &format!("{stem}\t{name}\t{:.1}\t{:.1}\t{peak:.3}\t{loud:.2}\t{lo:.1}\t{hi:.1}\t{limited:.1}\t{cl:.1}\t{ch:.1}\n", lufs(source), lufs(part));
    }
    print!("{report}");
}
