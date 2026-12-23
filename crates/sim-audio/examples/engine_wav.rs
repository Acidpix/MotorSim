//! Renders the sound of the ducted single-cylinder engine to WAV files (milestone 2).
//!
//! The engine is warmed up, then held by the dynamometer on a slow speed ramp. At every internal
//! step the mass flow leaving each open pipe end (snorkel mouth, tailpipe) feeds a monopole source;
//! the microphone sits 1 m behind and to the side of the engine. No sample, loop or pitch shifting:
//! the waveform is the radiated pressure computed from the simulated flows.
//!
//! Usage: `cargo run --release -p sim-audio --example engine_wav -- [rpm_start] [rpm_end] [seconds]`
//! Output: `out/engine_<a>-<b>rpm_{intake,exhaust,mix}.wav`.

use sim_audio::{OfflineRenderer, SourceSpec};
use sim_core::engine::{EngineConfig, SingleCylinderEngine};
use sim_core::units::AngularVelocity;

fn main() {
    let args: Vec<f64> = std::env::args().skip(1).filter_map(|s| s.parse().ok()).collect();
    let rpm_a = args.first().copied().unwrap_or(2000.0);
    let rpm_b = args.get(1).copied().unwrap_or(7000.0);
    let seconds = args.get(2).copied().unwrap_or(6.0);
    let preset = concat!(env!("CARGO_MANIFEST_DIR"), "/../../presets/single_cylinder_4t_si_ducts.toml");
    let cfg = EngineConfig::load(preset).expect("preset");
    let t_amb = cfg.ambient_temperature;
    let mut e = SingleCylinderEngine::new(cfg, AngularVelocity::from_rpm(rpm_a).0).expect("engine");
    println!("warming up at {rpm_a} rpm…");
    e.warm_up(2).expect("warm-up");
    e.run_cycles(4).expect("settle");

    let (mouths, _) = e.mouths();
    let sources: Vec<SourceSpec> = mouths.iter().map(|m| SourceSpec { track: m.track.clone(), position: m.position }).collect();
    // Microphone 1 m behind, 1 m to the side, at mouth height (crankshaft centre = origin).
    let mic = [-1.0, 1.0, 0.2];
    let rate = 1.0 / e.dt();
    let mut r = OfflineRenderer::new(rate, sources, mic, t_amb).expect("renderer");
    let steps = (seconds * rate) as usize;
    let mut flows = vec![0.0; mouths.len()];
    let t0 = std::time::Instant::now();
    for n in 0..steps {
        let x = n as f64 / steps as f64;
        e.set_speed(AngularVelocity::from_rpm(rpm_a + (rpm_b - rpm_a) * x).0);
        e.step().expect("step");
        flows.copy_from_slice(e.mouths().1);
        // The renderer starts from zero flow: fade the flows in over 20 ms so that the first sample
        // is not a step (whose derivative would be a spurious click).
        let fade_in = ((n as f64 / rate) / 0.02).min(1.0);
        let faded: Vec<f64> = flows.iter().map(|q| q * fade_in).collect();
        r.push(&faded);
        if n % (steps / 10).max(1) == 0 {
            println!("{:5.1} s  {:6.0} rpm", n as f64 / rate, e.omega() * 60.0 / std::f64::consts::TAU);
        }
    }
    // Bring the flows smoothly to rest so the render does not end on a step (renderer assumption).
    let fade = (0.02 * rate) as usize;
    for i in 0..fade {
        let k = 1.0 - i as f64 / fade as f64;
        let f: Vec<f64> = flows.iter().map(|q| q * k).collect();
        r.push(&f);
    }
    println!("simulated {seconds} s in {:.1} s", t0.elapsed().as_secs_f64());
    let tracks = r.finish();
    std::fs::create_dir_all("out").expect("out dir");
    let base = format!("engine_{rpm_a:.0}-{rpm_b:.0}rpm");
    let rep = tracks.write_wav(std::path::Path::new("out"), &base).expect("wav");
    println!("full scale = {:.1} Pa ({:.1} dB SPL peak at the microphone)", rep.pa_per_full_scale, 20.0 * (rep.pa_per_full_scale / 20e-6).log10());
    for f in rep.files {
        println!("wrote {}", f.display());
    }
}
