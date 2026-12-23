//! Real-time engine sound (milestone 3): start the engine with the starter, play with the throttle,
//! slow the simulation down to watch the cycle. Every sample is radiated pressure computed from the
//! simulated flows, cylinder pressure and impacts.
//!
//! Usage: `cargo run --release -p sim-audio --example realtime [-- preset.toml]`, then type commands
//! followed by Enter:
//!
//! | command        | effect                                                        |
//! |----------------|---------------------------------------------------------------|
//! | `s`            | press the starter (released automatically above 1000 rpm / 5 s) |
//! | `t 0.3`        | throttle 0..1                                                 |
//! | `i`            | ignition on/off                                               |
//! | `a 20`         | spark advance, degrees BTDC                                   |
//! | `v 10.5`       | battery voltage, V (weak battery)                            |
//! | `slow 0.001`   | slowed simulation (sound fades out)                           |
//! | `rt`           | back to real time                                             |
//! | `p`            | pause                                                         |
//! | `deg 5`        | step 5 crank degrees (in pause)                               |
//! | `back`         | rewind to the start of the current cycle                      |
//! | `mute <track>` / `solo <track>` / `all` | track mixing (intake, exhaust, jet, structure, mechanical) |
//! | `q`            | quit                                                          |

use sim_audio::engine_model::EngineModel;
use sim_audio::model::ModelCommand;
use sim_audio::physical::{AcousticOptions, PhysicalRenderer};
use sim_audio::runtime::{Runtime, SpeedMode, StepAmount};
use sim_audio::model::SimModel;
use sim_core::engine::EngineConfig;
use std::io::BufRead;
use std::sync::mpsc;
use std::time::{Duration, Instant};

fn main() {
    let preset = std::env::args()
        .nth(1)
        .unwrap_or_else(|| concat!(env!("CARGO_MANIFEST_DIR"), "/../../presets/single_cylinder_4t_si_ducts.toml").to_string());
    let mut cfg = EngineConfig::load(&preset).expect("preset");
    cfg.throttle = 0.0;
    // Cold engine: walls, coolant and oil at ambient temperature, as before a real first start.
    cfg.thermal_start = sim_core::engine::ThermalStart::Cold;
    let t_amb = cfg.ambient_temperature;
    let p_amb = cfg.ambient_pressure;
    let model = EngineModel::new(cfg).expect("engine");
    let rate = 1.0 / model.dt();
    // Listener 1.5 m behind and 1.5 m to the side of the engine, ear height above a hard ground
    // 0.6 m below the crankshaft.
    let options = AcousticOptions { mic: [-1.5, 1.5, 0.3], ambient_t: t_amb, ambient_p: p_amb, ground_z: -0.6, ..AcousticOptions::default() };
    let renderer = PhysicalRenderer::new(&model.layout(), rate, options).expect("renderer");
    let mut rt = Runtime::start_default(model, Box::new(renderer)).expect("audio runtime");
    // Open exhaust at ~1.5 m peaks near 150 dB SPL: map 2 kPa to full scale to avoid clipping.
    rt.set_pa_per_full_scale(2000.0);
    let names: Vec<String> = rt.track_names().to_vec();
    println!("tracks: {names:?}");
    println!("commands: s (starter), t <0..1>, i, a <deg>, v <volts>, slow <k>, rt, p, deg <n>, back, mute/solo <track>, all, q");

    let (tx, rx) = mpsc::channel::<String>();
    std::thread::spawn(move || {
        for line in std::io::stdin().lock().lines().map_while(Result::ok) {
            if tx.send(line).is_err() {
                break;
            }
        }
    });

    let mut starter_since: Option<Instant> = None;
    let mut ignition = true;
    let mut last_print = Instant::now();
    let mut rpm = 0.0;
    loop {
        while let Ok(line) = rx.try_recv() {
            let mut w = line.split_whitespace();
            let cmd = w.next().unwrap_or("");
            let arg: Option<f64> = w.clone().next().and_then(|s| s.parse().ok());
            let name = w.next().unwrap_or("").to_string();
            let track = |n: &str| names.iter().position(|t| t == n);
            let _ = match (cmd, arg) {
                ("q", _) => {
                    rt.shutdown();
                    return;
                }
                ("s", _) => {
                    starter_since = Some(Instant::now());
                    rt.send(ModelCommand::Starter(true))
                }
                ("t", Some(x)) => rt.send(ModelCommand::Throttle(x)),
                ("i", _) => {
                    ignition = !ignition;
                    println!("ignition {}", if ignition { "on" } else { "off" });
                    rt.send(ModelCommand::Ignition(ignition))
                }
                ("a", Some(x)) => rt.send(ModelCommand::Advance(x.to_radians())),
                ("v", Some(x)) => rt.send(ModelCommand::Param("starter.battery_voltage".into(), x)),
                ("slow", Some(k)) => rt.set_mode(SpeedMode::SlowMotion { k }),
                ("rt", _) => rt.set_mode(SpeedMode::RealTime),
                ("p", _) => rt.set_mode(SpeedMode::Pause),
                ("deg", Some(d)) => rt.step(StepAmount::CrankDegrees(d)),
                ("back", _) => rt.rewind_to_cycle_start(0),
                ("mute", _) | ("solo", _) => {
                    if let Some(i) = track(&name) {
                        if cmd == "mute" { rt.set_track_mute(i, true) } else { rt.set_track_solo(i, true) }
                    } else {
                        println!("unknown track '{name}'");
                    }
                    Ok(())
                }
                ("all", _) => {
                    for i in 0..names.len() {
                        rt.set_track_mute(i, false);
                        rt.set_track_solo(i, false);
                    }
                    Ok(())
                }
                _ => {
                    println!("?");
                    Ok(())
                }
            };
        }
        while let Some(t) = rt.try_telemetry() {
            let snap = &t.snapshot;
            rpm = snap.omega * 60.0 / std::f64::consts::TAU;
            if let Some(err) = &t.error {
                println!("simulation stopped: {err}");
            }
            if last_print.elapsed() > Duration::from_secs(1) {
                let s = rt.stats();
                println!(
                    "{:6.0} rpm  throttle {:.2}  starter {}  battery {:4.1} V  coolant {:5.1} °C  imep {:5.2} bar  rt x{:.2}  underruns {}",
                    rpm,
                    snap.throttle,
                    if snap.starter { "ON " } else { "off" },
                    snap.battery_voltage,
                    snap.coolant.unwrap_or(snap.head) - 273.15,
                    snap.last_cycle.as_ref().map(|c| c.imep / 1e5).unwrap_or(0.0),
                    s.rtf_achieved,
                    s.underruns
                );
                last_print = Instant::now();
            }
        }
        if let Some(t0) = starter_since {
            if rpm > 1000.0 || t0.elapsed() > Duration::from_secs(5) {
                let _ = rt.send(ModelCommand::Starter(false));
                starter_since = None;
            }
        }
        std::thread::sleep(Duration::from_millis(10));
    }
}
