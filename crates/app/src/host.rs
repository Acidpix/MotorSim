//! Simulation host: engine model, renderer and real-time runtime (architecture §8).

use std::borrow::Cow;

use sim_core::{t, tf};
use sim_audio::engine_model::EngineModel;
use sim_audio::model::{SimModel, SourceLayout};
use sim_audio::physical::{AcousticOptions, PhysicalRenderer};
use sim_audio::runtime::{NullOutput, Runtime, RuntimeConfig};
use sim_core::engine::snapshot::EngineGeometry;
use sim_core::engine::{EngineConfig, ThermalStart};

/// Start of the path of an engine built into the program.
pub const BUILTIN: &str = "builtin:/";

macro_rules! builtins {
    ($($f:literal),* $(,)?) => { &[$(($f, include_str!(concat!("../../../presets/", $f, ".toml")))),*] };
}

/// The engines shipped with the program: file name without extension, and text.
pub const BUILTINS: &[(&str, &str)] = builtins![
    "flat2_4t_si",
    "flat4_4t_si",
    "inline2_4t_si",
    "inline3_4t_si",
    "inline4_4t_si",
    "inline4_4t_si_turbo",
    "inline6_4t_si",
    "single_cylinder_2t_125_gp",
    "single_cylinder_4t_diesel",
    "single_cylinder_4t_si_2v",
    "single_cylinder_4t_si_carb",
    "single_cylinder_4t_si_ducts",
    "v12_4t_si",
    "v2_4t_si",
    "v6_4t_si",
    "v8_4t_si",
];

/// Path of a shipped engine.
pub fn builtin_path(name: &str) -> String {
    format!("{BUILTIN}{name}.toml")
}

/// Name and text of the shipped engine of `path`, if it is one.
pub fn builtin(path: &str) -> Option<(&'static str, &'static str)> {
    let name = path.strip_prefix(BUILTIN)?.strip_suffix(".toml")?;
    BUILTINS.iter().copied().find(|(n, _)| *n == name)
}

/// Text of an engine, shipped or in a file.
pub fn read_text(path: &str) -> std::io::Result<Cow<'static, str>> {
    match builtin(path) {
        Some((_, text)) => Ok(text.into()),
        None => std::fs::read_to_string(path).map(Cow::Owned),
    }
}

/// Folder of the sources of the shipped engines.
#[cfg(test)]
pub fn presets_dir() -> std::path::PathBuf {
    std::path::PathBuf::from(concat!(env!("CARGO_MANIFEST_DIR"), "/../../presets"))
}

/// Preset opened at start.
pub fn default_preset() -> String {
    builtin_path("single_cylinder_4t_si_ducts")
}

/// Pressure mapped to digital full scale with the calibrated level, Pa (200 Pa = 140 dB SPL:
/// a loud open exhaust at 1–2 m peaks at a few hundred pascals).
pub const PA_FULL_SCALE: f32 = 200.0;

/// Where the microphone is (the sound is computed for that point: distances, delays, ground
/// reflection; nothing else changes).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Listener {
    /// Rider / driver: above and slightly behind the engine, near the intake.
    Rider,
    /// Trackside: 4 m to the side.
    Trackside,
    /// Behind the exhaust outlet, 1 m away.
    Exhaust,
    /// Next to the intake mouth, 0.5 m away.
    Intake,
}

impl Listener {
    /// All positions, for the UI.
    pub const ALL: [Listener; 4] = [Listener::Rider, Listener::Trackside, Listener::Exhaust, Listener::Intake];

    /// French label.
    pub fn label(self) -> &'static str {
        match self {
            Listener::Rider => t!("Rider"),
            Listener::Trackside => t!("Trackside (4 m)"),
            Listener::Exhaust => t!("Behind the exhaust (1 m)"),
            Listener::Intake => t!("Near the intake (0.5 m)"),
        }
    }

    /// Microphone position for an engine whose mouths are given as (track, position).
    pub fn position(self, mouths: &[(String, [f64; 3])]) -> [f64; 3] {
        let mean = |track: &str| {
            let p: Vec<[f64; 3]> = mouths.iter().filter(|(t, _)| t == track).map(|(_, p)| *p).collect();
            (!p.is_empty()).then(|| {
                let n = p.len() as f64;
                [p.iter().map(|q| q[0]).sum::<f64>() / n, p.iter().map(|q| q[1]).sum::<f64>() / n, p.iter().map(|q| q[2]).sum::<f64>() / n]
            })
        };
        match self {
            Listener::Rider => [-0.3, 0.0, 0.9],
            Listener::Trackside => [0.0, 4.0, 0.5],
            Listener::Exhaust => mean("exhaust").map(|p| [p[0] - 1.0, p[1], p[2] + 0.2]).unwrap_or([-2.0, 0.0, 0.3]),
            Listener::Intake => mean("intake").map(|p| [p[0] + 0.3, p[1] + 0.3, p[2] + 0.3]).unwrap_or([0.8, 0.5, 0.5]),
        }
    }
}

/// Loads a preset, cold thermal start.
pub fn load_config(path: &str) -> Result<EngineConfig, String> {
    let cfg = match builtin(path) {
        Some((_, text)) => EngineConfig::from_toml(text),
        None => EngineConfig::load(path),
    };
    let mut cfg = cfg.map_err(|e| format!("{path}: {e}"))?;
    cfg.thermal_start = ThermalStart::Cold;
    // The engine starts at rest: throttle released (idle stop only).
    cfg.throttle = 0.0;
    Ok(cfg)
}

/// Builds a cold engine model.
pub fn build_model(cfg: &EngineConfig) -> Result<EngineModel, String> {
    let mut cfg = cfg.clone();
    cfg.thermal_start = ThermalStart::Cold;
    EngineModel::new(cfg)
}

/// The running simulation and what the UI needs to know about it.
pub struct Host {
    /// Real-time runtime.
    pub runtime: Runtime<EngineModel>,
    /// Static geometry for drawing.
    pub geometry: EngineGeometry,
    /// Acoustic sources of the running model (to rebuild the renderer for another listener).
    pub layout: SourceLayout,
    /// Internal time step of the running model, s (the renderer must be built for 1/dt).
    pub dt: f64,
    /// Output track names.
    pub track_names: Vec<String>,
    /// Why the audio device is not used, if so.
    pub audio_error: Option<String>,
}

/// Physical renderer for the microphone at `listener`, at the internal rate of `model`.
pub fn renderer(model: &EngineModel, cfg: &EngineConfig, listener: Listener) -> Result<PhysicalRenderer, String> {
    renderer_for(&model.layout(), model.dt(), cfg, listener)
}

/// Physical renderer for sources `layout` simulated with step `dt` (s), microphone at `listener`.
pub fn renderer_for(layout: &SourceLayout, dt: f64, cfg: &EngineConfig, listener: Listener) -> Result<PhysicalRenderer, String> {
    PhysicalRenderer::new(layout, 1.0 / dt, acoustic_options(layout, cfg, listener)).map_err(|e| e.to_string())
}

/// Air, ground and microphone at `listener` for the sources `layout`.
pub fn acoustic_options(layout: &SourceLayout, cfg: &EngineConfig, listener: Listener) -> AcousticOptions {
    AcousticOptions {
        mic: listener.position(&layout.mouths),
        ambient_t: cfg.ambient_temperature,
        ambient_p: cfg.ambient_pressure,
        ground_z: -0.6,
        ..AcousticOptions::default()
    }
}

impl Host {
    /// Starts the engine; with `audio` false (tests) or when no device is available, the output is
    /// a [`NullOutput`] so the simulation still runs at real-time speed.
    pub fn start(cfg: &EngineConfig, audio: bool, listener: Listener) -> Result<Host, String> {
        let model = build_model(cfg)?;
        let geometry = model.geometry();
        let layout = model.layout();
        let dt = model.dt();
        let mut audio_error = None;
        let rc = RuntimeConfig { pa_per_full_scale: PA_FULL_SCALE, ..RuntimeConfig::default() };
        let mut runtime = None;
        if audio {
            match Runtime::start_default(model.clone(), Box::new(renderer(&model, cfg, listener)?)) {
                Ok(r) => runtime = Some(r),
                Err(e) => audio_error = Some(tf!("No audio output: {e}. Simulation without sound.")),
            }
        }
        let runtime = match runtime {
            Some(r) => r,
            None => Runtime::start(model.clone(), Box::new(renderer(&model, cfg, listener)?), Box::new(NullOutput::default()), rc)
                .map_err(|e| e.to_string())?,
        };
        runtime.set_pa_per_full_scale(PA_FULL_SCALE);
        let track_names = runtime.track_names().to_vec();
        Ok(Host { runtime, geometry, layout, dt, track_names, audio_error })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_preset_is_built_into_the_program() {
        let mut files: Vec<String> = std::fs::read_dir(presets_dir()).unwrap().map(|f| f.unwrap().file_name().to_string_lossy().into_owned()).collect();
        files.sort();
        let mut built: Vec<String> = BUILTINS.iter().map(|(n, _)| format!("{n}.toml")).collect();
        built.sort();
        assert_eq!(built, files);
        assert!(load_config(&default_preset()).is_ok());
    }
}
