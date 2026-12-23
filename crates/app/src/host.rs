//! Simulation host: engine model, renderer and real-time runtime (architecture §8).

use sim_audio::engine_model::EngineModel;
use sim_audio::model::SimModel;
use sim_audio::physical::{AcousticOptions, PhysicalRenderer};
use sim_audio::runtime::{NullOutput, Runtime, RuntimeConfig};
use sim_core::engine::snapshot::EngineGeometry;
use sim_core::engine::{EngineConfig, ThermalStart};

/// Default preset (relative to the workspace root).
pub const DEFAULT_PRESET: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../../presets/single_cylinder_4t_si_ducts.toml");

/// Pressure mapped to digital full scale, Pa (an open exhaust at 1.5 m peaks near 2 kPa).
pub const PA_FULL_SCALE: f32 = 2000.0;

/// Loads a preset, cold thermal start.
pub fn load_config(path: &str) -> Result<EngineConfig, String> {
    let mut cfg = EngineConfig::load(path).map_err(|e| format!("{path}: {e}"))?;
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
    /// Output track names.
    pub track_names: Vec<String>,
    /// Why the audio device is not used, if so.
    pub audio_error: Option<String>,
}

fn renderer(model: &EngineModel, cfg: &EngineConfig) -> Result<PhysicalRenderer, String> {
    let options = AcousticOptions {
        mic: [-1.5, 1.5, 0.3],
        ambient_t: cfg.ambient_temperature,
        ambient_p: cfg.ambient_pressure,
        ground_z: -0.6,
        ..AcousticOptions::default()
    };
    PhysicalRenderer::new(&model.layout(), 1.0 / model.dt(), options).map_err(|e| e.to_string())
}

impl Host {
    /// Starts the engine; with `audio` false (tests) or when no device is available, the output is
    /// a [`NullOutput`] so the simulation still runs at real-time speed.
    pub fn start(cfg: &EngineConfig, audio: bool) -> Result<Host, String> {
        let model = build_model(cfg)?;
        let geometry = model.geometry();
        let mut audio_error = None;
        let rc = RuntimeConfig { pa_per_full_scale: PA_FULL_SCALE, ..RuntimeConfig::default() };
        let mut runtime = None;
        if audio {
            match Runtime::start_default(model.clone(), Box::new(renderer(&model, cfg)?)) {
                Ok(r) => runtime = Some(r),
                Err(e) => audio_error = Some(format!("Pas de sortie audio : {e}. Simulation sans son.")),
            }
        }
        let runtime = match runtime {
            Some(r) => r,
            None => Runtime::start(model.clone(), Box::new(renderer(&model, cfg)?), Box::new(NullOutput::default()), rc)
                .map_err(|e| e.to_string())?,
        };
        runtime.set_pa_per_full_scale(PA_FULL_SCALE);
        let track_names = runtime.track_names().to_vec();
        Ok(Host { runtime, geometry, track_names, audio_error })
    }
}
