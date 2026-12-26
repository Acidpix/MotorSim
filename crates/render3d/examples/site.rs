//! Studio stills for the web site: engines of the presets, path-traced on black.
//!
//! `cargo run --release -p render3d --example site -- <out folder> [samples] [shot…]`

use render3d::camera::{Camera, Orbit};
use render3d::env::{EnvMap, EnvPreset, ev100_for_illuminance};
use render3d::{Background, EngineScene, Gpu, Look, Palette, PathTracer, RenderSettings, SceneOptions, Section, TraceSettings, Visible};
use sim_core::engine::{Engine, EngineConfig};

const SIZE: [u32; 2] = [2400, 1500];

struct Unused;
impl Palette for Unused {
    fn gas(&self, _: f64, _: f64, _: f64, _: f64) -> [f32; 3] {
        [0.0; 3]
    }
    fn wall(&self, _: f64) -> [f32; 3] {
        [0.0; 3]
    }
}

/// name, preset, section, yaw, pitch, distance (share of the distance framing the block), ducts
/// shown, exposure correction (stops, negative brighter).
#[allow(clippy::type_complexity)]
const SHOTS: [(&str, &str, Section, f32, f32, f32, bool, f32); 6] = [
    ("v8", "v8_4t_si", Section::Closed, 0.62, 0.34, 1.05, true, 0.0),
    ("v12", "v12_4t_si", Section::Closed, 0.42, 0.40, 1.00, true, 0.0),
    ("turbo", "inline4_4t_si_turbo", Section::Closed, -1.15, 0.30, 1.10, true, 0.0),
    ("cut", "inline4_4t_si", Section::Longitudinal, 1.45, 0.14, 0.95, false, -0.9),
    ("flat4", "flat4_4t_si", Section::Closed, 0.80, 0.55, 1.05, true, 0.0),
    ("single", "single_cylinder_4t_si_ducts", Section::Transverse, 0.25, 0.14, 0.92, true, -0.5),
];

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let folder = args.first().expect("usage: site <out folder> [samples] [shot…]");
    let spp: u32 = args.get(1).and_then(|s| s.parse().ok()).unwrap_or(768);
    std::fs::create_dir_all(folder).expect("folder");
    let gpu = Gpu::headless().expect("gpu");
    let env = EnvPreset::BlackRim;
    let map = EnvMap::preset(env, 1024);
    let settings = RenderSettings { ev100: ev100_for_illuminance(map.incident_illuminance()) - env.exposure_bias(), background: Background::Black, ..Default::default() };
    for (name, preset, section, yaw, pitch, near, ducts, stops) in SHOTS {
        if args.len() > 2 && !args[2..].iter().any(|a| a == name) {
            continue;
        }
        let path = format!("{}/../../presets/{preset}.toml", env!("CARGO_MANIFEST_DIR"));
        let mut engine = Engine::new(EngineConfig::load(&path).expect("preset"), 3000.0 * std::f64::consts::TAU / 60.0).expect("engine");
        while engine.theta() < 2.6 * std::f64::consts::TAU {
            engine.step().expect("step");
        }
        let scene = EngineScene::with_detail(&engine.geometry(), render3d::parts::Detail(2.0));
        let (lo, hi) = scene.core_bounds();
        let mut orbit = Orbit { yaw, pitch, focal_mm: 70.0, ..Orbit::default() };
        orbit.frame(lo, hi);
        orbit.distance *= near;
        let camera: Camera = orbit.camera();
        let settings = RenderSettings { ev100: settings.ev100 + stops, ..settings };
        let visible = Visible { ducts, ..Default::default() };
        let opt = SceneOptions { section, visible, camera: camera.position, look: Look::Real, reference_luminance: 0.72 * 2f32.powf(settings.ev100), ..SceneOptions::default() };
        let frame = scene.frame(&engine.snapshot(), &opt, &Unused);
        let mut tracer = PathTracer::with_backend(&gpu, true);
        tracer.set_environment(&gpu, &map);
        tracer.set_meshes(&gpu, &scene.meshes);
        tracer.set_frames(&gpu, &[frame]);
        let trace = TraceSettings { render: settings, max_bounces: 6 };
        let mut left = spp;
        while left > 16 {
            tracer.render(&gpu, SIZE, &camera, &trace, 16);
            gpu.device.poll(wgpu::PollType::wait_indefinitely()).expect("poll");
            left -= 16;
        }
        tracer.render(&gpu, SIZE, &camera, &trace, left).save_png(&gpu, std::path::Path::new(&format!("{folder}/{name}.png"))).expect("png");
        println!("{name}");
    }
}
