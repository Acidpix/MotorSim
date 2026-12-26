//! Film of the simulated particles for the web site: an engine in section, its ducts clear, the gas
//! followed from the intake to the exhaust, coloured by its temperature.
//!
//! `cargo run --release -p render3d --example particles -- <out folder> [images]`

use render3d::camera::Orbit;
use render3d::env::{EnvMap, EnvPreset, ev100_for_illuminance};
use render3d::gpu::EnvTexture;
use render3d::scene::SectionCut;
use render3d::{Background, EngineScene, Gpu, Look, Palette, ParticleOptions, RasterRenderer, RenderSettings, SceneOptions, Section};
use sim_core::engine::{Engine, EngineConfig};

const SIZE: [u32; 2] = [1600, 900];
/// Simulated time between two images, s: a slow motion of 1/167 at 30 images a second.
const STEP: f64 = 2e-4;

/// Cold gas blue, hot gas amber.
struct Heat;
impl Palette for Heat {
    fn gas(&self, _: f64, t: f64, _: f64, _: f64) -> [f32; 3] {
        let x = ((t - 320.0) / 900.0).clamp(0.0, 1.0) as f32;
        let (cold, hot) = ([0.05, 0.30, 1.0], [1.0, 0.28, 0.02]);
        std::array::from_fn(|i| cold[i] + (hot[i] - cold[i]) * x)
    }
    fn wall(&self, _: f64) -> [f32; 3] {
        [0.2; 3]
    }
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let folder = args.first().expect("usage: particles <out folder> [images]");
    // Two cycles at 3000 rpm: the film loops.
    let images: usize = args.get(1).and_then(|s| s.parse().ok()).unwrap_or(400);
    std::fs::create_dir_all(folder).expect("folder");
    let preset = format!("{}/../../presets/single_cylinder_4t_si_ducts.toml", env!("CARGO_MANIFEST_DIR"));
    let mut engine = Engine::new(EngineConfig::load(&preset).expect("preset"), 3000.0 * std::f64::consts::TAU / 60.0).expect("engine");
    while engine.theta() < 8.0 * std::f64::consts::TAU {
        engine.step().expect("step");
    }
    let scene = EngineScene::with_detail(&engine.geometry(), render3d::parts::Detail(2.0));
    let gpu = Gpu::headless().expect("gpu");
    let env = EnvPreset::BlackRim;
    let map = EnvMap::preset(env, 1024);
    let settings = RenderSettings { ev100: ev100_for_illuminance(map.incident_illuminance()) - env.exposure_bias() + 0.5, background: Background::Black, ..Default::default() };
    let mut raster = RasterRenderer::new(&gpu);
    raster.set_environment(EnvTexture::new(&gpu, &map));
    raster.set_meshes(&gpu, &scene.meshes);
    raster.set_flow_paths(&gpu, &scene.flow_paths());
    let (lo, hi) = scene.core_bounds();
    let mut orbit = Orbit { yaw: 0.22, pitch: 0.12, focal_mm: 70.0, ..Orbit::default() };
    orbit.frame(lo, hi);
    orbit.distance *= 1.02;
    let camera = orbit.camera();
    let particles = ParticleOptions { count: 70_000, size_mm: 0.9, ..ParticleOptions::default() };
    let opt = SceneOptions { section: Section::Transverse, cut: SectionCut { clear_ducts: true, ..Default::default() }, camera: camera.position, look: Look::Data, particles, colour_opacity: 0.12, reference_luminance: 0.72 * 2f32.powf(settings.ev100), ..SceneOptions::default() };
    // Images before the film, for the particles to have filled the ducts.
    let preroll = 300;
    for k in 0..preroll + images {
        let until = engine.time() + STEP;
        while engine.time() < until {
            engine.step().expect("step");
        }
        let frame = scene.frame(&engine.snapshot(), &opt, &Heat);
        let out = raster.render(&gpu, SIZE, &camera, &frame, &settings);
        gpu.device.poll(wgpu::PollType::wait_indefinitely()).expect("poll");
        if k >= preroll {
            out.save_png(&gpu, std::path::Path::new(&format!("{folder}/{:04}.png", k - preroll))).expect("png");
        }
    }
    println!("{images} images");
}
