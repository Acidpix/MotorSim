//! Film of the particles at the valves of an injected engine, for the web site: the fuel leaves each port
//! injector while the intake valves are still shut, and the gas it carries follows the open valve into the
//! cylinder. Clear ports and cylinder, cold gas blue, hot gas amber.
//!
//! `cargo run --release -p render3d --example valves -- <out folder> [images] [start of injection, deg] [section]`
//! With no images, prints when cylinder 1 injects against the lift of its intake valves.

use render3d::camera::Orbit;
use render3d::env::{EnvMap, EnvPreset, ev100_for_illuminance};
use render3d::gpu::EnvTexture;
use render3d::scene::SectionCut;
use render3d::{Background, EngineScene, Gpu, Look, Palette, ParticleOptions, RasterRenderer, RenderSettings, SceneOptions, Section};
use sim_core::engine::{Engine, EngineConfig};

const SIZE: [u32; 2] = [1600, 900];
/// Simulated time between two images, s: 3.6 deg of crank at 3000 rpm, 1/167 s of the film.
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
    let folder = args.first().expect("usage: valves <out folder> [images] [start of injection, deg] [section]");
    let images: usize = args.get(1).and_then(|s| s.parse().ok()).unwrap_or(400);
    let soi: f64 = args.get(2).and_then(|s| s.parse().ok()).unwrap_or(0.0);
    let section = match args.get(3).map(String::as_str) {
        Some("longitudinal") => Section::Longitudinal,
        Some("horizontal") => Section::Horizontal,
        _ => Section::Transverse,
    };
    let text = std::fs::read_to_string(format!("{}/../../presets/inline4_4t_si.toml", env!("CARGO_MANIFEST_DIR"))).expect("preset");
    let text = text.replace("start_of_injection = \"0 deg\"", &format!("start_of_injection = \"{soi} deg\""));
    let config = EngineConfig::from_toml(&text).expect("preset");
    let mut engine = Engine::new(config, 3000.0 * std::f64::consts::TAU / 60.0).expect("engine");
    while engine.theta() < 8.0 * std::f64::consts::TAU {
        engine.step().expect("step");
    }
    if images == 0 {
        // Cylinder 1 over two cycles: when it injects, when its intake valves are open.
        let start = engine.theta();
        let mut last = (false, false);
        while engine.theta() < start + 8.0 * std::f64::consts::PI {
            engine.step().expect("step");
            let snap = engine.snapshot();
            let c = &snap.cylinders[0];
            let deg = (engine.theta().to_degrees()).rem_euclid(720.0);
            let now = (snap.injecting(0), c.valve_lifts.iter().take(2).any(|&l| l > 1e-5));
            if now.0 != last.0 || now.1 != last.1 {
                println!("{deg:7.1} deg  injecting {:5}  intake open {:5}  lifts {:?}", now.0, now.1, c.valve_lifts);
                last = now;
            }
        }
        return;
    }
    std::fs::create_dir_all(folder).expect("folder");

    let scene = EngineScene::with_detail(&engine.geometry(), render3d::parts::Detail(2.0));
    let gpu = Gpu::headless().expect("gpu");
    let env = EnvPreset::BlackRim;
    let map = EnvMap::preset(env, 1024);
    let settings = RenderSettings { ev100: ev100_for_illuminance(map.incident_illuminance()) - env.exposure_bias() + 0.5, background: Background::Black, ..Default::default() };
    let mut raster = RasterRenderer::new(&gpu);
    raster.set_environment(EnvTexture::new(&gpu, &map));
    raster.set_meshes(&gpu, &scene.meshes);
    raster.set_flow_paths(&gpu, &scene.flow_paths());
    // Framed on the injector of the cylinder shown, between its nozzle and the valves.
    let site = scene.injector_site(0).expect("injector");
    let (lo, hi) = (site.tip - glam::Vec3::splat(0.07), site.tip + glam::Vec3::splat(0.07));
    let mut orbit = Orbit { yaw: 0.22, pitch: 0.12, focal_mm: 70.0, ..Orbit::default() };
    orbit.frame(lo, hi);
    let camera = orbit.camera();
    let particles = ParticleOptions { count: 70_000, size_mm: 0.9, ..ParticleOptions::default() };
    let cut = SectionCut { clear_ducts: true, ..Default::default() };
    let opt = SceneOptions { section, cut, camera: camera.position, look: Look::Data, particles, colour_opacity: 0.12, reference_luminance: 0.72 * 2f32.powf(settings.ev100), ..SceneOptions::default() };
    // Images before the film, for the particles to have filled the ports.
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
