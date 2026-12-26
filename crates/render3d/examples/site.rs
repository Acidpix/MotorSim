//! Studio stills for the web site: engines of the presets, path-traced on black.
//!
//! `cargo run --release -p render3d --example site -- <out folder> [samples] [shot…]`

use render3d::camera::{Camera, Orbit};
use render3d::env::{EnvMap, EnvPreset, ev100_for_illuminance};
use glam::{Mat4, Vec3};
use render3d::route::ElementKind;
use render3d::scene::{Instance, Material};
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

/// One staged picture.
struct Shot {
    name: &'static str,
    preset: &'static str,
    section: Section,
    /// Camera azimuth and elevation, rad.
    yaw: f32,
    pitch: f32,
    /// Distance, share of the distance framing what is aimed at.
    near: f32,
    /// Aim at the turbocharger instead of the block.
    turbo: bool,
    ducts: bool,
    /// Luminance of the key and rim lamps, whites of the exposure.
    key: f32,
    rim: f32,
    /// Share of the key lamp brought towards the camera, to light a face that looks at it.
    front: f32,
    /// Exposure correction, stops (negative brighter).
    stops: f32,
}

const SHOTS: [Shot; 3] = [
    Shot { name: "v8", preset: "v8_4t_si", section: Section::Closed, yaw: 0.62, pitch: 0.34, near: 1.05, turbo: false, ducts: true, key: 14.0, rim: 26.0, front: 0.55, stops: -1.0 },
    Shot { name: "cut", preset: "inline4_4t_si", section: Section::Longitudinal, yaw: 1.28, pitch: 0.17, near: 0.84, turbo: false, ducts: false, key: 45.0, rim: 60.0, front: 0.9, stops: -2.2 },
    Shot { name: "turbo", preset: "inline4_4t_si_turbo", section: Section::Closed, yaw: 0.0, pitch: 0.30, near: 1.18, turbo: true, ducts: true, key: 18.0, rim: 34.0, front: 0.55, stops: 0.0 },
];

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let folder = args.first().expect("usage: site <out folder> [samples] [shot…]");
    let spp: u32 = args.get(1).and_then(|s| s.parse().ok()).unwrap_or(1536);
    std::fs::create_dir_all(folder).expect("folder");
    let gpu = Gpu::headless().expect("gpu");
    let env = EnvPreset::BlackRim;
    let map = EnvMap::preset(env, 1024);
    let base = ev100_for_illuminance(map.incident_illuminance()) - env.exposure_bias();
    // The room stays dim: the two lamps make the picture, the environment only draws the outlines.
    let settings = RenderSettings { ev100: base, env_intensity: 0.22, background: Background::Black, ..Default::default() };
    // `SITE_YAW`, `SITE_PITCH`, `SITE_NEAR`: another framing, to set a shot.
    let var = |n: &str| std::env::var(n).ok().and_then(|s| s.parse::<f32>().ok());
    for shot in &SHOTS {
        if args.len() > 2 && !args[2..].iter().any(|a| a == shot.name) {
            continue;
        }
        let path = format!("{}/../../presets/{}.toml", env!("CARGO_MANIFEST_DIR"), shot.preset);
        let mut engine = Engine::new(EngineConfig::load(&path).expect("preset"), 3000.0 * std::f64::consts::TAU / 60.0).expect("engine");
        while engine.theta() < 2.6 * std::f64::consts::TAU {
            engine.step().expect("step");
        }
        let mut scene = EngineScene::with_detail(&engine.geometry(), render3d::parts::Detail(2.0));
        scene.meshes.push(render3d::mesh::Mesh::sphere(32, 16));
        let lamp = (scene.meshes.len() - 1) as u32;
        let (lo, hi) = scene.core_bounds();
        let mut orbit = Orbit { yaw: shot.yaw, pitch: shot.pitch, focal_mm: 70.0, ..Orbit::default() };
        orbit.frame(lo, hi);
        if shot.turbo {
            let ports: Vec<Vec3> = scene.layout.elements.iter().filter(|e| matches!(e.kind, ElementKind::Turbo { .. })).flat_map(|e| e.ports.iter().map(|p| p.pos)).collect();
            let at = ports.iter().copied().sum::<Vec3>() / ports.len().max(1) as f32;
            // From the side of the turbocharger, three-quarters.
            let out = at - (lo + hi) * 0.5;
            orbit.yaw = out.y.atan2(out.x) + shot.yaw;
            orbit.target = at.lerp((lo + hi) * 0.5, 0.25);
            orbit.distance *= 0.62;
        }
        orbit.yaw = var("SITE_YAW").map_or(orbit.yaw, |y| orbit.yaw - shot.yaw + y);
        orbit.pitch = var("SITE_PITCH").unwrap_or(orbit.pitch);
        orbit.distance *= var("SITE_NEAR").unwrap_or(shot.near);
        let camera: Camera = orbit.camera();
        let settings = RenderSettings { ev100: settings.ev100 + shot.stops, ..settings };
        let visible = Visible { ducts: shot.ducts, ..Default::default() };
        let opt = SceneOptions { section: shot.section, visible, camera: camera.position, look: Look::Real, reference_luminance: 0.72 * 2f32.powf(settings.ev100), ..SceneOptions::default() };
        let mut frame = scene.frame(&engine.snapshot(), &opt, &Unused);
        // Lamps out of the picture: a neutral key high on one side, a warm rim behind on the other.
        let to = camera.target - camera.position;
        let (d, view) = (to.length(), to.normalize());
        let right = view.cross(Vec3::Z).normalize();
        let white = 2f32.powf(settings.ev100);
        for (at, radius, colour, luminance) in [
            (camera.target + (-right * 0.75 - view * shot.front + Vec3::Z * 0.50) * d, 0.13, [1.0, 0.93, 0.85], shot.key),
            (camera.target + (right * 0.80 + view * 0.55 + Vec3::Z * 0.20) * d, 0.09, [1.0, 0.45, 0.14], shot.rim),
        ] {
            let mut m = Material::dielectric([0.0; 3], 1.0);
            m.emission = colour.map(|c| c * luminance * white);
            frame.instances.push(Instance { mesh: lamp, transform: Mat4::from_translation(at) * Mat4::from_scale(Vec3::splat(radius * d)), material: m, clip: None, cells: None, bore: [0.0; 2] });
        }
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
        tracer.render(&gpu, SIZE, &camera, &trace, left).save_png(&gpu, std::path::Path::new(&format!("{folder}/{}.png", shot.name))).expect("png");
        println!("{}", shot.name);
    }
}
