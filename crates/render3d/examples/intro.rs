//! Start-up film of the application (architecture §34.17): a piston, its rod and the valve train, seen from below, rises in slow
//! motion in the dark, its valves just closed, and the combustion lights it. The motion is that of
//! the simulation; the lighting is staged.
//!
//! `cargo run --release -p render3d --example intro` writes `crates/app/assets/intro/intro.bin`.
//! `-- stills <prefix> [frame…]` writes a few images as PNG instead, to set the shot.
//!
//! File: frame count (u32 LE), the byte length of each frame (u32 LE), then the JPEG images.

use glam::{Mat4, Vec3};
use render3d::camera::{Camera, Orbit};
use render3d::env::{EnvMap, EnvPreset};
use render3d::scene::{Instance, Material};
use render3d::{Background, EngineScene, Frame, GasOptions, Gpu, Look, Palette, PathTracer, RenderSettings, SceneOptions, Section, TraceSettings};
use sim_core::engine::snapshot::EngineSnapshot;
use sim_core::engine::{Engine, EngineConfig};

const SIZE: [u32; 2] = [1920, 1080];
const FRAMES: usize = 210;
/// Samples per pixel of one image.
const SPP: u32 = 256;
/// Image at which the camera is aimed (its height stays the same for the whole film).
const CAMERA_REFERENCE: f64 = 170.0;
/// Poses inside the shutter interval.
const POSES: usize = 4;

/// Crank angle (degrees from firing TDC) at some images: slow while the valves close, the climb,
/// then slower still while the charge burns, and the start of the way down under its pressure.
const TIMING: [(f64, f64); 7] = [(0.0, -172.0), (40.0, -112.0), (85.0, -38.0), (115.0, -8.0), (145.0, 20.0), (175.0, 62.0), (209.0, 122.0)];

struct Unused;
impl Palette for Unused {
    fn gas(&self, _: f64, _: f64, _: f64, _: f64) -> [f32; 3] {
        [0.0; 3]
    }
    fn wall(&self, _: f64) -> [f32; 3] {
        [0.0; 3]
    }
}

/// Monotone cubic through [`TIMING`] (F. N. Fritsch, R. E. Carlson, "Monotone piecewise cubic
/// interpolation", SIAM J. Numer. Anal. 17, 1980): no jerk at the keys.
fn angle_at(image: f64) -> f64 {
    let n = TIMING.len();
    let slope = |k: usize| (TIMING[k + 1].1 - TIMING[k].1) / (TIMING[k + 1].0 - TIMING[k].0);
    let tangent = |k: usize| {
        if k == 0 {
            slope(0)
        } else if k == n - 1 {
            slope(n - 2)
        } else {
            2.0 / (1.0 / slope(k - 1) + 1.0 / slope(k))
        }
    };
    let k = TIMING.iter().rposition(|p| p.0 <= image).unwrap_or(0).min(n - 2);
    let h = TIMING[k + 1].0 - TIMING[k].0;
    let t = ((image - TIMING[k].0) / h).clamp(0.0, 1.0);
    let (t2, t3) = (t * t, t * t * t);
    (2.0 * t3 - 3.0 * t2 + 1.0) * TIMING[k].1 + (t3 - 2.0 * t2 + t) * h * tangent(k) + (-2.0 * t3 + 3.0 * t2) * TIMING[k + 1].1 + (t3 - t2) * h * tangent(k + 1)
}

/// Snapshots of one compression and combustion, every half degree.
fn record(engine: &mut Engine) -> Vec<(f64, EngineSnapshot)> {
    let angle = |e: &Engine| e.snapshot().cylinders[0].angle_atdc_deg;
    // A few cycles to settle, then up to the start of the film.
    while engine.theta() < 12.0 * std::f64::consts::TAU {
        engine.step().expect("step");
    }
    let mut last = angle(engine);
    loop {
        engine.step().expect("step");
        let a = angle(engine);
        if last < -179.0 && a >= -179.0 {
            break;
        }
        last = a;
    }
    let mut out = Vec::new();
    let mut theta = engine.theta();
    while out.last().is_none_or(|(a, _)| *a < 130.0) {
        engine.step().expect("step");
        if engine.theta() - theta >= 0.5f64.to_radians() {
            theta = engine.theta();
            let s = engine.snapshot();
            out.push((s.cylinders[0].angle_atdc_deg, s));
        }
    }
    out
}

fn smooth(a: f64, b: f64, x: f64) -> f32 {
    let t = ((x - a) / (b - a)).clamp(0.0, 1.0);
    (t * t * (3.0 - 2.0 * t)) as f32
}

/// Way of the camera towards the piston at an image, 0..1. It slows down very gradually as the piston comes to the top,
/// goes on gently while the charge burns, and settles on the last images.
fn approach(image: f64) -> f32 {
    let speed = |i: f64| f64::from((1.0 - 0.8 * smooth(75.0, 180.0, i)) * (1.0 - smooth(185.0, 209.0, i)));
    // Midpoints, four to an image.
    let way = |to: f64| {
        let n = (4.0 * to).ceil().max(1.0);
        (0..n as usize).map(|k| speed((k as f64 + 0.5) * to / n)).sum::<f64>() * to / n
    };
    (way(image) / way((FRAMES - 1) as f64)) as f32
}

/// Light of the combustion at a crank angle, 0..1: rises from the spark, stays, and dims a little as
/// the gas expands.
fn fire(angle: f64) -> f32 {
    smooth(-14.0, 8.0, angle) * (1.0 - 0.2 * smooth(35.0, 125.0, angle))
}

/// Fades the picture to black all around, so that it has no border on the black screen.
fn fade_edges(pixels: &mut [u8]) {
    let [w, h] = SIZE.map(|x| x as usize);
    let ramp = |i: usize, n: usize, share: f64| smooth(0.0, share, (i.min(n - 1 - i)) as f64 / n as f64);
    for (y, row) in pixels.chunks_exact_mut(4 * w).enumerate() {
        let fy = ramp(y, h, 0.2);
        for (x, p) in row.chunks_exact_mut(4).enumerate() {
            let f = fy * ramp(x, w, 0.25);
            for c in &mut p[..3] {
                *c = (f32::from(*c) * f).round() as u8;
            }
        }
    }
}

struct Shot {
    scene: EngineScene,
    records: Vec<(f64, EngineSnapshot)>,
    lamp: u32,
    settings: RenderSettings,
}

impl Shot {
    fn snapshot(&self, angle: f64) -> &EngineSnapshot {
        let k = self.records.partition_point(|r| r.0 < angle).min(self.records.len() - 1);
        &self.records[k].1
    }

    /// Height of the crown above the crank axis.
    fn crown(&self, angle: f64) -> f32 {
        let d = &self.scene.dims;
        let s = &self.snapshot(angle).cylinders[0];
        ((d.r + d.l).powi(2) - d.e * d.e).sqrt() - s.piston_from_tdc as f32 + d.pin_to_crown
    }

    /// Seen from below, 30° off the crankshaft axis, rising with half of the piston's travel: the
    /// middle of what lies between the skirt and the camshafts stays in the middle of the image.
    fn camera(&self, image: f64) -> Camera {
        let d = &self.scene.dims;
        // Fixed height for the whole film: the height of the crown at the reference image, so that the
        // piston moves in the picture as it does in the engine, the camera does not follow it.
        let crown = self.crown(angle_at(CAMERA_REFERENCE));
        let target = Vec3::new(0.0, d.e, d.deck + 0.3 * d.b + 0.5 * (crown - d.deck));
        let orbit = Orbit { target, yaw: 30f32.to_radians(), pitch: -22f32.to_radians(), distance: (11.2 - 2.3 * approach(image)) * d.b, focal_mm: 85.0 };
        Camera { f_number: 8.0, ..orbit.camera() }
    }

    fn pose(&self, image: f64, camera: &Camera) -> Frame {
        let angle = angle_at(image);
        let opt = SceneOptions { section: Section::Closed, camera: camera.position, look: Look::Real, medium: GasOptions { flame: 0.6, soot: 0.0012, ..GasOptions::default() }, reference_luminance: 0.72 * 2f32.powf(self.settings.ev100), ..SceneOptions::default() };
        let mut frame = self.scene.frame(self.snapshot(angle), &opt, &Unused);
        self.scene.keep_moving_train(&mut frame);
        // Light of the combustion: a lamp in the chamber behind the plug, for what the flame alone,
        // faint and blue, would not light, and two out of the picture that carry its glow down the
        // piston and the rod.
        let f = fire(angle);
        if f > 0.0 {
            let d = &self.scene.dims;
            let white = 2f32.powf(self.settings.ev100);
            // A slight flicker of the burning charge.
            let flicker = 1.0 + 0.06 * (1.7 * image).sin() as f32 * (0.61 * image).cos() as f32;
            let view = (camera.target - camera.position).normalize();
            let right = view.cross(Vec3::Z).normalize();
            let chamber = Vec3::new(-0.34 * d.b, d.e - 0.1 * d.b, d.deck + d.roof_h + 0.10 * d.b);
            // (place, radius, colour, luminance in whites of the exposure)
            let lamps = [
                (chamber, 0.13, [1.0, 0.45, 0.16], 0.4),
                (camera.target + (-right * 3.4 - view * 0.9 + Vec3::Z * 0.9) * d.b, 0.75, [1.0, 0.50, 0.20], 12.0),
                (camera.target + (right * 3.4 + view * 1.2 + Vec3::Z * 0.4) * d.b, 0.62, [1.0, 0.30, 0.07], 8.5),
            ];
            for (at, radius, colour, luminance) in lamps {
                let mut m = Material::dielectric([0.0; 3], 1.0);
                m.emission = colour.map(|c| c * luminance * white * f * flicker);
                frame.instances.push(Instance { mesh: self.lamp, transform: Mat4::from_translation(at) * Mat4::from_scale(Vec3::splat(radius * d.b)), material: m, clip: None, cells: None, bore: [0.0; 2] });
            }
        }
        frame
    }

    fn render(&self, gpu: &Gpu, tracer: &mut PathTracer, image: usize, spp: u32) -> Vec<u8> {
        let camera = self.camera(image as f64);
        // A quarter of the interval between two images, as a 90° shutter (less blur on the moving parts).
        let frames: Vec<Frame> = (0..POSES).map(|k| self.pose((image as f64 + 0.25 * (k as f64 / (POSES - 1) as f64 - 0.5)).max(0.0), &camera)).collect();
        tracer.set_frames(gpu, &frames);
        let trace = TraceSettings { render: self.settings, max_bounces: 6 };
        let mut left = spp;
        while left > 16 {
            tracer.render(gpu, SIZE, &camera, &trace, 16);
            gpu.device.poll(wgpu::PollType::wait_indefinitely()).expect("poll");
            left -= 16;
        }
        let mut pixels = tracer.render(gpu, SIZE, &camera, &trace, left).read(gpu).expect("readback");
        fade_edges(&mut pixels);
        pixels
    }
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let preset = format!("{}/../../validation/reference/single_cylinder_4t_si.toml", env!("CARGO_MANIFEST_DIR"));
    let mut engine = Engine::new(EngineConfig::load(&preset).expect("preset"), 2500.0 * std::f64::consts::TAU / 60.0).expect("engine");
    let records = record(&mut engine);
    let mut scene = EngineScene::with_detail(&engine.geometry(), render3d::parts::Detail(2.0));
    scene.meshes.push(render3d::mesh::Mesh::sphere(32, 16));
    let lamp = (scene.meshes.len() - 1) as u32;
    let gpu = Gpu::headless().expect("gpu");
    let map = EnvMap::preset(EnvPreset::BlackRim, 1024);
    // The room stays dim: exposed for the combustion, the environment gives outlines only.
    let settings = RenderSettings { ev100: 9.0, env_intensity: 0.28, background: Background::Black, ..Default::default() };
    let mut tracer = PathTracer::with_backend(&gpu, true);
    println!("{}: RT cores {}", gpu.name, tracer.hardware());
    tracer.set_environment(&gpu, &map);
    tracer.set_meshes(&gpu, &scene.meshes);
    let shot = Shot { scene, records, lamp, settings };

    if args.first().is_some_and(|a| a == "stills") {
        let prefix = args.get(1).expect("usage: intro stills <prefix> [frame…]");
        let mut images: Vec<usize> = args[2..].iter().filter_map(|a| a.parse().ok()).collect();
        if images.is_empty() {
            images = vec![0, 60, 105, 149];
        }
        for i in images {
            let px = shot.render(&gpu, &mut tracer, i, 256);
            image::save_buffer(format!("{prefix}_{i:03}.png"), &px, SIZE[0], SIZE[1], image::ExtendedColorType::Rgba8).expect("png");
            println!("image {i}: {:.0}° from TDC", angle_at(i as f64));
        }
        return;
    }

    let mut jpegs = Vec::with_capacity(FRAMES);
    let start = std::time::Instant::now();
    for i in 0..FRAMES {
        let px = shot.render(&gpu, &mut tracer, i, SPP);
        let rgb: Vec<u8> = px.chunks_exact(4).flat_map(|p| [p[0], p[1], p[2]]).collect();
        let mut jpeg = Vec::new();
        image::codecs::jpeg::JpegEncoder::new_with_quality(&mut jpeg, 80).encode(&rgb, SIZE[0], SIZE[1], image::ExtendedColorType::Rgb8).expect("jpeg");
        jpegs.push(jpeg);
        println!("{}/{FRAMES}, {:.0} s", i + 1, start.elapsed().as_secs_f64());
    }
    let mut out = (jpegs.len() as u32).to_le_bytes().to_vec();
    for j in &jpegs {
        out.extend((j.len() as u32).to_le_bytes());
    }
    for j in &jpegs {
        out.extend_from_slice(j);
    }
    let folder = format!("{}/../app/assets/intro", env!("CARGO_MANIFEST_DIR"));
    std::fs::create_dir_all(&folder).expect("folder");
    std::fs::write(format!("{folder}/intro.bin"), &out).expect("write");
    println!("intro.bin: {:.1} MB", out.len() as f64 / 1e6);
}
