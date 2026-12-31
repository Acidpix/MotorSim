//! Start-up film of the application (architecture §34.17): a piston, its rod and the valve train, seen from below, rises in slow
//! motion in the dark, its valves just closed, and the combustion lights it. The motion is that of
//! the simulation; the lighting is staged.
//!
//! `cargo run --release -p render3d --example intro` writes `crates/app/assets/intro/intro.bin`.
//! `-- stills <prefix> [frame…]` writes a few images as PNG instead, to set the shot.
//! The images as rendered, with their depths, stay in `target/site-media/intro`: `-- finish [f-number]` makes the film
//! again from them, `-- preview <prefix> <f-number> [frame…]` a few images of it.
//!
//! File: frame count (u32 LE), the byte length of each frame (u32 LE), then the JPEG images.

use glam::{Mat4, Vec3};
use image::RgbImage;
use image::imageops::{FilterType, resize};
use render3d::camera::{Camera, Orbit};
use render3d::env::{EnvMap, EnvPreset};
use render3d::pathtrace::MeshData;
use render3d::realtime::{Realtime, RealtimeSettings};
use render3d::reconstruct::ReconstructionQuality;
use render3d::scene::{Instance, Material};
use render3d::{Background, EngineScene, Frame, GasOptions, Gpu, Look, Palette, RenderSettings, SceneOptions, Section, TraceSettings};
use sim_core::engine::snapshot::EngineSnapshot;
use sim_core::engine::{Engine, EngineConfig};

mod look;
#[path = "look/defocus.rs"]
mod defocus;

/// Finish of the film; the edges fade to black on their own.
const FINISH: look::Look = look::Look { fringe: 0.0036, halation: 0.30, bloom: 0.06, contrast: 1.05, tints: 0.35, saturation: 1.14, vignette: 0.0, grain: 3.6 };

const SIZE: [u32; 2] = [1920, 1080];
const FRAMES: usize = 210;
/// Size of the rendered images: larger, for the marks of the metal to outlast the denoiser.
const FINE: [u32; 2] = [2880, 1620];
/// Samples per pixel of one pose, denoised with those of the poses before.
const SPP: u32 = 2;
/// Passes on the first pose, for the denoiser to settle.
const WARM: usize = 12;
/// Image at which the camera is aimed (its height stays the same for the whole film).
const CAMERA_REFERENCE: f64 = 170.0;
/// Aperture of the lens. The render has a pinhole: the blur out of focus is added from the depths.
const F_NUMBER: f32 = 4.0;
/// Steps of the depths kept beside the images, m.
const DEPTH_STEP: f32 = 5e-5;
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
    for (y, row) in pixels.chunks_exact_mut(3 * w).enumerate() {
        let fy = ramp(y, h, 0.2);
        for (x, p) in row.chunks_exact_mut(3).enumerate() {
            let f = fy * ramp(x, w, 0.25);
            for c in p {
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
            // That of the chamber stands among the valves: it goes out with the flame, before the piston uncovers it.
            let burning = 1.0 - smooth(8.0, 32.0, angle);
            let lamps = [
                (chamber, 0.13, [1.0, 0.45, 0.16], 0.4 * burning),
                (camera.target + (-right * 3.4 - view * 0.9 + Vec3::Z * 0.9) * d.b, 0.75, [1.0, 0.50, 0.20], 12.0),
                (camera.target + (right * 3.4 + view * 1.2 + Vec3::Z * 0.4) * d.b, 0.62, [1.0, 0.30, 0.07], 8.5),
            ];
            for (at, radius, colour, luminance) in lamps.into_iter().filter(|l| l.3 > 0.0) {
                let mut m = Material::dielectric([0.0; 3], 1.0);
                m.emission = colour.map(|c| c * luminance * white * f * flicker);
                frame.instances.push(Instance { mesh: self.lamp, transform: Mat4::from_translation(at) * Mat4::from_scale(Vec3::splat(radius * d.b)), material: m, clip: None, cells: None, bore: [0.0; 2] });
            }
        }
        frame
    }

    /// The denoiser follows the parts from one pose to the next: the images are rendered in their order. `settle`: the
    /// image does not follow the last one.
    fn render(&self, gpu: &Gpu, tracer: &mut Realtime, image: usize, settle: bool) -> Raw {
        let camera = self.camera(image as f64);
        let set = RealtimeSettings { trace: TraceSettings { render: self.settings, max_bounces: 6 }, quality: ReconstructionQuality::Native, samples: SPP };
        let mut sum = vec![0.0f32; 3 * (FINE[0] * FINE[1]) as usize];
        let mut depth = Vec::new();
        // Light adds up in linear units.
        let linear: Vec<f32> = (0..256).map(|c| (c as f32 / 255.0).powf(2.2)).collect();
        for k in 0..POSES {
            // A quarter of the interval between two images, as a 90° shutter (less blur on the moving parts).
            let mut frame = self.pose((image as f64 + 0.25 * (k as f64 / (POSES - 1) as f64 - 0.5)).max(0.0), &camera);
            frame.particles.on = false;
            for _ in 0..if settle && k == 0 { WARM } else { 1 } {
                tracer.render(gpu, FINE, &camera, &frame, &set).expect("image");
                gpu.device.poll(wgpu::PollType::wait_indefinitely()).expect("poll");
            }
            let pixels = tracer.output().expect("image").read(gpu).expect("readback");
            if k == POSES / 2 {
                depth = tracer.read_depth(gpu).expect("depths");
            }
            sum.chunks_exact_mut(3).zip(pixels.chunks_exact(4)).for_each(|(s, p)| (0..3).for_each(|k| s[k] += linear[p[k] as usize]));
        }
        let mean = sum.iter().map(|v| (255.0 * (v / POSES as f32).powf(1.0 / 2.2)).round() as u8).collect();
        let picture = resize(&RgbImage::from_raw(FINE[0], FINE[1], mean).expect("size"), SIZE[0], SIZE[1], FilterType::Lanczos3);
        let depth = image::ImageBuffer::from_fn(SIZE[0], SIZE[1], |x, y| {
            let at = |v: u32, k: usize| ((v as f32 + 0.5) * FINE[k] as f32 / SIZE[k] as f32) as usize;
            image::Luma([(depth[at(y, 1) * FINE[0] as usize + at(x, 0)] / DEPTH_STEP).min(65535.0) as u16])
        });
        // Sharp on the near valves and the front of the crown.
        let d = &self.scene.dims;
        let subject = Vec3::new(0.0, d.e, d.deck);
        let focus = (subject - camera.position).dot((camera.target - camera.position).normalize()) - 0.25 * d.b;
        Raw { picture, depth, focus }
    }
}

/// An image as rendered, with the distance of what it shows and that of the plane of focus, m.
struct Raw {
    picture: RgbImage,
    depth: image::ImageBuffer<image::Luma<u16>, Vec<u16>>,
    focus: f32,
}

impl Raw {
    fn folder() -> String {
        format!("{}/../../target/site-media/intro", env!("CARGO_MANIFEST_DIR"))
    }

    fn save(&self, image: usize) {
        let folder = Self::folder();
        self.picture.save(format!("{folder}/{image:03}.png")).expect("png");
        self.depth.save(format!("{folder}/{image:03}-depth.png")).expect("png");
        std::fs::write(format!("{folder}/{image:03}-focus.txt"), self.focus.to_string()).expect("focus");
    }

    fn load(image: usize) -> Raw {
        let folder = Self::folder();
        let open = |name: &str| image::open(format!("{folder}/{image:03}{name}.png")).expect("rendered image: run the example without argument first");
        Raw { picture: open("").to_rgb8(), depth: open("-depth").to_luma16(), focus: std::fs::read_to_string(format!("{folder}/{image:03}-focus.txt")).ok().and_then(|t| t.parse().ok()).expect("focus") }
    }

    /// The image as it is shown, by a lens of 85 mm at `f_number`.
    fn finish(&self, image: usize, f_number: f32) -> RgbImage {
        let f = 0.085;
        let depth: Vec<f32> = self.depth.pixels().map(|p| f32::from(p.0[0]) * DEPTH_STEP).collect();
        let far = 65534.0 * DEPTH_STEP;
        // Circle of confusion of a thin lens, on a picture 24 mm high. Nothing to blur in the black, and the glow of the
        // gas in front of it has no depth of its own.
        let radius: Vec<f32> = depth.iter().map(|&z| if z >= far { 0.0 } else { 0.5 * f * f / f_number * (z - self.focus).abs() / (z * (self.focus - f)) / 0.024 * SIZE[1] as f32 }).collect();
        let mut done = FINISH.apply(&defocus::defocus(&self.picture, &depth, &radius), SIZE, image as u32);
        fade_edges(&mut done);
        done
    }
}

/// Makes the film from the rendered images, on several threads.
fn pack(f_number: f32) {
    let done = std::sync::Mutex::new(vec![Vec::new(); FRAMES]);
    let next = std::sync::atomic::AtomicUsize::new(0);
    std::thread::scope(|s| for _ in 0..std::thread::available_parallelism().map_or(1, |n| n.get().div_ceil(2)) {
        s.spawn(|| loop {
            let i = next.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
            if i >= FRAMES {
                return;
            }
            let mut jpeg = Vec::new();
            image::codecs::jpeg::JpegEncoder::new_with_quality(&mut jpeg, 80).encode_image(&Raw::load(i).finish(i, f_number)).expect("jpeg");
            done.lock().expect("images")[i] = jpeg;
        });
    });
    let jpegs = done.into_inner().expect("images");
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

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let number = |i: usize| args.get(i).and_then(|a| a.parse().ok()).unwrap_or(F_NUMBER);
    match args.first().map(String::as_str) {
        Some("finish") => return pack(number(1)),
        Some("preview") => {
            let prefix = args.get(1).expect("usage: intro preview <prefix> <f-number> [frame…]");
            for i in args.iter().skip(3).filter_map(|a| a.parse().ok()) {
                Raw::load(i).finish(i, number(2)).save(format!("{prefix}_{i:03}.png")).expect("png");
            }
            return;
        }
        _ => {}
    }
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
    let mut tracer = Realtime::new(&gpu).expect("denoiser");
    tracer.set_environment(&gpu, &map);
    tracer.set_scene(&gpu, &MeshData::new(&scene.meshes, false), &scene.flow_paths());
    let shot = Shot { scene, records, lamp, settings };

    if args.first().is_some_and(|a| a == "stills") {
        let prefix = args.get(1).expect("usage: intro stills <prefix> [frame…]");
        let mut images: Vec<usize> = args[2..].iter().filter_map(|a| a.parse().ok()).collect();
        if images.is_empty() {
            images = vec![0, 60, 105, 149];
        }
        for i in images {
            tracer.reset();
            shot.render(&gpu, &mut tracer, i, true).finish(i, F_NUMBER).save(format!("{prefix}_{i:03}.png")).expect("png");
            println!("image {i}: {:.0}° from TDC", angle_at(i as f64));
        }
        return;
    }

    let start = std::time::Instant::now();
    std::fs::create_dir_all(Raw::folder()).expect("folder");
    for i in 0..FRAMES {
        shot.render(&gpu, &mut tracer, i, i == 0).save(i);
        println!("{}/{FRAMES}, {:.0} s", i + 1, start.elapsed().as_secs_f64());
    }
    pack(F_NUMBER);
}
