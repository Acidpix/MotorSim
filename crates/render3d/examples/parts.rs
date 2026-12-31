//! Sheet of the parts of an engine, each alone and close, then the engine in section, to compare a shape before and
//! after a change: the cameras depend on the dimensions of the engine only.
//!
//! `cargo run --release -p render3d --example parts -- <preset> <out prefix>` writes `<prefix>_parts.png` (fast view)
//! and `<prefix>_views.png` (path traced, left out with `PARTS_FAST`). `PARTS_ONLY=<name,…>`: only these parts, each in its own large image.
//! `PARTS_TRACED`: those images path traced. `PARTS_BUCKET`: the valves driven by bucket tappets.

use render3d::camera::Orbit;
use render3d::env::{EnvMap, EnvPreset, ev100_for_illuminance};
use render3d::glam::Vec3;
use render3d::gpu::EnvTexture;
use render3d::scene::PartView;
use render3d::{EngineScene, Gpu, Look, Palette, ParticleOptions, PathTracer, RasterRenderer, RenderSettings, SceneOptions, Section, TraceSettings, Visible};
use sim_core::engine::{Engine, EngineConfig};

/// White studio: edges and facets show in the reflections of its lamps.
const LIGHT: EnvPreset = EnvPreset::PhotoWhiteStudio;

struct Unused;
impl Palette for Unused {
    fn gas(&self, _: f64, _: f64, _: f64, _: f64) -> [f32; 3] {
        [0.0; 3]
    }
    fn wall(&self, _: f64) -> [f32; 3] {
        [0.0; 3]
    }
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let (preset, prefix) = (args.get(1).expect("usage: parts <preset> <out prefix>"), args.get(2).expect("out prefix"));
    let only = std::env::var("PARTS_ONLY").ok();
    let mut config = EngineConfig::load(preset).expect("preset");
    if std::env::var_os("PARTS_BUCKET").is_some() {
        config.valve_drive = sim_core::engine::config::ValveDrive::Bucket;
    }
    let mut e = Engine::new(config, 200.0).expect("engine");
    // The first cylinder 40° after its firing TDC: crank turned, exhaust valves shut.
    while e.theta() < 40f64.to_radians() {
        e.step().expect("step");
    }
    let (geom, snap) = (e.geometry(), e.snapshot());
    let t = std::time::Instant::now();
    let scene = EngineScene::new(&geom);
    println!("scene: {:.2?}, {} meshes, {} triangles", t.elapsed(), scene.meshes.len(), scene.meshes.iter().map(|m| m.triangle_count()).sum::<usize>());
    let gpu = Gpu::headless().expect("gpu");
    let map = EnvMap::preset(LIGHT, 1024);
    let settings = RenderSettings { ev100: ev100_for_illuminance(map.incident_illuminance()) - LIGHT.exposure_bias(), background: render3d::Background::Colour([0.10, 0.11, 0.12]), ..Default::default() };
    let mut raster = RasterRenderer::new(&gpu);
    raster.set_environment(EnvTexture::new(&gpu, &map));
    raster.set_scene(&gpu, &scene);

    let d = &scene.dims;
    let b = d.b;
    let (frame0, _) = scene.cylinder_frame(0);
    let at = |x: f32, y: f32, z: f32| frame0.transform_point3(Vec3::new(d.e + x, y, z));
    let options = |section, camera| SceneOptions { section, camera, look: Look::Real, particles: ParticleOptions { on: false, ..Default::default() }, visible: Visible { ducts: false, turbo: false, ..Default::default() }, reference_luminance: 0.72 * 2f32.powf(settings.ev100), ..SceneOptions::default() };
    // Height seen at the target: 0.48 of the distance with the 50 mm lens.
    let shot = |target: Vec3, yaw: f32, pitch: f32, height: f32| Orbit { target, yaw, pitch, distance: height / 0.48, ..Orbit::default() };
    let pose = scene.frame(&snap, &options(Section::Closed, Vec3::X), &Unused);
    let first = |part| {
        let mut f = pose.clone();
        scene.keep_part(&mut f, part);
        f.instances.first().map(|i| i.transform)
    };
    let pin = first(PartView::Piston).expect("piston").w_axis.truncate();
    let (lo, hi) = scene.core_bounds();
    let long = hi.x - lo.x;
    let tensioner = scene.tensioner().unwrap_or_default();
    let mut shots = vec![
        ("head_top", PartView::Head, shot(at(0.0, 0.0, d.head_top), 0.7, 0.75, 1.9 * b)),
        ("head_under", PartView::Head, shot(at(0.0, 0.0, d.deck), 0.7, -0.95, 1.7 * b)),
        ("valves", PartView::Valves, shot(at(0.0, 0.0, d.deck + 0.5 * b), 0.5, 0.12, 1.9 * b)),
        ("valve_heads", PartView::Valves, shot(at(0.0, 0.0, d.deck + 0.2 * b), 0.6, -0.35, 0.9 * b)),
        ("piston_top", PartView::Piston, shot(pin, 0.6, 0.55, 1.25 * b)),
        ("piston_under", PartView::Piston, shot(pin, 0.35, -0.45, 1.25 * b)),
        ("rod", PartView::Rod, shot(at(0.0, 0.0, 0.5 * (d.l + d.r)), 1.2, 0.2, d.l + 1.1 * b)),
        ("rod_big_end", PartView::Rod, shot(at(d.r * 0.64, 0.0, d.r * 0.77), 1.1, 0.35, 1.2 * b)),
        ("crank", PartView::Crank, shot(Vec3::new(0.5 * (lo.x + hi.x), 0.0, 0.0), 1.0, 0.3, (0.8 * long).max(3.2 * b))),
        ("crank_throw", PartView::Crank, shot(at(0.0, 0.0, 0.0), 0.95, 0.25, 2.2 * (d.r + d.rc) * 0.7)),
        ("camshafts", PartView::Camshafts, shot(at(0.0, 0.0, d.head_top + 0.3 * b), 0.7, 0.35, 1.7 * b)),
        ("timing", PartView::Timing, shot(Vec3::new(hi.x, 0.0, 0.5 * hi.z), 0.42, 0.12, (hi.z + 2.0 * b).max(0.9 * (hi.y - lo.y)))),
        ("timing_crank", PartView::Timing, shot(Vec3::new(hi.x - 0.5 * b, 0.0, 0.35 * b), 0.5, 0.3, 1.9 * b)),
        ("timing_rollers", PartView::Timing, shot(tensioner.with_x(hi.x - 0.7 * b), 0.3, 0.2, 1.25 * b)),
        ("timing_cams", PartView::Timing, shot(at(0.0, 0.0, d.head_top + 0.25 * b).with_x(hi.x - 0.5 * b), 0.55, 0.45, 2.4 * b)),
        ("block", PartView::Block, shot((lo + hi) * 0.5, 0.8, 0.45, (0.7 * long).max(4.0 * b))),
    ];
    if let Some(t) = first(PartView::Plug) {
        let (tip, up) = (t.w_axis.truncate(), t.z_axis.truncate().normalize());
        shots.push(("plug", PartView::Plug, shot(tip + up * 0.034, 0.8, 0.15, 0.092)));
        shots.push(("plug_tip", PartView::Plug, shot(tip + up * 0.004, 0.8, -0.15, 0.022)));
    }
    let (w, h, cols) = if only.is_some() { (1280u32, 960u32, 1u32) } else { (640, 480, 4) };
    if let Some(o) = &only {
        shots.retain(|s| o.split(',').any(|o| o == s.0));
    }
    let mut sheet = image::RgbaImage::new(w * cols, h * (shots.len() as u32).div_ceil(cols));
    for (i, (name, part, orbit)) in shots.iter().enumerate() {
        println!("{}.{} {name}", i as u32 / cols + 1, i as u32 % cols + 1);
        let cam = orbit.camera();
        let mut frame = pose.clone();
        scene.keep_part(&mut frame, *part);
        frame.gas = Default::default();
        let px = if std::env::var_os("PARTS_TRACED").is_some() {
            let mut tracer = PathTracer::new(&gpu);
            tracer.set_environment(&gpu, &map);
            tracer.set_meshes(&gpu, &scene.meshes);
            tracer.set_frames(&gpu, &[frame]);
            tracer.render(&gpu, [w, h], &cam, &TraceSettings { render: settings, max_bounces: 5 }, 96).read(&gpu)
        } else {
            raster.render(&gpu, [w, h], &cam, &frame, &settings).read(&gpu)
        }
        .expect("readback");
        let tile = image::RgbaImage::from_raw(w, h, px).expect("size");
        image::imageops::replace(&mut sheet, &tile, (i as u32 % cols * w) as i64, (i as u32 / cols * h) as i64);
    }
    sheet.save(format!("{prefix}_parts.png")).expect("png");
    if only.is_some() || std::env::var_os("PARTS_FAST").is_some() {
        return;
    }

    let mut tracer = PathTracer::new(&gpu);
    tracer.set_environment(&gpu, &map);
    tracer.set_meshes(&gpu, &scene.meshes);
    let (w, h) = (960u32, 900u32);
    let mut sheet = image::RgbaImage::new(3 * w, h);
    let views = [(Section::Longitudinal, 1.1, 0.3, lo, hi), (Section::Transverse, 0.35, 0.2, lo, hi), (Section::Transverse, 0.2, 0.1, at(-b, b, d.deck - 0.9 * b), at(b, -b, d.head_top + 0.3 * b))];
    for (k, (section, yaw, pitch, lo, hi)) in views.into_iter().enumerate() {
        let mut orbit = Orbit { yaw, pitch, ..Orbit::default() };
        orbit.frame(lo.min(hi), lo.max(hi));
        let cam = orbit.camera();
        tracer.set_frames(&gpu, &[scene.frame(&snap, &options(section, cam.position), &Unused)]);
        let px = tracer.render(&gpu, [w, h], &cam, &TraceSettings { render: settings, max_bounces: 5 }, 64).read(&gpu).expect("readback");
        image::imageops::replace(&mut sheet, &image::RgbaImage::from_raw(w, h, px).expect("size"), k as i64 * w as i64, 0);
    }
    sheet.save(format!("{prefix}_views.png")).expect("png");
}
