//! Stills of a preset for visual checks: runs the engine for a moment and writes PNG images.
//!
//! `cargo run --release -p render3d --example gallery -- <preset> <out prefix> [views] [env]`
//! (`views`: comma-separated among `front,rear,exhaust,intake,top,cut,trans,traced,joints,jointscut`, default
//! `exhaust,intake`; `env`: index in `EnvPreset::ALL`).

use render3d::camera::Orbit;
use render3d::env::{EnvMap, EnvPreset, ev100_for_illuminance};
use render3d::gpu::EnvTexture;
use render3d::{Background, ReconstructionQuality, EngineScene, Look, MeshData, Gpu, Palette, PathTracer, RasterRenderer, Realtime, RealtimeSettings, RenderSettings, SceneOptions, Section, TraceSettings, Visible};
use sim_core::engine::{Engine, EngineConfig};

struct Heat;
impl Palette for Heat {
    fn gas(&self, _: f64, t: f64, _: f64, _: f64) -> [f32; 3] {
        let x = ((t - 280.0) / 1500.0).clamp(0.0, 1.0) as f32;
        [x, 0.25 * (1.0 - (2.0 * x - 1.0).abs()), 0.6 * (1.0 - x)]
    }
    fn wall(&self, t: f64) -> [f32; 3] {
        [((t - 280.0) / 900.0).clamp(0.0, 1.0) as f32, 0.2, 0.2]
    }
}

/// One close view of every pipe end on a single sheet, with the fit of the pipes that meet there.
/// `cut`: in section through the axis of the pipe.
#[allow(clippy::too_many_arguments)]
fn joints(gpu: &Gpu, raster: &mut RasterRenderer, scene: &EngineScene, geom: &sim_core::engine::snapshot::EngineGeometry, snap: &sim_core::engine::snapshot::EngineSnapshot, settings: &RenderSettings, cut: bool, path: &str) {
    use glam::Vec3;
    let mut ends: Vec<(String, Vec3, Vec3, f32, f32)> = Vec::new();
    for (p, g) in scene.layout.pipes.iter().zip(&geom.pipes) {
        let Some(p) = p else { continue };
        let n = p.path.len();
        for (k, a, b) in [(0, p.path[0], p.path[1]), (1, p.path[n - 1], p.path[n - 2])] {
            ends.push((format!("{}.{}", g.name, ["L", "R"][k]), a, (a - b).normalize_or(Vec3::X), p.d[k], g.wall_thickness as f32));
        }
    }
    let mut spots: Vec<(Vec3, Vec3, f32, String)> = Vec::new();
    for e in &ends {
        let text = format!("{} d {:.1} w {:.1}", e.0, e.3 * 1e3, e.4 * 1e3);
        if let Some(s) = spots.iter_mut().find(|s| s.0.distance(e.1) < 0.006) {
            s.3 += &format!(" | {text} gap {:.1} mm kink {:.0}°", s.0.distance(e.1) * 1e3, (-s.1).dot(e.2).clamp(-1.0, 1.0).acos().to_degrees());
        } else {
            spots.push((e.1, e.2, e.3, text));
        }
    }
    for q in scene.layout.elements.iter().flat_map(|e| e.ports.iter().map(move |q| (e, q))) {
        if let Some(s) = spots.iter_mut().min_by(|a, b| a.0.distance(q.1.pos).total_cmp(&b.0.distance(q.1.pos))) {
            s.3 += &format!(" | {:?} d {:.1} gap {:.1} mm kink {:.0}°", q.0.kind, q.1.d * 1e3, s.0.distance(q.1.pos) * 1e3, (-s.1).dot(q.1.out).clamp(-1.0, 1.0).acos().to_degrees());
        }
    }
    // `GALLERY_ONLY=<text>`: only the joints named so, larger.
    let only = std::env::var("GALLERY_ONLY").ok();
    if let Some(o) = &only {
        spots.retain(|s| o.split(',').any(|o| s.3.contains(o)));
    }
    let (w, h, cols) = if only.is_some() { (640usize, 480usize, 3usize) } else { (400, 300, 5) };
    let rows = spots.len().div_ceil(cols);
    let mut sheet = image::RgbaImage::new((w * cols) as u32, (h * rows) as u32);
    let (lo, hi) = scene.core_bounds();
    for (i, (at, axis, d, text)) in spots.iter().enumerate() {
        println!("{}.{}: {text}", i / cols + 1, i % cols + 1);
        // From outside, square to the pipe.
        let away = *at - (lo + hi) * 0.5;
        let side = (away - *axis * away.dot(*axis)).normalize_or(axis.any_orthonormal_vector());
        let dir = (side + *axis * 0.25 + Vec3::Z * 0.15).normalize();
        let orbit = Orbit { target: *at, yaw: dir.y.atan2(dir.x), pitch: dir.z.asin(), distance: if only.is_some() { 8.0 } else { 13.0 } * d.max(0.03), ..Orbit::default() };
        let cam = orbit.camera();
        let mut frame = scene.frame(snap, &SceneOptions { section: if cut { Section::Free } else { Section::Closed }, camera: cam.position, look: Look::Real, reference_luminance: 0.72 * 2f32.powf(settings.ev100), ..SceneOptions::default() }, &Heat);
        if cut {
            let n = (side - *axis * side.dot(*axis)).normalize();
            frame.plane = Some(n.extend(-n.dot(*at)));
        }
        let px = raster.render(gpu, [w as u32, h as u32], &cam, &frame, settings).read(gpu).expect("readback");
        let tile = image::RgbaImage::from_raw(w as u32, h as u32, px).expect("size");
        image::imageops::replace(&mut sheet, &tile, ((i % cols) * w) as i64, ((i / cols) * h) as i64);
    }
    sheet.save(path).expect("png");
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let preset = args.get(1).expect("usage: gallery <preset> <out prefix> [views] [env]");
    let prefix = args.get(2).expect("out prefix");
    let views = args.get(3).map(String::as_str).unwrap_or("exhaust,intake");
    let env_i: usize = args.get(4).and_then(|s| s.parse().ok()).unwrap_or(0);
    let mut e = Engine::new(EngineConfig::load(preset).expect("preset"), 3000.0 * std::f64::consts::TAU / 60.0).expect("engine");
    let turns = std::env::var("GALLERY_TURNS").ok().and_then(|s| s.parse::<f64>().ok()).unwrap_or(2.6);
    while e.theta() < turns * std::f64::consts::TAU {
        e.step().expect("step");
    }
    let (mut geom, snap) = (e.geometry(), e.snapshot());
    geom.air_cooled |= std::env::var_os("GALLERY_AIR").is_some();
    // `GALLERY_CAMS=belt|chain`: another timing drive.
    match std::env::var("GALLERY_CAMS").as_deref() {
        Ok("belt") => geom.cam_drive = sim_core::engine::config::CamDrive::Belt,
        Ok("chain") => geom.cam_drive = sim_core::engine::config::CamDrive::Chain,
        _ => {}
    }
    let t = std::time::Instant::now();
    let scene = EngineScene::new(&geom);
    let err = scene.layout.pipes.iter().zip(&geom.pipes).filter_map(|(p, g)| p.as_ref().map(|p| (p.length_error, g.name.clone()))).filter(|x| x.0.abs() > 0.01).collect::<Vec<_>>();
    println!("length errors: {err:?}");
    println!("scene: {:?}, {} meshes, {} triangles", t.elapsed(), scene.meshes.len(), scene.meshes.iter().map(|m| m.triangle_count()).sum::<usize>());
    let gpu = Gpu::headless().expect("gpu");
    let preset = EnvPreset::ALL[env_i];
    let map = EnvMap::preset(preset, 1024);
    let settings = RenderSettings { ev100: ev100_for_illuminance(map.incident_illuminance()) - preset.exposure_bias(), background: if preset.black_background() { Background::Black } else { Background::Environment }, background_blur: 0.25, ..Default::default() };
    let mut raster = RasterRenderer::new(&gpu);
    raster.set_environment(EnvTexture::new(&gpu, &map));
    // `GALLERY_BACK=<picture file or environment index>`: another background.
    let mut settings = settings;
    let back = std::env::var("GALLERY_BACK").ok().map(|b| {
        let map = match b.parse::<usize>() {
            Ok(i) => {
                settings.background = Background::Decor;
                let m = EnvMap::preset(EnvPreset::ALL[i], 1024);
                m.as_backdrop(ev100_for_illuminance(m.incident_illuminance()) - EnvPreset::ALL[i].exposure_bias())
            }
            Err(_) => {
                (settings.background, settings.background_blur) = (Background::Picture, 0.0);
                EnvMap::picture(std::path::Path::new(&b)).expect("picture")
            }
        };
        EnvTexture::new(&gpu, &map)
    });
    if let Some(b) = &back {
        raster.set_backdrop(b.clone());
    }
    raster.set_scene(&gpu, &scene);
    raster.set_flow_paths(&gpu, &scene.flow_paths());
    // Images one simulated 0.2 ms apart: a slow-motion film (x 1/80 at 60 images/s).
    let mut snaps = vec![snap.clone()];
    for _ in 0..24 {
        let t = e.time() + 2e-4;
        while e.time() < t {
            e.step().expect("step");
        }
        snaps.push(e.snapshot());
    }
    let snap = snaps.last().unwrap().clone();
    let size = [1280, 800];
    for name in views.split(',') {
        if let Some(cut) = name.strip_prefix("joints") {
            joints(&gpu, &mut raster, &scene, &geom, &snap, &settings, !cut.is_empty(), &format!("{prefix}_{name}.png"));
            continue;
        }
        // `view-bare` leaves the ducts out.
        let (v, bare) = name.split_once('-').map_or((name, false), |(v, _)| (v, true));
        let (yaw, pitch, section) = match v {
            "front" => (0.15, 0.25, Section::Closed),
            "rear" => (3.0, 0.3, Section::Closed),
            "intake" => (-0.9, 0.35, Section::Closed),
            "top" => (0.9, 1.2, Section::Closed),
            "near" => (0.75, 0.3, Section::Closed),
            "side" => (-0.75, 0.3, Section::Closed),
            "low" => (2.2, 0.05, Section::Closed),
            "horiz" => (1.0, 0.9, Section::Horizontal),
            "cut" => (1.1, 0.35, Section::Longitudinal),
            "rtcut" => (1.1, 0.35, Section::Longitudinal),
            "rt" => (0.75, 0.3, Section::Closed),
            "rttrans" => (0.35, 0.25, Section::Transverse),
            "tcut" => (1.1, 0.35, Section::Longitudinal),
            "trans" | "ttrans" => (0.35, 0.25, Section::Transverse),
            _ => (0.9, 0.35, Section::Closed),
        };
        let mut orbit = Orbit { yaw, pitch, ..Orbit::default() };
        let (lo, hi) = if matches!(v, "cut" | "horiz" | "trans" | "traced" | "tcut" | "ttrans" | "rt" | "rtcut" | "rttrans" | "near" | "side" | "low") { scene.core_bounds() } else { scene.bounds() };
        orbit.frame(lo, hi);
        if matches!(v, "near" | "side" | "low") {
            orbit.distance *= 1.35;
        }
        if !matches!(v, "cut" | "horiz" | "trans" | "traced" | "tcut" | "ttrans" | "rt" | "rtcut" | "rttrans" | "near" | "side" | "low") {
            orbit.distance *= 0.75;
        }
        // `GALLERY_HEAD=<cylinder>`: close view of its head (`GALLERY_UP` bores above the deck, `GALLERY_YAW`, `GALLERY_PITCH`).
        let var = |n: &str| std::env::var(n).ok().and_then(|s| s.parse::<f32>().ok());
        if let Some(c) = var("GALLERY_HEAD") {
            let d = &scene.dims;
            orbit.target = scene.cylinder_frame(c as usize).0.transform_point3(glam::Vec3::new(d.e, 0.0, d.deck + var("GALLERY_UP").unwrap_or(0.35) * d.b));
            orbit.distance = 4.6 * d.b * var("GALLERY_ZOOM").unwrap_or(1.0);
        }
        orbit.yaw = var("GALLERY_YAW").unwrap_or(orbit.yaw);
        orbit.pitch = var("GALLERY_PITCH").unwrap_or(orbit.pitch);
        let cam = orbit.camera();
        let opt = SceneOptions { section, camera: cam.position, look: if std::env::var_os("GALLERY_DATA").is_some() { Look::Data } else { Look::Real }, cut: render3d::scene::SectionCut { clear_ducts: std::env::var_os("GALLERY_CLEAR").is_some(), offset: std::env::var("GALLERY_OFFSET").ok().and_then(|s| s.parse().ok()).unwrap_or(0.0), ..Default::default() }, visible: Visible { ducts: !bare, turbo: !bare, timing_cover: std::env::var_os("GALLERY_OPEN").is_none(), ..Default::default() }, reference_luminance: 0.72 * 2f32.powf(settings.ev100), ..SceneOptions::default() };
        let frame = scene.frame(&snap, &opt, &Heat);
        let path = std::path::PathBuf::from(format!("{prefix}_{name}.png"));
        if v.starts_with("rt") {
            let mut rt = match Realtime::new(&gpu) {
                Ok(r) => r,
                Err(e) => {
                    println!("{v}: {e}");
                    continue;
                }
            };
            rt.set_environment(&gpu, &map);
            if let Some(b) = &back {
                rt.set_backdrop(b.clone());
            }
            rt.set_scene(&gpu, &MeshData::new(&scene.meshes, false), &scene.flow_paths());
            let quality = ReconstructionQuality::ALL[std::env::var("GALLERY_DLSS").ok().and_then(|s| s.parse::<usize>().ok()).unwrap_or(2)];
            let out_size = if std::env::var_os("GALLERY_1440").is_some() { [2560, 1440] } else { size };
            let set = RealtimeSettings { trace: TraceSettings { render: settings, max_bounces: 4 }, quality, samples: 1 };
            let still = std::env::var_os("GALLERY_STILL").is_some();
            let n = if still { 64 } else { snaps.len() };
            let mut t = std::time::Instant::now();
            let mut times = render3d::realtime::Times::default();
            // The sequence of snapshots, or its last one again and again.
            for (k, s) in snaps.iter().chain(std::iter::repeat(&snap)).take(n).enumerate() {
                if k == n / 2 {
                    t = std::time::Instant::now();
                }
                let frame = scene.frame(if still { &snap } else { s }, &opt, &Heat);
                rt.render(&gpu, out_size, &cam, &frame, &set).expect("realtime");
                gpu.device.poll(wgpu::PollType::wait_indefinitely()).expect("poll");
                if rt.times() != Default::default() {
                    times = rt.times();
                }
            }
            println!("{v}: {quality:?} {:?} -> {out_size:?}, {:.1} ms per image, GPU {times:?}", rt.traced_size(), t.elapsed().as_secs_f64() * 1000.0 / (n - n / 2) as f64);
            rt.output().unwrap().save_png(&gpu, &path).expect("png");
        } else if matches!(v, "traced" | "tcut" | "ttrans") {
            let mut pt = PathTracer::with_backend(&gpu, std::env::var_os("GALLERY_SW").is_none());
            println!("{}: RT cores {}", gpu.name, pt.hardware());
            pt.set_environment(&gpu, &map);
            if let Some(b) = &back {
                pt.set_backdrop(b.clone());
            }
            let t = std::time::Instant::now();
            pt.set_meshes(&gpu, &scene.meshes);
            println!("path tracer meshes: {:?}", t.elapsed());
            pt.set_frames(&gpu, &[frame]);
            let t = std::time::Instant::now();
            pt.render(&gpu, size, &cam, &TraceSettings { render: settings, max_bounces: 6 }, 8);
            pt.read_radiance(&gpu).expect("readback");
            println!("path tracer: {:.1} ms per sample", t.elapsed().as_secs_f64() * 125.0);
            pt.render(&gpu, size, &cam, &TraceSettings { render: settings, max_bounces: std::env::var("GALLERY_B").ok().and_then(|s| s.parse().ok()).unwrap_or(6) }, std::env::var("GALLERY_SPP").ok().and_then(|s| s.parse().ok()).unwrap_or(96)).save_png(&gpu, &path).expect("png");
        } else {
            raster.render(&gpu, size, &cam, &frame, &settings).read(&gpu).expect("readback");
            let t = std::time::Instant::now();
            for k in 0..20 {
                let frame = scene.frame(&snaps[k + 4], &opt, &Heat);
                raster.render(&gpu, size, &cam, &frame, &settings);
            }
            let cpu = t.elapsed().as_secs_f64() * 50.0;
            raster.render(&gpu, size, &cam, &frame, &settings).save_png(&gpu, &path).expect("png");
            println!("{v}: {:.2} ms per frame ({cpu:.2} CPU), {} instances", t.elapsed().as_secs_f64() * 1000.0 / 21.0, frame.instances.len());
        }
    }
}
