//! Sparks of the first cylinder, seen in its cut chamber.
//!
//! `cargo run --release -p render3d --example spark -- <preset> <out prefix>` writes:
//! - `<prefix>_ages.png`: one spark at several ages, in the fast view (top) and path traced (bottom);
//! - `<prefix>_advance.png`: the same crank angles with the advance of the preset (top) and 10° more at full speed (bottom);
//! - `<prefix>_gap.png`: the electrodes at the same ages, then the next spark (with `SPARK_GAP`, only this one);
//! - `<prefix>_far.png`: the whole engine without its ducts at the spark, fast view and path traced.

use render3d::camera::Orbit;
use render3d::env::{EnvMap, EnvPreset, ev100_for_illuminance};
use render3d::glam::Vec3;
use render3d::gpu::EnvTexture;
use render3d::{EngineScene, Gpu, Look, Palette, ParticleOptions, PathTracer, RasterRenderer, RenderSettings, SceneOptions, Section, TraceSettings, Visible};
use sim_core::engine::snapshot::EngineSnapshot;
use sim_core::engine::{Engine, EngineConfig};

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

/// Snapshots of the third cycle at crank angles of the first cylinder from its firing TDC, degrees; with `after`, from
/// its spark, in ms.
fn film(preset: &str, more: f64, after: bool, at: &[f64]) -> Vec<EngineSnapshot> {
    let mut cfg = EngineConfig::load(preset).expect("preset");
    cfg.ecu.enabled = false;
    cfg.advance += more.to_radians();
    let mut e = Engine::new(cfg, 200.0).expect("engine");
    while e.cycles < 2 {
        e.step().expect("step");
    }
    let mut out = Vec::new();
    let done = |e: &Engine| e.cylinder_sample(0).sparks.iter().map(|s| s.number).max().unwrap_or(0);
    let start = done(&e);
    let mut last = f64::MAX;
    while out.len() < at.len() {
        e.step().expect("step");
        let s = e.cylinder_sample(0);
        if after {
            let spark = s.sparks.iter().map(|s| s.time).fold(0.0, f64::max);
            if done(&e) > start && (e.time() - spark) * 1e3 >= at[out.len()] {
                out.push(e.snapshot());
            }
        } else {
            let a = s.angle_atdc_deg;
            if last < at[out.len()] && a >= at[out.len()] {
                out.push(e.snapshot());
            }
            last = a;
        }
    }
    out
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let (preset, prefix) = (args.get(1).expect("usage: spark <preset> <out prefix>"), args.get(2).expect("out prefix"));
    let ages = film(preset, 0.0, true, &[0.0, 0.15, 0.5, 1.0, 1.8]);
    let e = Engine::new(EngineConfig::load(preset).expect("preset"), 200.0).expect("engine");
    let scene = EngineScene::new(&e.geometry());
    let gpu = Gpu::headless().expect("gpu");
    let map = EnvMap::preset(LIGHT, 1024);
    let settings = RenderSettings { ev100: ev100_for_illuminance(map.incident_illuminance()) - LIGHT.exposure_bias(), background: render3d::Background::Colour([0.10, 0.11, 0.12]), ..Default::default() };
    let mut raster = RasterRenderer::new(&gpu);
    raster.set_environment(EnvTexture::new(&gpu, &map));
    raster.set_scene(&gpu, &scene);
    let mut tracer = PathTracer::new(&gpu);
    tracer.set_environment(&gpu, &map);
    tracer.set_meshes(&gpu, &scene.meshes);
    let d = &scene.dims;
    let (frame0, _) = scene.cylinder_frame(0);
    let near = Orbit { target: frame0.transform_point3(Vec3::new(d.e, 0.0, d.deck + 0.004)), yaw: 0.25, pitch: 0.06, distance: 1.15 * d.b / 0.48, ..Orbit::default() };
    let mut far = Orbit { yaw: 1.35, pitch: 0.05, ..Orbit::default() };
    let (lo, hi) = scene.core_bounds();
    far.frame(lo, hi);
    let (w, h) = (560u32, 480u32);
    let mut shoot = |snap: &EngineSnapshot, orbit: &Orbit, section, traced: bool| {
        let cam = orbit.camera();
        let options = SceneOptions { section, camera: cam.position, look: Look::Real, particles: ParticleOptions { on: false, ..Default::default() }, visible: Visible { ducts: section != Section::Longitudinal, turbo: false, ..Default::default() }, reference_luminance: 0.72 * 2f32.powf(settings.ev100), ..SceneOptions::default() };
        let frame = scene.frame(snap, &options, &Unused);
        let px = if traced {
            tracer.set_frames(&gpu, std::slice::from_ref(&frame));
            tracer.render(&gpu, [w, h], &cam, &TraceSettings { render: settings, max_bounces: 5 }, 96).read(&gpu)
        } else {
            raster.render(&gpu, [w, h], &cam, &frame, &settings).read(&gpu)
        };
        image::RgbaImage::from_raw(w, h, px.expect("readback")).expect("size")
    };
    let sheet = |name: &str, rows: Vec<Vec<image::RgbaImage>>| {
        let mut s = image::RgbaImage::new(w * rows[0].len() as u32, h * rows.len() as u32);
        for (y, r) in rows.iter().enumerate() {
            for (x, i) in r.iter().enumerate() {
                image::imageops::replace(&mut s, i, x as i64 * w as i64, y as i64 * h as i64);
            }
        }
        s.save(format!("{prefix}_{name}.png")).expect("png");
    };
    let cut = Section::Transverse;
    let geometry = e.geometry();
    let p = geometry.plugs.first().expect("plug");
    println!("plugs {:.4?}, camera side {:?}", geometry.plugs, near.camera().position);
    let gap = frame0.transform_point3(Vec3::new(d.e + p[0] as f32, p[1] as f32, d.deck + d.roof_at(geometry.roof, p[0] as f32, p[1] as f32) - 0.002));
    let close = Orbit { target: gap, distance: 0.016 / 0.48, pitch: 0.02, ..near };
    sheet("gap", [false, true].map(|t| ages.iter().map(|s| shoot(s, &close, cut, t)).collect()).into());
    if std::env::var_os("SPARK_GAP").is_some() {
        return;
    }
    sheet("ages", [false, true].map(|t| ages.iter().map(|s| shoot(s, &near, cut, t)).collect()).into());
    let whole = Section::Longitudinal;
    sheet("far", vec![vec![shoot(&ages[1], &far, whole, false), shoot(&ages[1], &far, whole, true)]]);
    let a = ages[0].cylinders[0].sparks.iter().max_by_key(|s| s.number).expect("spark").angle_deg;
    let at = [a - 9.0, a - 1.0, a + 1.0, a + 11.0];
    println!("spark at {a:.1}°, images at {at:.1?}");
    sheet("advance", [0.0, 10.0].map(|m| film(preset, m, false, &at).iter().map(|s| shoot(s, &near, cut, true)).collect()).into());
}
