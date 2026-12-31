//! Sheets of a two-stroke engine: its shapes in section, then its gas through a turn.
//!
//! `cargo run --release -p render3d --example two_stroke -- <preset> <out prefix> <shapes|flow> [rpm] [turns before]`
//! `shapes` writes `<prefix>_shapes.png` (path traced), `flow` writes `<prefix>_flow.png`: a section every 30° with the
//! particles, moved every 2°.

use render3d::camera::Orbit;
use render3d::env::{EnvMap, EnvPreset, ev100_for_illuminance};
use render3d::glam::Vec3;
use render3d::gpu::EnvTexture;
use render3d::scene::{CutSide, SectionCut};
use render3d::{EngineScene, Gpu, Look, Palette, ParticleOptions, PathTracer, RasterRenderer, RenderSettings, SceneOptions, Section, TraceSettings, Visible};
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

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let [preset, prefix, what] = [0, 1, 2].map(|i| args.get(i).expect("usage: two_stroke <preset> <out prefix> <shapes|flow> [rpm] [turns before]").clone());
    let number = |i: usize, or: f64| args.get(i).and_then(|s| s.parse().ok()).unwrap_or(or);
    let mut e = Engine::new(EngineConfig::load(&preset).expect("preset"), number(3, 9000.0) * std::f64::consts::TAU / 60.0).expect("engine");
    let turns = number(4, if what == "flow" { 8.0 } else { 0.0 });
    let to = |e: &mut Engine, deg: f64| {
        while e.theta().to_degrees() < deg {
            e.step().expect("step");
        }
    };
    let geom = e.geometry();
    let scene = EngineScene::new(&geom);
    let gpu = Gpu::headless().expect("gpu");
    let map = EnvMap::preset(LIGHT, 1024);
    let settings = RenderSettings { ev100: ev100_for_illuminance(map.incident_illuminance()) - LIGHT.exposure_bias(), background: render3d::Background::Colour([0.10, 0.11, 0.12]), ..Default::default() };
    let light = 0.72 * 2f32.powf(settings.ev100);
    let (b, deck) = (scene.dims.b, scene.dims.deck);
    let middle = Vec3::new(0.0, 0.0, 0.52 * deck);
    let shot = |target: Vec3, yaw: f32, pitch: f32, height: f32| Orbit { target, yaw, pitch, distance: height / 0.48, ..Orbit::default() };
    let (w, h) = (640u32, 720u32);
    if what == "shapes" {
        to(&mut e, 360.0 * turns + 150.0);
        let snap = e.snapshot();
        let free = |yaw_deg: f32| SectionCut { yaw_deg, removed: CutSide::Camera, ..SectionCut::default() };
        let level = |z: f32| SectionCut { offset: z - (deck - 0.35 * b), ..SectionCut::default() };
        let port = render3d::two_stroke::windows(&geom, &scene.dims).0.iter().find(|w| w.kind == sim_core::twostroke::PortKind::Transfer).map_or(0.5 * deck, |w| 0.5 * (w.z[0] + w.z[1]));
        let views = [
            (Section::Closed, SectionCut::default(), shot(middle, 0.75, 0.25, 4.6 * b)),
            (Section::Closed, SectionCut::default(), shot(middle, -2.2, 0.35, 4.6 * b)),
            (Section::Closed, SectionCut::default(), shot(middle, 2.4, -0.25, 4.6 * b)),
            (Section::Transverse, SectionCut::default(), shot(middle, 0.15, 0.1, 4.6 * b)),
            (Section::Longitudinal, SectionCut::default(), shot(middle, 1.4, 0.1, 4.6 * b)),
            (Section::Free, free(16.0), shot(middle, 0.3, 0.1, 4.6 * b)),
            (Section::Horizontal, level(port), shot(Vec3::new(0.0, 0.0, port), 0.5, 1.2, 2.6 * b)),
            (Section::Horizontal, level(render3d::two_stroke::base(&scene.dims) + 0.15 * b), shot(Vec3::new(0.0, 0.0, 0.3 * deck), 0.5, 1.1, 2.6 * b)),
        ];
        let mut tracer = PathTracer::new(&gpu);
        tracer.set_environment(&gpu, &map);
        tracer.set_meshes(&gpu, &scene.meshes);
        let mut sheet = image::RgbaImage::new(4 * w, 2 * h);
        for (k, (section, cut, orbit)) in views.into_iter().enumerate() {
            let cam = orbit.camera();
            let opt = SceneOptions { section, cut, camera: cam.position, look: Look::Real, particles: ParticleOptions { on: false, ..Default::default() }, visible: Visible { ducts: k > 2, ..Default::default() }, reference_luminance: light, ..SceneOptions::default() };
            tracer.set_frames(&gpu, &[scene.frame(&snap, &opt, &Unused)]);
            let px = tracer.render(&gpu, [w, h], &cam, &TraceSettings { render: settings, max_bounces: 4 }, 48).read(&gpu).expect("readback");
            image::imageops::replace(&mut sheet, &image::RgbaImage::from_raw(w, h, px).expect("size"), (k as u32 % 4 * w) as i64, (k as u32 / 4 * h) as i64);
        }
        sheet.save(format!("{prefix}_shapes.png")).expect("png");
        return;
    }
    let mut raster = RasterRenderer::new(&gpu);
    raster.set_environment(EnvTexture::new(&gpu, &map));
    raster.set_scene(&gpu, &scene);
    raster.set_flow_paths(&gpu, &scene.flow_paths());
    let cam = shot(middle + Vec3::new(0.0, 0.1 * b, 0.0), 0.05, 0.05, 4.4 * b).camera();
    let opt = SceneOptions { section: Section::Transverse, camera: cam.position, look: Look::Real, particles: ParticleOptions { count: 60_000, inside: 0.8, size_mm: 0.55, ..Default::default() }, reference_luminance: light, ..SceneOptions::default() };
    let mut sheet = image::RgbaImage::new(6 * w, 2 * h);
    let first = 360.0 * turns;
    // A turn for the particles to find their places, then the one that is shown.
    for k in 0..=360u32 {
        to(&mut e, first + 2.0 * k as f64);
        let px = raster.render(&gpu, [w, h], &cam, &scene.frame(&e.snapshot(), &opt, &Unused), &settings);
        if k >= 180 && k < 360 && (k - 180).is_multiple_of(15) {
            let n = (k - 180) / 15;
            let px = px.read(&gpu).expect("readback");
            image::imageops::replace(&mut sheet, &image::RgbaImage::from_raw(w, h, px).expect("size"), (n % 6 * w) as i64, (n / 6 * h) as i64);
        }
    }
    sheet.save(format!("{prefix}_flow.png")).expect("png");
}
