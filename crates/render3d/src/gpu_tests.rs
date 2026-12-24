//! Rendering on a real device. Skipped (with a message) where no adapter is available, such as
//! on CI runners without a GPU.

use crate::camera::Orbit;
use crate::gpu::Gpu;
use crate::raster::{RasterRenderer, RenderSettings};
use crate::scene::{EngineScene, Palette, SceneOptions, Section};
use sim_core::engine::snapshot::RoofGeom;

struct Grey;
impl Palette for Grey {
    fn gas(&self, _: f64, t: f64, _: f64, _: f64) -> [f32; 3] {
        [(t / 3000.0) as f32, 0.2, 0.1]
    }
    fn wall(&self, t: f64) -> [f32; 3] {
        [(t / 1200.0) as f32; 3]
    }
}

pub(crate) fn device() -> Option<Gpu> {
    match Gpu::headless() {
        Ok(g) => Some(g),
        Err(e) => {
            eprintln!("no GPU adapter, test skipped: {e}");
            None
        }
    }
}

#[test]
fn raster_view_draws_the_engine_over_the_background() {
    let Some(gpu) = device() else { return };
    let g = crate::scene::tests::geometry(RoofGeom::PentRoof(0.35), 4, 0.0);
    let scene = EngineScene::new(&g);
    let mut r = RasterRenderer::new(&gpu);
    r.set_meshes(&gpu, &scene.meshes);
    let mut orbit = Orbit::default();
    let (lo, hi) = scene.bounds();
    orbit.frame(lo, hi);
    let cam = orbit.camera();
    let env = crate::env::EnvMap::preset(crate::env::EnvPreset::Studio, 256);
    let settings = RenderSettings { ev100: crate::env::ev100_for_luminance(env.mean_luminance()), ..RenderSettings::default() };
    let mut means = Vec::new();
    for section in [Section::Closed, Section::Longitudinal, Section::XRay] {
        let frame = scene.frame(&crate::scene::tests::snapshot(&g, 30.0), &SceneOptions { section, camera: cam.position, ..SceneOptions::default() }, &Grey);
        let out = r.render(&gpu, [320, 200], &cam, &frame, &settings);
        let px = out.read(&gpu).expect("readback");
        assert_eq!(px.len(), 320 * 200 * 4);
        let corner = &px[0..4];
        let differ = px.chunks(4).filter(|p| p.iter().zip(corner).any(|(a, b)| a.abs_diff(*b) > 8)).count();
        assert!(differ > 320 * 200 / 20, "{section:?}: engine not visible ({differ} pixels)");
        means.push(px.iter().map(|&v| v as u64).sum::<u64>());
    }
    // The three housing modes look different.
    assert!(means[0] != means[1] && means[1] != means[2]);
}

/// Writes a PNG of the raster view to `MOTORSIM_SHOT` (manual inspection).
#[test]
#[ignore]
fn dump_raster_png() {
    let Some(gpu) = device() else { return };
    let path = std::env::var("MOTORSIM_SHOT").unwrap_or_else(|_| "raster.png".into());
    let g = crate::scene::tests::geometry(RoofGeom::PentRoof(0.35), 4, 0.0);
    let scene = EngineScene::new(&g);
    let mut r = RasterRenderer::new(&gpu);
    r.set_meshes(&gpu, &scene.meshes);
    let mut orbit = Orbit::default();
    let (lo, hi) = scene.bounds();
    orbit.frame(lo, hi);
    let cam = orbit.camera();
    let ev = std::env::var("MOTORSIM_EV").ok().and_then(|s| s.parse().ok()).unwrap_or_else(|| crate::env::ev100_for_luminance(crate::env::EnvMap::preset(crate::env::EnvPreset::Studio, 256).mean_luminance()));
    let settings = RenderSettings { ev100: ev, ..RenderSettings::default() };
    let frame = scene.frame(&crate::scene::tests::snapshot(&g, 30.0), &SceneOptions { section: Section::Longitudinal, camera: cam.position, ..SceneOptions::default() }, &Grey);
    let out = r.render(&gpu, [960, 600], &cam, &frame, &settings);
    let px = out.read(&gpu).unwrap();
    image::save_buffer(&path, &px, 960, 600, image::ExtendedColorType::Rgba8).unwrap();
}

/// A lone sphere of each reference material, metered like the app (manual inspection).
#[test]
#[ignore]
fn dump_spheres_png() {
    use crate::scene::{Frame, Instance, materials::*};
    let Some(gpu) = device() else { return };
    let path = std::env::var("MOTORSIM_SHOT").unwrap_or_else(|_| "spheres.png".into());
    let meshes = vec![crate::mesh::Mesh::sphere(48, 24)];
    let mut r = RasterRenderer::new(&gpu);
    r.set_meshes(&gpu, &meshes);
    let mats = [STEEL, CAST_ALUMINIUM, ALUMINIUM, BLACK, CERAMIC, CAST_IRON, EXHAUST_STEEL];
    let instances = mats.iter().enumerate().map(|(k, m)| Instance { mesh: 0, transform: glam::Mat4::from_translation(glam::Vec3::new(0.0, (k as f32 - 3.0) * 0.25, 0.0)) * glam::Mat4::from_scale(glam::Vec3::splat(0.1)), material: *m, clip: None }).collect();
    let frame = Frame { instances, plane: None };
    let cam = crate::camera::Camera { position: glam::Vec3::new(2.5, 0.0, 0.4), target: glam::Vec3::ZERO, focal_mm: 50.0, f_number: 0.0, focus: 0.0 };
    let env = crate::env::EnvMap::preset(crate::env::EnvPreset::Studio, 1024);
    println!("env mean {} cd/m², E_h {} lx", env.mean_luminance(), env.horizontal_illuminance());
    let settings = RenderSettings { ev100: crate::env::ev100_for_luminance(env.mean_luminance()) - 2.0, ..RenderSettings::default() };
    let out = r.render(&gpu, [900, 260], &cam, &frame, &settings);
    let px = out.read(&gpu).unwrap();
    for k in 0..7 {
        let x = 450 + ((k as f32 - 3.0) * 0.25 / 2.5 / 0.2245 * 130.0) as i32;
        let i = (130 * 900 + x as usize) * 4;
        println!("material {k}: {:?}", &px[i..i + 3]);
    }
    image::save_buffer(&path, &px, 900, 260, image::ExtendedColorType::Rgba8).unwrap();
}
