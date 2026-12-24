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

/// White furnace tests of the path tracer: in a uniform environment of radiance L, a mirror of
/// reflectance 1 returns exactly L, and a white Lambertian sphere returns L (all light that
/// arrives is re-emitted; no self-occlusion on a convex body). They check the environment
/// sampling, the MIS weights and the BSDF normalisation together.
#[test]
fn path_tracer_passes_the_furnace_test() {
    use crate::scene::{Frame, Instance, Material};
    let Some(gpu) = device() else { return };
    let meshes = vec![crate::mesh::Mesh::sphere(96, 48)];
    let mut pt = crate::pathtrace::PathTracer::new(&gpu);
    pt.set_meshes(&gpu, &meshes);
    let level = 1000.0;
    pt.set_environment(&gpu, &crate::env::EnvMap { width: 64, height: 32, texels: vec![[level; 3]; 64 * 32] });
    let cam = crate::camera::Camera { position: glam::Vec3::new(3.0, 0.0, 0.0), target: glam::Vec3::ZERO, focal_mm: 200.0, f_number: 0.0, focus: 0.0 };
    let settings = crate::pathtrace::TraceSettings { max_bounces: 8, ..Default::default() };
    // Single-scattering GGX loses the light that would bounce between microfacets [S]: the
    // expected albedo of a white rough metal seen face-on is E(μ = 1, α) = E_h[G1(l)] over the
    // sampled normals, computed here by stratified quadrature.
    let e_ss = |alpha: f64| -> f64 {
        let a2 = alpha * alpha;
        let n = 400;
        let mut s = 0.0;
        for i in 0..n {
            for j in 0..n {
                let (u1, u2) = ((i as f64 + 0.5) / n as f64, (j as f64 + 0.5) / n as f64);
                let ct2 = (1.0 - u1) / (1.0 + (a2 - 1.0) * u1);
                let ct = ct2.sqrt();
                let _ = u2;
                // l = reflect(-n, h): cos θ_l = 2 cos² θ_h − 1.
                let nl = 2.0 * ct * ct - 1.0;
                if nl > 0.0 {
                    s += 2.0 * nl / (nl + (a2 + (1.0 - a2) * nl * nl).sqrt());
                }
            }
        }
        s / (n * n) as f64
    };
    let rough_expect = level * e_ss(0.25) as f32;
    assert!((e_ss(0.25) - 0.916).abs() < 0.003);
    for (name, mat, expect, tol) in [
        ("mirror", Material::metal([1.0; 3], 0.0), level, 0.01),
        ("rough white metal", Material::metal([1.0; 3], 0.5), rough_expect, 0.03),
        ("white Lambert", Material::dielectric([1.0; 3], 1.0), level, 0.08),
    ] {
        let mut m = mat;
        if name == "white Lambert" {
            // Pure diffuse: no specular layer (F0 = 0.04 would add light).
            m.base = [1.0; 3];
        }
        let frame = Frame { instances: vec![Instance { mesh: 0, transform: glam::Mat4::IDENTITY, material: m, clip: None }], plane: None };
        pt.set_frames(&gpu, &[frame]);
        pt.render(&gpu, [48, 48], &cam, &settings, 256);
        let rad = pt.read_radiance(&gpu).unwrap();
        // Centre of the image (the sphere seen nearly face-on), averaged over 8 × 8 pixels.
        let mut y = 0.0;
        for j in 20..28 {
            for i in 20..28 {
                y += crate::blackbody::luminance(rad[j * 48 + i]) / 64.0;
            }
        }
        println!("{name}: {y}");
        assert!((y / expect - 1.0).abs() < tol, "{name}: {y} vs {expect}");
        assert!(rad.iter().all(|p| p.iter().all(|v| v.is_finite())));
    }
}

#[test]
fn path_tracer_renders_the_engine() {
    let Some(gpu) = device() else { return };
    let g = crate::scene::tests::geometry(RoofGeom::PentRoof(0.35), 2, 0.0);
    let scene = EngineScene::new(&g);
    let mut pt = crate::pathtrace::PathTracer::new(&gpu);
    pt.set_meshes(&gpu, &scene.meshes);
    let mut orbit = Orbit::default();
    let (lo, hi) = scene.core_bounds();
    orbit.frame(lo, hi);
    let cam = crate::camera::Camera { f_number: 4.0, ..orbit.camera() };
    for section in [Section::Longitudinal, Section::XRay] {
        let frame = scene.frame(&crate::scene::tests::snapshot(&g, 30.0), &SceneOptions { section, camera: cam.position, ..SceneOptions::default() }, &Grey);
        pt.set_frames(&gpu, &[frame.clone(), frame]);
        let env = crate::env::EnvMap::preset(crate::env::EnvPreset::Studio, 256);
        let settings = crate::pathtrace::TraceSettings { render: RenderSettings { ev100: crate::env::ev100_for_luminance(env.mean_luminance()) - 2.0, ..Default::default() }, max_bounces: 4 };
        let out = pt.render(&gpu, [160, 100], &cam, &settings, 4);
        let px = out.read(&gpu).unwrap();
        let corner = &px[0..4];
        let differ = px.chunks(4).filter(|p| p.iter().zip(corner).any(|(a, b)| a.abs_diff(*b) > 8)).count();
        assert!(differ > 160 * 100 / 20, "{section:?}: {differ}");
        if let Ok(path) = std::env::var("MOTORSIM_PT_SHOT") {
            image::save_buffer(format!("{path}_{section:?}.png"), &px, 160, 100, image::ExtendedColorType::Rgba8).unwrap();
        }
    }
}

/// Path-traced still of a 4-cylinder engine (manual inspection): `MOTORSIM_SHOT` (path),
/// `MOTORSIM_ENV` (studio, dark, sky), `MOTORSIM_SPP`.
#[test]
#[ignore]
fn dump_pathtrace_png() {
    let Some(gpu) = device() else { return };
    let path = std::env::var("MOTORSIM_SHOT").unwrap_or_else(|_| "pathtrace.png".into());
    let preset = match std::env::var("MOTORSIM_ENV").as_deref() {
        Ok("dark") => crate::env::EnvPreset::DarkCell,
        Ok("sky") => crate::env::EnvPreset::Overcast,
        _ => crate::env::EnvPreset::Studio,
    };
    let spp: u32 = std::env::var("MOTORSIM_SPP").ok().and_then(|s| s.parse().ok()).unwrap_or(128);
    let g = crate::scene::tests::geometry(RoofGeom::PentRoof(0.35), 4, 0.0);
    let scene = EngineScene::new(&g);
    let mut pt = crate::pathtrace::PathTracer::new(&gpu);
    pt.set_meshes(&gpu, &scene.meshes);
    let env = crate::env::EnvMap::preset(preset, 1024);
    pt.set_environment(&gpu, &env);
    let mut orbit = Orbit::default();
    let (lo, hi) = scene.core_bounds();
    orbit.frame(lo, hi);
    let cam = crate::camera::Camera { f_number: 5.6, ..orbit.camera() };
    let frame = scene.frame(&crate::scene::tests::snapshot(&g, 30.0), &SceneOptions { section: Section::Longitudinal, camera: cam.position, gas: false, ..SceneOptions::default() }, &Grey);
    pt.set_frames(&gpu, &[frame]);
    let settings = crate::pathtrace::TraceSettings { render: RenderSettings { ev100: crate::env::ev100_for_luminance(env.mean_luminance()) - 2.0, ..Default::default() }, max_bounces: 6 };
    let t0 = std::time::Instant::now();
    let out = pt.render(&gpu, [960, 600], &cam, &settings, spp);
    let px = out.read(&gpu).unwrap();
    println!("{spp} spp in {:?}", t0.elapsed());
    image::save_buffer(&path, &px, 960, 600, image::ExtendedColorType::Rgba8).unwrap();
}
