//! Rendering on a real device. Skipped (with a message) where no adapter is available, such as
//! on CI runners without a GPU.

use crate::camera::Orbit;
use crate::gpu::Gpu;
use crate::raster::{RasterRenderer, RenderSettings};
use crate::scene::{EngineScene, Palette, SceneOptions, Section};
use sim_core::engine::snapshot::RoofGeom;

pub(crate) struct Grey;
impl Palette for Grey {
    fn gas(&self, _: f64, t: f64, _: f64, _: f64) -> [f32; 3] {
        [(t / 3000.0) as f32, 0.2, 0.1]
    }
    fn wall(&self, t: f64) -> [f32; 3] {
        [(t / 1200.0) as f32; 3]
    }
}

/// Device of one test. NVIDIA's library keeps one state per process: with it, tests that each
/// open a device run one after the other.
pub(crate) struct TestGpu {
    gpu: Gpu,
    _alone: std::sync::MutexGuard<'static, ()>,
}

impl std::ops::Deref for TestGpu {
    type Target = Gpu;
    fn deref(&self) -> &Gpu {
        &self.gpu
    }
}

pub(crate) fn device() -> Option<TestGpu> {
    static ALONE: std::sync::Mutex<()> = std::sync::Mutex::new(());
    // A test that failed leaves nothing behind to protect.
    let alone = ALONE.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
    match Gpu::test_gpu() {
        Ok(gpu) => Some(TestGpu {
            gpu,
            _alone: alone,
        }),
        Err(e) => {
            eprintln!("no GPU adapter, test skipped: {e}");
            None
        }
    }
}

#[test]
fn raster_view_draws_the_engine_over_the_background() {
    let Some(gpu) = device() else { return };
    let g = crate::scene::tests::geometry(RoofGeom::PentRoof(0.35, 0.35), 4, 0.0);
    let scene = EngineScene::new(&g);
    let mut r = RasterRenderer::new(&gpu);
    r.set_meshes(&gpu, &scene.meshes);
    let mut orbit = Orbit::default();
    let (lo, hi) = scene.bounds();
    orbit.frame(lo, hi);
    let cam = orbit.camera();
    let env = crate::env::EnvMap::preset(crate::env::EnvPreset::Studio, 256);
    let settings = RenderSettings { ev100: crate::env::ev100_for_illuminance(env.incident_illuminance()), ..RenderSettings::default() };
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

/// A replaced background is exactly the colour asked for and does not change the lighting of the
/// engine, in both renderers; without any light a cold engine is black.
#[test]
fn background_is_independent_of_the_lighting() {
    use crate::env::{EnvMap, EnvPreset};
    use crate::raster::Background;
    let Some(gpu) = device() else { return };
    let mut g = crate::scene::tests::geometry(RoofGeom::PentRoof(0.35, 0.35), 1, 0.0);
    g.pipes.clear();
    g.links.clear();
    let scene = EngineScene::new(&g);
    let mut orbit = Orbit::default();
    let (lo, hi) = scene.core_bounds();
    orbit.frame(lo, hi);
    let cam = orbit.camera();
    let opt = SceneOptions { section: Section::Closed, gas: false, flame: false, glow: false, camera: cam.position, ..SceneOptions::default() };
    let frame = scene.frame(&crate::scene::tests::snapshot(&g, 30.0), &opt, &Grey);
    let size = [160u32, 100];
    let studio = EnvMap::preset(EnvPreset::Studio, 256);
    let dark = EnvMap::preset(EnvPreset::Dark, 64);
    let set = |background| RenderSettings { ev100: 8.0, background, ..Default::default() };
    let mut raster = RasterRenderer::new(&gpu);
    raster.set_meshes(&gpu, &scene.meshes);
    let mut pt = crate::pathtrace::PathTracer::new(&gpu);
    pt.set_meshes(&gpu, &scene.meshes);
    pt.set_frames(&gpu, std::slice::from_ref(&frame));
    let mut shoot = |env: &EnvMap, b: Background, traced: bool| -> Vec<u8> {
        if traced {
            pt.set_environment(&gpu, env);
            pt.render(&gpu, size, &cam, &crate::pathtrace::TraceSettings { render: set(b), max_bounces: 3 }, 8).read(&gpu).unwrap()
        } else {
            raster.set_environment(crate::gpu::EnvTexture::new(&gpu, env));
            raster.render(&gpu, size, &cam, &frame, &set(b)).read(&gpu).unwrap()
        }
    };
    for traced in [false, true] {
        let seen = shoot(&studio, Background::Environment, traced);
        let black = shoot(&studio, Background::Black, traced);
        // Corners: background; the middle of the image: engine.
        for k in [0, 159, 99 * 160, 99 * 160 + 159] {
            assert_eq!(&black[k * 4..k * 4 + 3], &[0, 0, 0], "traced {traced}");
            assert!(seen[k * 4] > 10);
        }
        let mid = (50 * 160 + 80) * 4;
        assert_eq!(seen[mid..mid + 3], black[mid..mid + 3], "traced {traced}");
        let none = shoot(&dark, Background::Environment, traced);
        assert!(none.chunks(4).all(|p| p[0] <= 1 && p[1] <= 1 && p[2] <= 1), "traced {traced}: light without a source");
    }
}

/// A section that leaves the pistons leaves their flame too, whole, whatever its direction and place, in both banks of
/// a V; a piston taken away with the removed side takes its flame.
#[test]
fn the_flame_is_seen_where_the_pistons_are() {
    use crate::raster::Background;
    use crate::scene::{Look, SectionCut};
    let Some(gpu) = device() else { return };
    use Section::{Free, Horizontal, Longitudinal, Transverse};
    for (section, bank, offset, keep_loose, seen) in [
        (Longitudinal, 0.0, -0.17, false, true),
        (Longitudinal, 0.8, 0.0, false, true),
        (Longitudinal, -0.8, 0.0, false, true),
        (Transverse, 0.0, -0.02, false, true),
        (Transverse, 0.0, -0.2, true, true),
        (Transverse, 0.0, -0.2, false, false),
        (Horizontal, 0.0, 0.0, false, true),
        (Free, 0.0, -0.17, true, true),
    ] {
        let mut g = crate::scene::tests::geometry(RoofGeom::PentRoof(0.35, 0.35), 1, bank);
        g.pipes.clear();
        g.links.clear();
        let scene = EngineScene::new(&g);
        let mut orbit = Orbit { yaw: 1.3, pitch: 0.3, ..Orbit::default() };
        let (lo, hi) = scene.core_bounds();
        orbit.frame(lo, hi);
        let cam = orbit.camera();
        let size = [240u32, 160];
        let set = RenderSettings { ev100: 8.0, background: Background::Black, ..Default::default() };
        let mut raster = RasterRenderer::new(&gpu);
        raster.set_meshes(&gpu, &scene.meshes);
        let mut pt = crate::pathtrace::PathTracer::new(&gpu);
        pt.set_meshes(&gpu, &scene.meshes);
        let mut shoot = |lit: bool, traced: bool| -> Vec<u8> {
            let mut opt = SceneOptions { section, look: Look::Real, cut: SectionCut { offset, keep_loose, ..Default::default() }, camera: cam.position, reference_luminance: 0.72 * 256.0, ..SceneOptions::default() };
            opt.particles.on = false;
            opt.medium.combustion = lit;
            let frame = scene.frame(&crate::scene::tests::snapshot(&g, 10.0), &opt, &Grey);
            if traced {
                pt.set_frames(&gpu, std::slice::from_ref(&frame));
                pt.render(&gpu, size, &cam, &crate::pathtrace::TraceSettings { render: set, max_bounces: 2 }, 8).read(&gpu).unwrap()
            } else {
                raster.render(&gpu, size, &cam, &frame, &set).read(&gpu).unwrap()
            }
        };
        for traced in [false, true] {
            let (lit, out) = (shoot(true, traced), shoot(false, traced));
            let n = lit.chunks(4).zip(out.chunks(4)).filter(|(a, b)| a[2] as i32 - b[2] as i32 > 40).count();
            assert!(if seen { n > 20 } else { n == 0 }, "{section:?}, bank {bank}, offset {offset}, traced {traced}: {n} pixels of flame");
        }
    }
}

/// The arc lights the chamber of the plug that fires, and that one only, the same in the three renderers; nothing
/// shows before the spark, nor once it is over.
#[test]
fn the_arc_lights_its_own_chamber() {
    use crate::pathtrace::{PathTracer, TraceSettings};
    use crate::raster::Background;
    use crate::scene::Look;
    let Some(gpu) = device() else { return };
    // A bank of a V hides the other: one cylinder on each in turn.
    for (bank, n) in [(0.0, 3), (0.8, 1), (-0.8, 1)] {
        let mut g = crate::scene::tests::geometry(RoofGeom::PentRoof(0.35, 0.35), n, bank);
        g.pipes.clear();
        g.links.clear();
        let scene = EngineScene::new(&g);
        let mut orbit = Orbit { yaw: 1.3, pitch: 0.15, ..Orbit::default() };
        let (lo, hi) = scene.core_bounds();
        orbit.frame(lo, hi);
        let cam = orbit.camera();
        let size = [210u32, 140];
        let set = RenderSettings { ev100: 8.0, background: Background::Black, ..Default::default() };
        let mut raster = RasterRenderer::new(&gpu);
        raster.set_meshes(&gpu, &scene.meshes);
        let mut tracers: Vec<PathTracer> = [false, true].into_iter().filter(|&hw| !hw || gpu.ray_query).map(|hw| PathTracer::with_backend(&gpu, hw)).collect();
        tracers.iter_mut().for_each(|t| t.set_meshes(&gpu, &scene.meshes));
        // Light added by a spark of cylinder `c` of age `age`: total, share within 0.7 bore of its gap, for each renderer.
        let mut added = |c: usize, age: f64| -> Vec<(f32, f32)> {
            let shots = [false, true].map(|lit| {
                let mut snap = crate::scene::tests::snapshot(&g, 10.0);
                snap.cylinders.iter_mut().for_each(|s| s.burning = false);
                if lit {
                    snap.cylinders[c].sparks[0] = sim_core::engine::sim::Spark { number: 1, time: snap.time - age, angle_deg: 0.0, lit: true };
                }
                let mut opt = SceneOptions { section: Section::Longitudinal, look: Look::Real, camera: cam.position, reference_luminance: 0.72 * 256.0, ..SceneOptions::default() };
                opt.particles.on = false;
                let frame = scene.frame(&snap, &opt, &Grey);
                let mut out = vec![raster.render(&gpu, size, &cam, &frame, &set).read(&gpu).unwrap()];
                for t in &mut tracers {
                    t.set_frames(&gpu, std::slice::from_ref(&frame));
                    out.push(t.render(&gpu, size, &cam, &TraceSettings { render: set, max_bounces: 3 }, 256).read(&gpu).unwrap());
                }
                out
            });
            let (m, _) = scene.cylinder_frame(c);
            let gap = m.transform_point3(glam::Vec3::new(scene.dims.e, 0.0, scene.dims.deck));
            let vp = cam.projection(size[0] as f32 / size[1] as f32) * cam.view();
            let px = |p: glam::Vec3| { let q = vp.project_point3(p); glam::Vec2::new((0.5 + 0.5 * q.x) * size[0] as f32, (0.5 - 0.5 * q.y) * size[1] as f32) };
            let r = 0.7 * scene.dims.b * (px(gap + glam::Vec3::Z * 0.01) - px(gap)).length() / 0.01;
            shots[0].iter().zip(&shots[1]).map(|(out, lit)| {
                let (mut all, mut here) = (0.0f32, 0.0f32);
                for (i, (a, b)) in lit.chunks(4).zip(out.chunks(4)).enumerate() {
                    let e = (0..3).map(|k| a[k] as f32 - b[k] as f32).sum::<f32>() / 3.0;
                    let at = glam::Vec2::new((i as u32 % size[0]) as f32, (i as u32 / size[0]) as f32);
                    all += e;
                    if at.distance(px(gap)) < r { here += e }
                }
                (all, here / all.max(1.0))
            }).collect()
        };
        for c in 0..n {
            let on = added(c, 1e-4);
            println!("bank {bank}, cylinder {c}: {on:.2?}");
            // Traced light also goes out of the cut chamber, on the parts around.
            assert!(on.iter().all(|s| s.0 > 600.0) && on[0].1 > 0.9 && on[1..].iter().all(|s| s.1 > 0.5), "bank {bank}, cylinder {c}: {on:?}");
            if let [_, sw, hw] = on[..] {
                assert!((sw.0 / hw.0 - 1.0).abs() < 0.03, "software {sw:?}, hardware {hw:?}");
            }
        }
        for age in [-1e-3, 2e-3] {
            assert!(added(0, age).iter().all(|s| s.0.abs() < 1.0), "bank {bank}, age {age}");
        }
    }
}

/// From afar the lighter meshes are drawn, whole or cut, and nobody sees it; from near the whole ones are.
#[test]
fn far_views_draw_lighter_meshes_unseen() {
    let Some(gpu) = device() else { return };
    let g = crate::scene::tests::geometry(RoofGeom::PentRoof(0.35, 0.35), 4, 0.0);
    let scene = EngineScene::new(&g);
    let snap = crate::scene::tests::snapshot(&g, 30.0);
    let (lo, hi) = scene.core_bounds();
    let (mut whole, mut light) = (RasterRenderer::new(&gpu), RasterRenderer::new(&gpu));
    whole.set_meshes(&gpu, &scene.meshes);
    light.set_scene(&gpu, &scene);
    let size = [640u32, 480];
    for section in [Section::Closed, Section::Longitudinal, Section::Transverse] {
        for far in [0.1, 1.0, 3.0] {
            let mut orbit = Orbit { yaw: 1.2, pitch: 0.3, ..Orbit::default() };
            orbit.frame(lo, hi);
            orbit.distance *= far;
            let cam = orbit.camera();
            let mut opt = SceneOptions { section, look: crate::scene::Look::Real, camera: cam.position, ..SceneOptions::default() };
            opt.particles.on = false;
            let frame = scene.frame(&snap, &opt, &Grey);
            let shoot = |r: &mut RasterRenderer| {
                let px = r.render(&gpu, size, &cam, &frame, &RenderSettings::default()).read(&gpu).unwrap();
                let t = std::time::Instant::now();
                for _ in 0..9 {
                    r.render(&gpu, size, &cam, &frame, &RenderSettings::default());
                }
                r.render(&gpu, size, &cam, &frame, &RenderSettings::default()).read(&gpu).unwrap();
                (px, r.triangles_drawn(), t.elapsed().as_secs_f64() * 100.0)
            };
            let ((a, na, ta), (b, nb, tb)) = (shoot(&mut whole), shoot(&mut light));
            // Seen over 2 × 2 pixels.
            let at = |v: &[u8], x: usize, y: usize| (0..4).map(|k| v[4 * ((y + k / 2) * size[0] as usize + x + k % 2) + 1] as f32).sum::<f32>() / 4.0;
            let mut off = 0;
            let mut mean = 0.0;
            for y in (0..480).step_by(2) {
                for x in (0..640).step_by(2) {
                    let e = (at(&a, x, y) - at(&b, x, y)).abs();
                    mean += e / 76800.0;
                    off += (e > 40.0) as u32;
                }
            }
            println!("{section:?} ×{far}: {na} -> {nb} triangles, {ta:.2} -> {tb:.2} ms, mean {mean:.2}, {off} blocks off");
            assert!(mean < 1.5 && off < 400, "{section:?} ×{far}: mean {mean}, {off} blocks");
            if far > 1.0 {
                assert!(nb * 4 < na, "{nb} of {na} triangles");
            }
        }
    }
}

/// A picture comes out with its own colours, the right way up, in both renderers, and another
/// environment than the one that lights the engine does not depend on the exposure.
#[test]
fn a_picture_and_a_decor_stand_behind_the_engine() {
    use crate::env::{EnvMap, EnvPreset};
    use crate::gpu::EnvTexture;
    use crate::raster::{Background, Fit};
    let Some(gpu) = device() else { return };
    // Four quarters, twice as wide as high.
    let path = std::env::temp_dir().join(format!("pistonforge_picture_{}.png", std::process::id()));
    let quarters = [[200u8, 40, 40], [40, 160, 60], [40, 70, 180], [230, 230, 230]];
    image::RgbImage::from_fn(64, 32, |x, y| image::Rgb(quarters[(x / 32 + 2 * (y / 16)) as usize])).save(&path).unwrap();
    let picture = EnvTexture::new(&gpu, &EnvMap::picture(&path).unwrap());
    std::fs::remove_file(&path).unwrap();
    let decor = EnvMap::preset(EnvPreset::Overcast, 256);
    let decor = EnvTexture::new(&gpu, &decor.as_backdrop(crate::env::ev100_for_illuminance(decor.incident_illuminance())));
    let mut raster = RasterRenderer::new(&gpu);
    let mut pt = crate::pathtrace::PathTracer::new(&gpu);
    pt.set_meshes(&gpu, &[crate::mesh::Mesh::cylinder(8)]);
    pt.set_frames(&gpu, &[crate::scene::Frame::default()]);
    let cam = Orbit::default().camera();
    let size = [160u32, 80];
    let mut shoot = |b: Background, fit: Fit, ev100: f32, traced: bool, size: [u32; 2]| {
        let set = RenderSettings { background: b, fit, ev100, ..Default::default() };
        let t = if b == Background::Decor { &decor } else { &picture };
        if traced {
            pt.set_backdrop(t.clone());
            pt.render(&gpu, size, &cam, &crate::pathtrace::TraceSettings { render: set, max_bounces: 2 }, 4).read(&gpu).unwrap()
        } else {
            raster.set_backdrop(t.clone());
            raster.render(&gpu, size, &cam, &crate::scene::Frame::default(), &set).read(&gpu).unwrap()
        }
    };
    // The software traversal too ends on a scene with nothing in it.
    let mut soft = crate::pathtrace::PathTracer::with_backend(&gpu, false);
    soft.set_meshes(&gpu, &[crate::mesh::Mesh::cylinder(8)]);
    soft.set_frames(&gpu, &[crate::scene::Frame::default()]);
    soft.render(&gpu, [16, 16], &cam, &Default::default(), 1).read(&gpu).unwrap();
    let near = |a: &[u8], b: &[u8]| a.iter().zip(b).take(3).all(|(x, y)| x.abs_diff(*y) <= 3);
    for traced in [false, true] {
        let v = shoot(Background::Picture, Fit::Cover, 5.0, traced, size);
        for (k, q) in quarters.iter().enumerate() {
            let (x, y) = (40 + 80 * (k % 2), 20 + 40 * (k / 2));
            let p = &v[(y * 160 + x) * 4..][..4];
            assert!(near(p, q), "traced {traced}, quarter {k}: {p:?} for {q:?}");
        }
        // A square view: bars above and below the whole picture, none when it covers.
        let bars = shoot(Background::Picture, Fit::Contain, 5.0, traced, [80, 80]);
        assert!(near(&bars[..4], &[0, 0, 0]) && near(&bars[(25 * 80 + 20) * 4..], &quarters[0]), "traced {traced}");
        let full = shoot(Background::Picture, Fit::Cover, 5.0, traced, [80, 80]);
        assert!(near(&full[..4], &quarters[0]), "traced {traced}");
        let (a, b) = (shoot(Background::Decor, Fit::Cover, 5.0, traced, size), shoot(Background::Decor, Fit::Cover, 12.0, traced, size));
        assert!(a.chunks(4).zip(b.chunks(4)).all(|(p, q)| near(p, q)) && a[0] > 20, "traced {traced}");
    }
}

/// The RT cores and the software traversal give the same image, whole or cut, within the noise.
#[test]
fn hardware_and_software_rays_agree() {
    use crate::pathtrace::{PathTracer, TraceSettings};
    let Some(gpu) = device() else { return };
    if !gpu.ray_query {
        eprintln!("no ray queries on {}, test skipped", gpu.name);
        return;
    }
    for bank in [0.0, std::f64::consts::FRAC_PI_2] {
        // The V has mirrored instances on one bank.
        let g = crate::scene::tests::geometry(RoofGeom::PentRoof(0.35, 0.35), 2, bank);
        let scene = EngineScene::new(&g);
        let mut orbit = Orbit::default();
        let (lo, hi) = scene.core_bounds();
        orbit.frame(lo, hi);
        let cam = orbit.camera();
        let snap = crate::scene::tests::snapshot(&g, 30.0);
        for (section, look) in [(Section::Closed, crate::scene::Look::Real), (Section::Longitudinal, crate::scene::Look::Real), (Section::Transverse, crate::scene::Look::Data), (Section::XRay, crate::scene::Look::Data)] {
            let frame = scene.frame(&snap, &SceneOptions { section, look, camera: cam.position, ..SceneOptions::default() }, &Grey);
            let shoot = |hw: bool| {
                let mut pt = PathTracer::with_backend(&gpu, hw);
                assert_eq!(pt.hardware(), hw);
                pt.set_meshes(&gpu, &scene.meshes);
                pt.set_frames(&gpu, std::slice::from_ref(&frame));
                pt.render(&gpu, [96, 60], &cam, &TraceSettings { max_bounces: 3, ..Default::default() }, 192);
                pt.read_radiance(&gpu).unwrap()
            };
            let (a, b) = (shoot(false), shoot(true));
            // Same random sequence, so the images differ only where rounding changes a path. Seen
            // in the display range, over 4 × 4 blocks.
            let tone = |c: [f32; 3]| { let l = crate::blackbody::luminance(c) / 500.0; l / (1.0 + l) };
            let block = |v: &[[f32; 3]], x: usize, y: usize| (0..16).map(|k| tone(v[(y * 4 + k / 4) * 96 + x * 4 + k % 4])).sum::<f32>() / 16.0;
            let mut worst = 0.0f32;
            let mut mean = 0.0f32;
            for y in 0..15 {
                for x in 0..24 {
                    let e = (block(&a, x, y) - block(&b, x, y)).abs();
                    worst = worst.max(e);
                    mean += e / 360.0;
                }
            }
            println!("{section:?} {look:?} bank {bank:.1}: mean {mean:.4}, worst {worst:.4}");
            assert!(mean < 0.004 && worst < 0.05, "{section:?} {look:?}: mean {mean}, worst {worst}");
        }
    }
}

/// One hardware tracer that follows a turning engine sees every pose as the software one does: the
/// structures of the meshes are used again and again, those of the poses rebuilt.
#[test]
fn hardware_rays_follow_a_moving_engine() {
    use crate::pathtrace::{PathTracer, TraceSettings};
    let Some(gpu) = device() else { return };
    if !gpu.ray_query {
        eprintln!("no ray queries on {}, test skipped", gpu.name);
        return;
    }
    let g = crate::scene::tests::geometry(RoofGeom::PentRoof(0.35, 0.35), 2, 0.0);
    let scene = EngineScene::new(&g);
    let mut orbit = Orbit::default();
    let (lo, hi) = scene.core_bounds();
    orbit.frame(lo, hi);
    let cam = orbit.camera();
    let pose = |k: usize| scene.frame(&crate::scene::tests::snapshot(&g, 30.0 + 40.0 * k as f64), &SceneOptions { section: Section::Longitudinal, look: crate::scene::Look::Real, camera: cam.position, ..SceneOptions::default() }, &Grey);
    let set = TraceSettings { max_bounces: 2, ..Default::default() };
    let tracer = |hw| { let mut pt = PathTracer::with_backend(&gpu, hw); pt.set_meshes(&gpu, &scene.meshes); pt };
    let (mut soft, mut hard) = (tracer(false), tracer(true));
    let tone = |c: &[f32; 3]| { let l = crate::blackbody::luminance(*c) / 500.0; l / (1.0 + l) };
    let mut before: Option<Vec<[f32; 3]>> = None;
    for k in 0..12 {
        // Poses drawn without waiting for the card, as in the live view, come before the one read.
        for past in k..k + 3 {
            hard.set_frames(&gpu, &[pose(past)]);
            hard.render(&gpu, [96, 60], &cam, &set, 1);
        }
        let shoot = |pt: &mut PathTracer| {
            pt.set_frames(&gpu, &[pose(k)]);
            pt.render(&gpu, [96, 60], &cam, &set, 32);
            pt.read_radiance(&gpu).unwrap()
        };
        let (a, b) = (shoot(&mut soft), shoot(&mut hard));
        let apart = |a: &[[f32; 3]], b: &[[f32; 3]]| a.iter().zip(b).map(|(x, y)| (tone(x) - tone(y)).abs()).sum::<f32>() / a.len() as f32;
        let e = apart(&a, &b);
        let moved = before.as_ref().map_or(1.0, |p| apart(p, &a));
        println!("pose {k}: mean {e:.5}, moved {moved:.5}");
        assert!(e < 0.002 && moved > 2.0 * e, "pose {k}: mean {e}, moved {moved}");
        before = Some(a);
    }
}

/// Particles stay in their ducts and cylinders, stop with the simulation, and run backwards when
/// the simulated flow does.
#[test]
fn particles_follow_the_simulated_flow() {
    use crate::gas::{GasFrame, GasOptions};
    use crate::particles::{FlowFrame, ParticleOptions, Particles};
    let Some(gpu) = device() else { return };
    let g = crate::scene::tests::geometry(RoofGeom::PentRoof(0.35, 0.35), 1, 0.0);
    let scene = EngineScene::new(&g);
    let mut p = Particles::new(&gpu, crate::gpu::HDR_FORMAT, None, 1);
    p.set_paths(&gpu, &scene.flow_paths());
    let snap = crate::scene::tests::snapshot(&g, 30.0);
    let frame = scene.frame(&snap, &SceneOptions { look: crate::scene::Look::Real, ..SceneOptions::default() }, &Grey);
    let mut gas: GasFrame = frame.gas;
    gas.set_options(&GasOptions::default(), true, 100.0, 0.0, false, [0.0, 1.0, 0.0]);
    let o = ParticleOptions { count: 4096, turbulence: 0.0, life: 1e6, ..Default::default() };
    let mut flow = FlowFrame::new(&g, &snap);
    flow.ways.clear();
    let mut go = |time: f64, u: f32| {
        flow.time = time;
        for c in &mut flow.cells {
            c[0] = u;
        }
        let mut enc = gpu.device.create_command_encoder(&Default::default());
        p.advance(&gpu, &mut enc, &flow, &gas, &o);
        gpu.queue.submit([enc.finish()]);
        p.read(&gpu)
    };
    go(0.0, 10.0);
    let a = go(1e-3, 10.0);
    let b = go(2e-3, 10.0);
    let still = go(2e-3, 10.0);
    let back = go(3e-3, -10.0);
    let ducts = |v: &[[f32; 4]; 6]| v[0][3] > -0.5;
    // Median displacement along the pipes, where the particle did not leave by an end.
    let shift = |x: &[[[f32; 4]; 6]], y: &[[[f32; 4]; 6]]| {
        let mut d: Vec<f32> = x.iter().zip(y).filter(|(p, q)| ducts(p) && p[0][3] == q[0][3] && (0.2..0.8).contains(&p[0][0]) && (q[0][0] - p[0][0]).abs() < 0.1).map(|(p, q)| q[0][0] - p[0][0]).collect();
        d.sort_by(f32::total_cmp);
        d[d.len() / 2]
    };
    // 10 m/s for 1 ms in a 0.4 m pipe: 2.5 % of its length, within the velocity profile.
    let s = shift(&a, &b);
    assert!((0.018..0.032).contains(&s), "forward {s}");
    assert_eq!(shift(&b, &still), 0.0, "paused simulation");
    let r = shift(&still, &back);
    assert!((-0.032..-0.018).contains(&r), "reverse {r}");
    let mut in_cylinder = 0;
    for q in &back {
        let w = glam::Vec3::new(q[1][0], q[1][1], q[1][2]);
        assert!(w.is_finite());
        if ducts(q) {
            let path = &scene.layout.pipes[q[0][3] as usize].as_ref().unwrap().path;
            let d = path.windows(2).map(|s| { let e = s[1] - s[0]; let t = ((w - s[0]).dot(e) / e.length_squared().max(1e-12)).clamp(0.0, 1.0); w.distance(s[0] + e * t) }).fold(f32::MAX, f32::min);
            assert!(d < 0.0178, "{d} m from the centre line of a 35 mm pipe");
        } else {
            in_cylinder += 1;
            // Bore 80 mm about the axis x = 0, y = offset; between crown and roof.
            assert!(glam::Vec2::new(w.x, w.y - scene.dims.e).length() < 0.0401, "{w}");
            assert!(w.z < scene.dims.deck + scene.dims.roof_h + 1e-4 && w.z > 0.0);
        }
    }
    assert!(in_cylinder > 1000);
}

/// Particles go from one pipe to the next, and leave and come back only by the ends that lead nowhere.
#[test]
fn particles_go_on_into_the_next_pipe() {
    use crate::particles::{FlowFrame, ParticleOptions, Particles};
    let Some(gpu) = device() else { return };
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../../presets/single_cylinder_4t_si_ducts.toml");
    let engine = sim_core::engine::Engine::new(sim_core::engine::EngineConfig::load(path).unwrap(), 300.0).unwrap();
    let (g, snap) = (engine.geometry(), engine.snapshot());
    let scene = EngineScene::new(&g);
    let mut p = Particles::new(&gpu, crate::gpu::HDR_FORMAT, None, 1);
    p.set_paths(&gpu, &scene.flow_paths());
    let gas = scene.frame(&snap, &SceneOptions::default(), &Grey).gas;
    let o = ParticleOptions { count: 8192, turbulence: 0.0, life: 1e6, cylinders: false, spray: false, ..Default::default() };
    let mut flow = FlowFrame::new(&g, &snap);
    for c in &mut flow.cells {
        c[0] = 30.0;
    }
    // Speeds of its own, not those of the engine.
    flow.ways.clear();
    flow.shut.clear();
    let (mut before, mut crossed): (Vec<[[f32; 4]; 6]>, usize) = (Vec::new(), 0);
    for k in 0..200 {
        flow.time = k as f64 * 2e-4;
        let mut enc = gpu.device.create_command_encoder(&Default::default());
        p.advance(&gpu, &mut enc, &flow, &gas, &o);
        gpu.queue.submit([enc.finish()]);
        let now = p.read(&gpu);
        let place = |q: &[[f32; 4]; 6]| glam::Vec3::new(q[1][0], q[1][1], q[1][2]);
        for (a, b) in before.iter().zip(&now).filter(|(a, b)| a[4][3] >= 0.0 && b[4][3] >= 0.0) {
            // 6 mm at the mean speed; the pipes of this preset meet in line or within a throttle body.
            let step = place(a).distance(place(b));
            assert!(step < 0.02, "image {k}: {step} m, from pipe {} at {} to pipe {} at {}", a[0][3], a[0][0], b[0][3], b[0][0]);
            crossed += usize::from(a[0][3] != b[0][3]);
        }
        before = now;
    }
    let outside = before.iter().filter(|q| q[4][3] < 0.0).count() as f32 / before.len() as f32;
    assert!(crossed > 1000 && (0.05..0.5).contains(&outside), "{crossed} crossings, {outside} outside");
}

/// Particles of the cylinders of one engine, moved without turbulence: places in the frame of each cylinder.
struct Stirred {
    gpu: TestGpu,
    particles: crate::particles::Particles,
    frame: crate::scene::Frame,
    time: f64,
}

impl Stirred {
    fn new(bank: f64, set: impl Fn(&mut sim_core::engine::snapshot::CylinderSample)) -> Option<(Stirred, EngineScene)> {
        let gpu = device()?;
        let g = crate::scene::tests::geometry(RoofGeom::PentRoof(0.35, 0.35), if bank > 0.0 { 2 } else { 1 }, bank);
        let scene = EngineScene::new(&g);
        let mut snap = crate::scene::tests::snapshot(&g, 30.0);
        snap.omega = 0.0;
        for c in &mut snap.cylinders {
            // Half the stroke down.
            (c.piston_from_tdc, c.valve_lifts, c.volume) = (0.043, vec![0.0; 4], 0.25 * std::f64::consts::PI * 0.08 * 0.08 * 0.05);
            set(c);
        }
        let o = crate::particles::ParticleOptions { count: 8192, turbulence: 0.0, life: 1e6, ducts: false, ..Default::default() };
        let frame = scene.frame(&snap, &SceneOptions { particles: o, ..SceneOptions::default() }, &Grey);
        let mut particles = crate::particles::Particles::new(&gpu, crate::gpu::HDR_FORMAT, None, 1);
        particles.set_paths(&gpu, &scene.flow_paths());
        Some((Stirred { gpu, particles, frame, time: 0.0 }, scene))
    }

    fn go(&mut self, dt: f64) -> Vec<[[f32; 4]; 6]> {
        self.time += dt;
        self.frame.flow.time = self.time;
        let mut enc = self.gpu.device.create_command_encoder(&Default::default());
        self.particles.advance(&self.gpu, &mut enc, &self.frame.flow, &self.frame.gas, &self.frame.particles);
        self.gpu.queue.submit([enc.finish()]);
        self.particles.read(&self.gpu)
    }
}

/// Place of a particle of cylinder `k` in the frame of its head: exhaust towards +x, deck at z = 0.
fn in_head(scene: &EngineScene, q: &[[f32; 4]; 6]) -> (usize, glam::Vec3) {
    let k = (-1.0 - q[0][3]) as usize;
    let (frame, side) = scene.cylinder_frame(k);
    let l = frame.inverse().transform_point3(glam::Vec3::new(q[1][0], q[1][1], q[1][2])) - glam::Vec3::new(scene.dims.e, 0.0, scene.dims.deck);
    (k, glam::Vec3::new(side * l.x, l.y, l.z))
}

/// The charge turns by ω dt, from the exhaust side towards +y, under both banks of a V.
#[test]
fn particles_turn_with_the_simulated_swirl() {
    let Some((mut s, scene)) = Stirred::new(1.2, |c| c.swirl = 400.0) else { return };
    s.go(0.0);
    let (a, b) = (s.go(1e-3), s.go(1e-3));
    let mut seen = [0; 2];
    for (p, q) in a.iter().zip(&b) {
        let ((k, p), (_, q)) = (in_head(&scene, p), in_head(&scene, q));
        if p.truncate().length() > 0.01 {
            let turn = p.truncate().angle_to(q.truncate());
            assert!((turn - 0.4).abs() < 0.01, "cylinder {k}: {turn} rad");
            seen[k] += 1;
        }
    }
    assert!(seen[0] > 1000 && seen[1] > 1000);
    let c = s.go(0.0);
    assert!(b.iter().zip(&c).all(|(p, q)| (0..3).all(|i| (p[1][i] - q[1][i]).abs() < 1e-6)), "paused");
}

/// The tumble goes to the exhaust side under the head and back over the piston.
#[test]
fn particles_turn_with_the_simulated_tumble() {
    let Some((mut s, scene)) = Stirred::new(0.0, |c| c.tumble = 0.5) else { return };
    s.go(0.0);
    let (a, b) = (s.go(5e-5), s.go(5e-5));
    let (mut top, mut low) = (Vec::new(), Vec::new());
    for (p, q) in a.iter().zip(&b) {
        let z = p[0][2];
        let ((_, l), (_, m)) = (in_head(&scene, p), in_head(&scene, q));
        if l.truncate().length() < 0.015 {
            if z > 0.85 { top.push((m.x - l.x) / 5e-5) } else if z < 0.15 { low.push((m.x - l.x) / 5e-5) }
        }
    }
    let mean = |v: &[f32]| v.iter().sum::<f32>() / v.len() as f32;
    // Peak speed of the cell along x: A π/H = 0.5 π / 0.05 = 31 m/s.
    assert!((20.0..34.0).contains(&mean(&top)), "{} m/s under the head", mean(&top));
    assert!((-34.0..-20.0).contains(&mean(&low)), "{} m/s over the piston", mean(&low));
}

/// Gas leaves only through the valves that are open, and comes in through the gap they leave.
#[test]
fn particles_go_round_the_open_valves() {
    // Valves of the test engine: intake 0 and 1, exhaust 2 and 3. One of each kind stays closed.
    let Some((mut s, scene)) = Stirred::new(0.0, |c| (c.valve_lifts, c.valve_jets) = (vec![0.0, 0.0, 0.005, 0.0], [0.0, -150.0])) else { return };
    s.go(0.0);
    let mut out = Vec::new();
    let mut passing = 0;
    for _ in 0..200 {
        out = s.go(2e-5);
        for q in &out {
            assert!(q[4][3] == 0.0 || q[4][3] == 3.0 || q[4][3] == -1.0, "through a closed valve: {}", q[4][3]);
            passing += usize::from(q[4][3] > 0.0);
        }
    }
    let gone = out.iter().filter(|q| q[4][3] < 0.0).count();
    // 4 ms at 150 m/s through 0.7 π · 22 mm · 5 mm: 0.14 l of the 0.25 l, thinned as it goes.
    assert!(passing > 1000 && (0.25..0.65).contains(&(gone as f32 / out.len() as f32)), "{passing} seen, {gone} gone");
    // Intake through the second valve.
    let (lift, jet) = (0.004f32, 80.0f32);
    s.frame.flow.cylinders[0] = [jet, 0.0, 0.0, 0.0];
    s.frame.flow.lifts[0] = [0.0; crate::particles::MAX_VALVES];
    s.frame.flow.lifts[0][1] = lift;
    let mut before = out;
    let v = scene.geometry.valves[1];
    let seat = glam::Vec3::new(v.x as f32, v.y as f32, scene.dims.roof_at(scene.geometry.roof, v.x as f32, v.y as f32));
    let ax = scene.dims.roof_axis(scene.geometry.roof, v.x as f32, v.y as f32);
    let dh = v.head_diameter as f32;
    let (mut inside, mut freed) = (0, 0);
    for _ in 0..100 {
        let now = s.go(1e-5);
        for (p, q) in before.iter().zip(&now) {
            // Some gas was still passing the exhaust valve when it shut.
            assert!([-1.0, 0.0, 2.0].contains(&q[4][3]));
            if q[4][3] > 0.0 {
                inside += 1;
                let d = in_head(&scene, q).1 - seat;
                let (h, r) = (d.dot(ax), d.reject_from(ax).length());
                assert!(r < 0.56 * dh && h > -lift - 0.05 * dh && h < 0.46 * dh, "h {h}, r {r}");
                // Not in the head of the valve, nor in its stem.
                let up = h + lift;
                assert!(!(0.0..0.05 * dh).contains(&up) || r > 0.499 * dh, "in the valve: {up}, {r}");
                assert!(r > 0.5 * v.stem_diameter as f32, "in the stem: {r}, h {h}, {:?}", q[4]);
            }
            if p[4][3] == 2.0 && q[4][3] == 0.0 {
                freed += 1;
                assert!(glam::Vec3::new(q[4][0], q[4][1], q[4][2]).length() < jet * 1.01);
                assert!(in_head(&scene, q).1.distance(seat) < 0.6 * dh + lift + 1.5e-5 * jet);
            }
        }
        before = now;
    }
    assert!(inside > 200 && freed > 50, "{inside} inside, {freed} came in");
    // The gas stays between piston and head.
    for q in before.iter().filter(|q| q[4][3] == 0.0) {
        let l = in_head(&scene, q).1;
        assert!(l.truncate().length() < 0.04 && l.z < scene.dims.roof_h && l.z > -0.05, "{l}");
    }
}

/// Fuel comes out of the nozzle while the injector is open and only then, stays in the chamber and its bowl, or reaches
/// the back of a closed valve in the port; every opening of the simulation counts, even between two images.
#[test]
fn droplets_follow_the_simulated_injection() {
    use sim_core::engine::sim::SprayPulse;
    use sim_core::engine::snapshot::{InjectorGeom, InjectorPlace};
    let Some(gpu) = device() else { return };
    for place in [InjectorPlace::Chamber([0.0, 0.0]), InjectorPlace::Port(0.06)] {
        let direct = matches!(place, InjectorPlace::Chamber(_));
        let mut g = crate::scene::tests::geometry(if direct { RoofGeom::Flat } else { RoofGeom::PentRoof(0.35, 0.35) }, 1, 0.0);
        (g.injector, g.diesel) = (Some(InjectorGeom { place, flow: (5e-3, 100e5), rho_liquid: 750.0, full_mass: 30e-6 }), direct);
        if direct {
            (g.bowl, g.plugs) = (Some((0.022, 0.012)), Vec::new());
        } else {
            (g.pipes[0].head_port, g.pipes[0].length) = (true, 0.09);
        }
        let scene = EngineScene::new(&g);
        let mut snap = crate::scene::tests::snapshot(&g, -3.0);
        (snap.time, snap.omega) = (1.0, 0.0);
        let c = &mut snap.cylinders[0];
        (c.piston_from_tdc, c.valve_lifts, c.density, c.t_unburned, c.burning, c.swirl) = (0.001, vec![0.0; 4], 20.0, 450.0, false, 300.0);
        let o = crate::particles::ParticleOptions { count: 20_000, turbulence: 0.0, life: 1e6, ..Default::default() };
        let mut frame = scene.frame(&snap, &SceneOptions { particles: o, ..SceneOptions::default() }, &Grey);
        let mut p = crate::particles::Particles::new(&gpu, crate::gpu::HDR_FORMAT, None, 1);
        p.set_paths(&gpu, &scene.flow_paths());
        let mut go = |time: f64, pulses: &[SprayPulse]| {
            frame.flow.time = time;
            frame.flow.sprays[0].0 = pulses.to_vec();
            let mut enc = gpu.device.create_command_encoder(&Default::default());
            p.advance(&gpu, &mut enc, &frame.flow, &frame.gas, &frame.particles);
            gpu.queue.submit([enc.finish()]);
            let all = p.read(&gpu);
            assert_eq!(all.len(), 24_000);
            all[20_000..].iter().filter(|q| q[2][3] > 0.0).copied().collect::<Vec<_>>()
        };
        assert!(go(1.0, &[]).is_empty() && go(1.0001, &[]).is_empty(), "no fuel, no droplet");
        let dp = if direct { 800e5 } else { 3e5 };
        // An opening that began and ended between two images.
        let old = SprayPulse { start: 0.9, end: 0.901, mass: 20e-6, dp };
        let pulse = SprayPulse { start: 1.000_15, end: 1.000_25, mass: 10e-6, dp };
        assert!(go(1.000_14, &[old]).is_empty(), "a past opening is over");
        let first = go(1.000_26, &[old, pulse]);
        assert!((1000..2500).contains(&first.len()), "{} droplets", first.len());
        let tip = scene.injector_site(0).unwrap();
        for q in &first {
            let w = glam::Vec3::new(q[1][0], q[1][1], q[1][2]);
            assert!(w.distance(tip.tip) < if direct { 0.025 } else { 0.012 }, "{} m from the nozzle", w.distance(tip.tip));
        }
        let paused = go(1.000_26, &[old, pulse]);
        assert_eq!(paused.len(), first.len());
        let mut last = Vec::new();
        for i in 1..40 {
            last = go(1.000_26 + 1e-4 * i as f64 * if direct { 0.05 } else { 3.0 }, &[old, pulse]);
        }
        assert!(!last.is_empty() && last.len() <= first.len(), "none is born once it is shut");
        let mut at_valve = 0;
        for q in &last {
            let w = glam::Vec3::new(q[1][0], q[1][1], q[1][2]);
            if direct {
                let (_, l) = in_head(&scene, q);
                let r = l.truncate().length();
                assert!(r < 0.04 && l.z < 1e-5, "{l}");
                assert!(l.z > -0.0021 - if r < 0.0221 { 0.012 } else { 0.0 }, "in the piston: {l}");
            } else {
                assert!(w.distance(tip.tip) < 0.1);
                at_valve += usize::from(q[0][0] == 1.0);
            }
        }
        assert!(direct || at_valve > 200, "{at_valve} on the valves");
    }
}

/// Without data colours a cold engine emits nothing and takes no colour from the palette.
#[test]
fn real_look_has_no_colour_of_its_own() {
    use crate::scene::{Look, flags};
    struct Loud;
    impl Palette for Loud {
        fn gas(&self, _: f64, _: f64, _: f64, _: f64) -> [f32; 3] {
            [1234.0; 3]
        }
        fn wall(&self, _: f64) -> [f32; 3] {
            [1234.0; 3]
        }
    }
    let g = crate::scene::tests::geometry(RoofGeom::PentRoof(0.35, 0.35), 2, 0.0);
    let scene = EngineScene::new(&g);
    let mut snap = crate::scene::tests::snapshot(&g, 200.0);
    for c in &mut snap.cylinders {
        (c.burning, c.t_unburned, c.t_burned) = (false, 300.0, 300.0);
    }
    snap.walls.iter_mut().for_each(|w| w.1 = 300.0);
    snap.pipes.iter_mut().flatten().for_each(|c| c.t = 300.0);
    snap.pipe_walls.iter_mut().flatten().for_each(|t| *t = 300.0);
    for section in [Section::Closed, Section::Transverse, Section::Free, Section::XRay] {
        let f = scene.frame(&snap, &SceneOptions { section, look: Look::Real, wall_colors: true, ..SceneOptions::default() }, &Loud);
        assert!(f.instances.iter().all(|i| i.material.emission == [0.0; 3] && i.material.base[0] <= 1.0), "{section:?}");
        assert!(f.cells.iter().all(|c| c.emission[0] == 0.0 && c.base[0] <= 1.0 && c.glow[0] == 0.0));
        assert_eq!(f.gas.c[2], 1.0, "the gas is drawn by its own light");
        assert_eq!(f.plane.is_some(), section.is_cut());
        assert!(f.instances.iter().any(|i| i.material.flags & flags::CUT != 0) == section.is_cut());
    }
}

/// The free plane goes where its angles and offset say, and removes the side asked for.
#[test]
fn section_plane_follows_its_settings() {
    use crate::scene::{CutSide, SectionCut};
    let g = crate::scene::tests::geometry(RoofGeom::Flat, 4, 0.0);
    let scene = EngineScene::new(&g);
    for (yaw, pitch, offset) in [(0.0f32, 0.0f32, 0.0f32), (30.0, 20.0, 0.05), (-120.0, -60.0, -0.08), (90.0, 89.0, 0.02)] {
        for side in [CutSide::Camera, CutSide::Normal, CutSide::Opposite] {
            let cut = SectionCut { offset, yaw_deg: yaw, pitch_deg: pitch, removed: side, ..Default::default() };
            let opt = SceneOptions { section: Section::Free, cut, camera: glam::Vec3::new(0.3, 2.0, 0.7), ..SceneOptions::default() };
            let (n, o) = scene.section_reference(Section::Free, &cut, 0);
            let p = scene.section_plane(&opt, 0);
            let d = |q: glam::Vec3| p.truncate().dot(q) + p.w;
            assert!((p.truncate().length() - 1.0).abs() < 1e-5 && d(o + n * offset).abs() < 1e-5);
            let removed = d(o + n * (offset + 0.1)) > 0.0;
            match side {
                CutSide::Camera => assert!(d(opt.camera) >= 0.0),
                CutSide::Normal => assert!(removed),
                CutSide::Opposite => assert!(!removed),
            }
        }
    }
}

/// The path tracer shows open ducts open: only walls have cut faces.
#[test]
fn cut_faces_follow_the_solid() {
    use crate::mesh::Mesh;
    use crate::scene::{Frame, Instance, Material, flags};
    let Some(gpu) = device() else { return };
    // A thick tube along z cut by the plane y = 0, seen along −y: wall, hole, wall.
    let meshes = vec![Mesh::annulus(0.6, 128)];
    let mut m = Material::dielectric([0.5; 3], 1.0);
    m.flags = flags::CUT;
    let frame = Frame { instances: vec![Instance { mesh: 0, transform: glam::Mat4::IDENTITY, material: m, clip: None, cells: None, bore: [0.0; 2] }], plane: Some(glam::Vec4::new(0.0, 1.0, 0.0, 0.0)), ..Default::default() };
    let cam = crate::camera::Camera { position: glam::Vec3::new(0.0, 6.0, 0.5), target: glam::Vec3::new(0.0, 0.0, 0.5), focal_mm: 60.0, f_number: 0.0, focus: 0.0 };
    // Light only from the camera side, from a strip that the bottom of the hole sees less of.
    let env = crate::env::EnvMap::preset(crate::env::EnvPreset::Overcast, 128);
    let set = crate::pathtrace::TraceSettings { max_bounces: 1, ..Default::default() };
    let mut pt = crate::pathtrace::PathTracer::new(&gpu);
    pt.set_meshes(&gpu, &meshes);
    pt.set_environment(&gpu, &env);
    pt.set_frames(&gpu, &[frame]);
    pt.render(&gpu, [101, 41], &cam, &set, 512);
    let r = pt.read_radiance(&gpu).unwrap();
    let at = |x: f32| crate::blackbody::luminance(r[20 * 101 + (50.5 + x / (6.0 * 0.2 * 101.0 / 41.0) * 50.5) as usize]);
    // The faces at x = ±0.8 are flat cuts of albedo (0.78, 0.79, 0.81)/hatch; the hole's bottom is
    // the plain wall, 0.6 behind.
    let (wall, hole) = (at(0.8), at(0.0));
    assert!((at(-0.8) / wall - 1.0).abs() < 0.25);
    assert!((hole / wall - 1.0).abs() > 0.1, "hole {hole} looks like the wall {wall}");
    assert!(at(1.3) > 0.0);
}

/// Writes a PNG of the raster view to `PISTONFORGE_SHOT` (manual inspection).
#[test]
#[ignore]
fn dump_raster_png() {
    let Some(gpu) = device() else { return };
    let path = std::env::var("PISTONFORGE_SHOT").unwrap_or_else(|_| "raster.png".into());
    let g = crate::scene::tests::geometry(RoofGeom::PentRoof(0.35, 0.35), 4, 0.0);
    let scene = EngineScene::new(&g);
    let mut r = RasterRenderer::new(&gpu);
    r.set_meshes(&gpu, &scene.meshes);
    let mut orbit = Orbit::default();
    let (lo, hi) = scene.bounds();
    orbit.frame(lo, hi);
    let cam = orbit.camera();
    let ev = std::env::var("PISTONFORGE_EV").ok().and_then(|s| s.parse().ok()).unwrap_or_else(|| crate::env::ev100_for_luminance(crate::env::EnvMap::preset(crate::env::EnvPreset::Studio, 256).mean_luminance()));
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
    let path = std::env::var("PISTONFORGE_SHOT").unwrap_or_else(|_| "spheres.png".into());
    let meshes = vec![crate::mesh::Mesh::sphere(48, 24)];
    let mut r = RasterRenderer::new(&gpu);
    r.set_meshes(&gpu, &meshes);
    let mats = [STEEL, CAST_ALUMINIUM, ALUMINIUM, BLACK, CERAMIC, CAST_IRON, EXHAUST_STEEL];
    let instances = mats.iter().enumerate().map(|(k, m)| Instance { mesh: 0, transform: glam::Mat4::from_translation(glam::Vec3::new(0.0, (k as f32 - 3.0) * 0.25, 0.0)) * glam::Mat4::from_scale(glam::Vec3::splat(0.1)), material: *m, clip: None, cells: None, bore: [0.0; 2] }).collect();
    let frame = Frame { instances, ..Default::default() };
    let cam = crate::camera::Camera { position: glam::Vec3::new(2.5, 0.0, 0.4), target: glam::Vec3::ZERO, focal_mm: 50.0, f_number: 0.0, focus: 0.0 };
    let env = crate::env::EnvMap::preset(crate::env::EnvPreset::Studio, 1024);
    println!("env mean {} cd/m², E_h {} lx", env.mean_luminance(), env.horizontal_illuminance());
    let settings = RenderSettings { ev100: crate::env::ev100_for_illuminance(env.incident_illuminance()), ..RenderSettings::default() };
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
    let Some(gpu) = device() else { return };
    let meshes = vec![crate::mesh::Mesh::sphere(96, 48)];
    furnace(&gpu, crate::pathtrace::PathTracer::with_backend(&gpu, false), &meshes);
    if gpu.ray_query {
        furnace(&gpu, crate::pathtrace::PathTracer::new(&gpu), &meshes);
    }
}

fn furnace(gpu: &Gpu, mut pt: crate::pathtrace::PathTracer, meshes: &[crate::mesh::Mesh]) {
    use crate::scene::{Frame, Instance, Material};
    println!("hardware traversal: {}", pt.hardware());
    pt.set_meshes(gpu, meshes);
    let level = 1000.0;
    pt.set_environment(gpu, &crate::env::EnvMap { width: 64, height: 32, texels: vec![[level; 3]; 64 * 32] });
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
        let frame = Frame { instances: vec![Instance { mesh: 0, transform: glam::Mat4::IDENTITY, material: m, clip: None, cells: None, bore: [0.0; 2] }], ..Default::default() };
        pt.set_frames(gpu, &[frame]);
        pt.render(gpu, [48, 48], &cam, &settings, 256);
        let rad = pt.read_radiance(gpu).unwrap();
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
    let g = crate::scene::tests::geometry(RoofGeom::PentRoof(0.35, 0.35), 2, 0.0);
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
        let settings = crate::pathtrace::TraceSettings { render: RenderSettings { ev100: crate::env::ev100_for_illuminance(env.incident_illuminance()), ..Default::default() }, max_bounces: 4 };
        let out = pt.render(&gpu, [160, 100], &cam, &settings, 4);
        let px = out.read(&gpu).unwrap();
        let corner = &px[0..4];
        let differ = px.chunks(4).filter(|p| p.iter().zip(corner).any(|(a, b)| a.abs_diff(*b) > 8)).count();
        assert!(differ > 160 * 100 / 20, "{section:?}: {differ}");
        if let Ok(path) = std::env::var("PISTONFORGE_PT_SHOT") {
            image::save_buffer(format!("{path}_{section:?}.png"), &px, 160, 100, image::ExtendedColorType::Rgba8).unwrap();
        }
    }
}

/// Path-traced still of a 4-cylinder engine (manual inspection): `PISTONFORGE_SHOT` (path),
/// `PISTONFORGE_ENV` (studio, dark, sky), `PISTONFORGE_SPP`.
#[test]
#[ignore]
fn dump_pathtrace_png() {
    let Some(gpu) = device() else { return };
    let path = std::env::var("PISTONFORGE_SHOT").unwrap_or_else(|_| "pathtrace.png".into());
    let preset = match std::env::var("PISTONFORGE_ENV").as_deref() {
        Ok("dark") => crate::env::EnvPreset::DarkCell,
        Ok("sky") => crate::env::EnvPreset::Overcast,
        _ => crate::env::EnvPreset::Studio,
    };
    let spp: u32 = std::env::var("PISTONFORGE_SPP").ok().and_then(|s| s.parse().ok()).unwrap_or(128);
    let g = crate::scene::tests::geometry(RoofGeom::PentRoof(0.35, 0.35), 4, 0.0);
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
    let settings = crate::pathtrace::TraceSettings { render: RenderSettings { ev100: crate::env::ev100_for_illuminance(env.incident_illuminance()), ..Default::default() }, max_bounces: 6 };
    let t0 = std::time::Instant::now();
    let out = pt.render(&gpu, [960, 600], &cam, &settings, spp);
    let px = out.read(&gpu).unwrap();
    println!("{spp} spp in {:?}", t0.elapsed());
    image::save_buffer(&path, &px, 960, 600, image::ExtendedColorType::Rgba8).unwrap();
}

/// Real-time path tracing with the reconstruction of the system (DLSS, MetalFX): motion vectors reproject the
/// surfaces, and a still image converges to the reference.
#[test]
fn realtime_follows_the_scene_and_converges() {
    use crate::pathtrace::{MeshData, PathTracer, TraceSettings};
    use crate::realtime::{Realtime, RealtimeSettings};
    let Some(gpu) = device() else { return };
    let mut rt = match Realtime::new(&gpu) {
        Ok(r) => r,
        Err(e) => {
            eprintln!("{e}, test skipped");
            return;
        }
    };
    let g = crate::scene::tests::geometry(RoofGeom::PentRoof(0.35, 0.35), 2, 0.0);
    let scene = EngineScene::new(&g);
    let env = crate::env::EnvMap::preset(crate::env::EnvPreset::Studio, 256);
    let render = RenderSettings { ev100: crate::env::ev100_for_illuminance(env.incident_illuminance()), ..Default::default() };
    let set = RealtimeSettings { trace: TraceSettings { render, max_bounces: 3 }, quality: crate::reconstruct::ReconstructionQuality::Quality, samples: 1 };
    rt.set_environment(&gpu, &env);
    rt.set_scene(&gpu, &MeshData::new(&scene.meshes, false), &scene.flow_paths());
    let mut orbit = Orbit::default();
    let (lo, hi) = scene.core_bounds();
    orbit.frame(lo, hi);
    let opt = |cam: &crate::camera::Camera| { let mut o = SceneOptions { section: Section::Longitudinal, look: crate::scene::Look::Real, camera: cam.position, ..SceneOptions::default() }; o.particles.on = false; o };
    let size = [480, 300];
    let snap = |a: f64| crate::scene::tests::snapshot(&g, a);

    // The camera turns around a still engine: every vector is where the projection of the surface
    // point goes, computed here with the camera matrices.
    let cam0 = orbit.camera();
    let still = scene.frame(&snap(30.0), &opt(&cam0), &Grey);
    rt.render(&gpu, size, &cam0, &still, &set).unwrap();
    orbit.rotate(14.0, 7.0);
    let cam1 = orbit.camera();
    rt.render(&gpu, size, &cam1, &still, &set).unwrap();
    let (motion, depth) = rt.read_guides(&gpu);
    let [w, h] = rt.traced_size();
    let aspect = w as f32 / h as f32;
    let (vp0, vp1) = (cam0.projection(aspect) * cam0.view(), cam1.projection(aspect) * cam1.view());
    let pixel = |vp: glam::Mat4, p: glam::Vec3| { let c = vp * p.extend(1.0); glam::Vec2::new((c.x / c.w * 0.5 + 0.5) * w as f32, (0.5 - c.y / c.w * 0.5) * h as f32) };
    let (mut all, mut good, mut moved) = (0, 0, 0.0f32);
    for y in 0..h {
        for x in 0..w {
            let i = (y * w + x) as usize;
            if depth[i] > 900.0 {
                continue;
            }
            // Point of the pixel centre at the traced depth; the jitter moves it by half a pixel at
            // most, which hardly changes the vector.
            let n = glam::Vec2::new((x as f32 + 0.5) / w as f32 * 2.0 - 1.0, 1.0 - (y as f32 + 0.5) / h as f32 * 2.0);
            let (r, u, f) = crate::realtime::camera_axes(&cam1);
            let th = (0.5 * cam1.vfov()).tan();
            let p = cam1.position + (f + r * n.x * th * aspect + u * n.y * th) * depth[i];
            let expect = pixel(vp0, p) - pixel(vp1, p);
            let got = glam::Vec2::from(motion[i]);
            all += 1;
            moved += expect.length();
            good += i32::from(got.distance(expect) < 0.12);
        }
    }
    println!("camera motion: {good}/{all}, mean {:.1} px", moved / all as f32);
    assert!(moved / all as f32 > 2.0 && good as f32 > 0.985 * all as f32, "{good}/{all}");

    // The crankshaft turns in front of a still camera: housings keep still, moving parts move.
    let turned = scene.frame(&snap(36.0), &opt(&cam1), &Grey);
    rt.render(&gpu, size, &cam1, &turned, &set).unwrap();
    let (motion, _) = rt.read_guides(&gpu);
    let still_px = motion.iter().filter(|m| m[0].hypot(m[1]) < 1e-2).count();
    let moving_px = motion.iter().filter(|m| m[0].hypot(m[1]) > 0.5).count();
    println!("engine motion: {still_px} still, {moving_px} moving");
    assert!(still_px > motion.len() / 2 && moving_px > 300);

    // A still scene against the accumulated reference.
    let frame = scene.frame(&snap(36.0), &opt(&cam1), &Grey);
    for _ in 0..80 {
        rt.render(&gpu, size, &cam1, &frame, &set).unwrap();
    }
    let a = rt.output().unwrap().read(&gpu).unwrap();
    let mut pt = PathTracer::new(&gpu);
    pt.set_environment(&gpu, &env);
    pt.set_meshes(&gpu, &scene.meshes);
    pt.set_frames(&gpu, &[frame]);
    let b = pt.render(&gpu, size, &cam1, &set.trace, 512).read(&gpu).unwrap();
    // 4 × 4 blocks: tones, not the sharpness of single pixels.
    let block = |v: &[u8], x: usize, y: usize| (0..16).map(|k| { let i = ((y * 4 + k / 4) * 480 + x * 4 + k % 4) * 4; (v[i] as f32 + v[i + 1] as f32 + v[i + 2] as f32) / 3.0 }).sum::<f32>() / 16.0;
    let mut sq = 0.0;
    for y in 0..75 {
        for x in 0..120 {
            sq += (block(&a, x, y) - block(&b, x, y)).powi(2) / 9000.0;
        }
    }
    println!("still image: rms error {:.2} of 255", sq.sqrt());
    assert!(sq.sqrt() < 9.0, "{}", sq.sqrt());
}

/// Every quality at several sizes of the view, one after the other as when the user changes them.
#[test]
fn realtime_follows_the_size_and_the_quality() {
    use crate::pathtrace::{MeshData, TraceSettings};
    use crate::realtime::{Realtime, RealtimeSettings};
    use crate::reconstruct::ReconstructionQuality;
    let Some(gpu) = device() else { return };
    let (mut rt, able) = match (Realtime::new(&gpu), gpu.reconstruction) {
        (Ok(r), Ok(a)) => (r, a),
        (r, _) => {
            eprintln!("{}, test skipped", r.err().unwrap_or_default());
            return;
        }
    };
    let g = crate::scene::tests::geometry(RoofGeom::PentRoof(0.35, 0.35), 1, 0.0);
    let scene = EngineScene::new(&g);
    rt.set_environment(&gpu, &crate::env::EnvMap::preset(crate::env::EnvPreset::Studio, 256));
    rt.set_scene(&gpu, &MeshData::new(&scene.meshes, false), &scene.flow_paths());
    let mut orbit = Orbit::default();
    let (lo, hi) = scene.core_bounds();
    orbit.frame(lo, hi);
    let cam = orbit.camera();
    let frame = scene.frame(&crate::scene::tests::snapshot(&g, 30.0), &SceneOptions { camera: cam.position, ..SceneOptions::default() }, &Grey);
    for size in [[640u32, 400], [333, 517], [1281, 799]] {
        for quality in ReconstructionQuality::ALL {
            for _ in 0..3 {
                rt.render(&gpu, size, &cam, &frame, &RealtimeSettings { trace: TraceSettings { max_bounces: 2, ..Default::default() }, quality, samples: 1 }).unwrap();
            }
            let traced = rt.traced_size();
            let ratio = size[0] as f32 / traced[0] as f32;
            assert!((ratio / quality.within(able).scale() - 1.0).abs() < 0.05, "{size:?} {quality:?}: {traced:?}");
            let px = rt.output().unwrap().read(&gpu).unwrap();
            assert!(px.chunks(4).any(|p| p[..3] != px[..3]), "{size:?} {quality:?}: empty image");
        }
    }
}

/// While the camera and the crankshaft turn, the reconstructed image stays that of the instant: no
/// trail, no lag, against the accumulated reference of the last pose.
#[test]
fn realtime_keeps_up_with_the_motion() {
    use crate::pathtrace::{MeshData, PathTracer, TraceSettings};
    use crate::realtime::{Realtime, RealtimeSettings};
    let Some(gpu) = device() else { return };
    let mut rt = match Realtime::new(&gpu) {
        Ok(r) => r,
        Err(e) => {
            eprintln!("{e}, test skipped");
            return;
        }
    };
    let g = crate::scene::tests::geometry(RoofGeom::PentRoof(0.35, 0.35), 2, 0.0);
    let scene = EngineScene::new(&g);
    let env = crate::env::EnvMap::preset(crate::env::EnvPreset::Studio, 256);
    let render = RenderSettings { ev100: crate::env::ev100_for_illuminance(env.incident_illuminance()), ..Default::default() };
    let set = RealtimeSettings { trace: TraceSettings { render, max_bounces: 3 }, quality: crate::reconstruct::ReconstructionQuality::Quality, samples: 1 };
    rt.set_environment(&gpu, &env);
    rt.set_scene(&gpu, &MeshData::new(&scene.meshes, false), &scene.flow_paths());
    let mut orbit = Orbit::default();
    let (lo, hi) = scene.core_bounds();
    orbit.frame(lo, hi);
    let (w, h) = (960usize, 600usize);
    let size = [w as u32, h as u32];
    let mut last = None;
    for k in 0..40 {
        orbit.rotate(3.0, 0.5);
        let cam = orbit.camera();
        let mut o = SceneOptions { section: Section::Longitudinal, look: crate::scene::Look::Real, camera: cam.position, ..SceneOptions::default() };
        o.particles.on = false;
        let frame = scene.frame(&crate::scene::tests::snapshot(&g, 30.0 + 2.0 * k as f64), &o, &Grey);
        rt.render(&gpu, size, &cam, &frame, &set).unwrap();
        last = Some((cam, frame));
    }
    let (cam, frame) = last.unwrap();
    let a = rt.output().unwrap().read(&gpu).unwrap();
    let mut pt = PathTracer::new(&gpu);
    pt.set_environment(&gpu, &env);
    pt.set_meshes(&gpu, &scene.meshes);
    pt.set_frames(&gpu, &[frame]);
    let b = pt.render(&gpu, size, &cam, &set.trace, 256).read(&gpu).unwrap();
    let error = |n: usize| {
        let mean = |v: &[u8], x: usize, y: usize| (0..n * n).map(|k| { let i = ((y * n + k / n) * w + x * n + k % n) * 4; (v[i] as f32 + v[i + 1] as f32 + v[i + 2] as f32) / 3.0 }).sum::<f32>() / (n * n) as f32;
        let (bw, bh) = (w / n, h / n);
        ((0..bw * bh).map(|k| (mean(&a, k % bw, k / bw) - mean(&b, k % bw, k / bw)).powi(2)).sum::<f32>() / (bw * bh) as f32).sqrt()
    };
    println!("moving image: rms error {:.2} of 255 over blocks, {:.2} over pixels", error(4), error(1));
    if let Ok(path) = std::env::var("PISTONFORGE_RT_SHOT") {
        for (name, v) in [("live", &a), ("reference", &b)] {
            image::save_buffer(format!("{path}_{name}.png"), v, size[0], size[1], image::ExtendedColorType::Rgba8).unwrap();
        }
    }
    assert!(error(4) < 9.0, "{}", error(4));
}

/// In the data colours the particles take the colour of the gas that carries them.
#[test]
fn particles_take_the_data_colours() {
    use crate::particles::{ParticleOptions, Particles};
    use crate::scene::Look;
    let Some(gpu) = device() else { return };
    struct Green;
    impl Palette for Green {
        fn gas(&self, _: f64, _: f64, _: f64, _: f64) -> [f32; 3] {
            [0.0, 1.0, 0.0]
        }
        fn wall(&self, _: f64) -> [f32; 3] {
            [0.0; 3]
        }
    }
    let g = crate::scene::tests::geometry(RoofGeom::PentRoof(0.35, 0.35), 2, 0.0);
    let scene = EngineScene::new(&g);
    let mut p = Particles::new(&gpu, crate::gpu::HDR_FORMAT, None, 1);
    p.set_paths(&gpu, &scene.flow_paths());
    let o = ParticleOptions { count: 4096, ..Default::default() };
    let snap = crate::scene::tests::snapshot(&g, 30.0);
    let frame = scene.frame(&snap, &SceneOptions { look: Look::Data, particles: o, reference_luminance: 100.0, ..SceneOptions::default() }, &Green);
    assert!(frame.particles.on);
    let mut enc = gpu.device.create_command_encoder(&Default::default());
    p.advance(&gpu, &mut enc, &frame.flow, &frame.gas, &frame.particles);
    gpu.queue.submit([enc.finish()]);
    let all = p.read(&gpu);
    assert!(all.iter().any(|q| q[0][3] > -0.5) && all.iter().any(|q| q[0][3] < -0.5), "ducts and cylinders");
    for q in &all {
        let c = q[3];
        assert!(c[0] == 0.0 && c[2] == 0.0 && (c[1] - 100.0).abs() < 0.1, "{c:?}");
    }
}

/// The carburettor of a single cylinder stands in the plane of the bore, with the pipe ends still joined, and its
/// particles become beads of the traced image, none of them ahead of a section that removes them.
#[test]
fn a_single_has_its_carburettor_in_line_and_traced_beads() {
    use crate::beads::{Beads, by_the_section};
    let Some(gpu) = device() else { return };
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../../presets/single_cylinder_4t_si_carb.toml");
    let mut engine = sim_core::engine::Engine::new(sim_core::engine::EngineConfig::load(path).unwrap(), 300.0).unwrap();
    let g = engine.geometry();
    let scene = EngineScene::new(&g);
    let k = g.carburettors[0];
    let (a, b) = (scene.layout.pipes[k.inlet.0].as_ref().unwrap(), scene.layout.pipes[k.outlet.0].as_ref().unwrap());
    assert!(a.path.last().unwrap().distance(b.path[0]) < 1e-4);
    // In line with its port, itself a few millimetres off the axis of the bore.
    let x = b.path[0].x;
    assert!((x - g.cylinders[0].axial as f32).abs() < 0.005 && a.path.iter().chain(&b.path).all(|p| (p.x - x).abs() < 1e-4), "{:?}", a.path);
    let mut o = SceneOptions { section: Section::Transverse, look: crate::scene::Look::Real, ..SceneOptions::default() };
    (o.particles.count, o.particles.cut) = (5000, true);
    let mut beads = Beads::new(&gpu, &scene.flow_paths());
    for _ in 0..12 {
        let t = engine.time() + 2e-4;
        while engine.time() < t {
            engine.step().unwrap();
        }
        let mut f = scene.frame(&engine.snapshot(), &o, &Grey);
        beads.advance(&gpu, &f);
        beads.read(&gpu, &f);
        let n = f.instances.len();
        beads.add_to(&mut f, scene.bead(), None, by_the_section(true));
        assert!(f.instances.len() > n + 500, "{}", f.instances.len() - n);
        let q = f.plane.unwrap();
        for i in &f.instances[n..] {
            let c = i.transform.w_axis.truncate();
            assert!(c.is_finite() && q.truncate().dot(c) + q.w < 0.0027 && i.material.emission.iter().all(|e| e.is_finite()), "{c}");
        }
    }
}

/// Radiance of a horizontal matt floor at the points `at` under one light, in the path tracer (software,
/// hardware) and the raster view; `ball`: a sphere of 5 cm hides the light from the origin.
fn lit_floor(gpu: &Gpu, light: crate::lights::Light, ball: bool, at: &[f32]) -> Vec<Vec<f32>> {
    use crate::env::{EnvMap, EnvPreset};
    use crate::scene::{Frame, Instance, Material};
    let stage = crate::lights::Stage { centre: glam::Vec3::ZERO, radius: 1.0 };
    let lights = crate::lights::Lights::new(&[light], stage, 1.0);
    let set = RenderSettings { ev100: 6.0, background: crate::Background::Black, lights, ..Default::default() };
    let meshes = vec![crate::mesh::Mesh::sphere(96, 48)];
    let mut white = Material::dielectric([1.0; 3], 1.0);
    white.base = [0.5; 3];
    let inst = |t| Instance { mesh: 0, transform: t, material: white, clip: None, cells: None, bore: [0.0; 2] };
    // The floor: a sphere flattened into a wide disc whose top is at z = 0.
    let mut instances = vec![inst(glam::Mat4::from_translation(glam::Vec3::new(0.0, 0.0, -1e-3)) * glam::Mat4::from_scale(glam::Vec3::new(20.0, 20.0, 1e-3)))];
    if ball {
        instances.push(inst(glam::Mat4::from_translation(glam::Vec3::new(0.0, 0.0, 0.4)) * glam::Mat4::from_scale(glam::Vec3::splat(0.05))));
    }
    let frame = Frame { instances, ..Default::default() };
    let dark = EnvMap::preset(EnvPreset::Dark, 64);
    let mut out = Vec::new();
    // From the side, under the ball.
    let cam = |x: f32| crate::camera::Camera { position: glam::Vec3::new(x, -0.5, 0.25), target: glam::Vec3::new(x, 0.0, 0.0), focal_mm: 600.0, f_number: 0.0, focus: 0.0 };
    let mean = |px: Vec<[f32; 3]>| px.iter().map(|c| crate::blackbody::luminance(*c)).sum::<f32>() / px.len() as f32;
    for hw in [false, true] {
        if hw && !gpu.ray_query {
            continue;
        }
        let mut pt = crate::pathtrace::PathTracer::with_backend(gpu, hw);
        pt.set_meshes(gpu, &meshes);
        pt.set_environment(gpu, &dark);
        pt.set_frames(gpu, std::slice::from_ref(&frame));
        // One bounce: no light from the floor to the ball and back.
        let s = crate::pathtrace::TraceSettings { render: set, max_bounces: 1 };
        out.push(at.iter().map(|&x| {
            pt.reset();
            pt.render(gpu, [32, 32], &cam(x), &s, 256);
            mean(pt.read_radiance(gpu).unwrap())
        }).collect());
    }
    let mut r = RasterRenderer::new(gpu);
    r.set_meshes(gpu, &meshes);
    r.set_environment(crate::gpu::EnvTexture::new(gpu, &dark));
    out.push(at.iter().map(|&x| r.render(gpu, [32, 32], &cam(x), &frame, &set).read(gpu).unwrap()[(16 * 32 + 16) * 4] as f32).collect());
    out
}

/// The light a floor receives from a face straight above it: E = Φ/(π A) ∫ dA cos²/d², and the matt surface
/// sends back ρE/π.
#[test]
fn area_lights_give_the_light_of_their_flux() {
    use crate::lights::{Light, Shape};
    let Some(gpu) = device() else { return };
    let mut seen = Vec::new();
    for (shape, size) in [(Shape::Square, 0.1f32), (Shape::Round, 0.1), (Shape::Square, 1.0), (Shape::Round, 1.0)] {
        let l = Light { shape, size: [size; 2], position: glam::Vec3::Z, pitch_deg: -90.0, power: 1000.0, softness: 0.0, tint: crate::lights::Tint::Colour([1.0; 3]), ..Light::default() };
        // By quadrature over the face, at a distance of 1.
        let n = 200;
        let (mut s, mut inside) = (0.0, 0.0);
        for i in 0..n * n {
            let (x, y) = (((i % n) as f32 + 0.5) / n as f32 - 0.5, ((i / n) as f32 + 0.5) / n as f32 - 0.5);
            if shape == Shape::Square || x.hypot(y) < 0.5 {
                inside += 1.0;
                s += 1.0 / (1.0 + (x * x + y * y) * size * size).powi(2);
            }
        }
        let e = l.power / std::f32::consts::PI * s / inside;
        let expect = 0.5 * e / std::f32::consts::PI;
        let got = lit_floor(&gpu, l, false, &[0.0]);
        println!("{shape:?} {size}: expected {expect}, {got:?}");
        for g in &got[..got.len() - 1] {
            // The clear coat adds a little and takes a little from the matt layer.
            assert!((g[0] / expect - 1.0).abs() < 0.08, "{shape:?} {size}: {} vs {expect}", g[0]);
        }
        seen.push(got.last().unwrap()[0]);
    }
    // The fast view: as bright as the traced one to the eye, whatever the shape.
    assert!((seen[0] - seen[1]).abs() < 4.0 && (seen[2] - seen[3]).abs() < 6.0, "{seen:?}");
}

/// The larger the light, the softer the shadow; the same in software and on the RT cores.
#[test]
fn shadows_soften_with_the_size_of_the_light() {
    use crate::lights::{Light, Shape};
    let Some(gpu) = device() else { return };
    let at = [0.0, 0.1, 0.5];
    for shape in [Shape::Square, Shape::Round] {
        let mut depth = Vec::new();
        for size in [0.02, 0.6] {
            let l = Light { shape, size: [size; 2], position: glam::Vec3::Z, pitch_deg: -90.0, power: 1000.0, softness: 0.0, ..Light::default() };
            let got = lit_floor(&gpu, l, true, &at);
            println!("{shape:?} {size}: {got:?}");
            let traced = &got[..got.len() - 1];
            for t in traced {
                assert!((t[1] / traced[0][1] - 1.0).abs() < 0.08);
            }
            depth.push([traced[0][0] / traced[0][2], traced[0][1] / traced[0][2]]);
        }
        // Small light: black below the ball, full light 10 cm away. Large light: neither.
        assert!(depth[0][0] < 0.02 && depth[0][1] > 1.0, "{depth:?}");
        assert!(depth[1][0] > 0.3 && depth[1][1] < depth[0][1], "{depth:?}");
    }
}

/// Two-stroke: the particles go by the crankcase and the transfers, in the simulated amounts, only through open ports; the
/// tuned pipe sends some back into the cylinder; the fresh charge is told from the burned gas.
#[test]
fn particles_go_through_the_crankcase_of_a_two_stroke() {
    use sim_core::twostroke::PortKind;
    let Some(gpu) = device() else { return };
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../../presets/single_cylinder_2t_125_gp.toml");
    let mut e = sim_core::engine::Engine::new(sim_core::engine::EngineConfig::load(path).unwrap(), 11_500.0 / 60.0 * std::f64::consts::TAU).unwrap();
    let g = e.geometry();
    let scene = EngineScene::new(&g);
    let transfers = g.two_stroke.as_ref().unwrap().ports.iter().filter(|p| p.kind == PortKind::Transfer).map(|p| p.count).sum::<usize>() as f32;
    let exhaust = g.two_stroke.as_ref().unwrap().ports.iter().find(|p| p.kind == PortKind::Exhaust).unwrap().open_at;
    let up = g.two_stroke.as_ref().unwrap().ports.iter().find(|p| p.kind == PortKind::Transfer).unwrap().open_at;
    let o = crate::particles::ParticleOptions { count: 40_000, inside: 1.0, ..Default::default() };
    let mut p = crate::particles::Particles::new(&gpu, crate::gpu::HDR_FORMAT, None, 1);
    p.set_paths(&gpu, &scene.flow_paths());
    let mut before: Vec<[[f32; 4]; 6]> = Vec::new();
    let mut last = (0.0, [0.0; 3], 1.0);
    let (mut rose, mut back, mut images) = (0, 0, 0);
    // Beads that the blowdown took out of the cylinder before the transfers open, and as many as the share of its mass that leaves in
    // the calculation.
    let mut blown = [0.0f64; 2];
    let (mut amounts, mut freshness) = ([0.0f64; 2], [0.0f64; 2]);
    // Eight turns for the engine to fire and the pipe to resonate, one for the particles to settle, two that are looked at.
    for k in 0..=(3 * 180) {
        while e.theta().to_degrees() < 8.0 * 360.0 + 2.0 * k as f64 {
            e.step().unwrap();
        }
        let snap = e.snapshot();
        let c = &snap.cylinders[0];
        let cc = c.crankcase.unwrap();
        let frame = scene.frame(&snap, &SceneOptions { particles: o, ..SceneOptions::default() }, &Grey);
        let mut enc = gpu.device.create_command_encoder(&Default::default());
        p.advance(&gpu, &mut enc, &frame.flow, &frame.gas, &frame.particles);
        gpu.queue.submit([enc.finish()]);
        let now: Vec<_> = p.read(&gpu)[..40_000].to_vec();
        let x = c.piston_from_tdc;
        let shut = |open_at: f64| x < open_at && last.0 < open_at;
        let crown = -(x as f32) - g.deck_clearance as f32;
        if k > 180 {
            images += 1;
            let mut count = [0usize; 3];
            for (q, was) in now.iter().zip(&before) {
                let (_, l) = in_head(&scene, q);
                let (state, old) = (q[4][3], was[4][3]);
                if shut(up) && cc.passed[2] > last.1[2] && old == 0.0 && state != 0.0 {
                    blown[0] += 1.0;
                }
                if state == 0.0 {
                    count[0] += 1;
                    count[2] += usize::from(q[5][3] > 1.5);
                    assert!(l.truncate().length() < 0.5 * scene.dims.b && l.z > crown - 1e-4 && l.z < 1e-4, "{l} with the crown at {crown}");
                } else if state == 2.0 || state >= 11.0 && state < 10.5 + transfers {
                    count[1] += 1;
                    if state == 2.0 {
                        assert!(l.z < crown && l.z > -scene.dims.deck - scene.dims.rc, "{l} under the crown at {crown}");
                    }
                }
                // Up through a transfer, or in from the exhaust.
                if state == 0.0 && old >= 11.0 && old < 10.5 + transfers && was[4][0] <= 1.0 {
                    assert!(!shut(up), "through shut transfers");
                    rose += 1;
                }
                if state == 0.0 && old == 11.0 + transfers && was[4][0] >= 0.0 {
                    assert!(!shut(exhaust), "through a shut exhaust");
                    assert!(cc.passed[2] < last.1[2], "against the flow");
                    back += 1;
                }
            }
            let share = count[0] as f64 / (count[0] + count[1]) as f64;
            let (under, over) = (cc.density * cc.volume, c.density * c.volume);
            if shut(up) {
                blown[1] += (cc.passed[2] - last.1[2]).max(0.0) / last.2 * before.iter().filter(|q| q[4][3] == 0.0).count() as f64;
            }
            amounts[0] += share;
            amounts[1] += over / (under + over);
            if !c.burning {
                freshness[0] += count[2] as f64 / count[0] as f64 - (1.0 - c.y_burned);
                freshness[1] += 1.0;
            }
        }
        last = (x, cc.passed, c.density * c.volume);
        before = now;
    }
    let [seen, simulated] = amounts.map(|a| a / images as f64);
    println!("{rose} through the transfers, {back} back from the pipe, {blown:?} in the blowdown, {seen:.3} of the gas over the piston ({simulated:.3} simulated), fresh share {:+.3}", freshness[0] / freshness[1]);
    assert!(rose > 2000 && back > 50, "{rose} rose, {back} came back");
    assert!(blown[1] > 1000.0 && (blown[0] / blown[1] - 1.0).abs() < 0.25, "blown out, simulated: {blown:?}");
    assert!((seen / simulated - 1.0).abs() < 0.2, "{seen} over the piston, {simulated} simulated");
    assert!((freshness[0] / freshness[1]).abs() < 0.12, "{}", freshness[0] / freshness[1]);
}
