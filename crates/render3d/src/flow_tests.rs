//! How the particles move and are drawn from one image to the next, on an engine that runs: nothing blinks in a paused
//! picture, nothing trembles in slow motion, nothing goes through a closed valve.

use crate::gpu_tests::{Grey, TestGpu, device};
use crate::particles::{ParticleOptions, Particles};
use crate::scene::{EngineScene, Frame, Look, SceneOptions, Section};
use glam::Vec3;
use sim_core::engine::{Engine, EngineConfig};

type Particle = Vec<[f32; 4]>;

/// The single-cylinder engine with ducts at 3000 rpm, and its particles.
struct Run {
    gpu: TestGpu,
    engine: Engine,
    scene: EngineScene,
    particles: Particles,
    options: ParticleOptions,
}

impl Run {
    /// At `deg` after the firing top dead centre of the third cycle.
    fn new(deg: f64, options: ParticleOptions) -> Option<Run> {
        let gpu = device()?;
        let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../../presets/single_cylinder_4t_si_ducts.toml");
        let mut engine = Engine::new(EngineConfig::load(path).unwrap(), 314.0).unwrap();
        while engine.theta().to_degrees() < 1440.0 + deg {
            engine.step().unwrap();
        }
        let scene = EngineScene::new(&engine.geometry());
        let mut particles = Particles::new(&gpu, crate::gpu::HDR_FORMAT, None, 1);
        particles.set_paths(&gpu, &scene.flow_paths());
        Some(Run { gpu, engine, scene, particles, options })
    }

    fn run(&mut self, dt: f64) {
        let end = self.engine.time() + dt;
        while self.engine.time() < end {
            self.engine.step().unwrap();
        }
    }

    fn frame(&self, camera: Vec3) -> Frame {
        self.scene.frame(&self.engine.snapshot(), &SceneOptions { section: Section::Transverse, look: Look::Real, camera, particles: self.options, ..SceneOptions::default() }, &Grey)
    }

    /// The particles at the present instant.
    fn image(&mut self) -> Vec<Particle> {
        let f = self.frame(Vec3::X);
        let mut enc = self.gpu.device.create_command_encoder(&Default::default());
        self.particles.advance(&self.gpu, &mut enc, &f.flow, &f.gas, &f.particles);
        self.gpu.queue.submit([enc.finish()]);
        self.particles.read(&self.gpu).iter().map(|p| p.to_vec()).collect()
    }
}

fn place(p: &Particle) -> Vec3 {
    Vec3::new(p[1][0], p[1][1], p[1][2])
}

/// A paused picture stays the same: neither the particles nor what is drawn of them change.
#[test]
fn a_paused_flow_is_a_still_picture() {
    use crate::camera::Orbit;
    use crate::pathtrace::{MeshData, TraceSettings};
    use crate::realtime::{Realtime, RealtimeSettings};
    let Some(mut r) = Run::new(400.0, ParticleOptions { count: 60_000, ..Default::default() }) else { return };
    for _ in 0..30 {
        r.run(1e-4);
        r.image();
    }
    // The colours settle in a few images.
    for _ in 0..30 {
        r.image();
    }
    let a = r.image();
    for _ in 0..100 {
        r.image();
    }
    let b = r.image();
    let moved = a.iter().zip(&b).filter(|(p, q)| place(p).distance(place(q)) > 1e-6).count();
    let aged = a.iter().zip(&b).filter(|(p, q)| p[2][3] != q[2][3]).count();
    let seen = a.iter().zip(&b).filter(|(p, q)| (p[3][3] - q[3][3]).abs() > 0.02).count();
    println!("paused: {moved} moved, {aged} aged, {seen} changed opacity, of {}", a.len());
    assert_eq!((moved, aged, seen), (0, 0, 0));

    let env = crate::env::EnvMap::preset(crate::env::EnvPreset::Studio, 256);
    let render = crate::RenderSettings { ev100: crate::env::ev100_for_illuminance(env.incident_illuminance()), ..Default::default() };
    let mut orbit = Orbit::default();
    let (lo, hi) = r.scene.core_bounds();
    orbit.frame(lo, hi);
    let cam = orbit.camera();
    let size = [960, 600];
    let mut change = [[0.0f64; 2]; 2];
    for (k, on) in [false, true].into_iter().enumerate() {
        r.options.on = on;
        let mut rt = Realtime::new(&r.gpu).ok();
        if let Some(rt) = &mut rt {
            rt.set_environment(&r.gpu, &env);
            rt.set_scene(&r.gpu, &MeshData::new(&r.scene.meshes, false), &r.scene.flow_paths());
        }
        let mut raster = crate::RasterRenderer::new(&r.gpu);
        raster.set_scene(&r.gpu, &r.scene);
        raster.set_flow_paths(&r.gpu, &r.scene.flow_paths());
        let frame = r.frame(cam.position);
        let set = RealtimeSettings { trace: TraceSettings { render, max_bounces: 2 }, quality: Default::default(), samples: 1 };
        let mut last: [Vec<u8>; 2] = Default::default();
        for i in 0..70 {
            let mut now = [raster.render(&r.gpu, size, &cam, &frame, &render).read(&r.gpu).unwrap(), Vec::new()];
            if let Some(rt) = &mut rt {
                now[1] = rt.render(&r.gpu, size, &cam, &frame, &set).unwrap().read(&r.gpu).unwrap();
            }
            if i >= 60 {
                for (c, (a, b)) in change[k].iter_mut().zip(now.iter().zip(&last)) {
                    // Pixels that change by more than 12 of 255, per thousand.
                    let n = a.chunks(4).zip(b.chunks(4)).filter(|(p, q)| p.iter().zip(*q).any(|(x, y)| x.abs_diff(*y) > 12)).count();
                    *c += n as f64 * 1e3 / (size[0] * size[1]) as f64 / 10.0;
                }
            }
            last = now;
        }
        if let Ok(folder) = std::env::var("FLOW_IMAGES") {
            for (name, px) in ["fast", "live"].iter().zip(&last).filter(|x| !x.1.is_empty()) {
                image::save_buffer(format!("{folder}/pause_{name}_{on}.png"), px, size[0], size[1], image::ExtendedColorType::Rgba8).unwrap();
            }
        }
    }
    println!("pixels that change in a paused picture, per thousand: fast {:.2} (without particles {:.2}), real time {:.2} ({:.2})", change[1][0], change[0][0], change[1][1], change[0][1]);
    assert!(change[1][0] < 0.01 + change[0][0] && change[1][1] < 1.0 + 1.5 * change[0][1], "{change:?}");
}

/// Behind a closed valve the particles go to and fro no more than the gas, and never through it.
#[test]
fn nothing_goes_through_a_closed_valve() {
    // Both valves shut: from 180 deg before the firing top dead centre to 100 after it.
    let o = ParticleOptions { count: 40_000, turbulence: 0.0, life: 1e6, cylinders: false, spray: false, ..Default::default() };
    for dt in [1e-4, 2e-3] {
        let Some(mut r) = Run::new(620.0, o) else { return };
        let ends: Vec<(usize, f32)> = r.scene.flow_paths().valve_ends();
        let mut before = r.image();
        let (mut gone, mut came, mut images) = (0, 0, 0);
        while r.engine.theta().to_degrees() < 1440.0 + 800.0 {
            r.run(dt);
            assert!(r.engine.snapshot().cylinders[0].valve_lifts.iter().all(|&l| l < 1e-4));
            let now = r.image();
            for (p, q) in before.iter().zip(&now) {
                let near = |p: &Particle| ends.iter().any(|&(k, x)| p[0][3] == k as f32 && (p[0][0] - x).abs() < 0.4);
                gone += usize::from(p[4][3] >= 0.0 && q[4][3] < 0.0 && near(p));
                came += usize::from(p[4][3] < 0.0 && q[4][3] >= 0.0 && near(q));
            }
            before = now;
            images += 1;
        }
        println!("dt {dt}: {gone} out and {came} in through closed valves in {images} images");
        assert_eq!((gone, came), (0, 0), "dt {dt}");
    }
}

/// In slow motion a particle goes on its way: however short the time between two images, it does not turn back at random.
#[test]
fn slow_motion_does_not_tremble() {
    // Compression: the charge turns, both valves are shut.
    let mut worst = 0.0f32;
    for dt in [1e-5, 1e-4, 4e-4] {
        let Some(mut r) = Run::new(620.0, ParticleOptions { count: 40_000, life: 1e6, spray: false, ..Default::default() }) else { return };
        let (mut turned, mut all) = ([0usize; 2], [0usize; 2]);
        let mut last = [r.image(), Vec::new()];
        for _ in 0..12 {
            r.run(dt);
            let now = r.image();
            if !last[1].is_empty() {
                for ((a, b), c) in last[1].iter().zip(&last[0]).zip(&now) {
                    let (u, v) = (place(b) - place(a), place(c) - place(b));
                    if [a, b, c].iter().all(|p| p[4][3] == 0.0) && u.length().min(v.length()) > 1e-6 {
                        let k = usize::from(b[0][3] < -0.5);
                        all[k] += 1;
                        turned[k] += usize::from(u.dot(v) < 0.5 * u.length() * v.length());
                    }
                }
            }
            last = [now, std::mem::take(&mut last[0])];
        }
        let share = [0, 1].map(|k| turned[k] as f32 / all[k].max(1) as f32);
        println!("dt {dt}: turned by more than 60 deg from one image to the next: ducts {:.3}, cylinder {:.3}", share[0], share[1]);
        if dt <= 1e-4 {
            worst = worst.max(share[0]).max(share[1]);
        }
    }
    assert!(worst < 0.1, "{worst}");
}

/// At full speed, 60 images a second, the particles still move from one place to the next, and keep their size.
#[test]
fn full_speed_does_not_blink() {
    let Some(mut r) = Run::new(0.0, ParticleOptions { count: 40_000, spray: false, ..Default::default() }) else { return };
    for _ in 0..20 {
        r.run(1.0 / 60.0);
        r.image();
    }
    let mut before = r.image();
    let (mut jumps, mut faint, mut all) = (0, 0, 0);
    let mut ducts = 0;
    for _ in 0..30 {
        r.run(1.0 / 60.0);
        let now = r.image();
        for (p, q) in before.iter().zip(&now).filter(|(p, _)| p[3][3] > 0.0 && p[2][3] > 0.02) {
            // Not the last instants of a life, when they are too small to be seen.
            all += 1;
            // Those of the cylinder follow the piston, which is anywhere at the next image.
            if p[0][3] > -0.5 {
                ducts += 1;
                jumps += usize::from(q[3][3] > 0.0 && place(p).distance(place(q)) > 0.08);
            }
            faint += usize::from(q[3][3] < p[3][3] - 0.5);
        }
        before = now;
    }
    let share = |n: usize| n as f32 / all as f32;
    println!("full speed: {:.4} of the ducts jump more than 8 cm, {:.3} go out at once", jumps as f32 / ducts as f32, share(faint));
    assert!((jumps as f32) < 0.005 * ducts as f32 && share(faint) < 0.02);
}

/// The eddies spread the particles as the simulated viscosity does, in one image or in fifty.
#[test]
fn eddies_spread_the_same_in_one_image_or_many() {
    // Still gas but for its turbulence, late in the compression.
    let spread = |n: usize| -> Option<f32> {
        let mut r = Run::new(620.0, ParticleOptions { count: 20_000, life: 1e6, ducts: false, spray: false, ..Default::default() })?;
        let mut f = r.frame(Vec3::X);
        f.flow.cylinders[0] = [0.0; 4];
        f.flow.lifts[0] = Default::default();
        // Turbulence of 2 m/s and 0.5 ms: 2 mm²/ms.
        f.flow.motion[0] = [0.0, 0.0, 2.0, 2e-3];
        let mut go = |t: f64| {
            f.flow.time = t;
            let mut enc = r.gpu.device.create_command_encoder(&Default::default());
            r.particles.advance(&r.gpu, &mut enc, &f.flow, &f.gas, &f.particles);
            r.gpu.queue.submit([enc.finish()]);
            r.particles.read(&r.gpu)
        };
        let a = go(0.0);
        let mut b = Vec::new();
        for k in 1..=n {
            b = go(2e-3 * k as f64 / n as f64);
        }
        // Along the crankshaft, away from the walls.
        let d: Vec<f32> = a.iter().zip(&b).filter(|(p, _)| p[0][0].hypot(p[0][1]) < 0.3).map(|(p, q)| (q[1][0] - p[1][0]).powi(2)).collect();
        Some((d.iter().sum::<f32>() / d.len() as f32).sqrt())
    };
    let (Some(one), Some(many)) = (spread(1), spread(50)) else { return };
    // Of an Ornstein-Uhlenbeck velocity after four of its lives.
    let exact = (2.0f32 * 2.0 * 2.0 * 5e-4 * (2e-3 - 5e-4 * (1.0 - (-4.0f32).exp()))).sqrt();
    println!("spread {:.2} mm in one image, {:.2} mm in 50, {:.2} mm expected", one * 1e3, many * 1e3, exact * 1e3);
    assert!((one / exact - 1.0).abs() < 0.06 && (many / exact - 1.0).abs() < 0.06);
}

/// While the simulation runs with the engine at rest, the particles stay: they age with the turns of the engine.
#[test]
fn a_still_engine_keeps_its_particles() {
    let Some(mut r) = Run::new(620.0, ParticleOptions { count: 40_000, spray: false, ..Default::default() }) else { return };
    let mut f = r.frame(Vec3::X);
    f.flow.omega = 0.0;
    f.flow.ways.clear();
    f.flow.cells.iter_mut().for_each(|c| c[0] = 0.0);
    (f.flow.cylinders[0], f.flow.motion[0], f.flow.lifts[0]) = ([0.0; 4], [0.0; 4], Default::default());
    let mut go = |t: f64| {
        f.flow.time = t;
        let mut enc = r.gpu.device.create_command_encoder(&Default::default());
        r.particles.advance(&r.gpu, &mut enc, &f.flow, &f.gas, &f.particles);
        r.gpu.queue.submit([enc.finish()]);
        r.particles.read(&r.gpu)
    };
    let mut a = Vec::new();
    for k in 0..10 {
        a = go(k as f64 / 60.0);
    }
    // Five seconds.
    let mut b = Vec::new();
    for k in 10..310 {
        b = go(k as f64 / 60.0);
    }
    let changed = a.iter().zip(&b).filter(|(p, q)| (p[2][3] - q[2][3]).abs() > 1e-3 || (0..3).any(|i| (p[1][i] - q[1][i]).abs() > 1e-5)).count();
    println!("still engine: {changed} of {} changed in five seconds", a.len());
    assert_eq!(changed, 0);
}

/// More or fewer particles: those that stay do not move. A colour changes at once in a pause, and starts nothing again.
#[test]
fn settings_leave_the_other_particles_in_place() {
    let Some(mut r) = Run::new(620.0, ParticleOptions { count: 20_000, ..Default::default() }) else { return };
    for _ in 0..12 {
        r.run(1e-4);
        r.image();
    }
    let a = r.image();
    r.options.colours.fresh = [0.0, 1.0, 0.0];
    r.options.colours.fuel = [0.0, 1.0, 0.0];
    let b = r.image();
    let green = |v: &[Particle]| v.iter().take(20_000).filter(|p| p[3][3] > 0.0 && p[3][1] > 5.0 * p[3][0].max(p[3][2])).count();
    println!("still: {} green of {}, then {}", green(&a), a.len(), green(&b));
    assert!(green(&a) == 0 && green(&b) > 5000);
    for count in [50_000, 30_000, 8_000] {
        r.options.count = count;
        let c = r.image();
        // No injector on this engine, no droplet.
        assert_eq!(c.len(), count as usize);
        let kept = count.min(20_000) as usize;
        assert!(a[..kept].iter().zip(&c).all(|(p, q)| place(p).distance(place(q)) < 1e-5), "{count}: some moved");
        assert!(c[..count as usize].iter().all(|p| p[1][..3].iter().all(|x| x.is_finite()) && place(p).length() < 5.0));
        let inside = c[..count as usize].iter().filter(|p| p[0][3] < -0.5).count() as f32 / count as f32;
        assert!((inside - 0.35).abs() < 0.02, "{inside} in the cylinder");
    }
    r.options.inside = 0.8;
    let c = r.image();
    let inside = c[..8000].iter().filter(|p| p[0][3] < -0.5).count() as f32 / 8000.0;
    assert!((inside - 0.8).abs() < 0.02, "{inside} in the cylinder");
}

/// When the flow through a valve turns back, the gas under its head goes round it: nothing jumps.
#[test]
fn a_valve_that_turns_back_does_not_snatch_the_gas() {
    // The intake shuts late: the gas goes back out after the bottom dead centre.
    let Some(mut r) = Run::new(545.0, ParticleOptions { count: 40_000, life: 1e6, spray: false, ..Default::default() }) else { return };
    let mut before = r.image();
    let (mut worst, mut round) = (0, 0);
    let dt = 1.1e-4;
    for _ in 0..22 {
        r.run(dt);
        let now = r.image();
        let jumped = before.iter().zip(&now).filter(|(p, q)| {
            let v = |p: &Particle| Vec3::new(p[2][0], p[2][1], p[2][2]).length();
            p[0][3] < -0.5 && p[3][3] > 0.1 && q[3][3] > 0.1 && place(p).distance(place(q)) > 0.004 + 3.0 * v(p).max(v(q)) * dt as f32
        }).count();
        round += now.iter().filter(|q| q[0][3] < -0.5 && q[4][3] > 0.0).count();
        worst = worst.max(jumped);
        before = now;
    }
    println!("flow turning back: at most {worst} beads jump in one image, {round} seen round the valves");
    assert!(worst <= 3 && round > 100);
}

/// The gas that comes through a valve comes all the time, not once an image: no bunches in the pipe behind it.
#[test]
fn the_exhaust_is_filled_without_bunches() {
    // The blowdown: more than a centimetre an image.
    let Some(mut r) = Run::new(150.0, ParticleOptions { count: 100_000, life: 1e6, spray: false, ..Default::default() }) else { return };
    let paths = r.scene.flow_paths();
    let g = r.engine.geometry();
    let port = g.links.iter().find_map(|l| match l { sim_core::engine::snapshot::LinkGeom::Valves { exhaust: true, port, .. } => Some(port.0), _ => None }).unwrap();
    // Pipes are those of the engine here: each is drawn.
    let (k, end) = paths.valve_ends().into_iter().find(|e| e.0 == port).unwrap();
    let length = g.pipes[port].length as f32;
    r.image();
    let (mut worst, mut seen) = (f32::MAX, 0);
    for i in 0..24 {
        r.run(1.1e-4);
        let now = r.image();
        if i < 8 {
            continue;
        }
        // By half centimetre along the first five.
        let mut n = [0.0f32; 10];
        for p in now.iter().filter(|p| p[0][3] == k as f32 && p[4][3] == 0.0) {
            let d = (p[0][0] - end).abs() * length;
            if let Some(b) = n.get_mut((d / 0.005) as usize) {
                *b += 1.0;
            }
        }
        let mean = n.iter().sum::<f32>() / n.len() as f32;
        if mean > 20.0 {
            seen += 1;
            worst = worst.min(n.iter().fold(f32::MAX, |a, b| a.min(*b)) / mean);
        }
    }
    println!("exhaust port: the emptiest half centimetre holds {worst:.2} of the mean, {seen} images");
    assert!(seen > 5 && worst > 0.4, "{worst}");
}
