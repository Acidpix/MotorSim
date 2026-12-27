//! Films of the simulated flow for the web site, path-traced: every particle is a lit bead that the rays meet.
//!
//! `cargo run --release -p render3d --example flow -- <particles|valves> <out folder> [samples] [first] [last]`
//!
//! `particles`: a single-cylinder engine and its ducts, the gas followed from the intake to the exhaust.
//! `valves`: the same engine with an injector in its port, cut through the axis of an intake valve. The injection
//! ends shortly before the valve opens. One cycle each; the images past the cycle are there to blend the loop.

use glam::{Mat4, Quat, Vec3};
use render3d::camera::Camera;
use render3d::env::{EnvMap, EnvPreset, ev100_for_illuminance};
use render3d::particles::Particles;
use render3d::scene::{Instance, Material, SectionCut, flags};
use render3d::{Background, EngineScene, Gpu, Look, Palette, ParticleOptions, PathTracer, RenderSettings, SceneOptions, Section, TraceSettings, Visible};
use sim_core::engine::{Engine, EngineConfig};

const SIZE: [u32; 2] = [1600, 900];
/// Crank angle between two images, deg.
const STEP: f64 = 2.0;
/// Images of a cycle, and those that blend its end into its start.
const CYCLE: usize = 360;
const BLEND: usize = 20;
const RPM: f64 = 3000.0;
/// Injection of the valve film: its start, after the firing TDC, lets the fuel flow from 123 to 311 deg, before the intake opens (336 deg).
const INJECTION: &str = r#"
[fuel_system]
type = "port_injection"
injector_flow = "300 cc/min"
rail_pressure = "3 bar"
dead_time = "0.8 ms"
injector_distance = "60 mm"
start_of_injection = "108 deg"
"#;

/// Colours are given to the beads below; the data look makes every particle present and carries the fuel fraction.
struct FuelShare;
impl Palette for FuelShare {
    fn gas(&self, _: f64, _: f64, _: f64, y_fuel: f64) -> [f32; 3] {
        [y_fuel as f32, 1.0, 1.0]
    }
    fn wall(&self, _: f64) -> [f32; 3] {
        [0.0; 3]
    }
}

/// Fresh gas blue, then violet and red as it heats.
fn heat(t: f32) -> [f32; 3] {
    let x = ((t - 330.0) / 520.0).clamp(0.0, 1.0);
    let (cold, mid, hot) = ([0.02, 0.20, 1.0], [0.45, 0.06, 0.55], [1.0, 0.12, 0.02]);
    let mix = |a: [f32; 3], b: [f32; 3], f: f32| std::array::from_fn(|i| a[i] + (b[i] - a[i]) * f);
    if x < 0.5 { mix(cold, mid, 2.0 * x) } else { mix(mid, hot, 2.0 * x - 1.0) }
}
const FUEL: [f32; 3] = [1.0, 0.72, 0.04];

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let [shot, folder] = [0, 1].map(|i| args.get(i).expect("usage: flow <particles|valves> <out folder> [samples] [first] [last]").clone());
    let number = |i: usize, or: usize| args.get(i).and_then(|s| s.parse().ok()).unwrap_or(or);
    let (spp, first, last) = (number(2, 128) as u32, number(3, 0), number(4, CYCLE + BLEND));
    let (direct, carb) = (shot == "direct", shot == "carburettor");
    // Cut through the axis of an intake valve, seen close.
    let valves = shot == "valves" || direct || carb;
    std::fs::create_dir_all(&folder).expect("folder");
    let mut text = std::fs::read_to_string(format!("{}/../../presets/single_cylinder_4t_si_{}.toml", env!("CARGO_MANIFEST_DIR"), if carb { "carb" } else { "ducts" })).expect("preset").replace("\r\n", "\n");
    if shot == "valves" {
        text += INJECTION;
    }
    if carb {
        // The carburettor closer to the head, for both to be in the picture.
        let long = "name = \"runner\"\nlength = \"180 mm\"";
        assert!(text.contains(long));
        text = text.replace(long, "name = \"runner\"\nlength = \"120 mm\"");
    }
    let mut config = EngineConfig::from_toml(&text).expect("preset");
    if direct {
        // The conversion of the application: 100 bar, from 420 deg, during the intake stroke.
        sim_core::engine::conversion::set_fuel_system(&mut config, 2).expect("direct injection");
    }
    let mut engine = Engine::new(config, RPM * std::f64::consts::TAU / 60.0).expect("engine");
    let run_to = |engine: &mut Engine, deg: f64| while engine.theta().to_degrees() < deg { engine.step().expect("step") };
    // The film starts at the firing TDC; the particles fill the ducts during the cycle before it.
    let start = 720.0 * 5.0;
    run_to(&mut engine, start - 1440.0);

    let geometry = engine.geometry();
    let mut scene = EngineScene::with_detail(&geometry, render3d::parts::Detail(2.0));
    scene.meshes.push(render3d::mesh::Mesh::sphere(12, 6));
    let bead = (scene.meshes.len() - 1) as u32;
    let gpu = Gpu::headless().expect("gpu");
    // A warm and a cold panel on either side, turned so that the section stays in the dark blue.
    let preset = EnvPreset::BlackTwoTone;
    let map = EnvMap::preset(preset, 1024);
    let ev100 = ev100_for_illuminance(map.incident_illuminance()) - preset.exposure_bias() + if valves { 0.45 } else { 0.0 };
    let settings = RenderSettings { ev100, env_intensity: 1.0, env_yaw: 1.6, background: Background::Black, ..Default::default() };
    let white = 2f32.powf(ev100);

    // The intake valve nearest to the camera, which looks along the crankshaft, intake on the left.
    let valve = geometry.valves.iter().filter(|v| !v.exhaust).min_by(|a, b| a.y.total_cmp(&b.y)).expect("valve");
    let axial = geometry.cylinders[0].axial as f32;
    let site = scene.injector_site(0).map(|s| s.tip);
    let (lo, hi) = scene.core_bounds();
    let (section, offset, centre, distance, count, radius) = if valves {
        let at = axial + if direct { 0.0 } else if carb { 0.006 } else { -valve.y as f32 };
        let centre = if carb { Vec3::new(at, -0.100, 0.270) } else if direct { Vec3::new(at, -0.008, 0.215) } else { Vec3::new(at, -0.0245, 0.2309) };
        (Section::Transverse, at - axial, centre, if carb { 0.62 } else { 0.34 }, if carb { 220_000 } else { 70_000 }, if carb { 0.55 } else { 0.42f32 })
    } else {
        (Section::Transverse, 0.0, (lo + hi) * 0.5 + Vec3::new(0.0, 0.05, 0.08), 0.95, 60_000, 0.8)
    };
    let options = ParticleOptions { count, ..ParticleOptions::default() };
    let cut = SectionCut { offset, hatch: false, clear_ducts: !valves, ..Default::default() };
    let camera_at = |image: usize| {
        // A slow sway that closes on itself with the cycle.
        let a = image as f32 / CYCLE as f32 * std::f32::consts::TAU;
        let (yaw, pitch) = ((if valves { 0.0 } else { 0.35 }) + 0.06 * a.sin(), (if valves { 0.06 } else { 0.12 }) + 0.02 * a.cos());
        let out = Vec3::new(yaw.cos() * pitch.cos(), yaw.sin() * pitch.cos(), pitch.sin());
        Camera { position: centre + out * distance, target: centre, focal_mm: 70.0, f_number: 11.0, focus: 0.0 }
    };

    println!("injector {site:?}, block {lo} {hi}, valves {:?}", geometry.valves);
    let mut particles = Particles::new(&gpu, wgpu::TextureFormat::Rgba16Float, None, 1);
    particles.set_paths(&gpu, &scene.flow_paths());
    let mut tracer = PathTracer::with_backend(&gpu, true);
    tracer.set_environment(&gpu, &map);
    tracer.set_meshes(&gpu, &scene.meshes);
    let dt = STEP / (RPM * 6.0);
    let preroll = (1440.0 / STEP) as usize;
    let clock = std::time::Instant::now();
    for k in 0..preroll + last {
        run_to(&mut engine, start - 1440.0 + STEP * k as f64);
        let snap = engine.snapshot();
        let image = k as i64 - preroll as i64;
        let camera = camera_at(image.max(0) as usize);
        let visible = Visible { ducts: true, ..Default::default() };
        let opt = SceneOptions { section, cut, visible, camera: camera.position, look: Look::Data, particles: options, ..SceneOptions::default() };
        let flow = scene.frame(&snap, &opt, &FuelShare);
        let mut enc = gpu.device.create_command_encoder(&Default::default());
        particles.advance(&gpu, &mut enc, &flow.flow, &flow.gas, &options);
        gpu.queue.submit([enc.finish()]);
        gpu.device.poll(wgpu::PollType::wait_indefinitely()).expect("poll");
        if image < first as i64 {
            continue;
        }
        let opt = SceneOptions { look: Look::Real, reference_luminance: 0.72 * white, ..opt };
        let mut frame = scene.frame(&snap, &opt, &FuelShare);
        // Dark castings, for the flow to stand out.
        for i in &mut frame.instances {
            if i.material.flags & flags::CUT != 0 && i.material.ior == 0.0 {
                i.material.base = i.material.base.map(|c| c * 0.3);
            }
        }
        let plane = frame.plane;
        for (i, p) in particles.read(&gpu).iter().enumerate() {
            let (at, v) = (Vec3::new(p[1][0], p[1][1], p[1][2]), Vec3::new(p[2][0], p[2][1], p[2][2]));
            let fuel = i >= count as usize;
            if p[3][3] <= 0.0 || p[2][3] <= 0.0 || at.distance(centre) > 1.2 * distance {
                continue;
            }
            // The simulation evaporates the fuel at once: droplets still drawn after the firing TDC are leftovers.
            if fuel && p[0][3] < -0.5 && (snap.theta.to_degrees()).rem_euclid(720.0) < 335.0 {
                continue;
            }
            // The carburettor needs many beads, the cylinder beside it would be full of them.
            if carb && p[0][3] < -0.5 && i % 3 != 0 {
                continue;
            }
            // Those of the removed half would hide the section.
            if plane.is_some_and(|q| valves && q.truncate().dot(at) + q.w > if carb && at.y > lo.y { 0.013 } else { 0.002 }) {
                continue;
            }
            // Drawn out along its way, as by a shutter.
            let r = radius * 1e-3 * if fuel { 0.8 } else { 0.55 + 0.6 * ((i * 7919 % 1000) as f32 / 1000.0) };
            let long = (0.35 * v.length() * dt as f32).min(6.0 * r);
            let turn = Quat::from_rotation_arc(Vec3::Z, v.try_normalize().unwrap_or(Vec3::Z));
            // Fuel of a carburettor travels as vapour with the air: as many beads as its share, 6 for 1 to be seen.
            let fuel = fuel || carb && (i * 104_729 % 1000) as f32 / 1000.0 < (6.0 * p[3][0] / p[3][1].max(1e-9)).min(0.5);
            let colour = if fuel { FUEL } else { heat(p[1][3]) };
            let mut m = Material::dielectric(colour.map(|c| 0.8 * c), 0.25);
            // The flow dims away from the section, for its depth to be read.
            let deep = plane.filter(|_| valves).map_or(1.0, |q| ((q.truncate().dot(at) + q.w) / 0.016).min(0.0).exp());
            let glow = deep * white * if fuel { 0.9 } else { 0.5 };
            m.emission = colour.map(|c| c * glow);
            frame.instances.push(Instance { mesh: bead, transform: Mat4::from_scale_rotation_translation(Vec3::new(r, r, r + long), turn, at), material: m, clip: None, cells: None, bore: [0.0; 2] });
        }
        tracer.set_frames(&gpu, &[frame]);
        let trace = TraceSettings { render: settings, max_bounces: 5 };
        for _ in 0..spp.div_ceil(8) {
            tracer.render(&gpu, SIZE, &camera, &trace, 8);
            gpu.device.poll(wgpu::PollType::wait_indefinitely()).expect("poll");
        }
        tracer.output().expect("image").save_png(&gpu, std::path::Path::new(&format!("{folder}/{image:04}.png"))).expect("png");
        println!("{image}: {:.0} deg, injecting {}, lift {:.2} mm, fuel {:.3} mg, {:.0} s", image as f64 * STEP, snap.injecting(0), snap.cylinders[0].valve_lifts[0] * 1e3, engine.fuel_delivered() * 1e6, clock.elapsed().as_secs_f32());
    }
}
