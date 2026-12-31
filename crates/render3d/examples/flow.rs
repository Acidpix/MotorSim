//! Films of the simulated flow for the web site, path-traced: every particle is a lit bead that the rays meet.
//!
//! `cargo run --release -p render3d --example flow -- <particles|valves|direct|carburettor> <out folder> [samples] [first] [last] [every]`
//!
//! `particles`: a single-cylinder engine and its ducts, the gas followed from the intake to the exhaust.
//! `valves`: an engine with two valves and an injector in its port, cut through the axes of the valves, their guides, the
//! ports, the plug and the injector, all in one plane. The injection ends shortly before the valve opens.
//! `carburettor`: the same section with a carburettor. `direct`: with an injector in the chamber, under the intake port.
//! One cycle each; the images past the cycle are there to blend the loop.

use glam::Vec3;
use render3d::beads::{Beads, by_the_section};
use render3d::camera::Camera;
use render3d::lights::Tint;
use render3d::env::{EnvMap, EnvPreset, ev100_for_illuminance};
use render3d::pathtrace::MeshData;
use render3d::realtime::{Realtime, RealtimeSettings};
use render3d::reconstruct::ReconstructionQuality;
use render3d::scene::{SectionCut, flags, materials};
use render3d::{Background, EngineScene, Gpu, Light, Lights, Look, Palette, ParticleOptions, PathTracer, RenderSettings, SceneOptions, Section, Stage, TraceSettings, Visible};
use sim_core::engine::{Engine, EngineConfig};
use sim_core::flow::valve::ValveKind;
use sim_core::head::layout::HeadInjector;
use sim_core::units::Length;

const SIZE: [u32; 2] = [1600, 900];
/// Size of the sections: larger than the film, for the marks of the metal to outlast the denoiser.
const FINE: [u32; 2] = [2400, 1350];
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

/// Places along the plane of the section, m: intake valve, plug, exhaust valve of the head with two valves.
/// The intake valve leaves room at the edge of the bore for the nozzle of the direct injector.
const IN_LINE: [f64; 3] = [-0.0200, 0.0045, 0.0270];

const FUEL: [f32; 3] = [1.0, 0.72, 0.04];

/// Nothing is shown in data colours.
struct NoData;
impl Palette for NoData {
    fn gas(&self, _: f64, _: f64, _: f64, _: f64) -> [f32; 3] {
        [1.0; 3]
    }
    fn wall(&self, _: f64) -> [f32; 3] {
        [0.0; 3]
    }
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let [shot, folder] = [0, 1].map(|i| args.get(i).expect("usage: flow <particles|valves|direct|carburettor> <out folder> [samples] [first] [last] [every]").clone());
    let number = |i: usize, or: usize| args.get(i).and_then(|s| s.parse().ok()).unwrap_or(or);
    let (direct, carb) = (shot == "direct", shot == "carburettor");
    // Head with two valves, cut through the axes of all that it holds.
    let in_line = shot != "particles";
    let (spp, first, last) = (number(2, if in_line { 4 } else { 32 }) as u32, number(3, 0), number(4, CYCLE + BLEND));
    // One image out of `every`, for a trial.
    let every = number(5, 1).max(1);
    // Section seen close.
    let valves = in_line;
    std::fs::create_dir_all(&folder).expect("folder");
    let mut text = std::fs::read_to_string(format!("{}/../../presets/single_cylinder_4t_si_{}.toml", env!("CARGO_MANIFEST_DIR"), if carb { "carb" } else { "ducts" })).expect("preset").replace("\r\n", "\n");
    if shot == "valves" {
        text += INJECTION;
    }
    if carb {
        // The carburettor closer to the head, for both to be in the picture.
        let long = "name = \"runner\"\nlength = \"180 mm\"";
        assert!(text.contains(long));
        text = text.replace(long, "name = \"runner\"\nlength = \"60 mm\"");
        // A slide carburettor has no butterfly: nothing stands in the way of the air when the slide is raised.
        let a = text.find("[[link]]\ntype = \"throttle\"").expect("throttle");
        let b = a + 8 + text[a + 8..].find("[[").expect("next link");
        text.replace_range(a..b, "[[link]]\ntype = \"junction\"\nports = [\"carb_outlet:right\", \"runner:left\"]\n\n");
    }
    if in_line {
        for (from, to) in [
            ("n_intake = 2", "n_intake = 1"),
            ("n_exhaust = 2", "n_exhaust = 1"),
            ("intake_diameter = \"32 mm\"", "intake_diameter = \"30 mm\""),
            ("exhaust_diameter = \"27 mm\"", "exhaust_diameter = \"26 mm\""),
            // Ports that end at the size of their only valve.
            ("diameter_right = \"38 mm\"", "diameter_right = \"30 mm\""),
            ("diameter_left = \"34 mm\"\ndiameter_right = \"36 mm\"", "diameter_left = \"26 mm\"\ndiameter_right = \"36 mm\""),
        ] {
            assert_eq!(text.matches(from).count(), 1, "{from}");
            text = text.replace(from, to);
        }
    }
    let mut config = EngineConfig::from_toml(&text).expect("preset");
    if in_line {
        for v in &mut config.layout.valves {
            v.x = Length::new(IN_LINE[if v.kind == ValveKind::Intake { 0 } else { 2 }]);
            v.y = Length::new(0.0);
        }
        config.layout.plugs[0].x = Length::new(IN_LINE[1]);
        config.layout.plugs[0].y = Length::new(0.0);
        config.layout.validate(config.min_bridge).expect("layout");
        // Cam, tappet, spring and valve all in the plane of the section.
        config.valve_drive = sim_core::engine::config::ValveDrive::Bucket;
    }
    if direct {
        // The conversion of the application: 100 bar, from 420 deg, during the intake stroke.
        sim_core::engine::conversion::set_fuel_system(&mut config, 2).expect("direct injection");
        // On its side under the intake port, its nozzle at the edge of the bore, in the plane of the section.
        config.layout.injector = Some(HeadInjector { x: Length::new(-0.0395), y: Length::new(0.0) });
    }
    let mut engine = Engine::new(config, RPM * std::f64::consts::TAU / 60.0).expect("engine");
    let run_to = |engine: &mut Engine, deg: f64| while engine.theta().to_degrees() < deg { engine.step().expect("step") };
    // The film starts at the firing TDC; the particles fill the ducts during the cycle before it.
    let start = 720.0 * 5.0;
    run_to(&mut engine, start - 1440.0);

    let geometry = engine.geometry();
    let scene = EngineScene::with_detail(&geometry, render3d::parts::Detail(2.0));
    let gpu = Gpu::headless().expect("gpu");
    // A warm and a cold panel on either side, turned so that the section stays in the dark blue.
    let preset = EnvPreset::BlackTwoTone;
    let map = EnvMap::preset(preset, 1024);
    let ev100 = ev100_for_illuminance(map.incident_illuminance()) - preset.exposure_bias() + if valves { 0.45 } else { 0.0 };
    let mut settings = RenderSettings { ev100, env_intensity: 1.0, env_yaw: 1.6, background: Background::Black, ..Default::default() };
    let white = 2f32.powf(ev100);
    if in_line {
        // A cold strip that grazes the section from above, a small warm one behind on the other side, and little
        // around them: the beads light what is near them.
        settings.env_intensity = 0.7;
        let stage = Stage::new(scene.core_bounds());
        let at = |p: Vec3| (p - stage.centre) / stage.radius;
        let aim = Vec3::new(geometry.cylinders[0].axial as f32, if carb { -0.08 } else { -0.03 }, 0.25);
        let lamp = |from: Vec3, size: [f32; 2], kelvin: f32, level: f32| {
            let mut l = Light { position: at(aim + from), size, tint: Tint::Kelvin(kelvin), softness: 0.8, ..Light::default() };
            l.aim(at(aim));
            l.set_luminance(level * white);
            l
        };
        let lamps = [lamp(Vec3::new(0.16, -0.36, 0.34), [1.1, 0.35], 6200.0, 80.0), lamp(Vec3::new(0.09, 0.42, 0.10), [0.35, 0.9], 3000.0, 40.0)];
        settings.lights = Lights::new(&lamps, stage, 1.0);
    }

    // The intake valve nearest to the camera, which looks along the crankshaft, intake on the left.
    let axial = geometry.cylinders[0].axial as f32;
    let site = scene.injector_site(0).map(|s| s.tip);
    let (lo, hi) = scene.core_bounds();
    let (section, offset, centre, distance, count, radius) = if valves {
        let at = axial;
        let centre = if carb { Vec3::new(at, -0.106, 0.252) } else { Vec3::new(at, -0.030, if direct { 0.270 } else { 0.262 }) };
        (Section::Transverse, 0.0, centre, if carb { 0.67 } else { 0.56 }, if carb { 80_000 } else { 70_000 }, if carb { 0.6 } else { 0.42f32 })
    } else {
        (Section::Transverse, 0.0, (lo + hi) * 0.5 + Vec3::new(0.0, 0.05, 0.08), 0.95, 60_000, 0.8)
    };
    // They live as long as the film: a bead only comes and goes with the gas.
    let options = ParticleOptions { count, life: 1e4, size_mm: radius, ..ParticleOptions::default() };
    let cut = SectionCut { offset, hatch: false, clear_ducts: !valves, ..Default::default() };
    let camera_at = |image: usize| {
        // A slow sway that closes on itself with the cycle.
        let a = image as f32 / CYCLE as f32 * std::f32::consts::TAU;
        let (yaw, pitch) = ((if valves { 0.0 } else { 0.35 }) + 0.06 * a.sin(), (if valves { 0.06 } else { 0.12 }) + 0.02 * a.cos());
        let out = Vec3::new(yaw.cos() * pitch.cos(), yaw.sin() * pitch.cos(), pitch.sin());
        Camera { position: centre + out * distance, target: centre, focal_mm: 70.0, f_number: 11.0, focus: 0.0 }
    };

    println!("injector {site:?}, block {lo} {hi}, valves {:?}", geometry.valves);
    let mut tracer = PathTracer::with_backend(&gpu, true);
    tracer.set_environment(&gpu, &map);
    tracer.set_meshes(&gpu, &scene.meshes);
    // The denoiser of the application: four rays per pixel with it are cleaner than sixteen without.
    let mut live = in_line.then(|| {
        let mut rt = Realtime::new(&gpu).expect("reconstruction");
        rt.set_environment(&gpu, &map);
        rt.set_scene(&gpu, &MeshData::new(&scene.meshes, false), &scene.flow_paths());
        rt
    });
    let preroll = (1440.0 / STEP) as usize;
    let mut beads = Beads::new(&gpu, &scene.flow_paths());
    let clock = std::time::Instant::now();
    for k in 0..preroll + last {
        run_to(&mut engine, start - 1440.0 + STEP * k as f64);
        let snap = engine.snapshot();
        let image = k as i64 - preroll as i64;
        let camera = camera_at(image.max(0) as usize);
        let visible = Visible::default();
        let opt = SceneOptions { section, cut, visible, camera: camera.position, look: Look::Real, reference_luminance: 0.72 * white, particles: options, ..SceneOptions::default() };
        let mut frame = scene.frame(&snap, &opt, &NoData);
        beads.advance(&gpu, &frame);
        gpu.device.poll(wgpu::PollType::wait_indefinitely()).expect("poll");
        let jumps = if image >= first as i64 - 8 { beads.read(&gpu, &frame) } else { 0 };
        if image < first as i64 || (image as usize - first) % every != 0 {
            continue;
        }
        // Dark castings, for the flow to stand out.
        for i in &mut frame.instances {
            let cut = i.material.flags & flags::CUT != 0 && i.material.ior == 0.0;
            // The bronze guides of the valves keep their colour, to be told from the head.
            if cut && i.material.base != materials::BRONZE.base {
                i.material.base = i.material.base.map(|c| c * if in_line { 0.45 } else { 0.3 });
            }
        }
        for i in frame.instances.iter_mut().filter(|i| i.material.flags & flags::LIQUID != 0 && carb) {
            // Fuel lit from inside, to have the colour of the beads.
            i.material.emission = FUEL.map(|c| 0.35 * c * white);
        }
        let kept = by_the_section(true);
        beads.add_to(&mut frame, scene.bead(), None, |at, ahead| {
            // Those of the removed half would hide the section: they go as they leave it.
            let cut = if valves { kept(at, ahead) } else { 1.0 };
            if at.distance(centre) > 1.2 * distance { 0.0 } else { cut }
        });
        if let Some(rt) = &mut live {
            frame.particles.on = false;
            // Several passes on each pose: the beads are settled again after they moved, and leave no trail.
            let set = RealtimeSettings { trace: TraceSettings { render: settings, max_bounces: 5 }, quality: ReconstructionQuality::Native, samples: 1 };
            for _ in 0..spp {
                rt.render(&gpu, FINE, &camera, &frame, &set).expect("image");
                gpu.device.poll(wgpu::PollType::wait_indefinitely()).expect("poll");
            }
            rt.output().expect("image").save_png(&gpu, std::path::Path::new(&format!("{folder}/{image:04}.png"))).expect("png");
        } else {
            tracer.set_frames(&gpu, &[frame]);
            let trace = TraceSettings { render: settings, max_bounces: 5 };
            for done in (0..spp).step_by(8) {
                tracer.render(&gpu, SIZE, &camera, &trace, (spp - done).min(8));
                gpu.device.poll(wgpu::PollType::wait_indefinitely()).expect("poll");
            }
            tracer.output().expect("image").save_png(&gpu, std::path::Path::new(&format!("{folder}/{image:04}.png"))).expect("png");
        }
        println!("{image}: {:.0} deg, injecting {}, lift {:.2} mm, fuel {:.3} mg, {jumps} beads moved elsewhere, {:.0} s", image as f64 * STEP, snap.injecting(0), snap.cylinders[0].valve_lifts[0] * 1e3, engine.fuel_delivered() * 1e6, clock.elapsed().as_secs_f32());
    }
}
