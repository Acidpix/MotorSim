//! Films of the simulated flow for the web site, path-traced: every particle is a lit bead that the rays meet.
//!
//! `cargo run --release -p render3d --example flow -- <particles|valves|direct|carburettor> <out folder> [samples] [first] [last]`
//!
//! `particles`: a single-cylinder engine and its ducts, the gas followed from the intake to the exhaust.
//! `valves`: the same engine with an injector in its port, cut through the axis of an intake valve. The injection
//! ends shortly before the valve opens. `direct`, `carburettor`: the same section with the other two ways to bring the fuel. One cycle each; the images past the cycle are there to blend the loop.

use glam::Vec3;
use render3d::beads::Beads;
use render3d::camera::Camera;
use render3d::env::{EnvMap, EnvPreset, ev100_for_illuminance};
use render3d::scene::{SectionCut, flags};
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

fn smooth(a: f32, b: f32, x: f32) -> f32 {
    let t = ((x - a) / (b - a)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let [shot, folder] = [0, 1].map(|i| args.get(i).expect("usage: flow <particles|valves|direct|carburettor> <out folder> [samples] [first] [last]").clone());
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
        text = text.replace(long, "name = \"runner\"\nlength = \"60 mm\"");
        // A slide carburettor has no butterfly: nothing stands in the way of the air when the slide is raised.
        let a = text.find("[[link]]\ntype = \"throttle\"").expect("throttle");
        let b = a + 8 + text[a + 8..].find("[[").expect("next link");
        text.replace_range(a..b, "[[link]]\ntype = \"junction\"\nports = [\"carb_outlet:right\", \"runner:left\"]\n\n");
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
    let scene = EngineScene::with_detail(&geometry, render3d::parts::Detail(2.0));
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
        let at = axial + if direct { 0.0 } else { 0.0008 };
        // Through the injector or the nozzle; the intake valve stays whole in front of the section.
        assert!(direct || -valve.y as f32 - 0.5 * valve.head_diameter as f32 <= at - axial);
        let centre = if carb { Vec3::new(at, -0.116, 0.252) } else if direct { Vec3::new(at, -0.008, 0.215) } else { Vec3::new(at, -0.045, 0.245) };
        (Section::Transverse, at - axial, centre, if carb { 0.64 } else if direct { 0.34 } else { 0.42 }, if carb { 80_000 } else { 70_000 }, if carb { 0.6 } else { 0.42f32 })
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
        if image < first as i64 {
            continue;
        }
        // Dark castings, for the flow to stand out.
        for i in &mut frame.instances {
            if i.material.flags & flags::CUT != 0 && i.material.ior == 0.0 {
                i.material.base = i.material.base.map(|c| c * 0.3);
            }
        }
        for i in frame.instances.iter_mut().filter(|i| i.material.flags & flags::LIQUID != 0 && carb) {
            // Fuel lit from inside, to have the colour of the beads.
            i.material.emission = FUEL.map(|c| 0.35 * c * white);
        }
        beads.add_to(&mut frame, scene.bead(), None, |at, ahead| {
            // Those of the removed half would hide the section: they go as they leave it. Around a valve that stands
            // whole in front of the section they are kept.
            let reach = 0.002 + if direct { 0.0 } else { 0.014 * (1.0 - smooth(0.06, 0.10, at.y.abs())) };
            let cut = if valves { 1.0 - smooth(reach - 0.002, reach + 0.002, ahead) } else { 1.0 };
            if at.distance(centre) > 1.2 * distance { 0.0 } else { cut }
        });
        tracer.set_frames(&gpu, &[frame]);
        let trace = TraceSettings { render: settings, max_bounces: 5 };
        for _ in 0..spp.div_ceil(8) {
            tracer.render(&gpu, SIZE, &camera, &trace, 8);
            gpu.device.poll(wgpu::PollType::wait_indefinitely()).expect("poll");
        }
        tracer.output().expect("image").save_png(&gpu, std::path::Path::new(&format!("{folder}/{image:04}.png"))).expect("png");
        println!("{image}: {:.0} deg, injecting {}, lift {:.2} mm, fuel {:.3} mg, {jumps} beads moved elsewhere, {:.0} s", image as f64 * STEP, snap.injecting(0), snap.cylinders[0].valve_lifts[0] * 1e3, engine.fuel_delivered() * 1e6, clock.elapsed().as_secs_f32());
    }
}
