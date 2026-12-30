//! Whole duct plans of the wizard (architecture §40).

use sim_core::engine::config::EngineConfig;
use sim_core::engine::ducts::DuctLink;
use sim_core::engine::plan::{self, Dim, DuctPlan, Extent, Layout};
use sim_core::engine::{Engine, dyno};
use sim_core::load::Load;

const PRESETS: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../../presets");
const RPM: f64 = std::f64::consts::TAU / 60.0;

fn load(name: &str) -> EngineConfig {
    EngineConfig::load(format!("{PRESETS}/{name}.toml")).unwrap()
}

fn all() -> Vec<EngineConfig> {
    let files = std::fs::read_dir(PRESETS).unwrap().map(|f| f.unwrap().path()).filter(|p| p.extension().is_some_and(|x| x == "toml"));
    files.map(|p| EngineConfig::load(p).unwrap()).collect()
}

fn throttles(c: &EngineConfig) -> usize {
    c.ducts.as_ref().unwrap().links.iter().filter(|l| matches!(l, DuctLink::Throttle { .. })).count()
}

fn runs(c: &EngineConfig, what: &str) {
    let mut e = Engine::new(c.clone(), 300.0).unwrap_or_else(|e| panic!("{what}: {e}"));
    for _ in 0..3000 {
        e.step().unwrap_or_else(|e| panic!("{what}: {e}"));
    }
    let s = e.snapshot();
    let (lo, hi) = s.pipes.iter().flatten().fold((f64::MAX, 0.0f64), |(a, b), x| (a.min(x.p), b.max(x.p)));
    assert!(lo > 1e4 && hi < 2e7 && s.pipes.iter().flatten().all(|x| x.p.is_finite()), "{what}: {lo} {hi} pedal {} idle {}", c.throttle, c.idle_throttle);
}

/// Every preset takes every plan it does not refuse, which is saved, read back and runs; a refused one is refused
/// by `build` too.
#[test]
fn every_preset_takes_every_allowed_plan() {
    for cfg in all() {
        for extent in [Extent::All, Extent::Exhaust, Extent::Intake] {
            for layout in [Layout::Single, Layout::SinglePoint, Layout::PerCylinder, Layout::Open] {
                let what = format!("{} {extent:?} {layout:?}", cfg.name);
                // The layout is that of the intake: a new exhaust has none.
                let intake = extent != Extent::Exhaust;
                let refused = plan::extent_refusal(&cfg, extent).or_else(|| intake.then(|| plan::layout_refusal(&cfg, layout)).flatten());
                let built = DuctPlan { extent, layout, dims: Vec::new() }.build(&cfg);
                if refused.is_some() {
                    assert!(built.is_err(), "{what}");
                    continue;
                }
                let c = built.unwrap_or_else(|e| panic!("{what}: {e}"));
                match layout {
                    _ if !intake => assert_eq!(throttles(&c), throttles(&cfg), "{what}"),
                    Layout::Open => assert_eq!(throttles(&c), 0, "{what}"),
                    Layout::PerCylinder => assert_eq!(throttles(&c), c.cylinders.len(), "{what}"),
                    Layout::Single | Layout::SinglePoint => assert!(throttles(&c) >= 1, "{what}"),
                }
                let back = EngineConfig::from_toml(&c.to_saved().unwrap()).unwrap_or_else(|e| panic!("{what}: {e}"));
                assert_eq!(format!("{back:?}"), format!("{c:?}"), "{what}");
                runs(&c, &what);
                // Every suggested dimension can be set.
                let dims = DuctPlan::suggest(&cfg, extent, layout).unwrap_or_else(|e| panic!("{what}: {e}"));
                assert_eq!(dims.iter().any(|d| d.0 == Dim::RunnerLength), intake, "{what}");
                DuctPlan { extent, layout, dims }.build(&cfg).unwrap_or_else(|e| panic!("{what}: {e}"));
            }
        }
    }
}

/// A replacement keeps the exhaust as it was.
#[test]
fn a_replacement_keeps_the_exhaust() {
    let cfg = load("inline4_4t_si");
    let c = DuctPlan { extent: Extent::Intake, layout: Layout::PerCylinder, dims: Vec::new() }.build(&cfg).unwrap();
    let exhaust = |c: &EngineConfig| {
        let d = c.ducts.as_ref().unwrap();
        let mut v: Vec<String> = d.pipes.iter().enumerate().filter(|(i, _)| d.is_exhaust(*i)).map(|(_, p)| format!("{p:?}")).collect();
        v.sort();
        v
    };
    assert_eq!(exhaust(&c), exhaust(&cfg));
}

/// A new exhaust keeps the intake as it was.
#[test]
fn a_new_exhaust_keeps_the_intake() {
    let cfg = load("inline4_4t_si");
    let dims = vec![(Dim::PrimaryLength, 0.55)];
    let c = DuctPlan { extent: Extent::Exhaust, layout: Layout::Single, dims }.build(&cfg).unwrap();
    let intake = |c: &EngineConfig| {
        let d = c.ducts.as_ref().unwrap();
        let mut v: Vec<String> = d.pipes.iter().enumerate().filter(|(i, _)| !d.is_exhaust(*i)).map(|(_, p)| format!("{p:?}")).collect();
        v.sort();
        v
    };
    assert_eq!(intake(&c), intake(&cfg));
    assert_eq!(plan::dimension(&c, Dim::PrimaryLength), Some(0.55));
    assert_eq!((throttles(&c), c.idle_throttle), (throttles(&cfg), cfg.idle_throttle));
}

/// Wide open: torque at each speed, N·m.
fn curve(cfg: &EngineConfig, rpms: &[f64]) -> Vec<f64> {
    rpms.iter()
        .map(|&rpm| {
            let mut c = cfg.clone();
            c.throttle = 1.0;
            let mut b = dyno::Bench::new(&c, rpm * RPM).unwrap();
            b.settle().unwrap().0.torque
        })
        .collect()
}

/// Four throttles fitted by the wizard: the engine starts, idles and its runner length shapes the torque curve.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn four_individual_throttles_run_and_runner_length_shapes_the_curve() {
    let cfg = load("inline4_4t_si");
    let at = |length: f64| DuctPlan { extent: Extent::Intake, layout: Layout::PerCylinder, dims: vec![(Dim::RunnerLength, length)] }.build(&cfg).unwrap();
    let mut c = at(0.3);
    c.throttle = 0.0;
    let mut e = Engine::new(c, 0.0).unwrap();
    e.load = Load::Free;
    e.starter.engaged = true;
    for _ in 0..(3.0 / e.dt()) as usize {
        e.step().unwrap();
        if e.omega() > 1000.0 * RPM {
            e.starter.engaged = false;
        }
    }
    let idle = e.omega() / RPM;
    println!("idle {idle:.0} rpm");
    assert!((600.0..2500.0).contains(&idle), "{idle}");
    let rpms = [2000.0, 3000.0, 4000.0, 5000.0, 6000.0];
    let curves: Vec<Vec<f64>> = [0.2, 0.3, 0.4, 0.6].map(|l| curve(&at(l), &rpms)).into();
    for (l, t) in [0.2, 0.3, 0.4, 0.6].iter().zip(&curves) {
        println!("runner {:.0} mm: {:?}", l * 1e3, t.iter().map(|x| x.round()).collect::<Vec<_>>());
    }
    assert!(curves[0].iter().zip(&curves[3]).any(|(a, b)| (a / b - 1.0).abs() > 0.02), "the length changes the curve");
}
