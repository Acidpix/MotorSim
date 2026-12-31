//! Changes of cylinder count, arrangement, fuel and fuel system (architecture §37): every combination must give an
//! engine that runs, with the mixture it was sized for.

use sim_core::engine::{Arrangement, Engine, EngineConfig};
use sim_core::load::Load;
use sim_core::params::{get, registry, set};
use std::f64::consts::TAU;

fn preset(name: &str) -> EngineConfig {
    EngineConfig::load(format!("{}/../../presets/{name}.toml", env!("CARGO_MANIFEST_DIR"))).unwrap()
}

/// Runs `cycles` cycles at a held speed, wide open; returns the engine. A two-stroke keeps its resolution.
fn run(cfg: &EngineConfig, rpm: f64, cycles: f64) -> Engine {
    let mut cfg = cfg.clone();
    if cfg.two_stroke.is_none() {
        cfg.rate_multiplier = 1.0;
    }
    cfg.throttle = 1.0;
    cfg.cyclic_variability = 0.0;
    cfg.threads = 1;
    let w = rpm * TAU / 60.0;
    let mut e = Engine::new(cfg.clone(), w).unwrap();
    e.load = Load::ImposedSpeed { omega: w };
    let steps = (cycles * cfg.cycle_angle() / w / e.dt()) as usize;
    for _ in 0..steps {
        e.step().unwrap_or_else(|x| panic!("{}: {x:?}", cfg.name));
    }
    e
}

/// Equivalence ratio admitted and mean effective pressure (bar) of the last cycle.
fn last(e: &Engine) -> (f64, f64) {
    let c = e.last_cycle.as_ref().expect("a finished cycle");
    (c.fuel_mass / c.air_mass * e.gas.afr_st, c.imep / 1e5)
}

/// Runs the cases in parallel, at most six at a time.
fn each<T: Sync>(cases: &[T], f: impl Fn(&T) + Sync) {
    let next = std::sync::atomic::AtomicUsize::new(0);
    std::thread::scope(|s| {
        for _ in 0..6 {
            s.spawn(|| while let Some(c) = cases.get(next.fetch_add(1, std::sync::atomic::Ordering::Relaxed)) { f(c) });
        }
    });
}

#[test]
fn every_cylinder_count_gives_a_complete_network() {
    for name in ["../validation/reference/single_cylinder_4t_si", "single_cylinder_4t_si_ducts", "single_cylinder_4t_si_2v", "single_cylinder_4t_si_carb", "single_cylinder_4t_diesel", "single_cylinder_2t_125_gp", "inline4_4t_si", "inline4_4t_si_turbo", "v8_4t_si", "v12_4t_si", "inline2_4t_si", "inline3_4t_si", "inline6_4t_si", "v2_4t_si", "v6_4t_si", "flat2_4t_si", "flat4_4t_si"] {
        let c0 = preset(name);
        for n in 1..=16 {
            let mut c = c0.clone();
            set(&mut c, "engine.cylinders", n as f64).unwrap_or_else(|e| panic!("{name} × {n}: {e}"));
            assert_eq!(c.cylinders.len(), n);
            if n % 2 == 1 {
                assert!(n == c0.cylinders.len() || c.arrangement == Arrangement::Inline);
            }
            let mut angles: Vec<f64> = c.cylinders.iter().map(|p| p.firing_angle).collect();
            angles.sort_by(f64::total_cmp);
            for (k, a) in angles.iter().enumerate() {
                // Left as it is, an engine keeps its own crankshaft (the V-twin fires unevenly).
                assert!(n == c0.cylinders.len() || (a - k as f64 * c.cycle_angle() / n as f64).abs() < 1e-9, "{name} × {n}: uneven firing");
            }
            if let Some(d) = &c.ducts {
                d.validate(n).unwrap();
            }
            for s in registry(&c) {
                let v = get(&c, &s.id).unwrap_or_else(|| panic!("{name} × {n}: {}", s.id));
                assert!(v.is_finite());
            }
            if n == c0.cylinders.len() {
                assert_eq!(c.ducts, c0.ducts, "{name}: nothing to change");
            }
        }
    }
}

#[test]
fn shared_ducts_follow_the_cylinders_and_come_back() {
    let c0 = preset("inline4_4t_si");
    let d0 = |id: &str| get(&c0, id).unwrap();
    let mut c = c0.clone();
    set(&mut c, "engine.cylinders", 8.0).unwrap();
    // Twice the cylinders: twice the area, twice the volume; the ducts of a cylinder keep their size.
    assert!((get(&c, "pipe.front_pipe.diameter").unwrap() / d0("pipe.front_pipe.diameter") - 2f64.sqrt()).abs() < 1e-9);
    assert!((get(&c, "volume.plenum.volume").unwrap() / d0("volume.plenum.volume") - 2.0).abs() < 1e-9);
    assert_eq!(get(&c, "pipe.runner8.diameter"), Some(d0("pipe.runner1.diameter")));
    // Six: 1-2-3 and 4-5-6 on the two branches (order 1-5-3-6-2-4).
    set(&mut c, "engine.cylinders", 6.0).unwrap();
    let d = c.ducts.as_ref().unwrap();
    let branch = |k: usize| {
        let p = d.port(&format!("primary{k}:right"), "").unwrap();
        d.links.iter().find_map(|l| if let sim_core::engine::ducts::DuctLink::Volume { volume, port, .. } = l { (*port == p).then_some(*volume) } else { None }).unwrap()
    };
    assert!(branch(1) == branch(2) && branch(2) == branch(3) && branch(4) == branch(5) && branch(5) == branch(6) && branch(1) != branch(4));
    set(&mut c, "engine.cylinders", 4.0).unwrap();
    let (a, b) = (c.ducts.as_ref().unwrap(), c0.ducts.as_ref().unwrap());
    assert_eq!((a.pipes.len(), a.volumes.len(), a.links.len()), (b.pipes.len(), b.volumes.len(), b.links.len()));
    for p in &b.pipes {
        let q = a.pipes.iter().find(|q| q.name == p.name).unwrap_or_else(|| panic!("{} is missing", p.name));
        assert!((q.d_left - p.d_left).abs() < 1e-9 && (q.d_right - p.d_right).abs() < 1e-9, "{}", p.name);
    }
    // One bank of a V8 goes with its cylinders.
    let mut one = preset("v8_4t_si");
    set(&mut one, "engine.cylinders", 1.0).unwrap();
    let d = one.ducts.as_ref().unwrap();
    assert_eq!(d.links.iter().filter(|l| matches!(l, sim_core::engine::ducts::DuctLink::Open { .. })).count(), 2);
    assert!(!d.pipes.iter().any(|p| p.name == "tailpipe1"));
}

#[test]
fn engines_run_with_other_cylinder_counts() {
    each(&[("single_cylinder_4t_si_ducts", 4), ("single_cylinder_4t_si_carb", 2), ("single_cylinder_4t_diesel", 3), ("single_cylinder_2t_125_gp", 2), ("inline4_4t_si", 1), ("inline4_4t_si", 3), ("inline4_4t_si", 6), ("inline4_4t_si_turbo", 2), ("v8_4t_si", 6)], |&(name, n)| {
        let c0 = preset(name);
        let mut c = c0.clone();
        set(&mut c, "engine.cylinders", n as f64).unwrap();
        // The carburettor two-stroke takes longer to settle.
        let (rpm, cycles) = if name.contains("2t") { (9000.0, 40.0) } else { (3000.0, 8.0) };
        let ((phi0, imep0), (phi, imep)) = (last(&run(&c0, rpm, cycles)), last(&run(&c, rpm, cycles)));
        println!("{name} × {n}: φ {phi0:.3} → {phi:.3}, IMEP {imep0:.2} → {imep:.2} bar");
        assert!(imep > 0.6 * imep0 && imep < 1.5 * imep0, "{name} × {n}: {imep} vs {imep0} bar");
    });
}

#[test]
fn fuels_and_fuel_systems_run_at_the_right_mixture() {
    // (preset, fuel, fuel system)
    let mut cases = Vec::new();
    for f in 0..6 {
        cases.push(("inline4_4t_si", f, None));
    }
    for k in 0..4 {
        cases.push(("inline4_4t_si", 0, Some(k)));
        // (its own carburettor is left as it is)
        if k != 3 {
            cases.push(("single_cylinder_4t_si_carb", 0, Some(k)));
        }
    }
    cases.extend([("inline4_4t_si", 1, Some(3)), ("inline4_4t_si_turbo", 1, Some(2)), ("inline4_4t_si_turbo", 4, None), ("single_cylinder_4t_diesel", 0, None), ("single_cylinder_2t_125_gp", 2, Some(1)), ("../validation/reference/single_cylinder_4t_si", 1, Some(2))]);
    each(&cases, |&(name, fuel, kind)| {
        let mut c = preset(name);
        set(&mut c, "mixture.fuel", fuel as f64).unwrap();
        if let Some(k) = kind {
            set(&mut c, "fuel_system.type", k as f64).unwrap();
            assert_eq!(get(&c, "fuel_system.type"), Some(k as f64));
        }
        assert_eq!(get(&c, "mixture.fuel"), Some(fuel as f64));
        // A carburettor is right at the speed it was jetted for; the scavenging of the two-stroke settles slowly.
        let (rpm, cycles) = if name.contains("2t") { (9000.0, 30.0) } else if kind == Some(3) { (0.5 * c.rev_limit * 60.0 / TAU, 10.0) } else { (3000.0, 10.0) };
        let e = run(&c, rpm, cycles);
        let (phi, imep) = last(&e);
        println!("{name} fuel {fuel} system {kind:?}: φ {phi:.3}, IMEP {imep:.2} bar");
        assert!(imep > if name.contains("2t") { 4.0 } else { 7.0 }, "{name} fuel {fuel} system {kind:?}: IMEP {imep} bar");
        // Without ducts the charge pushed back before the intake valves close is lost, with its injected fuel (some 5 %).
        let (lo, hi) = if fuel == 4 { (0.3, 0.8) } else if c.ducts.is_none() { (0.93 * c.phi, 1.04 * c.phi) } else if kind == Some(3) { (0.88 * c.phi, 1.15 * c.phi) } else { (0.96 * c.phi, 1.04 * c.phi) };
        assert!((lo..=hi).contains(&phi), "{name} fuel {fuel} system {kind:?}: φ {phi}");
    });
}

#[test]
fn a_diesel_and_back_is_a_spark_ignition_engine_again() {
    let c0 = preset("inline4_4t_si");
    let mut c = c0.clone();
    set(&mut c, "mixture.fuel", 4.0).unwrap();
    assert!(set(&mut c.clone(), "fuel_system.type", 1.0).is_err(), "a diesel keeps its injection");
    assert!(c.layout.plugs.is_empty() && c.kin.compression_ratio > 17.0);
    set(&mut c, "mixture.fuel", 0.0).unwrap();
    assert_eq!((c.combustion, c.kin.compression_ratio, c.advance, c.rev_limit), (c0.combustion, 10.5, c0.advance, c0.rev_limit));
    assert_eq!((c.layout.plugs.len(), &c.ducts), (1, &c0.ducts));
}

#[test]
fn crank_phasing_and_firing_order() {
    let deg = |c: &EngineConfig| c.cylinders.iter().map(|p| p.firing_angle.to_degrees().round() as i64).collect::<Vec<_>>();
    let phase = |c: &EngineConfig| (2..=c.cylinders.len()).map(|k| get(c, &format!("crank.{k}")).unwrap().to_degrees().round() as i64).collect::<Vec<_>>();
    // Parallel twin: 360, 180, 270, then any phase.
    let mut c = preset("single_cylinder_4t_si_ducts");
    set(&mut c, "engine.cylinders", 2.0).unwrap();
    assert_eq!((deg(&c), phase(&c), get(&c, "engine.crank")), (vec![0, 360], vec![360], Some(0.0)));
    set(&mut c, "crank.2", 180f64.to_radians()).unwrap();
    assert_eq!((deg(&c), get(&c, "engine.crank")), (vec![0, 180], Some(1.0)));
    set(&mut c, "engine.crank", 2.0).unwrap();
    assert_eq!((deg(&c), phase(&c)), (vec![0, 270], vec![270]));
    set(&mut c, "crank.2", 275f64.to_radians()).unwrap();
    assert_eq!((deg(&c), get(&c, "engine.crank")), (vec![0, 275], Some(3.0)));
    // The other turn: same crankshaft, other sequence of intervals.
    set(&mut c, "firing.2", 635f64.to_radians()).unwrap();
    assert_eq!(phase(&c), [275]);
    // V-twin at 90° with a common pin: 450° then 270°; at 45°, 405° then 315°.
    set(&mut c, "engine.arrangement", 1.0).unwrap();
    set(&mut c, "engine.crank", 1.0).unwrap();
    assert_eq!((deg(&c), phase(&c)), (vec![0, 450], vec![360]));
    set(&mut c, "engine.bank_angle", 45f64.to_radians()).unwrap();
    assert_eq!((deg(&c), phase(&c)), (vec![0, 405], vec![360]));
    // Inline four: usual sequence and its mirror, then the cross-plane crank (pins every 90°).
    let mut c = preset("inline4_4t_si");
    assert_eq!((get(&c, "engine.crank"), phase(&c)), (Some(0.0), vec![180, 180, 360]));
    sim_core::engine::firing::set_sequence(&mut c, &[4, 3, 1, 2]).unwrap();
    assert_eq!((sim_core::engine::firing::sequence(&c), deg(&c)), (vec![1, 2, 4, 3], vec![0, 180, 540, 360]));
    assert!(sim_core::engine::firing::set_sequence(&mut c, &[1, 2, 2, 4]).is_err());
    set(&mut c, "engine.crank", 1.0).unwrap();
    assert_eq!((sim_core::engine::firing::sequence(&c), phase(&c)), (vec![1, 3, 2, 4], vec![90, 270, 180]));
    // V8: the shipped one has a cross-plane crank, which fires evenly with common pins at 90°.
    let mut c = preset("v8_4t_si");
    let last = registry(&c).iter().find(|s| s.id == "engine.crank").unwrap().max;
    assert_eq!(get(&c, "engine.crank"), Some(last - 1.0));
    let p = phase(&c);
    assert_eq!((p[0], p[1] == p[2], p[3] == p[4], p[5] == p[6]), (360, true, true, true), "{p:?}");
    assert_eq!(p.iter().collect::<std::collections::BTreeSet<_>>().len(), 4);
    let mut f = deg(&c);
    f.sort_unstable();
    assert_eq!(f, (0..8).map(|k| 90 * k).collect::<Vec<_>>());
    // The flat-plane one stays available, and back.
    let cross = deg(&c);
    set(&mut c, "engine.crank", 0.0).unwrap();
    let flat = phase(&c);
    assert!(flat.iter().all(|p| p % 180 == 0), "{flat:?}");
    set(&mut c, "engine.crank", last - 1.0).unwrap();
    assert_eq!(deg(&c), cross);
}

#[test]
fn uneven_twins_run() {
    each(&[0.0, 1.0, 2.0], |&k| {
        let mut c = preset("single_cylinder_4t_si_ducts");
        set(&mut c, "engine.cylinders", 2.0).unwrap();
        set(&mut c, "engine.crank", k).unwrap();
        let (phi, imep) = last(&run(&c, 3000.0, 10.0));
        println!("twin, crank {k}: φ {phi:.3}, IMEP {imep:.2} bar");
        assert!((phi - 1.0).abs() < 0.03 && (9.0..16.0).contains(&imep), "crank {k}: {phi} {imep}");
    });
}

#[test]
fn impossible_changes_are_refused_and_change_nothing() {
    for (name, id, v) in [("inline4_4t_si_turbo", "fuel_system.type", 3.0), ("../validation/reference/single_cylinder_4t_si", "fuel_system.type", 1.0), ("single_cylinder_2t_125_gp", "mixture.fuel", 4.0), ("single_cylinder_2t_125_gp", "fuel_system.type", 2.0), ("../validation/reference/single_cylinder_4t_si", "engine.arrangement", 1.0)] {
        let c0 = preset(name);
        let mut c = c0.clone();
        let e = set(&mut c, id, v).unwrap_err();
        assert!(!e.is_empty() && c.ducts == c0.ducts && c.fuel_system == c0.fuel_system && c.name == c0.name, "{name}: {e}");
    }
}
