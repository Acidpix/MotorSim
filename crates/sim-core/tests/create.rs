//! Every kind of new engine can be built, saved, and started by its starter.
use sim_core::engine::create::{Cycle, NewEngine};
use sim_core::engine::{Arrangement, Engine, EngineConfig, ThermalStart};

fn cases() -> Vec<NewEngine> {
    let v = Arrangement::V { bank_angle: std::f64::consts::FRAC_PI_2 };
    let base = NewEngine::default();
    let e = |cycle, cylinders, arrangement, bore: f64, stroke: f64, turbo, air_cooled| NewEngine { cycle, cylinders, arrangement, bore: bore * 1e-3, stroke: stroke * 1e-3, turbo, air_cooled };
    let i = Arrangement::Inline;
    vec![
        base,
        e(Cycle::Petrol, 1, i, 54.0, 54.0, false, true),
        e(Cycle::Petrol, 2, v, 100.0, 70.0, false, true),
        e(Cycle::Petrol, 8, v, 102.0, 92.0, false, false),
        e(Cycle::Petrol, 1, i, 140.0, 140.0, false, false),
        e(Cycle::Petrol, 1, i, 40.0, 30.0, false, false),
        e(Cycle::Petrol, 4, i, 86.0, 86.0, true, false),
        e(Cycle::Petrol, 1, i, 86.0, 86.0, true, false),
        e(Cycle::Petrol, 6, v, 82.0, 75.0, true, false),
        e(Cycle::Diesel, 1, i, 86.0, 86.0, false, false),
        e(Cycle::Diesel, 4, i, 81.0, 95.5, false, false),
        e(Cycle::Diesel, 4, i, 81.0, 95.5, true, false),
        e(Cycle::Diesel, 6, i, 120.0, 140.0, false, false),
        e(Cycle::TwoStroke, 1, i, 54.0, 54.0, false, false),
        e(Cycle::TwoStroke, 1, i, 86.0, 72.0, false, true),
        e(Cycle::TwoStroke, 2, i, 66.0, 60.0, false, false),
    ]
}

#[test]
fn a_new_engine_is_built_saved_and_starts() {
    let failed: Vec<String> = std::thread::scope(|s| {
        let runs: Vec<_> = cases()
            .into_iter()
            .map(|n| {
                s.spawn(move || {
                    let mut c = match n.build("new") {
                        Ok(c) => c,
                        Err(e) => return Some(format!("{n:?}: {e}")),
                    };
                    assert_eq!(c.cylinders.len(), n.cylinders);
                    let back = EngineConfig::from_toml(&c.to_saved().unwrap()).unwrap();
                    assert!((back.kin.bore.si() - n.bore).abs() < 1e-12);
                    (c.throttle, c.threads, c.thermal_start) = (0.0, 1, ThermalStart::Cold);
                    let mut e = match Engine::new(c, 0.0) {
                        Ok(e) => e,
                        Err(e) => return Some(format!("{n:?}: {e}")),
                    };
                    e.load = sim_core::load::Load::Free;
                    e.starter.engaged = true;
                    let rpm = std::f64::consts::TAU / 60.0;
                    let mut t = 0.0;
                    // A carburetted two-stroke stalls if the starter lets go at its first firing.
                    let release = if n.cycle == Cycle::TwoStroke { 1500.0 } else { 1000.0 };
                    while t < 7.0 {
                        if let Err(x) = e.step() {
                            return Some(format!("{n:?}: at {t:.2} s: {x}"));
                        }
                        t += e.dt();
                        if e.omega() > release * rpm {
                            e.starter.engaged = false;
                        }
                    }
                    let end = e.omega() / rpm;
                    println!("{n:?}: {end:.0} rpm");
                    (end < 650.0).then(|| format!("{n:?}: {end:.0} rpm after 7 s"))
                })
            })
            .collect();
        runs.into_iter().filter_map(|r| r.join().unwrap()).collect()
    });
    assert!(failed.is_empty(), "{}", failed.join("\n"));
}
