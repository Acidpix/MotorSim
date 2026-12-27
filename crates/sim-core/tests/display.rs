//! What the 3D view reads of the engine: motion of the charge, flow through the valves, injector openings.

use sim_core::engine::{Engine, EngineConfig};

fn engine(path: &str, rpm: f64) -> Engine {
    Engine::new(EngineConfig::load(format!("{}/../../{path}", env!("CARGO_MANIFEST_DIR"))).unwrap(), rpm * std::f64::consts::TAU / 60.0).unwrap()
}

/// The openings shown hold all the fuel delivered, last as long as the pulses, and the pilot is one of them.
#[test]
fn shown_injections_are_the_delivered_ones() {
    for (path, pilot) in [("presets/single_cylinder_4t_diesel.toml", true), ("presets/single_cylinder_4t_diesel.toml", false), ("validation/epa_inline4_2.0l_di/engine.toml", false), ("presets/inline4_4t_si.toml", false)] {
        let mut cfg = EngineConfig::load(format!("{}/../../{path}", env!("CARGO_MANIFEST_DIR"))).unwrap();
        if pilot {
            cfg.fuel_system.pilot = Some((0.3, 1.5e-6));
        }
        let mut e = Engine::new(cfg, 200.0).unwrap();
        while e.cycles < 1 {
            e.step().unwrap();
        }
        let n = e.geometry().cylinders.len();
        // Openings by start time: the ring keeps the last four, read often enough to see them all.
        let mut seen = std::collections::BTreeMap::new();
        let before = e.fuel_delivered();
        let t0 = e.time();
        let read = |e: &Engine, seen: &mut std::collections::BTreeMap<(usize, u64), (f64, f64)>| {
            for c in 0..n {
                for s in e.cylinder_sample(c).sprays.iter().filter(|s| s.mass > 0.0) {
                    seen.insert((c, s.start.to_bits()), (s.mass, s.end - s.start));
                }
            }
        };
        read(&e, &mut seen);
        let old: f64 = seen.values().map(|v| v.0).sum();
        while e.cycles < 3 {
            for _ in 0..50 {
                e.step().unwrap();
            }
            read(&e, &mut seen);
        }
        let shown = seen.values().map(|v| v.0).sum::<f64>() - old;
        let delivered = e.fuel_delivered() - before;
        assert!(delivered > 0.0 && (shown / delivered - 1.0).abs() < 1e-9, "{path}: {shown} shown, {delivered} delivered");
        let of_first = seen.keys().filter(|k| k.0 == 0 && f64::from_bits(k.1) > t0).count();
        assert!((if pilot { 4 } else { 2 }..=if pilot { 6 } else { 3 }).contains(&of_first), "{path}: {of_first} openings");
        if !pilot {
            let width = e.injection_width(0) - e.cfg.fuel_system.injector.dead_time;
            let last = seen.iter().rfind(|k| k.0.0 == 0).unwrap().1.1;
            assert!((last / width - 1.0).abs() < 0.02, "{path}: open {last} s, pulse {width} s");
        }
    }
}

/// Gas goes in through the open intake valves and out through the exhaust ones; the vortices are those of the model.
#[test]
fn shown_flow_has_the_sign_of_the_stroke() {
    let mut e = engine("presets/inline4_4t_si.toml", 3000.0);
    while e.cycles < 2 {
        e.step().unwrap();
    }
    let (mut intake, mut exhaust) = (0.0f64, 0.0f64);
    while e.cycles < 3 {
        e.step().unwrap();
        let s = e.cylinder_sample(0);
        if (-280.0..-250.0).contains(&s.angle_atdc_deg) {
            intake = intake.max(s.valve_jets[0]);
            assert_eq!(s.valve_jets[1], 0.0, "exhaust valves are closed");
        }
        if (200.0..300.0).contains(&s.angle_atdc_deg) {
            exhaust = exhaust.min(s.valve_jets[1]);
        }
        let [swirl, ..] = e.charge_motion_of(0);
        assert!((s.swirl - swirl * e.omega()).abs() <= 1e-9 * s.swirl.abs().max(1.0));
        assert!(s.u_prime > 0.0 && s.nu_t > 0.0);
        if s.angle_atdc_deg.abs() > 100.0 && s.angle_atdc_deg < -100.0 {
            assert!(s.tumble >= 0.0, "the intake jets go to the exhaust side");
        }
    }
    assert!((20.0..400.0).contains(&intake), "{intake} m/s");
    assert!((-700.0..-20.0).contains(&exhaust), "{exhaust} m/s");
}
