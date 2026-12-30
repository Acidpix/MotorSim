//! Control unit (architecture §36): maps, lambda sensors, correction and learning on whole engines.

use sim_core::ecu::{LambdaSensor, LoadAxis, LoopStatus};
use sim_core::engine::{Engine, EngineConfig};
use sim_core::load::Load;
use sim_core::units::AngularVelocity;

fn preset(name: &str) -> EngineConfig {
    EngineConfig::load(format!("{}/../../presets/{name}.toml", env!("CARGO_MANIFEST_DIR"))).unwrap()
}

fn rpm(v: f64) -> f64 {
    AngularVelocity::from_rpm(v).0
}

/// Inline four at `speed` and `throttle` with the unit on, λ = 1 everywhere and a map to correct (the shipped one is
/// right).
fn four(speed: f64, throttle: f64) -> Engine {
    let mut cfg = preset("inline4_4t_si");
    cfg.throttle = throttle;
    cfg.cyclic_variability = 0.0;
    cfg.ecu.enabled = true;
    // The volumetric efficiency goes from 0.45 to 1.1: a constant needs more correction than the default limit.
    cfg.ecu.limit = 0.4;
    cfg.ecu.ve.values_mut().fill(0.85);
    cfg.threads = 1;
    cfg.ecu.lambda.values_mut().fill(1.0);
    Engine::new(cfg, rpm(speed)).unwrap()
}

fn run(e: &mut Engine, seconds: f64) {
    let end = e.time() + seconds;
    while e.time() < end {
        e.step().unwrap();
    }
}

/// λ really inducted over the last cycle.
fn inducted(e: &Engine) -> f64 {
    let c = e.last_cycle.as_ref().unwrap();
    c.air_mass / c.fuel_mass / e.gas.afr_st
}

/// A constant volumetric efficiency is wrong by tens of percent: the loop brings λ to its target at
/// several speeds and loads and stays there.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn the_loop_corrects_a_wrong_map() {
    let cases = [(1500.0, 0.10), (2500.0, 0.2), (3000.0, 1.0), (6000.0, 1.0)];
    std::thread::scope(|s| {
        for (speed, throttle) in cases {
            s.spawn(move || {
                let mut e = four(speed, throttle);
                e.cfg.ecu.learning = false;
                run(&mut e, 0.3);
                let (mut lo, mut hi) = (f64::MAX, f64::MIN);
                run(&mut e, 60.0 * 60.0 / speed + 1.0);
                for _ in 0..12 {
                    e.run_cycles(1).unwrap();
                    lo = lo.min(inducted(&e));
                    hi = hi.max(inducted(&e));
                }
                let b = &e.ecu.banks[0];
                println!("{speed} rpm, throttle {throttle}: λ {lo:.4}..{hi:.4}, sensor {:.4}, correction {:+.3}, p {:.1} kPa", b.lambda, b.correction, e.ecu.pressure / 1e3);
                assert_eq!(b.status, LoopStatus::Active);
                assert!((lo - 1.0).abs() < 0.01 && (hi - 1.0).abs() < 0.01, "{speed} rpm: {lo}..{hi}");
            });
        }
    });
}

/// The unit is told an injector flow 10 % too high: the loop adds the fuel that is missing, learns it, and
/// the map plus what it learned are right without any correction.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn an_injector_error_is_corrected_then_learned() {
    let mut e = four(3000.0, 1.0);
    e.cfg.ecu.injector_error = 0.9;
    e.cfg.ecu.learning_rate = 4.0;
    run(&mut e, 6.0);
    let (w, l) = (e.omega(), e.ecu.load(&e.cfg.ecu));
    let learned = e.ecu.learned.at(w, l);
    println!("learned {learned:+.3}, correction {:+.3}, λ {:.4}", e.ecu.banks[0].correction, inducted(&e));
    assert!(learned > 0.15, "{learned}");
    assert!(e.ecu.banks[0].correction.abs() < 0.02);
    // Loop off: the learned map alone keeps the target.
    e.cfg.ecu.closed_loop = false;
    e.run_cycles(10).unwrap();
    assert_eq!(e.ecu.banks[0].status, LoopStatus::Off);
    assert!((inducted(&e) - 1.0).abs() < 0.02, "{}", inducted(&e));
    // Elsewhere nothing was learned.
    assert_eq!(e.ecu.learned.at(rpm(6500.0), 30e3), 0.0);
}

/// Released throttle above the cut-off speed: no fuel, the loop waits, keeps its correction, and starts again
/// once burned gas is back at the sensor.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn the_loop_waits_during_a_fuel_cut() {
    let mut e = four(3000.0, 0.4);
    e.cfg.ecu.learning = false;
    run(&mut e, 2.0);
    let before = e.ecu.banks[0].correction;
    e.ducts.as_mut().unwrap().throttle = 0.0;
    run(&mut e, 0.5);
    let b = &e.ecu.banks[0];
    assert_eq!(b.status, LoopStatus::FuelCut);
    assert!(b.lambda > 3.0, "air at the sensor: {}", b.lambda);
    assert!((b.correction - before).abs() < 0.02);
    e.ducts.as_mut().unwrap().throttle = 0.4;
    run(&mut e, 0.1);
    assert_ne!(e.ecu.banks[0].status, LoopStatus::Active, "the air of the cut is still there");
    run(&mut e, 2.0);
    assert_eq!(e.ecu.banks[0].status, LoopStatus::Active);
    assert!((e.ecu.banks[0].correction - before).abs() < 0.03, "{} then {}", before, e.ecu.banks[0].correction);
}

/// A cold sensor and a stopped engine keep the loop open.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn a_cold_sensor_keeps_the_loop_open() {
    let mut cfg = preset("inline4_4t_si");
    cfg.ecu.enabled = true;
    cfg.ecu.sensor_heating = 0.5;
    cfg.thermal_start = sim_core::engine::config::ThermalStart::Cold;
    let mut e = Engine::new(cfg, rpm(3000.0)).unwrap();
    run(&mut e, 0.4);
    assert_eq!(e.ecu.banks[0].status, LoopStatus::SensorCold);
    assert_eq!(e.ecu.banks[0].correction, 0.0);
    run(&mut e, 0.4);
    assert_eq!(e.ecu.banks[0].status, LoopStatus::Active);
    e.load = Load::ImposedSpeed { omega: rpm(200.0) };
    run(&mut e, 0.1);
    assert_eq!(e.ecu.banks[0].status, LoopStatus::Cranking);
}

/// A switching sensor swings around λ = 1, with the mean at the target; it cannot hold a rich target.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn a_switching_sensor_swings_around_stoichiometry() {
    let mut e = four(3000.0, 0.4);
    e.cfg.ecu.sensor = LambdaSensor::Switching;
    e.cfg.ecu.learning = false;
    // It starts 8 % away and only moves by small steps.
    run(&mut e, 12.0);
    let (mut sum, mut lo, mut hi, n) = (0.0, f64::MAX, f64::MIN, 100);
    for _ in 0..n {
        e.run_cycles(1).unwrap();
        let v = e.ecu.banks[0].lambda;
        (sum, lo, hi) = (sum + v, lo.min(v), hi.max(v));
    }
    println!("mean {:.4}, {lo:.4}..{hi:.4}", sum / n as f64);
    assert!((sum / n as f64 - 1.0).abs() < 0.006 && lo > 0.96 && hi < 1.04);
    assert!(hi - lo > 0.004, "it has to swing");
    e.cfg.ecu.lambda.values_mut().fill(0.88);
    e.run_cycles(20).unwrap();
    assert_eq!(e.ecu.banks[0].status, LoopStatus::OutOfRange);
    assert_eq!(e.ecu.banks[0].correction, 0.0);
}

/// A step of the target reaches the sensor after the gas has travelled there: the 1D ducts make the delay,
/// close to the volume of the exhaust line over its flow, and the estimate of the unit is of that order.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn the_transport_delay_comes_from_the_ducts() {
    let mut e = four(3000.0, 1.0);
    e.cfg.ecu.closed_loop = false;
    run(&mut e, 0.6);
    let (l0, t0) = (e.ecu.banks[0].lambda, e.time());
    e.cfg.ecu.lambda.values_mut().fill(0.8);
    let mut t10 = None;
    while e.time() < t0 + 1.0 {
        e.step().unwrap();
        if t10.is_none() && e.ecu.banks[0].lambda < l0 - 0.1 * (l0 * 0.2) {
            t10 = Some(e.time() - t0);
        }
    }
    let t10 = t10.expect("the step reaches the sensor");
    let c = e.last_cycle.as_ref().unwrap();
    let flow = (c.air_mass + c.fuel_mass) / (2.0 * std::f64::consts::TAU / e.omega());
    let d = e.ducts.as_ref().unwrap();
    let tap = &e.ecu.banks[0].tap;
    let q = &d.pipes[tap.pipe];
    let transport = tap.volume * q.cell(q.n_cells() / 2).rho / flow;
    println!("first change after {:.0} ms, transport {:.0} ms, λ {l0:.3} -> {:.3}", t10 * 1e3, transport * 1e3, e.ecu.banks[0].lambda);
    // One cycle (40 ms) between the injection and the exhaust valve, then the line.
    assert!(t10 > 0.5 * transport + 0.02 && t10 < 1.5 * transport + 0.10);
    assert!((e.ecu.banks[0].lambda / l0 - 0.8).abs() < 0.01);
}

/// Every cycle sparks once while the advance map changes under the engine, and the pressure peak follows it.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn the_advance_map_moves_the_spark_without_losing_one() {
    let mut e = four(3000.0, 0.6);
    let peak = |e: &mut Engine, deg: f64| {
        e.cfg.ecu.advance.values_mut().fill(deg.to_radians());
        e.run_cycles(4).unwrap();
        assert!((e.spark_advance().to_degrees() - deg).abs() < 1e-9);
        (e.last_cycle.as_ref().unwrap().p_max, e.last_cycle.as_ref().unwrap().imep)
    };
    let (early, late) = (peak(&mut e, 30.0), peak(&mut e, 5.0));
    assert!(early.0 > 1.2 * late.0, "{early:?} {late:?}");
    // The map jumps at arbitrary instants: no cycle without combustion.
    for k in 0..60 {
        e.cfg.ecu.advance.values_mut().fill(if k % 2 == 0 { 35f64 } else { 8.0 }.to_radians());
        run(&mut e, 0.0137);
        let c = e.last_cycle.as_ref().unwrap();
        assert!(c.imep > 0.6 * late.1 && c.misfires == 0, "cycle lost: imep {}", c.imep);
        assert!(c.cylinders.iter().all(|c| c.imep > 0.4 * late.1), "a cylinder did not fire");
    }
}

/// Throttle axis, preset round trip, and an engine without injectors that only uses the ignition map.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn maps_are_saved_and_the_ignition_map_works_without_injectors() {
    let mut cfg = preset("inline4_4t_si");
    cfg.ecu = sim_core::ecu::EcuConfig::estimate(&cfg, LoadAxis::Throttle);
    cfg.ecu.enabled = true;
    cfg.ecu.ve.values_mut()[5] = 0.777;
    cfg.ecu.sensor = LambdaSensor::Switching;
    cfg.ecu.sensor_pipes = vec!["secondary14".into()];
    let table = sim_core::preset::Table::parse(&cfg.ecu.to_toml()).unwrap();
    let back = sim_core::ecu::EcuConfig::from_table(&table, &cfg).unwrap();
    assert_eq!((back.load_axis, back.sensor, &back.sensor_pipes, back.enabled), (cfg.ecu.load_axis, cfg.ecu.sensor, &cfg.ecu.sensor_pipes, true));
    for (a, b) in back.ve.values().iter().zip(cfg.ecu.ve.values()).chain(back.advance.values().iter().zip(cfg.ecu.advance.values())).chain(back.lambda.values().iter().zip(cfg.ecu.lambda.values())) {
        assert!((a - b).abs() < 1e-3);
    }
    let mut v8 = preset("v8_4t_si");
    v8.ecu.enabled = true;
    v8.ecu.advance.values_mut().fill(12f64.to_radians());
    let mut e = Engine::new(v8, rpm(3000.0)).unwrap();
    e.run_cycles(3).unwrap();
    assert!((e.spark_advance().to_degrees() - 12.0).abs() < 1e-9);
    assert_eq!(e.ecu.banks.len(), 2);
    assert!(e.ecu.banks.iter().all(|b| b.status == LoopStatus::Off));
}

/// Mass and energy stay conserved with the unit driving the engine through a fuel cut.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn the_unit_conserves_mass_and_energy() {
    let balance = |e: &Engine| {
        let d = e.ducts.as_ref().unwrap();
        let (net, t) = (&e.walls.net, e.totals());
        let m: f64 = (0..e.n_cylinders()).map(|c| e.cylinder_state(c).mass()).sum::<f64>() + d.gas_mass() - d.boundary_mass.iter().sum::<f64>();
        let u: f64 = (0..e.n_cylinders()).map(|c| e.cylinder_state(c).u).sum::<f64>() + d.gas_energy() + net.stored_energy() + net.energy_to_boundaries() + net.pending_deposits() + d.wall_side_energy() - d.boundary_energy + t.work - t.friction + t.chemical_loss;
        (m, u, net.stored_energy().abs() + d.gas_energy().abs() + d.wall_side_energy().abs())
    };
    let mut e = four(3000.0, 0.5);
    e.run_cycles(2).unwrap();
    let a = balance(&e);
    e.run_cycles(3).unwrap();
    e.ducts.as_mut().unwrap().throttle = 0.0;
    e.run_cycles(3).unwrap();
    let b = balance(&e);
    assert!((b.0 - a.0).abs() < 1e-11 * a.0.abs().max(1e-3) && (b.1 - a.1).abs() < 1e-11 * a.2, "{a:?} {b:?}");
}

/// Engines with a premixed charge run on converted injectors and the loop holds them; the others say why not.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn premixed_engines_are_converted_to_injection() {
    use sim_core::ecu::{NoConversion, convert_to_injection};
    std::thread::scope(|s| {
        for (name, speed) in [("single_cylinder_4t_si_ducts", 3000.0), ("single_cylinder_2t_125_gp", 9000.0), ("v8_4t_si", 3000.0), ("v12_4t_si", 3000.0)] {
            s.spawn(move || {
                let mut cfg = preset(name);
                cfg.cyclic_variability = 0.0;
                // The two-stroke comes with a carburettor: back to a premixed charge first.
                sim_core::params::set(&mut cfg, "fuel_system.type", 0.0).unwrap();
                convert_to_injection(&mut cfg).unwrap();
                cfg.ecu.enabled = true;
                cfg.ecu.lambda.values_mut().fill(0.95);
                let mut e = Engine::new(cfg, rpm(speed)).unwrap();
                run(&mut e, 90.0 * 60.0 / speed + 0.6);
                let s = e.snapshot().ecu.unwrap();
                for b in &s.banks {
                    println!("{name}: λ {:.3} for {:.3}, correction {:+.3}, {:?}, injectors {:.0} %, imep {:.2} bar", b.lambda, b.target, b.correction, b.status, s.injection.1 * 100.0, e.last_cycle.as_ref().unwrap().imep / 1e5);
                    assert_eq!(b.status, LoopStatus::Active, "{name}");
                    assert!((b.lambda / b.target - 1.0).abs() < 0.03 || b.correction.abs() > 0.24, "{name}: {}", b.lambda);
                }
                assert!(e.last_cycle.as_ref().unwrap().imep > 3e5, "{name}");
            });
        }
    });
    let refused = |n: &str| convert_to_injection(&mut preset(n)).unwrap_err();
    assert_eq!(refused("single_cylinder_4t_diesel"), NoConversion::NotSpark);
    assert_eq!(refused("single_cylinder_4t_si_carb"), NoConversion::Carburettor);
    assert_eq!(refused("../validation/reference/single_cylinder_4t_si"), NoConversion::NoDucts);
    assert_eq!(refused("inline4_4t_si"), NoConversion::Injected);
}

/// The maps shipped with the presets: off by default, and right with the loop off (λ and no knock) at settled points.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn shipped_maps_are_calibrated() {
    std::thread::scope(|s| {
        for (name, speed, throttle) in [("inline4_4t_si", 3200.0, 1.0), ("inline4_4t_si", 2000.0, 0.12), ("inline4_4t_si", 5000.0, 0.4), ("inline4_4t_si_turbo", 3200.0, 1.0), ("inline4_4t_si_turbo", 5000.0, 0.3)] {
            s.spawn(move || {
                let mut cfg = preset(name);
                assert!(!cfg.ecu.enabled);
                cfg.ecu.enabled = true;
                cfg.ecu.closed_loop = false;
                cfg.cyclic_variability = 0.0;
                cfg.throttle = throttle;
                // Lighter shaft: the same equilibrium, sooner.
                cfg.ducts.as_mut().unwrap().turbos.iter_mut().for_each(|t| t.inertia /= 15.0);
                let mut e = Engine::new(cfg, rpm(speed)).unwrap();
                e.warm_up(2).unwrap();
                e.run_cycles(35).unwrap();
                let target = e.cfg.ecu.lambda.at(e.omega(), e.ecu.load(&e.cfg.ecu));
                let off = inducted(&e) / target - 1.0;
                let knock = e.last_cycle.as_ref().unwrap().knock_angle;
                println!("{name} {speed} rpm, throttle {throttle}, {:.0} kPa: λ {:+.1} % off, advance {:.1}°, knock {knock:?}", e.ecu.pressure / 1e3, off * 100.0, e.spark_advance().to_degrees());
                assert!(off.abs() < 0.03, "{name} at {speed} rpm: {off}");
                assert!(knock.is_none(), "{name} at {speed} rpm knocks");
            });
        }
    });
}
