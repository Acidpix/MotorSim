//! Several carburettors (architecture §40).

use sim_core::engine::{Engine, EngineConfig, conversion};
use sim_core::fuel::FuelSystemKind;
use sim_core::load::Load;

const PRESETS: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../../presets");

fn carburetted_four() -> EngineConfig {
    let mut c = EngineConfig::load(format!("{PRESETS}/inline4_4t_si.toml")).unwrap();
    conversion::set_fuel_system(&mut c, 3).unwrap();
    c
}

fn count(c: &EngineConfig) -> usize {
    match &c.fuel_system.kind {
        FuelSystemKind::Carburettor(list) => list.len(),
        _ => 0,
    }
}

/// Equivalence ratio of each carburettor, wide open at 3400 rpm.
fn ratios(c: &EngineConfig) -> Vec<f64> {
    let omega = 3400.0 * std::f64::consts::TAU / 60.0;
    let mut c = c.clone();
    c.throttle = 1.0;
    c.cyclic_variability = 0.0;
    let mut e = Engine::new(c, omega).unwrap();
    e.load = Load::ImposedSpeed { omega };
    e.warm_up(6).unwrap();
    let fed: Vec<u64> = e.geometry().carburettors.iter().map(|k| k.cylinders).collect();
    let cycle = (4.0 * std::f64::consts::PI / omega / e.dt()).round() as usize;
    let before: Vec<f64> = (0..fed.len()).map(|k| e.carburettor_fuel(k)).collect();
    for _ in 0..3 * cycle {
        e.step().unwrap();
    }
    let n = e.n_cylinders();
    fed.iter()
        .enumerate()
        .map(|(k, mask)| {
            let air: f64 = (0..n).filter(|c| mask >> c & 1 == 1).map(|c| e.cylinder_air(c)).sum();
            (e.carburettor_fuel(k) - before[k]) / 3.0 / air * e.gas.afr_st
        })
        .collect()
}

#[test]
fn one_carburettor_per_cylinder_and_back() {
    let single = carburetted_four();
    assert_eq!(count(&single), 1);
    let mut c = single.clone();
    conversion::set_throttle_layout(&mut c, true).unwrap();
    assert_eq!(count(&c), 4);
    let phi = ratios(&c);
    println!("four carburettors: {phi:.2?}, one: {:.2?}", ratios(&single));
    assert!(phi.iter().all(|x| (x / c.phi - 1.0).abs() < 0.12), "{phi:?}");
    // Each feeds its own cylinder.
    let mut e = Engine::new(c.clone(), 300.0).unwrap();
    let fed: Vec<u64> = e.geometry().carburettors.iter().map(|k| k.cylinders).collect();
    assert_eq!(fed.iter().fold(0, |a, b| a | b), 0b1111);
    assert!(fed.iter().all(|m| m.count_ones() == 1), "{fed:?}");
    e.step().unwrap();
    // Six cylinders, six carburettors.
    let mut six = c.clone();
    let arrangement = six.arrangement;
    conversion::set_cylinders(&mut six, 6, arrangement).unwrap();
    assert_eq!(count(&six), 6);
    conversion::set_throttle_layout(&mut c, false).unwrap();
    assert_eq!(count(&c), 1);
    conversion::set_fuel_system(&mut six, 1).unwrap();
    assert!(six.ducts.as_ref().unwrap().pipes.iter().all(|p| !p.name.starts_with("carburettor")));
}

/// An engine saved when there was only one carburettor still opens.
#[test]
fn a_single_saved_carburettor_still_opens() {
    let c = EngineConfig::load(format!("{PRESETS}/single_cylinder_4t_si_carb.toml")).unwrap();
    let new = c.to_saved().unwrap();
    assert!(new.contains("[[saved_engine.fuel_system.kind.Carburettor]]"), "{new}");
    let old = new.replace("[[saved_engine.fuel_system.kind.Carburettor]]", "[saved_engine.fuel_system.kind.Carburettor]");
    let back = EngineConfig::from_toml(&old).unwrap();
    assert_eq!(format!("{back:?}"), format!("{c:?}"));
}

/// An engine with a throttle per bank takes a carburettor on each.
#[test]
fn a_v8_takes_one_carburettor_per_bank() {
    let mut c = EngineConfig::load(format!("{PRESETS}/v8_4t_si.toml")).unwrap();
    conversion::set_fuel_system(&mut c, 3).unwrap();
    assert_eq!(count(&c), 2);
    let phi = ratios(&c);
    println!("v8 twin carburettors: {phi:.2?}");
    assert!(phi.iter().all(|x| (x / c.phi - 1.0).abs() < 0.15), "{phi:?}");
}
