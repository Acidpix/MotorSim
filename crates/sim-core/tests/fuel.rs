//! Milestone 6: fuel systems, misfires and combustion in the ducts.

use sim_core::engine::{Engine, EngineConfig};
use sim_core::units::AngularVelocity;

fn preset(name: &str) -> EngineConfig {
    EngineConfig::load(format!("{}/../../presets/{name}", env!("CARGO_MANIFEST_DIR"))).unwrap()
}

fn rpm(v: f64) -> f64 {
    AngularVelocity::from_rpm(v).0
}

/// Mass and energy of the whole system minus what entered through the open ends and the fuel
/// system (see `ducted_engine_conserves_mass_and_energy` in `ducts.rs`), with a scale.
fn balance(e: &Engine) -> (f64, f64, f64) {
    let d = e.ducts.as_ref().unwrap();
    let net = &e.walls.net;
    let t = e.totals();
    let cyl_m: f64 = (0..e.n_cylinders()).map(|c| e.cylinder_state(c).mass()).sum();
    let cyl_u: f64 = (0..e.n_cylinders()).map(|c| e.cylinder_state(c).u).sum();
    let mass = cyl_m + d.gas_mass() - d.boundary_mass.iter().sum::<f64>();
    let energy = cyl_u + d.gas_energy() + net.stored_energy() + net.energy_to_boundaries() + net.pending_deposits() + d.wall_side_energy()
        - d.boundary_energy
        + t.work
        - t.friction
        + t.chemical_loss;
    (mass, energy, cyl_u.abs() + d.gas_energy().abs() + net.stored_energy().abs() + d.wall_side_energy().abs())
}

/// Carburettor with a spark so late that the flame leaves through the exhaust valves: fuel burns
/// in the ducts, and mass and energy stay conserved to round-off (the fuel delivered by the jets is
/// counted at the absolute enthalpy of the liquid).
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn carburettor_with_afterfire_conserves_mass_and_energy() {
    let mut cfg = preset("single_cylinder_4t_si_carb.toml");
    cfg.advance = (-30f64).to_radians();
    let mut e = Engine::new(cfg, rpm(4000.0)).unwrap();
    e.run_cycles(2).unwrap();
    let (m0, e0, scale) = balance(&e);
    let burned0 = e.ducts.as_ref().unwrap().burned_fuel();
    e.run_cycles(3).unwrap();
    let (m1, e1, _) = balance(&e);
    let burned = e.ducts.as_ref().unwrap().burned_fuel();
    assert!(burned[1] - burned0[1] > 1e-6, "no afterfire: {burned:?}");
    assert!((m1 - m0).abs() < 1e-11 * m0.abs().max(1e-3), "mass drift {}", m1 - m0);
    assert!((e1 - e0).abs() < 1e-12 * scale, "energy drift {} J (scale {scale})", e1 - e0);
}

/// Direct injection (ducted inline-4 with the injectors moved into the chambers): conservation with
/// the fuel injected into the cylinders, and the control unit reaches its target richness.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn direct_injection_conserves_and_reaches_the_target() {
    let mut cfg = preset("inline4_4t_si.toml");
    let fs = &mut cfg.fuel_system;
    fs.kind = sim_core::fuel::FuelSystemKind::DirectInjection;
    fs.rail_pressure = 100e5;
    fs.injector.dp_rated = 100e5;
    fs.injector.static_flow = 1200e-6 / 60.0 * cfg.fuel.rho_liquid;
    fs.start_of_injection = 420f64.to_radians();
    let mut e = Engine::new(cfg, rpm(3000.0)).unwrap();
    e.run_cycles(2).unwrap();
    let (m0, e0, scale) = balance(&e);
    let r = e.run_cycles(2).unwrap().unwrap();
    let (m1, e1, _) = balance(&e);
    assert!((m1 - m0).abs() < 1e-11 * m0.abs().max(1e-3), "mass drift {}", m1 - m0);
    assert!((e1 - e0).abs() < 1e-12 * scale, "energy drift {} J (scale {scale})", e1 - e0);
    let phi = r.fuel_mass / r.air_mass * e.gas.afr_st;
    assert!((phi - 1.0).abs() < 0.02, "phi {phi}");
}

/// Port injection: the control unit holds the target richness at steady state, and the charge is
/// cooled by the evaporation of the liquid fuel (higher volumetric efficiency than the premixed
/// vapour charge).
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn port_injection_holds_the_target_and_cools_the_charge() {
    let pfi = preset("inline4_4t_si.toml");
    let mut premixed = pfi.clone();
    premixed.fuel_system = sim_core::fuel::FuelSystem::premixed(premixed.ambient_temperature);
    let run = |cfg: EngineConfig| {
        let mut e = Engine::new(cfg, rpm(4000.0)).unwrap();
        e.warm_up(2).unwrap();
        (e.run_cycles(4).unwrap().unwrap(), e.gas.afr_st)
    };
    let ((a, afr), (b, _)) = (run(pfi), run(premixed));
    let phi = a.fuel_mass / a.air_mass * afr;
    assert!((phi - 1.0).abs() < 0.05, "phi {phi}");
    assert!(a.volumetric_efficiency > b.volumetric_efficiency, "VE {} vs {}", a.volumetric_efficiency, b.volumetric_efficiency);
    assert_eq!(a.misfires, 0);
}

/// A charge leaner than the flammability limit is not lit: misfires, negative work, and the unburned
/// charge leaves through the exhaust.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn too_lean_a_carburettor_misfires() {
    let mut cfg = preset("single_cylinder_4t_si_carb.toml");
    if let sim_core::fuel::FuelSystemKind::Carburettor(list) = &mut cfg.fuel_system.kind {
        let k = &mut list[0];
        k.main_jet = 0.8e-3;
    }
    let mut e = Engine::new(cfg, rpm(4000.0)).unwrap();
    e.warm_up(2).unwrap();
    let r = e.run_cycles(3).unwrap().unwrap();
    assert_eq!(r.misfires, 1);
    assert!(r.imep < 0.0);
}
