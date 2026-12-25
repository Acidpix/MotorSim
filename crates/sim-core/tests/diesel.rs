//! Milestone 8: compression-ignition (diesel) engines.

use sim_core::engine::{Engine, EngineConfig};
use sim_core::units::AngularVelocity;

fn preset() -> EngineConfig {
    EngineConfig::load(concat!(env!("CARGO_MANIFEST_DIR"), "/../../presets/single_cylinder_4t_diesel.toml")).unwrap()
}

fn rpm(v: f64) -> f64 {
    AngularVelocity::from_rpm(v).0
}

/// Whole system with the fuel injected into the cylinder: mass and energy conserved to round-off.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn diesel_conserves_mass_and_energy() {
    let mut e = Engine::new(preset(), rpm(2000.0)).unwrap();
    e.run_cycles(2).unwrap();
    let snap = |e: &Engine| {
        let d = e.ducts.as_ref().unwrap();
        let net = &e.walls.net;
        let t = e.totals();
        let st = e.cylinder_state(0);
        let mass = st.mass() + d.gas_mass() - d.boundary_mass.iter().sum::<f64>();
        let energy = st.u + d.gas_energy() + net.stored_energy() + net.energy_to_boundaries() + net.pending_deposits() + d.wall_side_energy()
            - d.boundary_energy
            + t.work
            - t.friction
            + t.chemical_loss;
        (mass, energy, st.u.abs() + d.gas_energy().abs() + net.stored_energy().abs() + d.wall_side_energy().abs())
    };
    let (m0, e0, scale) = snap(&e);
    e.run_cycles(3).unwrap();
    let (m1, e1, _) = snap(&e);
    assert!((m1 - m0).abs() < 1e-11 * m0, "mass drift {}", m1 - m0);
    assert!((e1 - e0).abs() < 1e-12 * scale, "energy drift {} J (scale {scale})", e1 - e0);
}

/// Full load at 2000 rpm within the ranges quoted for naturally aspirated DI diesels (architecture
/// §15, Heywood 1988: BMEP 7–9 bar, best BSFC 200–240 g/kWh, volumetric efficiency 0.85–0.95 for the
/// best engines), at the smoke limit, ignition delay of a few degrees.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn full_load_within_the_ranges_of_na_di_diesels() {
    let mut e = Engine::new(preset(), rpm(2000.0)).unwrap();
    e.warm_up(2).unwrap();
    let r = e.run_cycles(3).unwrap().unwrap();
    let phi = r.fuel_mass / r.air_mass * e.gas.afr_st;
    eprintln!("BMEP {:.2} bar, BSFC {:.0} g/kWh, phi {phi:.3}, VE {:.3}, p_max {:.0} bar", r.bmep / 1e5, r.bsfc, r.volumetric_efficiency, r.p_max / 1e5);
    assert!((7.0e5..=9.0e5).contains(&r.bmep), "BMEP {}", r.bmep);
    assert!((200.0..=240.0).contains(&r.bsfc), "BSFC {}", r.bsfc);
    assert!((phi - 1.0 / 1.45).abs() < 0.02, "phi {phi} (smoke limit λ = 1.45)");
    assert_eq!(r.misfires, 0);
}

/// A lower cetane number lengthens the ignition delay: combustion starts later (with the injection
/// at 3° BTDC the larger premixed charge then burns in the expansion, so the peak pressure falls).
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn lower_cetane_number_delays_combustion() {
    let run = |cn: f64| {
        let mut cfg = preset();
        cfg.diesel.cetane = cn;
        let mut e = Engine::new(cfg, rpm(2000.0)).unwrap();
        e.run_cycles(4).unwrap().unwrap()
    };
    let (hi, lo) = (run(60.0), run(35.0));
    eprintln!("p_max CN60 {:.1} bar, CN35 {:.1} bar", hi.p_max / 1e5, lo.p_max / 1e5);
    assert!(lo.burn_angles[0].unwrap() > hi.burn_angles[0].unwrap(), "later start with CN 35");
}

/// Free engine with the pedal released: the idle governor holds a speed near the idle setting.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn idle_governor_holds_idle() {
    let mut cfg = preset();
    cfg.throttle = 0.0;
    let mut e = Engine::new(cfg, rpm(1200.0)).unwrap();
    e.load = sim_core::load::Load::Free;
    let n = (4.0 / e.dt()) as usize;
    for _ in 0..n {
        e.step().unwrap();
    }
    let w = e.omega() / rpm(1.0);
    eprintln!("idle speed {w:.0} rpm (setting 850)");
    assert!((600.0..=1000.0).contains(&w), "{w}");
}

/// Electric start from rest, pedal released: the compression heats the charge enough for the
/// Hardenberg & Hase delay to end, the engine fires and the idle governor takes over.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn diesel_starts_on_the_starter() {
    let mut cfg = preset();
    cfg.throttle = 0.0;
    let mut e = Engine::new(cfg, 0.0).unwrap();
    e.load = sim_core::load::Load::Free;
    e.starter.engaged = true;
    let n = (3.0 / e.dt()) as usize;
    for _ in 0..n {
        e.step().unwrap();
        if e.omega() > rpm(600.0) {
            e.starter.engaged = false;
        }
    }
    let w = e.omega() / rpm(1.0);
    eprintln!("speed after 3 s: {w:.0} rpm");
    assert!(!e.starter.engaged && w > 600.0, "{w}");
}
