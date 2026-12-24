//! Milestone 9: turbocharged engine (compressor, turbine, shaft, wastegate, blow-off valve,
//! intercooler).

use sim_core::engine::{Engine, EngineConfig};
use sim_core::units::AngularVelocity;

fn preset() -> EngineConfig {
    EngineConfig::load(concat!(env!("CARGO_MANIFEST_DIR"), "/../../presets/inline4_4t_si_turbo.toml")).unwrap()
}

fn rpm(v: f64) -> f64 {
    AngularVelocity::from_rpm(v).0
}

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
        - t.friction;
    (mass, energy, cyl_u.abs() + d.gas_energy().abs() + net.stored_energy().abs() + d.wall_side_energy().abs())
}

/// Whole system including the turbocharger rotor energy, its shaft losses and the intercooler heat.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn turbo_engine_conserves_mass_and_energy() {
    let mut e = Engine::new(preset(), rpm(3000.0)).unwrap();
    e.run_cycles(1).unwrap();
    let (m0, e0, scale) = balance(&e);
    e.run_cycles(2).unwrap();
    let (m1, e1, _) = balance(&e);
    assert!((m1 - m0).abs() < 1e-11 * m0, "mass drift {}", m1 - m0);
    assert!((e1 - e0).abs() < 1e-12 * scale, "energy drift {} J (scale {scale})", e1 - e0);
}

/// Full load at 4000 rpm: the turbocharger spools up, the boost rises until the wastegate opens,
/// the air flow and the BMEP exceed those of the naturally aspirated engine.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn boost_builds_and_the_wastegate_regulates() {
    let mut e = Engine::new(preset(), rpm(4000.0)).unwrap();
    e.warm_up(2).unwrap();
    let r = e.run_cycles(14).unwrap().unwrap();
    let d = e.ducts.as_ref().unwrap();
    let t = d.turbos[0];
    let wg = d.sys.links.iter().position(|l| matches!(l, sim_core::engine::ducts::DuctLink::Valve { a, .. } if d.sys.pipes[a.pipe].name == "wg_pipe")).unwrap();
    eprintln!(
        "turbo {:.0} rpm, PR {:.2}, VE {:.3}, BMEP {:.2} bar, wastegate {:.2}",
        t.omega * 60.0 / std::f64::consts::TAU,
        t.pressure_ratio,
        r.volumetric_efficiency,
        r.bmep / 1e5,
        d.valve_opening[wg]
    );
    assert!(t.pressure_ratio > 1.5 && t.omega > rpm(80_000.0));
    assert!(r.volumetric_efficiency > 1.3, "VE {}", r.volumetric_efficiency);
    assert!(d.valve_opening[wg] > 0.0, "wastegate closed");
    assert!(r.bmep > 15e5, "BMEP {}", r.bmep);
}

/// Throttle closed under boost: the blow-off valve opens (its flow leaves through its own mouth);
/// without it the compressor is pushed into surge (reverse flow).
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn throttle_lift_opens_the_blow_off_valve_and_surges_without_it() {
    let lift = |bov: bool| {
        let mut cfg = preset();
        if !bov {
            if let Some(sys) = cfg.ducts.as_mut() {
                for l in &mut sys.links {
                    if let sim_core::engine::ducts::DuctLink::Valve { a, threshold, .. } = l {
                        if sys.pipes[a.pipe].name == "bov_pipe" {
                            *threshold = 1e9;
                        }
                    }
                }
            }
        }
        let mut e = Engine::new(cfg, rpm(4000.0)).unwrap();
        e.warm_up(2).unwrap();
        e.run_cycles(12).unwrap();
        e.ducts.as_mut().unwrap().throttle = 0.0;
        let (mut min_flow, mut bov_open): (f64, f64) = (f64::INFINITY, 0.0);
        let steps = (0.15 / e.dt()) as usize;
        for _ in 0..steps {
            e.step().unwrap();
            let d = e.ducts.as_ref().unwrap();
            min_flow = min_flow.min(d.turbos[0].mdot_compressor);
            bov_open = bov_open.max(d.valve_opening.iter().copied().fold(0.0, f64::max));
        }
        (min_flow, bov_open)
    };
    let (flow_bov, open_bov) = lift(true);
    let (flow_no, _) = lift(false);
    eprintln!("lowest compressor flow with BOV {flow_bov:.4} kg/s (opening {open_bov:.2}), without {flow_no:.4} kg/s");
    assert!(open_bov > 0.5, "blow-off valve did not open");
    assert!(flow_no < 0.0, "no surge (reverse flow) without the blow-off valve");
    assert!(flow_bov > flow_no);
}
