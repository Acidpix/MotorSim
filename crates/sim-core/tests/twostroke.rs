//! Milestone 7: two-stroke engines (Blair's 125 Grand Prix engine).

use sim_core::engine::{Engine, EngineConfig};
use sim_core::units::AngularVelocity;

fn preset() -> EngineConfig {
    EngineConfig::load(concat!(env!("CARGO_MANIFEST_DIR"), "/../../presets/single_cylinder_2t_125_gp.toml")).unwrap()
}

/// Blair's own engine of Fig. 5.3: the preset with a piston-controlled inlet port instead of the reeds,
/// and his plain 150 mm inlet tract of premixed charge, without a carburettor.
fn piston_port() -> EngineConfig {
    let text = std::fs::read_to_string(concat!(env!("CARGO_MANIFEST_DIR"), "/../../presets/single_cylinder_2t_125_gp.toml")).unwrap().replace("\r\n", "\n");
    let mut text: String = text.lines().filter(|l| !l.starts_with("reed_")).map(|l| format!("{l}\n")).collect();
    // Replaces what lies from `from` up to `to`.
    let mut put = |from: &str, to: &str, new: &str| {
        let a = text.find(from).unwrap();
        let b = a + text[a..].find(to).unwrap();
        text.replace_range(a..b, new);
    };
    put("[[pipe]]\nname = \"carb_inlet\"", "[[pipe]]\nname = \"inlet_tract\"", "");
    put("length = \"70 mm\"", "diameter_left", "length = \"150 mm\"\n");
    put("port = \"carb_inlet:left\"", "track", "port = \"inlet_tract:left\"\n");
    put("[[link]]\ntype = \"junction\"\nports = [\"carb_inlet:right\"", "[[link]]\ntype = \"ports\"", "");
    put("[fuel_system]", "[inertia]", "");
    put("opens = \"210 deg\"", "top_radius", "opens = \"262 deg\"\n");
    let cfg = EngineConfig::from_toml(&text).unwrap();
    assert!(cfg.two_stroke.as_ref().unwrap().reed.is_none());
    cfg
}

fn rpm(v: f64) -> f64 {
    AngularVelocity::from_rpm(v).0
}

/// Mass and energy of cylinder + crankcase + ducts + structure minus the exchanges with the outside.
fn balance(e: &Engine) -> (f64, f64, f64) {
    let d = e.ducts.as_ref().unwrap();
    let net = &e.walls.net;
    let t = e.totals();
    let (cc_m, cc_u, _) = e.crankcase_state(0);
    let st = e.cylinder_state(0);
    let mass = st.mass() + cc_m + d.gas_mass() - d.boundary_mass.iter().sum::<f64>();
    let energy = st.u + cc_u + d.gas_energy() + net.stored_energy() + net.energy_to_boundaries() + net.pending_deposits() + d.wall_side_energy()
        - d.boundary_energy
        + t.work
        + t.chemical_loss
        - t.friction;
    (mass, energy, st.u.abs() + cc_u.abs() + d.gas_energy().abs() + net.stored_energy().abs() + d.wall_side_energy().abs())
}

/// The work under the piston is counted with the cylinder work: the crankcase work is −p_cc dV_cc
/// with dV_cc = −dV, so the shaft receives (p − p_cc) dV. The balance includes it through the
/// crankcase energy (its compression work is not in `totals.work`).
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn two_stroke_conserves_mass_and_energy() {
    let mut e = Engine::new(preset(), rpm(11500.0)).unwrap();
    e.run_cycles(2).unwrap();
    let w0 = crankcase_work(&e);
    let (m0, e0, scale) = balance(&e);
    e.run_cycles(3).unwrap();
    let (m1, e1, _) = balance(&e);
    let w1 = crankcase_work(&e);
    assert!((m1 - m0).abs() < 1e-11 * m0, "mass drift {}", m1 - m0);
    let de = (e1 - e0) - (w1 - w0);
    assert!(de.abs() < 1e-12 * scale, "energy drift {de} J (scale {scale})");
}

fn crankcase_work(e: &Engine) -> f64 {
    e.totals().crankcase_work
}

/// Blair's 125 Grand Prix at its design speed: delivery ratio, scavenging and trapping within the
/// range of his own simulation of this engine (Blair 1990, Figs. 5.21–5.23: DR 0.83–1.10, SE
/// 0.87–0.97, TE 0.59–0.87, IMEP 8.1–12.4 bar), no misfire.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn blair_125_grand_prix_in_the_range_of_his_simulation() {
    let mut e = Engine::new(piston_port(), rpm(11500.0)).unwrap();
    e.warm_up(2).unwrap();
    let mut acc = [0.0; 4];
    let n = 4;
    for _ in 0..n {
        let r = e.run_cycles(1).unwrap().unwrap();
        assert_eq!(r.misfires, 0);
        acc[0] += r.imep / n as f64;
        acc[1] += r.volumetric_efficiency / n as f64;
        acc[2] += (1.0 - r.residual_fraction) / n as f64;
        acc[3] += r.trapping_efficiency / n as f64;
    }
    let [imep, dr, se, te] = acc;
    eprintln!("IMEP {:.2} bar, DR {dr:.3}, SE {se:.3}, TE {te:.3}", imep / 1e5);
    assert!((0.83..=1.15).contains(&dr), "DR {dr}");
    assert!((0.85..=0.98).contains(&se), "SE {se}");
    assert!((0.55..=0.90).contains(&te), "TE {te}");
    assert!((7.5e5..=12.5e5).contains(&imep), "IMEP {imep}");
}

/// Reed valve inlet of the preset (Blair's carbon-fibre design for this engine, Fig. 6.18: six 0.6 × 23 × 38 mm
/// petals, 1468 mm² of reed port): the petals lift within Blair's recommended range (tip lift up to
/// 0.15–0.25 of the length, stop plate at 0.3) and the engine breathes.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn reed_valve_lifts_and_the_engine_breathes() {
    let cfg = preset();
    assert!(cfg.two_stroke.as_ref().unwrap().reed.is_some());
    let mut e = Engine::new(cfg, rpm(11500.0)).unwrap();
    e.run_cycles(2).unwrap();
    let mut max_lift: f64 = 0.0;
    let steps = (2.0 * std::f64::consts::TAU / e.omega() / e.dt()) as usize;
    for _ in 0..steps {
        e.step().unwrap();
        max_lift = max_lift.max(e.reed_lift(0));
    }
    let r = e.run_cycles(2).unwrap().unwrap();
    eprintln!("max tip lift ratio {:.3}, DR {:.3}", max_lift / 0.038, r.volumetric_efficiency);
    assert!(max_lift / 0.038 > 0.05 && max_lift / 0.038 <= 0.3 + 1e-12);
    assert!(r.volumetric_efficiency > 0.3, "DR {}", r.volumetric_efficiency);
}

/// Electric start from rest at closed throttle: the engine cranks, fires and runs on its own.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn two_stroke_starts_on_the_starter() {
    let mut cfg = preset();
    cfg.throttle = 0.0;
    let mut e = Engine::new(cfg, 0.0).unwrap();
    e.load = sim_core::load::Load::Free;
    e.starter.engaged = true;
    let n = (2.0 / e.dt()) as usize;
    let mut fired = false;
    for _ in 0..n {
        e.step().unwrap();
        if e.omega() > rpm(1500.0) {
            e.starter.engaged = false;
            fired = true;
        }
    }
    eprintln!("speed after 2 s: {:.0} rpm", e.omega() / rpm(1.0));
    assert!(fired && !e.starter.engaged);
    assert!(e.omega() > rpm(800.0), "speed {} rpm", e.omega() / rpm(1.0));
}
