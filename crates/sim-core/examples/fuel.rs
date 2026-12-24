//! Milestone 6: fuel system, misfires and duct combustion.
//!
//! `cargo run --release -p sim-core --example fuel -- <preset.toml> [rpm] [throttle] [cycles] [phi] [then_throttle] [then_cycles]`
//!
//! Runs the engine at an imposed speed and throttle (warm), then prints per cycle: IMEP, inducted
//! equivalence ratio (fuel / air through the intake valves), misfires and fuel burned in the intake
//! and exhaust ducts. With `then_throttle`, the throttle then moves to that value for `then_cycles`
//! more cycles (throttle chop, tip-in).

use sim_core::engine::{Engine, EngineConfig};
use sim_core::units::AngularVelocity;

fn main() {
    let a: Vec<String> = std::env::args().collect();
    let path = a.get(1).cloned().unwrap_or_else(|| "presets/single_cylinder_4t_si_carb.toml".into());
    let rpm: f64 = a.get(2).and_then(|s| s.parse().ok()).unwrap_or(4000.0);
    let throttle: f64 = a.get(3).and_then(|s| s.parse().ok()).unwrap_or(1.0);
    let cycles: usize = a.get(4).and_then(|s| s.parse().ok()).unwrap_or(12);
    let mut cfg = EngineConfig::load(&path).expect("preset");
    cfg.throttle = throttle;
    if let Some(phi) = a.get(5).and_then(|s| s.parse::<f64>().ok()).filter(|p| *p > 0.0) {
        cfg.phi = phi;
    }
    let mut e = Engine::new(cfg, AngularVelocity::from_rpm(rpm).si()).expect("engine");
    e.warm_up(3).expect("warm-up");
    println!("{path} at {rpm} rpm, throttle {throttle}");
    println!(
        "{:>5} {:>7} {:>6} {:>7} {:>8} {:>10} {:>10} {:>6} {:>6} {:>6} {:>7} {:>6} {:>6} {:>6} {:>6}",
        "cycle", "IMEP", "phi", "VE", "misfire", "intake mg", "exhaust mg", "TE", "SE", "CA50", "pmax", "knock", "T_ex", "BMEP", "BSFC"
    );
    let afr = e.gas.afr_st;
    let then: Option<f64> = a.get(6).and_then(|s| s.parse().ok());
    let then_cycles: usize = a.get(7).and_then(|s| s.parse().ok()).unwrap_or(10);
    let total = cycles + if then.is_some() { then_cycles } else { 0 };
    for k in 0..total {
        if k == cycles {
            if let (Some(x), Some(d)) = (then, e.ducts.as_mut()) {
                d.throttle = x;
                println!("-- throttle -> {x}");
            }
        }
        let r = e.run_cycles(1).expect("run").expect("result");
        let phi = if r.air_mass > 0.0 { r.fuel_mass / r.air_mass * afr } else { 0.0 };
        if let Some(d) = e.ducts.as_ref() {
            for t in &d.turbos {
                let wg: Vec<String> = d.valve_opening.iter().filter(|v| **v > 0.0).map(|v| format!("{v:.2}")).collect();
                println!(
                    "      turbo {:.0} rpm, PR {:.2}, mdot {:.3} kg/s, P_c {:.1} kW, P_t {:.1} kW, valves open {:?}",
                    t.omega * 60.0 / std::f64::consts::TAU,
                    t.pressure_ratio,
                    t.mdot_compressor,
                    t.power[0] / 1e3,
                    t.power[1] / 1e3,
                    wg
                );
            }
        }
        println!(
            "{:5} {:7.2} {:6.3} {:7.3} {:8} {:10.3} {:10.3} {:6.3} {:6.3} {:6.1} {:7.1} {:>6} {:6.0} {:6.2} {:6.0}",
            k,
            r.imep / 1e5,
            phi,
            r.volumetric_efficiency,
            r.misfires,
            r.duct_fuel_burned[0] * 1e6,
            r.duct_fuel_burned[1] * 1e6,
            r.trapping_efficiency,
            1.0 - r.residual_fraction,
            r.burn_angles[1].unwrap_or(f64::NAN),
            r.p_max / 1e5,
            r.knock_angle.map(|a| format!("{a:.0}")).unwrap_or_else(|| "-".into()),
            r.exhaust_temperature,
            r.bmep / 1e5,
            r.bsfc
        );
    }
    println!("fuel delivered {:.3} g, film {:.3} mg", e.fuel_delivered() * 1e3, e.film_mass() * 1e6);
}
