//! Milestone 1 demonstration: single-cylinder four-stroke SI engine, no UI.
//!
//! `cargo run --release -p sim-core --example single_cylinder [preset.toml] [--quick]`
//!
//! Prints a speed sweep at thermal steady state, plug / valve comparisons, a cold-start warm-up and
//! the energy balance, and writes CSV files (p-θ, p-V, temperatures) into `out/`.

use sim_core::engine::{CombustionKind, CycleResult, EngineConfig, SingleCylinderEngine};
use sim_core::units::AngularVelocity;
use std::io::Write;
use std::time::Instant;

fn rpm(v: f64) -> f64 {
    AngularVelocity::from_rpm(v).si()
}

fn header() {
    println!(
        "{:>6} {:>7} {:>7} {:>7} {:>7} {:>6} {:>6} {:>6} {:>7} {:>6} {:>6} {:>6} {:>6} {:>7}",
        "rpm", "IMEP", "BMEP", "torque", "power", "VE", "BSFC", "eta_b", "p_max", "@deg", "CA10", "CA50", "CA90", "knock"
    );
    println!(
        "{:>6} {:>7} {:>7} {:>7} {:>7} {:>6} {:>6} {:>6} {:>7} {:>6} {:>6} {:>6} {:>6} {:>7}",
        "", "bar", "bar", "N*m", "kW", "-", "g/kWh", "-", "bar", "ATDC", "ATDC", "ATDC", "ATDC", "ATDC"
    );
}

fn row(r: &CycleResult) {
    let a = |x: Option<f64>| x.map(|v| format!("{v:6.1}")).unwrap_or_else(|| "    -".into());
    println!(
        "{:6.0} {:7.2} {:7.2} {:7.1} {:7.2} {:6.3} {:6.0} {:6.3} {:7.1} {:6.1} {} {} {} {:>7}",
        r.rpm,
        r.imep / 1e5,
        r.bmep / 1e5,
        r.torque,
        r.power / 1e3,
        r.volumetric_efficiency,
        r.bsfc,
        r.brake_efficiency,
        r.p_max / 1e5,
        r.angle_p_max,
        a(r.burn_angles[0]),
        a(r.burn_angles[1]),
        a(r.burn_angles[2]),
        r.knock_angle.map(|v| format!("{v:.1}")).unwrap_or_else(|| "no".into())
    );
}

fn converged(cfg: &EngineConfig, speed_rpm: f64, warm: bool) -> (SingleCylinderEngine, CycleResult) {
    let mut e = SingleCylinderEngine::new(cfg.clone(), rpm(speed_rpm)).expect("engine");
    if warm {
        e.warm_up(3).expect("warm-up");
    }
    let r = e.run_until_converged(0.005, 40).expect("run").expect("result");
    (e, r)
}

/// Knock-limited best advance: highest BMEP among non-knocking advances (hot parameter change on a
/// warm engine), like an ECU calibration. Returns (advance in degrees, result).
fn best_advance(cfg: &EngineConfig, speed_rpm: f64) -> (f64, CycleResult) {
    let (mut e, _) = converged(cfg, speed_rpm, true);
    let mut best: Option<(f64, CycleResult)> = None;
    let mut adv = 4.0;
    while adv <= 44.0 {
        e.cfg.advance = f64::to_radians(adv);
        let r = e.run_until_converged(0.005, 30).expect("run").expect("result");
        let better = best.as_ref().map(|(_, b)| r.bmep > b.bmep).unwrap_or(true);
        if r.knock_angle.is_none() && better {
            best = Some((adv, r));
        }
        adv += 2.0;
    }
    best.unwrap_or_else(|| (4.0, converged(cfg, speed_rpm, true).1))
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let quick = args.iter().any(|a| a == "--quick");
    let path = args.iter().skip(1).find(|a| !a.starts_with("--")).cloned().unwrap_or_else(|| {
        concat!(env!("CARGO_MANIFEST_DIR"), "/../../presets/single_cylinder_4t_si.toml").to_string()
    });
    let cfg = EngineConfig::load(&path).expect("preset");
    std::fs::create_dir_all("out").ok();
    println!("MotorSim milestone 1 — {}", cfg.name);
    println!(
        "bore {:.1} mm, stroke {:.1} mm, {:.0} cc, CR {:.1}, {} intake + {} exhaust valves, {} plug(s), model {:?}, dt = {:.2} us\n",
        cfg.kin.bore.mm(),
        cfg.kin.stroke.mm(),
        cfg.kin.displacement() * 1e6,
        cfg.kin.compression_ratio,
        cfg.layout.intake_valves().count(),
        cfg.layout.exhaust_valves().count(),
        cfg.layout.plugs.len(),
        cfg.combustion,
        1e6 / (cfg.rate_multiplier as f64 * 48_000.0)
    );

    // 1. Speed sweep at thermal steady state.
    println!("== Full-load sweep, thermal steady state, knock-limited best spark advance ==");
    header();
    let speeds: &[f64] = if quick { &[3000.0, 6000.0] } else { &[2000.0, 3000.0, 4000.0, 5000.0, 6000.0, 7000.0] };
    let t0 = Instant::now();
    let mut sim_time = 0.0;
    let mut csv = std::fs::File::create("out/sweep.csv").unwrap();
    writeln!(csv, "rpm,imep_bar,bmep_bar,torque_nm,power_kw,ve,bsfc_g_kwh,p_max_bar,ca50_deg,egt_k").unwrap();
    let mut at3000 = None;
    for &s in speeds {
        let (adv, r) = best_advance(&cfg, s);
        row(&r);
        println!("{:>6} advance {adv:.0} deg BTDC", "");
        writeln!(csv, "{:.0},{:.3},{:.3},{:.2},{:.3},{:.4},{:.1},{:.2},{:.2},{:.1}", r.rpm, r.imep / 1e5, r.bmep / 1e5, r.torque, r.power / 1e3, r.volumetric_efficiency, r.bsfc, r.p_max / 1e5, r.burn_angles[1].unwrap_or(f64::NAN), r.exhaust_temperature).unwrap();
        if s == 3000.0 {
            let mut c = cfg.clone();
            c.advance = f64::to_radians(adv);
            at3000 = Some(converged(&c, s, true));
        }
    }
    println!("(sweep computed in {:.1} s wall clock)\n", t0.elapsed().as_secs_f64());
    let _ = &mut sim_time;

    // 2. Detail at 3000 rpm: temperatures and energy balance, traces.
    let (mut e, r) = at3000.unwrap_or_else(|| converged(&cfg, 3000.0, true));
    println!("== 3000 rpm detail ==");
    println!(
        "trapped residual {:.1} %, exhaust gas temperature {:.0} K ({:.0} °C)",
        r.residual_fraction * 100.0,
        r.exhaust_temperature,
        r.exhaust_temperature - 273.15
    );
    let s = r.energy_split;
    println!(
        "fuel energy split: brake {:.1} %, friction {:.1} %, walls {:.1} %, exhaust and rest {:.1} %",
        s[0] * 100.0,
        s[1] * 100.0,
        s[2] * 100.0,
        s[3] * 100.0
    );
    println!("wall temperatures (°C):");
    for (name, t) in e.wall_temperatures() {
        println!("  {:<22} {:7.1}", name, t - 273.15);
    }
    e.record_trace = true;
    e.run_cycles(2).unwrap();
    let mut f = std::fs::File::create("out/trace_3000rpm.csv").unwrap();
    writeln!(f, "angle_deg,p_bar,v_cc,t_u_k,t_b_k,x_b,flame_radius_mm,lift_in_mm,lift_ex_mm,mdot_in_g_s,mdot_ex_g_s").unwrap();
    for p in &e.last_trace {
        writeln!(f, "{:.3},{:.4},{:.3},{:.1},{:.1},{:.4},{:.2},{:.3},{:.3},{:.3},{:.3}", p.angle_deg, p.p / 1e5, p.v * 1e6, p.t_u, p.t_b, p.x_b, p.flame_radius * 1e3, p.lift_intake * 1e3, p.lift_exhaust * 1e3, p.mdot_intake * 1e3, p.mdot_exhaust * 1e3).unwrap();
    }
    println!("trace written to out/trace_3000rpm.csv ({} points)\n", e.last_trace.len());

    // 3. One versus two spark plugs (same advance, then the knock-limited advance comparison).
    println!("== Spark plugs (3000 rpm, each at its knock-limited best advance) ==");
    header();
    for n in [1, 2] {
        let c = cfg.with_counts(2, 2, n).expect("layout");
        let (adv, r) = best_advance(&c, 3000.0);
        print!("{n} plug(s): ");
        row(&r);
        println!("           best advance {adv:.0} deg BTDC");
        let d = match (r.burn_angles[0], r.burn_angles[2]) {
            (Some(a), Some(b)) => format!("{:.1} deg", b - a),
            _ => "-".into(),
        };
        println!("           10-90 % burn duration {d}");
    }
    println!();

    // 4. Two versus four valves at high speed.
    println!("== Valve count (6500 rpm) ==");
    header();
    for (ni, ne) in [(1, 1), (2, 2)] {
        let mut c = cfg.with_counts(ni, ne, 1).expect("layout");
        if ni == 1 {
            // A 2-valve head uses bigger valves: ~0.45 B intake, ~0.38 B exhaust (Heywood 1988 §6.3, typical).
            c = c.clone();
            for v in &mut c.layout.valves {
                let big = match v.kind {
                    sim_core::flow::valve::ValveKind::Intake => 0.45,
                    sim_core::flow::valve::ValveKind::Exhaust => 0.38,
                };
                v.head_diameter = sim_core::units::Length::new(big * c.kin.bore.si());
                v.x = sim_core::units::Length::new(v.x.si().signum() * 0.24 * c.kin.bore.si());
                v.y = sim_core::units::Length::ZERO;
            }
            c.layout.plugs[0].y = sim_core::units::Length::new(0.33 * c.kin.bore.si());
            c.layout.plugs[0].x = sim_core::units::Length::ZERO;
        }
        let (_, r) = converged(&c, 6500.0, true);
        print!("{ni}+{ne} valves: ");
        row(&r);
    }
    println!();

    // 5. Cold start: warm-up at 3000 rpm, 2 minutes with thermal acceleration ×20.
    println!("== Cold start at 3000 rpm (thermal acceleration ×20, 2 s of gas time ≙ 40 s thermal) ==");
    let mut c = cfg.clone();
    c.thermal_start = sim_core::engine::ThermalStart::Cold;
    c.thermal_acceleration = 20.0;
    let mut e = SingleCylinderEngine::new(c, rpm(3000.0)).unwrap();
    let mut tf = std::fs::File::create("out/warmup.csv").unwrap();
    writeln!(tf, "time_s,thermal_time_s,coolant_c,oil_c,head_face_c,exhaust_valve_c,piston_c,ve").unwrap();
    println!("{:>8} {:>8} {:>8} {:>8} {:>8} {:>8} {:>6}", "t_th s", "coolant", "oil", "head", "exh.v", "piston", "VE");
    let cycles = if quick { 20 } else { 50 };
    for i in 0..cycles {
        let r = e.run_cycles(1).unwrap();
        if let Some(r) = r {
            let w = r.wall_temperatures;
            writeln!(tf, "{:.3},{:.2},{:.2},{:.2},{:.2},{:.2},{:.2},{:.4}", e.time(), e.time() * 20.0, w[4] - 273.15, w[5] - 273.15, w[0] - 273.15, w[1] - 273.15, w[2] - 273.15, r.volumetric_efficiency).unwrap();
            if i % (cycles / 10) == 0 {
                println!("{:8.1} {:8.1} {:8.1} {:8.1} {:8.1} {:8.1} {:6.3}", e.time() * 20.0, w[4] - 273.15, w[5] - 273.15, w[0] - 273.15, w[1] - 273.15, w[2] - 273.15, r.volumetric_efficiency);
            }
        }
    }
    println!();

    // 6. Wiebe model for comparison.
    println!("== Wiebe model (same engine, 3000 rpm) ==");
    header();
    let mut c = cfg.clone();
    c.combustion = CombustionKind::Wiebe;
    let (_, r) = converged(&c, 3000.0, true);
    row(&r);
    println!("\nCSV files written to out/: sweep.csv, trace_3000rpm.csv, warmup.csv");
}
