//! Comparison with a real engine measured on a dynamometer (architecture §39, `validation/README.md`):
//! `cargo run --release -p sim-core --example validation [-- options]`
//!
//! The speed, cam phases, spark advance, lambda, cell pressure and temperature of each measured point are imposed, and
//! the throttle is set for the measured manifold pressure. Air flow, torque, consumption and exhaust temperature are
//! results.
//!
//! Options: `every=N` one point out of N (default 3), `rpm=N` only around this speed, `full` only the points at full
//! load, `csv=PATH` writes the comparison, and `key=value` with a parameter of the registry (`engine_toml` replaces the
//! engine file).

use sim_core::engine::{Engine, EngineConfig};
use sim_core::units::Angle;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::Mutex;

const DIR: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../../validation/epa_inline4_2.0l_di");

/// One measured point (columns of `steady_state.csv`).
#[derive(Clone, Debug)]
pub struct Point {
    pub rpm: f64,
    pub bmep: f64,
    pub bsfc: f64,
    fuel: f64,
    pub air: f64,
    map: f64,
    spark: f64,
    lambda: f64,
    intake_phase: f64,
    exhaust_phase: f64,
    t_exh: f64,
    p_cat: f64,
    p_cell: f64,
    t_cell: f64,
}

/// Simulated counterpart.
#[derive(Clone, Debug, Default)]
pub struct Outcome {
    pub bmep: f64,
    imep: f64,
    fmep: f64,
    pub bsfc: f64,
    fuel: f64,
    pub air: f64,
    map: f64,
    t_exh: f64,
    t_valve: f64,
    p_cat: f64,
    p_max: f64,
    burn: [f64; 3],
    residual: f64,
    knock: Option<f64>,
    throttle: f64,
    heat: f64,
    /// Gas temperature at the end of the intake (IVC of the trace), K.
    t_ivc: f64,
    /// Tumble ratio at bottom dead centre and turbulence intensity at firing TDC over the mean piston speed.
    motion: [f64; 2],
}

pub fn read_points() -> Vec<Point> {
    let text = std::fs::read_to_string(format!("{DIR}/steady_state.csv")).expect("measured points");
    let mut lines = text.lines();
    let head: Vec<&str> = lines.next().unwrap().split(',').collect();
    lines
        .map(|l| {
            let v: Vec<f64> = l.split(',').map(|x| x.parse().unwrap_or(f64::NAN)).collect();
            let g = |n: &str| v[head.iter().position(|h| *h == n).unwrap_or_else(|| panic!("column {n}"))];
            Point {
                rpm: g("rpm"),
                bmep: g("bmep_bar"),
                bsfc: g("bsfc_g_kwh"),
                fuel: g("fuel_g_s"),
                air: g("air_g_s"),
                map: g("map_kpa"),
                spark: g("spark_btdc"),
                lambda: g("lambda"),
                intake_phase: g("intake_phase"),
                exhaust_phase: g("exhaust_phase"),
                t_exh: 0.25 * (g("t_exh1_c") + g("t_exh2_c") + g("t_exh3_c") + g("t_exh4_c")),
                p_cat: g("p_cat_kpa"),
                p_cell: g("p_cell_kpa"),
                t_cell: g("t_cell_c"),
            }
        })
        .collect()
}

/// Engine file.
pub fn engine() -> String {
    std::fs::read_to_string(format!("{DIR}/engine.toml")).expect("engine file")
}

/// Means over whole cycles: manifold and catalyst pressures, exhaust temperature as a thermocouple reads it.
#[derive(Default)]
struct Means {
    time: f64,
    map: f64,
    cat: f64,
    /// `Σ √(ρ|u|) T dt` and `Σ √(ρ|u|) dt` at the port exits: the convection to a thin wire grows as the root of the
    /// mass flux; its radiation and the conduction along it are neglected **[S]**.
    wire: [f64; 2],
}

/// Simulates one measured point; `extra`: options of the program.
pub fn run(p: &Point, toml: &str, extra: &[(String, f64)]) -> Result<Outcome, String> {
    let mut cfg = EngineConfig::from_toml(toml).map_err(|e| e.to_string())?;
    let deg = |a: f64| Angle::new(a.to_radians());
    cfg.intake_law.opening = Angle::new(cfg.intake_law.opening.si() + deg(p.intake_phase).si());
    cfg.exhaust_law.opening = Angle::new(cfg.exhaust_law.opening.si() + deg(p.exhaust_phase).si());
    cfg.advance = p.spark.to_radians();
    (cfg.advance_start_speed, cfg.advance_full_speed) = (1.0, 2.0);
    cfg.phi = 1.0 / p.lambda;
    cfg.ambient_pressure = p.p_cell * 1e3;
    cfg.ambient_temperature = p.t_cell + 273.15;
    (cfg.intake.p, cfg.intake.t, cfg.exhaust.p) = (p.p_cell * 1e3, p.t_cell + 273.15, p.p_cell * 1e3);
    cfg.threads = 1;
    cfg.cyclic_variability = 0.0;
    for (k, v) in extra {
        match k.as_str() {
            "flame" => cfg.flame_constant = *v,
            "unburned" => cfg.unburned_fuel = *v,
            "dissociation" => cfg.dissociation = *v > 0.0,
            _ => sim_core::params::set(&mut cfg, k, *v).map_err(|e| format!("{k}: {e}"))?,
        }
    }
    let full = p.map > p.p_cell - 2.0;
    // First guess from a throttle whose flow area grows with the square of its opening.
    cfg.throttle = if full { 1.0 } else { 0.35 * (p.rpm / 2000.0 * p.map / 100.0).sqrt() };
    let omega = p.rpm * std::f64::consts::TAU / 60.0;
    let mut e = Engine::new(cfg, omega).map_err(|e| e.to_string())?;
    e.set_speed(omega);
    e.warm_up(2).map_err(|e| e.to_string())?;
    let mut trial: Vec<(f64, f64)> = Vec::new();
    if !full {
        // Secant on the logarithm of the opening.
        let mut x = e.ducts.as_ref().unwrap().throttle.ln();
        for _ in 0..14 {
            e.ducts.as_mut().unwrap().throttle = x.exp().min(1.0);
            e.run_cycles(4).map_err(|e| e.to_string())?;
            let map = means(&mut e, 1)?.map;
            trial.push((x, map));
            if (map - p.map * 1e3).abs() < 100.0 {
                break;
            }
            let slope = trial.iter().rev().nth(1).map(|a| (map - a.1) / (x - a.0)).filter(|s| *s > 1e3).unwrap_or(4e4);
            x = (x + ((p.map * 1e3 - map) / slope).clamp(-0.7, 0.7)).min(0.0);
        }
    }
    e.warm_up(2).map_err(|e| e.to_string())?;
    e.record_trace = true;
    e.run_cycles(6).map_err(|e| e.to_string())?;
    let mut o = Outcome::default();
    const N: usize = 4;
    for _ in 0..N {
        let m = means(&mut e, 1)?;
        let r = e.last_cycle.clone().unwrap();
        let k = 1.0 / N as f64;
        let per_s = p.rpm / 120.0 * 1e3;
        o.bmep += k * r.bmep / 1e5;
        o.imep += k * r.imep / 1e5;
        o.fmep += k * r.fmep / 1e5;
        o.fuel += k * r.fuel_mass * per_s;
        o.air += k * r.air_mass * per_s;
        o.map += k * m.map / 1e3;
        o.p_cat += k * m.cat / 1e3;
        o.t_exh += k * (m.wire[0] / m.wire[1] - 273.15);
        o.t_valve += k * (r.exhaust_temperature - 273.15);
        o.p_max += k * r.p_max / 1e5;
        o.residual += k * r.residual_fraction;
        o.heat += k * r.energy_split[2];
        for (b, a) in o.burn.iter_mut().zip(r.burn_angles) {
            *b += k * a.unwrap_or(f64::NAN);
        }
        o.knock = o.knock.or(r.knock_angle);
    }
    // Closing of the intake valves of cylinder 1: last lift before firing TDC.
    o.t_ivc = e.last_trace.iter().rfind(|t| t.angle_deg < 0.0 && t.lift_intake > 0.0).map_or(f64::NAN, |t| t.t_u);
    let at = |a: f64| e.last_trace.iter().min_by(|x, y| (x.angle_deg - a).abs().total_cmp(&(y.angle_deg - a).abs())).unwrap();
    o.motion = [at(-180.0).tumble_ratio, at(0.0).u_prime / e.cfg.kin.mean_piston_speed(omega)];
    let vd = e.cfg.kin.displacement() * 4.0;
    o.bsfc = o.fuel * 3600.0 / (o.bmep * 1e5 * vd * p.rpm / 120.0 / 1e3);
    o.throttle = e.ducts.as_ref().unwrap().throttle;
    Ok(o)
}

fn means(e: &mut Engine, cycles: usize) -> Result<Means, String> {
    let d = e.ducts.as_ref().unwrap();
    let volume = |n: &str| d.sys.volumes.iter().position(|v| v.name == n).unwrap_or_else(|| panic!("volume {n}"));
    let (plenum, cat) = (volume("plenum"), volume("collector"));
    let ports: Vec<usize> = (1..=4).map(|c| d.sys.pipes.iter().position(|q| q.name == format!("exhaust_port{c}")).unwrap()).collect();
    let mut m = Means::default();
    let start = e.theta();
    while e.theta() - start < cycles as f64 * e.cycle_angle() {
        e.step().map_err(|e| e.to_string())?;
        let dt = e.dt();
        let d = e.ducts.as_ref().unwrap();
        m.time += dt;
        m.map += d.volume_state(plenum).0 * dt;
        m.cat += d.volume_state(cat).0 * dt;
        for &q in &ports {
            let s = d.pipes[q].cell_state(d.pipes[q].n_cells() - 1);
            let w = (s.rho * s.u.abs()).sqrt() * dt;
            m.wire[0] += w * s.t;
            m.wire[1] += w;
        }
    }
    m.map /= m.time;
    m.cat /= m.time;
    Ok(m)
}

/// Motoring test (`motoring.csv`: throttle closed, no fuel above 1300 rpm): the simulated pumping work taken out of the
/// measured torque leaves the friction of the engine, fitted with the speed terms of the Chen–Flynn formula.
fn motoring() {
    let toml = engine();
    let text = std::fs::read_to_string(format!("{DIR}/motoring.csv")).unwrap();
    let rows: Vec<(f64, f64)> = text.lines().skip(1).filter_map(|l| l.split_once(',')).map(|(a, b)| (a.parse().unwrap(), b.parse().unwrap())).filter(|r: &(f64, f64)| r.0 > 1550.0).step_by(4).collect();
    // The cam phases and the closed-throttle air flow were not recorded: those of the idle points (measured: 1.6 g/s).
    let simulate = |rpm: f64, flow: f64| {
        let mut cfg = EngineConfig::from_toml(&toml).unwrap();
        cfg.intake_law.opening = Angle::new(cfg.intake_law.opening.si() - 24f64.to_radians());
        cfg.combustion = sim_core::engine::CombustionKind::Motoring;
        cfg.fuel_system.kind = sim_core::fuel::FuelSystemKind::Premixed;
        cfg.phi = 0.0;
        (cfg.threads, cfg.throttle) = (1, 0.1);
        let omega = rpm * std::f64::consts::TAU / 60.0;
        let mut e = Engine::new(cfg, omega).unwrap();
        e.set_speed(omega);
        for _ in 0..12 {
            let r = e.run_cycles(5).unwrap().unwrap();
            let air = r.air_mass * rpm / 120.0 * 1e3;
            let d = e.ducts.as_mut().unwrap();
            d.throttle *= (flow / air.max(0.1)).sqrt().clamp(0.6, 1.6);
        }
        let r = e.run_cycles(3).unwrap().unwrap();
        let map = means(&mut e, 1).unwrap().map;
        (-r.imep / 1e5, r.p_max / 1e5, map / 1e3, r.air_mass * rpm / 120.0 * 1e3, e.cfg.kin.mean_piston_speed(omega))
    };
    let results: Vec<_> = std::thread::scope(|s| {
        let jobs: Vec<_> = rows.iter().map(|&(rpm, _)| s.spawn(move || [1.0, 1.6, 2.5].map(|f| simulate(rpm, f)))).collect();
        jobs.into_iter().map(|j| j.join().unwrap()).collect()
    });
    println!("{:>5} {:>9} | indicated loss (bar) and friction for 1.0, 1.6 and 2.5 g/s of air", "rpm", "measured");
    for (&(rpm, torque), r) in rows.iter().zip(&results) {
        let mep = -torque * 4.0 * std::f64::consts::PI / 1.998e-3 / 1e5;
        print!("{rpm:>5.0} {mep:>9.2} |");
        for (loss, p_max, map, air, _) in r {
            print!("  {loss:.2} -> {:.2} (MAP {map:.0}, {air:.1} g/s, p_max {p_max:.0})", mep - loss);
        }
        println!("  Sp {:.1}", r[0].4);
    }
}

fn main() {
    let mut every = 3;
    let (mut rpm, mut full, mut csv) = (None, false, None);
    let mut toml = engine();
    let mut extra = Vec::new();
    for a in std::env::args().skip(1) {
        match a.split_once('=') {
            Some(("every", v)) => every = v.parse().unwrap(),
            Some(("rpm", v)) => rpm = Some(v.parse::<f64>().unwrap()),
            Some(("csv", v)) => csv = Some(v.to_string()),
            Some(("engine_toml", v)) => toml = std::fs::read_to_string(v).expect("engine file"),
            Some((k, v)) => extra.push((k.to_string(), v.parse::<f64>().unwrap())),
            None if a == "full" => full = true,
            None if a == "motoring" => return motoring(),
            None => panic!("unknown option {a}"),
        }
    }
    let points: Vec<Point> = read_points()
        .into_iter()
        // Idle and very light loads: the relative deviations mean little there.
        .filter(|p| p.bmep > 1.5 && rpm.is_none_or(|r| (p.rpm - r).abs() < 60.0) && (!full || p.map > p.p_cell - 2.5))
        .enumerate()
        .filter(|(i, _)| i % every == 0 || full)
        .map(|(_, p)| p)
        .collect();
    let next = AtomicUsize::new(0);
    let done: Mutex<Vec<(usize, Result<Outcome, String>)>> = Mutex::new(Vec::new());
    let workers = std::thread::available_parallelism().map_or(4, |n| n.get().saturating_sub(3).max(1));
    std::thread::scope(|s| {
        for _ in 0..workers {
            s.spawn(|| loop {
                let i = next.fetch_add(1, Ordering::Relaxed);
                let Some(p) = points.get(i) else { break };
                let r = run(p, &toml, &extra);
                done.lock().unwrap().push((i, r));
            });
        }
    });
    let mut done = done.into_inner().unwrap();
    done.sort_by_key(|d| d.0);
    println!("{:>5} {:>6} {:>5} {:>5} | {:>13} | {:>13} | {:>13} | {:>11} | {:>11} | {:>5} {:>5} {:>15} {:>5} {:>5} {:>5} {:>5} {:>5} {:>5} {:>5}", "rpm", "BMEP", "MAP", "adv", "air g/s", "BMEP bar", "BSFC g/kWh", "T exh °C", "p cat kPa", "IMEP", "FMEP", "10/50/90 %", "p_max", "resid", "heat", "T ivc", "tumbl", "u'/Sp", "knock");
    // Relative deviations: air, BMEP, BSFC, fuel; absolute: exhaust temperature, catalyst pressure.
    let mut dev: Vec<[f64; 6]> = Vec::new();
    let mut out = String::from("rpm,bmep,bmep_sim,air,air_sim,bsfc,bsfc_sim,t_exh,t_exh_sim,map,map_sim,p_cat,p_cat_sim,imep_sim,fmep_sim,p_max_sim,b10,b50,b90,residual,heat,throttle\n");
    for (i, r) in &done {
        let p = &points[*i];
        let o = match r {
            Ok(o) => o,
            Err(e) => {
                println!("{:>5.0} {:>6.2} failed: {e}", p.rpm, p.bmep);
                continue;
            }
        };
        let rel = |a: f64, b: f64| 100.0 * (a / b - 1.0);
        let d = [rel(o.air, p.air), rel(o.bmep, p.bmep), rel(o.bsfc, p.bsfc), rel(o.fuel, p.fuel), o.t_exh - p.t_exh, o.p_cat - p.p_cat];
        dev.push(d);
        println!(
            "{:>5.0} {:>6.2} {:>5.1} {:>5.1} | {:>6.2} {:>+5.1}% | {:>6.2} {:>+5.1}% | {:>6.1} {:>+5.1}% | {:>5.0} {:>+5.0} | {:>5.1} {:>+5.1} | {:>5.2} {:>5.2} {:>4.0}/{:>4.0}/{:>4.0}  {:>5.1} {:>5.3} {:>5.3} {:>5.0} {:>5.2} {:>5.2} {}",
            p.rpm, p.bmep, o.map, p.spark, o.air, d[0], o.bmep, d[1], o.bsfc, d[2], o.t_exh, d[4], o.p_cat, d[5], o.imep, o.fmep, o.burn[0], o.burn[1], o.burn[2], o.p_max, o.residual, o.heat, o.t_ivc, o.motion[0], o.motion[1],
            o.knock.map_or("    -".into(), |k| format!("{k:>5.0}"))
        );
        out += &format!("{:.0},{:.3},{:.3},{:.3},{:.3},{:.1},{:.1},{:.0},{:.0},{:.2},{:.2},{:.2},{:.2},{:.3},{:.3},{:.1},{:.1},{:.1},{:.1},{:.3},{:.3},{:.3}\n", p.rpm, p.bmep, o.bmep, p.air, o.air, p.bsfc, o.bsfc, p.t_exh, o.t_exh, p.map, o.map, p.p_cat, o.p_cat, o.imep, o.fmep, o.p_max, o.burn[0], o.burn[1], o.burn[2], o.residual, o.heat, o.throttle);
    }
    if let Some(path) = csv {
        std::fs::write(path, out).unwrap();
    }
    let n = dev.len() as f64;
    println!("\n{} points          mean      RMS", dev.len());
    for (k, name) in ["air flow %", "BMEP %", "BSFC %", "fuel flow %", "T exhaust K", "p catalyst kPa"].iter().enumerate() {
        let m = dev.iter().map(|d| d[k]).sum::<f64>() / n;
        let s = (dev.iter().map(|d| d[k] * d[k]).sum::<f64>() / n).sqrt();
        println!("{name:<16} {m:>+8.2} {s:>8.2}");
    }
}
