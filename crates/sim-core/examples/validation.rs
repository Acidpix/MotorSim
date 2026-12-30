//! Comparison with a real engine measured on a dynamometer (architecture §39, `validation/README.md`):
//! `cargo run --release -p sim-core --example validation [-- options]`
//!
//! The speed, cam phases, spark advance, lambda, cell pressure and temperature of each measured point are imposed, and
//! the throttle is set for the measured manifold pressure. Air flow, torque, consumption and exhaust temperature are
//! results.
//!
//! Options: `engine=NAME` folder of `validation/` (default the Mazda), `every=N` one point out of N (default 3), `rpm=N`
//! only around this speed, `above=B` and `below=B` range of BMEP (bar), `full` only the points at full load, `csv=PATH`
//! writes the comparison, `trace=PREFIX` the last cycle of cylinder 1 at each point, `at=1500/1.88,2000/2.52` keeps the points next to these speeds (rpm) and loads (bar), `guess=PATH` starts from the throttle openings of such a file (faster), and `key=value` with a parameter of the registry (`engine_toml` replaces the engine file).

use sim_core::thermo::mixture::GasModel;
use sim_core::engine::{CombustionKind, Engine, EngineConfig};
use sim_core::thermal::convection::{churchill_bernstein, nusselt_to_h};
use sim_core::thermo::transport::{air_conductivity, air_viscosity};
use sim_core::units::Angle;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::Mutex;

const DIR: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../../validation");
/// Engine compared by default.
pub const MAZDA: &str = "epa_inline4_2.0l_di";

/// An engine of `validation/`: its preset and how to read it (`test.toml`).
#[derive(Clone, Debug)]
pub struct Case {
    dir: String,
    pub engine: String,
    /// Volumes of the measured manifold pressure and exhaust pressure.
    plenum: String,
    back_pressure: Vec<String>,
    /// Pipes with an exhaust thermocouple at their far end.
    probes: Vec<String>,
    /// Pipe ahead of the restriction that stands for the turbine of a turbocharged engine. The pressures measured in the
    /// manifold and behind the turbine are then imposed at the open ends: the turbocharger itself is not simulated.
    turbine: Option<String>,
    /// Valve overlap with both cam phases at 0, at the lift of the maker's timing, deg.
    overlap: f64,
}

impl Case {
    pub fn load(name: &str) -> Self {
        let dir = format!("{DIR}/{name}");
        let read = |f: &str| std::fs::read_to_string(format!("{dir}/{f}")).unwrap_or_else(|e| panic!("{dir}/{f}: {e}"));
        let t: toml::Value = read("test.toml").parse().expect("test.toml");
        let list = |k: &str| t[k].as_array().unwrap_or_else(|| panic!("{k}")).iter().map(|p| p.as_str().unwrap().to_string()).collect();
        Self {
            engine: read("engine.toml"),
            plenum: t["plenum"].as_str().expect("plenum").to_string(),
            back_pressure: list("back_pressure"),
            probes: list("probes"),
            turbine: t.get("turbine").and_then(|v| v.as_str()).map(str::to_string),
            overlap: t["overlap_deg"].as_float().expect("overlap_deg"),
            dir,
        }
    }
}

/// One measured point (columns of `steady_state.csv`).
#[derive(Clone, Debug)]
pub struct Point {
    pub rpm: f64,
    pub bmep: f64,
    pub bsfc: f64,
    /// Air flow deduced from the fuel flow and the lambda of the exhaust gas, g/s: the reference of the comparison. The air
    /// meter reads 3 to 11 % less than this below 5 g/s.
    pub air: f64,
    /// Air flow of the meter, g/s (NaN when not measured).
    air_meter: f64,
    map: f64,
    spark: f64,
    lambda: f64,
    intake_phase: f64,
    exhaust_phase: f64,
    t_exh: f64,
    /// Exhaust pressure compared, kPa: ahead of the turbine when there is one, else at the catalyst.
    p_cat: f64,
    /// Pressure behind the turbine, kPa.
    p_outlet: f64,
    p_cell: f64,
    t_cell: f64,
    t_manifold: f64,
    /// Diesel: fuel flow (g/s), rail pressure (bar), opening of the exhaust gas recirculation valve (%) and measured angle of
    /// half the heat release (deg after TDC).
    fuel: f64,
    rail: f64,
    egr_valve: f64,
    ca50: f64,
    /// Throttle opening to start from.
    pub throttle: Option<f64>,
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
    /// The same without the radiation of the thermocouple, °C.
    t_gas: f64,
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

pub fn read_points(case: &Case) -> Vec<Point> {
    let text = std::fs::read_to_string(format!("{}/steady_state.csv", case.dir)).expect("measured points");
    let cfg = EngineConfig::from_toml(&case.engine).expect("engine file");
    let diesel = cfg.combustion == CombustionKind::Diesel;
    let afr = GasModel::new(cfg.fuel).afr_st;
    let mut lines = text.lines();
    let head: Vec<&str> = lines.next().unwrap().split(',').collect();
    lines
        .map(|l| {
            let v: Vec<f64> = l.split(',').map(|x| x.parse().unwrap_or(f64::NAN)).collect();
            let some = |n: &str| head.iter().position(|h| *h == n).map_or(f64::NAN, |i| v[i]);
            let g = |n: &str| {
                assert!(head.contains(&n), "column {n}");
                some(n)
            };
            Point {
                rpm: g("rpm"),
                bmep: g("bmep_bar"),
                bsfc: g("bsfc_g_kwh"),
                // The exhaust gas analysis is poor with much excess air: air meter of the diesel.
                air: if diesel { g("air_g_s") } else { g("fuel_g_s") * g("lambda") * afr },
                air_meter: g("air_g_s"),
                map: g("map_kpa"),
                spark: g("spark_btdc"),
                lambda: g("lambda"),
                intake_phase: g("intake_phase"),
                exhaust_phase: g("exhaust_phase"),
                t_exh: {
                    let t: Vec<f64> = head.iter().zip(&v).filter(|(h, x)| h.starts_with("t_exh") && x.is_finite()).map(|(_, x)| *x).collect();
                    t.iter().sum::<f64>() / t.len() as f64
                },
                p_cat: g(if head.contains(&"p_exh_kpa") { "p_exh_kpa" } else { "p_cat_kpa" }),
                p_outlet: g("p_cat_kpa"),
                p_cell: g("p_cell_kpa"),
                t_cell: g("t_cell_c"),
                t_manifold: g("t_manifold_c"),
                fuel: g("fuel_g_s"),
                rail: some("rail_bar"),
                egr_valve: some("egr_valve"),
                ca50: some("ca50"),
                throttle: None,
            }
        })
        .collect()
}

/// Means over whole cycles: manifold and catalyst pressures, exhaust temperature as a thermocouple reads it.
#[derive(Default)]
struct Means {
    time: f64,
    map: f64,
    cat: f64,
    /// Convection to each thermocouple: `∫ h T dt`, `∫ h dt`.
    probe: Vec<[f64; 2]>,
    /// Temperature of the wall around each thermocouple, K.
    wall: Vec<f64>,
}

/// Diameter of the exhaust thermocouples, m: 1/8 inch sheath, the usual one on a test bed **[E]**.
const PROBE: f64 = 3.2e-3;
/// Emissivity of its oxidised sheath **[E]**.
const PROBE_EMISSIVITY: f64 = 0.8;

impl Means {
    /// Mean of what the thermocouples read, K: the convection from the gas balances the radiation to the wall. The
    /// conduction along the sheath is neglected **[S]**.
    fn probe_temperature(&self) -> f64 {
        let read = |(&[ht, h], &wall): (&[f64; 2], &f64)| {
            let excess = |t: f64| (h * t - ht) / self.time + PROBE_EMISSIVITY * 5.670e-8 * (t.powi(4) - wall.powi(4));
            let (mut lo, mut hi) = (200.0, 3000.0);
            for _ in 0..60 {
                let t = 0.5 * (lo + hi);
                if excess(t) > 0.0 { hi = t } else { lo = t }
            }
            lo
        };
        self.probe.iter().zip(&self.wall).map(read).sum::<f64>() / self.probe.len() as f64
    }

    /// Mean gas temperature weighted by the convection: a thermocouple without radiation, K.
    fn gas_temperature(&self) -> f64 {
        self.probe.iter().map(|p| p[0] / p[1]).sum::<f64>() / self.probe.len() as f64
    }
}

/// Simulates one measured point; `extra`: options of the program.
pub fn run(case: &Case, p: &Point, extra: &[(String, f64)], trace: Option<&str>) -> Result<Outcome, String> {
    let mut cfg = EngineConfig::from_toml(&case.engine).map_err(|e| e.to_string())?;
    let deg = |a: f64| Angle::new(a.to_radians());
    cfg.intake_law.opening = Angle::new(cfg.intake_law.opening.si() + deg(p.intake_phase).si());
    cfg.exhaust_law.opening = Angle::new(cfg.exhaust_law.opening.si() + deg(p.exhaust_phase).si());
    cfg.advance = p.spark.to_radians();
    (cfg.advance_start_speed, cfg.advance_full_speed) = (1.0, 2.0);
    let gas = GasModel::new(cfg.fuel.clone());
    if let Some(q) = &mut cfg.fuel_system.quantity {
        q.full_load = p.fuel * 1e-3 / (p.rpm / 120.0 * cfg.cylinders.len() as f64);
        // Smoke limit just under the measured mixture: it only acts while the air flow settles.
        (q.smoke_lambda, q.rated_speed, q.high_idle_speed) = (0.8 * p.air / p.fuel / gas.afr_st, 1e4, 2e4);
        cfg.fuel_system.rail_pressure = p.rail * 1e5;
        cfg.fuel_system.start_of_injection = (720.0 - p.spark).to_radians();
    } else {
        cfg.phi = 1.0 / p.lambda;
    }
    cfg.ambient_pressure = p.p_cell * 1e3;
    cfg.ambient_temperature = p.t_cell + 273.15;
    cfg.threads = 1;
    cfg.cyclic_variability = 0.0;
    for (k, v) in extra {
        match k.as_str() {
            "flame" => cfg.flame_constant = *v,
            "unburned" => cfg.unburned_fuel = *v,
            "heat_scale" => cfg.woschni.scale = *v,
            "intake_shift" => cfg.intake_law.opening = Angle::new(cfg.intake_law.opening.si() + deg(*v).si()),
            "exhaust_shift" => cfg.exhaust_law.opening = Angle::new(cfg.exhaust_law.opening.si() + deg(*v).si()),
            "prandtl" => cfg.flame_prandtl = *v,
            "dissociation" => cfg.dissociation = *v > 0.0,
            _ => sim_core::params::set(&mut cfg, k, *v).map_err(|e| format!("{k}: {e}"))?,
        }
    }
    impose(case, &mut cfg, p);
    let full = case.turbine.is_some() || p.map > p.p_cell - 2.0;
    // First guess from a throttle whose flow area grows with the square of its opening.
    cfg.throttle = if full { 1.0 } else { p.throttle.unwrap_or(0.35 * (p.rpm / 2000.0 * p.map / 100.0).sqrt()) };
    let omega = p.rpm * std::f64::consts::TAU / 60.0;
    let mut e = Engine::new(cfg, omega).map_err(|e| e.to_string())?;
    e.set_speed(omega);
    // The throttle is adjusted every cycle, as a test bench does, until the manifold pressure holds; the walls reach their
    // steady state in between.
    hold_turbine(case, &mut e, p, 0, true)?;
    e.warm_up(2).map_err(|e| e.to_string())?;
    hold_turbine(case, &mut e, p, 8, false)?;
    if !full {
        hold_map(case, &mut e, p, if p.throttle.is_some() { 3 } else { 12 }, 0.0)?;
    }
    e.warm_up(2).map_err(|e| e.to_string())?;
    recirculate(&mut e, p)?;
    hold_turbine(case, &mut e, p, 10, false)?;
    let fresh = recirculate(&mut e, p)?;
    if !full {
        hold_map(case, &mut e, p, 24, 0.1)?;
    }
    e.record_trace = true;
    e.run_cycles(3).map_err(|e| e.to_string())?;
    let mut o = Outcome::default();
    const N: usize = 4;
    let per_s = p.rpm / 120.0 * 1e3;
    for _ in 0..N {
        let m = means(case, &mut e, 1)?;
        let r = e.last_cycle.clone().unwrap();
        let k = 1.0 / N as f64;
        o.bmep += k * r.bmep / 1e5;
        o.imep += k * r.imep / 1e5;
        o.fmep += k * r.fmep / 1e5;
        o.fuel += k * r.fuel_mass * per_s;
        o.air += k * fresh * r.air_mass * per_s;
        o.map += k * m.map / 1e3;
        o.p_cat += k * m.cat / 1e3;
        o.t_exh += k * (m.probe_temperature() - 273.15);
        o.t_gas += k * (m.gas_temperature() - 273.15);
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
    if let Some(path) = trace {
        let mut s = String::from("angle_deg,p_bar,t_u,t_b,x_b,flame_radius_mm,u_prime,lift_intake_mm,lift_exhaust_mm,mdot_intake,mdot_exhaust\n");
        for t in e.last_trace.iter() {
            s += &format!("{:.2},{:.4},{:.1},{:.1},{:.5},{:.3},{:.3},{:.3},{:.3},{:.5},{:.5}\n", t.angle_deg, t.p / 1e5, t.t_u, t.t_b, t.x_b, t.flame_radius * 1e3, t.u_prime, t.lift_intake * 1e3, t.lift_exhaust * 1e3, t.mdot_intake, t.mdot_exhaust);
        }
        std::fs::write(format!("{path}_{:.0}_{:.2}.csv", p.rpm, p.bmep), s).map_err(|e| e.to_string())?;
    }
    let vd = e.cfg.kin.displacement() * e.n_cylinders() as f64;
    o.bsfc = o.fuel * 3600.0 / (o.bmep * 1e5 * vd * p.rpm / 120.0 / 1e3);
    o.throttle = e.ducts.as_ref().unwrap().throttle;
    Ok(o)
}

/// Imposes the measured gas state at the open ends: the temperature of the manifold at the intake, and with a turbocharger
/// the pressures of the manifold and of the turbine outlet.
fn impose(case: &Case, cfg: &mut EngineConfig, p: &Point) {
    for link in &mut cfg.ducts.as_mut().expect("ducts").links {
        if let sim_core::engine::ducts::DuctLink::Open { track, outside, .. } = link {
            let intake = track == "intake";
            outside.temperature = intake.then_some(p.t_manifold + 273.15);
            outside.pressure = case.turbine.is_some().then_some(if intake { p.map } else { p.p_outlet } * 1e3);
        }
    }
}

/// Holds the measured manifold pressure with the throttle, for at most `cycles` cycles or until the pressure stays within
/// `tolerance` (kPa) for three cycles.
fn hold_map(case: &Case, e: &mut Engine, p: &Point, cycles: usize, tolerance: f64) -> Result<(), String> {
    let mut held = 0;
    for _ in 0..cycles {
        let map = means(case, e, 1)?.map / 1e3;
        held = if (map - p.map).abs() < tolerance { held + 1 } else { 0 };
        if held == 3 {
            break;
        }
        // Choked throttle: the pressure follows the flow area, the square of the opening; its effect vanishes as the pressure
        // reaches the ambient one. A third of the correction per cycle, for the filling time of the manifold.
        let slope = 2.0 * map * (4.0 * (1.0 - map / p.p_cell)).clamp(0.1, 1.0);
        let x = &mut e.ducts.as_mut().unwrap().throttle;
        *x = (*x * (0.33 * ((p.map - map) / slope).clamp(-1.0, 1.0)).exp()).min(1.0);
    }
    Ok(())
}

/// Adjusts the restriction of the turbine until the pressure ahead of it is the measured one.
fn hold_turbine(case: &Case, e: &mut Engine, p: &Point, cycles: usize, first: bool) -> Result<(), String> {
    let Some(name) = &case.turbine else { return Ok(()) };
    let target = (p.p_cat - p.p_outlet).max(0.2);
    // Restriction that gives this pressure with the measured flow and exhaust gas (motored engine: no measured flow).
    let density = p.p_cat * 1e3 / (287.0 * (p.t_exh + 273.15)) / 1.204;
    let expected = |f: &sim_core::network::AirFilter| {
        let dp = target * 1e3 * density * (f.rated_flow / ((p.air + p.fuel) * 1e-3)).powi(2);
        if dp.is_finite() { dp } else { f.rated_dp }
    };
    for i in 0..=cycles {
        let now = if i == 0 { target } else { (means(case, e, 1)?.cat / 1e3 - p.p_outlet).max(0.05) };
        let sys = std::sync::Arc::make_mut(&mut e.ducts.as_mut().unwrap().sys);
        let pipe = sys.pipes.iter().position(|q| q.name == *name).unwrap_or_else(|| panic!("pipe {name}"));
        for link in &mut sys.links {
            if let sim_core::engine::ducts::DuctLink::Filter { a, filter, .. } = link {
                if a.pipe == pipe {
                    let around = expected(filter);
                    if i == 0 && first {
                        filter.rated_dp = around;
                    }
                    filter.rated_dp = (filter.rated_dp * (target / now).clamp(0.4, 2.5).powf(0.7)).clamp(0.2 * around, 5.0 * around);
                }
            }
        }
    }
    Ok(())
}

/// Mixes exhaust gas with the air outside the intake until the fresh air drawn is the measured one: the share of recirculated
/// gas is not measured. The air flow is no longer a result at these points. Returns the share of the air drawn that is fresh:
/// the recirculated gas of a lean engine holds a lot of it.
fn recirculate(e: &mut Engine, p: &Point) -> Result<f64, String> {
    // Not a number: no recirculation on this engine.
    if p.egr_valve.is_nan() || p.egr_valve <= 0.5 {
        return Ok(1.0);
    }
    let link = {
        let links = &e.ducts.as_ref().unwrap().sys.links;
        links.iter().position(|l| matches!(l, sim_core::engine::ducts::DuctLink::Open { track, .. } if track == "intake")).expect("intake end")
    };
    let gas = GasModel::new(e.cfg.fuel.clone());
    let (fuel, air) = (p.fuel, p.air);
    let burned = (gas.afr_st + 1.0) * fuel / (air + fuel);
    let (mut y, mut share) = (0.0, 0.0);
    for _ in 0..4 {
        // Long enough to renew the gas of the plenum.
        let r = e.run_cycles(4).map_err(|e| e.to_string())?.unwrap();
        // Gas drawn: fresh air and recirculated gas, which holds some air itself.
        let drawn = r.air_mass / (1.0 - y) * p.rpm / 120.0 * 1e3;
        share = (1.0 - air / drawn).clamp(0.0, 0.7);
        y = share * burned;
        e.ducts.as_mut().unwrap().set_outside_gas(link, [1.0 - y, 0.0, y]);
    }
    Ok((1.0 - share) / (1.0 - y))
}

fn means(case: &Case, e: &mut Engine, cycles: usize) -> Result<Means, String> {
    let d = e.ducts.as_ref().unwrap();
    let volume = |n: &str| d.sys.volumes.iter().position(|v| v.name == n).unwrap_or_else(|| panic!("volume {n}"));
    let plenum = volume(&case.plenum);
    let cats: Vec<usize> = case.back_pressure.iter().map(|n| volume(n)).collect();
    let ports: Vec<usize> = case.probes.iter().map(|n| d.sys.pipes.iter().position(|q| q.name == *n).unwrap_or_else(|| panic!("pipe {n}"))).collect();
    let mut m = Means { probe: vec![[0.0; 2]; ports.len()], wall: ports.iter().map(|&q| *d.pipes[q].wall_temperatures().last().unwrap()).collect(), ..Means::default() };
    let start = e.theta();
    while e.theta() - start < cycles as f64 * e.cycle_angle() {
        e.step().map_err(|e| e.to_string())?;
        let dt = e.dt();
        let d = e.ducts.as_ref().unwrap();
        m.time += dt;
        m.map += d.volume_state(plenum).0 * dt;
        m.cat += cats.iter().map(|&c| d.volume_state(c).0).sum::<f64>() / cats.len() as f64 * dt;
        for (&q, probe) in ports.iter().zip(&mut m.probe) {
            let s = d.pipes[q].cell_state(d.pipes[q].n_cells() - 1);
            let mu = air_viscosity(s.t);
            let h = nusselt_to_h(churchill_bernstein((s.rho * s.u.abs() * PROBE / mu).max(1.0), 0.7), air_conductivity(s.t), PROBE) * dt;
            probe[0] += h * s.t;
            probe[1] += h;
        }
    }
    m.map /= m.time;
    m.cat /= m.time;
    Ok(m)
}

/// Motoring test (`motoring.csv`: throttle closed, no fuel above 1300 rpm): the simulated pumping work taken out of the
/// measured torque leaves the friction of the engine, fitted with the speed terms of the Chen–Flynn formula.
/// Friction from the points measured without combustion: measured loss less the simulated indicated loss.
fn motoring(name: &str) {
    let case = &Case::load(name);
    let steady: Vec<Point> = read_points(case).into_iter().filter(|p| p.bmep < 0.0).collect();
    // Speed, loss (bar), and the measured conditions when there are some.
    let rows: Vec<(f64, f64, Option<Point>)> = if steady.is_empty() {
        let vd = {
            let cfg = EngineConfig::from_toml(&case.engine).unwrap();
            cfg.kin.displacement() * cfg.cylinders.len() as f64
        };
        let text = std::fs::read_to_string(format!("{}/motoring.csv", case.dir)).unwrap();
        let rows = text.lines().skip(1).filter_map(|l| l.split_once(',')).map(|(a, b)| (a.parse().unwrap(), b.parse().unwrap()));
        rows.filter(|r: &(f64, f64)| r.0 > 1550.0).step_by(4).map(|(rpm, torque)| (rpm, -torque * 4.0 * std::f64::consts::PI / vd / 1e5, None)).collect()
    } else {
        steady.into_iter().map(|p| (p.rpm, -p.bmep, Some(p))).collect()
    };
    // Without measured conditions: cam phases of the idle points and three air flows around that of the closed throttle.
    let simulate = |rpm: f64, flow: f64, p: Option<&Point>| {
        let mut cfg = EngineConfig::from_toml(&case.engine).unwrap();
        let (intake, exhaust) = p.map_or((-24.0, 0.0), |p| (p.intake_phase, p.exhaust_phase));
        cfg.intake_law.opening = Angle::new(cfg.intake_law.opening.si() + intake.to_radians());
        cfg.exhaust_law.opening = Angle::new(cfg.exhaust_law.opening.si() + exhaust.to_radians());
        cfg.combustion = CombustionKind::Motoring;
        cfg.fuel_system.kind = sim_core::fuel::FuelSystemKind::Premixed;
        cfg.phi = 0.0;
        (cfg.threads, cfg.throttle) = (1, 0.05);
        if let Some(p) = p {
            impose(case, &mut cfg, p);
        }
        if case.turbine.is_some() {
            cfg.throttle = 1.0;
        }
        let omega = rpm * std::f64::consts::TAU / 60.0;
        let mut e = Engine::new(cfg, omega).unwrap();
        e.set_speed(omega);
        match p {
            Some(p) if case.turbine.is_some() => hold_turbine(case, &mut e, p, 25, true).unwrap(),
            Some(p) => hold_map(case, &mut e, p, 40, 0.1).unwrap(),
            None => {
                for _ in 0..12 {
                    let r = e.run_cycles(5).unwrap().unwrap();
                    let air = r.air_mass * rpm / 120.0 * 1e3;
                    let d = e.ducts.as_mut().unwrap();
                    d.throttle *= (flow / air.max(0.1)).sqrt().clamp(0.6, 1.6);
                }
            }
        }
        let r = e.run_cycles(3).unwrap().unwrap();
        let map = means(case, &mut e, 1).unwrap().map;
        (-r.imep / 1e5, r.p_max / 1e5, map / 1e3, r.air_mass * rpm / 120.0 * 1e3, e.cfg.kin.mean_piston_speed(omega))
    };
    let results: Vec<Vec<_>> = std::thread::scope(|s| {
        let simulate = &simulate;
        let jobs: Vec<_> = rows
            .iter()
            .map(|(rpm, _, p)| s.spawn(move || if p.is_some() { vec![simulate(*rpm, 0.0, p.as_ref())] } else { [1.0, 1.6, 2.5].map(|f| simulate(*rpm, f, None)).to_vec() }))
            .collect();
        jobs.into_iter().map(|j| j.join().unwrap()).collect()
    });
    println!("{:>5} {:>9} | simulated indicated loss -> friction (bar)", "rpm", "measured");
    for ((rpm, mep, _), r) in rows.iter().zip(&results) {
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
    let mut case = Case::load(&std::env::args().find_map(|a| a.strip_prefix("engine=").map(str::to_string)).unwrap_or(MAZDA.into()));
    let mut range = (1.5, f64::INFINITY);
    let mut guess: Option<String> = None;
    let mut trace: Option<String> = None;
    let mut chosen: Option<Vec<(f64, f64)>> = None;
    let mut extra = Vec::new();
    for a in std::env::args().skip(1) {
        match a.split_once('=') {
            Some(("every", v)) => every = v.parse().unwrap(),
            Some(("rpm", v)) => rpm = Some(v.parse::<f64>().unwrap()),
            Some(("csv", v)) => csv = Some(v.to_string()),
            Some(("engine", _)) => {}
            Some(("at", v)) => chosen = Some(v.split(',').filter_map(|p| p.split_once('/')).map(|(r, b)| (r.parse().unwrap(), b.parse().unwrap())).collect()),
            Some(("trace", v)) => trace = Some(v.into()),
            Some(("guess", v)) => guess = Some(std::fs::read_to_string(v).expect("previous comparison")),
            Some(("above", v)) => range.0 = v.parse().unwrap(),
            Some(("below", v)) => range.1 = v.parse().unwrap(),
            Some(("engine_toml", v)) => case.engine = std::fs::read_to_string(v).expect("engine file"),
            Some((k, v)) => extra.push((k.to_string(), v.parse::<f64>().unwrap())),
            None if a == "full" => full = true,
            None if a == "motoring" => return motoring(case.dir.rsplit('/').next().unwrap()),
            None => panic!("unknown option {a}"),
        }
    }
    let mut points: Vec<Point> = read_points(&case)
        .into_iter()
        // Idle and very light loads: the relative deviations mean little there.
        .filter(|p| (range.0..range.1).contains(&p.bmep) && rpm.is_none_or(|r| (p.rpm - r).abs() < 60.0) && (!full || p.map > p.p_cell - 2.5))
        .enumerate()
        .filter(|(i, _)| i % every == 0 || full)
        .map(|(_, p)| p)
        .collect();
    if let Some(wanted) = chosen {
        points = wanted.iter().map(|w| points.iter().min_by(|a, b| (a.rpm - w.0).hypot(100.0 * (a.bmep - w.1)).total_cmp(&(b.rpm - w.0).hypot(100.0 * (b.bmep - w.1)))).unwrap().clone()).collect();
    }
    if let Some(text) = guess {
        let head: Vec<&str> = text.lines().next().unwrap().split(',').collect();
        let col = |n: &str| head.iter().position(|h| *h == n).unwrap();
        for l in text.lines().skip(1) {
            let v: Vec<f64> = l.split(',').map(|x| x.parse().unwrap_or(f64::NAN)).collect();
            if let Some(p) = points.iter_mut().find(|p| (p.rpm - v[0]).abs() < 1.0 && (p.bmep - v[1]).abs() < 2e-3 && (p.map - v[col("map")]).abs() < 0.02) {
                p.throttle = Some(v[col("throttle")]);
            }
        }
    }
    let next = AtomicUsize::new(0);
    let done: Mutex<Vec<(usize, Result<Outcome, String>)>> = Mutex::new(Vec::new());
    let workers = std::thread::available_parallelism().map_or(4, |n| n.get().saturating_sub(3).max(1));
    std::thread::scope(|s| {
        for _ in 0..workers {
            s.spawn(|| loop {
                let i = next.fetch_add(1, Ordering::Relaxed);
                let Some(p) = points.get(i) else { break };
                let r = run(&case, p, &extra, trace.as_deref());
                done.lock().unwrap().push((i, r));
            });
        }
    });
    let mut done = done.into_inner().unwrap();
    done.sort_by_key(|d| d.0);
    println!("{:>5} {:>6} {:>5} {:>5} | {:>13} | {:>13} | {:>13} | {:>11} | {:>11} | {:>5} {:>5} {:>15} {:>5} {:>5} {:>5} {:>5} {:>5} {:>5} {:>5}", "rpm", "BMEP", "MAP", "adv", "air g/s", "BMEP bar", "BSFC g/kWh", "T exh °C", "p cat kPa", "IMEP", "FMEP", "10/50/90 %", "p_max", "resid", "heat", "T ivc", "tumbl", "u'/Sp", "knock");
    // Relative deviations: air (from fuel and lambda, then from the meter), BMEP, BSFC; absolute: manifold pressure (quality of the throttle setting), exhaust
    // temperature, catalyst pressure.
    let mut dev: Vec<(usize, [f64; 7], bool)> = Vec::new();
    let mut out = String::from("rpm,bmep,bmep_sim,air,air_sim,bsfc,bsfc_sim,t_exh,t_exh_sim,map,map_sim,p_cat,p_cat_sim,imep_sim,fmep_sim,p_max_sim,ca50,b10,b50,b90,residual,heat,throttle,t_gas_sim,overlap,air_meter\n");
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
        let d = [rel(o.air, p.air), rel(o.air, p.air_meter), rel(o.bmep, p.bmep), rel(o.bsfc, p.bsfc), o.map - p.map, o.t_exh - p.t_exh, o.p_cat - p.p_cat];
        dev.push((*i, d, o.knock.is_some()));
        println!(
            "{:>5.0} {:>6.2} {:>5.1} {:>5.1} | {:>6.2} {:>+5.1}% | {:>6.2} {:>+5.1}% | {:>6.1} {:>+5.1}% | {:>5.0} {:>+5.0} | {:>5.1} {:>+5.1} | {:>5.2} {:>5.2} {:>4.0}/{:>4.0}/{:>4.0}  {:>5.1} {:>5.3} {:>5.3} {:>5.0} {:>5.2} {:>5.2} {}",
            p.rpm, p.bmep, o.map, p.spark, o.air, d[0], o.bmep, d[2], o.bsfc, d[3], o.t_exh, d[5], o.p_cat, d[6], o.imep, o.fmep, o.burn[0], o.burn[1], o.burn[2], o.p_max, o.residual, o.heat, o.t_ivc, o.motion[0], o.motion[1],
            o.knock.map_or("    -".into(), |k| format!("{k:>5.0}"))
        );
        out += &format!("{:.0},{:.3},{:.3},{:.3},{:.3},{:.1},{:.1},{:.0},{:.0},{:.2},{:.2},{:.2},{:.2},{:.3},{:.3},{:.1},{:.1},{:.1},{:.1},{:.1},{:.3},{:.3},{:.4},{:.0},{:.1},{:.3}\n", p.rpm, p.bmep, o.bmep, p.air, o.air, p.bsfc, o.bsfc, p.t_exh, o.t_exh, p.map, o.map, p.p_cat, o.p_cat, o.imep, o.fmep, o.p_max, p.ca50, o.burn[0], o.burn[1], o.burn[2], o.residual, o.heat, o.throttle, o.t_gas, case.overlap - p.intake_phase + p.exhaust_phase, p.air_meter);
    }
    if let Some(path) = csv {
        std::fs::write(path, out).unwrap();
    }
    println!("\nmean / RMS deviation            points |     air flow % |  (air meter) % |         BMEP % |         BSFC % |    MAP set kPa |    T exhaust K |  p exhaust kPa | knock");
    let overlap = |p: &Point| case.overlap - p.intake_phase + p.exhaust_phase;
    type Pick<'a> = Box<dyn Fn(&Point) -> bool + 'a>;
    let groups: [(&str, Pick); 8] = [
        ("all", Box::new(|_| true)),
        ("below 3 bar", Box::new(|p| p.bmep < 3.0)),
        ("  overlap below 10 deg", Box::new(|p| p.bmep < 3.0 && overlap(p) < 10.0)),
        ("  overlap from 10 deg", Box::new(|p| p.bmep < 3.0 && overlap(p) >= 10.0)),
        ("3 to 5 bar", Box::new(|p| (3.0..5.0).contains(&p.bmep))),
        ("5 to 9 bar", Box::new(|p| (5.0..9.0).contains(&p.bmep))),
        ("from 9 bar", Box::new(|p| p.bmep >= 9.0)),
        ("from 5 bar", Box::new(|p| p.bmep >= 5.0)),
    ];
    for (name, pick) in &groups {
        let g: Vec<_> = dev.iter().filter(|d| pick(&points[d.0])).collect();
        if g.is_empty() {
            continue;
        }
        let n = g.len() as f64;
        print!("{name:<30} {:>7} |", g.len());
        for k in 0..7 {
            let m = g.iter().map(|d| d.1[k]).sum::<f64>() / n;
            print!(" {m:>+6.1} / {:>5.1} |", (g.iter().map(|d| d.1[k] * d.1[k]).sum::<f64>() / n).sqrt());
        }
        println!(" {:>4.0} %", 100.0 * g.iter().filter(|d| d.2).count() as f64 / n);
    }
}
