//! Swirl, tumble and turbulence of the charge in running engines (architecture §38).

use sim_core::engine::{CycleResult, Engine, EngineConfig, TracePoint};
use sim_core::params;
use std::f64::consts::TAU;

const SI: &str = include_str!("../../../presets/single_cylinder_4t_si_ducts.toml");
const DIESEL: &str = include_str!("../../../presets/single_cylinder_4t_diesel.toml");
const RPM: f64 = 3000.0;

fn cfg(text: &str) -> EngineConfig {
    let mut c = EngineConfig::from_toml(text).unwrap();
    (c.cyclic_variability, c.knock, c.throttle) = (0.0, false, 1.0);
    c
}

fn run(c: EngineConfig) -> (CycleResult, Vec<TracePoint>) {
    let mut e = Engine::new(c, RPM * TAU / 60.0).unwrap();
    e.record_trace = true;
    let r = e.run_cycles(6).unwrap().unwrap();
    (r, e.last_trace.to_vec())
}

fn at(t: &[TracePoint], deg: f64) -> TracePoint {
    *t.iter().min_by(|a, b| (a.angle_deg - deg).abs().total_cmp(&(b.angle_deg - deg).abs())).unwrap()
}

fn burn(r: &CycleResult) -> f64 {
    r.burn_angles[2].unwrap() - r.burn_angles[0].unwrap()
}

/// Turbulence at TDC over the mean piston speed: 0.28 without tumble, 0.51 with the default ports (measured: 0.3 to 0.5 in
/// Hansen 1991, 0.5 at most in pancake chambers, Hayder, Varna and Bracco 1985; 0.45 to 0.6, SAE 860023). The tumble adds
/// to it, up to twice and more at 30° before TDC (as measured by PIV), and speeds the combustion up.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn tumble_speeds_up_the_combustion() {
    let mut out = vec![];
    for tumble in [0.0, 0.15, 0.4] {
        let mut c = cfg(SI);
        c.charge_motion.tumble = tumble;
        let sp = c.kin.mean_piston_speed(RPM * TAU / 60.0);
        let (r, t) = run(c);
        let peak = t.iter().filter(|t| (-130.0..0.0).contains(&t.angle_deg)).map(|t| t.tumble_ratio).fold(0.0, f64::max);
        out.push((at(&t, 0.0).u_prime / sp, burn(&r), at(&t, -130.0).tumble_ratio, peak, at(&t, 0.0).tumble_ratio, at(&t, -30.0).u_prime / sp));
    }
    println!("{out:?}");
    assert!((0.25..0.5).contains(&out[0].0) && (0.4..0.6).contains(&out[1].0));
    assert!(out[2].0 > 1.05 * out[1].0);
    // Breakdown before TDC: the most turbulence some 30° before it.
    assert!(out[1].5 > 1.5 * out[0].5 && out[2].5 > 1.12 * out[1].5);
    assert!(out[2].1 < 0.95 * out[0].1 && out[1].1 < out[0].1);
    // Default ports: tumble ratio 1–1.5 at valve closing, spin-up, breakdown before TDC.
    let (_, _, ivc, peak, tdc, _) = out[1];
    assert!((1.0..1.5).contains(&ivc) && peak > 1.05 * ivc && tdc < 0.5 * peak);
}

/// History of the turbulent kinetic energy over its value at TDC, against the 3D CFD of two turbocharged engines at 1500 rpm
/// (M. Guarnieri, thesis, Politecnico di Torino, 2018, figs. 5.3 and 5.31, read on the curves): 2.2 and 3.0 at BDC, 1.35 and
/// 1.45 at 90° before TDC, then a second peak of 1.7 to 2.0 near 30 to 35° before TDC, where the tumble breaks down.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn turbulence_follows_the_published_cfd() {
    let t = run(cfg(SI)).1;
    let k = |deg: f64| (at(&t, deg).u_prime / at(&t, 0.0).u_prime).powi(2);
    let second = t.iter().filter(|p| (-80.0..0.0).contains(&p.angle_deg)).max_by(|a, b| a.u_prime.total_cmp(&b.u_prime)).unwrap().angle_deg;
    println!("k/k(TDC): BDC {:.2}, -90° {:.2}, peak {:.2} at {second:.0}°", k(-180.0), k(-90.0), k(second));
    assert!((1.6..4.0).contains(&k(-180.0)));
    assert!((1.1..1.9).contains(&k(-90.0)));
    assert!((1.4..2.6).contains(&k(second)) && (-50.0..-20.0).contains(&second));
}

/// One intake valve kept shut: the other one, beside the axis, swirls the charge.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn a_closed_intake_valve_makes_swirl() {
    let mut c = cfg(SI);
    let both = at(&run(c.clone()).1, -130.0).swirl_ratio.abs();
    let i = c.layout.valves.iter().position(|v| v.kind == sim_core::flow::valve::ValveKind::Intake).unwrap();
    c.layout.valves[i].lift_scale = 0.0;
    let one = at(&run(c).1, -130.0).swirl_ratio.abs();
    println!("swirl ratio: both valves {both:.2}, one {one:.2}");
    assert!(one > 0.5 && one > 3.0 * both);
}

/// Gasoline direct injection: the jet stirs the charge. During the intake stroke its turbulence has died out
/// at the spark; late in the compression it has not.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn direct_injection_stirs_the_charge() {
    let mut c = cfg(SI);
    params::set(&mut c, "fuel_system.type", 2.0).unwrap();
    let u = |start: f64, bar: f64| {
        let mut c = c.clone();
        c.fuel_system.start_of_injection = f64::to_radians(start);
        // Same fuel at another pressure: the injector keeps its rated flow.
        let ratio = bar * 1e5 / c.fuel_system.rail_pressure;
        c.fuel_system.rail_pressure *= ratio;
        c.fuel_system.injector.dp_rated *= ratio;
        let (r, t) = run(c);
        println!("SOI {start}° {bar} bar: IMEP {:.2} bar, u′ −270° {:.2}, −20° {:.2} m/s", r.imep / 1e5, at(&t, -270.0).u_prime, at(&t, -20.0).u_prime);
        assert!(r.imep > 9e5);
        (at(&t, -270.0).u_prime, at(&t, -20.0).u_prime)
    };
    let (weak, strong) = (u(420.0, 50.0), u(420.0, 200.0));
    let late = u(620.0, 200.0);
    assert!(strong.0 > weak.0, "stirring grows with the pressure");
    assert!((strong.1 / weak.1 - 1.0).abs() < 0.1, "early injection forgotten at the spark");
    assert!(late.1 > 1.1 * strong.1, "late injection still felt at the spark");
}

/// Diesel: swirl ratio near 2 at valve closing, spun up in the bowl; the sprays add turbulence near TDC.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn diesel_swirl_and_sprays() {
    let c = cfg(DIESEL);
    let (r, t) = run(c.clone());
    let (ivc, tdc) = (at(&t, -130.0).swirl_ratio, at(&t, 0.0).swirl_ratio);
    let mut soft = c;
    soft.fuel_system.injector.dp_rated *= 0.25;
    soft.fuel_system.rail_pressure *= 0.25;
    let (_, ts) = run(soft);
    let peak = |t: &[TracePoint]| t.iter().filter(|t| (0.0..30.0).contains(&t.angle_deg)).map(|t| t.u_prime).fold(0.0, f64::max);
    println!("IMEP {:.2} bar, swirl {ivc:.2} → {tdc:.2}, u′ max {:.2} (800 bar), {:.2} (200 bar)", r.imep / 1e5, peak(&t), peak(&ts));
    assert!((1.4..3.6).contains(&ivc) && tdc > 1.2 * ivc);
    assert!(peak(&t) > 1.1 * peak(&ts));
}

/// The algebraic correlation stays available and the port settings follow the model.
#[test]
fn the_model_can_be_switched_off() {
    let mut c = cfg(SI);
    assert!(params::registry(&c).iter().any(|p| p.id == "charge_motion.tumble"));
    params::set(&mut c, "charge_motion.model", 0.0).unwrap();
    assert!(!params::registry(&c).iter().any(|p| p.id == "charge_motion.tumble"));
    assert_eq!(Engine::new(c, 100.0).unwrap().charge_motion_of(0), [0.0; 3]);
}

/// Intake backfires after very slow burns: the end gas of the runner explodes at 2500 K beside the open throttle.
/// The restriction must not empty the light end cell in one step (it diverged before `limit_exchange`).
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn intake_backfires_do_not_diverge() {
    let backfires: usize = std::thread::scope(|s| {
        let jobs: Vec<_> = [(0.26, 3000.0, 1.0), (0.18, 1500.0, 1.0), (0.21, 2000.0, 2.0), (0.18, 3000.0, 2.0), (0.24, 3000.0, 1.0)]
            .map(|(constant, rpm, rate)| {
                s.spawn(move || {
                    let mut c = cfg(SI);
                    (c.flame_constant, c.rate_multiplier, c.threads) = (constant, rate, 1);
                    c.cyclic_variability = 0.1;
                    let mut e = Engine::new(c, rpm * TAU / 60.0).unwrap();
                    e.run_cycles(12).unwrap();
                    assert!(e.thermo().p.is_finite());
                    usize::from(e.ducts.as_ref().unwrap().burned_fuel()[0] > 1e-7)
                })
            })
            .into_iter()
            .collect();
        jobs.into_iter().map(|j| j.join().unwrap()).sum()
    });
    assert!(backfires > 0, "no backfire: the test checks nothing");
}
