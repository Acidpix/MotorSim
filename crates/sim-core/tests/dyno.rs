//! Power dynamometer: full-load torque and power of engines of the library, automatic sequence.

use sim_core::engine::dyno::{Bench, DynoEnd, DynoPhase, DynoPoint, DynoRun, full_load, speed_range, top_speed};
use sim_core::engine::{Engine, EngineConfig};
use sim_core::load::Load;
use std::f64::consts::TAU;
use std::sync::atomic::AtomicBool;

const RPM: f64 = 60.0 / TAU;

/// Preset as the interface opens it: pedal released.
fn preset(name: &str) -> EngineConfig {
    let mut c = EngineConfig::load(format!("{}/../../presets/{name}.toml", env!("CARGO_MANIFEST_DIR"))).unwrap();
    c.throttle = 0.0;
    c.threads = 2;
    c
}

/// Brake mean effective pressure of a torque, bar.
fn bmep(c: &EngineConfig, torque: f64) -> f64 {
    torque * c.cycle_angle() / (c.kin.displacement() * c.cylinders.len() as f64) / 1e5
}

/// Bottom, middle and top of the useful range: positive, plausible for the kind of engine, P = T ω.
fn steady_points(name: &str, plausible: std::ops::Range<f64>) {
    let c = preset(name);
    let (lo, hi) = speed_range(&c);
    for x in [0.02, 0.5, 0.95] {
        let w = lo + x * (hi - lo);
        let (r, settled) = Bench::new(&c, w).unwrap().settle().unwrap();
        println!("{name} {:.0} rpm: {:.1} N·m, {:.1} kW, BMEP {:.1} bar", r.rpm, r.torque, r.power / 1e3, r.bmep / 1e5);
        assert!(settled, "{name} at {:.0} rpm", w * RPM);
        assert!(plausible.contains(&bmep(&c, r.torque)), "{name} at {:.0} rpm: {:.1} N·m", w * RPM, r.torque);
        assert!((r.power / (r.torque * w) - 1.0).abs() < 1e-3);
    }
}

#[test]
#[cfg_attr(debug_assertions, ignore)]
fn full_load_is_positive_single() {
    steady_points("single_cylinder_4t_si_ducts", 4.0..14.0);
}

#[test]
#[cfg_attr(debug_assertions, ignore)]
fn full_load_is_positive_inline_four() {
    steady_points("inline4_4t_si", 7.0..14.0);
}

#[test]
#[cfg_attr(debug_assertions, ignore)]
fn full_load_is_positive_turbo() {
    steady_points("inline4_4t_si_turbo", 7.0..25.0);
}

#[test]
#[cfg_attr(debug_assertions, ignore)]
fn full_load_is_positive_diesel_and_two_stroke() {
    steady_points("single_cylinder_4t_diesel", 5.0..12.0);
    steady_points("single_cylinder_2t_125_gp", 1.5..12.0);
}

/// Motoring stays negative: nothing is clamped, only the pedal differs from the full-load point.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn released_pedal_is_engine_braking() {
    let c = preset("inline4_4t_si");
    let mut b = Bench::new(&c, 3000.0 / RPM).unwrap();
    assert!(b.settle().unwrap().0.torque > 150.0);
    b.engine.ducts.as_mut().unwrap().throttle = 0.0;
    let r = b.settle().unwrap().0;
    assert!(r.torque < -15.0 && r.power < 0.0, "{} N·m", r.torque);
}

#[test]
fn ranges_stop_where_the_fuel_or_spark_is_cut() {
    let rpm = |n: &str| {
        let (a, b) = speed_range(&preset(n));
        ((a * RPM).round(), (b * RPM).round())
    };
    assert_eq!(rpm("inline4_4t_si"), (1360.0, 6800.0));
    assert_eq!(rpm("single_cylinder_4t_diesel"), (1000.0, 3600.0)); // governor
    assert_eq!(rpm("single_cylinder_2t_125_gp"), (6500.0, 13_000.0));
    assert_eq!(rpm("../validation/reference/single_cylinder_4t_si"), (1000.0, 5000.0)); // no limiter
    assert_eq!(full_load(&preset("inline4_4t_si")).throttle, 1.0);
}

fn prepared(c: &EngineConfig) -> Engine {
    DynoRun::prepare(c, &AtomicBool::new(false)).unwrap().unwrap()
}

/// Runs the sequence to its end; `each` is called after every step.
fn run(e: &mut Engine, mut each: impl FnMut(&mut DynoRun, &mut Engine)) -> DynoRun {
    let mut r = DynoRun::start(e);
    while r.is_running() {
        e.step().unwrap();
        r.step(e);
        each(&mut r, e);
    }
    // Left idling: pedal and brake released.
    assert_eq!((e.ducts.as_ref().unwrap().throttle, e.load), (0.0, Load::Free));
    r
}

/// Rising speed without holes, no jump between neighbours, everywhere a pulling engine.
fn continuous(name: &str, c: &EngineConfig, p: &[DynoPoint], plausible: std::ops::Range<f64>) {
    let (lo, hi) = speed_range(c);
    let span = (hi - lo) * RPM;
    println!("{name}: {:?}", p.iter().step_by(5).map(|q| (q.rpm.round(), (q.torque * 10.0).round() / 10.0)).collect::<Vec<_>>());
    assert!(p.len() > 70, "{} points", p.len());
    assert!(p[0].rpm < lo * RPM + 0.03 * span && p[p.len() - 1].rpm > hi * RPM - 0.03 * span);
    let peak = p.iter().map(|q| q.torque).fold(0.0, f64::max);
    for q in p.windows(2) {
        let step = q[1].rpm - q[0].rpm;
        assert!(step > 0.0 && step < 0.025 * span, "{name}: {:.0} then {:.0} rpm", q[0].rpm, q[1].rpm);
        assert!((q[1].torque - q[0].torque).abs() < 0.1 * peak, "{name}: {:.1} then {:.1} N·m at {:.0} rpm", q[0].torque, q[1].torque, q[1].rpm);
    }
    for q in p {
        assert!(plausible.contains(&bmep(c, q.torque)), "{name} at {:.0} rpm: {:.1} N·m", q.rpm, q.torque);
        assert!((q.power / (q.torque * q.rpm / RPM) - 1.0).abs() < 1e-9);
    }
}

/// Two whole sequences in a row give the same curve; energy balance of the sweep: what the measured torque gives over
/// the crank angle is what the brake absorbs and what accelerates the crank.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn single_sequence_is_continuous_repeatable_and_balanced() {
    let c = preset("single_cylinder_4t_si_ducts");
    let curve = || {
        let mut e = prepared(&c);
        let (mut cycles, mut measured, mut absorbed, mut counted, mut start) = (0, 0.0, 0.0, 0, 0.0);
        let energy = |e: &Engine| e.cfg.crank.kinetic_energy(&e.cfg.kin, e.theta(), e.omega(), &[e.firing_angle(0)], 0.0);
        let mut gain = 0.0;
        let r = run(&mut e, |r, e| {
            if r.phase() != DynoPhase::Sweeping {
                return;
            }
            let closed = e.cycles != cycles;
            cycles = e.cycles;
            if counted > 0 || closed {
                if closed {
                    if counted == 0 {
                        start = energy(e);
                    } else {
                        measured += e.last_cycle.as_ref().unwrap().torque * e.cycle_angle();
                        gain = energy(e) - start;
                    }
                    counted += 1;
                    if counted % 200 == 0 {
                        let out = absorbed + gain;
                        assert!((measured / out - 1.0).abs() < 0.01, "measured {measured:.0} J, brake and crank {out:.0} J");
                    }
                }
                absorbed += e.load.torque_peek(e.omega()) * e.omega() * e.dt();
            }
        });
        assert!(counted > 600);
        r
    };
    let (a, b) = std::thread::scope(|s| {
        let other = s.spawn(curve);
        (curve(), other.join().unwrap())
    });
    continuous("single", &c, a.points(), 4.0..14.0);
    assert_eq!(a.phase(), DynoPhase::Finished(DynoEnd::RevLimiter));
    assert_eq!(a.points(), b.points());
}

#[test]
#[cfg_attr(debug_assertions, ignore)]
fn inline_four_sequence_is_continuous() {
    let c = preset("inline4_4t_si");
    let r = run(&mut prepared(&c), |_, _| {});
    continuous("inline four", &c, r.points(), 7.0..14.0);
}

#[test]
#[cfg_attr(debug_assertions, ignore)]
fn turbo_sequence_is_continuous() {
    let c = preset("inline4_4t_si_turbo");
    let r = run(&mut prepared(&c), |_, _| {});
    continuous("turbo", &c, r.points(), 7.0..25.0);
    let peak = r.points().iter().max_by(|a, b| a.torque.total_cmp(&b.torque)).unwrap();
    assert!(peak.rpm > 2500.0 && peak.torque > 1.6 * r.points()[0].torque, "boost: {peak:?}");
}

/// Ends other than the top of the range: the points already measured stay, the engine is let go.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn stops_cleanly() {
    let c = preset("single_cylinder_4t_si_ducts");
    let warm = prepared(&c);
    // The user stops it.
    let r = run(&mut warm.clone(), |r, e| {
        if r.points().len() == 5 {
            r.finish(e, DynoEnd::Stopped);
        }
    });
    assert_eq!((r.phase(), r.points().len()), (DynoPhase::Finished(DynoEnd::Stopped), 5));
    // No spark any more: it stalls.
    let r = run(&mut warm.clone(), |r, e| e.ignition = r.points().len() < 5);
    assert_eq!(r.phase(), DynoPhase::Finished(DynoEnd::Stalled));
    // Limiter lowered under way.
    let mut e = warm;
    e.cfg.rev_limit = 2500.0 / RPM;
    let r = run(&mut e, |_, _| {});
    assert_eq!(r.phase(), DynoPhase::Finished(DynoEnd::RevLimiter));
    assert!(r.points().iter().all(|p| p.torque > 0.0 && p.rpm < 2500.0));
    assert!((top_speed(&e.cfg) * RPM - 2500.0).abs() < 1e-6);
    // Preparation given up.
    assert!(DynoRun::prepare(&c, &AtomicBool::new(true)).unwrap().is_none());
}
