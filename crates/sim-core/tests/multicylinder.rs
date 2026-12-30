//! Milestone 5: multi-cylinder engine, manifolds, silencer, cooling.

use sim_core::engine::{Engine, EngineConfig};
use sim_core::units::AngularVelocity;

fn cfg() -> EngineConfig {
    EngineConfig::load(concat!(env!("CARGO_MANIFEST_DIR"), "/../../presets/inline4_4t_si.toml")).unwrap()
}

fn rpm(v: f64) -> f64 {
    AngularVelocity::from_rpm(v).0
}

#[test]
fn inline_four_fires_every_180_degrees() {
    let c = cfg();
    let deg: Vec<f64> = c.cylinders.iter().map(|p| p.firing_angle.to_degrees().round()).collect();
    // Order 1-3-4-2: cylinder 1 at 0°, 3 at 180°, 4 at 360°, 2 at 540°.
    assert_eq!(deg, vec![0.0, 540.0, 180.0, 360.0]);
}

/// Whole system with four cylinders, plenum, air filter, 4-2-1 manifold and perforated silencer:
/// mass and energy balances close (open ends, piston work, friction and heat to ambient tracked).
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn four_cylinder_engine_conserves_mass_and_energy() {
    for multirate in [false, true] {
        conserves_mass_and_energy(EngineConfig { multirate, ..cfg() });
    }
}

fn conserves_mass_and_energy(c: EngineConfig) {
    let mut e = Engine::new(c, rpm(3000.0)).unwrap();
    e.run_cycles(1).unwrap();
    let snap = |e: &Engine| {
        let d = e.ducts.as_ref().unwrap();
        let net = &e.walls.net;
        let t = e.totals();
        let mass = e.cylinders_mass() + d.gas_mass() - d.boundary_mass.iter().sum::<f64>();
        let energy = e.cylinders_energy() + d.gas_energy() + net.stored_energy() + net.energy_to_boundaries() + net.pending_deposits() + e.undeposited_wall_heat() + d.wall_side_energy()
            - d.boundary_energy
            + t.work
            + t.chemical_loss
            - t.friction;
        (mass, energy, e.cylinders_energy().abs() + d.gas_energy().abs() + net.stored_energy().abs() + d.wall_side_energy().abs())
    };
    let (m0, e0, scale) = snap(&e);
    e.run_cycles(2).unwrap();
    // At any step, not only at the end of a cycle.
    for _ in 0..5 {
        let (m1, e1, _) = snap(&e);
        assert!((m1 - m0).abs() < 1e-11 * m0, "mass drift {} kg of {m0}", m1 - m0);
        assert!((e1 - e0).abs() < 1e-12 * scale, "energy drift {} J (scale {scale})", e1 - e0);
        e.step().unwrap();
    }
}

/// The parallel step (worker pool) gives bit-for-bit the serial result.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn parallel_step_is_bit_identical_to_serial() {
    let run = |threads: usize| {
        let mut c = cfg();
        c.threads = threads;
        let mut e = Engine::new(c, rpm(4000.0)).unwrap();
        assert_eq!(e.ducts.as_ref().unwrap().threads(), threads);
        for _ in 0..3000 {
            e.step().unwrap();
        }
        let d = e.ducts.as_ref().unwrap();
        let cells: Vec<f64> = d.pipes.iter().flat_map(|p| (0..p.n_cells()).map(|i| p.cell(i).p).collect::<Vec<_>>()).collect();
        let cyl: Vec<f64> = (0..e.n_cylinders()).map(|c| e.cylinder_thermo(c).p).collect();
        (cells, cyl, e.omega())
    };
    let (a, b) = (run(1), run(4));
    assert_eq!(a.1, b.1);
    assert_eq!(a.0, b.0);
    assert_eq!(a.2, b.2);
}

/// A clone (as the real-time runtime and its checkpoints hold) keeps the thread count and continues
/// bit-for-bit like the original.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn clone_keeps_threads_and_results() {
    let mut c = cfg();
    c.threads = 3;
    let mut e = Engine::new(c, rpm(4000.0)).unwrap();
    for _ in 0..500 {
        e.step().unwrap();
    }
    let mut copy = e.clone();
    assert_eq!(copy.ducts.as_ref().unwrap().threads(), 3);
    // Shown before its first step, after a rewind in pause.
    assert_eq!(copy.snapshot(), e.snapshot());
    let mut serial = e.clone();
    serial.set_threads(1);
    assert_eq!(serial.ducts.as_ref().unwrap().threads(), 1);
    for _ in 0..1000 {
        e.step().unwrap();
        copy.step().unwrap();
        serial.step().unwrap();
    }
    for other in [&copy, &serial] {
        assert_eq!(e.omega(), other.omega());
        assert_eq!(e.theta(), other.theta());
        for k in 0..e.n_cylinders() {
            assert_eq!(e.cylinder_thermo(k).p, other.cylinder_thermo(k).p);
        }
    }
}

/// Slow pipes advanced every second step: same result for any thread count, a copy made between the two
/// steps of the slow pipes continues like the original, and the cycle stays that of the full computation.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn two_rates_are_deterministic_and_keep_the_cycle() {
    let build = |multirate: bool, threads: usize| Engine::new(EngineConfig { multirate, threads, ..cfg() }, rpm(4000.0)).unwrap();
    let (mut a, mut b) = (build(true, 1), build(true, 4));
    assert!(a.ducts.as_ref().unwrap().slow_pipes().iter().any(|s| *s));
    let run = |e: &mut Engine, n: usize| (0..n).for_each(|_| e.step().unwrap());
    run(&mut a, 1501);
    run(&mut b, 1501);
    let mut c = a.clone();
    for e in [&mut a, &mut b, &mut c] {
        run(e, 1500);
    }
    for other in [&b, &c] {
        assert_eq!(a.ducts.as_ref().unwrap().gas_energy(), other.ducts.as_ref().unwrap().gas_energy());
        for k in 0..4 {
            assert_eq!(a.cylinder_thermo(k).p, other.cylinder_thermo(k).p);
        }
    }
    let cycle = |multirate: bool| {
        let mut e = build(multirate, 0);
        e.run_cycles(6).unwrap();
        let r = e.last_cycle.clone().unwrap();
        (r.imep, r.volumetric_efficiency)
    };
    let (full, two) = (cycle(false), cycle(true));
    assert!((two.0 / full.0 - 1.0).abs() < 2e-3 && (two.1 / full.1 - 1.0).abs() < 2e-3, "IMEP, VE: {full:?} -> {two:?}");
}

/// The inline-4 runs with all four cylinders contributing evenly at full load.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn cylinders_share_the_load() {
    let mut e = Engine::new(cfg(), rpm(3000.0)).unwrap();
    e.warm_up(1).unwrap();
    let r = e.run_until_converged(0.01, 15).unwrap().unwrap();
    assert_eq!(r.cylinders.len(), 4);
    let mean = r.imep;
    for c in &r.cylinders {
        assert!((c.imep - mean).abs() < 0.15 * mean, "cylinder IMEP {} vs mean {mean}", c.imep);
    }
    // Plausible naturally aspirated full-load values (Heywood 1988 §1.8, §15: BMEP 8.5–12 bar).
    assert!(r.bmep > 8e5 && r.bmep < 13e5, "BMEP {} bar", r.bmep / 1e5);
}

/// Air cooling (architecture §23.5): no coolant node, a crankcase node between oil and barrels, and
/// more cooling air gives a cooler head (head/barrel balance: ARCHITECTURE.md §27.7).
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn air_cooled_engine_has_no_coolant_and_cools_with_air() {
    let base = std::fs::read_to_string(concat!(env!("CARGO_MANIFEST_DIR"), "/../../presets/single_cylinder_4t_si_ducts.toml")).unwrap();
    let head = |blower: &str| {
        let text = base.replace("[thermal]", &format!("[cooling]\ntype = \"air\"\nblower = true\nblower_air_speed = \"{blower}\"\n\n[thermal]"));
        let mut e = Engine::new(EngineConfig::from_toml(&text).unwrap(), rpm(4000.0)).unwrap();
        assert!(e.walls.coolant.is_none());
        assert!(e.walls.coolant_temperature().is_none());
        e.warm_up(1).unwrap();
        assert!(e.walls.crankcase.is_some());
        e.walls.head_temperature()
    };
    let (slow, fast) = (head("15 m/s"), head("45 m/s"));
    assert!(fast < slow - 30.0, "head {slow} K at 15 m/s vs {fast} K at 45 m/s");
    assert!(fast > 330.0, "head {fast} K");
}

/// Without a brake, the kinetic energy of the crank train changes by the work of the gas minus the friction
/// (over one engine cycle, where the work against the crankcase pressure cancels).
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn free_engine_follows_its_energy_balance() {
    let mut e = Engine::new(cfg(), rpm(3000.0)).unwrap();
    e.load = sim_core::load::Load::Free;
    e.run_cycles(1).unwrap();
    let phases: Vec<f64> = (0..e.n_cylinders()).map(|c| e.firing_angle(c)).collect();
    let kinetic = |e: &Engine| e.cfg.crank.kinetic_energy(&e.cfg.kin, e.theta(), e.omega(), &phases, 0.0);
    let (k0, t0, theta0) = (kinetic(&e), e.totals(), e.theta());
    while e.theta() < theta0 + e.cycle_angle() {
        e.step().unwrap();
    }
    let t1 = e.totals();
    let (work, friction) = (t1.work - t0.work, t1.friction - t0.friction);
    let change = kinetic(&e) - k0;
    assert!(friction > 50.0, "friction work {friction} J");
    assert!((change - (work - friction)).abs() < 0.02 * friction, "kinetic energy {change} J, work {work} J, friction {friction} J");
}

/// Tip-in: closed throttle at high speed (deep manifold vacuum), then wide open: the engine pulls
/// again (it used to choke the throttle-body end and starve).
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn engine_recovers_after_closed_throttle_deceleration() {
    let mut c = cfg();
    c.thermal_start = sim_core::engine::ThermalStart::Cold;
    let mut e = Engine::new(c, rpm(5000.0)).unwrap();
    e.load = sim_core::load::Load::Free;
    e.ducts.as_mut().unwrap().throttle = 0.0;
    while e.time() < 0.6 {
        e.step().unwrap();
    }
    e.ducts.as_mut().unwrap().throttle = 1.0;
    while e.time() < 1.0 {
        e.step().unwrap();
    }
    let r = e.last_cycle.clone().unwrap();
    assert!(r.volumetric_efficiency > 0.4 && r.imep > 3e5, "VE {} IMEP {} bar", r.volumetric_efficiency, r.imep / 1e5);
}

/// Coarser pipe cells (`simulation.cell_scale` = 2, the large-engine real-time setting): fewer cells,
/// short pipes keep at least three, and the converged cycle at 4000 rpm stays within 2 % of the preset
/// mesh (measured -0.5 % IMEP).
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn coarser_cells_keep_the_cycle() {
    let run = |k: f64| {
        let mut c = cfg();
        c.cell_scale = k;
        let mut e = Engine::new(c, rpm(4000.0)).unwrap();
        let d = e.ducts.as_ref().unwrap();
        let cells: usize = d.pipes.iter().map(|p| p.n_cells()).sum();
        // Every pipe that has at least three cells with the preset mesh keeps at least three.
        let spec = &cfg().ducts.unwrap().pipes;
        let min_ok = d.pipes.iter().zip(spec).all(|(p, s)| s.length / s.dx < 3.0 || p.n_cells() >= 3);
        e.warm_up(2).unwrap();
        (e.run_until_converged(0.005, 25).unwrap().unwrap(), cells, min_ok)
    };
    let ((a, na, _), (b, nb, ok)) = (run(1.0), run(2.0));
    assert!(nb < na && ok, "{nb} vs {na} cells");
    assert!((b.imep / a.imep - 1.0).abs() < 0.02, "IMEP {} vs {}", b.imep, a.imep);
}

const SMALL: [&str; 7] = ["inline2_4t_si", "inline3_4t_si", "inline6_4t_si", "v2_4t_si", "v6_4t_si", "flat2_4t_si", "flat4_4t_si"];

fn preset(name: &str) -> EngineConfig {
    EngineConfig::load(format!("{}/../../presets/{name}.toml", env!("CARGO_MANIFEST_DIR"))).unwrap()
}

/// The crankshafts of the generic presets are usual ones, with the firing intervals of their kind.
#[test]
fn the_generic_presets_have_usual_crankshafts() {
    use sim_core::engine::firing::{crank_index, crank_phase, usual_cranks};
    let gaps = [vec![360, 360], vec![240; 3], vec![120; 6], vec![450, 270], vec![120; 6], vec![360, 360], vec![180; 4]];
    for (name, want) in SMALL.iter().zip(gaps) {
        let c = preset(name);
        assert!(crank_index(&c) < usual_cranks(&c).len(), "{name}: custom crankshaft");
        let mut a: Vec<i32> = c.cylinders.iter().map(|p| p.firing_angle.to_degrees().round() as i32).collect();
        a.sort_unstable();
        a.push(720);
        assert_eq!(a.windows(2).map(|w| w[1] - w[0]).collect::<Vec<_>>(), want, "{name}");
    }
    // Boxers: pins of a facing pair opposed. V-twin: one pin.
    for (name, phase) in [("flat2_4t_si", 180.0), ("flat4_4t_si", 180.0), ("v2_4t_si", 360.0)] {
        assert!((crank_phase(&preset(name), 1).to_degrees() - phase).abs() < 1e-6, "{name}");
    }
}

/// Cold start on the starter with the throttle released, then idle on the idle stop.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn the_generic_presets_start_and_idle() {
    let next = std::sync::atomic::AtomicUsize::new(0);
    std::thread::scope(|s| {
        for _ in 0..4 {
            s.spawn(|| while let Some(name) = SMALL.get(next.fetch_add(1, std::sync::atomic::Ordering::Relaxed)) {
                let mut c = preset(name);
                (c.throttle, c.threads) = (0.0, 1);
                let mut e = Engine::new(c, 0.0).unwrap();
                e.load = sim_core::load::Load::Free;
                e.starter.engaged = true;
                let n = (4.0 / e.dt()) as usize;
                let (mut sum, mut low) = (0.0, f64::INFINITY);
                for i in 0..n {
                    e.step().unwrap();
                    if e.omega() > rpm(1000.0) {
                        e.starter.engaged = false;
                    }
                    if i >= n * 3 / 4 {
                        sum += e.omega() / (n - n * 3 / 4) as f64;
                        low = low.min(e.omega());
                    }
                }
                let idle = sum / rpm(1.0);
                println!("{name}: idle {idle:.0} rpm, lowest {:.0} rpm", low / rpm(1.0));
                assert!(!e.starter.engaged && idle > 700.0 && idle < 2500.0, "{name}: idle speed {idle:.0} rpm");
            });
        }
    });
}

/// Full throttle blip then release: the overrun fuel cut leaves air in the cylinders and the exhaust,
/// which the injection must fuel when it resumes, or the engine never fires again and stalls.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn the_engine_recovers_from_the_overrun_fuel_cut() {
    let mut c = cfg();
    c.throttle = 0.0;
    let mut e = Engine::new(c, rpm(1200.0)).unwrap();
    e.load = sim_core::load::Load::Free;
    let (mut t, mut top, mut low) = (0.0, 0.0f64, f64::INFINITY);
    while t < 5.0 {
        e.ducts.as_mut().unwrap().throttle = if (1.0..1.4).contains(&t) { 1.0 } else { 0.0 };
        e.step().unwrap();
        t += e.dt();
        top = top.max(e.omega());
        if t > 1.4 {
            low = low.min(e.omega());
        }
    }
    assert!(top > rpm(2000.0), "the blip must go above the cut-off speed: {:.0} rpm", top / rpm(1.0));
    assert!(low > rpm(600.0), "lowest speed after the release: {:.0} rpm", low / rpm(1.0));
}
