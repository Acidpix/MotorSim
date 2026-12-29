//! Milestone 2: engine with 1D intake and exhaust ducts.

use sim_core::engine::{EngineConfig, Engine};
use sim_core::units::AngularVelocity;

fn cfg() -> EngineConfig {
    EngineConfig::load(concat!(env!("CARGO_MANIFEST_DIR"), "/../../presets/single_cylinder_4t_si_ducts.toml")).unwrap()
}

fn rpm(v: f64) -> f64 {
    AngularVelocity::from_rpm(v).0
}

/// Whole system (cylinder gas + duct gas + engine structure + duct walls): the only exchanges with
/// the outside are the open ends, the piston work and the heat to ambient/radiator, all tracked.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn ducted_engine_conserves_mass_and_energy() {
    let mut e = Engine::new(cfg(), rpm(3000.0)).unwrap();
    e.run_cycles(1).unwrap();
    let snap = |e: &Engine| {
        let d = e.ducts.as_ref().unwrap();
        let net = &e.walls.net;
        let t = e.totals();
        let mass = e.cylinder().mass() + d.gas_mass() - d.boundary_mass.iter().sum::<f64>();
        let energy = e.cylinder().u + d.gas_energy() + net.stored_energy() + net.energy_to_boundaries() + net.pending_deposits() + d.wall_side_energy()
            - d.boundary_energy
            + t.work
            - t.friction
            + t.chemical_loss;
        (mass, energy, e.cylinder().u.abs() + d.gas_energy().abs() + net.stored_energy().abs() + d.wall_side_energy().abs())
    };
    let (m0, e0, scale) = snap(&e);
    e.run_cycles(3).unwrap();
    let (m1, e1, _) = snap(&e);
    assert!((m1 - m0).abs() < 1e-11 * m0, "mass drift {} kg of {m0}", m1 - m0);
    assert!((e1 - e0).abs() < 1e-13 * scale, "energy drift {} J (scale {scale})", e1 - e0);
}

/// Closed–open tube: fundamental (2n−1)·a/(4L′) with L′ = L + 0.6 r (architecture §15).
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn closed_open_tube_resonates_at_quarter_wave() {
    use sim_core::flow::face::{End, FaceFlux};
    use sim_core::network::{closed_end, OpenEnd};
    use sim_core::pipe::{ExternalConvection, FrictionModel, Pipe, PipeSpec, PipeWallSpec, WallHeatModel};
    use sim_core::thermal::materials::Material;
    use sim_core::thermo::mixture::{FuelSpec, GasModel};

    let gas = GasModel::new(FuelSpec::isooctane());
    let air = [1.0, 0.0, 0.0];
    let (t0, p0, l, d) = (293.15, 101_325.0, 1.0, 0.04);
    let open = OpenEnd { p_amb: p0, t_amb: t0, y_amb: air, end_correction: true };
    let area = std::f64::consts::PI * d * d / 4.0;
    let l_eff = l + open.length_correction(area);
    let spec = PipeSpec {
        name: "tube".into(),
        length: l_eff,
        d_left: d,
        d_right: d,
        dx_target: 0.01,
        friction: FrictionModel::Inviscid,
        heat: WallHeatModel::Adiabatic,
        wall: PipeWallSpec {
            material: Material::CarbonSteel,
            thickness: 1e-3,
            insulation: None,
            emissivity: 0.8,
            segment_length: 0.05,
            external: ExternalConvection::Natural,
            ambient_temperature: t0,
            initial_temperature: t0,
        },
        external_wall: false,
    };
    let mut pipe = Pipe::new(&spec, &gas, p0, t0, air);
    let dt = 1.0 / 96_000.0;
    let h = gas.h(&air, t0);
    let mut p_hist = Vec::new();
    for n in 0..48_000 {
        let left_state = pipe.end_state(End::Left);
        let left = if n < 48 { FaceFlux::advective(2e-3, &air, h, 0.0, left_state.p, area) } else { closed_end(&left_state) };
        let right = open.flux(&gas, &pipe.end_state(End::Right));
        pipe.step(&gas, dt, &left, &right);
        p_hist.push(pipe.end_state(End::Left).p);
    }
    // Fundamental = strongest spectral line between 40 and 200 Hz (DFT scanned in 0.05 Hz steps;
    // an impulse excites all odd harmonics, so zero crossings are not usable).
    let tail = &p_hist[2_000..];
    let mean = tail.iter().sum::<f64>() / tail.len() as f64;
    let power = |f: f64| {
        let w = std::f64::consts::TAU * f * dt;
        let (mut c, mut s) = (0.0, 0.0);
        for (i, p) in tail.iter().enumerate() {
            let x = p - mean;
            c += x * (w * i as f64).cos();
            s += x * (w * i as f64).sin();
        }
        c * c + s * s
    };
    let f = (0..3200).map(|k| 40.0 + 0.05 * k as f64).max_by(|a, b| power(*a).total_cmp(&power(*b))).unwrap();
    let a = (gas.gamma(&air, t0) * gas.r(&air) * t0).sqrt();
    let f_th = a / (4.0 * l_eff);
    assert!((f - f_th).abs() / f_th < 0.01, "f = {f:.2} Hz, theory {f_th:.2} Hz");
}

fn crank_for(seconds: f64, ignition: bool) -> Engine {
    let mut cfg = cfg();
    cfg.throttle = 0.0;
    cfg.advance = 12f64.to_radians();
    let mut e = Engine::new(cfg, 0.0).unwrap();
    e.load = sim_core::load::Load::Free;
    e.ignition = ignition;
    e.starter.engaged = true;
    let n = (seconds / e.dt()) as usize;
    for _ in 0..n {
        e.step().unwrap();
        if e.omega() > rpm(1000.0) {
            e.starter.engaged = false;
        }
    }
    e
}

/// Electric start (architecture §23.6): the starter cranks at a few hundred rpm through the
/// decompressor, the engine fires and settles at idle on the idle stop; without ignition it only
/// cranks.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn engine_starts_on_the_starter_and_idles() {
    let e = crank_for(3.0, true);
    assert!(!e.starter.engaged, "starter must have been released");
    assert!(e.omega() > rpm(700.0) && e.omega() < rpm(2500.0), "idle speed {} rpm", e.omega() / rpm(1.0));
    let off = crank_for(1.0, false);
    assert!(off.omega() > rpm(100.0) && off.omega() < rpm(450.0), "cranking speed {} rpm", off.omega() / rpm(1.0));
}

/// Cyclic variability (architecture §M3 audio): COV of IMEP at full load in the usual 1–5 % range
/// (Heywood 1988 §9.4), reproducible for a given seed.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn cyclic_variability_is_realistic_and_deterministic() {
    let run = || {
        let mut c = cfg();
        c.knock = false;
        c.advance = 16f64.to_radians();
        let mut e = Engine::new(c, rpm(3000.0)).unwrap();
        e.run_cycles(6).unwrap();
        (0..30).map(|_| e.run_cycles(1).unwrap().unwrap().imep).collect::<Vec<f64>>()
    };
    let a = run();
    let mean = a.iter().sum::<f64>() / a.len() as f64;
    let sd = (a.iter().map(|x| (x - mean).powi(2)).sum::<f64>() / (a.len() - 1) as f64).sqrt();
    let cov = sd / mean;
    assert!(cov > 0.01 && cov < 0.05, "COV(IMEP) = {:.2} %", cov * 100.0);
    assert_eq!(a, run(), "same seed must give the same cycles");
}

/// Reduced internal rates. With the valve faces re-solved at each CFL sub-step of the port pipes
/// (default), the converged cycle at 4000 rpm and 20 kHz matches 48 kHz within 1 % in IMEP and
/// volumetric efficiency (measured -0.7 % and -0.15 %); holding the stage-averaged flux instead moves the
/// volumetric efficiency four times more.
/// At the lowest rate the coast-down from 7500 rpm with the throttle closed (strongest valve
/// suction) stays finite.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn reduced_internal_rates() {
    let run = |mult: f64, sub: bool| {
        let mut c = cfg();
        c.rate_multiplier = sim_core::engine::config::snap_rate(mult);
        c.valve_substeps = sub;
        let mut e = Engine::new(c, rpm(4000.0)).unwrap();
        e.warm_up(2).unwrap();
        e.run_until_converged(0.005, 25).unwrap().unwrap()
    };
    let a = run(1.0, true);
    let b = run(20.0 / 48.0, true);
    let held = run(20.0 / 48.0, false);
    assert!((b.imep / a.imep - 1.0).abs() < 0.01, "IMEP {} vs {}", b.imep, a.imep);
    assert!((b.volumetric_efficiency / a.volumetric_efficiency - 1.0).abs() < 0.01);
    println!("IMEP, VE: {:.4} {:.4}, sub-steps {:.4} {:.4}, held {:.4} {:.4}", a.imep / 1e5, a.volumetric_efficiency, b.imep / 1e5, b.volumetric_efficiency, held.imep / 1e5, held.volumetric_efficiency);
    let off = |r: &sim_core::engine::CycleResult| (r.volumetric_efficiency / a.volumetric_efficiency - 1.0).abs();
    assert!(off(&held) > 2.0 * off(&b), "held {} vs {}", off(&held), off(&b));

    let mut c = cfg();
    c.rate_multiplier = sim_core::engine::config::snap_rate(0.0);
    assert_eq!(c.rate_multiplier, sim_core::engine::config::MIN_RATE_MULTIPLIER);
    c.throttle = 0.0;
    let mut e = Engine::new(c, rpm(7500.0)).unwrap();
    e.run_cycles(4).unwrap();
    assert!(e.omega().is_finite() && e.cylinder().mass() > 0.0);
}

/// Precision profile: no CFL sub-step anywhere (every face re-solved at every step) and no numerical
/// limiter active over converged cycles; the three-level study gives a fine-level uncertainty below
/// 0.5 % on IMEP and volumetric efficiency.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn precision_profile_and_convergence_study() {
    use sim_core::engine::convergence::{study, Level};
    let mut c = cfg();
    c.apply_precision(true);
    let mut e = Engine::new(c.clone(), rpm(4000.0)).unwrap();
    e.run_cycles(1).unwrap();
    e.reset_numerics();
    e.run_cycles(2).unwrap();
    let n = e.numerics();
    assert!(n.steps > 0 && n.cfl_substeps == 0 && n.burn_limited == 0 && n.outflow_limited == 0, "{n:?}");

    // Full load even with the pedal released, as the interface has it.
    let released = EngineConfig { throttle: 0.0, ..cfg() };
    let s = study(&released, 4000.0, Level { rate_multiplier: c.rate_multiplier, cell_scale: c.cell_scale }, 1e-3, 40, None).unwrap();
    assert!(s.results.iter().all(|r| r.torque > 20.0), "{:?}", s.results.iter().map(|r| r.torque).collect::<Vec<_>>());
    for name in ["IMEP", "Volumetric efficiency"] {
        let est = s.estimates.iter().find(|q| q.name == name).unwrap();
        let spread = (est.values[0] - est.values[1]).abs() / est.values[0].abs();
        assert!(spread < 0.005, "{name}: {:?}", est.values);
        if let Some(g) = est.gci {
            assert!(g < 0.005, "{name}: GCI {g}");
        }
    }
}

/// Published split of the gas-side wall heat (head 37.6–39.8 %, piston 33.5–34.7 %, liner 26.7–27.7 %,
/// Broatch et al. SAE 2019-24-0091 via Mills et al. SAE 2021-01-1142): after warm-up the split,
/// averaged over ten cycles (the net liner heat varies by about ±10 % from cycle to cycle), is within
/// one point of the mid-range values; plain Woschni over-weights the liner on this engine.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn gas_side_heat_split_follows_the_published_ranges() {
    let run = |split: bool| {
        let mut c = cfg();
        if !split {
            c.surface_split = None;
        }
        let mut e = Engine::new(c, rpm(4000.0)).unwrap();
        e.warm_up(2).unwrap();
        e.run_cycles(5).unwrap();
        let mut mean = [0.0; 3];
        for _ in 0..10 {
            e.run_cycles(1).unwrap();
            for (m, x) in mean.iter_mut().zip(e.surface_split()) {
                *m += x / 10.0;
            }
        }
        mean
    };
    let got = run(true);
    for (g, t) in got.iter().zip(sim_core::engine::config::SURFACE_SPLIT_LITERATURE) {
        assert!((g - t).abs() < 0.01, "{got:?}");
    }
    let plain = run(false);
    assert!(plain[2] > 0.30, "plain Woschni liner share {plain:?}");
}

/// 450 cc single (bore 97, stroke 60, CR 13.1) in the 18° pent-roof head: possible only with a
/// domed piston. The engine builds, conserves mass and energy, and fires.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn domed_piston_450_runs_and_conserves() {
    use sim_core::params::set;
    let mut c = cfg();
    set(&mut c, "chamber.dome_height", 11.5e-3).unwrap();
    set(&mut c, "geometry.bore", 0.097).unwrap();
    set(&mut c, "geometry.stroke", 0.060).unwrap();
    set(&mut c, "geometry.compression_ratio", 13.1).unwrap();
    let mut e = Engine::new(c, rpm(6000.0)).unwrap();
    assert!(e.deck_gap() > 0.0 && e.deck_gap() < 3e-3, "TDC gap {} m", e.deck_gap());
    e.run_cycles(2).unwrap();
    let snap = |e: &Engine| {
        let d = e.ducts.as_ref().unwrap();
        let net = &e.walls.net;
        let t = e.totals();
        let mass = e.cylinder().mass() + d.gas_mass() - d.boundary_mass.iter().sum::<f64>();
        let energy = e.cylinder().u + d.gas_energy() + net.stored_energy() + net.energy_to_boundaries() + net.pending_deposits() + d.wall_side_energy()
            - d.boundary_energy
            + t.work
            - t.friction
            + t.chemical_loss;
        (mass, energy, e.cylinder().u.abs() + d.gas_energy().abs() + net.stored_energy().abs() + d.wall_side_energy().abs())
    };
    let (m0, e0, scale) = snap(&e);
    let r = e.run_cycles(3).unwrap().expect("cycle result");
    let (m1, e1, _) = snap(&e);
    assert!((m1 - m0).abs() < 1e-11 * m0, "mass drift {} kg of {m0}", m1 - m0);
    assert!((e1 - e0).abs() < 1e-13 * scale, "energy drift {} J (scale {scale})", e1 - e0);
    eprintln!("450 domed: gap {:.2} mm, IMEP {:.2} bar, VE {:.3}", e.deck_gap() * 1e3, r.imep * 1e-5, r.volumetric_efficiency);
    assert!(r.imep > 5e5, "IMEP {} bar", r.imep * 1e-5);
}
