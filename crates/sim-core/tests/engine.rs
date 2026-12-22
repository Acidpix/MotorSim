//! Milestone 1 validation tests on the assembled single-cylinder engine (architecture §15).
//!
//! Tests that run full engine cycles are slow in debug builds; they are ignored there and run in
//! release (`cargo test --release`, as in CI).

use sim_core::cylinder::ZoneMode;
use sim_core::engine::{CombustionKind, EngineConfig, SingleCylinderEngine};
use sim_core::thermo::mixture::fractions;
use sim_core::thermo::species::P_REF;
use sim_core::units::AngularVelocity;

const PRESET: &str = include_str!("../../../presets/single_cylinder_4t_si.toml");

fn cfg() -> EngineConfig {
    let mut c = EngineConfig::from_toml(PRESET).unwrap();
    c.flame_table_size = (40, 16);
    c
}

fn rpm(v: f64) -> f64 {
    AngularVelocity::from_rpm(v).si()
}

/// Closed adiabatic compression with γ(T): the entropy s0(T) − R ln(p/p_ref) of the charge must stay
/// constant (∫c_v dT/T = −R dV/V), and the work equals −ΔU.
#[test]
fn adiabatic_compression_is_isentropic() {
    let mut c = cfg();
    c.combustion = CombustionKind::Motoring;
    c.woschni.scale = 0.0;
    let mut e = SingleCylinderEngine::new(c, rpm(3000.0)).unwrap();
    let entropy = |e: &SingleCylinderEngine| {
        let st = e.cylinder();
        let y = fractions(&st.mu);
        let th = e.thermo();
        e.gas.s0(&y, th.t_u) - e.gas.r(&y) * (th.p / P_REF).ln()
    };
    // From after intake valve closing (−130° ATDC + ramps) to firing TDC.
    while SingleCylinderEngine::angle_atdc_deg(e.theta()) < -100.0 {
        e.step().unwrap();
    }
    let (s0, p0, u0, w0) = (entropy(&e), e.thermo().p, e.cylinder().u, e.totals().work);
    while SingleCylinderEngine::angle_atdc_deg(e.theta()) < 0.0 {
        e.step().unwrap();
    }
    let s1 = entropy(&e);
    assert!((s1 - s0).abs() < 1e-6 * s0.abs(), "entropy drift {s0} -> {s1}");
    assert!(e.thermo().p > 8.0 * p0, "pressure ratio {}", e.thermo().p / p0);
    let du = e.cylinder().u - u0;
    let w = e.totals().work - w0;
    assert!((du + w).abs() < 1e-9 * w.abs(), "ΔU = {du}, W = {w}");
}

/// Mass and energy balances of gas, walls, coolant and oil close to round-off over full cycles with
/// combustion.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn mass_and_energy_are_conserved() {
    let mut e = SingleCylinderEngine::new(cfg(), rpm(3000.0)).unwrap();
    e.run_cycles(1).unwrap();
    let m0 = e.cylinder().mass();
    let u0 = e.cylinder().u;
    let t0 = e.totals();
    let net = &e.walls.net;
    let w0 = net.stored_energy() + net.energy_to_boundaries() + net.pending_deposits();
    e.run_cycles(3).unwrap();
    let t1 = e.totals();
    let min: f64 = (0..3).map(|k| t1.mass_in[k] - t0.mass_in[k]).sum();
    assert!((e.cylinder().mass() - m0 - min).abs() < 1e-12 * m0, "mass balance");
    let h_in = t1.enthalpy_in - t0.enthalpy_in;
    let work = t1.work - t0.work;
    let q = t1.wall_heat - t0.wall_heat;
    let du = e.cylinder().u - u0;
    let scale = h_in.abs() + work.abs() + q.abs();
    assert!((du - (h_in - work - q)).abs() < 1e-9 * scale, "gas energy balance: ΔU {du} vs {}", h_in - work - q);
    let net = &e.walls.net;
    let w1 = net.stored_energy() + net.energy_to_boundaries() + net.pending_deposits();
    let deposited = q + (t1.friction - t0.friction);
    assert!((w1 - w0 - deposited).abs() < 1e-9 * w1.abs(), "wall energy balance: {} vs {deposited}", w1 - w0);
}

/// The reference preset gives performance within published ranges for naturally aspirated
/// four-stroke SI engines (Heywood 1988 §1.8, §2.10, §15.6; values to verify — see doc).
/// BMEP 9–12 bar, VE 0.8–1.0 at 3000 rpm full load, peak pressure 10–20° ATDC.
/// BSFC lower bound widened to 215 g/kWh: the model neglects dissociation, combustion
/// inefficiency and duct pumping losses, which together overestimate efficiency by a few percent [S].
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn reference_preset_is_realistic() {
    let mut e = SingleCylinderEngine::new(cfg(), rpm(3000.0)).unwrap();
    e.warm_up(2).unwrap();
    let r = e.run_until_converged(0.005, 30).unwrap().unwrap();
    assert!(r.bmep > 9e5 && r.bmep < 12e5, "BMEP {}", r.bmep);
    assert!(r.volumetric_efficiency > 0.8 && r.volumetric_efficiency < 1.0, "VE {}", r.volumetric_efficiency);
    assert!(r.bsfc > 215.0 && r.bsfc < 290.0, "BSFC {}", r.bsfc);
    assert!(r.angle_p_max > 8.0 && r.angle_p_max < 22.0, "θ(p_max) {}", r.angle_p_max);
    // Energy split (Heywood 1988 §12.1, orders of magnitude): brake 25–38 %, walls+friction 15–30 %.
    let s = r.energy_split;
    assert!(s[0] > 0.25 && s[0] < 0.38, "brake fraction {}", s[0]);
    assert!(s[1] + s[2] > 0.15 && s[1] + s[2] < 0.30, "walls+friction {}", s[1] + s[2]);
    // Thermostat regulates the coolant; the exhaust valve is the hottest wall.
    let w = r.wall_temperatures;
    assert!(w[4] > 355.0 && w[4] < 375.0, "coolant {}", w[4]);
    assert!(w[1] > w[0] && w[1] > w[2] && w[1] > w[3], "exhaust valve not hottest: {w:?}");
}

/// Two plugs shorten the 10–90 % burn duration.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn second_plug_speeds_up_combustion() {
    let mut durations = vec![];
    for n in [1, 2] {
        let mut c = cfg().with_counts(2, 2, n).unwrap();
        c.knock = false;
        let mut e = SingleCylinderEngine::new(c, rpm(3000.0)).unwrap();
        let r = e.run_until_converged(0.005, 30).unwrap().unwrap();
        durations.push(r.burn_angles[2].unwrap() - r.burn_angles[0].unwrap());
    }
    assert!(durations[1] < 0.85 * durations[0], "{durations:?}");
}

/// At high speed four valves breathe better than two of the same individual size.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn more_valves_breathe_better() {
    let mut ve = vec![];
    for n in [1, 2] {
        let c = cfg().with_counts(n, n, 1).unwrap();
        let mut e = SingleCylinderEngine::new(c, rpm(6500.0)).unwrap();
        ve.push(e.run_until_converged(0.005, 30).unwrap().unwrap().volumetric_efficiency);
    }
    assert!(ve[1] > ve[0] + 0.1, "{ve:?}");
}

/// Higher octane delays (or removes) knock at an over-advanced spark timing.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn octane_suppresses_knock() {
    let mut knock = vec![];
    for octane in [80.0, 110.0] {
        let mut c = cfg();
        c.octane = octane;
        c.advance = 35f64.to_radians();
        let mut e = SingleCylinderEngine::new(c, rpm(2500.0)).unwrap();
        let r = e.run_until_converged(0.005, 20).unwrap().unwrap();
        knock.push(r.knock_angle.unwrap_or(f64::INFINITY));
    }
    assert!(knock[0].is_finite(), "low octane must knock");
    assert!(knock[1] > knock[0] + 5.0, "onset angles {knock:?}");
}

/// Same inputs, same outputs, bit for bit.
#[test]
fn simulation_is_deterministic() {
    let run = || {
        let mut c = cfg();
        c.flame_table_size = (24, 8);
        let mut e = SingleCylinderEngine::new(c, rpm(4000.0)).unwrap();
        for _ in 0..3000 {
            e.step().unwrap();
        }
        (e.thermo().p.to_bits(), e.cylinder().u.to_bits(), e.zone_mode() == ZoneMode::Two)
    };
    assert_eq!(run(), run());
}
