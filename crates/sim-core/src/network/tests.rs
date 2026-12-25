//! Tests of the boundary models and 0D volumes (architecture §7.3, §3.2).

use super::*;
use crate::flow::face::{EndState, FaceFlux, VolumeState};
use crate::flow::orifice::{mass_flow, GasState};
use crate::thermo::mixture::{FuelSpec, GasModel};
use std::f64::consts::PI;

const MIX: [f64; 3] = [0.8, 0.05, 0.15];

fn gas() -> GasModel {
    GasModel::new(FuelSpec::isooctane())
}

fn end_state(g: &GasModel, p: f64, t: f64, u_in: f64, area: f64) -> EndState {
    let r = g.r(&MIX);
    EndState { rho: p / (r * t), u_in, p, t, y: MIX, r, gamma: g.gamma(&MIX, t), h: g.h(&MIX, t), area, dx: 0.02 }
}

fn vol_state(g: &GasModel, p: f64, t: f64) -> VolumeState {
    let r = g.r(&MIX);
    VolumeState { p, t, y: MIX, r, gamma: g.gamma(&MIX, t), h: g.h(&MIX, t) }
}

fn assert_consistent(f: &FaceFlux) {
    let s: f64 = f.species.iter().sum();
    assert!((s - f.mass).abs() <= 1e-12 * f.mass.abs().max(1e-12), "species {s} vs mass {}", f.mass);
}

fn rel(a: f64, b: f64) -> f64 {
    (a - b).abs() / b.abs().max(1e-300)
}

#[test]
fn network_valve_reservoir_limit_matches_orifice_both_directions() {
    let g = gas();
    let cd = 1e-4;
    let area = 0.1; // pipe end much larger than the valve: reservoir limit
                    // Volume to pipe, subsonic (pipe at 1.5 bar, volume at 2 bar: ratio 0.75).
    let vol = vol_state(&g, 2.0e5, 300.0);
    let end = end_state(&g, 1.5e5, 300.0, 0.0, area);
    let f = valve_flux(&g, cd, &vol, &end);
    let expected = mass_flow(cd, &vol.gas(), end.p);
    assert!(rel(f.mass, expected) < 5e-3, "{} vs {expected}", f.mass);
    assert!(f.mass > 0.0);
    assert_consistent(&f);
    // Energy carried is the volume total enthalpy.
    assert!(rel(f.energy / f.mass, vol.h) < 1e-12);

    // Pipe to volume, subsonic: the pipe end at rest is the stagnation reservoir.
    let vol = vol_state(&g, 1.0e5, 300.0);
    let end = end_state(&g, 2.0e5, 300.0, 0.0, area);
    let f = valve_flux(&g, cd, &vol, &end);
    let up = GasState { p: end.p, t: end.t, r: end.r, gamma: end.gamma };
    let expected = -mass_flow(cd, &up, vol.p);
    assert!(rel(f.mass, expected) < 5e-3, "{} vs {expected}", f.mass);
    assert!(f.mass < 0.0);
    assert_consistent(&f);
    assert!(rel(f.energy / f.mass, end.h) < 1e-12);
}

#[test]
fn network_valve_choked_flow_matches_choked_orifice() {
    let g = gas();
    let cd = 1e-4;
    let vol = vol_state(&g, 3.0e5, 300.0);
    let end = end_state(&g, 1.0e5, 300.0, 0.0, 0.1); // ratio 0.33 < 0.528: choked
    let f = valve_flux(&g, cd, &vol, &end);
    let expected = mass_flow(cd, &vol.gas(), 0.0);
    assert!(rel(f.mass, expected) < 1e-3, "{} vs {expected}", f.mass);
}

#[test]
fn network_valve_is_continuous_across_choking() {
    let g = gas();
    let vol = vol_state(&g, 3.0e5, 300.0);
    let mut prev: Option<f64> = None;
    for k in 0..=300 {
        let ratio = 0.45 + 0.15 * k as f64 / 300.0;
        let end = end_state(&g, ratio * vol.p, 300.0, 0.0, 0.1);
        let m = valve_flux(&g, 1e-4, &vol, &end).mass;
        if let Some(pm) = prev {
            assert!(rel(m, pm) < 0.02, "jump at ratio {ratio}: {pm} -> {m}");
        }
        prev = Some(m);
    }
}

#[test]
fn network_valve_small_area_tends_to_closed_end() {
    let g = gas();
    let vol = vol_state(&g, 2.0e5, 300.0);
    let end = end_state(&g, 1.2e5, 300.0, 15.0, 1e-3);
    let f = valve_flux(&g, 1e-14, &vol, &end);
    let wall = closed_end(&end);
    assert!(f.mass.abs() < 1e-9, "mass {}", f.mass);
    assert!(rel(f.momentum, wall.momentum) < 1e-6, "{} vs {}", f.momentum, wall.momentum);
}

#[test]
fn network_valve_clamps_area_to_pipe_section() {
    let g = gas();
    let vol = vol_state(&g, 2.0e5, 300.0);
    let end = end_state(&g, 1.0e5, 300.0, 0.0, 1e-3);
    let big = valve_flux(&g, 1.0, &vol, &end);
    let capped = valve_flux(&g, end.area, &vol, &end);
    assert!(rel(big.mass, capped.mass) < 1e-12);
}

#[test]
fn network_closed_end_has_no_mass_and_reflects_pressure() {
    let g = gas();
    let toward = end_state(&g, 1.0e5, 300.0, -40.0, 1e-3); // gas moving to the wall
    let away = end_state(&g, 1.0e5, 300.0, 40.0, 1e-3);
    let at_rest = end_state(&g, 1.0e5, 300.0, 0.0, 1e-3);
    let ft = closed_end(&toward);
    let fa = closed_end(&away);
    let fr = closed_end(&at_rest);
    assert_eq!(ft.mass, 0.0);
    assert!(ft.momentum / toward.area >= toward.p, "wall pressure {} < cell", ft.momentum / toward.area);
    assert!(fa.momentum / away.area <= away.p);
    assert!(rel(fr.momentum / at_rest.area, at_rest.p) < 1e-12);
}

#[test]
fn network_open_end_subsonic_outflow_has_ambient_pressure() {
    let g = gas();
    let end = end_state(&g, 1.5e5, 320.0, -60.0, 1e-3);
    let open = OpenEnd { p_amb: 1.0e5, t_amb: 300.0, y_amb: MIX, end_correction: false };
    let f = open.flux(&g, &end);
    // Expected face velocity from the outgoing characteristic on the isentrope at p_amb.
    let a_e = end.sound_speed();
    let a_sub = a_e * (open.p_amb / end.p).powf((end.gamma - 1.0) / (2.0 * end.gamma));
    let r_out = -end.u_in + 2.0 * a_e / (end.gamma - 1.0);
    let u_face = 2.0 * a_sub / (end.gamma - 1.0) - r_out;
    assert!(f.mass < 0.0);
    assert!(rel(f.momentum, f.mass * u_face + open.p_amb * end.area) < 1e-9);
    assert_consistent(&f);
}

#[test]
fn network_open_end_inflow_carries_ambient_total_enthalpy() {
    let g = gas();
    let end = end_state(&g, 0.9e5, 300.0, 0.0, 1e-3);
    let open = OpenEnd { p_amb: 1.0e5, t_amb: 300.0, y_amb: MIX, end_correction: false };
    let f = open.flux(&g, &end);
    assert!(f.mass > 0.0);
    assert!(rel(f.energy / f.mass, g.h(&MIX, 300.0)) < 1e-12);
    assert_consistent(&f);
}

#[test]
fn network_open_end_at_rest_at_ambient_has_no_flow() {
    let g = gas();
    let end = end_state(&g, 1.0e5, 300.0, 0.0, 1e-3);
    let open = OpenEnd { p_amb: 1.0e5, t_amb: 300.0, y_amb: MIX, end_correction: false };
    let f = open.flux(&g, &end);
    assert!(f.mass.abs() < 1e-12, "mass {}", f.mass);
    assert!(rel(f.momentum, 1.0e5 * 1e-3) < 1e-9);
}

#[test]
fn network_open_end_choked_exit_is_sonic() {
    let g = gas();
    let end = end_state(&g, 3.0e5, 300.0, 0.0, 1e-3);
    let open = OpenEnd { p_amb: 1.0e4, t_amb: 300.0, y_amb: MIX, end_correction: false };
    let f = open.flux(&g, &end);
    assert!(f.mass < 0.0);
    // Sonic face on the outgoing characteristic (fluid at rest: a* = 2 a_e/(γ+1), Benson 1982).
    let a_s = end.sound_speed() * 2.0 / (end.gamma + 1.0);
    let p_s = end.p * (a_s / end.sound_speed()).powf(2.0 * end.gamma / (end.gamma - 1.0));
    assert!(p_s > open.p_amb);
    let rho_s = end.gamma * p_s / (a_s * a_s);
    assert!(rel(-f.mass, rho_s * a_s * end.area) < 1e-9, "{} vs {}", -f.mass, rho_s * a_s * end.area);
}

#[test]
fn network_open_end_correction_is_optional() {
    let off = OpenEnd { p_amb: 1e5, t_amb: 300.0, y_amb: MIX, end_correction: false };
    let on = OpenEnd { end_correction: true, ..off.clone() };
    assert_eq!(off.length_correction(1e-3), 0.0);
    let area = 1e-3;
    let expected = 0.6 * (area / PI).sqrt();
    assert!(rel(on.length_correction(area), expected) < 1e-12);
}

#[test]
fn network_junction_conserves_mass_and_energy() {
    let g = gas();
    let mut seed: u64 = 0x2545_F491_4F6C_DD1D;
    let mut rnd = move || {
        seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        (seed >> 11) as f64 / (1u64 << 53) as f64
    };
    for _ in 0..200 {
        let n = 2 + (rnd() * 4.0) as usize;
        let ends: Vec<EndState> = (0..n)
            .map(|_| {
                let p = 0.5e5 + 1.5e5 * rnd();
                let t = 280.0 + 620.0 * rnd();
                let u = -80.0 + 160.0 * rnd();
                let area = 1e-4 + 1e-3 * rnd();
                let mut e = end_state(&g, p, t, u, area);
                let s = rnd() + 0.1;
                let y = [s, 0.1 * rnd(), 0.2 * rnd()];
                let sum: f64 = y.iter().sum();
                e.y = [y[0] / sum, y[1] / sum, y[2] / sum];
                e.h = g.h(&e.y, t);
                e
            })
            .collect();
        let mut out = vec![FaceFlux::zero(); n];
        junction_fluxes(&g, &ends, &mut out);
        let sum_m: f64 = out.iter().map(|f| f.mass).sum();
        let sum_e: f64 = out.iter().map(|f| f.energy).sum();
        let abs_m: f64 = out.iter().map(|f| f.mass.abs()).sum();
        let abs_e: f64 = out.iter().map(|f| f.energy.abs()).sum();
        assert!(sum_m.abs() <= 1e-12 * abs_m.max(1e-12), "mass {sum_m} of {abs_m}");
        assert!(sum_e.abs() <= 1e-10 * abs_e.max(1e-12), "energy {sum_e} of {abs_e}");
        for f in &out {
            assert_consistent(f);
        }
    }
}

#[test]
fn network_junction_symmetric_at_rest_gives_no_flow() {
    let g = gas();
    let ends = [end_state(&g, 1.3e5, 300.0, 0.0, 1e-3), end_state(&g, 1.3e5, 300.0, 0.0, 1e-3)];
    let mut out = [FaceFlux::zero(); 2];
    junction_fluxes(&g, &ends, &mut out);
    for f in &out {
        assert!(f.mass.abs() < 1e-9, "mass {}", f.mass);
    }
}

#[test]
fn network_junction_straight_pipe_passes_flow_at_equal_pressure() {
    let g = gas();
    let p = 1.2e5;
    let area = 1e-3;
    // Gas moving in +x through the junction: left branch (its right end, normal −x) gives −50 m/s.
    let ends = [end_state(&g, p, 300.0, -50.0, area), end_state(&g, p, 300.0, 50.0, area)];
    let mut out = [FaceFlux::zero(); 2];
    junction_fluxes(&g, &ends, &mut out);
    let rho = p / (g.r(&MIX) * 300.0);
    let expected = rho * 50.0 * area;
    assert!(out[0].mass < 0.0 && out[1].mass > 0.0);
    assert!(rel(-out[0].mass, expected) < 1e-3, "{} vs {expected}", out[0].mass);
    assert!(rel(out[1].mass, expected) < 1e-3);
    assert!(out[0].mass + out[1].mass < 1e-9 * expected);
}

#[test]
fn network_volume_apply_conserves_mass_and_energy() {
    let g = gas();
    let mut v = Volume0D::new(&g, 2e-3, 1.5e5, 350.0, MIX);
    let (m0, u0) = (v.mass(), v.energy());
    let net = FaceFlux { mass: 0.02, momentum: 0.0, energy: 0.02 * 4.0e5, species: [0.015, 0.001, 0.004] };
    v.apply(1e-4, &net);
    assert!((v.mass() - (m0 + 1e-4 * 0.02)).abs() < 1e-15);
    assert!((v.energy() - (u0 + 1e-4 * net.energy)).abs() < 1e-9 * u0.abs());
    assert!((v.masses().iter().sum::<f64>() - v.mass()).abs() < 1e-15);
}

#[test]
fn network_volume_state_inverts_internal_energy() {
    let g = gas();
    let mut v = Volume0D::new(&g, 2e-3, 2.0e5, 500.0, MIX);
    let s = v.state(&g);
    assert!((s.t - 500.0).abs() < 1e-6, "T {}", s.t);
    assert!((s.p - 2.0e5).abs() < 1e-3 * 2.0e5);
    // Inverse check against GasModel::u.
    assert!(rel(g.u(&s.y, s.t) * v.mass(), v.energy()) < 1e-10);
}

#[test]
fn network_volume_pipe_flux_directions() {
    let g = gas();
    let vol = vol_state(&g, 2.0e5, 300.0);
    let at_rest = end_state(&g, 1.0e5, 300.0, 0.0, 1e-3);
    let fin = volume_pipe_flux(&g, &vol, &at_rest, 0.5);
    assert!(fin.mass > 0.0);
    assert!(rel(fin.energy / fin.mass, vol.h) < 1e-12);
    assert_consistent(&fin);

    let low = vol_state(&g, 1.0e5, 300.0);
    let pushing = end_state(&g, 2.0e5, 300.0, -60.0, 1e-3);
    let fout = volume_pipe_flux(&g, &low, &pushing, 0.0);
    assert!(fout.mass < 0.0);
    assert_consistent(&fout);
}

#[test]
fn network_throttle_area_limits_and_monotonicity() {
    let th = Throttle { bore: 0.05, shaft_diameter: 0.006, closed_angle: 5f64.to_radians() };
    assert!(th.area(th.closed_angle).abs() < 1e-15);
    assert!(th.area(0.0) == 0.0);
    // Bore outside the ellipse of the plate and the strip of the spindle, summed over slices along the spindle.
    for psi in [10f64, 30.0, 60.0, 80.0, 84.0, 90.0].map(f64::to_radians) {
        let n = 200_000;
        let sum: f64 = (0..n)
            .map(|i| {
                let s = (1.0 - ((i as f64 + 0.5) / n as f64).powi(2)).sqrt();
                (s - (s * psi.cos() / th.closed_angle.cos()).max(0.12)).max(0.0) / n as f64
            })
            .sum();
        assert!(rel(th.area(psi), 0.05 * 0.05 * sum) < 1e-6, "{} at {psi} rad", th.area(psi));
    }
    let mut prev = 0.0;
    for k in 0..=900 {
        let psi = th.closed_angle + (FRAC_PI_2_TEST - th.closed_angle) * k as f64 / 900.0;
        let a = th.area(psi);
        assert!(a >= prev - 1e-18, "not monotone at {k}");
        prev = a;
        let cd = th.cd(psi);
        assert!(cd > 0.0 && cd <= 1.0);
    }
}

const FRAC_PI_2_TEST: f64 = std::f64::consts::FRAC_PI_2;

#[test]
fn network_orifice_between_is_antisymmetric_and_high_to_low() {
    let g = gas();
    let a = end_state(&g, 2.0e5, 300.0, 0.0, 1e-3);
    let b = end_state(&g, 1.0e5, 300.0, 0.0, 1e-3);
    let (fa, fb) = orifice_between(&g, 2e-4, &a, &b);
    assert!(fa.mass < 0.0 && fb.mass > 0.0);
    assert!((fa.mass + fb.mass).abs() < 1e-12 * fa.mass.abs());
    assert!((fa.energy + fb.energy).abs() < 1e-12 * fa.energy.abs());
    for i in 0..3 {
        assert!((fa.species[i] + fb.species[i]).abs() < 1e-12 * fa.mass.abs());
    }
    let (fa2, _) = orifice_between(&g, 2e-4, &b, &a);
    assert!(fa2.mass > 0.0);
}

/// Rough timing of the hot calls (run with `--ignored --nocapture`).
#[test]
#[ignore]
fn network_timing() {
    let g = gas();
    let vol = vol_state(&g, 2.0e5, 300.0);
    let end = end_state(&g, 1.5e5, 320.0, -30.0, 1e-3);
    let n = 200_000;
    let t0 = std::time::Instant::now();
    let mut acc = 0.0;
    for k in 0..n {
        let e = end_state(&g, 1.5e5 + k as f64, 320.0, -30.0, 1e-3);
        acc += valve_flux(&g, 2e-4, &vol, &e).mass;
    }
    println!("valve_flux: {:.3} us/call ({acc})", t0.elapsed().as_secs_f64() * 1e6 / n as f64);
    let mut v = Volume0D::new(&g, 2e-3, 1.5e5, 350.0, MIX);
    let net = FaceFlux { mass: 0.0, momentum: 0.0, energy: 0.0, species: [0.0; 3] };
    let t0 = std::time::Instant::now();
    for _ in 0..n {
        let s = v.state(&g);
        acc += s.p;
        v.apply(1e-9, &net);
    }
    println!("Volume0D state+apply: {:.3} us/call ({acc})", t0.elapsed().as_secs_f64() * 1e6 / n as f64);
    let t0 = std::time::Instant::now();
    for _ in 0..n {
        acc += closed_end(&end).mass;
        acc += OpenEnd { p_amb: 1e5, t_amb: 300.0, y_amb: MIX, end_correction: false }.flux(&g, &end).mass;
    }
    println!("closed+open end: {:.3} us/call ({acc})", t0.elapsed().as_secs_f64() * 1e6 / (2 * n) as f64);
}

/// Pipe gas at rest above the volume pressure discharges into it (face at the volume pressure on the
/// outgoing characteristic; it used to act as a wall and the pipe stayed frozen).
#[test]
fn pipe_at_rest_above_volume_pressure_discharges() {
    let g = gas();
    let area = PI * 0.03 * 0.03;
    let end = end_state(&g, 101_325.0, 298.0, 0.0, area);
    let vol = vol_state(&g, 97_000.0, 298.0);
    let f = volume_pipe_flux(&g, &vol, &end, 0.0);
    assert_consistent(&f);
    // Expansion wave of the pipe gas to the volume pressure: u = 2(a − a_f)/(γ−1) towards the volume.
    let gm = end.gamma;
    let a = end.sound_speed();
    let a_f = a * (vol.p / end.p).powf((gm - 1.0) / (2.0 * gm));
    let rho_f = end.rho * (vol.p / end.p).powf(1.0 / gm);
    let expected = -rho_f * 2.0 * (a - a_f) / (gm - 1.0) * area;
    assert!(rel(f.mass, expected) < 1e-9, "{} vs {expected}", f.mass);
}

/// Restriction almost as large as the pipe with a deep vacuum downstream (tip-in from a closed
/// throttle): the pipe end chokes and the flow is the sonic face flux, not a wall.
#[test]
fn near_full_area_orifice_into_vacuum_chokes_the_pipe_end() {
    let g = gas();
    let area = PI * 0.03 * 0.03;
    let end = end_state(&g, 101_325.0, 298.0, 0.0, area);
    let vol = vol_state(&g, 15_000.0, 250.0);
    let f = valve_flux(&g, 0.95 * area, &vol, &end);
    assert_consistent(&f);
    // Sonic face reached through the unsteady expansion of the gas at rest (Benson 1982):
    // a* = 2a/(γ+1), ρ* = ρ (a*/a)^(2/(γ−1)), ṁ = ρ* a* A (≈ 0.33 ρaA for γ = 1.4).
    let (a, gm) = (end.sound_speed(), end.gamma);
    let a_s = 2.0 * a / (gm + 1.0);
    let sonic = end.rho * (a_s / a).powf(2.0 / (gm - 1.0)) * a_s * area;
    // The orifice (95 % of the pipe area) limits the flow slightly below that bound.
    assert!(-f.mass > 0.9 * sonic && -f.mass <= sonic * (1.0 + 1e-9), "outflow {} vs sonic {sonic}", -f.mass);
    // With the full pipe area the end is the limit: exactly the sonic face flux.
    let full = valve_flux(&g, area, &vol, &end);
    assert!((-full.mass - sonic).abs() < 1e-6 * sonic, "outflow {} vs sonic {sonic}", -full.mass);
}

/// A back-pressure never accelerates a supersonic outflow: the thrust at the face stays at least that of the gas
/// arriving (junction, scalar and by four, and volume).
#[test]
fn supersonic_outflow_is_not_drawn_out_by_a_back_pressure() {
    let g = gas();
    let area = 9e-4;
    let a = end_state(&g, 1.6e5, 1300.0, -900.0, area); // Mach 1.3 towards the face
    assert!(-a.u_in > 1.2 * a.sound_speed());
    let own = (a.rho * a.u_in * a.u_in + a.p) * area;
    for p in [1.2e5, 1.7e5, 2.0e5, 2.6e5] {
        let b = end_state(&g, p, 1500.0, 500.0, 1.13e-3);
        let mut f = [FaceFlux::zero(); 2];
        junction_fluxes(&g, &[a, b], &mut f);
        assert!(f[0].mass < 0.0 && f[0].momentum >= own * (1.0 - 1e-12), "junction at {p}: {} vs {own}", f[0].momentum);
        assert!(rel(f[1].mass, -f[0].mass) < 1e-9 && rel(f[1].energy, -f[0].energy) < 1e-9);
        let four = batch::junctions(&g, &[&a; 4], &[&b; 4], &mut batch::Warm::default());
        assert!(rel(four[0][0].momentum, f[0].momentum) < 1e-8);
        let v = volume_pipe_flux(&g, &vol_state(&g, p, 1500.0), &a, 0.0);
        assert!(v.mass < 0.0 && v.momentum >= own * (1.0 - 1e-12), "volume at {p}");
    }
}

/// A restriction takes at most a quarter of the end cell it empties, and gives the other pipe exactly that.
#[test]
fn limited_exchange_conserves_and_leaves_ordinary_flows_alone() {
    let g = gas();
    let hot = end_state(&g, 1.7e5, 2500.0, 0.0, 1.5e-3);
    let cold = end_state(&g, 1.0e5, 300.0, 0.0, 1.5e-3);
    let (fa, fb) = orifice_between(&g, 1.4e-3, &cold, &hot);
    let dt = 4e-5;
    let (la, lb) = limit_exchange(fa, fb, &cold, &hot, [dt; 2]);
    let cell = hot.rho * hot.area * hot.dx;
    assert!(-fb.mass * dt > valve::MAX_OUTFLOW_FRACTION * cell, "the case must need the limit");
    assert!(rel(-lb.mass * dt, valve::MAX_OUTFLOW_FRACTION * cell) < 1e-12);
    assert!(la.mass == -lb.mass && rel(la.energy, -lb.energy) < 1e-12 && rel(lb.energy / lb.mass, fb.energy / fb.mass) < 1e-12);
    assert_consistent(&la);
    let same = limit_exchange(fa, fb, &cold, &hot, [1e-6; 2]);
    assert_eq!(same, (fa, fb));
}
