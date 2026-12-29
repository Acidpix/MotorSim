//! Verification tests of the pipe solver (see the report for measured values).

use super::*;
use crate::flow::face::{End, FaceFlux};
use crate::thermo::mixture::FuelSpec;

const AIR: Composition = [1.0, 0.0, 0.0];

fn gas() -> GasModel {
    GasModel::new(FuelSpec::isooctane())
}

fn wall_spec(external: ExternalConvection) -> PipeWallSpec {
    PipeWallSpec {
        material: Material::CastIron,
        thickness: 0.005,
        insulation: None,
        emissivity: 0.7,
        segment_length: 0.05,
        external,
        ambient_temperature: 293.15,
        initial_temperature: 293.15,
    }
}

fn spec(length: f64, dx: f64, d_left: f64, d_right: f64, friction: FrictionModel, heat: WallHeatModel) -> PipeSpec {
    PipeSpec {
        name: "test".into(),
        length,
        d_left,
        d_right,
        dx_target: dx,
        friction,
        heat,
        wall: wall_spec(ExternalConvection::Natural),
        external_wall: false,
    }
}

/// Overwrites cell `i` with density `rho`, velocity `u` and temperature `t` in composition `y`.
fn set_cell(pipe: &mut Pipe, g: &GasModel, i: usize, rho: f64, u: f64, t: f64, y: Composition) {
    let vol = pipe.vol[i];
    let e = g.u(&y, t) + 0.5 * u * u;
    pipe.mass[i] = rho * vol;
    pipe.mom[i] = rho * u * vol;
    pipe.energy[i] = rho * e * vol;
    pipe.mass_fuel[i] = rho * vol * y[FUEL];
    pipe.mass_burned[i] = rho * vol * y[BURNED];
    pipe.temp[i] = t;
    pipe.fresh = false;
}

fn set_cell_p(pipe: &mut Pipe, g: &GasModel, i: usize, rho: f64, p: f64, y: Composition) {
    let t = p / (rho * g.r(&y));
    set_cell(pipe, g, i, rho, 0.0, t, y);
}

/// Exact Riemann solution (Toro 2009, ch. 4) for a perfect gas with γ, density at x/t = s.
fn exact_density(l: (f64, f64, f64), r: (f64, f64, f64), gam: f64, s: f64) -> f64 {
    let (rl, ul, pl) = l;
    let (rr, ur, pr) = r;
    let cl = (gam * pl / rl).sqrt();
    let cr = (gam * pr / rr).sqrt();
    let fk = |p: f64, rk: f64, pk: f64, ck: f64| -> (f64, f64) {
        if p > pk {
            let a = 2.0 / ((gam + 1.0) * rk);
            let b = (gam - 1.0) / (gam + 1.0) * pk;
            let q = (a / (p + b)).sqrt();
            ((p - pk) * q, (1.0 - (p - pk) / (2.0 * (b + p))) * q)
        } else {
            let f = 2.0 * ck / (gam - 1.0) * ((p / pk).powf((gam - 1.0) / (2.0 * gam)) - 1.0);
            let fd = (p / pk).powf(-(gam + 1.0) / (2.0 * gam)) / (rk * ck);
            (f, fd)
        }
    };
    let mut p = 0.5 * (pl + pr);
    for _ in 0..100 {
        let (f1, d1) = fk(p, rl, pl, cl);
        let (f2, d2) = fk(p, rr, pr, cr);
        let dp = (f1 + f2 + ur - ul) / (d1 + d2);
        p = (p - dp).max(1e-8);
        if dp.abs() < 1e-12 * p {
            break;
        }
    }
    let (f1, _) = fk(p, rl, pl, cl);
    let (f2, _) = fk(p, rr, pr, cr);
    let us = 0.5 * (ul + ur) + 0.5 * (f2 - f1);
    if s <= us {
        // Left of the contact.
        if p > pl {
            let sl = ul - cl * ((gam + 1.0) / (2.0 * gam) * p / pl + (gam - 1.0) / (2.0 * gam)).sqrt();
            if s < sl {
                return rl;
            }
            let g1 = (gam - 1.0) / (gam + 1.0);
            rl * (p / pl + g1) / (g1 * p / pl + 1.0)
        } else {
            let head = ul - cl;
            let cstar = cl * (p / pl).powf((gam - 1.0) / (2.0 * gam));
            let tail = us - cstar;
            if s < head {
                rl
            } else if s > tail {
                rl * (p / pl).powf(1.0 / gam)
            } else {
                let c = 2.0 / (gam + 1.0) * (cl + 0.5 * (gam - 1.0) * (ul - s));
                rl * (c / cl).powf(2.0 / (gam - 1.0))
            }
        }
    } else if p > pr {
        let sr = ur + cr * ((gam + 1.0) / (2.0 * gam) * p / pr + (gam - 1.0) / (2.0 * gam)).sqrt();
        if s > sr {
            return rr;
        }
        let g1 = (gam - 1.0) / (gam + 1.0);
        rr * (p / pr + g1) / (g1 * p / pr + 1.0)
    } else {
        let head = ur + cr;
        let cstar = cr * (p / pr).powf((gam - 1.0) / (2.0 * gam));
        let tail = us + cstar;
        if s > head {
            rr
        } else if s < tail {
            rr * (p / pr).powf(1.0 / gam)
        } else {
            let c = 2.0 / (gam + 1.0) * (cr - 0.5 * (gam - 1.0) * (ur - s));
            rr * (c / cr).powf(2.0 / (gam - 1.0))
        }
    }
}

/// Runs the Sod problem on `n` cells to time `t_end`; returns (dx, L1 density error).
fn sod(n: usize, t_end: f64) -> (f64, f64) {
    let g = gas();
    let mut pipe = Pipe::new(&spec(1.0, 1.001 / n as f64, 0.05, 0.05, FrictionModel::Inviscid, WallHeatModel::Adiabatic), &g, 1e5, 300.0, AIR);
    assert_eq!(pipe.n_cells(), n);
    let (tl, tr) = (1e5 / (1.0 * g.r(&AIR)), 1e4 / (0.125 * g.r(&AIR)));
    for i in 0..n {
        if pipe.x[i] < 0.5 {
            set_cell(&mut pipe, &g, i, 1.0, 0.0, tl, AIR);
        } else {
            set_cell(&mut pipe, &g, i, 0.125, 0.0, tr, AIR);
        }
    }
    let gam = 1.4;
    let mut t = 0.0;
    let mut steps = 0;
    while t < t_end - 1e-15 {
        let dt = pipe.max_stable_dt().min(t_end - t);
        let el = pipe.end_state(End::Left);
        let er = pipe.end_state(End::Right);
        let fl = FaceFlux::wall(el.p, el.area);
        let fr = FaceFlux::wall(er.p, er.area);
        pipe.step(&g, dt, &fl, &fr);
        t += dt;
        steps += 1;
    }
    assert!(steps > 0);
    let dx = pipe.dx();
    let mut err = 0.0;
    for i in 0..n {
        let ex = exact_density((1.0, 0.0, 1e5), (0.125, 0.0, 1e4), gam, (pipe.x[i] - 0.5) / t_end);
        err += (pipe.cell(i).rho - ex).abs() * dx;
    }
    (dx, err)
}

#[test]
fn sod_shock_tube_l1_and_order() {
    let t_end = 4.0e-4;
    let (dx1, e1) = sod(100, t_end);
    let (_, e2) = sod(200, t_end);
    let (_, e3) = sod(400, t_end);
    eprintln!("Sod L1 errors (dx, err): ({dx1}, {e1}), ({}, {e2}), ({}, {e3})", dx1 / 2.0, dx1 / 4.0);
    // Density L1 norm is a fraction of the total density integral (~0.56 kg/m for this problem).
    assert!(e3 / 0.56 < 0.01, "L1 relative error {}", e3 / 0.56);
    let order = (e2 / e3).log2();
    assert!(order > 0.7, "observed order {order}");
    assert!(e1 > e2 && e2 > e3);
}

#[test]
#[cfg_attr(debug_assertions, ignore)]
fn closed_closed_resonance_frequency() {
    let g = gas();
    let length = 0.5;
    let mut pipe = Pipe::new(&spec(length, length / 100.0, 0.05, 0.05, FrictionModel::Inviscid, WallHeatModel::Adiabatic), &g, 1e5, 300.0, AIR);
    // Isentropic standing-wave perturbation of the first mode, p = p0 (1 + 1 %) cos-shaped.
    let gam = g.gamma(&AIR, 300.0);
    let rho0 = 1e5 / (g.r(&AIR) * 300.0);
    let n = pipe.n_cells();
    for i in 0..n {
        let x = pipe.x[i];
        let eps = 0.01 * (PI * x / length).cos();
        let ratio = 1.0 + eps;
        let rho = rho0 * ratio.powf(1.0 / gam);
        let t = 300.0 * ratio.powf((gam - 1.0) / gam);
        set_cell(&mut pipe, &g, i, rho, 0.0, t, AIR);
    }
    let a = (gam * 1e5 / rho0).sqrt();
    let f_exact = a / (2.0 * length);
    let p0 = 1e5;
    let t_end = 10.0 / f_exact;
    let mut t = 0.0;
    let mut crossings = Vec::new();
    let mut prev = pipe.cell(0).p - p0;
    let mut tprev = 0.0;
    while t < t_end {
        let dt = pipe.max_stable_dt();
        let el = pipe.end_state(End::Left);
        let er = pipe.end_state(End::Right);
        pipe.step(&g, dt, &FaceFlux::wall(el.p, el.area), &FaceFlux::wall(er.p, er.area));
        t += dt;
        let cur = pipe.cell(0).p - p0;
        if prev * cur < 0.0 {
            let frac = prev / (prev - cur);
            crossings.push(tprev + frac * dt);
        }
        prev = cur;
        tprev = t;
    }
    assert!(crossings.len() > 10);
    let half: Vec<f64> = crossings.windows(2).map(|w| w[1] - w[0]).collect();
    let mean = half.iter().sum::<f64>() / half.len() as f64;
    let f_num = 0.5 / mean;
    let rel = (f_num - f_exact).abs() / f_exact;
    eprintln!("resonance: f_num = {f_num:.2} Hz, f_exact = {f_exact:.2} Hz, error = {:.3} %", rel * 100.0);
    assert!(rel < 0.01);
}

#[test]
#[cfg_attr(debug_assertions, ignore)]
fn isothermal_wall_outlet_temperature() {
    // Incropera 2011 §8.3: T_out = T_w − (T_w − T_in) exp(−hPL/(ṁ c_p)).
    let g = gas();
    let (length, d) = (1.0, 0.05);
    let (tw, tin, uin, pin) = (400.0, 300.0, 10.0, 1e5);
    let h = 50.0;
    // Constant wall temperature: external wall mode with the wall held at tw.
    let mut sp = spec(length, 0.02, d, d, FrictionModel::Inviscid, WallHeatModel::Constant { h });
    sp.external_wall = true;
    let mut pipe = Pipe::new(&sp, &g, pin, tin, AIR);
    pipe.set_wall_temperature(tw);
    let a = 0.25 * PI * d * d;
    let rho_in = pin / (g.r(&AIR) * tin);
    let mdot = rho_in * uin * a;
    let h_in = g.h(&AIR, tin);
    let t_end = 0.6;
    let mut t = 0.0;
    while t < t_end {
        let dt = pipe.max_stable_dt();
        let left = FaceFlux::advective(mdot, &AIR, h_in, uin, pin, a);
        let e = pipe.end_state(End::Right);
        let out_mass = e.rho * e.u_in * e.area;
        // Pressure-type outlet: the face carries the imposed back pressure, the mass flux is the
        // cell state (zero gradient in velocity and enthalpy).
        let right = FaceFlux::advective(out_mass, &e.y, e.h, e.u_in, pin, e.area);
        pipe.step(&g, dt, &left, &right);
        t += dt;
    }
    let t_out = pipe.cell(pipe.n_cells() - 1).t;
    let ratio = (-h * PI * d * length / (mdot * g.cp(&AIR, tin))).exp();
    let expected = tw - (tw - tin) * ratio;
    let rel = (t_out - expected).abs() / (expected - tin);
    eprintln!("isothermal: T_out = {t_out:.2} K, expected {expected:.2} K, rel error on rise {:.3} %", rel * 100.0);
    assert!(rel < 0.05, "T_out {t_out} vs {expected}");
    assert_eq!(pipe.wall_temperatures()[0], tw);
}

#[test]
fn conservation_closed_tapered_pipe_with_friction_and_heat() {
    let g = gas();
    let sp = PipeSpec {
        friction: FrictionModel::Haaland { roughness: 1e-4 },
        heat: WallHeatModel::Constant { h: 100.0 },
        ..spec(1.0, 0.02, 0.04, 0.06, FrictionModel::Blasius, WallHeatModel::Adiabatic)
    };
    let mut pipe = Pipe::new(&sp, &g, 1e5, 300.0, [0.9, 0.06, 0.04]);
    let n = pipe.n_cells();
    // Pulse: high-pressure, burned-gas slug in the middle, moving pulse.
    for i in 0..n {
        let x = pipe.x[i];
        if (x - 0.5).abs() < 0.1 {
            set_cell(&mut pipe, &g, i, 2.0, 5.0, 900.0, [0.5, 0.1, 0.4]);
        }
    }
    let e0 = pipe.energy() + pipe.wall_energy() + pipe.pending_wall_heat() + pipe.heat_to_ambient();
    let m0 = pipe.mass();
    let s0 = pipe.species_mass();
    let mut t = 0.0;
    let mut k = 0;
    while t < 0.05 {
        let dt = pipe.max_stable_dt();
        let el = pipe.end_state(End::Left);
        let er = pipe.end_state(End::Right);
        pipe.step(&g, dt, &FaceFlux::wall(el.p, el.area), &FaceFlux::wall(er.p, er.area));
        t += dt;
        k += 1;
        if k % 50 == 0 {
            pipe.step_walls(50.0 * dt);
        }
    }
    pipe.step_walls(1e-3);
    let e1 = pipe.energy() + pipe.wall_energy() + pipe.pending_wall_heat() + pipe.heat_to_ambient();
    let rel = (e1 - e0).abs() / e0.abs();
    eprintln!("conservation: relative energy drift {rel:e}, mass drift {:e}", (pipe.mass() - m0) / m0);
    assert!(rel < 1e-11, "energy drift {rel}");
    assert!(((pipe.mass() - m0) / m0).abs() < 1e-13);
    let s1 = pipe.species_mass();
    for k in 0..3 {
        assert!((s1[k] - s0[k]).abs() < 1e-13 * m0, "species {k}");
    }
    assert!(pipe.heat_to_ambient() != 0.0 || pipe.wall_energy() > 0.0);
}

#[test]
fn uniform_state_at_rest_stays_at_rest() {
    let g = gas();
    let sp = spec(1.0, 0.02, 0.04, 0.08, FrictionModel::Blasius, WallHeatModel::Adiabatic);
    let mut pipe = Pipe::new(&sp, &g, 1e5, 300.0, AIR);
    let p0 = pipe.cell(0).p;
    let mut umax = 0.0_f64;
    let mut pdev = 0.0_f64;
    for _ in 0..2000 {
        let dt = pipe.max_stable_dt();
        let el = pipe.end_state(End::Left);
        let er = pipe.end_state(End::Right);
        pipe.step(&g, dt, &FaceFlux::wall(el.p, el.area), &FaceFlux::wall(er.p, er.area));
        for i in 0..pipe.n_cells() {
            let c = pipe.cell(i);
            umax = umax.max(c.u.abs());
            pdev = pdev.max((c.p - p0).abs() / p0);
        }
    }
    eprintln!("rest state, tapered pipe: max |u| = {umax:e} m/s, max relative pressure deviation = {pdev:e}");
    assert!(umax < 1e-9);
    assert!(pdev < 1e-12);
}

#[test]
fn cfl_subcycling_triggers_and_stays_stable() {
    let g = gas();
    let mut pipe = Pipe::new(&spec(0.5, 0.01, 0.05, 0.05, FrictionModel::Blasius, WallHeatModel::Adiabatic), &g, 1e5, 300.0, AIR);
    let n = pipe.n_cells();
    set_cell_p(&mut pipe, &g, n / 2, 1.5, 2e5, AIR);
    let dt_stable = pipe.max_stable_dt();
    let m0 = pipe.mass();
    let el = pipe.end_state(End::Left);
    let er = pipe.end_state(End::Right);
    pipe.step(&g, 5.0 * dt_stable, &FaceFlux::wall(el.p, el.area), &FaceFlux::wall(er.p, er.area));
    assert!(pipe.substeps() >= 4, "substeps {}", pipe.substeps());
    for i in 0..n {
        let c = pipe.cell(i);
        assert!(c.rho.is_finite() && c.rho > 0.0 && c.p.is_finite() && c.p > 0.0);
    }
    assert!(((pipe.mass() - m0) / m0).abs() < 1e-13);
}

#[test]
fn external_wall_mode_conserves_energy_exactly() {
    let g = gas();
    let mut sp = spec(0.5, 0.01, 0.05, 0.05, FrictionModel::Inviscid, WallHeatModel::Constant { h: 80.0 });
    sp.external_wall = true;
    let mut pipe = Pipe::new(&sp, &g, 1e5, 300.0, AIR);
    pipe.set_wall_temperature(450.0);
    let n = pipe.n_cells();
    set_cell(&mut pipe, &g, n / 2, 1.5, 3.0, 500.0, AIR);
    let e0 = pipe.energy();
    let mut taken = 0.0;
    let mut t = 0.0;
    while t < 0.01 {
        let dt = pipe.max_stable_dt();
        let el = pipe.end_state(End::Left);
        let er = pipe.end_state(End::Right);
        pipe.step(&g, dt, &FaceFlux::wall(el.p, el.area), &FaceFlux::wall(er.p, er.area));
        taken += pipe.take_wall_heat();
        t += dt;
    }
    let drift = (pipe.energy() - e0 + taken).abs() / e0.abs();
    assert!(drift < 1e-12, "drift {drift}");
    // Gas starts colder than the wall (450 K): net heat flows into the gas, so taken < 0.
    assert!(taken < 0.0, "taken {taken}");
    assert_eq!(pipe.take_wall_heat(), 0.0);
    assert!(pipe.wall_h(n / 2) > 0.0);
    // Step_walls is a no-op in external mode.
    pipe.step_walls(1e-3);
    assert_eq!(pipe.wall_temperatures()[0], 450.0);
}

#[test]
fn newton_warm_start_error() {
    // One warm-started Newton step on GasModel::u, from a temperature 50 K off.
    let g = gas();
    let y = [0.7, 0.05, 0.25];
    let mut worst = 0.0_f64;
    for t in [300.0, 800.0, 1500.0, 2500.0] {
        for dt0 in [-50.0, 50.0] {
            let target = g.u(&y, t);
            let t1 = (t + dt0) - (g.u(&y, t + dt0) - target) / g.cv(&y, t + dt0);
            worst = worst.max((t1 - t).abs());
        }
    }
    eprintln!("one Newton step, worst temperature error for a 50 K warm start: {worst:.3} K");
    assert!(worst < 1.0);
}

#[test]
#[ignore = "timing report, checks nothing"]
fn timing_ns_per_cell_step() {
    let g = gas();
    let mut pipe = Pipe::new(&spec(1.0, 1.0 / 1000.0, 0.05, 0.05, FrictionModel::Blasius, WallHeatModel::Colburn), &g, 1e5, 500.0, AIR);
    let n = pipe.n_cells();
    set_cell_p(&mut pipe, &g, n / 2, 1.5, 2e5, AIR);
    let steps = 300;
    let dt = pipe.max_stable_dt();
    let start = std::time::Instant::now();
    for _ in 0..steps {
        let el = pipe.end_state(End::Left);
        let er = pipe.end_state(End::Right);
        pipe.step(&g, dt, &FaceFlux::wall(el.p, el.area), &FaceFlux::wall(er.p, er.area));
    }
    let ns = start.elapsed().as_nanos() as f64 / (steps as f64 * n as f64);
    eprintln!("timing: {ns:.1} ns per cell per step (release, {n} cells)");
}



/// Runs the non-trivial regression scenario and returns (p, T, u) of every cell.
fn regression_scenario() -> Vec<[f64; 3]> {
    let g = gas();
    let y0 = [0.9, 0.05, 0.05];
    let mut pipe = Pipe::new(&spec(0.6, 0.02, 0.05, 0.03, FrictionModel::Blasius, WallHeatModel::Colburn), &g, 1.0e5, 450.0, y0);
    let n = pipe.n_cells();
    // Strong pressure pulse with burned/fuel-rich cells.
    for i in 4..8 {
        set_cell_p(&mut pipe, &g, i, 1.8, 2.8e5, [0.3, 0.0, 0.7]);
    }
    for i in 18..21 {
        set_cell_p(&mut pipe, &g, i, 1.0, 1.5e5, [0.6, 0.4, 0.0]);
    }
    let inflow = FaceFlux::advective(2.0e-4, &[0.5, 0.0, 0.5], g.h(&[0.5, 0.0, 0.5], 900.0), 1.5, 1.0e5, pipe.area_face[0]);
    let dt = pipe.max_stable_dt();
    for s in 0..2000 {
        let l = if s < 600 { inflow } else { FaceFlux::wall(1.0e5, pipe.area_face[0]) };
        // Open-ish right end: constant outflow of the end cell's gas.
        let es = pipe.end_state(End::Right);
        let mdot = -1.0e-4;
        let out = FaceFlux::advective(mdot, &es.y, es.h, -1.0, es.p, es.area);
        pipe.step(&g, dt, &l, &out);
    }
    (0..n)
        .map(|i| {
            let c = pipe.cell(i);
            [c.p, c.t, c.u]
        })
        .collect()
}

#[test]
fn regression_matches_recorded_values() {
    let got = regression_scenario();
    if std::env::var("PISTONFORGE_DUMP_REGRESSION").is_ok() {
        for c in &got {
            println!("    [{:e}, {:e}, {:e}],", c[0], c[1], c[2]);
        }
    }
    assert_eq!(got.len(), RECORDED.len());
    let mut worst = 0.0_f64;
    for (c, r) in got.iter().zip(RECORDED.iter()) {
        for k in 0..3 {
            worst = worst.max((c[k] - r[k]).abs() / r[k].abs().max(if k == 2 { 1.0 } else { 0.0 }));
        }
    }
    eprintln!("regression: worst relative deviation from the recorded values {worst:.2e}");
    for (i, (c, r)) in got.iter().zip(RECORDED.iter()).enumerate() {
        for k in 0..3 {
            let scale = r[k].abs().max(if k == 2 { 1.0 } else { 0.0 });
            assert!((c[k] - r[k]).abs() <= 1e-9 * scale, "cell {i} var {k}: {} vs {}", c[k], r[k]);
        }
    }
}

/// (p, T, u) of every cell, recorded from the solver before the kernel optimisation (re-recorded in
/// milestone 6: the fuel-vapour enthalpy is now anchored on LHV + h_fg; and after the lump-linear frozen
/// EOS, which changes this scenario of strong composition interfaces; then after the full Newton
/// temperature inversion on large changes, milestone 9).
const RECORDED: [[f64; 3]; 30] = [
    [4.03111532495597e5, 3.475469471139093e2, -2.0749544006759345e2],
    [9.184393156920777e4, 2.1481836861991846e2, 4.833268831825148e-1],
    [9.18050667586671e4, 2.7425644098207385e2, 5.667429135967811e-1],
    [9.180598515029775e4, 3.2977696600419716e2, 5.610966318168676e-1],
    [9.18060504401883e4, 3.78346558561891e2, 5.547768451988233e-1],
    [9.18061878083808e4, 4.050386385536752e2, 5.4723690805575e-1],
    [9.180634098546287e4, 4.151931689471996e2, 5.391020427755149e-1],
    [9.180649155231814e4, 4.2066145476105993e2, 5.305982406633392e-1],
    [9.180663879022634e4, 4.247270373832777e2, 5.217667788681494e-1],
    [9.180678602772883e4, 4.2697354453799727e2, 5.126397544242146e-1],
    [9.180693312868058e4, 4.279143956076888e2, 5.032727990582818e-1],
    [9.180707716441691e4, 4.29077287779115e2, 4.936772727868131e-1],
    [9.180721732204173e4, 4.3257496846724626e2, 4.8377096598866826e-1],
    [9.180735111057674e4, 4.422856789841251e2, 4.7329218307850385e-1],
    [9.180747099023378e4, 4.639694880494001e2, 4.616830344489873e-1],
    [9.18075475514548e4, 5.017126166317919e2, 4.4827133364642957e-1],
    [9.180758868190525e4, 5.530219568513992e2, 4.3315072823697237e-1],
    [9.180763284839515e4, 5.963838562735149e2, 4.164353814711016e-1],
    [9.180773739892949e4, 6.064365263593378e2, 3.969642928343695e-1],
    [9.180786018395126e4, 6.029143187363492e2, 3.762125617824861e-1],
    [9.180798113669375e4, 5.841866852503078e2, 3.548576299171749e-1],
    [9.180812753794018e4, 5.427366163931194e2, 3.3385950524069974e-1],
    [9.180826340339771e4, 4.9138628062698035e2, 3.149437726349812e-1],
    [9.180838590195774e4, 4.5230497869659484e2, 2.9773759663675153e-1],
    [9.180852341143524e4, 4.323282837194944e2, 2.80905479671039e-1],
    [9.180862642275867e4, 4.2430675212532014e2, 2.640078764868568e-1],
    [9.180871105184102e4, 4.2160280917122344e2, 2.466444952425422e-1],
    [9.1808756943959e4, 4.2115674613881765e2, 2.287128006611114e-1],
    [9.180775586207015e4, 4.209255160171546e2, 2.0973967087769613e-1],
    [9.181143477771232e4, 4.200064594196082e2, 2.0533445410885262e-1],
];


/// Interface between fresh and burned gas at uniform pressure and velocity, advected through a
/// periodic-like pipe (inflow of the left state, outflow at the right): exact solution keeps
/// p and u uniform. Returns the worst relative pressure and absolute velocity deviation.
fn contact_errors(y_l: Composition, t_l: f64, y_r: Composition, t_r: f64, u0: f64, steps: usize) -> (f64, f64) {
    let g = gas();
    let p0 = 1.0e5;
    let mut pipe = Pipe::new(&spec(1.0, 0.01, 0.04, 0.04, FrictionModel::Inviscid, WallHeatModel::Adiabatic), &g, p0, t_r, y_r);
    let n = pipe.n_cells();
    for i in 0..n {
        let (y, t) = if i < n / 4 { (y_l, t_l) } else { (y_r, t_r) };
        set_cell(&mut pipe, &g, i, p0 / (g.r(&y) * t), u0, t, y);
    }
    let rho_l = p0 / (g.r(&y_l) * t_l);
    let a = pipe.area_face[0];
    let inflow = FaceFlux { mass: rho_l * u0 * a, momentum: (rho_l * u0 * u0 + p0) * a, energy: rho_l * u0 * a * (g.h(&y_l, t_l) + 0.5 * u0 * u0), species: [rho_l * u0 * a * y_l[0], rho_l * u0 * a * y_l[1], rho_l * u0 * a * y_l[2]] };
    let dt = 0.8 * pipe.max_stable_dt();
    let (mut ep, mut eu) = (0.0_f64, 0.0_f64);
    for _ in 0..steps {
        let es = pipe.end_state(End::Right);
        let rho_r = es.p / (es.r * es.t);
        let m = rho_r * u0 * es.area;
        // Outflow at the imposed pressure p0 and velocity u0 (normal pointing into the pipe: −x).
        let out = FaceFlux { mass: -m, momentum: (rho_r * u0 * u0 + p0) * es.area, energy: -m * (es.h + 0.5 * u0 * u0), species: [-m * es.y[0], -m * es.y[1], -m * es.y[2]] };
        pipe.step(&g, dt, &inflow, &out);
        for i in 2..n - 2 {
            let c = pipe.cell(i);
            ep = ep.max((c.p - p0).abs() / p0);
            eu = eu.max((c.u - u0).abs());
        }
    }
    (ep, eu)
}

/// Composition interfaces at uniform pressure and velocity stay in pressure equilibrium (lump-linear
/// frozen EOS). Without it: 3.7 % and 12.5 m/s at a fresh/burned interface at 300 K. Temperature
/// interfaces keep a small residual: the numerical mixing of gases whose c_v depends on T changes the
/// pressure, which an energy-conserving scheme cannot avoid (Abgrall 1996).
#[test]
fn contact_interfaces_keep_pressure() {
    let g = gas();
    let fresh = g.fresh_mixture(1.0, 0.0);
    let burned = crate::thermo::mixture::fractions(&g.burn(&fresh));
    let cases = [
        ("control air/air 300/300 K", AIR, 300.0, AIR, 300.0, 1e-12, 1e-9),
        ("fresh/burned 300/300 K", fresh, 300.0, burned, 300.0, 1e-5, 1e-2),
        ("air/fuel-rich 300/300 K", AIR, 300.0, [0.6, 0.4, 0.0], 300.0, 1e-3, 0.1),
        ("fresh/burned 300/1000 K", fresh, 300.0, burned, 1000.0, 4e-3, 1.0),
        ("air/air 300/1000 K", AIR, 300.0, AIR, 1000.0, 8e-3, 2.0),
    ];
    for (name, yl, tl, yr, tr, max_p, max_u) in cases {
        let (ep, eu) = contact_errors(yl, tl, yr, tr, 20.0, 1500);
        eprintln!("{name}: max |dp|/p = {ep:.2e}, max |du| = {eu:.3} m/s");
        assert!(ep < max_p && eu < max_u, "{name}: {ep:.2e}, {eu:.3} m/s");
    }
}

/// The unused lanes past the last cell never reach the result: whatever they hold, every cell evolves
/// bit for bit the same (all remainders of the length by four; tapered pipe, friction, wall heat, lateral
/// sources, temperatures on both sides of the polynomial boundary at 1000 K).
#[test]
fn unused_lanes_never_reach_the_cells() {
    let g = gas();
    for n in [1usize, 2, 3, 4, 5, 6, 7, 23] {
        let run = |dirt: f64| {
            let mut p = Pipe::new(&spec(0.01 * n as f64 - 0.001, 0.01, 0.035, 0.05, FrictionModel::Blasius, WallHeatModel::Colburn), &g, 1.5e5, 900.0, AIR);
            assert_eq!(p.n_cells(), n);
            for i in 0..n {
                let f = i as f64 / n as f64;
                let y = if i % 3 == 0 { [0.95, 0.0, 0.05] } else { [0.6, 0.03, 0.37] };
                let t = 700.0 + 600.0 * f;
                let rho = (1.5e5 + 4.0e4 * (6.0 * f).sin()) / (g.r(&y) * t);
                set_cell(&mut p, &g, i, rho, 30.0 * (f - 0.5), t, y);
            }
            for s in 0..200 {
                let l = crate::network::closed_end(&p.end_state(End::Left));
                let r = crate::network::closed_end(&p.end_state(End::Right));
                if s % 3 == 0 {
                    p.add_lateral(n / 2, &CellSource::outflow(1e-4, &p.cell_state(n / 2)));
                }
                p.step(&g, 8.0e-6, &l, &r);
                // Scales everything the kernels left past the end of the pipe.
                let s = &mut p.scratch;
                let columns = s.w.iter_mut().chain(&mut s.hl).chain(&mut s.lin).chain([&mut s.gam, &mut s.inv_cv, &mut s.inv_gm1, &mut s.cp]);
                for c in columns {
                    c[n..].iter_mut().for_each(|v| *v *= dirt);
                }
                for c in [&mut p.mass, &mut p.mom, &mut p.energy, &mut p.temp] {
                    c[n..].iter_mut().for_each(|v| *v *= dirt);
                }
            }
            (0..n).flat_map(|i| {
                let c = p.cell(i);
                [c.p.to_bits(), c.t.to_bits(), c.u.to_bits()]
            }).collect::<Vec<u64>>()
        };
        assert_eq!(run(1.0), run(1.7), "{n} cells");
    }
}

/// End states read from the primitive columns equal those computed from the conserved state.
#[test]
fn end_states_from_the_columns_match_the_conserved_state() {
    let g = gas();
    let mut p = Pipe::new(&spec(0.09, 0.01, 0.035, 0.05, FrictionModel::Blasius, WallHeatModel::Colburn), &g, 1.5e5, 900.0, [0.6, 0.03, 0.37]);
    set_cell_p(&mut p, &g, 3, 1.0, 3.0e5, AIR);
    for _ in 0..50 {
        let (l, r) = (p.end_state(End::Left), p.end_state(End::Right));
        p.step(&g, 8.0e-6, &crate::network::closed_end(&l), &crate::network::closed_end(&r));
    }
    let a = p.end_state(End::Right);
    p.fresh = false;
    let b = p.end_state(End::Right);
    for (x, y) in [(a.rho, b.rho), (a.p, b.p), (a.t, b.t), (a.gamma, b.gamma), (a.h, b.h), (a.r, b.r), (a.u_in, b.u_in)] {
        assert!((x - y).abs() <= 1e-13 * y.abs(), "{x} vs {y}");
    }
}

/// Pipes stepped as a group give bit for bit the result of each pipe stepped alone, in double precision;
/// in single precision they stay close and conserve mass and energy to double-precision round-off.
#[test]
fn grouped_pipes_match_pipes_stepped_alone() {
    let g = gas();
    let make = || -> Vec<Pipe> {
        [23usize, 2, 12, 1, 7, 10, 3]
            .iter()
            .enumerate()
            .map(|(k, &n)| {
                let mut p = Pipe::new(&spec(0.03 * n as f64 - 0.001, 0.03, 0.035, 0.03 + 0.003 * k as f64, FrictionModel::Blasius, WallHeatModel::Adiabatic), &g, 1.1e5, 500.0, [0.7, 0.02, 0.28]);
                assert_eq!(p.n_cells(), n);
                set_cell_p(&mut p, &g, n / 2, 1.1, 1.9e5, [0.2, 0.0, 0.8]);
                p
            })
            .collect()
    };
    let dt = 1.0 / 48_000.0;
    let walls = |p: &Pipe| [End::Left, End::Right].map(|e| crate::network::closed_end(&p.end_state(e)));
    let mut alone = make();
    let run = |double: bool| {
        let mut pipes = make();
        let mut groups = PipeGroup::plan(&pipes, &(0..pipes.len()).collect::<Vec<_>>(), double);
        assert!(groups.len() > 1);
        for _ in 0..1000 {
            for gr in &mut groups {
                let members = gr.members().to_vec();
                let flux: Vec<_> = members.iter().map(|&i| walls(&pipes[i])).collect();
                let mut refs: Vec<(usize, &mut Pipe)> = pipes.iter_mut().enumerate().filter(|(i, _)| members.contains(i)).collect();
                refs.sort_by_key(|(i, _)| members.iter().position(|m| m == i));
                let mut refs: Vec<Option<&mut Pipe>> = refs.into_iter().map(|(_, p)| Some(p)).collect();
                gr.step(&mut refs, &flux, &g, dt, &mut |_, _| panic!("no sub-step expected"));
            }
        }
        pipes
    };
    let (double, single) = (run(true), run(false));
    let start: Vec<(f64, f64)> = alone.iter().map(|p| (p.mass(), p.energy())).collect();
    for p in &mut alone {
        for _ in 0..1000 {
            let [l, r] = walls(p);
            p.step(&g, dt, &l, &r);
        }
    }
    for (k, a) in alone.iter().enumerate() {
        assert_eq!(a.columns(), double[k].columns(), "pipe {k}");
        assert!((single[k].mass() / start[k].0 - 1.0).abs() < 1e-13, "mass of pipe {k}");
        assert!((single[k].energy() - start[k].1).abs() < 1e-12 * start[k].1.abs().max(start[k].0 * 1e6), "energy of pipe {k}");
        for i in 0..a.n_cells() {
            let (x, y) = (a.cell(i), single[k].cell(i));
            assert!((x.p / y.p - 1.0).abs() < 2e-5 && (x.t / y.t - 1.0).abs() < 2e-5, "pipe {k} cell {i}: {x:?} {y:?}");
        }
    }
}
