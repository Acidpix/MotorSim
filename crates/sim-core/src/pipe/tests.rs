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
#[cfg_attr(debug_assertions, ignore)]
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
    if std::env::var("MOTORSIM_DUMP_REGRESSION").is_ok() {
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

/// (p, T, u) of every cell, recorded from the solver before the kernel optimisation.
const RECORDED: [[f64; 3]; 30] = [
    [2.6044144994315278e5, 3.5300201497548187e2, -1.7121888143998342e2],
    [9.556492912690114e4, 2.7607835647157395e2, 5.574919303387483e-1],
    [9.554060683130872e4, 2.714194345952064e2, 6.10444218598925e-1],
    [9.554109734300249e4, 2.738616676006958e2, 6.065739984003601e-1],
    [9.554078615128278e4, 2.993350018536206e2, 5.986502098418155e-1],
    [9.554070251483865e4, 3.9487741197829456e2, 5.859464204693987e-1],
    [9.554192666166624e4, 6.390635985019024e2, 5.754680638067969e-1],
    [9.554115763559708e4, 9.021338086732181e2, 5.66055595312373e-1],
    [9.554030051056614e4, 9.88264688063677e2, 5.427783189596735e-1],
    [9.554163276113605e4, 9.87983677647166e2, 5.205736293173752e-1],
    [9.554214726302552e4, 9.067417650787312e2, 5.116658628825359e-1],
    [9.554166303160519e4, 7.304555367911395e2, 5.044740928336033e-1],
    [9.554497182786484e4, 5.378852428537257e2, 5.039277268564823e-1],
    [9.557245082777087e4, 2.677999864116856e2, 6.102307139111403e-1],
    [9.549121320669797e4, 1.1284594171505967e2, 5.910778318858144e-1],
    [9.552006394349817e4, 1.6210196490797637e2, 4.1257832446882503e-1],
    [9.555135811672376e4, 4.592049324173281e2, 3.814440335451471e-1],
    [9.554399625676939e4, 6.62702010530881e2, 3.9828974785381493e-1],
    [9.554463926693317e4, 6.811299960379639e2, 3.8475167825126383e-1],
    [9.55444797378385e4, 6.675666104654166e2, 3.654222433866843e-1],
    [9.55447034735791e4, 6.606979631292918e2, 3.431512580516906e-1],
    [9.554489383383989e4, 6.355381246242598e2, 3.2229600462072716e-1],
    [9.554539008051659e4, 5.700271069506683e2, 3.05877363678836e-1],
    [9.55461615519191e4, 4.4434208417468017e2, 2.9636126798053963e-1],
    [9.554422170689616e4, 3.612875975909826e2, 2.797830474791631e-1],
    [9.554528612603128e4, 3.6118465455238044e2, 2.5573173273434185e-1],
    [9.554587416577722e4, 3.8718184701893915e2, 2.374566029608402e-1],
    [9.554588097516801e4, 4.152484122694967e2, 2.207795896981904e-1],
    [9.554487820326636e4, 4.250276512981664e2, 2.0307968841774032e-1],
    [9.554849910531826e4, 4.250125398682505e2, 1.9896352331843317e-1],
];

