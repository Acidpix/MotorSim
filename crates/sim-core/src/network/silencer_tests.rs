//! Validation of the silencer building blocks: expansion chamber transmission loss (Munjal 2014),
//! Helmholtz resonator, perforated sections, absorbent law and air filter.

use super::*;
use crate::flow::face::{End, EndState, FaceFlux};
use crate::flow::orifice::{mass_flow, GasState};
use crate::pipe::{
    ExternalConvection, FrictionModel, Pipe, PipeSpec, PipeWallSpec, WallHeatModel,
};
use crate::thermal::materials::Material;
use crate::thermo::mixture::{Composition, FuelSpec, GasModel};
use std::f64::consts::PI;

const AIR: Composition = [1.0, 0.0, 0.0];
const P0: f64 = 101_325.0;
const T0: f64 = 293.15;

fn gas() -> GasModel {
    GasModel::new(FuelSpec::isooctane())
}

fn make_pipe(g: &GasModel, length: f64, d: f64, dx: f64, p: f64, t: f64, y: Composition) -> Pipe {
    let spec = PipeSpec {
        name: "t".into(),
        length,
        d_left: d,
        d_right: d,
        dx_target: dx,
        friction: FrictionModel::Inviscid,
        heat: WallHeatModel::Adiabatic,
        wall: PipeWallSpec {
            material: Material::CastIron,
            thickness: 0.002,
            insulation: None,
            emissivity: 0.7,
            segment_length: 1.0,
            external: ExternalConvection::Natural,
            ambient_temperature: t,
            initial_temperature: t,
        },
        external_wall: true,
    };
    Pipe::new(&spec, g, p, t, y)
}

fn sound_speed(g: &GasModel) -> f64 {
    (g.gamma(&AIR, T0) * g.r(&AIR) * T0).sqrt()
}

/// Discrete Fourier transform magnitude of `x(t_k)` (sample time `dt`) at frequency `f`.
fn dft_mag(x: &[f64], dt: f64, f: f64) -> f64 {
    let (mut re, mut im) = (0.0, 0.0);
    for (k, v) in x.iter().enumerate() {
        let ph = 2.0 * PI * f * k as f64 * dt;
        re += v * ph.cos();
        im -= v * ph.sin();
    }
    (re * re + im * im).sqrt() * dt
}

/// Steps a chain of pipes closed at both outer ends, joined by 2-branch constant-pressure junctions.
/// `hook(pipes, dt)` is called before each step (sets lateral sources) and may return nothing.
fn run_chain(
    g: &GasModel,
    pipes: &mut [Pipe],
    dt: f64,
    steps: usize,
    mut hook: impl FnMut(&mut [Pipe], f64),
    mut sample: impl FnMut(usize, &[Pipe]),
) {
    let n = pipes.len();
    for s in 0..steps {
        hook(pipes, dt);
        let mut left = vec![FaceFlux::zero(); n];
        let mut right = vec![FaceFlux::zero(); n];
        left[0] = closed_end(&pipes[0].end_state(End::Left));
        right[n - 1] = closed_end(&pipes[n - 1].end_state(End::Right));
        for k in 0..n - 1 {
            let ends = [pipes[k].end_state(End::Right), pipes[k + 1].end_state(End::Left)];
            let mut out = [FaceFlux::zero(); 2];
            junction_fluxes(g, &ends, &mut out);
            right[k] = out[0];
            left[k + 1] = out[1];
        }
        for k in 0..n {
            pipes[k].step(g, dt, &left[k], &right[k]);
        }
        sample(s, pipes);
    }
}

/// Launches a small right-going Gaussian pressure pulse in `pipe` (linear plane wave).
fn launch_pulse(g: &GasModel, pipe: &mut Pipe, x0: f64, sigma: f64, amp: f64) {
    let a = sound_speed(g);
    let gam = g.gamma(&AIR, T0);
    let rho = P0 / (g.r(&AIR) * T0);
    for i in 0..pipe.n_cells() {
        let x = pipe.cell(i).x;
        let dp = amp * (-0.5 * ((x - x0) / sigma).powi(2)).exp();
        let u = dp / (rho * a);
        let t = T0 * (1.0 + (gam - 1.0) / gam * dp / P0);
        pipe.set_cell_primitive(i, P0 + dp, u, t, AIR);
    }
}

/// Spectrum magnitude of the transmitted pressure at cell `x_out` of the last pipe at `freqs`, after an
/// incident pulse launched in the first pipe; the chain is run for `t_rec` seconds. The transmission
/// loss is the ratio to the same run with a straight pipe in place of the element (reference run: the
/// numerical decay of the scheme over the common path cancels; the incident and transmitted pipes have
/// the same area so TL = 20 log10 |P_ref / P|).
fn transmitted_spectrum(g: &GasModel, pipes: &mut [Pipe], x_out: f64, t_rec: f64, freqs: &[f64]) -> Vec<f64> {
    let dt = 0.9 * pipes.iter().map(|p| p.max_stable_dt()).fold(f64::INFINITY, f64::min);
    let steps = (t_rec / dt) as usize;
    let last = pipes.len() - 1;
    let i_out = (x_out / pipes[last].dx()) as usize;
    let mut pout = Vec::with_capacity(steps);
    run_chain(g, pipes, dt, steps, |_, _| {}, |_, ps| pout.push(ps[last].cell(i_out).p - P0));
    freqs.iter().map(|&f| dft_mag(&pout, dt, f)).collect()
}

fn tl_db(reference: &[f64], spectrum: &[f64]) -> Vec<f64> {
    reference.iter().zip(spectrum).map(|(r, s)| 20.0 * (r / s).log10()).collect()
}

fn chain_with_pulse(g: &GasModel, mid: impl FnOnce(&GasModel) -> Pipe, len_in: f64, len_out: f64, dx: f64) -> Vec<Pipe> {
    let d = 0.05;
    let mut inlet = make_pipe(g, len_in, d, dx, P0, T0, AIR);
    launch_pulse(g, &mut inlet, 1.0, 0.06, 100.0);
    let outlet = make_pipe(g, len_out, d, dx, P0, T0, AIR);
    vec![inlet, mid(g), outlet]
}

fn chamber_tl(g: &GasModel, m: f64, l_ch: f64, dx: f64, freqs: &[f64]) -> Vec<f64> {
    let d_ch = 0.05 * m.sqrt();
    let reference = chain_with_pulse(g, |g| make_pipe(g, l_ch, 0.05, dx, P0, T0, AIR), 7.0, 10.0, dx);
    let spec_ref = transmitted_spectrum(g, &mut { reference }, 1.0, 0.055, freqs);
    let chamber = chain_with_pulse(g, |g| make_pipe(g, l_ch, d_ch, dx, P0, T0, AIR), 7.0, 10.0, dx);
    let spec = transmitted_spectrum(g, &mut { chamber }, 1.0, 0.055, freqs);
    tl_db(&spec_ref, &spec)
}

#[test]
fn expansion_chamber_tl_matches_munjal() {
    // Simple expansion chamber, area ratio m = 4, length 0.3 m, zero mean flow:
    // TL = 10 log10[1 + (1/4)(m - 1/m)^2 sin^2(kL)] (Munjal 2014 ch. 4; Davis et al. 1954).
    // Plane-wave cutoff of the 0.1 m chamber: 1.84 c / (pi D) = 2.0 kHz; tested up to 1.1 kHz (0.55 fc).
    let g = gas();
    let (m, l_ch) = (4.0_f64, 0.3);
    let c = sound_speed(&g);
    let freqs = [150.0, 300.0, 450.0, 700.0, 850.0, 1000.0, 1100.0];
    let tl = chamber_tl(&g, m, l_ch, 0.02, &freqs);
    let mut worst: f64 = 0.0;
    for (f, sim) in freqs.iter().zip(&tl) {
        let k = 2.0 * PI * f / c;
        let ana = 10.0 * (1.0 + 0.25 * (m - 1.0 / m).powi(2) * (k * l_ch).sin().powi(2)).log10();
        println!("TL f = {f:6.0} Hz  simulated {sim:6.2} dB  analytical {ana:6.2} dB");
        worst = worst.max((sim - ana).abs());
    }
    assert!(worst < 1.5, "worst deviation {worst} dB");
    // Notch (kL = pi) near c/(2L) = 571 Hz: scan the simulated TL minimum.
    let scan: Vec<f64> = (480..=660).step_by(10).map(|f| f as f64).collect();
    let tl = chamber_tl(&g, m, l_ch, 0.02, &scan);
    let (imin, _) = tl.iter().enumerate().fold((0, f64::INFINITY), |a, (i, &v)| if v < a.1 { (i, v) } else { a });
    let f_notch = scan[imin];
    println!("notch at {f_notch} Hz, expected {:.1} Hz", c / (2.0 * l_ch));
    assert!((f_notch / (c / (2.0 * l_ch)) - 1.0).abs() < 0.04);
}

/// Steps a neck pipe (left end: cavity, right end: open to the ambient) and returns the free
/// oscillation frequency of the cavity pressure from upward zero crossings.
fn helmholtz_frequency(g: &GasModel, l_neck_total: f64, d: f64, vol_m3: f64, dx: f64) -> f64 {
    let mut pipe = make_pipe(g, l_neck_total, d, dx, P0, T0, AIR);
    let mut vol = Volume0D::new(g, vol_m3, 1.002 * P0, T0, AIR);
    let open = OpenEnd { p_amb: P0, t_amb: T0, y_amb: AIR, end_correction: false };
    let mut t = 0.0;
    let mut crossings: Vec<f64> = Vec::new();
    let mut prev = vol.state(g).p - P0;
    while t < 0.08 && crossings.len() < 6 {
        let dt = 0.9 * pipe.max_stable_dt();
        let vs = vol.state(g);
        let fl = volume_pipe_flux(g, &vs, &pipe.end_state(End::Left), 0.0);
        let fr = open.flux(g, &pipe.end_state(End::Right));
        pipe.step(g, dt, &fl, &fr);
        vol.apply(dt, &fl.scaled(-1.0));
        t += dt;
        let p = vol.state(g).p - P0;
        if prev < 0.0 && p >= 0.0 {
            crossings.push(t - dt * p / (p - prev));
        }
        prev = p;
    }
    assert!(crossings.len() >= 4, "no oscillation");
    (crossings.len() - 1) as f64 / (crossings[crossings.len() - 1] - crossings[0])
}

#[test]
fn helmholtz_resonator_frequency() {
    // f = (c / 2 pi) sqrt(A / (V L_eff)) (Rayleigh; Kinsler et al. 2000, Fundamentals of Acoustics,
    // sec. 10.3), L_eff = L + 0.85 a (flanged cavity end) + 0.6 a (unflanged open end).
    let g = gas();
    let (d, l_phys, v) = (0.03, 0.06, 2.0e-3);
    let a_r = d / 2.0;
    let l_eff = l_phys + 0.85 * a_r + 0.6 * a_r;
    let f_sim = helmholtz_frequency(&g, l_eff, d, v, 0.005);
    let area = PI * a_r * a_r;
    let f_ana = sound_speed(&g) / (2.0 * PI) * (area / (v * l_eff)).sqrt();
    println!("Helmholtz simulated {f_sim:.2} Hz analytical {f_ana:.2} Hz");
    // The simulated frequency is 4-5 % below the lumped formula, independently of dx and amplitude: the
    // quasi-steady `volume_pipe_flux` nozzle/expansion face behaves like about 0.5 neck radii of extra
    // inertance (measured by scanning L and V). Tolerance set accordingly.
    assert!((f_sim / f_ana - 1.0).abs() < 0.06);
}

fn perf(porosity: f64, absorbent: Option<Absorbent>) -> Perforate {
    Perforate { porosity, hole_diameter: 0.003, cd: 0.7, absorbent }
}

#[test]
fn series_flow_solves_combined_law() {
    let up = GasState { p: 1.5e5, t: 400.0, r: 287.0, gamma: 1.4 };
    let (cd_a, p_down) = (3e-4, 1.0e5);
    let free = series_flow(cd_a, &up, p_down, 0.0);
    assert_eq!(free, mass_flow(cd_a, &up, p_down));
    let k = 2.0e5;
    let m = series_flow(cd_a, &up, p_down, k);
    assert!(m < free && m > 0.0);
    // The pressure after the orifice reproduces the flow through the orifice.
    let p_mid = p_down + k * m;
    assert!((mass_flow(cd_a, &up, p_mid) / m - 1.0).abs() < 1e-7);
    // Very high resistance gives the linear law.
    let m_lin = series_flow(cd_a, &up, p_down, 1e9);
    assert!((m_lin * 1e9 / (up.p - p_down) - 1.0).abs() < 1e-3);
}

fn hot_vol_setup(absorbent: Option<Absorbent>) -> (GasModel, Pipe, Volume0D, Perforate) {
    let g = gas();
    let pipe = make_pipe(&g, 0.4, 0.05, 0.02, 1.5e5, 400.0, [0.8, 0.05, 0.15]);
    let vol = Volume0D::new(&g, 1.5e-3, 1.0e5, 300.0, AIR);
    (g, pipe, vol, perf(0.1, absorbent))
}

#[test]
fn perforate_to_volume_conserves_mass_energy_species() {
    for ab in [None, Some(Absorbent { resistivity: 2.0e4, thickness: 0.02 })] {
        let (g, mut pipe, mut vol, pf) = hot_vol_setup(ab);
        let tot = |pipe: &Pipe, vol: &Volume0D| {
            (pipe.mass() + vol.mass(), pipe.energy() + vol.energy(), pipe.species_mass()[0] + vol.masses()[0])
        };
        let (m0, e0, a0) = tot(&pipe, &vol);
        let n = pipe.n_cells();
        for _ in 0..400 {
            let dt = 0.9 * pipe.max_stable_dt();
            let vs = vol.state(&g);
            let f = perforate_to_volume(&pf, &mut pipe, 2..n - 2, &vs, vol.mass(), dt);
            let wl = closed_end(&pipe.end_state(End::Left));
            let wr = closed_end(&pipe.end_state(End::Right));
            pipe.step(&g, dt, &wl, &wr);
            vol.apply(dt, &f);
        }
        let (m1, e1, a1) = tot(&pipe, &vol);
        println!("absorbent {ab:?}: dm/m {:e} dE/E {:e} dair/air {:e}", (m1 / m0 - 1.0), (e1 / e0 - 1.0), (a1 / a0 - 1.0));
        assert!((m1 / m0 - 1.0).abs() < 1e-12);
        assert!((e1 / e0 - 1.0).abs() < 1e-12);
        assert!((a1 / a0 - 1.0).abs() < 1e-12);
        // Some gas actually moved: the pipe pressure has dropped towards the volume.
        assert!(vol.state(&g).p > 1.05e5);
    }
}

#[test]
fn perforate_between_pipes_conserves() {
    let g = gas();
    let a = make_pipe(&g, 0.4, 0.05, 0.02, 1.4e5, 450.0, AIR);
    let b = make_pipe(&g, 0.4, 0.09, 0.02, 1.0e5, 300.0, [0.7, 0.1, 0.2]);
    let mut pipes = vec![a, b];
    let pf = perf(0.08, Some(Absorbent { resistivity: 1.0e4, thickness: 0.03 }));
    let tot = |p: &[Pipe]| (p[0].mass() + p[1].mass(), p[0].energy() + p[1].energy(), p[0].species_mass()[1] + p[1].species_mass()[1]);
    let (m0, e0, f0) = tot(&pipes);
    for _ in 0..400 {
        let dt = 0.9 * pipes.iter().map(|p| p.max_stable_dt()).fold(f64::INFINITY, f64::min);
        let (pa, pb) = pipes.split_at_mut(1);
        perforate_between(&pf, &mut pa[0], 0..20, &mut pb[0], 0..20, true, dt);
        for p in pipes.iter_mut() {
            let wl = closed_end(&p.end_state(End::Left));
            let wr = closed_end(&p.end_state(End::Right));
            p.step(&g, dt, &wl, &wr);
        }
    }
    let (m1, e1, f1) = tot(&pipes);
    println!("pipe-pipe: dm/m {:e} dE/E {:e} dfuel/fuel {:e}", m1 / m0 - 1.0, e1 / e0 - 1.0, f1 / f0 - 1.0);
    assert!((m1 / m0 - 1.0).abs() < 1e-12 && (e1 / e0 - 1.0).abs() < 1e-12 && (f1 / f0 - 1.0).abs() < 1e-11);
    // Pressures have moved towards each other.
    assert!(pipes[0].cell(10).p < 1.4e5 && pipes[1].cell(10).p > 1.0e5);
}

#[test]
fn zero_porosity_perforate_equals_plain_pipe() {
    let g = gas();
    let build = || {
        let mut p = make_pipe(&g, 1.0, 0.05, 0.02, P0, T0, AIR);
        launch_pulse(&g, &mut p, 0.3, 0.06, 500.0);
        p
    };
    let (mut plain, mut pf_pipe) = (build(), build());
    let mut vol = Volume0D::new(&g, 2e-3, P0, T0, AIR);
    let pf = perf(1e-12, None);
    for _ in 0..200 {
        let dt = 0.9 * plain.max_stable_dt();
        let vs = vol.state(&g);
        let f = perforate_to_volume(&pf, &mut pf_pipe, 5..40, &vs, vol.mass(), dt);
        vol.apply(dt, &f);
        for p in [&mut plain, &mut pf_pipe] {
            let wl = closed_end(&p.end_state(End::Left));
            let wr = closed_end(&p.end_state(End::Right));
            p.step(&g, dt, &wl, &wr);
        }
    }
    let worst = (0..plain.n_cells()).map(|i| (plain.cell(i).p / pf_pipe.cell(i).p - 1.0).abs()).fold(0.0, f64::max);
    println!("porosity -> 0: worst relative pressure difference {worst:e}");
    assert!(worst < 1e-8);
}

#[test]
fn concentric_resonator_attenuates() {
    // Perforated pipe section (0.3 m, porosity 0.1) open to a closed 3 L cavity, between plain pipes.
    // Quasi-steady holes (no hole inertance): the cavity acts as a compliance behind a resistance,
    // so the element attenuates above its corner frequency (about 1 kHz here) and not below.
    let g = gas();
    let freqs = [300.0, 600.0, 1000.0, 1500.0, 2000.0];
    let dx = 0.02;
    let ref_spec = transmitted_spectrum(
        &g,
        &mut chain_with_pulse(&g, |g| make_pipe(g, 0.3, 0.05, dx, P0, T0, AIR), 7.0, 10.0, dx),
        1.0,
        0.055,
        &freqs,
    );
    let mut pipes = chain_with_pulse(&g, |g| make_pipe(g, 0.3, 0.05, dx, P0, T0, AIR), 7.0, 10.0, dx);
    let mut vol = Volume0D::new(&g, 3e-3, P0, T0, AIR);
    let pf = perf(0.1, None);
    let dt = 0.9 * pipes.iter().map(|p| p.max_stable_dt()).fold(f64::INFINITY, f64::min);
    let steps = (0.055 / dt) as usize;
    let mut pout = Vec::new();
    let mut net = FaceFlux::zero();
    run_chain(
        &g,
        &mut pipes,
        dt,
        steps,
        |ps, dt| {
            let vs = vol.state(&g);
            vol.apply(dt, &net);
            let n = ps[1].n_cells();
            net = perforate_to_volume(&pf, &mut ps[1], 0..n, &vs, vol.mass(), dt);
        },
        |_, ps| pout.push(ps[2].cell(50).p - P0),
    );
    let spec: Vec<f64> = freqs.iter().map(|&f| dft_mag(&pout, dt, f)).collect();
    let tl = tl_db(&ref_spec, &spec);
    for (f, b) in freqs.iter().zip(&tl) {
        println!("resonator f = {f:6.0} Hz  TL perforated {b:5.2} dB");
    }
    assert!(tl[2] > 3.0 && tl[3] > 3.0 && tl[4] > 3.0);
}

fn filter_ends(g: &GasModel, pa: f64, pb: f64, area: f64) -> (EndState, EndState) {
    let mk = |p: f64| {
        let r = g.r(&AIR);
        EndState { rho: p / (r * T0), u_in: 0.0, p, t: T0, y: AIR, r, gamma: g.gamma(&AIR, T0), h: g.h(&AIR, T0), area, dx: 0.02 }
    };
    (mk(pa), mk(pb))
}

#[test]
fn filter_rated_point_and_conservation() {
    let g = gas();
    let f = AirFilter { area: 0.03, rated_flow: 0.1, rated_dp: 2500.0, linear_share: 0.5, enabled: true };
    let rho = 101_325.0 / (287.05 * 293.15);
    let mu = crate::pipe::closure::viscosity(293.15);
    assert!((f.pressure_drop(0.1, rho, mu) / 2500.0 - 1.0).abs() < 1e-12);
    assert!((f.pressure_drop(-0.1, rho, mu) / -2500.0 - 1.0).abs() < 1e-12);
    // K1, K2 reproduce the rating.
    let u = f.superficial_velocity(0.1, rho);
    assert!(((f.k1() * mu * u + f.k2() * rho * u * u) / 2500.0 - 1.0).abs() < 1e-12);
    let (a, b) = filter_ends(&g, 1.05e5, 1.0e5, 0.03);
    let (fa, fb) = air_filter_between(&g, &f, &a, &b);
    assert!(fb.mass > 0.0);
    assert!((fa.mass + fb.mass).abs() < 1e-15 && (fa.energy + fb.energy).abs() < 1e-9);
    for k in 0..3 {
        assert!((fa.species[k] + fb.species[k]).abs() < 1e-15);
    }
    // Disabled = constant-pressure junction (flow limited only by the cell inertia).
    let off = AirFilter { enabled: false, ..f };
    let (_, fb_off) = air_filter_between(&g, &off, &a, &b);
    assert!(fb_off.mass > fb.mass);
}

#[test]
fn filter_steady_pressure_drop_equals_rated() {
    // Imposed mass flow (the rated one) into pipe a, filter, pipe b, open end whose pressure centres the
    // filter at ambient density. In steady flow the pressure difference between the two end cells (the
    // pipe velocity is ~2 m/s, dynamic head ~2 Pa) is the filter drop and must equal rated_dp within 1 %.
    let g = gas();
    let filter = AirFilter { area: 0.03, rated_flow: 0.1, rated_dp: 2500.0, linear_share: 0.5, enabled: true };
    let d = 0.25;
    let mut a = make_pipe(&g, 0.6, d, 0.03, P0, T0, AIR);
    let mut b = make_pipe(&g, 0.6, d, 0.03, P0 - 1250.0, T0, AIR);
    let outlet = OpenEnd { p_amb: P0 - 1250.0, t_amb: T0, y_amb: AIR, end_correction: false };
    let area = a.end_state(End::Left).area;
    let h_in = g.h(&AIR, T0);
    let (mut mdot, mut dp) = (0.0, 0.0);
    for _ in 0..6000 {
        let dt = 0.9 * a.max_stable_dt().min(b.max_stable_dt());
        let ea = a.end_state(End::Right);
        let eb = b.end_state(End::Left);
        let (fa, fb) = air_filter_between(&g, &filter, &ea, &eb);
        let el = a.end_state(End::Left);
        let u_in = 0.1 / (el.rho * area);
        let fl = FaceFlux::advective(0.1, &AIR, h_in, u_in, el.p, area);
        let fr = outlet.flux(&g, &b.end_state(End::Right));
        a.step(&g, dt, &fl, &fa);
        b.step(&g, dt, &fb, &fr);
        mdot = fb.mass;
        dp = ea.p - eb.p;
    }
    println!("filter steady flow {mdot:.5} kg/s, end-cell dp {dp:.1} Pa (rated 2500 at 0.1)");
    assert!((mdot / 0.1 - 1.0).abs() < 0.01, "{mdot}");
    assert!((dp / 2500.0 - 1.0).abs() < 0.01, "{dp}");
}
