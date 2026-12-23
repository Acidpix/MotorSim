//! Criterion benchmarks of the 1D gas-dynamics code: pipe step, valve face solve and the ducted
//! single-cylinder engine (real-time factor at 3000 rpm).
use criterion::{criterion_group, criterion_main, Criterion};
use sim_core::engine::{EngineConfig, SingleCylinderEngine};
use sim_core::flow::face::{EndState, FaceFlux, VolumeState};
use sim_core::network::valve_flux;
use sim_core::pipe::{ExternalConvection, FrictionModel, Pipe, PipeSpec, PipeWallSpec, WallHeatModel};
use sim_core::thermal::materials::Material;
use sim_core::thermo::mixture::{FuelSpec, GasModel};
use sim_core::units::AngularVelocity;

const PRESET: &str = include_str!("../../../presets/single_cylinder_4t_si_ducts.toml");

fn pipe_spec(heat: WallHeatModel, friction: FrictionModel) -> PipeSpec {
    PipeSpec {
        name: "bench".into(),
        length: 1.2,
        d_left: 0.04,
        d_right: 0.04,
        dx_target: 0.012,
        friction,
        heat,
        wall: PipeWallSpec {
            material: Material::AluminiumAlloy,
            thickness: 0.003,
            insulation: None,
            emissivity: 0.5,
            segment_length: 0.05,
            external: ExternalConvection::Natural,
            ambient_temperature: 300.0,
            initial_temperature: 300.0,
        },
        external_wall: false,
    }
}

fn pipe_step(c: &mut Criterion) {
    let gas = GasModel::new(FuelSpec::isooctane());
    let y = [0.9, 0.05, 0.05];
    let mut g = c.benchmark_group("pipe");
    for (name, heat, fr) in [
        ("blasius_adiabatic", WallHeatModel::Adiabatic, FrictionModel::Blasius),
        ("blasius_caton", WallHeatModel::CatonHeywood, FrictionModel::Blasius),
        ("blasius_colburn", WallHeatModel::Colburn, FrictionModel::Blasius),
    ] {
        let mut p = Pipe::new(&pipe_spec(heat, fr), &gas, 1.0e5, 400.0, y);
        let n = p.n_cells() as u64;
        let zero = FaceFlux::zero();
        let l = FaceFlux::wall(1.2e5, 1.2e-3);
        // Excite the pipe, then measure stepping with moving gas.
        for _ in 0..300 {
            p.step(&gas, 2.0e-6, &l, &zero);
        }
        g.throughput(criterion::Throughput::Elements(n));
        g.bench_function(name, |b| b.iter(|| p.step(&gas, 1.0e-5, &zero, &zero)));
    }
    g.finish();
}

fn valve(c: &mut Criterion) {
    let gas = GasModel::new(FuelSpec::isooctane());
    let y = [0.9, 0.05, 0.05];
    let r = gas.r(&y);
    let vol = |p: f64, t: f64| VolumeState { p, t, y, r, gamma: gas.gamma(&y, t), h: gas.h(&y, t) };
    let end = |p: f64, t: f64, u: f64| EndState {
        rho: p / (r * t),
        u_in: u,
        p,
        t,
        y,
        r,
        gamma: gas.gamma(&y, t),
        h: gas.h(&y, t),
        area: 8.0e-4,
        dx: 0.012,
    };
    let mut g = c.benchmark_group("valve_flux");
    let cases = [
        ("intake_subsonic", vol(0.95e5, 300.0), end(0.9e5, 300.0, 5.0)),
        ("exhaust_choked", vol(4.0e5, 1500.0), end(1.2e5, 800.0, 20.0)),
        ("backflow", vol(1.0e5, 600.0), end(1.3e5, 500.0, -15.0)),
    ];
    for (name, v, e) in cases {
        g.bench_function(name, |b| b.iter(|| valve_flux(&gas, std::hint::black_box(1.5e-4), &v, &e)));
    }
    g.finish();
}

fn engine(c: &mut Criterion) {
    let cfg = EngineConfig::from_toml(PRESET).unwrap();
    let mut e = SingleCylinderEngine::new(cfg, AngularVelocity::from_rpm(3000.0).si()).unwrap();
    e.run_cycles(3).unwrap();
    let cycle_time = 4.0 * std::f64::consts::PI / e.omega();
    let steps = (cycle_time / e.dt()) as u64;
    eprintln!("ducted engine: dt = {:e} s, {steps} steps per cycle, cycle = {cycle_time:.4} s", e.dt());
    let mut g = c.benchmark_group("ducted_engine");
    g.sample_size(10);
    g.throughput(criterion::Throughput::Elements(steps));
    g.bench_function("one_cycle_3000rpm", |b| b.iter(|| e.run_cycles(1).unwrap()));
    g.finish();
}

fn thermo(c: &mut Criterion) {
    let gas = GasModel::new(FuelSpec::isooctane());
    let y = [0.9, 0.05, 0.05];
    let mut g = c.benchmark_group("thermo");
    g.bench_function("cp", |b| b.iter(|| gas.cp(&y, std::hint::black_box(450.0))));
    g.bench_function("h", |b| b.iter(|| gas.h(&y, std::hint::black_box(450.0))));
    g.bench_function("r", |b| b.iter(|| gas.r(std::hint::black_box(&y))));
    g.finish();
}

criterion_group!(benches, pipe_step, valve, engine, thermo);
criterion_main!(benches);
