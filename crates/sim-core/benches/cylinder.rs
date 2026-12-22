//! Criterion benchmarks of the single-cylinder engine step (architecture §14).
use criterion::{criterion_group, criterion_main, Criterion};
use sim_core::engine::{EngineConfig, SingleCylinderEngine};
use sim_core::units::AngularVelocity;

const PRESET: &str = include_str!("../../../presets/single_cylinder_4t_si.toml");

fn engine_step(c: &mut Criterion) {
    let cfg = EngineConfig::from_toml(PRESET).unwrap();
    let mut e = SingleCylinderEngine::new(cfg, AngularVelocity::from_rpm(3000.0).si()).unwrap();
    e.run_cycles(3).unwrap();
    // One full cycle covers gas exchange, compression, two-zone combustion and expansion.
    let steps_per_cycle = (4.0 * std::f64::consts::PI / e.omega() / e.dt()) as u64;
    let mut g = c.benchmark_group("single_cylinder");
    g.sample_size(10);
    g.throughput(criterion::Throughput::Elements(steps_per_cycle));
    g.bench_function("one_cycle_3000rpm", |b| b.iter(|| e.run_cycles(1).unwrap()));
    g.finish();
}

criterion_group!(benches, engine_step);
criterion_main!(benches);
