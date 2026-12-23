# MotorSim

2D internal-combustion engine simulator in Rust (4-stroke SI, 2-stroke, diesel; naturally aspirated or
turbocharged) whose sound is synthesized from the simulated physics: no samples, no loops, no pitch-shifting.

- `crates/sim-core` — physics (no UI, no audio, no 2D)
- `crates/sim-audio` — real-time runtime, acoustic radiation, mixing, WAV export
- `crates/app` — egui desktop application

## Try it

```sh
# Milestone 1: single-cylinder performance sweep (CSV in out/)
cargo run --release -p sim-core --example single_cylinder
# Milestone 2: same engine with 1D intake/exhaust ducts
cargo run --release -p sim-core --example single_cylinder -- presets/single_cylinder_4t_si_ducts.toml
# Milestone 2: render the sound of a 2000 -> 7000 rpm ramp to out/*.wav
cargo run --release -p sim-audio --example engine_wav -- 2000 7000 6
```

Architecture, equations and sources: [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) (French).

License: GPL-3.0-only.
