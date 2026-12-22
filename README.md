# MotorSim

2D internal-combustion engine simulator in Rust (4-stroke SI, 2-stroke, diesel; naturally aspirated or
turbocharged) whose sound is synthesized from the simulated physics: no samples, no loops, no pitch-shifting.

- `crates/sim-core` — physics (no UI, no audio, no 2D)
- `crates/sim-audio` — real-time runtime, acoustic radiation, mixing, WAV export
- `crates/app` — egui desktop application

Architecture, equations and sources: [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) (French).

License: GPL-3.0-only.
