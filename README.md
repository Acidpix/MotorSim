# PistonForge

2D internal-combustion engine simulator in Rust (4-stroke SI, 2-stroke, diesel; naturally aspirated or
turbocharged) whose sound is synthesized from the simulated physics: no samples, no loops, no pitch-shifting.

- `crates/sim-core` — physics (no UI, no audio, no 2D)
- `crates/sim-audio` — real-time runtime, acoustic radiation, mixing, WAV export
- `crates/app` — egui desktop application

## What it does

- **Engines**: four-stroke spark ignition, two-stroke and diesel; naturally aspirated or turbocharged; from one to
  32 cylinders. Sixteen engines are supplied in the library, and you can change any of them, or start from a blank sheet.
- **Ducts**: intake and exhaust drawn as a network of tubes, volumes, throttles, carburettors, injectors and
  turbochargers, with undo and redo. An assistant builds a whole duct plan in four steps.
- **Control unit and dyno**: fuel and spark maps, a lambda loop that learns, automatic calibration, and a power
  curve over the speeds.
- **Sound**: synthesized from the simulated flows and pressures, with a mixer and a spectrum.
- **3D view**: real-time path tracing, sections, camera moves and renders. The particles show the simulated flow
  as a picture; they are not a fluid simulation and do not feed back into the results.

## Download

[Latest release](https://github.com/Acidpix/MotorSim/releases/latest): Windows, Linux and macOS. Extract the
archive and run `PistonForge`.

## Try it

```sh
# Milestone 1: single-cylinder performance sweep (CSV in out/)
cargo run --release -p sim-core --example single_cylinder
# Milestone 2: same engine with 1D intake/exhaust ducts
cargo run --release -p sim-core --example single_cylinder -- presets/single_cylinder_4t_si_ducts.toml
# Milestone 2: render the sound of a 2000 -> 7000 rpm ramp to out/*.wav
cargo run --release -p sim-audio --example engine_wav -- 2000 7000 6
# Comparison with production engines measured by the US EPA: Mazda 2.0, GM 4.3 V6, Honda 1.5 turbo, BMW 3.0 diesel
# (validation/README.md); one engine: -- engine=epa_v6_4.3l_di
cargo run --release -p sim-core --example validation
```

## macOS

On a Mac (macOS 11 or later) with [Rust](https://rustup.rs) and the Xcode command line tools
(`xcode-select --install`), `cargo run --release -p app` starts the application and
`tools/package_macos.sh` builds `target/macos/PistonForge.app` and a zip of it, for Apple silicon and Intel
(2013 processors and later).

Without a Mac: on GitHub, Actions › macOS › Run workflow. The zip is in the artifacts of the run. Pushing
a `v*` tag publishes a release with the Windows, Linux and macOS archives. The application is not notarized by Apple: at the first start, macOS refuses to
open it; allow it in System Settings › Privacy & Security › Open Anyway.

## Real-time ray tracing

### Windows (NVIDIA RTX)

The 3D view path-traces on the RT cores of any card with Vulkan ray queries. Real-time path tracing also
uses NVIDIA DLSS Ray Reconstruction, which is proprietary. As in Blender's Cycles, it is neither in this
repository nor in the program: the installed graphics driver provides it when the program starts. It takes
Windows, a GeForce RTX card and NVIDIA driver 620 or newer; there is nothing to download, set up or enable
at build time. With an older driver, a copy of `nvngx_dlssd.dll` that you obtained from NVIDIA under its own
licence can be put next to the executable; do not redistribute it with this program.

Settings › 3D view › Diagnostics says whether it is available, and otherwise why. `PISTONFORGE_NO_DLSS=1` leaves
it out.

### Mac (Apple silicon)

Real-time path tracing uses MetalFX, which is part of macOS: it takes macOS 26 or newer and a chip on which MetalFX
denoises. There is nothing to install. `PISTONFORGE_NO_METALFX=1` leaves it out. The first time a view of a new size is
drawn, the fast view stands in for a moment while macOS prepares MetalFX.

## Languages

The interface is in French, English, German, Spanish, Italian, Portuguese, Romanian, Dutch or Polish
(Settings › General, « Paramètres › Général »). Every language, French and English included, is a file of
`locales/`. A text missing from one of them does not compile.

Architecture, equations and sources: [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) (French).

License: GPL-3.0-only.
