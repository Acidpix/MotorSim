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

## macOS

On a Mac (macOS 11 or later) with [Rust](https://rustup.rs) and the Xcode command line tools
(`xcode-select --install`), `cargo run --release -p app` starts the application and
`tools/package_macos.sh` builds `target/macos/MotorSim.app` and a zip of it, for Apple silicon and Intel
(2013 processors and later).

Without a Mac: on GitHub, Actions › macOS › Run workflow. The zip is in the artifacts of the run; pushing
a `v*` tag builds it too. The application is not notarized by Apple: at the first start, macOS refuses to
open it; allow it in System Settings › Privacy & Security › Open Anyway.

## Real-time ray tracing (optional, NVIDIA RTX)

The 3D view path-traces on the RT cores of any card with Vulkan ray queries. Real-time path tracing
also needs NVIDIA DLSS Ray Reconstruction, which is proprietary and therefore not part of this
repository nor of the default build. To build it for yourself:

1. Accept the [NVIDIA RTX SDKs License](https://github.com/NVIDIA/DLSS/blob/v310.9.1/LICENSE.txt) and
   clone the [DLSS SDK v310.9.1](https://github.com/NVIDIA/DLSS/tree/v310.9.1); set `DLSS_SDK` to its folder.
2. Install the [Vulkan SDK](https://vulkan.lunarg.com/sdk/home) (or clone
   [Vulkan-Headers](https://github.com/KhronosGroup/Vulkan-Headers)); set `VULKAN_SDK`.
3. Install LLVM/clang, or set `LIBCLANG_PATH` to a folder with `libclang`.
4. `cargo run --release -p app --features dlss`

The build copies `nvngx_dlssd.dll`, `nvngx_dlss.dll` and their licence next to the executable. Such a binary combines GPL-3.0
code with a proprietary library: do not distribute it without an additional permission of the
copyright holders (GPL-3.0 section 7) and without meeting NVIDIA's own terms.

The interface is in French or English (Settings › General, « Paramètres › Général »).

Architecture, equations and sources: [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) (French).

License: GPL-3.0-only.
