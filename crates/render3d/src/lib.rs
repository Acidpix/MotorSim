//! 3D views of the simulated engine (architecture §34): a procedural scene built from the
//! simulation's geometry and posed from its snapshots, a real-time raster view, a GPU path tracer
//! lit by HDR environments, cinematic camera shots and offline rendering.
//!
//! Colours are linear sRGB in absolute photometric units (the Y of a colour is a luminance in
//! cd/m²): hot walls emit the black-body radiance of their simulated temperature, environments
//! are given in cd/m², and the camera exposure (EV100) maps luminance to the display.

pub mod casing;
pub mod chain;
pub mod timing;
pub mod timing_parts;
pub mod beads;
pub mod blackbody;
pub mod bvh;
pub mod camera;
pub mod carburettor;
pub mod cinema;
#[cfg(all(windows, target_arch = "x86_64"))]
mod dlss;
#[cfg(all(target_os = "macos", target_arch = "aarch64"))]
mod metalfx;
#[cfg(all(windows, target_arch = "x86_64"))]
mod ngx;
pub mod engine_parts;
pub mod env;
pub mod finger;
pub mod gas;
pub mod gpu;
pub mod lights;
pub mod lod;
pub mod mesh;
pub mod particles;
pub mod parts;
pub mod pathtrace;
pub mod raster;
pub mod realtime;
pub mod reconstruct;
pub mod reed;
pub mod two_stroke;
pub mod route;
pub mod scene;
pub mod surfaces;
pub mod xray;
pub mod sdf;
pub mod spark;

#[cfg(test)]
mod gpu_tests;
#[cfg(test)]
mod flow_tests;

pub use glam;

pub use camera::{Camera, Orbit};
pub use env::{EnvMap, EnvPreset};
pub use gpu::Gpu;
pub use lights::{Light, Lights, Stage};
pub use pathtrace::{MeshData, PathTracer, TraceSettings};
pub use raster::{Background, Fit, RasterRenderer, RenderSettings};
pub use scene::{EngineScene, Frame, Palette, Look, SceneOptions, Section, SectionCut, Visible};
pub use gas::GasOptions;
pub use particles::{ParticleColours, ParticleOptions};
pub use realtime::{Realtime, RealtimeSettings};
pub use reconstruct::ReconstructionQuality;
