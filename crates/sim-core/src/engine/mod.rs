//! Engine assembly: configuration from presets and the simulation loop.

pub mod config;
pub mod duct_runtime;
pub mod ducts;
pub mod single_cylinder;
pub mod snapshot;
pub mod starter;

pub use config::{CombustionKind, EngineConfig, ThermalStart};
pub use single_cylinder::{CycleResult, SingleCylinderEngine, TracePoint};
