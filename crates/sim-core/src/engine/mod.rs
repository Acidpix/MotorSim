//! Engine assembly: configuration from presets and the simulation loop.

pub mod config;
pub mod conversion;
pub mod convergence;
pub mod create;
pub mod duct_runtime;
pub mod ducts;
pub mod dyno;
pub mod firing;
pub mod plan;
pub mod sim;
pub mod snapshot;
pub mod starter;

pub use config::{Arrangement, CombustionKind, CoolingConfig, CylinderPlacement, EngineConfig, ThermalStart};
pub use sim::{CycleResult, CylinderCycle, Engine, Numerics, Phase, StepProfile, TracePoint, N_PHASES};
