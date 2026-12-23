//! Engine assembly: configuration from presets and the simulation loop.

pub mod config;
pub mod duct_runtime;
pub mod ducts;
pub mod sim;
pub mod snapshot;
pub mod starter;

pub use config::{Arrangement, CombustionKind, CoolingConfig, CylinderPlacement, EngineConfig, ThermalStart};
pub use sim::{CycleResult, CylinderCycle, Engine, Phase, StepProfile, TracePoint, N_PHASES};
