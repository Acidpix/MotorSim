//! Boundary conditions and 0D volumes of the gas network (architecture §3.2, §4.5, §7.3).
//!
//! Every boundary model reads the [`EndState`](crate::flow::face::EndState) of the pipe cell next to the
//! face (and the [`VolumeState`](crate::flow::face::VolumeState) of a 0D volume if any) and returns the
//! [`FaceFlux`](crate::flow::face::FaceFlux) to apply to the pipe. The volume receives the opposite flux.
//!
//! Method summary (Winterbone & Pearson 2000, ch. 2–3; Benson 1982):
//! - the pipe contributes its outgoing Riemann invariant `R = w + 2a/(γ−1)` (w: velocity towards the face),
//!   which is carried unchanged from the cell centre to the face;
//! - the face pressure is the unknown of a bracketed 1D solve, where the orifice flow (Heywood App. C)
//!   and the characteristic relation must agree on the mass crossing the face;
//! - the entropy of the face gas is that of the upstream side **[S]**.

mod common;
mod solve;

pub mod batch;
pub mod boundary;
pub mod filter;
pub mod perforate;
pub mod junction;
pub mod throttle;
pub mod turbo;
pub mod valve;
pub mod volume;

#[cfg(test)]
mod tests;
#[cfg(test)]
mod silencer_tests;

pub use boundary::{closed_end, OpenEnd};
pub use filter::{air_filter_between, air_filter_between_from, AirFilter};
pub use junction::junction_fluxes;
pub use perforate::{perforate_between, perforate_cell_to_volume, perforate_to_volume, series_flow, volume_as_cell, Absorbent, Perforate};
pub use throttle::{orifice_between, orifice_between_hinted, Throttle};
pub use turbo::{compressor_between, turbine_between, Characteristic, Compressor, Turbine, Turbocharger};
pub use valve::{limit_exchange, limit_outflow, valve_flux, valve_flux_hinted, FaceHint};
pub use volume::{volume_pipe_flux, Volume0D};
