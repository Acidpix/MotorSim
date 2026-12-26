//! # sim-core
//!
//! Engine physics with no dependency on UI, audio or 2D rendering. All internal values are SI.
//! See `docs/ARCHITECTURE.md` (French) for the equations, sources and the list of flagged
//! simplifications (**[S]**) and semi-empirical models (**[SE]**).

#![warn(missing_docs)]

// The translation macros name this crate from inside it too.
extern crate self as sim_core;

pub use i18n::{t, tf, tl};

pub mod combustion;
pub mod crank;
pub mod cylinder;
pub mod ecu;
pub mod engine;
pub mod flow;
pub mod friction;
pub mod fuel;
pub mod head;
pub mod heat;
pub mod kinematics;
pub mod lang;
pub mod load;
pub mod network;
pub mod parallel;
pub mod params;
pub mod pipe;
pub mod preset;
pub mod prof;
pub mod thermal;
pub mod thermo;
pub mod threads;
pub mod twostroke;
pub mod units;
