//! Acoustic rendering of the simulated engine, and the runtime that plays it.
//!
//! The chain is: mass flow leaving each open pipe end (kg/s, from `sim-core`, at the internal rate
//! N x 48 kHz) -> monopole radiation at the microphone ([`MonopoleRadiator`]) -> decimation to 48 kHz
//! ([`Decimator`]) -> mixing in the audio callback ([`runtime`]) or WAV export ([`wav`]); see [`physical`].
//! Every sample is computed from simulated physical quantities; no recorded or synthesized audio is used.
//!
//! Units: SI throughout. Pressures are in Pa, mass flows in kg/s, distances in m.

#![warn(missing_docs)]

use sim_core::tf;

pub mod decimate;
mod discharge_voice;
mod dsp;
pub mod engine_model;
pub mod loudness;
pub mod model;
pub mod physical;
pub mod radiation;
pub mod resample;
mod shell_voice;
pub mod runtime;
mod turbo_voice;
pub mod wav;

pub use decimate::{Decimator, StageInfo};
pub use radiation::MonopoleRadiator;

/// Output sample rate of the rendered tracks and of every exported file, Hz.
pub const OUTPUT_RATE_HZ: f64 = 48_000.0;

/// Errors of the acoustic rendering chain.
#[derive(Debug, thiserror::Error)]
pub enum AudioError {
    /// The internal rate is not 1, 2 or 4 times 48 kHz.
    #[error("{}", tf!("internal rate {r} Hz is not 1, 2 or 4 times 48 kHz", r = .0))]
    UnsupportedRate(f64),
    /// The renderer was created without any source.
    #[error("{}", tf!("no acoustic source given"))]
    NoSources,
    /// A track name does not exist in the mixer.
    #[error("{}", tf!("unknown track `{t}`", t = .0))]
    UnknownTrack(String),
    /// The ambient temperature is not a positive finite value.
    #[error("{}", tf!("invalid ambient temperature {t} K", t = .0))]
    InvalidTemperature(f64),
    /// Error reported by the WAV encoder or decoder.
    #[error(transparent)]
    Wav(#[from] hound::Error),
}
