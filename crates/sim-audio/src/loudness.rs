//! Perceived level of a signal: K-weighted loudness of ITU-R BS.1770-4, in LUFS.
//!
//! The two filters are those tabulated by the recommendation for 48 kHz (annex 1, tables 1 and 2): a high shelf
//! for the effect of the head, then the RLB high-pass. No gating: the caller chooses what it measures.
//!
//! The fixed gain of an engine comes from [`full_load_levels`]: its level at full load, half and 90 % of its top
//! speed, the louder of the two, brought to [`TARGET_LUFS`]. It is computed once, never from the signal heard.

use crate::engine_model::EngineModel;
use crate::model::{AcousticFrame, FrameRenderer, ModelCommand, SimModel, SourceLayout};
use crate::physical::{AcousticOptions, PhysicalRenderer};
use crate::runtime::Tone;
use sim_core::engine::{EngineConfig, dyno};

/// Level an engine is brought to at its loudest full-load point unless another is chosen, LUFS.
pub const TARGET_LUFS: f64 = -14.0;
/// Share of what is missing under the target that the compressor gives back unless another is chosen (a ratio
/// of 3).
pub const COMPRESSION: f64 = 2.0 / 3.0;

/// Fixed gain (full scale per Pa) of an engine whose full-load level is `level` LUFS re 1 Pa.
pub fn gain_for(level: f64) -> f32 {
    10f64.powf((TARGET_LUFS - level) / 20.0) as f32
}

/// Level of the engine `cfg` at full load for each microphone of `microphones`, LUFS re 1 Pa, through the filters
/// of the output. Warm engine held at half, then at 90 % of its top speed; the louder of the two points.
///
/// Takes a few seconds of computation: not for the audio or interface thread.
///
/// # Errors
/// The message of the engine or of the renderer when the simulation cannot run, or gives no sound.
pub fn full_load_levels(cfg: &EngineConfig, microphones: impl Fn(&SourceLayout) -> Vec<AcousticOptions>) -> Result<Vec<f64>, String> {
    let top = dyno::top_speed(cfg);
    let mut model = EngineModel::new(dyno::full_load(cfg))?;
    let rate = 1.0 / model.dt();
    let layout = model.layout();
    let mut ears = microphones(&layout)
        .into_iter()
        .map(|o| PhysicalRenderer::new(&layout, rate, o).map(|r| {
            let out = vec![0.0f32; r.track_names().len()];
            (r, out, Tone::new(48_000.0))
        }))
        .collect::<Result<Vec<_>, _>>()
        .map_err(|e| e.to_string())?;
    let mut levels = vec![f64::NEG_INFINITY; ears.len()];
    let mut frame = AcousticFrame::default();
    model.command(&ModelCommand::Throttle(1.0));
    // (part of the top speed, time to settle, time measured), s.
    for (part, settle, measure) in [(0.5, 0.8, 0.5), (0.9, 0.5, 0.5)] {
        model.command(&ModelCommand::HoldSpeed(Some(part * top)));
        let mut meters = vec![LoudnessMeter::default(); ears.len()];
        for n in 0..((settle + measure) * rate) as usize {
            model.step(&mut frame);
            let measured = n as f64 > settle * rate;
            for ((renderer, out, tone), meter) in ears.iter_mut().zip(&mut meters) {
                let mut ready = renderer.push(&frame, out);
                while ready {
                    meter.push(tone.process(out.iter().sum()), measured);
                    ready = renderer.pull(out);
                }
            }
        }
        for (level, meter) in levels.iter_mut().zip(&meters) {
            *level = level.max(meter.lufs());
        }
    }
    if let Some(error) = model.telemetry().error {
        return Err(error);
    }
    if levels.iter().any(|l| !l.is_finite()) {
        return Err(sim_core::t!("no acoustic source given").into());
    }
    Ok(levels)
}

/// Constant of the recommendation: a 997 Hz sine of full scale reads −3.01 LUFS.
const OFFSET_DB: f64 = -0.691;

/// Second-order section, transposed direct form II.
#[derive(Debug, Clone)]
struct Biquad {
    b: [f64; 3],
    a: [f64; 2],
    z: [f64; 2],
}

impl Biquad {
    fn process(&mut self, x: f64) -> f64 {
        let y = self.b[0] * x + self.z[0];
        self.z[0] = self.b[1] * x - self.a[0] * y + self.z[1];
        self.z[1] = self.b[2] * x - self.a[1] * y;
        y
    }
}

/// The two filters of the recommendation, one sample at a time.
#[derive(Debug, Clone)]
pub(crate) struct KWeighting {
    shelf: Biquad,
    high_pass: Biquad,
}

impl Default for KWeighting {
    fn default() -> Self {
        Self {
            shelf: Biquad {
                b: [1.535_124_859_586_97, -2.691_696_189_406_38, 1.198_392_810_852_85],
                a: [-1.690_659_293_182_41, 0.732_480_774_215_85],
                z: [0.0; 2],
            },
            high_pass: Biquad { b: [1.0, -2.0, 1.0], a: [-1.990_047_454_833_98, 0.990_072_250_366_21], z: [0.0; 2] },
        }
    }
}

impl KWeighting {
    pub(crate) fn process(&mut self, x: f32) -> f64 {
        self.high_pass.process(self.shelf.process(f64::from(x)))
    }

    /// Level of a mean weighted power, LUFS.
    pub(crate) fn lufs(mean_square: f64) -> f64 {
        OFFSET_DB + 10.0 * mean_square.log10()
    }
}

/// Mean K-weighted power of a 48 kHz mono signal pushed sample by sample.
#[derive(Debug, Clone, Default)]
pub struct LoudnessMeter {
    weighting: KWeighting,
    sum: f64,
    count: u64,
}

impl LoudnessMeter {
    /// Adds one sample; it counts in the level only if `measured` (the filters always run, so that they are
    /// settled when the measurement starts).
    pub fn push(&mut self, x: f32, measured: bool) {
        let y = self.weighting.process(x);
        if measured {
            self.sum += y * y;
            self.count += 1;
        }
    }

    /// Level of what was measured, LUFS (relative to an amplitude of 1); −∞ for silence.
    pub fn lufs(&self) -> f64 {
        KWeighting::lufs(self.sum / self.count.max(1) as f64)
    }
}

/// Level of a whole 48 kHz mono signal, LUFS.
pub fn lufs(x: &[f32]) -> f64 {
    let mut m = LoudnessMeter::default();
    x.iter().for_each(|&v| m.push(v, true));
    m.lufs()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sine(f: f64) -> Vec<f32> {
        (0..96_000).map(|n| (std::f64::consts::TAU * f * f64::from(n) / 48_000.0).sin() as f32).collect()
    }

    /// Reference of the recommendation: 997 Hz at full scale reads −3.01 LUFS.
    #[test]
    fn reference_tone() {
        assert!((lufs(&sine(997.0)) + 3.01).abs() < 0.05, "{}", lufs(&sine(997.0)));
        assert!(lufs(&sine(30.0)) < lufs(&sine(997.0)) - 5.0, "lows count less");
    }
}
