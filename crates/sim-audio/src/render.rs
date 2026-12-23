//! High-level offline renderer: monopole sources on named tracks, observed at one microphone.
//!
//! Usage: create the renderer with the source positions and the microphone position, push one mass-flow
//! value per source at each internal step (the mass flow leaving each open pipe end, kg/s, positive out of
//! the duct), then call [`OfflineRenderer::finish`] and export with [`RenderedTracks::write_wav`].
//!
//! Timing: the pressure of internal sample `q` is computed once sample `q + LATENCY_SAMPLES` has been
//! pushed. [`OfflineRenderer::finish`] pushes zero mass flow for the retarded-delay tail of the longest path
//! and flushes the decimators; the flow is therefore assumed to be zero after the last pushed step [S].
//! Output sample `k` (48 kHz) is the pressure at time `k / 48 kHz`, with no net group delay: the decimator
//! is centred, and only the streaming latency is absorbed by the flush.

use crate::decimate::Decimator;
use crate::mixer::Mixer;
use crate::radiation::{LATENCY_SAMPLES, MonopoleRadiator};
use crate::wav::{WavReport, write_tracks};
use crate::{AudioError, OUTPUT_RATE_HZ};
use std::path::Path;

/// One acoustic source: the track it belongs to and its 3D position in m.
#[derive(Debug, Clone, PartialEq)]
pub struct SourceSpec {
    /// Name of the track the source is mixed into.
    pub track: String,
    /// Position of the open pipe end in m, in the same frame as the microphone.
    pub position: [f64; 3],
}

/// Renders the sources to Pa at 48 kHz, one signal per track, plus the mix.
#[derive(Debug, Clone, PartialEq)]
pub struct RenderedTracks {
    /// Track names and their pressure signals in Pa at 48 kHz, in mixer order.
    pub tracks: Vec<(String, Vec<f32>)>,
    /// Mix of the tracks in Pa at 48 kHz, after track gains, mute/solo, master gain and limiter.
    pub mix: Vec<f32>,
}

impl RenderedTracks {
    /// Writes `<dir>/<basename>_<track>.wav` for each track and `<dir>/<basename>_mix.wav`, 32-bit float
    /// mono at 48 kHz, creating `dir` if needed. See [`crate::wav`] for the scaling.
    ///
    /// # Errors
    /// Returns an error if a file cannot be written.
    pub fn write_wav(&self, dir: &Path, basename: &str) -> Result<WavReport, AudioError> {
        write_tracks(dir, basename, &self.tracks, &self.mix)
    }
}

/// Offline renderer: radiation, decimation and mixing of all sources.
#[derive(Debug)]
pub struct OfflineRenderer {
    factor: u32,
    radiators: Vec<MonopoleRadiator>,
    /// Track index of each radiator.
    track_of: Vec<usize>,
    names: Vec<String>,
    decimators: Vec<Decimator>,
    outputs: Vec<Vec<f32>>,
    /// Pressure accumulator per track, reused at every step (no allocation in the hot path).
    acc: Vec<f64>,
    mixer: Mixer,
    /// Largest retarded delay over all sources, internal samples.
    tau_max: f64,
    steps: u64,
}

impl OfflineRenderer {
    /// Creates a renderer.
    ///
    /// Tracks are created in order of first appearance in `sources`. `internal_rate_hz` must be 1, 2 or 4
    /// times 48 kHz, `mic` in m, `ambient_t` in K.
    ///
    /// # Errors
    /// Returns [`AudioError::NoSources`] for an empty source list, [`AudioError::UnsupportedRate`] for a rate
    /// other than N x 48 kHz with N in {1, 2, 4}, and [`AudioError::InvalidTemperature`] for a bad
    /// temperature.
    pub fn new(
        internal_rate_hz: f64,
        sources: Vec<SourceSpec>,
        mic: [f64; 3],
        ambient_t: f64,
    ) -> Result<Self, AudioError> {
        if sources.is_empty() {
            return Err(AudioError::NoSources);
        }
        let factor_f = internal_rate_hz / OUTPUT_RATE_HZ;
        let factor = factor_f.round();
        if !(factor == 1.0 || factor == 2.0 || factor == 4.0) || (factor_f - factor).abs() > 1e-9 {
            return Err(AudioError::UnsupportedRate(internal_rate_hz));
        }
        let factor = factor as u32;

        let mut names: Vec<String> = Vec::new();
        let mut track_of = Vec::with_capacity(sources.len());
        let mut radiators = Vec::with_capacity(sources.len());
        for s in &sources {
            let t = match names.iter().position(|n| *n == s.track) {
                Some(i) => i,
                None => {
                    names.push(s.track.clone());
                    names.len() - 1
                }
            };
            track_of.push(t);
            radiators.push(MonopoleRadiator::new(
                internal_rate_hz,
                s.position,
                mic,
                ambient_t,
            )?);
        }
        let tau_max = radiators
            .iter()
            .map(MonopoleRadiator::delay_samples)
            .fold(0.0f64, f64::max);
        let decimators = names
            .iter()
            .map(|_| Decimator::new(factor))
            .collect::<Result<Vec<_>, _>>()?;
        let mixer = Mixer::new(&names);
        Ok(Self {
            factor,
            radiators,
            track_of,
            outputs: vec![Vec::new(); names.len()],
            acc: vec![0.0; names.len()],
            names,
            decimators,
            mixer,
            tau_max,
            steps: 0,
        })
    }

    /// Mutable access to the mixer, to set track gains, mute, solo, master gain or the limiter before
    /// [`OfflineRenderer::finish`].
    pub fn mixer_mut(&mut self) -> &mut Mixer {
        &mut self.mixer
    }

    /// Pushes the mass flow leaving each source at one internal step (kg/s, positive out of the duct),
    /// in the order of the `sources` given to [`OfflineRenderer::new`].
    ///
    /// # Panics
    /// Panics if `mdot_out.len()` differs from the number of sources.
    pub fn push(&mut self, mdot_out: &[f64]) {
        assert_eq!(
            mdot_out.len(),
            self.radiators.len(),
            "one mass flow per source"
        );
        for (r, &m) in self.radiators.iter_mut().zip(mdot_out) {
            r.push(m);
        }
        self.steps += 1;
        if self.steps > LATENCY_SAMPLES {
            self.emit_pressure();
        }
    }

    /// Adds the pressure of the sample just completed to each track and feeds the decimators.
    fn emit_pressure(&mut self) {
        self.acc.iter_mut().for_each(|a| *a = 0.0);
        for (r, &t) in self.radiators.iter().zip(&self.track_of) {
            self.acc[t] += r.pressure();
        }
        for t in 0..self.names.len() {
            if let Some(y) = self.decimators[t].push(self.acc[t]) {
                self.outputs[t].push(y as f32);
            }
        }
    }

    /// Completes the render: pushes zero mass flow for the retarded-delay tail, flushes the decimators,
    /// and mixes the tracks.
    ///
    /// The output length is `ceil(q_end / N)` samples at 48 kHz, where `q_end` is the number of internal
    /// steps pushed plus the largest retarded delay.
    ///
    /// # Panics
    /// Does not panic in practice: all tracks have the same length by construction.
    pub fn finish(mut self) -> RenderedTracks {
        let q_end = self.steps + self.tau_max.ceil() as u64;
        let zeros = vec![0.0; self.radiators.len()];
        while self.steps < q_end + LATENCY_SAMPLES {
            self.push(&zeros);
        }
        let target = q_end.div_ceil(u64::from(self.factor)) as usize;
        // Flush the decimator filter tails with zero pressure, beyond the end of the render.
        while self.outputs.iter().any(|o| o.len() < target) {
            for t in 0..self.names.len() {
                if let Some(y) = self.decimators[t].push(0.0) {
                    self.outputs[t].push(y as f32);
                }
            }
        }
        for o in &mut self.outputs {
            o.truncate(target);
        }
        let mix = self
            .mixer
            .mix(&self.outputs)
            .expect("track lengths are equal by construction");
        let tracks = self.names.into_iter().zip(self.outputs).collect();
        RenderedTracks { tracks, mix }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const RATE: f64 = 96_000.0;
    const T_AMB: f64 = 293.15;

    #[test]
    fn rejects_bad_setup() {
        let src = vec![SourceSpec {
            track: "exhaust".into(),
            position: [0.0; 3],
        }];
        assert!(OfflineRenderer::new(RATE, Vec::new(), [1.0, 0.0, 0.0], T_AMB).is_err());
        assert!(
            OfflineRenderer::new(3.0 * OUTPUT_RATE_HZ, src.clone(), [1.0, 0.0, 0.0], T_AMB)
                .is_err()
        );
        assert!(
            OfflineRenderer::new(OUTPUT_RATE_HZ * 2.5, src.clone(), [1.0, 0.0, 0.0], T_AMB)
                .is_err()
        );
        assert!(OfflineRenderer::new(RATE, src, [1.0, 0.0, 0.0], T_AMB).is_ok());
    }

    #[test]
    fn decimated_output_follows_direct_pressure_and_amplitude() {
        // One source at the origin, mic at 2 m, 1 kHz sinusoidal flow of 1 mg/s amplitude.
        let q_amp = 1e-6;
        let f = 1_000.0;
        let w = 2.0 * std::f64::consts::PI * f;
        let steps = 48_000usize; // 0.5 s at 96 kHz
        let mut r = OfflineRenderer::new(
            RATE,
            vec![SourceSpec {
                track: "exhaust".into(),
                position: [0.0; 3],
            }],
            [2.0, 0.0, 0.0],
            T_AMB,
        )
        .unwrap();
        let mut direct = MonopoleRadiator::new(RATE, [0.0; 3], [2.0, 0.0, 0.0], T_AMB).unwrap();
        let mut p_direct = Vec::new();
        for n in 0..steps {
            let m = q_amp * (w * n as f64 / RATE).sin();
            r.push(&[m]);
            direct.push(m);
            if n + 1 > LATENCY_SAMPLES as usize {
                p_direct.push(direct.pressure());
            }
        }
        let out = r.finish();
        let (name, y) = &out.tracks[0];
        assert_eq!(name, "exhaust");
        assert_eq!(y.len(), out.mix.len());
        assert_eq!(out.mix, *y, "single unity track: mix equals track");

        // Expected amplitude 2 pi f Q / (4 pi r) = f Q / (2 r).
        let expected = f * q_amp / (2.0 * 2.0);
        // Window 0.1 s to 0.42 s: the end of the run (flow stops at a non-zero derivative) is excluded.
        let skip = 4_800usize;
        let stop = 20_000usize;
        let peak = y[skip..stop].iter().fold(0.0f32, |m, &v| m.max(v.abs())) as f64;
        assert!(
            (peak - expected).abs() / expected < 1e-2,
            "peak {peak}, expected {expected}"
        );

        // Output sample k is the pressure at time k / 48 kHz, i.e. internal sample 2k.
        let mut worst = 0.0f64;
        for (k, &yk) in y.iter().enumerate().take(stop).skip(skip) {
            let q = 2 * k;
            worst = worst.max((f64::from(yk) - p_direct[q]).abs());
        }
        assert!(
            worst < 1e-3 * expected,
            "time alignment error {worst} vs amplitude {expected}"
        );
    }

    #[test]
    fn two_tracks_mix_is_sum_and_length_is_consistent() {
        let mut r = OfflineRenderer::new(
            RATE,
            vec![
                SourceSpec {
                    track: "exhaust".into(),
                    position: [0.0; 3],
                },
                SourceSpec {
                    track: "intake".into(),
                    position: [0.0, 0.5, 0.0],
                },
            ],
            [3.0, 0.0, 0.0],
            T_AMB,
        )
        .unwrap();
        for n in 0..2000usize {
            let s = (n as f64 * 0.05).sin() * 1e-6;
            r.push(&[s, -0.5 * s]);
        }
        let out = r.finish();
        assert_eq!(out.tracks.len(), 2);
        assert_eq!(out.tracks[0].0, "exhaust");
        assert_eq!(out.tracks[1].0, "intake");
        let n = out.mix.len();
        assert!(out.tracks.iter().all(|(_, y)| y.len() == n));
        for k in 0..n {
            let s = out.tracks[0].1[k] + out.tracks[1].1[k];
            assert!((s - out.mix[k]).abs() < 1e-9);
        }
    }

    #[test]
    fn write_wav_produces_one_file_per_track_and_mix() {
        let mut r = OfflineRenderer::new(
            OUTPUT_RATE_HZ,
            vec![SourceSpec {
                track: "exhaust".into(),
                position: [0.0; 3],
            }],
            [1.0, 0.0, 0.0],
            T_AMB,
        )
        .unwrap();
        for n in 0..480usize {
            r.push(&[1e-5 * (n as f64 * 0.3).sin()]);
        }
        let out = r.finish();
        let dir = std::env::temp_dir().join(format!("sim-audio-render-{}", std::process::id()));
        let report = out.write_wav(&dir, "case").unwrap();
        assert_eq!(report.files.len(), 2);
        assert!(report.pa_per_full_scale > 0.0);
        let _ = std::fs::remove_dir_all(&dir);
    }
}
