//! Audio-callback side: lock-free shared controls and the allocation-free mixing function.
//!
//! [`CallbackMixer::process`] is the only code executed inside the audio callback. It owns every
//! buffer it needs (allocated in [`CallbackMixer::new`]), reads controls from atomics and pops
//! frames from an `rtrb` ring: no allocation, no lock, no syscall.

use super::stage::{Compressor, Limiter, Tone};
use crate::loudness::{COMPRESSION, TARGET_LUFS};
use rtrb::Consumer;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering};

/// Duration of the gate fade (silent modes, resets, rewinds), s.
pub const FADE_SECONDS: f32 = 0.020;
/// Duration of the short fade used on underruns and at their end, s.
const UNDERRUN_FADE_SECONDS: f32 = 0.002;
/// Audio that must be waiting before the output starts, or starts again after running dry, s. Without it,
/// a producer that is only just late gives a click at every callback.
const RESERVE_SECONDS: f32 = 0.020;
/// Time constant of the gain smoothing, s.
const GAIN_SMOOTHING_SECONDS: f32 = 0.005;
/// Time constant of a change of the level gain (the engine's gain arriving, or the mode switched), s.
const LEVEL_SECONDS: f32 = 0.5;

/// Controls and counters shared between the UI, the simulation thread and the audio callback.
///
/// Floats are stored as `AtomicU32` bit patterns.
#[derive(Debug)]
pub struct MixerShared {
    tracks: usize,
    gain: Vec<AtomicU32>,
    mute: Vec<AtomicBool>,
    solo: Vec<AtomicBool>,
    master: AtomicU32,
    pa_per_full_scale: AtomicU32,
    equalised: AtomicBool,
    level_gain: AtomicU32,
    limiter_gain: AtomicU32,
    compressor_db: AtomicU32,
    compression: AtomicU32,
    target_lufs: AtomicU32,
    /// Audio gate: `true` lets the ring content through, `false` fades to silence.
    pub(crate) gate: AtomicBool,
    /// Flush requested by the simulation thread (epoch counter).
    pub(crate) flush_req: AtomicU64,
    /// Last flush executed by the callback.
    pub(crate) flush_ack: AtomicU64,
    underruns: AtomicU64,
    frames_out: AtomicU64,
}

impl MixerShared {
    /// Creates the shared state for `tracks` tracks (unit gains, nothing muted, gate closed).
    pub fn new(tracks: usize, pa_per_full_scale: f32) -> Self {
        Self {
            tracks,
            gain: (0..tracks).map(|_| AtomicU32::new(1.0f32.to_bits())).collect(),
            mute: (0..tracks).map(|_| AtomicBool::new(false)).collect(),
            solo: (0..tracks).map(|_| AtomicBool::new(false)).collect(),
            master: AtomicU32::new(1.0f32.to_bits()),
            pa_per_full_scale: AtomicU32::new(pa_per_full_scale.to_bits()),
            equalised: AtomicBool::new(true),
            level_gain: AtomicU32::new((1.0 / pa_per_full_scale.max(1e-9)).to_bits()),
            limiter_gain: AtomicU32::new(1.0f32.to_bits()),
            compressor_db: AtomicU32::new(0),
            compression: AtomicU32::new((COMPRESSION as f32).to_bits()),
            target_lufs: AtomicU32::new((TARGET_LUFS as f32).to_bits()),
            gate: AtomicBool::new(false),
            flush_req: AtomicU64::new(0),
            flush_ack: AtomicU64::new(0),
            underruns: AtomicU64::new(0),
            frames_out: AtomicU64::new(0),
        }
    }

    /// Number of tracks.
    pub fn tracks(&self) -> usize {
        self.tracks
    }

    /// Sets the linear gain of a track (out-of-range indices are ignored).
    pub fn set_track_gain(&self, track: usize, gain: f32) {
        if let Some(g) = self.gain.get(track) {
            g.store(gain.to_bits(), Ordering::Relaxed);
        }
    }

    /// Mutes or unmutes a track.
    pub fn set_track_mute(&self, track: usize, mute: bool) {
        if let Some(m) = self.mute.get(track) {
            m.store(mute, Ordering::Relaxed);
        }
    }

    /// Solos or unsolos a track (when any track is soloed, only soloed tracks are audible).
    pub fn set_track_solo(&self, track: usize, solo: bool) {
        if let Some(s) = self.solo.get(track) {
            s.store(solo, Ordering::Relaxed);
        }
    }

    /// Sets the linear master gain.
    pub fn set_master_gain(&self, gain: f32) {
        self.master.store(gain.to_bits(), Ordering::Relaxed);
    }

    /// Chooses the equalised level (**non-physical**, on by default): low cut, softened highs, the fixed gain
    /// of the engine ([`MixerShared::set_level_gain`]) and a compressor that raises quiet passages. Off: the output is the calibrated pressure
    /// (`pa_per_full_scale`) times the master gain. Both go through the safety limiter.
    pub fn set_equalised(&self, on: bool) {
        self.equalised.store(on, Ordering::Relaxed);
    }

    /// Fixed gain of the equalised level, full scale per Pa (computed once for each engine, see
    /// [`crate::loudness`]). It never follows the signal.
    pub fn set_level_gain(&self, per_pa: f32) {
        self.level_gain.store(per_pa.to_bits(), Ordering::Relaxed);
    }

    /// Fixed gain of the equalised level, full scale per Pa.
    pub fn level_gain(&self) -> f32 {
        f32::from_bits(self.level_gain.load(Ordering::Relaxed))
    }

    /// Strength of the compressor (0..1) and level it aims at, LUFS; see [`Compressor::set`].
    pub fn set_compression(&self, amount: f32, target_lufs: f32) {
        self.compression.store(amount.to_bits(), Ordering::Relaxed);
        self.target_lufs.store(target_lufs.to_bits(), Ordering::Relaxed);
    }

    /// Gain of the compressor at the end of the last callback, dB (0: it did nothing).
    pub fn compressor_db(&self) -> f32 {
        f32::from_bits(self.compressor_db.load(Ordering::Relaxed))
    }

    /// Lowest gain the safety limiter applied during the last callback, linear (1: it did nothing).
    pub fn limiter_gain(&self) -> f32 {
        f32::from_bits(self.limiter_gain.load(Ordering::Relaxed))
    }

    /// Sets the calibration: pressure in Pa that maps to digital full scale (1.0).
    pub fn set_pa_per_full_scale(&self, pa: f32) {
        self.pa_per_full_scale.store(pa.to_bits(), Ordering::Relaxed);
    }

    /// Mono mix of one 48 kHz frame in Pa after track gain/mute/solo (before master gain and the
    /// Pa to full-scale conversion). Used by the output monitor; lock-free and allocation-free.
    pub(crate) fn monitor_mix(&self, frame: &[f32]) -> f32 {
        let any_solo = self.solo.iter().any(|s| s.load(Ordering::Relaxed));
        let mut sum = 0.0;
        for (i, &x) in frame.iter().enumerate().take(self.tracks) {
            let audible = if any_solo {
                self.solo[i].load(Ordering::Relaxed)
            } else {
                !self.mute[i].load(Ordering::Relaxed)
            };
            if audible {
                sum += x * f32::from_bits(self.gain[i].load(Ordering::Relaxed));
            }
        }
        sum
    }

    /// Lets the sound through. The runtime does it itself; for a mixer driven by hand (offline rendering).
    pub fn open_gate(&self) {
        self.gate.store(true, Ordering::Release);
    }

    /// Number of underrun events since the start.
    pub fn underruns(&self) -> u64 {
        self.underruns.load(Ordering::Relaxed)
    }

    /// Number of output frames written by the callback since the start.
    pub fn frames_out(&self) -> u64 {
        self.frames_out.load(Ordering::Relaxed)
    }
}

/// The audio callback's mixing engine. Wrap [`CallbackMixer::process`] in the device callback.
pub struct CallbackMixer {
    cons: Consumer<f32>,
    shared: Arc<MixerShared>,
    channels: usize,
    smoothed: Vec<f32>,
    target: Vec<f32>,
    smooth_coeff: f32,
    gate_gain: f32,
    gate_step: f32,
    underrun_gain: f32,
    underrun_step: f32,
    last: f32,
    /// Gain from Pa to the input of the compressor, smoothed (not while the gate is closed).
    level: f32,
    /// Master gain, smoothed likewise; after the compressor, which would undo it.
    master: f32,
    level_coeff: f32,
    tone: Tone,
    compressor: Compressor,
    limiter: Limiter,
    started: bool,
    in_underrun: bool,
    /// The reserve has been reached since the last silence.
    primed: bool,
    ack: u64,
    /// Reserve, in floats of the ring.
    reserve: usize,
}

impl CallbackMixer {
    /// Builds the mixer. `cons` carries interleaved track frames (`shared.tracks()` floats per
    /// frame, in Pa); `channels` is the device channel count; `rate` the device rate in Hz.
    pub fn new(cons: Consumer<f32>, shared: Arc<MixerShared>, channels: usize, rate: u32) -> Self {
        let n = shared.tracks();
        let rate = rate.max(1) as f32;
        Self {
            cons,
            shared,
            channels: channels.max(1),
            smoothed: vec![0.0; n],
            target: vec![0.0; n],
            smooth_coeff: 1.0 - (-1.0 / (rate * GAIN_SMOOTHING_SECONDS)).exp(),
            gate_gain: 0.0,
            gate_step: 1.0 / (rate * FADE_SECONDS),
            underrun_gain: 0.0,
            underrun_step: 1.0 / (rate * UNDERRUN_FADE_SECONDS),
            last: 0.0,
            level: 0.0,
            master: 0.0,
            level_coeff: 1.0 - (-1.0 / (rate * LEVEL_SECONDS)).exp(),
            tone: Tone::new(rate),
            compressor: Compressor::new(rate),
            limiter: Limiter::new(rate),
            started: false,
            in_underrun: false,
            primed: false,
            reserve: (rate * RESERVE_SECONDS) as usize * n,
            ack: 0,
        }
    }

    /// Fills `out` (interleaved, `channels` per frame; a trailing partial frame is zeroed) with the
    /// mono mix of all tracks written to every channel. Real-time safe: no allocation, no lock.
    pub fn process(&mut self, out: &mut [f32]) {
        let sh = &*self.shared;
        let tracks = sh.tracks;

        // Flush requested by the simulation thread: drop everything buffered.
        let req = sh.flush_req.load(Ordering::Acquire);
        if req != self.ack {
            let n = self.cons.slots();
            if n > 0 {
                if let Ok(chunk) = self.cons.read_chunk(n) {
                    chunk.commit_all();
                }
            }
            self.last = 0.0;
            self.in_underrun = false;
            self.primed = false;
            self.tone.reset();
            self.compressor.reset();
            self.limiter.reset();
            self.ack = req;
            sh.flush_ack.store(req, Ordering::Release);
        }

        // Effective per-track targets (gain x mute/solo), in Pa; then the gain to output units.
        let gate_open = sh.gate.load(Ordering::Relaxed);
        let any_solo = sh.solo.iter().any(|s| s.load(Ordering::Relaxed));
        let master = f32::from_bits(sh.master.load(Ordering::Relaxed));
        let pa = f32::from_bits(sh.pa_per_full_scale.load(Ordering::Relaxed)).max(1e-9);
        let equalised = sh.equalised.load(Ordering::Relaxed);
        let level = if equalised { sh.level_gain() } else { 1.0 / pa };
        if self.gate_gain == 0.0 {
            (self.level, self.master) = (level, master); // nothing is heard: no ramp
        }
        let get = |a: &AtomicU32| f32::from_bits(a.load(Ordering::Relaxed));
        self.compressor.set(get(&sh.compression), get(&sh.target_lufs));
        let mut least = 1.0f32;
        for t in 0..tracks {
            let audible = !sh.mute[t].load(Ordering::Relaxed)
                && (!any_solo || sh.solo[t].load(Ordering::Relaxed));
            self.target[t] = if audible {
                f32::from_bits(sh.gain[t].load(Ordering::Relaxed))
            } else {
                0.0
            };
        }

        let mut written: u64 = 0;
        for frame in out.chunks_mut(self.channels) {
            if frame.len() < self.channels {
                frame.fill(0.0);
                continue;
            }
            written += 1;
            // Gate fade towards its target.
            if gate_open {
                self.gate_gain = (self.gate_gain + self.gate_step).min(1.0);
            } else {
                self.gate_gain = (self.gate_gain - self.gate_step).max(0.0);
            }
            if self.gate_gain == 0.0 && !gate_open {
                frame.fill(0.0);
                self.in_underrun = false;
                self.last = 0.0;
                self.underrun_gain = 0.0;
                self.primed = false;
                self.tone.reset();
                self.compressor.reset();
                self.limiter.reset();
                continue;
            }
            let ready = self.cons.slots();
            self.primed = ready >= tracks && (self.primed || ready >= self.reserve);
            let value = if self.primed {
                let mut mix = 0.0f32;
                if let Ok(chunk) = self.cons.read_chunk(tracks) {
                    for (t, x) in chunk.into_iter().enumerate() {
                        let s = &mut self.smoothed[t];
                        *s += (self.target[t] - *s) * self.smooth_coeff;
                        mix += x * *s;
                    }
                }
                self.started = true;
                self.in_underrun = false;
                self.underrun_gain = (self.underrun_gain + self.underrun_step).min(1.0);
                self.last = if equalised { self.tone.process(mix) } else { mix };
                self.last * self.underrun_gain
            } else {
                if self.started && !self.in_underrun {
                    self.in_underrun = true;
                    sh.underruns.fetch_add(1, Ordering::Relaxed);
                }
                self.underrun_gain = (self.underrun_gain - self.underrun_step).max(0.0);
                self.last * self.underrun_gain
            };
            // A master gain at zero silences at once; other changes are ramped.
            let step = if master == 0.0 { self.smooth_coeff } else { self.level_coeff };
            self.level += (level - self.level) * self.level_coeff;
            self.master += (master - self.master) * step;
            let mut x = value * self.level;
            if equalised {
                x = self.compressor.process(x);
            }
            let (v, gain) = self.limiter.process(x * self.master * self.gate_gain);
            least = least.min(gain);
            frame.fill(v);
        }
        let compression = if equalised { self.compressor.gain_db() } else { 0.0 };
        sh.compressor_db.store(compression.to_bits(), Ordering::Relaxed);
        sh.limiter_gain.store(least.to_bits(), Ordering::Relaxed);
        sh.frames_out.fetch_add(written, Ordering::Relaxed);
    }
}
