//! Audio-callback side: lock-free shared controls and the allocation-free mixing function.
//!
//! [`CallbackMixer::process`] is the only code executed inside the audio callback. It owns every
//! buffer it needs (allocated in [`CallbackMixer::new`]), reads controls from atomics and pops
//! frames from an `rtrb` ring: no allocation, no lock, no syscall.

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
/// Automatic level: peak target (−6 dBFS).
const AUTO_TARGET: f32 = 0.5;
/// Automatic level: largest gain, linear (+40 dB), so that silence is not blown up to noise.
const AUTO_MAX_GAIN: f32 = 100.0;
/// Automatic level: smallest gain, linear (−12 dB).
const AUTO_MIN_GAIN: f32 = 0.25;
/// Automatic level: attack and release time constants of the peak follower, s.
const AUTO_ATTACK_SECONDS: f32 = 0.005;
const AUTO_RELEASE_SECONDS: f32 = 2.0;
/// Automatic level: time constant of the gain itself, s (no audible pumping within a cycle).
const AUTO_GAIN_SECONDS: f32 = 0.25;
/// Soft limiter: linear below this level, smooth saturation to 1.0 above.
const LIMIT_KNEE: f32 = 0.7;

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
    auto_level: AtomicBool,
    auto_gain: AtomicU32,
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
            auto_level: AtomicBool::new(true),
            auto_gain: AtomicU32::new(1.0f32.to_bits()),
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

    /// Enables the automatic level (**non-physical**, on by default): a slow peak-following gain
    /// towards −6 dBFS (at most +40 dB) and a soft limiter, applied to the final mix only, so the
    /// balance between tracks and the spectrum stay those of the simulation. Off: the output is the
    /// calibrated pressure (`pa_per_full_scale`) times the master gain, hard-clipped at full scale.
    pub fn set_auto_level(&self, on: bool) {
        self.auto_level.store(on, Ordering::Relaxed);
    }

    /// Whether the automatic level is on.
    pub fn auto_level(&self) -> bool {
        self.auto_level.load(Ordering::Relaxed)
    }

    /// Current gain of the automatic level, linear (1 when off).
    pub fn auto_gain(&self) -> f32 {
        f32::from_bits(self.auto_gain.load(Ordering::Relaxed))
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
    auto_env: f32,
    auto_g: f32,
    auto_att: f32,
    auto_rel: f32,
    auto_k: f32,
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
            auto_env: 0.0,
            auto_g: 1.0,
            auto_att: 1.0 - (-1.0 / (rate * AUTO_ATTACK_SECONDS)).exp(),
            auto_rel: (-1.0 / (rate * AUTO_RELEASE_SECONDS)).exp(),
            auto_k: 1.0 - (-1.0 / (rate * AUTO_GAIN_SECONDS)).exp(),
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
            self.ack = req;
            sh.flush_ack.store(req, Ordering::Release);
        }

        // Effective per-track targets (gain x mute/solo x master / calibration).
        let gate_open = sh.gate.load(Ordering::Relaxed);
        let any_solo = sh.solo.iter().any(|s| s.load(Ordering::Relaxed));
        let master = f32::from_bits(sh.master.load(Ordering::Relaxed));
        let pa = f32::from_bits(sh.pa_per_full_scale.load(Ordering::Relaxed)).max(1e-9);
        let scale = master / pa;
        let auto = sh.auto_level.load(Ordering::Relaxed);
        for t in 0..tracks {
            let audible = !sh.mute[t].load(Ordering::Relaxed)
                && (!any_solo || sh.solo[t].load(Ordering::Relaxed));
            self.target[t] = if audible {
                f32::from_bits(sh.gain[t].load(Ordering::Relaxed)) * scale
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
                self.last = mix;
                mix * self.underrun_gain
            } else {
                if self.started && !self.in_underrun {
                    self.in_underrun = true;
                    sh.underruns.fetch_add(1, Ordering::Relaxed);
                }
                self.underrun_gain = (self.underrun_gain - self.underrun_step).max(0.0);
                self.last * self.underrun_gain
            };
            let mut v = value * self.gate_gain;
            if auto {
                // Peak follower (fast attack, slow release), frozen while the gate is closing so
                // that silences do not raise the gain.
                let a = v.abs();
                if a > self.auto_env {
                    self.auto_env += (a - self.auto_env) * self.auto_att;
                } else if gate_open {
                    self.auto_env *= self.auto_rel;
                }
                let target = (AUTO_TARGET / self.auto_env.max(AUTO_TARGET / AUTO_MAX_GAIN)).clamp(AUTO_MIN_GAIN, AUTO_MAX_GAIN);
                self.auto_g += (target - self.auto_g) * self.auto_k;
                v = soft_limit(v * self.auto_g);
            } else {
                v = v.clamp(-1.0, 1.0);
            }
            frame.fill(v);
        }
        sh.auto_gain.store(if auto { self.auto_g } else { 1.0 }.to_bits(), Ordering::Relaxed);
        sh.frames_out.fetch_add(written, Ordering::Relaxed);
    }
}

/// Soft limiter: identity below `LIMIT_KNEE`, then a tanh knee that reaches ±1 asymptotically
/// (non-physical output stage, part of the automatic level).
fn soft_limit(x: f32) -> f32 {
    let a = x.abs();
    if a <= LIMIT_KNEE {
        x
    } else {
        let r = 1.0 - LIMIT_KNEE;
        (LIMIT_KNEE + r * ((a - LIMIT_KNEE) / r).tanh()).copysign(x)
    }
}
