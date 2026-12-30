//! Real-time simulation runtime: simulation thread, speed modes, checkpoints, audio output
//! (milestone 3, architecture §8).
//!
//! # Threads and exchanges
//!
//! * **Simulation thread** (owned by [`Runtime`]): applies queued commands, steps the
//!   [`SimModel`], feeds every [`AcousticFrame`](crate::model::AcousticFrame) to the
//!   [`FrameRenderer`], and pushes the 48 kHz multi-track output (one `f32` per track per frame,
//!   in Pa) into an `rtrb` ring. In real time it keeps that ring at `target_fill_ms`, which paces
//!   the simulation on the audio clock. If the device rate is not 48 kHz, resampling (`rubato`) is
//!   done here, never in the callback.
//! * **Audio callback** ([`CallbackMixer::process`]): pops frames, applies per-track
//!   gain/mute/solo and master gain (atomics), converts Pa to output units and writes the mono
//!   mix to every device channel. No allocation, no lock. Underrun: short fade to zero, event
//!   counted.
//! * **UI -> simulation**: one `rtrb` queue of messages (commands, mode changes, rewinds, resets),
//!   so their order is preserved. **Simulation -> UI**: telemetry through an `rtrb` queue (about
//!   60 Hz; [`Runtime::try_telemetry`] returns the newest) and statistics through atomics.
//!
//! # Sound and speed modes
//!
//! Only [`SpeedMode::RealTime`] produces sound. In every other mode the audio gate is closed
//! immediately by the handle: the callback fades to silence in 20 ms. Playing slowed audio would be
//! pitch-shifting, which is forbidden. Returning to real time flushes the ring and fades in. The
//! time step is the same in all modes, so the frames fed to the renderer are identical whatever the
//! speed (commands are applied between steps, in queue order).
//!
//! # Checkpoints
//!
//! At each cycle start a clone of the model is stored (ring of the last
//! [`RuntimeConfig::checkpoint_count`]). [`Runtime::rewind_to_cycle_start`] restores one. The
//! renderer is not part of a checkpoint (it is not `Clone`): its filter state simply continues, so
//! a stateful renderer may differ slightly for its first few milliseconds after a rewind.

mod mixer;
mod output;
mod sim;
mod stage;
#[cfg(test)]
mod tests;

pub use mixer::{CallbackMixer, FADE_SECONDS, MixerShared};
pub use output::{CpalOutput, NullOutput, OutputBackend, OutputConfig};
pub use stage::{CEILING, Tone};

use sim_core::tf;
use crate::model::{FrameRenderer, ModelCommand, SimModel, rates_match};
use rtrb::{Consumer, Producer, RingBuffer};
use sim::{Msg, RtShared, Sim, Sink};
use std::sync::Arc;
use std::sync::atomic::Ordering;
use std::thread::JoinHandle;

/// Errors of the runtime.
#[derive(Debug, thiserror::Error)]
pub enum RuntimeError {
    /// The audio device or its backend failed.
    #[error("{}", tf!("audio device: {e}", e = .0))]
    Device(String),
    /// The resampler could not be built.
    #[error("{}", tf!("resampler: {e}", e = .0))]
    Resampler(String),
    /// The renderer declares no track.
    #[error("{}", tf!("the renderer has no output track"))]
    NoTracks,
    /// The control queue to the simulation thread is full (message dropped).
    #[error("{}", tf!("control queue full"))]
    QueueFull,
    /// The simulation thread could not be spawned.
    #[error("{}", tf!("cannot spawn the simulation thread: {e}", e = .0))]
    Spawn(String),
    /// The renderer was built for another internal rate than the model's step (the sound would
    /// play too slow or too fast).
    #[error("{}", tf!("renderer built for {renderer_hz} Hz, model steps at {model_hz} Hz", renderer_hz = .renderer_hz, model_hz = .model_hz))]
    RateMismatch {
        /// Internal rate of the renderer, Hz.
        renderer_hz: f64,
        /// 1 / dt of the model, Hz.
        model_hz: f64,
    },
    /// The new renderer does not produce the same tracks as the running one.
    #[error("{}", tf!("the renderer does not produce the same tracks"))]
    TrackMismatch,
}

fn check_rate(renderer_rate: Option<f64>, dt: f64) -> Result<(), RuntimeError> {
    if rates_match(renderer_rate, dt) {
        Ok(())
    } else {
        Err(RuntimeError::RateMismatch { renderer_hz: renderer_rate.unwrap_or(f64::NAN), model_hz: 1.0 / dt })
    }
}

/// How much to advance in [`SpeedMode::Step`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum StepAmount {
    /// A number of internal steps.
    Steps(u64),
    /// Crank degrees (advance until the crank angle has increased by this much).
    CrankDegrees(f64),
    /// Advance to the n-th next cycle start.
    Cycles(u32),
}

/// Simulation speed mode (architecture §8.2).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum SpeedMode {
    /// 1x, paced on the audio clock, sound on.
    RealTime,
    /// Paced at `k` x real time, `k` in [1e-5, 1); sound fades out and stays silent.
    SlowMotion {
        /// Speed ratio.
        k: f64,
    },
    /// No simulation step.
    Pause,
    /// Runs the given amount then pauses.
    Step(StepAmount),
    /// As fast as the CPU allows, silent.
    Maximum,
}

/// Mode as reported in [`RuntimeStats`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum ModeKind {
    /// Real time.
    RealTime = 0,
    /// Slowed-down simulation.
    SlowMotion = 1,
    /// Paused.
    Pause = 2,
    /// Executing a step request.
    Step = 3,
    /// Maximum speed.
    Maximum = 4,
}

impl ModeKind {
    fn from_u8(v: u8) -> Self {
        match v {
            0 => Self::RealTime,
            1 => Self::SlowMotion,
            3 => Self::Step,
            4 => Self::Maximum,
            _ => Self::Pause,
        }
    }
}

/// Runtime statistics (a snapshot of atomics; refreshed about every 250 ms by the simulation thread).
#[derive(Debug, Clone, PartialEq)]
pub struct RuntimeStats {
    /// Current mode.
    pub mode: ModeKind,
    /// Internal steps executed since the start (rewinds do not decrease it).
    pub steps: u64,
    /// Simulated time, s (sum of the steps, each at the dt of the model that made it).
    pub sim_time: f64,
    /// Achieved real-time factor (simulated seconds per wall second), over the last ~250 ms.
    pub rtf_achieved: f64,
    /// Requested factor: 1 in real time, `k` in slow motion, 0 paused or stepping, infinity at maximum.
    pub rtf_requested: f64,
    /// Audio ring fill, ms of device-rate audio.
    pub ring_fill_ms: f64,
    /// Underrun events counted by the callback.
    pub underruns: u64,
    /// Frames written to the device by the callback (device rate).
    pub frames_played: u64,
    /// Frames dropped because the ring was full.
    pub ring_overflows: u64,
    /// Fraction of wall time the simulation thread spent working rather than sleeping, over the
    /// last ~250 ms. In real time, close to 1 means the model barely keeps up (underruns follow).
    pub sim_load: f64,
}

/// Runtime configuration.
#[derive(Debug, Clone)]
pub struct RuntimeConfig {
    /// Real-time ring fill the simulation maintains, ms (20-40 recommended).
    pub target_fill_ms: f64,
    /// Capacity of the audio ring, ms.
    pub ring_ms: f64,
    /// Pressure that maps to digital full scale, Pa (default 20 Pa, about 120 dB SPL).
    pub pa_per_full_scale: f32,
    /// Number of cycle-start checkpoints kept.
    pub checkpoint_count: usize,
    /// Capacity of the UI -> simulation message queue.
    pub command_queue: usize,
    /// Mode at start-up (use [`SpeedMode::Pause`] to queue commands before anything runs).
    pub initial_mode: SpeedMode,
}

impl Default for RuntimeConfig {
    fn default() -> Self {
        Self {
            target_fill_ms: 40.0,
            ring_ms: 120.0,
            pa_per_full_scale: 20.0,
            checkpoint_count: 20,
            command_queue: 4096,
            initial_mode: SpeedMode::RealTime,
        }
    }
}

/// Handle to the running simulation. Dropping it shuts everything down cleanly.
pub struct Runtime<M: SimModel> {
    tx: Producer<Msg<M>>,
    tel: Consumer<M::Telemetry>,
    monitor: Consumer<f32>,
    mixer: Arc<MixerShared>,
    rt: Arc<RtShared>,
    sim: Option<JoinHandle<()>>,
    output: Option<Box<dyn Send>>,
    track_names: Vec<String>,
    output_config: OutputConfig,
    /// Internal rate of the current renderer (see [`FrameRenderer::internal_rate_hz`]).
    renderer_rate: Option<f64>,
    /// Time step of the current model, s.
    model_dt: f64,
}

impl<M: SimModel> Runtime<M> {
    /// Starts the runtime on the default audio device.
    pub fn start_default(model: M, renderer: Box<dyn FrameRenderer>) -> Result<Self, RuntimeError> {
        Self::start(model, renderer, Box::new(CpalOutput::new()), RuntimeConfig::default())
    }

    /// Starts the simulation thread and the output backend.
    pub fn start(
        model: M,
        renderer: Box<dyn FrameRenderer>,
        mut backend: Box<dyn OutputBackend>,
        config: RuntimeConfig,
    ) -> Result<Self, RuntimeError> {
        let track_names = renderer.track_names();
        let tracks = track_names.len();
        if tracks == 0 {
            return Err(RuntimeError::NoTracks);
        }
        let renderer_rate = renderer.internal_rate_hz();
        let model_dt = model.dt();
        check_rate(renderer_rate, model_dt)?;
        let out_cfg = backend.config()?;
        let capacity_frames = ((config.ring_ms * 1e-3 * out_cfg.sample_rate as f64) as usize).max(256);
        let (prod, cons) = RingBuffer::<f32>::new(capacity_frames * tracks);
        let mixer = Arc::new(MixerShared::new(tracks, config.pa_per_full_scale));
        let cb = CallbackMixer::new(cons, Arc::clone(&mixer), out_cfg.channels, out_cfg.sample_rate);
        let sink = Sink::new(prod, capacity_frames * tracks, tracks, out_cfg.sample_rate)?;
        let (tx, msgs) = RingBuffer::<Msg<M>>::new(config.command_queue.max(16));
        let (tel_tx, tel) = RingBuffer::<M::Telemetry>::new(4);
        let (monitor_tx, monitor) = RingBuffer::<f32>::new(16_384);
        let rt = Arc::new(RtShared::default());
        let initial_mode = config.initial_mode;
        let sim_state = Sim {
            model,
            renderer,
            sink,
            msgs,
            tel: tel_tx,
            monitor: monitor_tx,
            mixer: Arc::clone(&mixer),
            rt: Arc::clone(&rt),
            cfg: config,
            device_rate: out_cfg.sample_rate,
            tracks,
            initial_mode,
        };
        let sim = std::thread::Builder::new()
            .name("pistonforge-sim".into())
            .spawn(move || sim::run(sim_state))
            .map_err(|e| RuntimeError::Spawn(e.to_string()))?;
        let output = match backend.start(cb) {
            Ok(o) => o,
            Err(e) => {
                rt.shutdown.store(true, Ordering::Release);
                let _ = sim.join();
                return Err(e);
            }
        };
        Ok(Self {
            tx,
            tel,
            monitor,
            mixer,
            rt,
            sim: Some(sim),
            output: Some(output),
            track_names,
            output_config: out_cfg,
            renderer_rate,
            model_dt,
        })
    }

    fn post(&mut self, m: Msg<M>) -> Result<(), RuntimeError> {
        self.tx.push(m).map_err(|_| RuntimeError::QueueFull)
    }

    /// Queues a model command (applied between two steps, in order with the other messages).
    pub fn send(&mut self, cmd: ModelCommand) -> Result<(), RuntimeError> {
        self.post(Msg::Command(cmd))
    }

    /// Changes the speed mode. Any mode but real time closes the audio gate immediately.
    pub fn set_mode(&mut self, mode: SpeedMode) -> Result<(), RuntimeError> {
        if mode != SpeedMode::RealTime {
            self.mixer.gate.store(false, Ordering::Release);
        }
        self.post(Msg::Mode(mode))
    }

    /// Runs `amount` then pauses (shorthand for `set_mode(SpeedMode::Step(amount))`).
    pub fn step(&mut self, amount: StepAmount) -> Result<(), RuntimeError> {
        self.set_mode(SpeedMode::Step(amount))
    }

    /// Restores the checkpoint `n_back` cycles before the most recent cycle start (0 = the start
    /// of the current cycle), clamped to the oldest checkpoint. Audio fades out and back in.
    pub fn rewind_to_cycle_start(&mut self, n_back: usize) -> Result<(), RuntimeError> {
        self.mixer.gate.store(false, Ordering::Release);
        self.post(Msg::Rewind(n_back))
    }

    /// Asks the simulation thread for a copy of the model in its current state (between two
    /// steps). The copy arrives on the returned channel, normally within a millisecond; it then
    /// evolves independently (offline rendering from the live state).
    pub fn clone_model(&mut self) -> Result<std::sync::mpsc::Receiver<M>, RuntimeError> {
        let (tx, rx) = std::sync::mpsc::channel();
        self.post(Msg::Clone(tx))?;
        Ok(rx)
    }

    /// Replaces the model with `model` without a click (fade out, swap, fade in) and clears the
    /// checkpoints. The model must step at the rate of the current renderer; use
    /// [`Runtime::reset_with`] when the internal rate changes.
    ///
    /// # Errors
    /// [`RuntimeError::RateMismatch`] if the model's step does not match the renderer.
    pub fn reset(&mut self, model: M) -> Result<(), RuntimeError> {
        check_rate(self.renderer_rate, model.dt())?;
        let dt = model.dt();
        self.mixer.gate.store(false, Ordering::Release);
        self.post(Msg::Reset(Box::new(model)))?;
        self.model_dt = dt;
        Ok(())
    }

    /// Replaces the model and the renderer together (one fade out, swap, fade in): no frame of the
    /// new model is rendered at the old rate. The renderer must produce the same tracks.
    ///
    /// # Errors
    /// [`RuntimeError::TrackMismatch`] for other tracks, [`RuntimeError::RateMismatch`] if the
    /// renderer was not built for the model's rate.
    pub fn reset_with(&mut self, model: M, renderer: Box<dyn FrameRenderer>) -> Result<(), RuntimeError> {
        if renderer.track_names() != self.track_names {
            return Err(RuntimeError::TrackMismatch);
        }
        let rate = renderer.internal_rate_hz();
        let dt = model.dt();
        check_rate(rate, dt)?;
        self.mixer.gate.store(false, Ordering::Release);
        self.post(Msg::ResetWith(Box::new(model), renderer))?;
        self.renderer_rate = rate;
        self.model_dt = dt;
        Ok(())
    }

    /// Replaces the renderer (e.g. another microphone position) without a click (fade out, swap,
    /// fade in). It must produce the same tracks as the current one, at the model's rate.
    ///
    /// # Errors
    /// [`RuntimeError::TrackMismatch`] or [`RuntimeError::RateMismatch`].
    pub fn set_renderer(&mut self, renderer: Box<dyn FrameRenderer>) -> Result<(), RuntimeError> {
        if renderer.track_names() != self.track_names {
            return Err(RuntimeError::TrackMismatch);
        }
        let rate = renderer.internal_rate_hz();
        check_rate(rate, self.model_dt)?;
        self.mixer.gate.store(false, Ordering::Release);
        self.post(Msg::Renderer(renderer))?;
        self.renderer_rate = rate;
        Ok(())
    }

    /// Internal rate of the current renderer, Hz (`None` if it does not declare one).
    pub fn renderer_rate_hz(&self) -> Option<f64> {
        self.renderer_rate
    }

    /// Names of the output tracks.
    pub fn track_names(&self) -> &[String] {
        &self.track_names
    }

    /// Format of the output device.
    pub fn output_config(&self) -> OutputConfig {
        self.output_config
    }

    /// Sets a track's linear gain.
    pub fn set_track_gain(&self, track: usize, gain: f32) {
        self.mixer.set_track_gain(track, gain);
    }

    /// Mutes or unmutes a track.
    pub fn set_track_mute(&self, track: usize, mute: bool) {
        self.mixer.set_track_mute(track, mute);
    }

    /// Solos or unsolos a track.
    pub fn set_track_solo(&self, track: usize, solo: bool) {
        self.mixer.set_track_solo(track, solo);
    }

    /// Sets the linear master gain.
    pub fn set_master_gain(&self, gain: f32) {
        self.mixer.set_master_gain(gain);
    }

    /// Chooses the equalised or the calibrated level (see [`MixerShared::set_equalised`]).
    pub fn set_equalised(&self, on: bool) {
        self.mixer.set_equalised(on);
    }

    /// Strength and target of the compressor, see [`MixerShared::set_compression`].
    pub fn set_compression(&self, amount: f32, target_lufs: f32) {
        self.mixer.set_compression(amount, target_lufs);
    }

    /// Sets the fixed gain of the equalised level, full scale per Pa (see [`MixerShared::set_level_gain`]).
    pub fn set_level_gain(&self, per_pa: f32) {
        self.mixer.set_level_gain(per_pa);
    }

    /// Fixed gain of the equalised level, full scale per Pa.
    pub fn level_gain(&self) -> f32 {
        self.mixer.level_gain()
    }

    /// Sets the Pa-per-full-scale calibration.
    pub fn set_pa_per_full_scale(&self, pa: f32) {
        self.mixer.set_pa_per_full_scale(pa);
    }

    /// Snapshot of the runtime statistics.
    pub fn stats(&self) -> RuntimeStats {
        let f = |a: &std::sync::atomic::AtomicU64| f64::from_bits(a.load(Ordering::Relaxed));
        RuntimeStats {
            mode: ModeKind::from_u8(self.rt.mode.load(Ordering::Relaxed)),
            steps: self.rt.steps.load(Ordering::Relaxed),
            sim_time: f(&self.rt.sim_time),
            rtf_achieved: f(&self.rt.rtf_achieved),
            rtf_requested: f(&self.rt.rtf_requested),
            ring_fill_ms: f(&self.rt.fill_ms),
            underruns: self.mixer.underruns(),
            frames_played: self.mixer.frames_out(),
            ring_overflows: self.rt.overflows.load(Ordering::Relaxed),
            sim_load: f(&self.rt.load),
        }
    }

    /// The newest telemetry published since the last call, if any.
    pub fn try_telemetry(&mut self) -> Option<M::Telemetry> {
        let mut last = None;
        while let Ok(t) = self.tel.pop() {
            last = Some(t);
        }
        last
    }

    /// Appends to `out` the 48 kHz mono mix (Pa, sum of the tracks after gain/mute/solo, before
    /// master gain and the Pa to full-scale conversion) produced since the last call; returns the
    /// number of samples appended. Samples are dropped (by the simulation thread) if the UI does
    /// not drain the 16384-sample ring. Silent (nothing produced) outside real time.
    pub fn try_monitor(&mut self, out: &mut Vec<f32>) -> usize {
        let n = self.monitor.slots();
        if n == 0 {
            return 0;
        }
        out.reserve(n);
        let mut count = 0;
        while let Ok(x) = self.monitor.pop() {
            out.push(x);
            count += 1;
        }
        count
    }

    /// Stops the simulation thread and the audio output, joining both. Idempotent.
    pub fn shutdown(&mut self) {
        self.rt.shutdown.store(true, Ordering::Release);
        if let Some(j) = self.sim.take() {
            let _ = j.join();
        }
        self.output.take();
    }
}

impl<M: SimModel> Drop for Runtime<M> {
    fn drop(&mut self) {
        self.shutdown();
    }
}
