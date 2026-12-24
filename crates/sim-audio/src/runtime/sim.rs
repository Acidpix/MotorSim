//! The simulation thread: pacing, speed modes, checkpoints, telemetry and the audio sink.

use super::mixer::{FADE_SECONDS, MixerShared};
use super::{ModeKind, RuntimeConfig, RuntimeError, SpeedMode, StepAmount};
use crate::model::{AcousticFrame, FrameRenderer, ModelCommand, SimModel};
use rtrb::{Consumer, Producer};
use rubato::audioadapter_buffers::direct::InterleavedSlice;
use rubato::{Fft, FixedSync, Resampler};
use std::collections::VecDeque;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU8, AtomicU64, Ordering};
use std::time::{Duration, Instant};

/// Messages from the handle to the simulation thread (one FIFO keeps their relative order).
pub(crate) enum Msg<M> {
    Command(ModelCommand),
    Mode(SpeedMode),
    Rewind(usize),
    Reset(Box<M>),
    ResetWith(Box<M>, Box<dyn FrameRenderer>),
    Renderer(Box<dyn FrameRenderer>),
    Clone(std::sync::mpsc::Sender<M>),
}

/// Statistics published by the simulation thread (atomics, f64 stored as bits).
#[derive(Debug, Default)]
pub(crate) struct RtShared {
    pub shutdown: AtomicBool,
    pub steps: AtomicU64,
    pub sim_time: AtomicU64,
    pub rtf_achieved: AtomicU64,
    pub rtf_requested: AtomicU64,
    pub fill_ms: AtomicU64,
    pub overflows: AtomicU64,
    pub mode: AtomicU8,
    /// Fraction of wall time the simulation thread spent working (not sleeping), f64 bits.
    pub load: AtomicU64,
}

/// Producer side of the audio ring, with optional resampling to the device rate.
pub(crate) struct Sink {
    prod: Producer<f32>,
    tracks: usize,
    capacity: usize,
    resampling: Option<Resampling>,
    overflows: u64,
}

struct Resampling {
    rs: Fft<f32>,
    chunk: usize,
    in_buf: Vec<f32>,
    in_frames: usize,
    out_buf: Vec<f32>,
}

impl Sink {
    pub(crate) fn new(
        prod: Producer<f32>,
        capacity: usize,
        tracks: usize,
        device_rate: u32,
    ) -> Result<Self, RuntimeError> {
        let resampling = if device_rate as f64 == crate::OUTPUT_RATE_HZ {
            None
        } else {
            let chunk = 256;
            let rs = Fft::<f32>::new(
                crate::OUTPUT_RATE_HZ as usize,
                device_rate as usize,
                chunk,
                tracks,
                FixedSync::Input,
            )
            .map_err(|e| RuntimeError::Resampler(e.to_string()))?;
            let out_max = rs.output_frames_max();
            Some(Resampling {
                rs,
                chunk,
                in_buf: vec![0.0; chunk * tracks],
                in_frames: 0,
                out_buf: vec![0.0; out_max * tracks],
            })
        };
        Ok(Self { prod, tracks, capacity, resampling, overflows: 0 })
    }

    /// Items (floats) currently waiting in the ring.
    fn fill_items(&self) -> usize {
        self.capacity - self.prod.slots()
    }

    fn write(prod: &mut Producer<f32>, data: &[f32], overflows: &mut u64) {
        if prod.slots() < data.len() {
            *overflows += 1;
            return;
        }
        for &x in data {
            let _ = prod.push(x);
        }
    }

    /// Pushes one 48 kHz frame (one float per track).
    fn push_frame(&mut self, frame: &[f32]) {
        match &mut self.resampling {
            None => Self::write(&mut self.prod, frame, &mut self.overflows),
            Some(r) => {
                let t = self.tracks;
                r.in_buf[r.in_frames * t..(r.in_frames + 1) * t].copy_from_slice(frame);
                r.in_frames += 1;
                if r.in_frames == r.chunk {
                    r.in_frames = 0;
                    let out_frames = r.out_buf.len() / t;
                    let input = InterleavedSlice::new(&r.in_buf, t, r.chunk);
                    let output = InterleavedSlice::new_mut(&mut r.out_buf, t, out_frames);
                    if let (Ok(input), Ok(mut output)) = (input, output) {
                        if let Ok((_, n_out)) = r.rs.process_into_buffer(&input, &mut output, None) {
                            Self::write(&mut self.prod, &r.out_buf[..n_out * t], &mut self.overflows);
                        }
                    }
                }
            }
        }
    }

    /// Forgets partial resampler input (after a flush).
    fn reset(&mut self) {
        if let Some(r) = &mut self.resampling {
            r.in_frames = 0;
            r.rs.reset();
        }
    }
}

/// Longest run of steps between two looks at the message queue and the telemetry clock.
const MAX_BURST: Duration = Duration::from_millis(4);

/// Longest rest once the real-time ring is full.
const MAX_REST: Duration = Duration::from_millis(8);

enum Job {
    Steps(u64),
    Angle(f64),
    Cycle(i64),
}

enum Mode {
    RealTime,
    Slow { k: f64, t0: Instant, done: u64 },
    Pause,
    Step(Job),
    Maximum,
}

pub(crate) struct Sim<M: SimModel> {
    pub model: M,
    pub renderer: Box<dyn FrameRenderer>,
    pub sink: Sink,
    pub msgs: Consumer<Msg<M>>,
    pub tel: Producer<M::Telemetry>,
    pub monitor: Producer<f32>,
    pub mixer: Arc<MixerShared>,
    pub rt: Arc<RtShared>,
    pub cfg: RuntimeConfig,
    pub device_rate: u32,
    pub tracks: usize,
    pub initial_mode: SpeedMode,
}

struct State<M: SimModel> {
    s: Sim<M>,
    mode: Mode,
    frame: AcousticFrame,
    out: Vec<f32>,
    dt: f64,
    cycle: f64,
    last_cycle: i64,
    checkpoints: VecDeque<M>,
    steps: u64,
    target_items: usize,
    last_tel: Instant,
    win_t: Instant,
    win_steps: u64,
    /// Simulated time up to `time_steps` steps, s (accumulated, so a reset to another dt stays right).
    time_acc: f64,
    time_steps: u64,
    /// Time slept in the current statistics window.
    slept: Duration,
}

fn cycle_index(angle: f64, cycle: f64) -> i64 {
    if cycle > 0.0 && cycle.is_finite() { ((angle / cycle) + 1e-9).floor() as i64 } else { 0 }
}

pub(crate) fn run<M: SimModel>(mut s: Sim<M>) {
    sim_core::threads::raise_priority();
    // A clone starts its worker threads when it first steps, here: they take the priority of this thread
    // even if the model was stepped before by another one.
    s.model = s.model.clone();
    let tracks = s.tracks;
    let target_frames = (s.cfg.target_fill_ms * 1e-3 * s.device_rate as f64) as usize;
    let dt = s.model.dt();
    let cycle = s.model.cycle_angle();
    let last_cycle = cycle_index(s.model.crank_angle(), cycle);
    let mut checkpoints = VecDeque::new();
    checkpoints.push_back(s.model.clone());
    let now = Instant::now();
    let initial = s.initial_mode;
    let mut st = State {
        mode: Mode::Pause,
        frame: AcousticFrame::default(),
        out: vec![0.0; tracks],
        dt,
        cycle,
        last_cycle,
        checkpoints,
        steps: 0,
        target_items: target_frames * tracks,
        last_tel: now,
        win_t: now,
        win_steps: 0,
        time_acc: 0.0,
        time_steps: 0,
        slept: Duration::ZERO,
        s,
    };
    st.enter(initial);
    st.main_loop();
}

impl<M: SimModel> State<M> {
    fn main_loop(&mut self) {
        while !self.s.rt.shutdown.load(Ordering::Acquire) {
            self.drain_msgs();
            match &mut self.mode {
                Mode::Pause => self.nap(Duration::from_millis(2)),
                Mode::RealTime => self.run_real_time(),
                Mode::Slow { .. } => self.run_slow(),
                Mode::Step(_) => self.run_step_job(),
                Mode::Maximum => {
                    for _ in 0..2048 {
                        self.step_once(false);
                    }
                }
            }
            self.housekeeping();
        }
    }

    fn drain_msgs(&mut self) {
        while let Ok(m) = self.s.msgs.pop() {
            match m {
                Msg::Command(c) => self.s.model.command(&c),
                Msg::Mode(mode) => self.enter(mode),
                Msg::Rewind(n) => self.rewind(n),
                Msg::Reset(model) => self.reset(*model, None),
                Msg::ResetWith(model, r) => self.reset(*model, Some(r)),
                Msg::Renderer(r) => self.silently(|st| st.s.renderer = r),
                Msg::Clone(tx) => {
                    let _ = tx.send(self.s.model.clone());
                }
            }
        }
    }

    /// One internal step; returns whether an output frame (48 kHz) was produced.
    fn step_once(&mut self, emit: bool) -> bool {
        self.s.model.step(&mut self.frame);
        self.steps += 1;
        let produced = self.s.renderer.push(&self.frame, &mut self.out);
        if produced && emit {
            self.s.sink.push_frame(&self.out);
            let mix = self.s.mixer.monitor_mix(&self.out);
            let _ = self.s.monitor.push(mix);
        }
        while self.s.renderer.pull(&mut self.out) {
            if emit {
                self.s.sink.push_frame(&self.out);
                let mix = self.s.mixer.monitor_mix(&self.out);
                let _ = self.s.monitor.push(mix);
            }
        }
        let idx = cycle_index(self.s.model.crank_angle(), self.cycle);
        if idx > self.last_cycle {
            self.last_cycle = idx;
            self.checkpoints.push_back(self.s.model.clone());
            while self.checkpoints.len() > self.s.cfg.checkpoint_count.max(1) {
                self.checkpoints.pop_front();
            }
        }
        produced
    }

    /// Real time: steps until the ring holds `target_fill_ms`, then rests while it drains.
    ///
    /// A burst hands back to the main loop after [`MAX_BURST`] of wall time, so that messages are
    /// read and telemetry is published even when the model is slower than real time (the ring then
    /// never reaches its target; an unbounded burst used to hold the interface for seconds). Once
    /// the ring is full the thread sleeps until it has drained by about a third of the target (at
    /// most [`MAX_REST`]): long rests let the gas worker threads park instead of spinning through
    /// one-millisecond naps.
    fn run_real_time(&mut self) {
        let t0 = Instant::now();
        let mut n = 0u32;
        while self.s.sink.fill_items() < self.target_items {
            self.step_once(true);
            n += 1;
            if n % 16 == 0 && t0.elapsed() >= MAX_BURST {
                return;
            }
        }
        let target_ms = self.target_items as f64 / self.s.tracks as f64 / self.s.device_rate as f64 * 1e3;
        let rest = Duration::from_secs_f64((target_ms / 3.0 * 1e-3).min(MAX_REST.as_secs_f64()));
        self.nap(rest);
    }

    /// Sleeps, counting the time for the load statistic.
    fn nap(&mut self, d: Duration) {
        let t = Instant::now();
        sim_core::threads::sleep(d);
        self.slept += t.elapsed();
    }

    fn run_slow(&mut self) {
        let Mode::Slow { k, t0, done } = &mut self.mode else { return };
        let due = (*k * t0.elapsed().as_secs_f64() / self.dt) as u64;
        let n = due.saturating_sub(*done);
        if n == 0 {
            self.nap(Duration::from_micros(500));
            return;
        }
        let t = Instant::now();
        let mut ran = 0u64;
        while ran < n {
            self.step_once(false);
            ran += 1;
            if ran % 16 == 0 && t.elapsed() >= MAX_BURST {
                break;
            }
        }
        if let Mode::Slow { done, .. } = &mut self.mode {
            *done += ran;
        }
    }

    fn run_step_job(&mut self) {
        let Mode::Step(job) = &self.mode else { return };
        let finished = match job {
            Job::Steps(n) => {
                let run = (*n).min(4096);
                let left = *n - run;
                for _ in 0..run {
                    self.step_once(false);
                }
                self.mode = Mode::Step(Job::Steps(left));
                left == 0
            }
            Job::Angle(target) => {
                let target = *target;
                let mut i = 0;
                while self.s.model.crank_angle() < target && i < 4096 {
                    self.step_once(false);
                    i += 1;
                }
                self.s.model.crank_angle() >= target
            }
            Job::Cycle(target) => {
                let target = *target;
                let mut i = 0;
                while self.last_cycle < target && i < 4096 {
                    self.step_once(false);
                    i += 1;
                }
                self.last_cycle >= target
            }
        };
        if finished {
            self.mode = Mode::Pause;
        }
    }

    /// Switches mode; entering real time flushes the ring and fades in.
    fn enter(&mut self, new: SpeedMode) {
        let was_rt = matches!(self.mode, Mode::RealTime);
        let sh = Arc::clone(&self.s.mixer);
        match new {
            SpeedMode::RealTime => {
                if !was_rt {
                    self.flush_and_open();
                }
                self.mode = Mode::RealTime;
            }
            other => {
                sh.gate.store(false, Ordering::Release);
                self.mode = match other {
                    SpeedMode::SlowMotion { k } => Mode::Slow {
                        k: k.clamp(1e-5, 0.999_999),
                        t0: Instant::now(),
                        done: 0,
                    },
                    SpeedMode::Pause => Mode::Pause,
                    SpeedMode::Maximum => Mode::Maximum,
                    SpeedMode::Step(amount) => Mode::Step(match amount {
                        StepAmount::Steps(n) => Job::Steps(n),
                        StepAmount::CrankDegrees(d) => {
                            Job::Angle(self.s.model.crank_angle() + d.to_radians())
                        }
                        StepAmount::Cycles(n) => Job::Cycle(self.last_cycle + n as i64),
                    }),
                    SpeedMode::RealTime => unreachable!(),
                };
            }
        }
        self.publish_mode();
    }

    fn publish_mode(&self) {
        let (kind, req) = match &self.mode {
            Mode::RealTime => (ModeKind::RealTime, 1.0),
            Mode::Slow { k, .. } => (ModeKind::SlowMotion, *k),
            Mode::Pause => (ModeKind::Pause, 0.0),
            Mode::Step(_) => (ModeKind::Step, 0.0),
            Mode::Maximum => (ModeKind::Maximum, f64::INFINITY),
        };
        self.s.rt.mode.store(kind as u8, Ordering::Relaxed);
        self.s.rt.rtf_requested.store(req.to_bits(), Ordering::Relaxed);
    }

    /// Asks the callback to drop buffered audio, waits for it, then opens the gate (fade in).
    fn flush_and_open(&mut self) {
        let sh = &self.s.mixer;
        let req = sh.flush_req.fetch_add(1, Ordering::AcqRel) + 1;
        let t0 = Instant::now();
        while sh.flush_ack.load(Ordering::Acquire) != req && t0.elapsed() < Duration::from_millis(250) {
            sim_core::threads::sleep(Duration::from_micros(200));
        }
        self.s.sink.reset();
        sh.gate.store(true, Ordering::Release);
    }

    /// Fade out, run `change`, flush and fade back in (only audible in real time).
    fn silently(&mut self, change: impl FnOnce(&mut Self)) {
        let was_rt = matches!(self.mode, Mode::RealTime);
        self.s.mixer.gate.store(false, Ordering::Release);
        if was_rt {
            sim_core::threads::sleep(Duration::from_secs_f32(FADE_SECONDS * 1.25));
        }
        change(self);
        if was_rt {
            self.flush_and_open();
        }
    }

    fn rewind(&mut self, n_back: usize) {
        self.silently(|st| {
            if st.checkpoints.is_empty() {
                return;
            }
            let idx = st.checkpoints.len().saturating_sub(1 + n_back);
            st.s.model = st.checkpoints[idx].clone();
            st.checkpoints.truncate(idx + 1);
            st.last_cycle = cycle_index(st.s.model.crank_angle(), st.cycle);
            st.reanchor();
        });
    }

    fn reset(&mut self, model: M, renderer: Option<Box<dyn FrameRenderer>>) {
        self.silently(|st| {
            // Cloned for the priority of its worker threads, see `run`.
            st.s.model = model.clone();
            drop(model);
            if let Some(r) = renderer {
                st.s.renderer = r;
            }
            st.time_acc += (st.steps - st.time_steps) as f64 * st.dt;
            st.time_steps = st.steps;
            st.dt = st.s.model.dt();
            st.cycle = st.s.model.cycle_angle();
            st.checkpoints.clear();
            st.checkpoints.push_back(st.s.model.clone());
            st.last_cycle = cycle_index(st.s.model.crank_angle(), st.cycle);
            st.reanchor();
        });
    }

    fn reanchor(&mut self) {
        if let Mode::Slow { t0, done, .. } = &mut self.mode {
            *t0 = Instant::now();
            *done = 0;
        }
    }

    fn housekeeping(&mut self) {
        let now = Instant::now();
        if now.duration_since(self.last_tel) >= Duration::from_micros(16_667) {
            self.last_tel = now;
            let _ = self.s.tel.push(self.s.model.telemetry());
        }
        let wall = now.duration_since(self.win_t).as_secs_f64();
        if wall >= 0.25 {
            let rtf = (self.steps - self.win_steps) as f64 * self.dt / wall;
            let rt = &self.s.rt;
            rt.rtf_achieved.store(rtf.to_bits(), Ordering::Relaxed);
            let fill = self.s.sink.fill_items() as f64 / self.s.tracks as f64 / self.s.device_rate as f64;
            rt.fill_ms.store((fill * 1e3).to_bits(), Ordering::Relaxed);
            rt.overflows.store(self.s.sink.overflows, Ordering::Relaxed);
            let load = (1.0 - self.slept.as_secs_f64() / wall).clamp(0.0, 1.0);
            rt.load.store(load.to_bits(), Ordering::Relaxed);
            self.slept = Duration::ZERO;
            self.win_t = now;
            self.win_steps = self.steps;
        }
        let rt = &self.s.rt;
        rt.steps.store(self.steps, Ordering::Relaxed);
        let sim_time = self.time_acc + (self.steps - self.time_steps) as f64 * self.dt;
        rt.sim_time.store(sim_time.to_bits(), Ordering::Relaxed);
        if matches!(self.mode, Mode::Pause) {
            self.publish_mode();
        }
    }
}
