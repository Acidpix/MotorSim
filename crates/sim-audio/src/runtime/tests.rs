//! Headless tests of the runtime with a dummy model and a decimate-by-2 renderer.

use super::*;
use crate::model::{AcousticFrame, MouthSample, SourceLayout};
use std::sync::Mutex;
use std::time::{Duration, Instant};

const DT: f64 = 1.0 / 96_000.0;
const STEPS_PER_CYCLE: f64 = 1000.0;

/// Sinusoidal mass flow, crank angle advancing at constant speed (1000 steps per 4-stroke cycle).
#[derive(Clone)]
struct Dummy {
    n: u64,
    amp: f64,
    dt: f64,
    /// Busy time per step (a model slower than real time when `busy > dt`).
    busy: Option<Duration>,
}

impl Dummy {
    fn new() -> Self {
        Self::at(DT)
    }
    fn at(dt: f64) -> Self {
        Self { n: 0, amp: 1.0, dt, busy: None }
    }
}

impl SimModel for Dummy {
    type Telemetry = (u64, f64);
    fn telemetry(&self) -> (u64, f64) {
        (self.n, self.crank_angle())
    }
    fn dt(&self) -> f64 {
        self.dt
    }
    fn layout(&self) -> SourceLayout {
        SourceLayout { mouths: vec![("out".into(), [0.0; 3])], cylinders: vec![], bores: vec![], turbos: vec![], discharges: vec![], shells: vec![] }
    }
    fn step(&mut self, frame: &mut AcousticFrame) {
        if let Some(b) = self.busy {
            let t = Instant::now();
            while t.elapsed() < b {
                std::hint::spin_loop();
            }
        }
        self.n += 1;
        let t = self.n as f64 * self.dt;
        frame.mouths.clear();
        frame.mouths.push(MouthSample {
            mdot_out: self.amp * (2.0 * std::f64::consts::PI * 200.0 * t).sin() * 5.0,
            ..Default::default()
        });
        frame.omega = 100.0;
    }
    fn command(&mut self, cmd: &ModelCommand) {
        if let ModelCommand::Throttle(x) = cmd {
            self.amp = *x;
        }
    }
    fn crank_angle(&self) -> f64 {
        self.n as f64 * self.cycle_angle() / STEPS_PER_CYCLE
    }
    fn cycle_angle(&self) -> f64 {
        4.0 * std::f64::consts::PI
    }
}

/// Decimates by `factor` (no filter) and records every output sample; optionally declares the
/// internal rate it was built for.
struct Decim {
    factor: u32,
    count: u32,
    rate: Option<f64>,
    rec: Arc<Mutex<Vec<f32>>>,
}

impl Decim {
    /// Decimate-by-2 renderer that declares no rate.
    fn new(rec: Rec) -> Self {
        Self { factor: 2, count: 0, rate: None, rec }
    }
    /// Renderer for a model stepping at `rate` Hz (decimates to 48 kHz; `rate` = k × 48 kHz).
    fn for_rate(rate: f64, rec: Rec) -> Self {
        Self { factor: (rate / 48_000.0).round() as u32, count: 0, rate: Some(rate), rec }
    }
}

impl FrameRenderer for Decim {
    fn track_names(&self) -> Vec<String> {
        vec!["out".into()]
    }
    fn internal_rate_hz(&self) -> Option<f64> {
        self.rate
    }
    fn push(&mut self, frame: &AcousticFrame, out: &mut [f32]) -> bool {
        self.count += 1;
        if self.count < self.factor {
            return false;
        }
        self.count = 0;
        out[0] = frame.mouths[0].mdot_out as f32;
        self.rec.lock().unwrap().push(out[0]);
        true
    }
}

type Rec = Arc<Mutex<Vec<f32>>>;

fn start(mode: SpeedMode, capture: bool) -> (Runtime<Dummy>, Rec, Option<Rec>) {
    let rec: Rec = Arc::default();
    let cap: Option<Rec> = capture.then(Arc::default);
    let out = NullOutput { capture: cap.clone(), ..Default::default() };
    let cfg = RuntimeConfig { initial_mode: mode, pa_per_full_scale: 10.0, ..Default::default() };
    let rt = Runtime::start(
        Dummy::new(),
        Box::new(Decim::new(Arc::clone(&rec))),
        Box::new(out),
        cfg,
    )
    .unwrap();
    (rt, rec, cap)
}

fn wait_until(timeout: Duration, mut f: impl FnMut() -> bool) -> bool {
    let t0 = Instant::now();
    while t0.elapsed() < timeout {
        if f() {
            return true;
        }
        std::thread::sleep(Duration::from_millis(2));
    }
    f()
}

/// Runs `check` on one-second measurement windows (after a 300 ms start-up) until one passes, at most
/// five times: a single scheduler stall on a loaded machine (CI runners) is not a pacing defect, a
/// pacing defect fails every window. Panics with the last error.
fn in_some_window<M: SimModel>(rt: &Runtime<M>, mut check: impl FnMut(&RuntimeStats, &RuntimeStats, f64) -> Result<(), String>) {
    std::thread::sleep(Duration::from_millis(300));
    let mut last = String::new();
    for _ in 0..5 {
        let s0 = rt.stats();
        let t0 = Instant::now();
        std::thread::sleep(Duration::from_secs(1));
        let s1 = rt.stats();
        match check(&s0, &s1, t0.elapsed().as_secs_f64()) {
            Ok(()) => return,
            Err(e) => last = e,
        }
    }
    panic!("{last}");
}

#[test]
fn real_time_pacing_is_48khz() {
    let (rt, _rec, _) = start(SpeedMode::RealTime, false);
    in_some_window(&rt, |s0, s1, dt| {
        let rate = (s1.frames_played - s0.frames_played) as f64 / dt;
        // The simulation produced as many steps as the audio consumed (2 steps per output sample).
        let sim_rate = (s1.steps - s0.steps) as f64 / dt / 2.0;
        let underruns = s1.underruns - s0.underruns;
        if (rate - 48_000.0).abs() >= 480.0 || (sim_rate - 48_000.0).abs() >= 480.0 || underruns != 0 {
            return Err(format!("output rate {rate}, sim rate {sim_rate}, underruns {underruns}"));
        }
        if (s1.rtf_achieved - 1.0).abs() >= 0.05 || !(s1.ring_fill_ms > 10.0 && s1.ring_fill_ms < 130.0) {
            return Err(format!("rtf {}, fill {}", s1.rtf_achieved, s1.ring_fill_ms));
        }
        // A cheap model leaves the simulation thread mostly asleep.
        if s1.sim_load >= 0.5 {
            return Err(format!("load {}", s1.sim_load));
        }
        Ok(())
    });
    assert_eq!(rt.stats().mode, ModeKind::RealTime);
}

#[test]
fn maximum_is_faster_and_pause_stops() {
    let (mut rt, _rec, _) = start(SpeedMode::Maximum, false);
    std::thread::sleep(Duration::from_millis(600));
    let s = rt.stats();
    assert!(s.rtf_achieved > 2.0, "maximum rtf {}", s.rtf_achieved);
    assert!(s.rtf_requested.is_infinite());
    rt.set_mode(SpeedMode::Pause).unwrap();
    std::thread::sleep(Duration::from_millis(100));
    let a = rt.stats().steps;
    std::thread::sleep(Duration::from_millis(150));
    let b = rt.stats().steps;
    assert_eq!(a, b, "steps while paused");
    assert_eq!(rt.stats().mode, ModeKind::Pause);
    assert!(rt.try_telemetry().is_some());
}

#[test]
fn slow_motion_is_silent_and_paced() {
    let (mut rt, _rec, cap) = start(SpeedMode::RealTime, true);
    let cap = cap.unwrap();
    std::thread::sleep(Duration::from_millis(300));
    assert!(cap.lock().unwrap().iter().any(|v| v.abs() > 0.01), "no sound in real time");
    rt.set_mode(SpeedMode::SlowMotion { k: 0.5 }).unwrap();
    std::thread::sleep(Duration::from_millis(30));
    let cut = cap.lock().unwrap().len();
    std::thread::sleep(Duration::from_millis(500));
    {
        let v = cap.lock().unwrap();
        assert!(v.len() > cut + 10_000);
        assert!(v[cut..].iter().all(|x| x.abs() < 1e-6), "sound after the fade");
    }
    // Pacing at k x real time.
    let s0 = rt.stats();
    let t0 = Instant::now();
    std::thread::sleep(Duration::from_secs(1));
    let s1 = rt.stats();
    let expected = 0.5 * t0.elapsed().as_secs_f64() / DT;
    let got = (s1.steps - s0.steps) as f64;
    assert!((got / expected - 1.0).abs() < 0.05, "steps {got} vs {expected}");
    assert_eq!(s1.mode, ModeKind::SlowMotion);
    // Back to real time: sound again.
    let before = cap.lock().unwrap().len();
    rt.set_mode(SpeedMode::RealTime).unwrap();
    std::thread::sleep(Duration::from_millis(400));
    assert!(cap.lock().unwrap()[before..].iter().any(|v| v.abs() > 0.01));
}

fn first_samples(rec: &Rec, n: usize) -> Vec<f32> {
    assert!(wait_until(Duration::from_secs(5), || rec.lock().unwrap().len() >= n));
    rec.lock().unwrap()[..n].to_vec()
}

#[test]
fn determinism_across_modes() {
    const N: usize = 2000;
    let mut runs = Vec::new();
    for mode in [
        SpeedMode::RealTime,
        SpeedMode::Maximum,
        SpeedMode::SlowMotion { k: 0.9 },
        SpeedMode::Step(StepAmount::Steps(2 * N as u64)),
    ] {
        let (mut rt, rec, _) = start(SpeedMode::Pause, false);
        rt.send(ModelCommand::Throttle(0.25)).unwrap();
        rt.send(ModelCommand::Param("ignored".into(), 1.0)).unwrap();
        rt.set_mode(mode).unwrap();
        runs.push(first_samples(&rec, N));
    }
    for r in &runs[1..] {
        assert_eq!(&runs[0], r, "frames differ between speed modes");
    }
    assert!(runs[0].iter().any(|v| v.abs() > 0.1));
    assert!(runs[0].iter().all(|v| v.abs() <= 1.25 + 1e-6), "command not applied");
}

#[test]
fn rewind_restores_exact_state() {
    let (mut rt, rec, _) = start(SpeedMode::Pause, false);
    rt.step(StepAmount::Steps(5000)).unwrap();
    assert!(wait_until(Duration::from_secs(5), || {
        let s = rt.stats();
        s.steps == 5000 && s.mode == ModeKind::Pause
    }));
    let first: Vec<f32> = rec.lock().unwrap()[1500..2000].to_vec();
    assert_eq!(rec.lock().unwrap().len(), 2500);
    rt.rewind_to_cycle_start(2).unwrap();
    rt.step(StepAmount::Steps(1000)).unwrap();
    assert!(wait_until(Duration::from_secs(5), || rec.lock().unwrap().len() >= 3000));
    let second: Vec<f32> = rec.lock().unwrap()[2500..3000].to_vec();
    assert_eq!(first, second);
    // The model is at step 4000 afterwards.
    assert!(wait_until(Duration::from_secs(2), || rt.try_telemetry().is_some_and(|t| t.0 == 4000)));
    // Reset goes back to a fresh model.
    rt.reset(Dummy::new()).unwrap();
    rt.step(StepAmount::Cycles(1)).unwrap();
    assert!(wait_until(Duration::from_secs(2), || rt.try_telemetry().is_some_and(|t| t.0 == 1000)));
}

#[test]
fn step_by_degrees_and_cycles() {
    let (mut rt, _rec, _) = start(SpeedMode::Pause, false);
    rt.step(StepAmount::CrankDegrees(720.0)).unwrap();
    assert!(wait_until(Duration::from_secs(2), || rt.stats().mode == ModeKind::Pause
        && rt.stats().steps > 0));
    assert_eq!(rt.stats().steps, 1000);
    rt.step(StepAmount::Cycles(2)).unwrap();
    assert!(wait_until(Duration::from_secs(2), || rt.stats().steps == 3000));
}

#[test]
fn resamples_for_44100_device() {
    let out = NullOutput { sample_rate: 44_100, ..Default::default() };
    let rec: Rec = Arc::default();
    let rt = Runtime::start(
        Dummy::new(),
        Box::new(Decim::new(rec)),
        Box::new(out),
        RuntimeConfig::default(),
    )
    .unwrap();
    in_some_window(&rt, |s0, s1, dt| {
        let sim_audio_rate = (s1.steps - s0.steps) as f64 / dt / 2.0;
        let underruns = s1.underruns - s0.underruns;
        if (sim_audio_rate - 48_000.0).abs() >= 1500.0 || underruns != 0 {
            return Err(format!("sim audio rate {sim_audio_rate}, underruns {underruns}"));
        }
        Ok(())
    });
}

/// The callback function works on preallocated buffers; here it is exercised directly.
#[test]
fn callback_mixing_gain_mute_solo_channels() {
    let tracks = 2;
    let (mut prod, cons) = RingBuffer::<f32>::new(4096 * tracks);
    let shared = Arc::new(MixerShared::new(tracks, 20.0));
    shared.set_equalised(false); // calibrated output checked below
    let mut mixer = CallbackMixer::new(cons, Arc::clone(&shared), 2, 48_000);
    shared.gate.store(true, Ordering::Release);
    shared.set_track_gain(1, 0.5);
    let feed = |prod: &mut Producer<f32>, n: usize| {
        for _ in 0..n {
            prod.push(10.0).unwrap(); // track 0: half of full scale
            prod.push(10.0).unwrap(); // track 1
        }
    };
    let mut out = vec![0.0f32; 2 * 2000];
    feed(&mut prod, 2000);
    mixer.process(&mut out);
    let last = &out[out.len() - 2..];
    assert!((last[0] - 0.75).abs() < 2e-3 && last[1] == last[0], "{last:?}"); // 0.5 + 0.25
    // Mute track 0, master 0.5: 10 * 0.5 (gain) * 0.5 / 20 = 0.125 (the master is ramped: feed it long enough).
    shared.set_track_mute(0, true);
    shared.set_master_gain(0.5);
    feed(&mut prod, 2000);
    mixer.process(&mut out);
    for _ in 0..100 {
        feed(&mut prod, 2000);
        mixer.process(&mut out);
    }
    assert!((out[out.len() - 1] - 0.125).abs() < 1e-3, "{}", out[out.len() - 1]);
    // Solo track 0 (muted) wins nothing: muted stays silent.
    shared.set_track_solo(0, true);
    feed(&mut prod, 2000);
    mixer.process(&mut out);
    assert!(out[out.len() - 1].abs() < 1e-3);
    shared.set_track_mute(0, false);
    feed(&mut prod, 2000);
    mixer.process(&mut out);
    assert!((out[out.len() - 1] - 0.25).abs() < 1e-3); // only track 0: 10 * 1 * 0.5 / 20
    // Underrun: ring is empty, output decays to zero and the event is counted once.
    mixer.process(&mut out);
    assert_eq!(shared.underruns(), 1);
    assert!(out[out.len() - 1].abs() < 1e-6);
    assert!(out[0].abs() > 1e-3 && out[0] < 0.25 + 1e-3);
    // Gate closed: fade to zero within 20 ms.
    feed(&mut prod, 2000);
    shared.gate.store(false, Ordering::Release);
    let mut out = vec![1.0f32; 2 * 2000];
    mixer.process(&mut out);
    assert!(out[2 * 1100..].iter().all(|v| *v == 0.0));
}

/// The output waits for a reserve before it starts and after it has run dry.
#[test]
fn output_waits_for_a_reserve() {
    let (mut prod, cons) = RingBuffer::<f32>::new(4096);
    let shared = Arc::new(MixerShared::new(1, 1.0));
    shared.set_equalised(false);
    let mut mixer = CallbackMixer::new(cons, Arc::clone(&shared), 1, 48_000);
    shared.open_gate();
    let mut run = |frames: usize| {
        (0..frames).for_each(|_| prod.push(0.5).unwrap());
        let mut out = vec![0.0f32; 480];
        mixer.process(&mut out);
        out.iter().fold(0.0f32, |m, v| m.max(v.abs()))
    };
    assert_eq!(run(480), 0.0, "10 ms waiting: not yet");
    assert!(run(960) > 0.1, "30 ms waiting: it starts, fading in");
    for _ in 0..3 {
        run(0);
    }
    assert_eq!(shared.underruns(), 1);
    assert_eq!(run(480), 0.0, "after a dropout, the reserve again");
}

#[test]
fn monitor_delivers_the_mix() {
    let (mut rt, rec, _) = start(SpeedMode::RealTime, false);
    std::thread::sleep(Duration::from_millis(400));
    let mut v = Vec::new();
    let mut n = rt.try_monitor(&mut v);
    n += rt.try_monitor(&mut v);
    assert_eq!(n, v.len());
    assert!(n > 5000, "only {n} monitor samples");
    assert!(v.iter().any(|x| x.abs() > 1.0), "monitor is silent");
    let peak = v.iter().fold(0.0f32, |a, x| a.max(x.abs()));
    assert!((peak - 5.0).abs() < 0.5, "peak {peak}");
    rt.set_track_mute(0, true);
    std::thread::sleep(Duration::from_millis(100));
    v.clear();
    rt.try_monitor(&mut v);
    v.clear();
    std::thread::sleep(Duration::from_millis(100));
    rt.try_monitor(&mut v);
    assert!(!v.is_empty() && v.iter().all(|x| *x == 0.0), "mute not applied");
    let _ = rec;
}

/// Equalised level: the gain is the one given, whatever the signal does, so the output follows the level of
/// the engine; only the limiter acts, and only on what would exceed full scale.
#[test]
fn equalised_level_is_compressed_and_limited() {
    let (mut prod, cons) = RingBuffer::<f32>::new(48_000 * 8);
    let shared = Arc::new(MixerShared::new(1, 200.0));
    shared.set_level_gain(0.1);
    let mut mixer = CallbackMixer::new(cons, Arc::clone(&shared), 1, 48_000);
    shared.open_gate();
    let mut run = |amp_pa: f32, seconds: usize| {
        let n = 48_000 * seconds;
        let mut out = vec![0.0f32; n];
        for k in 0..n {
            prod.push(amp_pa * (std::f32::consts::TAU * 200.0 * k as f32 / 48_000.0).sin()).unwrap();
        }
        mixer.process(&mut out);
        (out[n - 4800..].iter().fold(0.0f32, |m, v| m.max(v.abs())), shared.limiter_gain())
    };
    // 0.02 of full scale is raised; 0.4 is above the target of the compressor and keeps the gain of the engine.
    let (quiet, g) = run(0.2, 6);
    assert!(quiet > 0.04 && g == 1.0, "quiet {quiet} {g}");
    // A sudden step is caught by the limiter while the compressor comes down; measured once settled.
    run(4.0, 2);
    let (mid, g) = run(4.0, 2);
    assert!((mid - 0.4).abs() < 0.02 && mid / quiet < 20.0 && g > 0.99, "mid {mid} {quiet} {g}");
    let (loud, g) = run(200.0, 2);
    assert!(loud <= super::CEILING + 1e-6 && loud > 0.8 && g < 0.1, "loud {loud} {g}");
}

#[test]
fn clone_model_returns_the_live_state() {
    let (mut rt, _rec, _) = start(SpeedMode::Pause, false);
    rt.step(StepAmount::Steps(1234)).unwrap();
    assert!(wait_until(Duration::from_secs(5), || rt.stats().steps == 1234 && rt.stats().mode == ModeKind::Pause));
    let rx = rt.clone_model().unwrap();
    let copy = rx.recv_timeout(Duration::from_secs(2)).expect("clone");
    assert_eq!(copy.n, 1234);
}

/// Changing the internal rate needs a renderer built for it: `reset` with a model at another rate
/// is refused (the sound would play an octave off), `reset_with` swaps both and keeps 48 kHz out.
#[test]
fn rate_change_needs_a_matching_renderer() {
    let out = NullOutput::default();
    let rec: Rec = Arc::default();
    let mut rt = Runtime::start(
        Dummy::at(1.0 / 96_000.0),
        Box::new(Decim::for_rate(96_000.0, Arc::clone(&rec))),
        Box::new(out),
        RuntimeConfig::default(),
    )
    .unwrap();
    assert_eq!(rt.renderer_rate_hz(), Some(96_000.0));
    // Mismatched pairs are refused, at start and on every swap.
    assert!(matches!(rt.reset(Dummy::at(1.0 / 48_000.0)), Err(RuntimeError::RateMismatch { .. })));
    assert!(matches!(
        rt.set_renderer(Box::new(Decim::for_rate(48_000.0, Arc::clone(&rec)))),
        Err(RuntimeError::RateMismatch { .. })
    ));
    assert!(matches!(
        rt.reset_with(Dummy::at(1.0 / 48_000.0), Box::new(Decim::for_rate(96_000.0, Arc::clone(&rec)))),
        Err(RuntimeError::RateMismatch { .. })
    ));
    assert!(matches!(
        Runtime::start(
            Dummy::at(1.0 / 48_000.0),
            Box::new(Decim::for_rate(96_000.0, Arc::clone(&rec))),
            Box::new(NullOutput::default()),
            RuntimeConfig::default(),
        ),
        Err(RuntimeError::RateMismatch { .. })
    ));
    // A matching pair at 48 kHz: one step per output frame, still 48 kHz out and real time.
    rt.reset_with(Dummy::at(1.0 / 48_000.0), Box::new(Decim::for_rate(48_000.0, Arc::clone(&rec)))).unwrap();
    assert_eq!(rt.renderer_rate_hz(), Some(48_000.0));
    in_some_window(&rt, |s0, s1, dt| {
        let out_rate = (s1.frames_played - s0.frames_played) as f64 / dt;
        let step_rate = (s1.steps - s0.steps) as f64 / dt;
        let sim_rate = (s1.sim_time - s0.sim_time) / dt;
        if (out_rate - 48_000.0).abs() >= 480.0 || (step_rate - 48_000.0).abs() >= 480.0 || (sim_rate - 1.0).abs() >= 0.02 {
            return Err(format!("output {out_rate} Hz, steps {step_rate} /s, sim time rate {sim_rate}"));
        }
        if (s1.rtf_achieved - 1.0).abs() >= 0.05 {
            return Err(format!("rtf {}", s1.rtf_achieved));
        }
        Ok(())
    });
}

/// A model slower than real time (the ring never reaches its target fill) must not starve the
/// interface: telemetry keeps coming at about 60 Hz and commands are applied within milliseconds,
/// not after a multi-second burst of steps.
#[test]
fn slower_than_real_time_stays_responsive() {
    let rec: Rec = Arc::default();
    let mut model = Dummy::new();
    model.busy = Some(Duration::from_secs_f64(1.5 * DT)); // x0.67 real time at best
    let mut rt = Runtime::start(model, Box::new(Decim::new(rec)), Box::new(NullOutput::default()), RuntimeConfig::default()).unwrap();
    std::thread::sleep(Duration::from_millis(300));
    let _ = rt.try_telemetry();
    let t0 = Instant::now();
    let mut n = 0;
    while t0.elapsed() < Duration::from_secs(1) {
        if rt.try_telemetry().is_some() {
            n += 1;
        }
        std::thread::sleep(Duration::from_millis(5));
    }
    assert!(n >= 30, "only {n} telemetry updates in one second");
    let s = rt.stats();
    assert!(s.rtf_achieved > 0.3 && s.rtf_achieved < 0.95, "rtf {}", s.rtf_achieved);
    assert!(s.sim_load > 0.9, "load {}", s.sim_load);
    // A command reaches the model quickly: pause takes effect within 50 ms.
    rt.set_mode(SpeedMode::Pause).unwrap();
    assert!(wait_until(Duration::from_millis(50), || rt.stats().mode == ModeKind::Pause), "pause not applied");
}

/// An interface that reads nothing for seconds (window dragged, image that takes long) holds neither the simulation nor
/// the sound: the telemetry and monitor queues fill up and what does not fit is dropped.
#[test]
fn a_frozen_interface_holds_neither_the_simulation_nor_the_sound() {
    let (mut rt, _rec, _) = start(SpeedMode::RealTime, false);
    // Longer than both queues hold: 4 telemetries at 60 Hz, 16 384 samples at 48 kHz.
    std::thread::sleep(Duration::from_millis(1000));
    in_some_window(&rt, |s0, s1, dt| {
        let pace = (s1.sim_time - s0.sim_time) / dt;
        let underruns = s1.underruns - s0.underruns;
        if (pace - 1.0).abs() < 0.02 && underruns == 0 { Ok(()) } else { Err(format!("pace {pace}, underruns {underruns}")) }
    });
    // It answers as soon as the interface is back, with a recent state once the old ones are read.
    assert!(rt.try_telemetry().is_some());
    assert!(wait_until(Duration::from_secs(1), || rt.try_telemetry().is_some()));
}
