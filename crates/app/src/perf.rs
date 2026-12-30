//! Measuring mode, for performance work only (architecture §41): `PISTONFORGE_PERF=<file.json>` sets the interface up as a
//! development screenshot does (`PISTONFORGE_SHOT_WS`, `…_RUN`, `…_MAGIC`…, see `App::dev_shot`), waits for the end of the
//! start-up screen, then `PISTONFORGE_PERF_WARM` seconds (default 8), measures `PISTONFORGE_PERF_TIME` seconds (default 15), writes the file and
//! quits. `PISTONFORGE_PERF_FREE` draws as fast as possible instead of at the pace of the telemetry;
//! `PISTONFORGE_PERF_STALL=<ms>` blocks the interface that long once a second: neither the simulation nor the sound may notice.

use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use sim_audio::runtime::RuntimeStats;

/// Milliseconds since 1970, to compare with the time the program was started.
fn epoch_ms() -> f64 {
    SystemTime::now().duration_since(UNIX_EPOCH).map_or(0.0, |d| d.as_secs_f64() * 1e3)
}

fn seconds(name: &str, default: f64) -> f64 {
    std::env::var(name).ok().and_then(|v| v.parse().ok()).unwrap_or(default)
}

/// Images as fast as possible: no pause between them and no wait for the screen.
pub fn free_running() -> bool {
    std::env::var_os("PISTONFORGE_PERF").is_some() && std::env::var_os("PISTONFORGE_PERF_FREE").is_some()
}

/// A run being measured.
pub struct Perf {
    path: String,
    warm: f64,
    time: f64,
    stall: Duration,
    last_stall: Instant,
    /// Steps of the start, ms since 1970.
    marks: Vec<(&'static str, f64)>,
    shown: Option<Instant>,
    /// Start of the measure and counters at that instant.
    from: Option<(Instant, RuntimeStats)>,
    last: Instant,
    /// Longest wait for an image since the start-up screen, ms, the time before the measure included.
    gap: f64,
    /// Time between two images, and computation of an image, ms.
    interval: Vec<f64>,
    cpu: Vec<f64>,
    load: Vec<f64>,
    rtf: Vec<f64>,
    fill: Vec<f64>,
    gpu: Vec<(f64, f64)>,
    traced: [u32; 2],
}

/// Sorted values: median, 99th percentile and worst.
fn spread(v: &[f64]) -> String {
    let mut v = v.to_vec();
    v.sort_by(f64::total_cmp);
    let at = |q: f64| v.get(((v.len() as f64 - 1.0) * q).round() as usize).copied().unwrap_or(f64::NAN);
    let mean = v.iter().sum::<f64>() / v.len().max(1) as f64;
    serde_json::json!({ "mean": mean, "median": at(0.5), "p99": at(0.99), "min": at(0.0), "max": at(1.0) }).to_string()
}

impl Perf {
    /// The measure asked by the environment, if any. Call first thing in the program.
    pub fn from_env() -> Option<Perf> {
        let path = std::env::var("PISTONFORGE_PERF").ok()?;
        let now = Instant::now();
        Some(Perf {
            path,
            warm: seconds("PISTONFORGE_PERF_WARM", 8.0),
            time: seconds("PISTONFORGE_PERF_TIME", 15.0),
            stall: Duration::from_secs_f64(1e-3 * seconds("PISTONFORGE_PERF_STALL", 0.0)),
            last_stall: now,
            marks: vec![("main", epoch_ms())],
            shown: None,
            from: None,
            last: now,
            gap: 0.0,
            interval: Vec::new(),
            cpu: Vec::new(),
            load: Vec::new(),
            rtf: Vec::new(),
            fill: Vec::new(),
            gpu: Vec::new(),
            traced: [0; 2],
        })
    }

    /// Notes that a step of the start is reached, the first time.
    pub fn mark(&mut self, what: &'static str) {
        if self.marks.iter().all(|m| m.0 != what) {
            self.marks.push((what, epoch_ms()));
        }
    }

    /// After each image: `ms` is its computation. Returns whether the measure is over.
    pub fn image(&mut self, ms: f64, splash: bool, stats: Option<RuntimeStats>, live: Option<([u32; 2], render3d::realtime::Times)>) -> bool {
        self.mark("first image");
        let now = Instant::now();
        let since = now.duration_since(self.last).as_secs_f64() * 1e3;
        self.last = now;
        let (false, Some(s)) = (splash, stats) else { return false };
        self.mark("start-up screen over");
        let shown = *self.shown.get_or_insert(now);
        if now > shown {
            self.gap = self.gap.max(since);
        }
        if !self.stall.is_zero() && self.last_stall.elapsed() >= Duration::from_secs(1) {
            std::thread::sleep(self.stall);
            self.last_stall = Instant::now();
        }
        if now.duration_since(shown).as_secs_f64() < self.warm {
            return false;
        }
        let Some((from, first)) = &self.from else {
            self.from = Some((now, s));
            return false;
        };
        self.interval.push(since);
        self.cpu.push(ms);
        self.load.push(s.sim_load);
        self.rtf.push(s.rtf_achieved);
        self.fill.push(s.ring_fill_ms);
        if let Some((size, t)) = live {
            self.traced = size;
            self.gpu.push((t.trace.into(), t.reconstruct.into()));
        }
        let wall = now.duration_since(*from).as_secs_f64();
        if wall < self.time {
            return false;
        }
        let marks: Vec<String> = self.marks.iter().map(|(n, t)| format!("\"{n}\": {t}")).collect();
        let (trace, rebuild): (Vec<f64>, Vec<f64>) = self.gpu.iter().copied().unzip();
        let text = format!(
            "{{\"marks\": {{{}}}, \"images\": {}, \"fps\": {}, \"interval_ms\": {}, \"longest_gap_ms\": {}, \"cpu_ms\": {}, \"sim_load\": {}, \"rtf\": {}, \"rtf_overall\": {}, \"steps\": {}, \"fill_ms\": {}, \"underruns\": {}, \"overflows\": {}, \"traced\": {:?}, \"gpu_trace_ms\": {}, \"gpu_reconstruct_ms\": {}}}\n",
            marks.join(", "),
            self.interval.len(),
            self.interval.len() as f64 / wall,
            spread(&self.interval),
            self.gap,
            spread(&self.cpu),
            spread(&self.load),
            spread(&self.rtf),
            (s.sim_time - first.sim_time) / wall,
            s.steps - first.steps,
            spread(&self.fill),
            s.underruns - first.underruns,
            s.ring_overflows - first.ring_overflows,
            self.traced,
            spread(&trace),
            spread(&rebuild),
        );
        // No value: `null`, which JSON has.
        let _ = std::fs::write(&self.path, text.replace("NaN", "null"));
        true
    }
}
