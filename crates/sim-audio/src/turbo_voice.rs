//! Sound of a turbocharger: whistle, rush of air and surge flutter **[SE]**.
//!
//! Procedural synthesis driven by the simulated shaft speed, compressor flow and pressure ratio. The
//! frequencies follow from the simulation; the levels, bandwidths and random wander are **not physical**:
//! they were chosen by comparison with the levels of the other tracks, without a measured source.
//!
//! * **Tones**, all from one shaft phase integrated from the simulated speed: orders 1 and 2 of the shaft
//!   (residual unbalance, the 0.5–2 kHz whistle heard in a car), main blades and all blades (main and
//!   splitter). They fade out towards 17 kHz and towards the limit of the internal rate. At 119 000 rpm the
//!   12 blades alone give 23.8 kHz, which nobody hears. A slow random wander of level and speed removes the
//!   electronic character of a steady sine.
//! * **Rush of air**: broad band, growing with the flow, stronger close to surge.
//! * **Flutter** ("stu-tu-tu"): a burst of noise at each reversal of the simulated compressor flow, so its
//!   rate is that of the simulated surge cycles.
//!
//! The levels are smoothed over 30 ms: they ignore the engine pulsations and do not jump when the
//! compressor power vanishes; after a throttle release the whistle comes down with the shaft.

use crate::dsp::{CONTROL_STEPS, Ramp, SplitMix64, Svf, Wander};
use crate::model::{TurboSample, TurboSource};
use std::f64::consts::{SQRT_2, TAU};

/// Rms level of the shaft-order-1 tone at 1 m for a 60 mm wheel at tip Mach 1, Pa (not physical).
const TONE_LEVEL: f64 = 0.063;
/// Relative amplitudes of shaft order 1, shaft order 2, main blades, all blades.
const TONES: [f64; 4] = [1.0, 0.35, 0.75, 0.5];
/// Rms level of the rush of air in the same conditions, Pa (not physical).
const RUSH_LEVEL: f64 = 0.044;
/// Rms level of a flutter burst at 1 m at a pressure ratio of 2, Pa (not physical).
const FLUTTER_LEVEL: f64 = 3.5;
/// Wheel diameter the levels are given for, m.
const REF_TIP: f64 = 0.06;
/// Flow coefficient of a compressor at its best efficiency (order of magnitude, Dixon & Hall 2014).
const REF_PHI: f64 = 0.07;
/// Smoothing time of the levels, s.
const LEVEL_TIME: f64 = 0.03;
/// Attack, hold and decay times of a flutter burst, s.
const BURST: [f64; 3] = [0.002, 0.008, 0.028];

/// Voice of one turbocharger; output in Pa·m (pressure at 1 m).
#[derive(Debug, Clone)]
pub(crate) struct TurboVoice {
    spec: TurboSource,
    /// Blades of the main row (half of them when there are splitters).
    main: i32,
    all: i32,
    fs: f64,
    a0: f64,
    rho0: f64,
    /// Whole range of the audible fade, Hz.
    fade: (f64, f64),
    rng: SplitMix64,
    count: usize,
    phase: f64,
    dphase: f64,
    flow: f64,
    amp: [Ramp; 4],
    wander: [Wander; 5],
    rush_amp: Ramp,
    rush: Svf,
    fast_flow: f64,
    /// The flow went forward since the last burst.
    armed: bool,
    /// Time since the burst started, s, its strength and envelope.
    burst_age: f64,
    burst: f64,
    env: f64,
    flutter_amp: [Ramp; 2],
    flutter: [Svf; 2],
}

impl TurboVoice {
    pub(crate) fn new(spec: TurboSource, fs: f64, a0: f64, rho0: f64, seed: u64) -> Self {
        let all = spec.blades.round().max(1.0) as i32;
        // Ten blades or more: half of them are splitters, as on current automotive wheels [S].
        let main = if all >= 10 && all % 2 == 0 { all / 2 } else { all };
        let top = 17_000f64.min(0.42 * fs);
        Self {
            spec,
            main,
            all,
            fs,
            a0,
            rho0,
            fade: (0.7 * top, top),
            rng: SplitMix64::new(seed),
            count: 0,
            phase: 0.0,
            dphase: 0.0,
            flow: 0.0,
            amp: [Ramp::default(); 4],
            wander: [Wander::default(); 5],
            rush_amp: Ramp::default(),
            rush: Svf::default(),
            fast_flow: 0.0,
            armed: false,
            burst_age: f64::INFINITY,
            burst: 0.0,
            env: 0.0,
            flutter_amp: [Ramp::default(); 2],
            flutter: [Svf::default(); 2],
        }
    }

    /// Gain of a tone at `f` Hz: 1 in the audible range, down to 0 before the limit.
    fn audible(&self, f: f64) -> f64 {
        let x = ((self.fade.1 - f) / (self.fade.1 - self.fade.0)).clamp(0.0, 1.0);
        x * x * (3.0 - 2.0 * x)
    }

    fn control(&mut self, s: &TurboSample) {
        let dt = CONTROL_STEPS as f64 / self.fs;
        let omega = s.omega.abs();
        let tip = self.spec.tip_diameter;
        let u2 = 0.5 * omega * tip;
        let mach = u2 / self.a0;
        self.flow += (s.mdot.max(0.0) - self.flow) * (1.0 - (-dt / LEVEL_TIME).exp());
        let phi = self.flow / (self.rho0 * u2 * tip * tip).max(1e-9);
        let flow = (phi / REF_PHI).min(1.3);
        for w in &mut self.wander {
            w.step(&mut self.rng, 6.0, dt);
        }

        // Tones.
        let f1 = omega / TAU;
        self.dphase = TAU * f1 * (1.0 + 0.0012 * self.wander[4].value()) / self.fs;
        let level = TONE_LEVEL * SQRT_2 * tip / REF_TIP * mach.powf(2.5);
        // The unbalance does not need the flow, the blade tones mostly do.
        let with_flow = [0.6 + 0.4 * flow, 0.6 + 0.4 * flow, 0.2 + 0.8 * flow, 0.2 + 0.8 * flow];
        let orders = [1, 2, self.main, self.all];
        for k in 0..4 {
            // One blade row: a single blade tone.
            let used = k != 3 || self.main != self.all;
            let g = if used { TONES[k] * with_flow[k] * (1.0 + 0.25 * self.wander[k].value()).max(0.0) } else { 0.0 };
            self.amp[k].to(level * g * self.audible(f64::from(orders[k]) * f1));
        }

        // Rush of air.
        let near_surge = ((0.8 - flow) / 0.8).clamp(0.0, 1.0);
        self.rush_amp.to(RUSH_LEVEL * tip / REF_TIP * mach.powi(3) * flow * (1.0 + 1.5 * near_surge));
        self.rush.band(3500.0 * mach.max(0.2).sqrt(), 0.7, self.fs);

        // Flutter: a burst at each reversal, armed again once the flow is clearly forward.
        self.fast_flow += (s.mdot - self.fast_flow) * (1.0 - (-dt / 0.001).exp());
        let unit = self.rho0 * self.a0 * std::f64::consts::FRAC_PI_4 * self.spec.inducer_diameter.powi(2);
        if self.fast_flow > 0.01 * unit {
            self.armed = true;
        } else if self.armed && self.fast_flow < -0.005 * unit {
            self.armed = false;
            self.burst_age = 0.0;
            self.burst = FLUTTER_LEVEL * tip / REF_TIP * (s.pressure_ratio - 1.0).clamp(0.0, 2.0).powf(0.8);
        }
        let [attack, hold, decay] = BURST;
        let (target, time) = if self.burst_age < hold { (1.0, attack) } else { (0.0, decay) };
        self.env += (target - self.env) * (1.0 - (-dt / time).exp());
        self.burst_age += dt;
        // The hiss of the "t" is shorter than the breath behind it, whose pitch falls.
        self.flutter_amp[0].to(self.burst * self.env * 0.8);
        self.flutter_amp[1].to(self.burst * self.env * self.env * 0.45);
        self.flutter[0].band(500.0 + 1100.0 * self.env, 0.9, self.fs);
        self.flutter[1].band(3200.0, 0.7, self.fs);
    }

    /// One internal step: whistle and rush, then flutter, in Pa·m.
    pub(crate) fn step(&mut self, s: &TurboSample) -> (f64, f64) {
        if self.count == 0 {
            self.control(s);
        }
        self.count = (self.count + 1) % CONTROL_STEPS;
        self.phase += self.dphase;
        if self.phase >= TAU {
            self.phase -= TAU;
        }
        let (s1, c1) = self.phase.sin_cos();
        // sin(kφ) of the higher orders from powers of e^{iφ}.
        let power = |n: i32| {
            let (mut re, mut im) = (1.0, 0.0);
            let (mut br, mut bi) = (c1, s1);
            let mut n = n;
            while n > 0 {
                if n & 1 == 1 {
                    (re, im) = (re * br - im * bi, re * bi + im * br);
                }
                (br, bi) = (br * br - bi * bi, 2.0 * br * bi);
                n >>= 1;
            }
            im
        };
        let mut y = self.amp[0].next() * s1 + self.amp[1].next() * 2.0 * s1 * c1 + self.amp[2].next() * power(self.main) + self.amp[3].next() * power(self.all);
        let rush = self.rush_amp.next();
        let bursts = [self.flutter_amp[0].next(), self.flutter_amp[1].next()];
        let mut flutter = 0.0;
        if rush > 1e-6 || bursts[0] > 1e-6 {
            let n = self.rng.gauss();
            y += rush * self.rush.process_band(n);
            if bursts[0] > 1e-6 {
                flutter = bursts[0] * self.flutter[0].process_band(n) + bursts[1] * self.flutter[1].process_band(n);
            }
        }
        (y, flutter)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const FS: f64 = 96_000.0;

    fn voice(fs: f64) -> TurboVoice {
        let spec = TurboSource { blades: 12.0, tip_diameter: 0.06, inducer_diameter: 0.044, position: [0.0; 3] };
        TurboVoice::new(spec, fs, 343.0, 1.2, 1)
    }

    fn sample(rpm: f64, mdot: f64) -> TurboSample {
        TurboSample { omega: rpm * TAU / 60.0, mdot, pressure_ratio: 1.9 }
    }

    /// Rms of the component at `f` Hz of `x`, over a band of about 20 Hz (the speed wanders).
    fn tone(x: &[f64], f: f64) -> f64 {
        let (mut s, w) = (0.0, x.len() as f64 / FS);
        let n = (10.0 * w).ceil() as i32;
        for k in -n..=n {
            let f = f + f64::from(k) / w;
            let (re, im) = x.iter().enumerate().fold((0.0, 0.0), |(re, im), (i, v)| {
                let (s, c) = (TAU * f * i as f64 / FS).sin_cos();
                (re + v * c, im + v * s)
            });
            s += 2.0 * (re * re + im * im) / (x.len() as f64).powi(2);
        }
        s.sqrt()
    }

    #[test]
    fn whistle_is_heard_at_full_boost() {
        // The 12 blades give 23.8 kHz at 119 000 rpm: the whistle must come from the lower orders.
        let mut v = voice(FS);
        let s = sample(119_000.0, 0.14);
        let x: Vec<f64> = (0..30_000).map(|_| v.step(&s).0).skip(20_400).collect();
        let f1 = 119_000.0 / 60.0;
        let (t1, t6, t12, off) = (tone(&x, f1), tone(&x, 6.0 * f1), tone(&x, 12.0 * f1), tone(&x, 1.5 * f1));
        assert!(t1 > 0.03 && t1 > 5.0 * off, "order 1: {t1}, beside: {off}");
        assert!(t6 > 0.01, "main blades: {t6}");
        assert!(t12 < 0.05 * t1, "beyond hearing: {t12}");
    }

    #[test]
    fn whistle_does_not_jump_when_the_flow_stops() {
        let mut v = voice(FS);
        let rms = |x: &[f64]| (x.iter().map(|y| y * y).sum::<f64>() / x.len() as f64).sqrt();
        let before: Vec<f64> = (0..20_000).map(|_| v.step(&sample(119_000.0, 0.14)).0).skip(19_000).collect();
        let after: Vec<f64> = (0..1_000).map(|_| v.step(&sample(119_000.0, 0.0)).0).collect();
        assert!((0.7..1.4).contains(&(rms(&after) / rms(&before))));
        let step = before.iter().chain(&after).collect::<Vec<_>>().windows(2).map(|w| (w[1] - w[0]).abs()).fold(0.0, f64::max);
        // 12 kHz at 96 kHz moves by at most 0.77 of its amplitude per step.
        assert!(step < 0.8, "{step}");
    }

    #[test]
    fn one_burst_per_flow_reversal() {
        let mut v = voice(FS);
        // Surge at 10 Hz for 1 s, with a ripple around zero that must not start bursts of its own.
        let env: Vec<f64> = (0..96_000)
            .map(|i| {
                let t = i as f64 / FS;
                let m = 0.08 * (TAU * 10.0 * t).sin() + 0.002 * (TAU * 700.0 * t).sin();
                v.step(&sample(110_000.0, m));
                v.burst_age
            })
            .collect();
        let bursts = env.windows(2).filter(|w| w[1] < w[0]).count();
        assert_eq!(bursts, 10);
        // Forward flow: silent.
        let mut v = voice(FS);
        assert!((0..96_000).all(|_| v.step(&sample(110_000.0, 0.1)).1 == 0.0));
    }

    #[test]
    fn finite_and_deterministic_at_every_rate() {
        for fs in [20_000.0, 24_000.0, 48_000.0, 192_000.0] {
            let run = || {
                let mut v = voice(fs);
                (0..20_000).map(|i| v.step(&sample(f64::from(i) * 9.0, 0.1 - 1e-5 * f64::from(i)))).collect::<Vec<_>>()
            };
            let x = run();
            assert!(x.iter().all(|(a, b)| a.is_finite() && b.is_finite() && a.abs() < 10.0 && b.abs() < 100.0), "{fs}");
            assert_eq!(x, run());
        }
    }
}
