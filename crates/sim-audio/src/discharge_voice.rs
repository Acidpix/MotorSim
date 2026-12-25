//! Sound of a blow-off valve **[SE]**.
//!
//! The simulated valve is a quasi-static orifice without mass. With its short ducts it oscillates near 2 kHz
//! for the first 50 ms of a release, which used to give a screech of 128 dB at the driver's place. The
//! sound is therefore synthesised from the slow part of the simulated state:
//!
//! * the valve lift goes through an **acoustic valve** of its own, a damped mass and spring that bounces on
//!   its seat: a sharp but smooth attack, no chatter;
//! * the pressure behind it gives the velocity of the fully expanded jet, `u = √(2 c_p T (1 − Π^(−2/7)))`,
//!   which sets the level and the pitch: both fall as the charge pipe empties;
//! * three bands of noise: hiss of the slot, body, resonance of the outlet pipe (quarter wave).
//!
//! The levels, the exponent of the velocity, the bandwidths and the valve dynamics are **not physical**:
//! chosen against the levels of the other tracks, without a measured source. A recirculated discharge is
//! the same source, muffled, heard at the intake mouth.

use crate::dsp::{CONTROL_STEPS, Ramp, SplitMix64, Svf, Wander};
use crate::model::{DischargeSample, DischargeSource};
use sim_core::engine::ducts::Discharge;
use std::f64::consts::TAU;

/// Rms level at 1 m of a 28 mm valve wide open, jet at the speed of sound, Pa (not physical).
const LEVEL: f64 = 5.0;
/// Valve diameter the level is given for, m.
const REF_DIAMETER: f64 = 0.028;
/// Exponent of the jet velocity in the pressure amplitude.
const VELOCITY_EXPONENT: f64 = 2.3;
/// Shares of the hiss, the body and the pipe resonance.
const SHARES: [f64; 3] = [0.8, 0.55, 0.3];
/// Natural frequency, Hz, damping ratio and seat restitution of the acoustic valve.
const VALVE: (f64, f64, f64) = (45.0, 0.45, 0.35);
/// Cut-off, Hz, and gain of the recirculated discharge.
const MUFFLED: (f64, f64) = (1100.0, 0.9);
/// Specific heat of air, J/(kg·K).
const CP: f64 = 1005.0;

/// Voice of one blow-off valve; output in Pa·m (pressure at 1 m).
#[derive(Debug, Clone)]
pub(crate) struct DischargeVoice {
    spec: DischargeSource,
    fs: f64,
    a0: f64,
    ambient_p: f64,
    rng: SplitMix64,
    count: usize,
    /// Sums of the opening and of the pressure since the last control update: the simulated valve oscillates
    /// too fast to be read once per update.
    sums: (f64, f64),
    lift: f64,
    lift_rate: f64,
    pressure: f64,
    /// Share of the recirculated outlet, 0 to 1 (cross-fade when the type changes).
    recirculated: f64,
    amp: Ramp,
    wander: Wander,
    bands: [Svf; 3],
    muffler: Svf,
}

impl DischargeVoice {
    pub(crate) fn new(spec: DischargeSource, fs: f64, a0: f64, ambient_p: f64, seed: u64) -> Self {
        let mut bands = [Svf::default(); 3];
        // Quarter wave of the outlet pipe, closed by the valve, with its end correction.
        bands[2].band(a0 / (4.0 * (spec.outlet_length + 0.3 * spec.diameter)), 3.0, fs);
        let mut muffler = Svf::default();
        muffler.low(MUFFLED.0, 0.7, fs);
        Self {
            spec,
            fs,
            a0,
            ambient_p,
            rng: SplitMix64::new(seed),
            count: 0,
            sums: (0.0, 0.0),
            lift: 0.0,
            lift_rate: 0.0,
            pressure: ambient_p,
            recirculated: 0.0,
            amp: Ramp::default(),
            wander: Wander::default(),
            bands,
            muffler,
        }
    }

    /// Share of the recirculated outlet, 0 to 1.
    pub(crate) fn recirculated(&self) -> f64 {
        self.recirculated
    }

    fn control(&mut self, s: &DischargeSample) {
        let dt = CONTROL_STEPS as f64 / self.fs;
        let (opening, pressure) = std::mem::take(&mut self.sums);
        let (opening, pressure) = (opening / CONTROL_STEPS as f64, pressure / CONTROL_STEPS as f64);
        let (f, zeta, bounce) = VALVE;
        let w = TAU * f;
        // Implicit in the new state: stable at every rate.
        let target = opening.clamp(0.0, 1.0);
        self.lift_rate = (self.lift_rate + dt * w * w * (target - self.lift)) / (1.0 + 2.0 * zeta * w * dt + w * w * dt * dt);
        self.lift += dt * self.lift_rate;
        if self.lift < 0.0 {
            self.lift = 0.0;
            self.lift_rate *= -bounce;
        }
        self.pressure += (pressure - self.pressure) * (1.0 - (-dt / 0.004).exp());
        let to = f64::from(u8::from(s.kind == Discharge::Recirculated));
        self.recirculated += (to - self.recirculated) * (1.0 - (-dt / 0.02).exp());
        self.wander.step(&mut self.rng, 35.0, dt);

        let ratio = (self.pressure / self.ambient_p).max(1.0);
        let mach = (2.0 * CP * s.temperature.max(0.0) * (1.0 - ratio.powf(-2.0 / 7.0))).sqrt() / self.a0;
        let wobble = (1.0 + 0.18 * self.wander.value()).max(0.0);
        self.amp.to(LEVEL * self.spec.diameter / REF_DIAMETER * self.lift * mach.powf(VELOCITY_EXPONENT) * wobble);
        self.bands[0].band((7500.0 * mach.powf(0.8)).max(900.0), 0.6, self.fs);
        self.bands[1].band((2800.0 * mach.powf(0.6)).max(500.0), 0.7, self.fs);
    }

    /// One internal step: source at the valve's own mouth, then at the intake mouth, in Pa·m.
    pub(crate) fn step(&mut self, s: &DischargeSample) -> (f64, f64) {
        self.sums.0 += s.opening;
        self.sums.1 += s.pressure;
        self.count += 1;
        if self.count == CONTROL_STEPS {
            self.count = 0;
            self.control(s);
        }
        let amp = self.amp.next();
        if amp < 1e-6 {
            return (0.0, 0.0);
        }
        let n = self.rng.gauss();
        let mut y = 0.0;
        for (b, share) in self.bands.iter_mut().zip(SHARES) {
            y += share * b.process_band(n);
        }
        y *= amp;
        let r = self.recirculated;
        let muffled = if r > 1e-4 { r * MUFFLED.1 * self.muffler.process_low(y) } else { 0.0 };
        ((1.0 - r) * y, muffled)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const FS: f64 = 96_000.0;

    fn voice(fs: f64) -> DischargeVoice {
        DischargeVoice::new(DischargeSource { mouth: 0, diameter: 0.028, outlet_length: 0.06, intake: [0.0; 3] }, fs, 343.0, 101_325.0, 1)
    }

    fn sample(kind: Discharge, opening: f64, bar: f64) -> DischargeSample {
        DischargeSample { kind, opening, pressure: bar * 1e5, temperature: 330.0 }
    }

    /// Steady rms and mean frequency (from the mean square of the derivative), Hz.
    fn steady(kind: Discharge, bar: f64) -> (f64, f64) {
        let mut v = voice(FS);
        let s = sample(kind, 1.0, bar);
        let x: Vec<f64> = (0..60_000).map(|_| v.step(&s)).map(|(a, b)| a + b).skip(20_000).collect();
        let p = x.iter().map(|y| y * y).sum::<f64>();
        let d = x.windows(2).map(|w| (w[1] - w[0]).powi(2)).sum::<f64>();
        ((p / x.len() as f64).sqrt(), (d / p).sqrt() * FS / TAU)
    }

    #[test]
    fn silent_when_closed() {
        let mut v = voice(FS);
        assert!((0..50_000).all(|_| v.step(&sample(Discharge::Atmosphere, 0.0, 2.0)) == (0.0, 0.0)));
    }

    #[test]
    fn level_and_pitch_fall_with_the_pressure() {
        let (hard, mid, soft) = (steady(Discharge::Atmosphere, 1.9), steady(Discharge::Atmosphere, 1.4), steady(Discharge::Atmosphere, 1.1));
        assert!(hard.0 > 1.3 * mid.0 && mid.0 > 2.0 * soft.0, "{hard:?} {mid:?} {soft:?}");
        assert!(hard.1 > mid.1 && mid.1 > 1.2 * soft.1, "{hard:?} {mid:?} {soft:?}");
    }

    #[test]
    fn recirculated_is_duller_and_quieter() {
        let (open, back) = (steady(Discharge::Atmosphere, 1.8), steady(Discharge::Recirculated, 1.8));
        assert!(back.0 < 0.5 * open.0 && back.0 > 0.1 * open.0, "{open:?} {back:?}");
        assert!(back.1 < 0.5 * open.1, "{open:?} {back:?}");
    }

    #[test]
    fn valve_chatter_is_not_heard() {
        // The simulated valve slamming at 2 kHz gives nearly the lift of a valve held half open.
        let mut v = voice(FS);
        let mut lift = Vec::new();
        for i in 0..40_000 {
            v.step(&sample(Discharge::Atmosphere, f64::from(u8::from((i / 24) % 2 == 0)), 1.8));
            lift.push(v.lift);
        }
        assert!(lift[20_000..].iter().all(|l| (l - 0.5).abs() < 0.05));
    }

    #[test]
    fn finite_and_deterministic_at_every_rate() {
        for fs in [20_000.0, 24_000.0, 48_000.0, 192_000.0] {
            let run = || {
                let mut v = voice(fs);
                (0..30_000u32).map(|i| v.step(&sample(if i < 20_000 { Discharge::Atmosphere } else { Discharge::Recirculated }, f64::from((i / 5_000) % 2), 2.5))).collect::<Vec<_>>()
            };
            let x = run();
            assert!(x.iter().all(|(a, b)| a.abs() < 100.0 && b.abs() < 100.0), "{fs}");
            assert_eq!(x, run());
        }
    }
}
