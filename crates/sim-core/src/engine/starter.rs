//! Electric starter motor with battery and overrunning clutch (architecture §23.6).
//!
//! Permanent-magnet DC motor **[SE]**: with torque constant `k`, armature + cable + battery internal
//! resistance `R` and battery open-circuit voltage `U₀`,
//!
//! - current `I = (U₀ − k·ω_m)/R`, motor torque `T_m = k·I`, battery terminal voltage `U₀ − R_b·I`;
//! - hence the linear torque–speed line `T_m = T_stall·(1 − ω_m/ω_free)` with `ω_free = U₀/k` and
//!   `T_stall = k·U₀/R` (Hughes, *Electric Motors and Drives*, 3rd ed., §3.4).
//!
//! The pinion drives the flywheel ring through the reduction `ratio = ω_m/ω_crank`. The overrunning
//! (Bendix/sprag) clutch transmits torque only while the motor drives the crank: once the engine fires
//! and runs faster than `ω_free/ratio`, the starter freewheels **[S]** (no drag). Inertia of the starter
//! armature is neglected **[S]**.
//!
//! The parameters are given at the crankshaft: free cranking speed (the "starter speed" setting) and
//! stall torque. A weak battery is modelled by a lower `U₀`: both the free speed and the stall torque
//! scale with it (`ω_free ∝ U₀`, `T_stall ∝ U₀`).

/// Starter motor and battery, parameters referred to the crankshaft.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Starter {
    /// No-load cranking speed at the crankshaft with the nominal battery voltage, rad/s.
    pub free_speed: f64,
    /// Stall torque at the crankshaft with the nominal battery voltage, N·m.
    pub stall_torque: f64,
    /// Nominal battery open-circuit voltage, V (12.6–12.8 V for a charged 12 V lead-acid battery).
    pub nominal_voltage: f64,
    /// Actual battery open-circuit voltage (state of charge, temperature), V.
    pub battery_voltage: f64,
    /// Share of the total circuit resistance that is inside the battery (sets the terminal-voltage
    /// sag), 0..1.
    pub battery_resistance_share: f64,
    /// Starter button pressed.
    pub engaged: bool,
}

impl Default for Starter {
    /// Typical motorcycle starter for a 500 cc single: ~450 rpm free at the crank and 60 N·m stall
    /// torque at the crank (order of magnitude: 0.5–0.7 kW starter, reduction ~25; cranking speeds of
    /// 200–300 rpm under compression are usual, Heywood 1988 §7.x / manufacturer data, to verify).
    fn default() -> Self {
        Starter {
            free_speed: 450.0 * std::f64::consts::TAU / 60.0,
            stall_torque: 60.0,
            nominal_voltage: 12.7,
            battery_voltage: 12.7,
            battery_resistance_share: 0.4,
            engaged: false,
        }
    }
}

impl Starter {
    /// Free speed with the actual battery voltage, rad/s.
    pub fn actual_free_speed(&self) -> f64 {
        self.free_speed * self.battery_voltage / self.nominal_voltage
    }

    /// Torque applied to the crank at crank speed `omega`, N·m (0 when released or overrunning).
    pub fn torque(&self, omega: f64) -> f64 {
        if !self.engaged {
            return 0.0;
        }
        let u = self.battery_voltage / self.nominal_voltage;
        let (t_stall, w_free) = (self.stall_torque * u, self.free_speed * u);
        if w_free <= 0.0 {
            return 0.0;
        }
        (t_stall * (1.0 - omega / w_free)).max(0.0)
    }

    /// Battery terminal voltage while cranking at `omega`, V.
    pub fn terminal_voltage(&self, omega: f64) -> f64 {
        if !self.engaged {
            return self.battery_voltage;
        }
        // I·R = U₀·(1 − ω/ω_free) (motor current times total resistance); the battery takes its share.
        let w_free = self.actual_free_speed();
        let drop = if w_free > 0.0 { self.battery_voltage * (1.0 - omega / w_free).max(0.0) } else { 0.0 };
        self.battery_voltage - self.battery_resistance_share * drop
    }
}

/// Automatic (centrifugal) decompressor: lifts one exhaust valve slightly during the compression
/// stroke while the engine turns slowly, so that the starter can pass the compression of a large
/// single-cylinder engine **[S]** (lift profile: flat top with sinusoidal ramps over the first and last
/// fifth of the window).
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Decompressor {
    /// Enabled.
    pub enabled: bool,
    /// Peak lift, m.
    pub lift: f64,
    /// Start of the lift window, rad relative to firing TDC (negative: before TDC).
    pub start: f64,
    /// End of the lift window, rad relative to firing TDC.
    pub end: f64,
    /// Crank speed above which the flyweights retract the cam, rad/s.
    pub cut_out_speed: f64,
}

impl Default for Decompressor {
    /// Disabled; when enabled, typical values: 0.3 mm lift between 150° and 15° BTDC, cut-out at
    /// 800 rpm (order of magnitude of motorcycle automatic decompressors, to verify).
    fn default() -> Self {
        Decompressor {
            enabled: false,
            lift: 0.3e-3,
            start: (-150f64).to_radians(),
            end: (-15f64).to_radians(),
            cut_out_speed: 800.0 * std::f64::consts::TAU / 60.0,
        }
    }
}

impl Decompressor {
    /// Extra lift at crank angle `angle_atdc` (rad in (−2π, 2π]) and speed `omega`, m.
    pub fn lift_at(&self, angle_atdc: f64, omega: f64) -> f64 {
        if !self.enabled || omega.abs() >= self.cut_out_speed || angle_atdc <= self.start || angle_atdc >= self.end {
            return 0.0;
        }
        let x = (angle_atdc - self.start) / (self.end - self.start);
        let ramp = (x.min(1.0 - x) / 0.2).min(1.0);
        self.lift * (0.5 * std::f64::consts::PI * ramp).sin()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn linear_torque_speed_line_and_freewheel() {
        let mut s = Starter { engaged: true, ..Starter::default() };
        assert!((s.torque(0.0) - 60.0).abs() < 1e-12);
        assert!(s.torque(s.free_speed * 0.5) > 29.9 && s.torque(s.free_speed * 0.5) < 30.1);
        assert_eq!(s.torque(s.free_speed * 2.0), 0.0); // engine running: overrunning clutch
        s.battery_voltage = 10.0;
        assert!(s.torque(0.0) < 60.0 && s.actual_free_speed() < s.free_speed);
        assert!(s.terminal_voltage(0.0) < 10.0);
        s.engaged = false;
        assert_eq!(s.torque(0.0), 0.0);
    }
}
