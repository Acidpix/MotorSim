//! Engine coolant: properties, thermostat and radiator (architecture §6.3).
//!
//! All temperatures are in kelvin and all rates in SI units.

/// Coolant fluid.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CoolantKind {
    /// 50 % (volume) water / ethylene glycol, the usual automotive mixture.
    Glycol50,
    /// Pure water (no antifreeze).
    Water,
}

/// Thermophysical properties of a coolant at one temperature.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CoolantProperties {
    /// Density ρ, kg/m³.
    pub density: f64,
    /// Specific heat c_p, J/(kg·K).
    pub specific_heat: f64,
    /// Thermal conductivity k, W/(m·K).
    pub conductivity: f64,
    /// Dynamic viscosity μ, Pa·s.
    pub viscosity: f64,
}

/// Tabulated property points: (T in °C, ρ, c_p, k, μ).
type PropertyRow = (f64, f64, f64, f64, f64);

/// 50 % by volume (52.7 % by mass) of ethylene glycol in water: Melinder, *Properties of Secondary Working Fluids for
/// Indirect Systems*, IIR, 2010, as evaluated by CoolProp 8.1 (`INCOMP::MEG[0.527]`). The viscosity agrees within 7 %
/// with the table of the Engineering ToolBox (6.5 mPa·s at 4.4 °C, 0.95 at 71 °C, 0.70 at 93 °C). Interpolated linearly,
/// clamped outside the table.
const GLYCOL50_TABLE: [PropertyRow; 6] = [
    (0.0, 1078.3, 3140.0, 0.368, 8.64e-3),
    (20.0, 1068.3, 3256.0, 0.380, 3.98e-3),
    (40.0, 1056.6, 3362.0, 0.392, 2.26e-3),
    (60.0, 1043.4, 3457.0, 0.403, 1.47e-3),
    (80.0, 1029.2, 3538.0, 0.414, 1.03e-3),
    (100.0, 1014.3, 3605.0, 0.425, 0.724e-3),
];

/// Saturated liquid water at 1 atm, Incropera et al. 2011, Table A.6; within 1 % of the
/// reference equations of state (IAPWS, evaluated by CoolProp 8.1).
const WATER_TABLE: [PropertyRow; 5] = [
    (0.0, 999.8, 4217.0, 0.561, 1.79e-3),
    (20.0, 998.2, 4182.0, 0.598, 1.00e-3),
    (50.0, 988.0, 4181.0, 0.644, 0.547e-3),
    (80.0, 971.8, 4197.0, 0.670, 0.355e-3),
    (100.0, 958.4, 4216.0, 0.679, 0.282e-3),
];

impl CoolantProperties {
    /// Properties of `kind` at temperature `t` (K), linearly interpolated in the tables and clamped
    /// to their range (0 °C to 100 °C). Above 100 °C the water values are not pressurised
    /// properties; the cooling-system cap pressure is not modelled [S].
    pub fn at(kind: CoolantKind, t: f64) -> Self {
        let table: &[PropertyRow] = match kind {
            CoolantKind::Glycol50 => &GLYCOL50_TABLE,
            CoolantKind::Water => &WATER_TABLE,
        };
        let tc = (t - 273.15).clamp(table[0].0, table[table.len() - 1].0);
        let mut i = 0;
        while i + 2 < table.len() && tc > table[i + 1].0 {
            i += 1;
        }
        let (t0, r0, c0, k0, m0) = table[i];
        let (t1, r1, c1, k1, m1) = table[i + 1];
        let w = (tc - t0) / (t1 - t0);
        let lerp = |a: f64, b: f64| a + w * (b - a);
        Self {
            density: lerp(r0, r1),
            specific_heat: lerp(c0, c1),
            conductivity: lerp(k0, k1),
            viscosity: lerp(m0, m1),
        }
    }
}

/// Wax-type thermostat with a linear opening law and a first-order response lag [SE]
/// (architecture §6.3).
///
/// Target opening: 0 below `t_open`, 1 above `t_open + delta_full`, linear in between. The actual
/// opening follows the target with a first-order lag of time constant `time_constant`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Thermostat {
    /// Temperature where the valve starts to open, K. Typical 88 °C (361.15 K) for the spec in
    /// `EngineWallsSpec::typical`, typical range 82–92 °C [S].
    pub t_open: f64,
    /// Temperature span from start to full opening, K. Typical 10–15 K [S].
    pub delta_full: f64,
    /// First-order response time constant, s. Typical 10–30 s for a wax element [S].
    pub time_constant: f64,
    /// Fraction of the pump flow that bypasses the radiator even when the valve is fully open (-).
    /// Typical 0.0–0.1 [S].
    pub bypass_fraction: f64,
    /// Current opening, 0 (closed) to 1 (fully open) (-).
    pub opening: f64,
}

impl Thermostat {
    /// Updates the opening for coolant temperature `t_coolant` (K) over `dt` (s) and returns the
    /// fraction of the pump flow that goes through the radiator, `opening · (1 − bypass_fraction)`.
    pub fn update(&mut self, t_coolant: f64, dt: f64) -> f64 {
        let target = if self.delta_full > 0.0 {
            ((t_coolant - self.t_open) / self.delta_full).clamp(0.0, 1.0)
        } else if t_coolant >= self.t_open {
            1.0
        } else {
            0.0
        };
        if self.time_constant > 0.0 {
            let alpha = 1.0 - (-dt / self.time_constant).exp();
            self.opening += (target - self.opening) * alpha;
        } else {
            self.opening = target;
        }
        self.opening = self.opening.clamp(0.0, 1.0);
        self.opening * (1.0 - self.bypass_fraction)
    }
}

/// Crossflow radiator, both fluids unmixed, ε-NTU method (Incropera 2011, §11.4, Table 11.3).
///
/// The UA value and the air capacity rate are given at full air flow and scaled by the air-flow
/// factor supplied by the caller (fan plus ram air, 1 = full flow).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Radiator {
    /// Overall conductance UA at full air flow, W/K. Typical passenger-car radiator 1.5–4 kW/K [S].
    pub ua_full: f64,
    /// Air capacity rate ṁ_air c_p at full air flow, W/K. Typical 15–30 kW/K at road speed [S].
    pub c_air_full: f64,
}

impl Radiator {
    /// Effective heat-removal conductance from the coolant leg to the ambient air, W/K.
    ///
    /// `coolant_leg_capacity` is ṁ_radiator·c_p of the coolant that flows through the radiator (W/K,
    /// already multiplied by the thermostat fraction) and `air_factor` ∈ [0, 1] scales both UA and
    /// the air capacity rate. Returns ε·C_min, so that Q = G (T_coolant,in − T_air,in).
    pub fn conductance(&self, coolant_leg_capacity: f64, air_factor: f64) -> f64 {
        let ua = self.ua_full * air_factor;
        let c_air = self.c_air_full * air_factor;
        if coolant_leg_capacity <= 0.0 || ua <= 0.0 || c_air <= 0.0 {
            return 0.0;
        }
        let c_min = coolant_leg_capacity.min(c_air);
        let c_max = coolant_leg_capacity.max(c_air);
        let ntu = ua / c_min;
        let cr = c_min / c_max;
        effectiveness_crossflow_unmixed(ntu, cr) * c_min
    }
}

/// Effectiveness of a crossflow heat exchanger with both fluids unmixed (Incropera 2011, Table 11.3):
/// ε = 1 − exp[(1/C_r) NTU^0.22 (exp(−C_r NTU^0.78) − 1)]. Limit C_r → 0: ε = 1 − e^(−NTU).
///
/// `ntu` = UA/C_min ≥ 0, `cr` = C_min/C_max ∈ [0, 1]. Returns ε ∈ [0, 1] (-).
pub fn effectiveness_crossflow_unmixed(ntu: f64, cr: f64) -> f64 {
    if ntu <= 0.0 {
        return 0.0;
    }
    if cr < 1e-9 {
        return 1.0 - (-ntu).exp();
    }
    1.0 - ((ntu.powf(0.22) / cr) * ((-cr * ntu.powf(0.78)).exp() - 1.0)).exp()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn thermostat() -> Thermostat {
        Thermostat { t_open: 361.15, delta_full: 12.0, time_constant: 20.0, bypass_fraction: 0.0, opening: 0.0 }
    }

    #[test]
    fn thermostat_limits() {
        let mut th = thermostat();
        // Far below the opening temperature: stays closed.
        for _ in 0..1000 {
            assert_eq!(th.update(340.0, 1.0), 0.0);
        }
        // Far above full opening: fully open after a long time.
        for _ in 0..1000 {
            th.update(400.0, 1.0);
        }
        assert!((th.opening - 1.0).abs() < 1e-12);
    }

    #[test]
    fn thermostat_lag_is_first_order() {
        let mut th = thermostat();
        // Target 1 (well above full opening). After one time constant the state is 1 − e⁻¹.
        th.update(400.0, 20.0);
        assert!((th.opening - (1.0 - (-1.0_f64).exp())).abs() < 1e-12, "opening {}", th.opening);
    }

    #[test]
    fn thermostat_linear_ramp_and_bypass() {
        let mut th = Thermostat { time_constant: 0.0, bypass_fraction: 0.1, ..thermostat() };
        // Midway between t_open and t_open + delta: opening 0.5, radiator fraction 0.45.
        let f = th.update(361.15 + 6.0, 1.0);
        assert!((f - 0.45).abs() < 1e-12, "fraction {f}");
    }

    #[test]
    fn crossflow_effectiveness_limit_cr_zero() {
        for ntu in [0.1, 0.5, 1.0, 3.0] {
            let e = effectiveness_crossflow_unmixed(ntu, 0.0);
            assert!((e - (1.0 - (-ntu).exp())).abs() < 1e-12);
        }
        // Small Cr should approach the Cr = 0 limit continuously.
        let e0 = effectiveness_crossflow_unmixed(1.0, 0.0);
        let e1 = effectiveness_crossflow_unmixed(1.0, 1e-6);
        assert!((e0 - e1).abs() < 1e-5);
    }

    #[test]
    fn crossflow_effectiveness_hand_value() {
        // NTU = 1, Cr = 0.5: ε = 1 − exp(2 (e^−0.5 − 1)) = 0.5448
        let e = effectiveness_crossflow_unmixed(1.0, 0.5);
        assert!((e - 0.5448).abs() < 1e-4, "eps {e}");
    }

    #[test]
    fn radiator_conductance_scales_with_air_and_flow() {
        let rad = Radiator { ua_full: 2000.0, c_air_full: 25_000.0 };
        assert_eq!(rad.conductance(0.0, 1.0), 0.0);
        let full = rad.conductance(3300.0, 1.0);
        let half_air = rad.conductance(3300.0, 0.5);
        assert!(full > half_air && half_air > 0.0);
        // Cannot exceed the capacity rate of the leg.
        assert!(full < 3300.0);
    }

    #[test]
    fn coolant_properties_are_interpolated_and_clamped() {
        let p20 = CoolantProperties::at(CoolantKind::Water, 293.15);
        assert!((p20.specific_heat - 4182.0).abs() < 1e-9);
        let hot = CoolantProperties::at(CoolantKind::Glycol50, 500.0);
        assert!((hot.density - 1014.3).abs() < 1e-9); // clamped to the 100 °C row
        let mid = CoolantProperties::at(CoolantKind::Glycol50, 273.15 + 35.0);
        assert!(mid.density < 1068.3 && mid.density > 1056.6);
        // Measured viscosity of the 50 % mixture: 6.5 mPa·s at 4.4 °C (chord of a convex curve: a little above).
        let cold = CoolantProperties::at(CoolantKind::Glycol50, 273.15 + 4.4);
        assert!((6.5e-3..8.0e-3).contains(&cold.viscosity), "{}", cold.viscosity);
    }
}
