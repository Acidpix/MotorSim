//! Explicit SI quantity types.
//!
//! Every physical quantity crossing a public API is wrapped in a `#[repr(transparent)]` newtype holding
//! its value in **SI base units**. Only dimensionally consistent operations are implemented: same-type
//! addition/subtraction, scaling by a dimensionless `f64`, and the ratio of two equal quantities (which
//! yields `f64`). Hot inner loops may unwrap to raw `f64` with `.si()`; such code must document that the
//! numbers are SI.
//!
//! Human-readable constructors (`Pressure::from_bar`, `Angle::from_deg`, ...) and a unit-string parser
//! ([`parse_quantity`]) are provided for presets, where a bare number for a dimensional quantity is refused.

use crate::{t, tf};
use serde::{Deserialize, Serialize};
use std::ops::{Add, AddAssign, Div, Mul, Neg, Sub, SubAssign};

/// `x` modulo `m > 0`, in `[0, m)`: `f64::rem_euclid` to the round-off of `x`, without the slow `fmod` of the
/// C library (it is called for every valve at every step).
#[inline]
pub fn wrap(x: f64, m: f64) -> f64 {
    let r = x - m * (x / m).floor();
    if r < 0.0 {
        0.0
    } else if r >= m {
        r - m
    } else {
        r
    }
}

macro_rules! quantity {
    ($(#[$doc:meta])* $name:ident, $unit:literal) => {
        $(#[$doc])*
        #[doc = concat!("\n\nSI unit: ", $unit, ".")]
        #[derive(Debug, Clone, Copy, PartialEq, PartialOrd, Default, Serialize, Deserialize)]
        #[repr(transparent)]
        #[serde(transparent)]
        pub struct $name(pub f64);

        impl $name {
            /// SI unit symbol of this quantity.
            pub const UNIT: &'static str = $unit;
            /// Zero value.
            pub const ZERO: Self = Self(0.0);
            /// Builds the quantity from a value already expressed in SI units.
            #[inline]
            pub const fn new(si: f64) -> Self { Self(si) }
            /// Raw value in SI units.
            #[inline]
            pub const fn si(self) -> f64 { self.0 }
            /// Absolute value.
            #[inline]
            pub fn abs(self) -> Self { Self(self.0.abs()) }
            /// Smaller of two values.
            #[inline]
            pub fn min(self, o: Self) -> Self { Self(self.0.min(o.0)) }
            /// Larger of two values.
            #[inline]
            pub fn max(self, o: Self) -> Self { Self(self.0.max(o.0)) }
        }
        impl Add for $name { type Output = Self; #[inline] fn add(self, o: Self) -> Self { Self(self.0 + o.0) } }
        impl Sub for $name { type Output = Self; #[inline] fn sub(self, o: Self) -> Self { Self(self.0 - o.0) } }
        impl AddAssign for $name { #[inline] fn add_assign(&mut self, o: Self) { self.0 += o.0 } }
        impl SubAssign for $name { #[inline] fn sub_assign(&mut self, o: Self) { self.0 -= o.0 } }
        impl Neg for $name { type Output = Self; #[inline] fn neg(self) -> Self { Self(-self.0) } }
        impl Mul<f64> for $name { type Output = Self; #[inline] fn mul(self, k: f64) -> Self { Self(self.0 * k) } }
        impl Mul<$name> for f64 { type Output = $name; #[inline] fn mul(self, q: $name) -> $name { $name(self * q.0) } }
        impl Div<f64> for $name { type Output = Self; #[inline] fn div(self, k: f64) -> Self { Self(self.0 / k) } }
        impl Div for $name { type Output = f64; #[inline] fn div(self, o: Self) -> f64 { self.0 / o.0 } }
    };
}

quantity!(/// Absolute pressure.
    Pressure, "Pa");
quantity!(/// Absolute (thermodynamic) temperature.
    Temperature, "K");
quantity!(/// Temperature difference.
    TemperatureDiff, "K");
quantity!(/// Mass.
    Mass, "kg");
quantity!(/// Mass flow rate.
    MassFlow, "kg/s");
quantity!(/// Length.
    Length, "m");
quantity!(/// Area.
    Area, "m^2");
quantity!(/// Volume.
    Volume, "m^3");
quantity!(/// Plane angle (crank angle, valve timing...).
    Angle, "rad");
quantity!(/// Angular velocity.
    AngularVelocity, "rad/s");
quantity!(/// Time interval.
    Time, "s");
quantity!(/// Velocity.
    Velocity, "m/s");
quantity!(/// Energy or heat.
    Energy, "J");
quantity!(/// Power or heat flow rate.
    Power, "W");
quantity!(/// Torque.
    Torque, "N*m");
quantity!(/// Force.
    Force, "N");
quantity!(/// Density.
    Density, "kg/m^3");
quantity!(/// Moment of inertia.
    Inertia, "kg*m^2");
quantity!(/// Convective heat transfer coefficient.
    HeatTransferCoeff, "W/(m^2*K)");
quantity!(/// Thermal conductance (heat flow per kelvin).
    ThermalConductance, "W/K");
quantity!(/// Heat capacity of a body (energy per kelvin).
    HeatCapacity, "J/K");
quantity!(/// Thermal conductivity of a material.
    ThermalConductivity, "W/(m*K)");
quantity!(/// Specific heat capacity.
    SpecificHeat, "J/(kg*K)");
quantity!(/// Specific energy (enthalpy, internal energy, heating value).
    SpecificEnergy, "J/kg");

/// Standard atmosphere (ISO 2533), Pa.
pub const P_STD: Pressure = Pressure(101_325.0);
/// 0 degC in kelvin (definition of the Celsius scale).
pub const ZERO_CELSIUS_K: f64 = 273.15;

impl Pressure {
    /// From bar (1 bar = 1e5 Pa, exact).
    pub fn from_bar(v: f64) -> Self { Self(v * 1e5) }
    /// From kPa.
    pub fn from_kpa(v: f64) -> Self { Self(v * 1e3) }
    /// From standard atmospheres.
    pub fn from_atm(v: f64) -> Self { Self(v * P_STD.0) }
    /// Value in bar.
    pub fn bar(self) -> f64 { self.0 * 1e-5 }
    /// Value in kPa.
    pub fn kpa(self) -> f64 { self.0 * 1e-3 }
    /// Value in standard atmospheres.
    pub fn atm(self) -> f64 { self.0 / P_STD.0 }
}
impl Temperature {
    /// From degrees Celsius.
    pub fn from_celsius(c: f64) -> Self { Self(c + ZERO_CELSIUS_K) }
    /// Value in degrees Celsius.
    pub fn celsius(self) -> f64 { self.0 - ZERO_CELSIUS_K }
}
impl Temperature {
    /// Difference between two temperatures.
    #[inline]
    pub fn diff(self, o: Self) -> TemperatureDiff { TemperatureDiff(self.0 - o.0) }
}
impl Add<TemperatureDiff> for Temperature {
    type Output = Temperature;
    #[inline]
    fn add(self, d: TemperatureDiff) -> Temperature { Temperature(self.0 + d.0) }
}
impl Length {
    /// From millimetres.
    pub fn from_mm(v: f64) -> Self { Self(v * 1e-3) }
    /// Value in millimetres.
    pub fn mm(self) -> f64 { self.0 * 1e3 }
}
impl Volume {
    /// From cubic centimetres.
    pub fn from_cc(v: f64) -> Self { Self(v * 1e-6) }
    /// Value in cubic centimetres.
    pub fn cc(self) -> f64 { self.0 * 1e6 }
}
impl Angle {
    /// From degrees.
    pub fn from_deg(v: f64) -> Self { Self(v.to_radians()) }
    /// Value in degrees.
    pub fn deg(self) -> f64 { self.0.to_degrees() }
}
impl AngularVelocity {
    /// From revolutions per minute.
    pub fn from_rpm(v: f64) -> Self { Self(v * std::f64::consts::TAU / 60.0) }
    /// Value in revolutions per minute.
    pub fn rpm(self) -> f64 { self.0 * 60.0 / std::f64::consts::TAU }
}
impl Mass {
    /// From grams.
    pub fn from_g(v: f64) -> Self { Self(v * 1e-3) }
}
impl Power {
    /// Value in kilowatts.
    pub fn kw(self) -> f64 { self.0 * 1e-3 }
}

/// Error returned by [`parse_quantity`].
#[derive(Debug, thiserror::Error, PartialEq)]
pub enum UnitError {
    /// The string has no unit, or the number could not be parsed.
    #[error("{}", tf!("invalid quantity '{q}': expected '<number> <unit>', e.g. '86 mm'", q = .0))]
    Malformed(String),
    /// The unit exists but does not match the expected dimension.
    #[error("{}", tf!("unit '{unit}' is not valid for a {expected} (accepted: {accepted})", unit = .unit, expected = .expected, accepted = .accepted))]
    WrongUnit {
        /// The unit found.
        unit: String,
        /// Name of the expected dimension.
        expected: &'static str,
        /// Accepted units.
        accepted: String,
    },
}

/// Physical dimension expected when parsing a preset value.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Dim {
    /// Length.
    Length,
    /// Area.
    Area,
    /// Volume.
    Volume,
    /// Pressure.
    Pressure,
    /// Absolute temperature.
    Temperature,
    /// Angle.
    Angle,
    /// Angular velocity.
    AngularVelocity,
    /// Mass.
    Mass,
    /// Time.
    Time,
    /// Moment of inertia.
    Inertia,
    /// Velocity.
    Velocity,
    /// Heat transfer coefficient.
    HeatTransferCoeff,
    /// Thermal conductance.
    ThermalConductance,
    /// Thermal conductivity.
    ThermalConductivity,
    /// Electric potential.
    Voltage,
    /// Specific energy.
    SpecificEnergy,
    /// Torque.
    Torque,
    /// Power.
    Power,
    /// Mass flow rate.
    MassFlow,
    /// Volume flow rate.
    VolumeFlow,
    /// Static airflow resistivity of a porous material.
    FlowResistivity,
    /// Dimensionless ratio (accepts "", "-" or "%").
    Ratio,
}

impl Dim {
    fn name(self) -> &'static str {
        match self {
            Dim::Length => t!("length"),
            Dim::Area => t!("area"),
            Dim::Volume => t!("volume"),
            Dim::Pressure => t!("pressure"),
            Dim::Temperature => t!("temperature"),
            Dim::Angle => t!("angle"),
            Dim::AngularVelocity => t!("angular velocity"),
            Dim::Mass => t!("mass"),
            Dim::Time => t!("time"),
            Dim::Inertia => t!("moment of inertia"),
            Dim::Velocity => t!("velocity"),
            Dim::HeatTransferCoeff => t!("heat transfer coefficient"),
            Dim::ThermalConductance => t!("thermal conductance"),
            Dim::ThermalConductivity => t!("thermal conductivity"),
            Dim::Voltage => t!("voltage"),
            Dim::SpecificEnergy => t!("specific energy"),
            Dim::Torque => t!("torque"),
            Dim::Power => t!("power"),
            Dim::MassFlow => t!("mass flow"),
            Dim::VolumeFlow => t!("volume flow"),
            Dim::FlowResistivity => t!("flow resistivity"),
            Dim::Ratio => t!("ratio"),
        }
    }

    /// Accepted units as (symbol, factor to SI, offset added after scaling).
    fn units(self) -> &'static [(&'static str, f64, f64)] {
        match self {
            Dim::Length => &[("m", 1.0, 0.0), ("cm", 1e-2, 0.0), ("mm", 1e-3, 0.0)],
            Dim::Area => &[("m2", 1.0, 0.0), ("cm2", 1e-4, 0.0), ("mm2", 1e-6, 0.0)],
            Dim::Volume => &[("m3", 1.0, 0.0), ("l", 1e-3, 0.0), ("L", 1e-3, 0.0), ("cc", 1e-6, 0.0), ("cm3", 1e-6, 0.0)],
            Dim::Pressure => &[("Pa", 1.0, 0.0), ("kPa", 1e3, 0.0), ("MPa", 1e6, 0.0), ("bar", 1e5, 0.0), ("atm", 101_325.0, 0.0)],
            Dim::Temperature => &[("K", 1.0, 0.0), ("degC", 1.0, ZERO_CELSIUS_K), ("C", 1.0, ZERO_CELSIUS_K)],
            Dim::Angle => &[("rad", 1.0, 0.0), ("deg", std::f64::consts::PI / 180.0, 0.0)],
            Dim::AngularVelocity => &[("rad/s", 1.0, 0.0), ("rpm", std::f64::consts::TAU / 60.0, 0.0)],
            Dim::Mass => &[("kg", 1.0, 0.0), ("g", 1e-3, 0.0)],
            Dim::Time => &[("s", 1.0, 0.0), ("ms", 1e-3, 0.0), ("us", 1e-6, 0.0), ("min", 60.0, 0.0)],
            Dim::Inertia => &[("kg*m2", 1.0, 0.0), ("kg*cm2", 1e-4, 0.0)],
            Dim::Velocity => &[("m/s", 1.0, 0.0), ("km/h", 1.0 / 3.6, 0.0)],
            Dim::HeatTransferCoeff => &[("W/m2K", 1.0, 0.0)],
            Dim::ThermalConductance => &[("W/K", 1.0, 0.0)],
            Dim::ThermalConductivity => &[("W/mK", 1.0, 0.0)],
            Dim::Voltage => &[("V", 1.0, 0.0)],
            Dim::SpecificEnergy => &[("J/kg", 1.0, 0.0), ("kJ/kg", 1e3, 0.0), ("MJ/kg", 1e6, 0.0)],
            Dim::Torque => &[("N*m", 1.0, 0.0), ("Nm", 1.0, 0.0)],
            Dim::Power => &[("W", 1.0, 0.0), ("kW", 1e3, 0.0)],
            Dim::MassFlow => &[("kg/s", 1.0, 0.0), ("g/s", 1e-3, 0.0), ("kg/h", 1.0 / 3600.0, 0.0)],
            Dim::VolumeFlow => &[("m3/s", 1.0, 0.0), ("cc/min", 1e-6 / 60.0, 0.0), ("L/h", 1e-3 / 3600.0, 0.0)],
            Dim::FlowResistivity => &[("Pa*s/m2", 1.0, 0.0), ("kPa*s/m2", 1e3, 0.0)],
            Dim::Ratio => &[("", 1.0, 0.0), ("-", 1.0, 0.0), ("%", 1e-2, 0.0)],
        }
    }
}

/// Parses `"<number> <unit>"` into an SI value of the expected dimension.
///
/// ```
/// use sim_core::units::{parse_quantity, Dim};
/// assert!((parse_quantity("86 mm", Dim::Length).unwrap() - 0.086).abs() < 1e-15);
/// assert!(parse_quantity("86", Dim::Length).is_err());
/// ```
pub fn parse_quantity(s: &str, dim: Dim) -> Result<f64, UnitError> {
    let t = s.trim();
    let split = t
        .find(|c: char| !(c.is_ascii_digit() || matches!(c, '.' | '-' | '+' | 'e' | 'E')))
        .unwrap_or(t.len());
    // Guard against a unit that starts with 'e'/'E' being eaten by the number: re-split on whitespace.
    let (num, unit) = match t.split_once(char::is_whitespace) {
        Some((n, u)) => (n.trim(), u.trim()),
        None => (t[..split].trim(), t[split..].trim()),
    };
    let value: f64 = num.parse().map_err(|_| UnitError::Malformed(s.to_string()))?;
    if unit.is_empty() && dim != Dim::Ratio {
        return Err(UnitError::Malformed(s.to_string()));
    }
    for &(sym, k, off) in dim.units() {
        if sym == unit {
            return Ok(value * k + off);
        }
    }
    Err(UnitError::WrongUnit {
        unit: unit.to_string(),
        expected: dim.name(),
        accepted: dim.units().iter().map(|u| u.0).filter(|u| !u.is_empty()).collect::<Vec<_>>().join(", "),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn conversions() {
        assert!((Pressure::from_bar(1.0).si() - 1e5).abs() < 1e-9);
        assert!((AngularVelocity::from_rpm(60.0).si() - std::f64::consts::TAU).abs() < 1e-12);
        assert!((Temperature::from_celsius(25.0).si() - 298.15).abs() < 1e-12);
        assert!((Angle::from_deg(180.0).si() - std::f64::consts::PI).abs() < 1e-15);
    }

    #[test]
    fn parsing() {
        assert_eq!(parse_quantity("1.5 bar", Dim::Pressure).unwrap(), 1.5e5);
        assert!((parse_quantity("90 degC", Dim::Temperature).unwrap() - 363.15).abs() < 1e-12);
        assert!((parse_quantity("-10 deg", Dim::Angle).unwrap() + 10f64.to_radians()).abs() < 1e-15);
        assert!((parse_quantity("3000 rpm", Dim::AngularVelocity).unwrap() - 100.0 * std::f64::consts::PI).abs() < 1e-9);
        assert_eq!(parse_quantity("0.5", Dim::Ratio).unwrap(), 0.5);
        assert!(matches!(parse_quantity("86 bar", Dim::Length), Err(UnitError::WrongUnit { .. })));
        assert!(matches!(parse_quantity("86", Dim::Length), Err(UnitError::Malformed(_))));
        assert!((parse_quantity("86mm", Dim::Length).unwrap() - 0.086).abs() < 1e-15);
    }

    #[test]
    fn wrap_matches_rem_euclid() {
        let m = 4.0 * std::f64::consts::PI;
        for i in -2000..2000 {
            let x = i as f64 * 1.2345;
            let (a, b) = (wrap(x, m), x.rem_euclid(m));
            assert!((0.0..m).contains(&a));
            let d = (a - b).abs();
            assert!(d.min(m - d) < 1e-12, "{x}: {a} {b}");
        }
        assert_eq!(wrap(-1e-30, m), 0.0);
    }
}
