//! Fuel delivery (architecture §23.3): premixed charge, port or direct injection, carburettor; liquid
//! fuel wall film.
//!
//! Fuel always enters the gas as the fuel-vapour lump at the absolute enthalpy of the *liquid*
//! ([`GasModel::fuel_h_liquid`]): it evaporates at once **[S]** (no droplets) and cools the gas by its
//! heat of vaporization. The film model only delays part of it.
//!
//! [`GasModel::fuel_h_liquid`]: crate::thermo::mixture::GasModel::fuel_h_liquid

use crate::{t, tf};
use crate::engine::ducts::{DuctSystem, PortRef};
use crate::preset::{PresetError, Table};
use crate::units::Dim;

/// Standard gravity, m/s² (CGPM 1901).
pub const G0: f64 = 9.806_65;

/// How fuel reaches the cylinders.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum FuelSystemKind {
    /// Fuel vapour already mixed at the intake mouth at the preset equivalence ratio **[S]**
    /// (milestones 1–5).
    Premixed,
    /// One injector per cylinder in its intake port.
    PortInjection,
    /// One injector per cylinder in the combustion chamber.
    DirectInjection,
    /// Fixed-venturi carburettors, one ahead of each throttle that has one (never empty).
    Carburettor(#[serde(deserialize_with = "one_or_many")] Vec<Carburettor>),
}

/// The carburettors of a saved engine: a list, or the single one written by earlier versions.
fn one_or_many<'de, D: serde::Deserializer<'de>>(d: D) -> Result<Vec<Carburettor>, D::Error> {
    #[derive(serde::Deserialize)]
    #[serde(untagged)]
    enum Saved {
        Many(Vec<Carburettor>),
        One(Box<Carburettor>),
    }
    Ok(match serde::Deserialize::deserialize(d)? {
        Saved::Many(v) => v,
        Saved::One(c) => vec![*c],
    })
}

/// Injector: a nozzle `ṁ = C_d A √(2 ρ_f Δp)` described by its static flow at a rated pressure
/// difference, and an opening delay.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Injector {
    /// Static mass flow at `dp_rated`, kg/s.
    pub static_flow: f64,
    /// Pressure difference of the static flow rating, Pa.
    pub dp_rated: f64,
    /// Electrical-to-hydraulic opening delay ("dead time"), s. The needle opening and closing
    /// ramps are lumped into it **[S]**.
    pub dead_time: f64,
}

impl Injector {
    /// Mass flow at the pressure difference `dp` (Pa): the static flow scaled by `√(Δp/Δp_rated)`
    /// (orifice law, constant discharge coefficient **[S]**); zero for `dp ≤ 0`.
    pub fn mass_rate(&self, dp: f64) -> f64 {
        if dp <= 0.0 {
            0.0
        } else {
            self.static_flow * (dp / self.dp_rated).sqrt()
        }
    }

    /// Electrical pulse width (s) to deliver `mass` (kg) at the nominal pressure difference `dp`.
    pub fn pulse_width(&self, mass: f64, dp: f64) -> f64 {
        let r = self.mass_rate(dp);
        if mass <= 0.0 || r <= 0.0 {
            0.0
        } else {
            self.dead_time + mass / r
        }
    }
}

/// Injection pulse in progress: remaining dead time, then remaining open time.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Pulse {
    /// Remaining dead time, s.
    pub delay: f64,
    /// Remaining open time, s.
    pub open: f64,
}

impl Pulse {
    /// Starts a pulse of electrical width `width` (s) with dead time `dead` (s).
    pub fn start(width: f64, dead: f64) -> Self {
        let delay = dead.min(width);
        Pulse { delay, open: width - delay }
    }

    /// Advances by `dt` (s); returns the time (s) during which the nozzle was open in that interval.
    pub fn advance(&mut self, dt: f64) -> f64 {
        let d = self.delay.min(dt);
        self.delay -= d;
        let o = self.open.min(dt - d).max(0.0);
        self.open -= o;
        o
    }
}

/// Liquid fuel wall film, Aquino (1981, SAE 810494) "X–τ" model [SE]: a fraction `x` of the fuel
/// delivered lands on the walls and evaporates with the time constant `tau`; the rest evaporates at
/// once. The film sits at the delivery point and evaporates into the same cell **[S]**.
///
/// No published value of `x` and `tau` could be checked for this project; the default `x = 0`
/// disables the film. Reported trends (shorter `tau`, smaller `x` with a warmer engine and a higher
/// speed) are not modelled **[S]**.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct WallFilm {
    /// Fraction of the delivered fuel that wets the walls, 0..1.
    pub x: f64,
    /// Evaporation time constant of the film, s.
    pub tau: f64,
}

impl WallFilm {
    /// Advances a film of mass `film` (kg) over `dt` (s) receiving `delivered` kg of fuel; returns the
    /// mass that enters the gas during the interval. The film decays exactly (exponential) between
    /// deposits.
    pub fn step(&self, film: &mut f64, delivered: f64, dt: f64) -> f64 {
        if self.x <= 0.0 {
            let out = *film + delivered;
            *film = 0.0;
            return out;
        }
        let evap = *film * (1.0 - (-dt / self.tau.max(1e-6)).exp());
        *film += self.x * delivered - evap;
        evap + (1.0 - self.x) * delivered
    }
}

/// Fuel flow of a carburettor jet, `ṁ = C_D A √(2 ρ_f (Δp − ρ_f g h))` (Heywood 1988, §7.2,
/// elementary carburettor): `dp` the depression across the jet (Pa), `head` the height of the jet
/// outlet above the float-bowl level (m). Zero below the priming depression.
pub fn jet_flow(cd: f64, diameter: f64, rho_f: f64, dp: f64, head: f64) -> f64 {
    let drive = dp - rho_f * G0 * head;
    if drive <= 0.0 {
        0.0
    } else {
        cd * std::f64::consts::PI * diameter * diameter / 4.0 * (2.0 * rho_f * drive).sqrt()
    }
}

/// Area of a circular orifice of diameter `d`, m².
pub fn orifice_area(d: f64) -> f64 {
    std::f64::consts::PI * d * d / 4.0
}

/// Effective area of two orifices in series with the same discharge coefficient: the pressure drops
/// add, `1/A² = 1/A₁² + 1/A₂²` (quasi-steady incompressible flow); zero if either is closed.
pub fn series_area(a1: f64, a2: f64) -> f64 {
    if a1 <= 0.0 || a2 <= 0.0 {
        0.0
    } else {
        1.0 / (1.0 / (a1 * a1) + 1.0 / (a2 * a2)).sqrt()
    }
}

/// Fuel flow of a jet of area `a` (m²) fed by a fuel column of length `length` (m), with its inertia: the momentum
/// balance of the column `(L/A) dṁ/dt = Δp − ρ_f g h − ṁ|ṁ| / (2 ρ_f (C_D A)²)` (one-dimensional
/// incompressible flow in the jet passage, losses lumped into the discharge coefficient **[S]**). In
/// steady flow it gives [`jet_flow`]; in the pulsating flow of an engine the column filters the
/// pressure fluctuations faster than its response time instead of rectifying them. Semi-implicit step
/// of `dt` (s) from the flow `m` (kg/s); no reverse flow into the bowl **[S]**.
#[allow(clippy::too_many_arguments)]
pub fn jet_flow_step(m: f64, cd: f64, a: f64, length: f64, rho_f: f64, dp: f64, head: f64, dt: f64) -> f64 {
    if a <= 0.0 {
        return 0.0;
    }
    let g = dt * a / length.max(1e-4);
    let k = 1.0 / (2.0 * rho_f * (cd * a) * (cd * a));
    let drive = dp - rho_f * G0 * head;
    ((m + g * drive) / (1.0 + g * k * m.abs())).max(0.0)
}

/// Fixed-venturi carburettor (Heywood 1988, §7.2): main jet at the venturi throat; idle circuit
/// (idle jet in series with the idle discharge through the mixture screw, in parallel with the
/// progression holes that the plate edge uncovers as it opens) discharging just downstream of the
/// plate; both fed from a float bowl vented to the carburettor inlet; accelerator pump. Air bleeds
/// (fuel only in the passages), emulsion tube, power valve and choke are not modelled **[S]**; the
/// progression holes see the pressure of the idle discharge cell **[S]**.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Carburettor {
    /// Pipe end at the venturi throat (the main jet discharges into its end cell).
    pub venturi: PortRef,
    /// Pipe end at the carburettor inlet: the float bowl is vented to its stagnation pressure.
    pub inlet: PortRef,
    /// Pipe end just downstream of the throttle plate (idle discharge cell).
    pub idle_port: PortRef,
    /// Main jet diameter, m.
    pub main_jet: f64,
    /// Idle jet diameter, m (0 = no idle circuit).
    pub idle_jet: f64,
    /// Effective diameter of the idle discharge with its mixture screw, m.
    pub idle_screw: f64,
    /// Progression holes: number, diameter (m), and throttle-opening range over which they are
    /// uncovered one after the other (plate opening fraction including the idle stop, 0..1).
    pub progression: (usize, f64, f64, f64),
    /// Discharge coefficient of the jets [SE].
    pub jet_cd: f64,
    /// Height of the jet outlets above the float-bowl fuel level, m.
    pub float_head: f64,
    /// Length of the fuel passage of each jet (bowl to discharge), m: sets the inertia of the fuel
    /// column.
    pub jet_length: f64,
    /// Accelerator pump volume delivered over a full throttle opening, m³ (0 = none).
    pub pump_volume: f64,
}

/// Diesel quantity control (architecture §12): the pedal sets the injected quantity, limited by the
/// smoke limit and cut by the governor above rated speed; an idle governor holds the idle speed.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct QuantityControl {
    /// Full-load quantity per cylinder and cycle, kg.
    pub full_load: f64,
    /// Smallest excess-air ratio allowed (smoke limit), on the air of the cylinder's previous cycle.
    pub smoke_lambda: f64,
    /// Idle speed held by the idle governor, rad/s.
    pub idle_speed: f64,
    /// Rated speed, from which the governor cuts the quantity, rad/s.
    pub rated_speed: f64,
    /// High idle speed (zero quantity), rad/s.
    pub high_idle_speed: f64,
    /// Idle governor gain: quantity (fraction of full load) per relative speed deficit.
    pub idle_gain: f64,
}

impl QuantityControl {
    /// Quantity (kg) for the pedal position `pedal` (0..1) at speed `omega` (rad/s), with the air of
    /// the previous cycle `air` (kg) and the stoichiometric air/fuel ratio `afr`.
    pub fn quantity(&self, pedal: f64, omega: f64, air: f64, afr: f64) -> f64 {
        let w = omega.abs();
        let droop = ((self.high_idle_speed - w) / (self.high_idle_speed - self.rated_speed).max(1e-9)).clamp(0.0, 1.0);
        let mut q = pedal.clamp(0.0, 1.0) * self.full_load * droop;
        // Proportional idle governor **[S]** (no integral action).
        let deficit = ((self.idle_speed - w) / self.idle_speed).max(0.0);
        q = q.max((self.idle_gain * deficit).min(1.0) * self.full_load);
        if air > 0.0 {
            q = q.min(air / (afr * self.smoke_lambda));
        }
        q
    }
}

/// Fuel system of an engine.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct FuelSystem {
    /// Delivery type.
    pub kind: FuelSystemKind,
    /// Injector (port or direct injection).
    pub injector: Injector,
    /// Port injection: injector distance from the intake-valve end of the port pipe, m.
    pub injector_distance: f64,
    /// Port injection: name of the pipe each cylinder's injector sprays into. Its intake port where none is given, or
    /// where that pipe is gone. The distance is then measured from the end of the pipe nearest the valves.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub injector_pipes: Vec<String>,
    /// Fuel rail pressure difference over the nozzle, Pa: across the nozzle for port injection
    /// (regulator referenced to the manifold), rail pressure above the cylinder pressure for direct
    /// injection (`rail_pressure − p_cyl`).
    pub rail_pressure: f64,
    /// Start of injection, crank angle after the cylinder's firing TDC, rad (0..4π).
    pub start_of_injection: f64,
    /// Open-loop pulse width, s; `None`: the control unit aims at the preset equivalence ratio
    /// from the air of the cylinder's previous cycle (ideal air estimate **[S]**).
    pub pulse_width: Option<f64>,
    /// Diesel quantity control (replaces the richness target).
    pub quantity: Option<QuantityControl>,
    /// Pilot injection: crank angle before the main start (rad) and mass (kg).
    pub pilot: Option<(f64, f64)>,
    /// Deceleration fuel cut: no injection with the throttle released above `fuel_cut_speed`.
    pub fuel_cut: bool,
    /// Speed above which the deceleration fuel cut applies, rad/s.
    pub fuel_cut_speed: f64,
    /// Wall film (port injection and carburettor).
    pub film: WallFilm,
    /// Liquid fuel temperature, K.
    pub fuel_temperature: f64,
}

impl FuelSystem {
    /// Where the port injector of cylinder `c` is: the end of its pipe nearest the valves.
    pub fn injector_port(&self, ducts: &DuctSystem, c: usize) -> Option<PortRef> {
        let chosen = self.injector_pipes.get(c).and_then(|n| ducts.pipes.iter().position(|p| p.name == *n)).and_then(|pipe| Some(PortRef { pipe, end: ducts.toward_valves(pipe, c)? }));
        chosen.or_else(|| ducts.valve_port(c, crate::flow::valve::ValveKind::Intake))
    }
}

impl Carburettor {
    /// Effective area of the idle circuit at the plate opening `x` (0..1): idle jet in series with
    /// the idle discharge and the uncovered progression holes (each uncovered linearly over its share
    /// of the progression range) **[S]**.
    pub fn idle_area(&self, x: f64) -> f64 {
        let (n, d, from, to) = self.progression;
        let mut out = orifice_area(self.idle_screw);
        if n > 0 && to > from {
            let w = (to - from) / n as f64;
            for j in 0..n {
                out += orifice_area(d) * ((x - from - j as f64 * w) / w).clamp(0.0, 1.0);
            }
        }
        series_area(orifice_area(self.idle_jet), out)
    }
}

impl FuelSystem {
    /// Premixed charge (the default without a `[fuel_system]` section).
    pub fn premixed(t_amb: f64) -> Self {
        FuelSystem {
            kind: FuelSystemKind::Premixed,
            injector: Injector { static_flow: 0.0, dp_rated: 3e5, dead_time: 0.0 },
            injector_distance: 0.0,
            injector_pipes: Vec::new(),
            rail_pressure: 3e5,
            start_of_injection: 0.0,
            pulse_width: None,
            quantity: None,
            pilot: None,
            fuel_cut: false,
            fuel_cut_speed: f64::INFINITY,
            film: WallFilm { x: 0.0, tau: 0.1 },
            fuel_temperature: t_amb,
        }
    }

    /// Whether fuel is delivered by the fuel system (not premixed at the intake mouth).
    pub fn delivers(&self) -> bool {
        !matches!(self.kind, FuelSystemKind::Premixed)
    }

    /// Reads the `[fuel_system]` section. `rho_liquid`: liquid fuel density (kg/m³) converting the
    /// injector static flow from volume to mass.
    pub fn from_table(t: &Table, ducts: Option<&DuctSystem>, t_amb: f64, rho_liquid: f64) -> Result<Self, PresetError> {
        let mut fs = Self::premixed(t_amb);
        let kind = t.choice_or("fuel_system.type", &["premixed", "port_injection", "direct_injection", "carburettor"], "premixed")?;
        if kind == "premixed" {
            return Ok(fs);
        }
        let need_ducts = |what: &str| PresetError::Invalid { key: "fuel_system.type".into(), msg: tf!("{what} needs intake ducts ([[pipe]] and [[link]])") };
        fs.fuel_temperature = t.quantity_or("fuel_system.fuel_temperature", Dim::Temperature, t_amb)?;
        fs.film = WallFilm {
            x: t.number_or("fuel_system.film_fraction", 0.0)?.clamp(0.0, 0.95),
            tau: t.quantity_or("fuel_system.film_time_constant", Dim::Time, 0.1)?.max(1e-4),
        };
        fs.fuel_cut = if t.has("fuel_system.fuel_cut") { t.boolean("fuel_system.fuel_cut")? } else { false };
        fs.fuel_cut_speed = t.quantity_or("fuel_system.fuel_cut_speed", Dim::AngularVelocity, 1500.0 * std::f64::consts::TAU / 60.0)?;
        match kind.as_str() {
            "carburettor" => {
                let d = ducts.ok_or_else(|| need_ducts(t!("a carburettor")))?;
                // `[fuel_system]` describes one; several are each a `[[fuel_system.carburettor]]`, which takes the
                // keys it does not give from `[fuel_system]`.
                let each = t.tables("fuel_system.carburettor")?;
                let mut list = Vec::new();
                for own in if each.is_empty() { vec![None] } else { each.iter().map(Some).collect() } {
                    let from = |k: &str| -> (&Table, String) {
                        match own {
                            Some(o) if o.has(k) => (o, k.to_string()),
                            _ => (t, format!("fuel_system.{k}")),
                        }
                    };
                    let port = |k: &str| -> Result<PortRef, PresetError> {
                        let (at, key) = from(k);
                        d.port(&at.string(&key)?, &key)
                    };
                    let length = |k: &str, or: f64| {
                        let (at, key) = from(k);
                        at.quantity_or(&key, Dim::Length, or)
                    };
                    let number = |k: &str, or: f64| {
                        let (at, key) = from(k);
                        at.number_or(&key, or)
                    };
                    let (jet_of, jet_key) = from("main_jet");
                    let (pump_of, pump_key) = from("pump_volume");
                    list.push(Carburettor {
                        venturi: port("venturi")?,
                        inlet: port("inlet")?,
                        idle_port: port("idle_port")?,
                        main_jet: jet_of.quantity(&jet_key, Dim::Length)?,
                        idle_jet: length("idle_jet", 0.0)?,
                        idle_screw: length("idle_screw", 0.0)?,
                        progression: (
                            number("progression_holes", 0.0)?.max(0.0) as usize,
                            length("progression_diameter", 0.0)?,
                            number("progression_from", 0.02)?.clamp(0.0, 1.0),
                            number("progression_to", 0.15)?.clamp(0.0, 1.0),
                        ),
                        // Sharp-edged orifice value (ISO 5167-2: about 0.6) [SE]; a real jet should be
                        // rated on a flow bench.
                        jet_cd: number("jet_cd", 0.61)?,
                        float_head: length("float_head", 0.0)?,
                        jet_length: length("jet_length", 0.03)?,
                        pump_volume: pump_of.quantity_or(&pump_key, Dim::Volume, 0.0)?,
                    });
                }
                fs.kind = FuelSystemKind::Carburettor(list);
            }
            _ => {
                let direct = kind == "direct_injection";
                if !direct && ducts.is_none() {
                    return Err(need_ducts(t!("port injection (in a sentence)")));
                }
                fs.kind = if direct { FuelSystemKind::DirectInjection } else { FuelSystemKind::PortInjection };
                let q = t.quantity("fuel_system.injector_flow", Dim::VolumeFlow)?;
                fs.rail_pressure = t.quantity_or("fuel_system.rail_pressure", Dim::Pressure, if direct { 100e5 } else { 3e5 })?;
                fs.injector = Injector {
                    static_flow: q * rho_liquid,
                    dp_rated: t.quantity_or("fuel_system.injector_rated_pressure", Dim::Pressure, fs.rail_pressure)?,
                    dead_time: t.quantity_or("fuel_system.dead_time", Dim::Time, 0.0)?,
                };
                fs.injector_distance = t.quantity_or("fuel_system.injector_distance", Dim::Length, 0.06)?;
                fs.start_of_injection =
                    t.quantity_or("fuel_system.start_of_injection", Dim::Angle, if direct { 60f64.to_radians() + std::f64::consts::PI * 2.0 } else { 0.5 * std::f64::consts::PI })?
                        .rem_euclid(4.0 * std::f64::consts::PI);
                fs.pulse_width = if t.has("fuel_system.pulse_width") { Some(t.quantity("fuel_system.pulse_width", Dim::Time)?) } else { None };
                if t.choice_or("fuel_system.control", &["richness", "quantity"], "richness")? == "quantity" {
                    let rpm = std::f64::consts::TAU / 60.0;
                    fs.quantity = Some(QuantityControl {
                        full_load: t.quantity("fuel_system.full_load_quantity", Dim::Mass)?,
                        // Smoke limit: no checked source for a value; illustrative 1.4 [SE].
                        smoke_lambda: t.number_or("fuel_system.smoke_lambda", 1.4)?,
                        idle_speed: t.quantity_or("fuel_system.idle_speed", Dim::AngularVelocity, 800.0 * rpm)?,
                        rated_speed: t.quantity_or("fuel_system.rated_speed", Dim::AngularVelocity, 3600.0 * rpm)?,
                        high_idle_speed: t.quantity_or("fuel_system.high_idle_speed", Dim::AngularVelocity, 4000.0 * rpm)?,
                        idle_gain: t.number_or("fuel_system.idle_gain", 3.0)?,
                    });
                }
                if t.has("fuel_system.pilot_mass") {
                    fs.pilot = Some((
                        t.quantity_or("fuel_system.pilot_separation", Dim::Angle, 15f64.to_radians())?,
                        t.quantity("fuel_system.pilot_mass", Dim::Mass)?,
                    ));
                }
            }
        }
        Ok(fs)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pulse_delivers_the_requested_mass() {
        let inj = Injector { static_flow: 2.5e-3, dp_rated: 3e5, dead_time: 0.8e-3 };
        let m = 20e-6;
        let w = inj.pulse_width(m, 3e5);
        assert!((w - (0.8e-3 + 8e-3)).abs() < 1e-12);
        let mut p = Pulse::start(w, inj.dead_time);
        let dt = 1.0 / 48_000.0;
        let mut delivered = 0.0;
        for _ in 0..1000 {
            delivered += inj.mass_rate(3e5) * p.advance(dt);
        }
        assert!((delivered - m).abs() < 1e-15, "{delivered}");
        // Orifice law: four times the pressure difference doubles the flow.
        assert!((inj.mass_rate(12e5) / inj.mass_rate(3e5) - 2.0).abs() < 1e-12);
    }

    #[test]
    fn film_conserves_fuel_and_decays() {
        let film = WallFilm { x: 0.4, tau: 0.2 };
        let mut m = 0.0;
        let mut out = film.step(&mut m, 1e-3, 1e-4);
        assert!((m + out - 1e-3).abs() < 1e-18);
        for _ in 0..20_000 {
            out += film.step(&mut m, 0.0, 1e-4);
        }
        // After 10 τ the film is e^-10 of its deposit and all the rest has entered the gas.
        assert!(m < 0.4e-3 * 1e-4 && (out + m - 1e-3).abs() < 1e-15);
    }

    #[test]
    fn jet_column_reaches_the_steady_flow_and_filters_pulsation() {
        let (rho, d, l) = (690.0, 1.7e-3, 0.03);
        let steady = jet_flow(0.61, d, rho, 1500.0, 0.005);
        let mut m = 0.0;
        for _ in 0..48_000 {
            m = jet_flow_step(m, 0.61, orifice_area(d), l, rho, 1500.0, 0.005, 1.0 / 48_000.0);
        }
        assert!((m / steady - 1.0).abs() < 1e-6, "{m} vs {steady}");
        // A ±400 Pa oscillation at 500 Hz around zero mean: quasi-steady flow would rectify it, the
        // fuel column barely moves.
        let mut m = 0.0;
        let mut sum = 0.0;
        let n = 48_000;
        for i in 0..n {
            let dp = 400.0 * (std::f64::consts::TAU * 500.0 * i as f64 / 48_000.0).sin();
            m = jet_flow_step(m, 0.61, orifice_area(d), l, rho, dp, 0.005, 1.0 / 48_000.0);
            sum += m;
        }
        let rectified = (0..n).map(|i| jet_flow(0.61, d, rho, 400.0 * (std::f64::consts::TAU * 500.0 * i as f64 / 48_000.0).sin(), 0.005)).sum::<f64>();
        assert!(sum < 0.2 * rectified, "{sum} vs {rectified}");
    }

    #[test]
    fn series_orifices_and_progression() {
        let a = orifice_area(1e-3);
        assert!((series_area(a, a) - a / 2f64.sqrt()).abs() < 1e-18);
        assert_eq!(series_area(a, 0.0), 0.0);
        let mut c = Carburettor {
            venturi: PortRef { pipe: 0, end: crate::flow::face::End::Right },
            inlet: PortRef { pipe: 0, end: crate::flow::face::End::Left },
            idle_port: PortRef { pipe: 1, end: crate::flow::face::End::Left },
            main_jet: 1.5e-3,
            idle_jet: 0.4e-3,
            idle_screw: 0.1e-3,
            progression: (3, 0.2e-3, 0.02, 0.14),
            jet_cd: 0.61,
            float_head: 0.005,
            jet_length: 0.03,
            pump_volume: 0.0,
        };
        let closed = c.idle_area(0.0);
        assert!((closed - series_area(orifice_area(0.4e-3), orifice_area(0.1e-3))).abs() < 1e-20);
        // All holes uncovered: discharge area = screw + 3 holes.
        let open = c.idle_area(0.5);
        let out = orifice_area(0.1e-3) + 3.0 * orifice_area(0.2e-3);
        assert!((open - series_area(orifice_area(0.4e-3), out)).abs() < 1e-20);
        assert!(c.idle_area(0.06) > closed && c.idle_area(0.06) < open);
        c.idle_jet = 0.0;
        assert_eq!(c.idle_area(0.5), 0.0);
    }

    #[test]
    fn jet_primes_above_the_float_head() {
        let rho = 690.0;
        assert_eq!(jet_flow(0.61, 1.2e-3, rho, 50.0, 0.01), 0.0); // 50 Pa < ρ g h = 67.7 Pa
        let m = jet_flow(0.61, 1.2e-3, rho, 2000.0, 0.0);
        let expect = 0.61 * std::f64::consts::PI * 1.44e-6 / 4.0 * (2.0f64 * rho * 2000.0).sqrt();
        assert!((m - expect).abs() < 1e-15);
    }
}
