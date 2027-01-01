//! Parameter registry (architecture §9).
//!
//! Each adjustable parameter declares its unit, bounds, tooltip, group and how a change is applied.
//! The UI is generated from this registry. Values are SI; `display_scale` converts to the displayed
//! unit (`display = si · scale + offset`).
//!
//! - [`registry`] lists the parameters of an engine configuration (fixed ones plus one entry per pipe
//!   and volume of its duct system);
//! - [`get`] / [`set`] read and write a parameter in an [`EngineConfig`] (`set` re-derives what depends
//!   on it, e.g. the slider-crank for the bore, the head layout for valve counts);
//! - [`apply_hot`] applies a [`ApplyKind::Hot`] parameter to a running engine without rebuilding it.

use crate::{t, tf};
use crate::engine::config::{Arrangement, EngineConfig};
use crate::engine::{conversion, firing};
use crate::engine::Engine;
use crate::kinematics::SliderCrank;
use crate::units::{Angle, Length};
use std::f64::consts::TAU;

/// How a parameter change takes effect.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ApplyKind {
    /// At the next time step, on the running engine ([`apply_hot`]).
    Hot,
    /// Requires rebuilding the engine from the modified configuration (audio cross-fade).
    Rebuild,
}

/// Metadata of one adjustable parameter.
#[derive(Debug, Clone, PartialEq)]
pub struct ParamSpec {
    /// Identifier (dotted path, same as the preset key where one exists).
    pub id: String,
    /// Group of the UI: a stable key, shown through [`group_label`].
    pub group: &'static str,
    /// Short label, in the current language.
    pub label: String,
    /// Display unit.
    pub unit: &'static str,
    /// Display value = SI value × `display_scale` + `display_offset`.
    pub display_scale: f64,
    /// See `display_scale`.
    pub display_offset: f64,
    /// Minimum, SI.
    pub min: f64,
    /// Maximum, SI.
    pub max: f64,
    /// Integer-valued parameter (counts).
    pub integer: bool,
    /// Names of the values of a choice, in the current language: value `min + i` for the i-th (empty: a number).
    pub choices: Vec<&'static str>,
    /// Tooltip, in the current language.
    pub tooltip: String,
    /// How a change is applied.
    pub apply: ApplyKind,
}

impl ParamSpec {
    /// Clamps a value to the bounds (and rounds integer parameters).
    pub fn clamp(&self, v: f64) -> f64 {
        let v = v.clamp(self.min, self.max);
        if self.integer { v.round() } else { v }
    }

    /// SI → display.
    pub fn to_display(&self, si: f64) -> f64 {
        si * self.display_scale + self.display_offset
    }

    /// Display → SI.
    pub fn from_display(&self, d: f64) -> f64 {
        (d - self.display_offset) / self.display_scale
    }
}

/// Text shown for a group.
pub fn group_label(group: &str) -> &str {
    match group {
        "Architecture" => t!("Layout"),
        "Carburant" => t!("Fuel"),
        "Allumage" => t!("Ignition"),
        "Démarreur" => t!("Starter"),
        "Géométrie" => t!("Geometry"),
        "Distribution" => t!("Valve gear"),
        "Inertie" => t!("Inertia"),
        "Thermique" => t!("Thermal"),
        "Conduits" => t!("Ducts"),
        "Deux temps" => t!("Two-stroke"),
        "Calculateur" => t!("Control unit"),
        "Simulation" => t!("Simulation"),
        "Turbo" => t!("Turbo"),
        "Diesel" => t!("Diesel"),
        other => other,
    }
}

const RPM: f64 = 60.0 / TAU;
const DEG: f64 = 180.0 / std::f64::consts::PI;

#[allow(clippy::too_many_arguments)]
fn p(id: &str, group: &'static str, label: &str, unit: &'static str, scale: f64, min: f64, max: f64, apply: ApplyKind, tooltip: &str) -> ParamSpec {
    ParamSpec {
        id: id.into(),
        group,
        label: label.into(),
        unit,
        display_scale: scale,
        display_offset: 0.0,
        min,
        max,
        integer: false,
        choices: Vec::new(),
        tooltip: tooltip.into(),
        apply,
    }
}

fn count(id: &str, group: &'static str, label: &str, min: f64, max: f64, tooltip: &str) -> ParamSpec {
    ParamSpec { integer: true, ..p(id, group, label, "", 1.0, min, max, ApplyKind::Rebuild, tooltip) }
}

/// One of several named values.
fn choice(id: &str, group: &'static str, label: &str, choices: &[&'static str], tooltip: &str) -> ParamSpec {
    ParamSpec { choices: choices.to_vec(), ..count(id, group, label, 0.0, (choices.len() - 1) as f64, tooltip) }
}

/// Fuel names in the order of [`crate::thermo::mixture::FuelSpec::KEYS`], in the current language.
fn fuel_names() -> [&'static str; 6] {
    [t!("iso-octane"), t!("ethanol"), t!("methanol"), t!("propane (LPG)"), t!("diesel (fuel)"), t!("gasoline")]
}

/// Name of a fuel in the current language.
pub fn fuel_name(f: &crate::thermo::mixture::FuelSpec) -> &'static str {
    fuel_names()[f.index()]
}

/// Architecture, fuel and fuel system (architecture §37).
fn architecture(cfg: &EngineConfig) -> Vec<ParamSpec> {
    const G: &str = "Architecture";
    let most = (cfg.cylinders.len() as f64).max(24.0);
    let mut r = vec![
        count("engine.cylinders", G, t!("Number of cylinders"), 1.0, most, t!("Each added cylinder gets a copy of the ducts of one cylinder. Throttle, plenum, collector, silencer, turbo, flywheel and starter are resized. Firing goes back to even intervals. Odd number: inline. The more cylinders, the heavier the computation.")),
        choice("engine.arrangement", G, t!("Arrangement"), &[t!("inline"), t!("V (lowercase)"), t!("flat")], t!("Place of the cylinders around the crankshaft: it changes the firing order, the sharing of the manifolds and the drawing. Two banks need an even number of cylinders.")),
    ];
    if matches!(cfg.arrangement, crate::engine::Arrangement::V { .. }) {
        r.push(p("engine.bank_angle", G, t!("Bank angle"), "°", DEG, 15f64.to_radians(), 170f64.to_radians(), ApplyKind::Rebuild, t!("Angle between the two banks. With common crank pins, the firing intervals follow the angle; otherwise the pins shift and the firings stay in place.")));
    }
    let n = cfg.cylinders.len();
    if n > 1 {
        let mut names: Vec<&'static str> = firing::usual_cranks(cfg).iter().map(|c| c.0).collect();
        names.push(t!("custom"));
        r.push(choice("engine.crank", G, t!("Crankshaft"), &names, t!("Usual crankshafts of this architecture. Another phasing changes the intervals between firings, hence the torque, the waves and the sound. “Custom”: set the phase or the firing of each cylinder.")));
        for k in 2..=n {
            r.push(p(&format!("crank.{k}"), G, &tf!("Cylinder {k}: crank pin phase"), "°", DEG, 0.0, TAU, ApplyKind::Rebuild, t!("Angle of the crank pin behind that of cylinder 1. Twin: 360, 180, 270… Two cylinders of a V on the same pin have the same phase.")));
        }
        for k in 2..=n {
            r.push(p(&format!("firing.{k}"), G, &tf!("Cylinder {k}: firing after no. 1"), "°", DEG, 0.0, cfg.cycle_angle(), ApplyKind::Rebuild, t!("Crank angle between the firing of cylinder 1 and this one. On a four-stroke, 360° more keeps the same pin phase and changes the sequence.")));
        }
    }
    const F: &str = "Carburant";
    r.push(choice("mixture.fuel", F, t!("Fuel"), &fuel_names(), t!("Changes the heating value, stoichiometric ratio, vaporisation, flame speed and octane number; injectors and jets are resized for the same equivalence ratio. Diesel: the engine becomes a compression-ignition one (ratio 18, bowl piston, direct injection, no plug). Back to another fuel: spark ignition, ratio 10.5.")));
    r.push(choice("fuel_system.type", F, t!("Fuel system"), &[t!("premixed charge"), t!("port injection"), t!("direct injection"), t!("carburettor")], t!("Premixed charge: ideal mixture from the air inlet on. Port injection: one injector per intake port. Direct: in the cylinder, at 100 bar during the intake stroke. Carburettor: venturi and jets ahead of each throttle (no turbo). The parts are sized for this engine.")));
    r
}

/// Parameters of an engine configuration.
pub fn registry(cfg: &EngineConfig) -> Vec<ParamSpec> {
    use ApplyKind::{Hot, Rebuild};
    let mut r = architecture(cfg);
    r.extend([
        p("controls.throttle", "Carburant", t!("Throttle"), "%", 100.0, 0.0, 1.0, Hot, t!("Commanded throttle opening.")),
        p("controls.idle_throttle", "Carburant", t!("Idle stop"), "%", 100.0, 0.0, 0.3, Hot, t!("Opening left by the stop screw when the throttle is released.")),
        p("ignition.advance", "Allumage", t!("Advance"), t!("° BTDC"), DEG, (-10f64).to_radians(), 60f64.to_radians(), Hot, t!("Ignition advance above the speed of full advance.")),
        p("ignition.cranking_advance", "Allumage", t!("Cranking advance"), t!("° BTDC"), DEG, (-10f64).to_radians(), 30f64.to_radians(), Hot, t!("Advance while cranking and at low speed.")),
        p("ignition.rev_limit", "Allumage", t!("Rev limiter"), t!("rpm"), RPM, 1000.0 / RPM, 20_000.0 / RPM, Hot, t!("Ignition is cut above this speed.")),
        count("ignition.n_plugs", "Allumage", t!("Plugs per cylinder"), 1.0, 4.0, t!("More plugs: more flame fronts, faster combustion, less knock.")),
        p("ignition.cyclic_variability", "Allumage", t!("Cycle-to-cycle scatter"), "σ ln u′", 1.0, 0.0, 0.5, Hot, t!("Random variation of the turbulence from one cycle to the next [SE].")),
        p("mixture.octane", "Carburant", t!("Octane number"), "", 1.0, 70.0, 115.0, Hot, t!("Knock resistance (Douaud-Eyzat delay).")),
        p("mixture.phi", "Carburant", t!("Equivalence ratio"), "", 1.0, 0.6, 1.6, Rebuild, t!("Fuel/air ratio divided by stoichiometry (1 = stoichiometric, > 1 rich). Premixed: ratio of the charge. Injection: target of the control unit. Carburettor: no effect (the jets set the mixture).")),
        ParamSpec { apply: Hot, ..count("mixture.misfire", "Carburant", t!("Misfires outside the flammability limits (0/1)"), 0.0, 1.0, t!("A charge outside the flammability limits (iso-octane: 1.1 to 6.0 % by volume, that is an equivalence ratio of 0.66 to 3.8; ICSC card 0496) is not ignited by the spark: misfire, the charge leaves unburned through the exhaust [SE].")) },
        ParamSpec { apply: Hot, ..count("mixture.duct_combustion", "Carburant", t!("Combustion in the ducts (0/1)"), 0.0, 1.0, t!("Intake backfires and exhaust pops: auto-ignition (delay fitted to the Stanford shock-tube measurements) and flame fronts that follow a flammable mixture in the ducts [SE].")) },
        p("starter.free_speed", "Démarreur", t!("Starter speed (no load)"), t!("rpm"), RPM, 50.0 / RPM, 1500.0 / RPM, Hot, t!("No-load cranking speed, referred to the crankshaft.")),
        p("starter.stall_torque", "Démarreur", t!("Stall torque"), "N·m", 1.0, 5.0, 400.0, Hot, t!("Torque of the starter at the crankshaft at standstill.")),
        p("starter.battery_voltage", "Démarreur", t!("Battery voltage"), "V", 1.0, 6.0, 14.5, Hot, t!("No-load voltage: a weak battery cranks more slowly.")),
        p("starter.decompressor_lift", "Démarreur", t!("Decompressor lift"), "mm", 1e3, 0.0, 3e-3, Hot, t!("Exhaust valve lift during compression at low speed (0 = no decompressor).")),
        p("geometry.bore", "Géométrie", t!("Bore"), "mm", 1e3, 40e-3, 140e-3, Rebuild, t!("Diameter of the cylinder.")),
        p("geometry.stroke", "Géométrie", t!("Stroke"), "mm", 1e3, 30e-3, 140e-3, Rebuild, t!("Stroke of the piston.")),
        p("geometry.rod_length", "Géométrie", t!("Rod length"), "mm", 1e3, 60e-3, 300e-3, Rebuild, t!("Centre distance of the connecting rod.")),
        p("geometry.compression_ratio", "Géométrie", t!("Compression ratio (geometry)"), "", 1.0, 6.0, if cfg.combustion == crate::engine::config::CombustionKind::Diesel { 24.0 } else { 16.0 }, Rebuild, "(V_d + V_c)/V_c."),
        count("valves.n_intake", "Distribution", t!("Intake valves"), 1.0, 5.0, t!("Intake valves per cylinder.")),
        count("valves.n_exhaust", "Distribution", t!("Exhaust valves"), 1.0, 4.0, t!("Exhaust valves per cylinder.")),
        choice("valves.drive", "Distribution", t!("Valve drive"), &[t!("roller finger"), t!("bucket tappet")], t!("Part between a cam and its valve. Roller finger on a hydraulic adjuster: current car engines. Bucket tappet straight on the stem: motorcycle engines. It changes the 3D view only, not the simulation. A head whose camshafts would touch keeps the fingers.")),
        choice("valves.timing", "Distribution", t!("Timing drive"), &[t!("toothed belt"), t!("chain")], t!("What drives the camshafts from the crankshaft. Chain: in oil, inside the block and the head, as on motorcycles. Toothed belt: dry, behind a cover. Until you choose: chain up to two cylinders, belt beyond. It changes the 3D view only, not the simulation.")),
        p("valves.intake_diameter", "Distribution", t!("Intake valve diameter"), "mm", 1e3, 10e-3, 70e-3, Rebuild, t!("Head diameter of the intake valves. Valves and plugs stay in place as long as the minimum bridges hold, otherwise the head is laid out again. The mass of the valves does not change.")),
        p("valves.exhaust_diameter", "Distribution", t!("Exhaust valve diameter"), "mm", 1e3, 10e-3, 70e-3, Rebuild, t!("Head diameter of the exhaust valves. Valves and plugs stay in place as long as the minimum bridges hold, otherwise the head is laid out again. The mass of the valves does not change.")),
        p("valves.intake_opening", "Distribution", t!("Intake cam opening"), "°", DEG, 0.0, 720f64.to_radians(), Hot, t!("Angle (0 = firing TDC) at which the intake cam starts, ramps included.")),
        p("valves.intake_duration", "Distribution", t!("Intake duration"), "°", DEG, 120f64.to_radians(), 360f64.to_radians(), Hot, t!("Duration of the intake cam, ramps included.")),
        p("valves.intake_max_lift", "Distribution", t!("Intake lift"), "mm", 1e3, 2e-3, 16e-3, Hot, t!("Maximum lift of the intake valves.")),
        p("valves.exhaust_opening", "Distribution", t!("Exhaust cam opening"), "°", DEG, 0.0, 720f64.to_radians(), Hot, t!("Angle (0 = firing TDC) at which the exhaust cam starts.")),
        p("valves.exhaust_duration", "Distribution", t!("Exhaust duration"), "°", DEG, 120f64.to_radians(), 360f64.to_radians(), Hot, t!("Duration of the exhaust cam, ramps included.")),
        p("valves.exhaust_max_lift", "Distribution", t!("Exhaust lift"), "mm", 1e3, 2e-3, 16e-3, Hot, t!("Maximum lift of the exhaust valves.")),
        p("inertia.flywheel", "Inertie", t!("Flywheel inertia"), "kg·cm²", 1e4, 0.005, 1.0, Hot, t!("Moment of inertia of crankshaft + flywheel.")),
        p("friction.constant", "Inertie", t!("Friction: constant"), "bar", 1e-5, 0.0, 2e5, Hot, t!("Chen and Flynn law: friction mean effective pressure = constant + coefficient × peak pressure + two terms in mean piston speed. The defaults suit an engine of the 1980s-1990s; a modern engine has about half the friction.")),
        p("friction.peak_pressure", "Inertie", t!("Friction: peak pressure share"), "‰", 1e3, 0.0, 0.02, Hot, t!("Friction added by the peak cylinder pressure (rings, bearings): 4 to 6 ‰ in the literature.")),
        p("friction.speed", "Inertie", t!("Friction: speed term"), "bar·s/m", 1e-5, 0.0, 3e4, Hot, t!("Friction proportional to the mean piston speed: 0.08 to 0.1 bar·s/m in the literature.")),
        p("friction.speed_squared", "Inertie", t!("Friction: speed² term"), "mbar·s²/m²", 1e-2, 0.0, 2e3, Hot, t!("Friction proportional to the square of the mean piston speed (accessories, oil churning): 0.6 to 1.2 mbar·s²/m² in the literature.")),
        ParamSpec { display_offset: -273.15, ..p("thermal.ambient_temperature", "Thermique", t!("Ambient temperature"), "°C", 1.0, 233.15, 323.15, Rebuild, t!("Temperature of the air (intake, cooling).")) },
        choice("heat.law", "Thermique", t!("Law of the wall losses"), &crate::heat::bargende::WallHeatLaw::ALL.map(|l| l.2), t!("Heat transfer from the gas to the walls, valves closed. Bargende: spark ignition (default). Woschni: diesel (default). Hohenberg: both. Valves open: always Woschni.")),
        count("heat.surface_split", "Thermique", t!("Published head/piston/liner split (0/1)"), 0.0, 1.0, t!("Adjusts one Woschni multiplier per wall at every cycle so that the gas heat splits as in the literature (head 38.7 %, piston 34.1 %, liner 27.2 %; Broatch et al., SAE 2019-24-0091, used by Mills et al., SAE 2021-01-1142), with the same total. 0: original Woschni, same coefficient on all walls.")),
        p("thermal.acceleration", "Thermique", t!("Thermal acceleration"), "×", 1.0, 1.0, 1000.0, Hot, t!("Divides the heat capacities to warm up faster (not a physical transient if > 1).")),
        count("simulation.precision", "Simulation", t!("Precision mode (0 = real time, 1 = precision)"), 0.0, 1.0, t!("Numerical profile for physical accuracy at the expense of real time (scientific use): 192 kHz, cells × 0.5 (no substep in the ducts, every face solved at every step), walls every 0.1 ms, flame tables twice as fine. About 16 times more expensive. The choice sets the parameters below, which stay adjustable. The remaining discretisation error is measured by the convergence study of the Dyno tab.")),
        count("simulation.double_precision", "Simulation", t!("Duct fluxes in double precision (0/1)"), 0.0, 1.0, t!("Computes the fluxes between duct cells in double instead of single precision. The gas state and its update are always in double precision: mass and energy are conserved exactly in both cases. The measured difference (architecture §35.4) is about 10,000 times smaller than the mesh error. Enabled by precision mode.")),
        count("simulation.multirate", "Simulation", t!("Slow ducts every second step (0/1)"), 0.0, 1.0, t!("Advances by a double step, every second step, the ducts where a wave takes more than two steps to cross a cell. Mass and energy are still conserved exactly. Measured gain: about 11 % on the turbocharged inline four, 6 % on the V24, 2 to 3 % elsewhere, none on a single cylinder. Added difference: 5 to 10 times smaller than the mesh error (architecture §35.6). Precision mode turns it off.")),
        count("simulation.valve_substeps", "Simulation", t!("Valves solved again at every substep (0/1)"), 0.0, 1.0, t!("Solves the valve faces at every CFL substep of the head port (exactly conservative). No effect when the ducts have no substep (48 kHz and above). At 20 kHz: IMEP difference reduced from -6 % to -0.3 % on the single cylinder.")),
        ParamSpec { display_offset: 0.0, ..p("simulation.thermal_step", "Simulation", t!("Wall temperature step"), "ms", 1e3, 1e-5, 1e-2, Rebuild, t!("Computation interval of the thermal network (head, liner, piston, valves, coolant, oil, duct walls). 1 ms in real time, 0.1 ms in precision mode.")) },
        p("simulation.cell_scale", "Simulation", t!("Duct cell size"), "×", 1.0, crate::engine::config::MIN_CELL_SCALE, crate::engine::config::MAX_CELL_SCALE, Rebuild, t!("Factor on the cell length of all ducts. The cost of the ducts varies as 1/factor²: × 1.5 divides it by about 2.2 (large engines in real time), but the waves are well resolved only up to a frequency divided by the factor (about 1.2 kHz in the intake and 1.6 kHz in the exhaust for the presets at × 1).")),
        p("simulation.rate_multiplier", "Simulation", t!("Internal rate"), "kHz", 48.0, crate::engine::config::MIN_RATE_MULTIPLIER, crate::engine::config::MAX_RATE_MULTIPLIER, Rebuild, t!("Rate of the physical computation, from 20 to 192 kHz. Lower: cheaper computation (large engines in real time), sound limited to 0.45 × the rate, less accurate (IMEP at 20 kHz: -0.3 % on the single cylinder, -3 % on the four-cylinder, compared with 48 kHz; 48 kHz itself is about -1.7 % from the extrapolated value on the four-cylinder, see the convergence study). 48 kHz: default. Higher: finer, slower (offline). 24, 48, 96 and 192 kHz use exact filters.")),
        ParamSpec { apply: Hot, ..count("simulation.threads", "Simulation", t!("Computing threads (0 = automatic)"), 0.0, 16.0, t!("Number of threads that compute the ducts and cylinders in parallel. Results are identical to the bit whatever this number; only the speed changes. Automatic: one thread per 40 cells, from 3 to 6, leaving two logical threads to the audio and the interface (4 cylinders: 6). Fewer threads free cores for the interface and other programs, but every step takes longer: watch the load and the real-time factor in the status bar.")) },
    ]);
    if crate::ecu::has_ignition(cfg) {
        const G: &str = "Calculateur";
        r.push(ParamSpec { apply: Hot, ..count("ecu.enabled", G, t!("Maps enabled (0/1)"), 0.0, 1.0, t!("The engine follows the maps of the control unit. 0: ideal control (injection from the exact air of the previous cycle, advance from the speed alone).")) });
        if crate::ecu::has_injection(cfg) {
            r.push(ParamSpec { apply: Hot, ..count("ecu.closed_loop", G, t!("Lambda correction (0/1)"), 0.0, 1.0, t!("The sensor corrects the injection time continuously.")) });
            r.push(ParamSpec { apply: Hot, ..count("ecu.learning", G, t!("Learning (0/1)"), 0.0, 1.0, t!("At a steady point, the correction slowly moves into the learned map.")) });
            r.push(p("ecu.gain", G, t!("Loop speed"), "×", 1.0, 0.1, 5.0, Hot, t!("1: normal. Higher: faster, then the mixture oscillates (the gas takes time to reach the sensor).")));
            r.push(p("ecu.limit", G, t!("Largest correction"), "%", 100.0, 0.05, 0.5, Hot, t!("Limit of the correction, and of what is learned.")));
            r.push(p("ecu.learning_rate", G, t!("Learning speed"), "×", 1.0, 0.1, 5.0, Hot, t!("1: the learned map catches up with the correction in about ten times the delay of the sensor.")));
            r.push(ParamSpec { apply: Hot, ..count("ecu.switching", G, t!("Switching sensor (0/1)"), 0.0, 1.0, t!("0: wideband, measures λ. 1: switching (zirconia), only tells rich from lean around λ = 1; the mixture swings and a rich target is not corrected.")) });
            r.push(p("ecu.sensor_time", G, t!("Sensor response time"), "ms", 1e3, 5e-3, 1.0, Hot, t!("Time constant of the sensor itself [SE] (60 ms: indicative, no data sheet checked). The travel of the gas adds to it and comes from the duct computation.")));
            r.push(p("ecu.sensor_heating", G, t!("Sensor heating"), "s", 1.0, 0.0, 60.0, Hot, t!("Time before the sensor works, engine cold [SE]. Divided by the thermal acceleration.")));
            r.push(p("ecu.injector_error", G, t!("Real / declared flow"), "%", 100.0, 0.7, 1.3, Hot, t!("Error on the injector flow, for the sensor to make up (100 %: exact).")));
        }
    }
    // Spark plug positions (head plane), moved by dragging them on the ignition sheet.
    if cfg.combustion != crate::engine::config::CombustionKind::Diesel {
        let rb = 0.5 * cfg.kin.bore.si();
        let n = cfg.layout.plugs.len();
        let at = r.iter().position(|q| q.id == "ignition.n_plugs").map_or(r.len(), |i| i + 1);
        let mut plugs = Vec::new();
        for k in 1..=n {
            let name = if n == 1 { t!("Plug").to_string() } else { tf!("Plug {k}") };
            plugs.push(p(&format!("plug.{k}.x"), "Allumage", &tf!("{name}: x position"), "mm", 1e3, -rb, rb, Rebuild, t!("Position of the plug axis in the head plane, towards the exhaust (0 = cylinder axis). Also set by dragging the plug on the sheet. The valves and the edge of the bore keep their minimum bridge.")));
            plugs.push(p(&format!("plug.{k}.y"), "Allumage", &tf!("{name}: y position"), "mm", 1e3, -rb, rb, Rebuild, t!("Position of the plug axis in the head plane, along the crankshaft axis (0 = cylinder axis).")));
        }
        plugs.push(p("ignition.plug_hole_diameter", "Allumage", t!("Plug hole diameter"), "mm", 1e3, 6e-3, 20e-3, Rebuild, t!("Room taken by the plug in the head (usual threads: 10, 12 or 14 mm). Smaller: more room for the valves.")));
        r.splice(at..at, plugs);
    }
    // Valve angles: those of the faces of a pent roof.
    if cfg.chamber.pent().is_some() {
        let at = r.iter().position(|q| q.id == "valves.exhaust_diameter").map_or(r.len(), |i| i + 1);
        let (lo, hi) = (2f64.to_radians(), 35f64.to_radians());
        r.splice(at..at, [
            p("valves.intake_angle", "Distribution", t!("Intake valve angle"), "°", DEG, lo, hi, Rebuild, t!("Inclination of the intake valves to the cylinder axis. The included angle is the sum of the intake and exhaust angles. The chamber roof is square to the valves: a larger angle makes a taller chamber, with more volume and surface. High compression ratios then need a piston dome. No effect on the flow and tumble coefficients [S].")),
            p("valves.exhaust_angle", "Distribution", t!("Exhaust valve angle"), "°", DEG, lo, hi, Rebuild, t!("Inclination of the exhaust valves to the cylinder axis. If it differs from the intake side, the ridge of the roof moves towards the steeper side.")),
        ]);
    }
    // Piston dome: offered when the roof leaves room for one and the crown has no bowl.
    let roof_h = cfg.chamber.max_roof_height();
    if roof_h > 0.0 && !matches!(cfg.chamber.crown, crate::head::chamber::PistonCrown::Bowl { .. }) {
        let at = r.iter().position(|q| q.id == "geometry.compression_ratio").map_or(r.len(), |i| i + 1);
        r.insert(at, p("chamber.dome_height", "Géométrie", t!("Piston dome height"), "mm", 1e3, 0.0, roof_h, Rebuild, t!("Height of the top of the dome above the piston plane (0 = flat piston). The dome follows the shape of the chamber roof, shifted down: it fills the roof to reach the high compression ratios of 4-valve heads [S] (without valve pockets). Maximum: height of the roof.")));
    }
    let at = r.iter().position(|q| q.id == "geometry.compression_ratio").map_or(r.len(), |i| i + 1);
    use crate::engine::config::CombustionKind::{Flame, Wiebe};
    if matches!(cfg.combustion, Flame | Wiebe) {
        r.push(count("mixture.dissociation", "Carburant", t!("Dissociation of the burned gas (0/1)"), 0.0, 1.0, t!("1: the burned gas is in chemical equilibrium (CO, H₂, OH, O, H and NO besides CO₂ and H₂O) until it freezes near 1740 K. The flame is cooler and the peak pressure about 10 % lower. 0: complete combustion.")));
    }
    if cfg.combustion == Flame {
        r.push(p("ignition.flame_speed_constant", "Allumage", t!("Flame speed constant"), "", 1.0, 0.1, 2.0, Hot, t!("Constant A of the turbulent flame speed (Zimont). Published values: 0.52 in a bomb, 0.6 to 0.7 with direct injection, 0.84 with port injection. 0.84 gives the smallest error on the engines measured by the EPA.")));
        r.push(choice("ignition.dilution_law", "Allumage", t!("Effect of burned gas on the flame"), &["Smith 2019", "Bhattacharya 2015", "Metghalchi-Keck 1982", "Rhodes-Keck 1985"], t!("Slowing down of the flame by the burned gas left in the cylinder or recirculated. Speed left with 25 % of burned gas: 48 % after Bhattacharya (gasoline, default) and Metghalchi-Keck, 68 % after Smith (deduced from an engine), 29 % after Rhodes-Keck.")));
        r.push(p("ignition.unburned_fuel", "Allumage", t!("Unburned fuel"), "%", 100.0, 0.0, 0.2, Hot, t!("Share of the fuel that the flame does not reach (crevices, oil film, walls): 1.5 to 2 % on a warm engine.")));
    }
    let mut motion = vec![choice("charge_motion.model", "Géométrie", t!("Turbulence"), &[t!("correlation"), t!("swirl and tumble")], t!("Swirl and tumble: motion made by the intake and direct-injection jets, which breaks down into turbulence. Correlation: turbulence proportional to the piston speed, blind to the ports."))];
    if cfg.charge_motion.enabled {
        motion.push(p("charge_motion.tumble", "Géométrie", t!("Tumble coefficient"), "", 1.0, 0.0, 0.6, Hot, t!("Share of the momentum of the intake jet that rolls the charge over (transverse vortex), at a lift of 0.25 diameter. Measured on a flow bench: 2T/(ṁ v B). Higher: faster combustion.")));
        motion.push(p("charge_motion.swirl", "Géométrie", t!("Swirl coefficient"), "", 1.0, -0.6, 0.6, Hot, t!("Share of the momentum of the intake jet that turns the charge about the cylinder axis (helical port), in addition to the swirl made by unequal intake valves.")));
    }
    r.splice(at..at, motion);
    if let Some(ts) = &cfg.two_stroke {
        use crate::twostroke::PortKind;
        r.retain(|p| !p.id.starts_with("valves."));
        r.push(p("two_stroke.crankcase_compression_ratio", "Deux temps", t!("Crankcase compression ratio"), "", 1.0, 1.1, 2.5, Rebuild, t!("(V_crankcase,min + V_d) / V_crankcase,min. Higher: the crankcase “pumps” more, stronger delivery at low speed.")));
        for (kind, name, label) in [(PortKind::Exhaust, "exhaust", t!("Exhaust opening")), (PortKind::Transfer, "transfer", t!("Transfer opening")), (PortKind::Intake, "intake", t!("Intake opening (skirt)"))] {
            if ts.ports.iter().any(|q| q.kind == kind) {
                let (lo, hi) = if kind == PortKind::Intake { (190f64, 350f64) } else { (60f64, 170f64) };
                r.push(p(&format!("port.{name}.opens"), "Deux temps", label, t!("° ATDC"), DEG, lo.to_radians(), hi.to_radians(), Rebuild, t!("Angle at which the piston opens the port (fully open at BDC, or at TDC for the skirt-controlled intake).")));
            }
        }
    }
    if cfg.combustion == crate::engine::config::CombustionKind::Diesel {
        r.retain(|p| !matches!(p.id.as_str(), "ignition.advance" | "ignition.cranking_advance" | "ignition.rev_limit" | "ignition.n_plugs" | "mixture.octane"));
        r.push(p("diesel.cetane", "Diesel", t!("Cetane number"), "", 1.0, 30.0, 80.0, Hot, t!("Hardenberg and Hase auto-ignition delay: a higher number shortens the delay (EN 590: at least 51).")));
        r.push(p("diesel.premixed_duration", "Diesel", t!("Premixed combustion duration"), "°", DEG, 2f64.to_radians(), 40f64.to_radians(), Hot, t!("Duration of the Wiebe law of the fuel injected during the delay [SE] (illustrative value, no verified source).")));
        r.push(p("diesel.mixing_constant", "Diesel", t!("Mixing constant"), "", 1.0, 0.5, 20.0, Hot, t!("Rate of mixing of the fuel with the air, C √k/∛V (Chmela and Orthaber 1999). Higher: faster combustion and higher peak pressure.")));
        if cfg.fuel_system.quantity.is_some() {
            r.push(p("fuel_system.full_load_quantity", "Diesel", t!("Full-load quantity"), "mg/cycle", 1e6, 1e-6, 200e-6, Hot, t!("Quantity injected per cylinder and per cycle at full pedal, before the smoke limit.")));
            r.push(p("fuel_system.smoke_lambda", "Diesel", t!("Smoke limit (λ)"), "", 1.0, 1.0, 3.0, Hot, t!("Minimum excess air, on the air of the previous cycle [SE].")));
        }
    }
    use crate::fuel::FuelSystemKind as K;
    let fs = &cfg.fuel_system;
    if let K::Carburettor(_) = fs.kind {
        r.push(p("fuel_system.main_jet", "Carburant", t!("Main jet"), "mm", 1e3, 0.3e-3, 8e-3, Hot, t!("Diameter of the main jet (opens at the venturi throat). Larger: richer at medium and high load.")));
        r.push(p("fuel_system.idle_jet", "Carburant", t!("Idle jet"), "mm", 1e3, 0.0, 3e-3, Hot, t!("Feeds the idle circuit and the progression holes (0 = no idle circuit).")));
        r.push(p("fuel_system.idle_screw", "Carburant", t!("Mixture screw (effective diameter)"), "mm", 1e3, 0.0, 1.5e-3, Hot, t!("Effective area of the idle orifice set by the mixture screw.")));
        r.push(p("fuel_system.float_head", "Carburant", t!("Height above the float bowl"), "mm", 1e3, 0.0, 20e-3, Hot, t!("Height of the jet outlet above the fuel level of the bowl: priming depression ρ g h.")));
        r.push(p("fuel_system.pump_volume", "Carburant", t!("Accelerator pump"), "cm³", 1e6, 0.0, 20e-6, Hot, t!("Volume injected for a full opening of the throttle (proportional to the opening).")));
    }
    if let K::Carburettor(list) = &fs.kind
        && list.len() > 1
    {
        // The settings above are for all of them at once; these are for one.
        for k in 1..=list.len() {
            r.push(p(&format!("carburettor.{k}.main_jet"), "Carburant", &tf!("Carburettor {k}: main jet"), "mm", 1e3, 0.3e-3, 8e-3, Hot, t!("Diameter of the main jet (opens at the venturi throat). Larger: richer at medium and high load.")));
            r.push(p(&format!("carburettor.{k}.idle_jet"), "Carburant", &tf!("Carburettor {k}: idle jet"), "mm", 1e3, 0.0, 3e-3, Hot, t!("Feeds the idle circuit and the progression holes (0 = no idle circuit).")));
            r.push(p(&format!("carburettor.{k}.idle_screw"), "Carburant", &tf!("Carburettor {k}: mixture screw"), "mm", 1e3, 0.0, 1.5e-3, Hot, t!("Effective area of the idle orifice set by the mixture screw.")));
        }
    }
    if matches!(fs.kind, K::PortInjection | K::DirectInjection) {
        let direct = matches!(fs.kind, K::DirectInjection);
        r.push(p("fuel_system.start_of_injection", "Carburant", t!("Start of injection"), t!("° ATDC"), DEG, 0.0, 720f64.to_radians(), Hot, t!("Angle of the start of injection after the firing TDC of the cylinder.")));
        r.push(p("fuel_system.rail_pressure", "Carburant", t!("Injection pressure"), "bar", 1e-5, if direct { 20e5 } else { 1e5 }, if cfg.combustion == crate::engine::config::CombustionKind::Diesel { 2500e5 } else if direct { 350e5 } else { 10e5 }, Hot, if direct { t!("Rail pressure; the difference with the cylinder pressure sets the flow (orifice law).") } else { t!("Pressure difference across the injector (regulator referenced to the manifold).") }));
        r.push(p("fuel_system.injector_flow", "Carburant", t!("Injector flow"), "cm³/min", 6e7, 30.0 / 6e7, if direct { 10_000.0 } else { 3000.0 } / 6e7, Hot, t!("Flow of an injector held open, at its rated pressure. Too small: it stays open all the cycle and the mixture goes lean at high speed.")));
        r.push(p("fuel_system.dead_time", "Carburant", t!("Injector dead time"), "ms", 1e3, 0.0, 3e-3, Hot, t!("Opening delay of the injector, compensated by the control unit.")));
        if direct {
            // Nozzle position in the head plane, as the plugs; also set by dragging it on the sheet.
            let rb = 0.5 * cfg.kin.bore.si();
            let tip = t!("Position of the injector nozzle in the head plane, towards the exhaust (0 = cylinder axis). Also set by dragging the injector on the sheet. The valves, the plugs and the edge of the bore keep their minimum bridge. The cylinder is simulated with zero dimensions: this position changes only the 3D view, not the results.");
            r.push(p("injector.x", "Carburant", t!("Injector: x position"), "mm", 1e3, -rb, rb, Rebuild, tip));
            r.push(p("injector.y", "Carburant", t!("Injector: y position"), "mm", 1e3, -rb, rb, Rebuild, t!("Position of the injector nozzle in the head plane, along the crankshaft axis (0 = cylinder axis). The cylinder is simulated with zero dimensions: this position changes only the 3D view, not the results.")));
        } else {
            r.push(p("fuel_system.injector_distance", "Carburant", t!("Injector distance from the intake valves"), "mm", 1e3, 10e-3, 300e-3, Rebuild, t!("Distance from the intake valves to the place where the port injector sprays. It chooses the place of the duct that receives the fuel.")));
        }
    }
    if matches!(fs.kind, K::PortInjection | K::Carburettor(_)) {
        r.push(p("fuel_system.film_fraction", "Carburant", t!("Wall film: deposited fraction"), "", 1.0, 0.0, 0.95, Hot, t!("Aquino X-τ model (SAE 810494) [SE]: fraction of the fuel that wets the walls. 0 = no film (no verified published value).")));
        r.push(p("fuel_system.film_time_constant", "Carburant", t!("Wall film: time constant"), "s", 1.0, 0.005, 5.0, Hot, t!("Evaporation time constant of the film.")));
    }
    if fs.delivers() {
        r.push(ParamSpec { apply: Hot, ..count("fuel_system.fuel_cut", "Carburant", t!("Overrun fuel cut (0/1)"), 0.0, 1.0, t!("No injection with the throttle released above the cut-off speed (removes the unburned fuel, hence the pops).")) });
        r.push(p("fuel_system.fuel_cut_speed", "Carburant", t!("Cut-off speed"), t!("rpm"), RPM, 500.0 / RPM, 6000.0 / RPM, Hot, t!("Speed above which the overrun fuel cut acts.")));
    }
    if let Some(d) = &cfg.ducts {
        for pp in &d.pipes {
            r.push(p(&format!("pipe.{}.length", pp.name), "Conduits", &tf!("{}: length", pp.name), "mm", 1e3, 10e-3, 3.0, Rebuild, t!("Length of the duct.")));
            r.push(p(&format!("pipe.{}.diameter", pp.name), "Conduits", &tf!("{}: diameter", pp.name), "mm", 1e3, 5e-3, 200e-3, Rebuild, t!("Mean diameter (cones keep their ratio).")));
            let ends = t!("Diameter at one end: with two different ends the pipe is a cone.");
            r.push(p(&format!("pipe.{}.diameter_left", pp.name), "Conduits", &tf!("{}: diameter, left end", pp.name), "mm", 1e3, 5e-3, 200e-3, Rebuild, ends));
            r.push(p(&format!("pipe.{}.diameter_right", pp.name), "Conduits", &tf!("{}: diameter, right end", pp.name), "mm", 1e3, 5e-3, 200e-3, Rebuild, ends));
        }
        for v in &d.volumes {
            r.push(p(&format!("volume.{}.volume", v.name), "Conduits", &tf!("{}: volume", v.name), "L", 1e3, 0.05e-3, 100e-3, Rebuild, t!("Volume of the chamber.")));
        }
        for f in &d.perforates {
            let n = &d.pipes[f.pipe].name;
            r.push(p(&format!("silencer.{n}.porosity"), "Conduits", &tf!("{n}: silencer perforation"), "%", 100.0, 0.02, 0.30, Rebuild, t!("Area of the holes of the perforated tube over its total area (2 to 30 %; Munjal 2014). Higher: the gas communicates better with the shell, the silencer acts from a lower frequency.")));
            r.push(count(&format!("silencer.{n}.fibre"), "Conduits", &tf!("{n}: absorbing wool (0/1)"), 0.0, 1.0, t!("Shell packed with basalt or glass wool (absorption). Without: plain chamber around the perforated tube.")));
            if f.perforate.absorbent.is_some() {
                r.push(p(&format!("silencer.{n}.resistivity"), "Conduits", &tf!("{n}: wool density"), "kPa·s/m²", 1e-3, 1e3, 60e3, Rebuild, t!("Air flow resistivity of the wool (Delany and Bazley 1970): the more it is packed, the higher it is.")));
                r.push(p(&format!("silencer.{n}.thickness"), "Conduits", &tf!("{n}: wool thickness"), "mm", 1e3, 5e-3, 100e-3, Rebuild, t!("Thickness of the wool around the perforated tube.")));
            }
        }
        for l in &d.links {
            match l {
                crate::engine::ducts::DuctLink::Throttle { a, .. } => {
                    let n = &d.pipes[a.pipe].name;
                    r.push(p(&format!("throttle.{n}.bore"), "Conduits", &tf!("Throttle after {n}: bore"), "mm", 1e3, 10e-3, 150e-3, Rebuild, t!("Bore of the throttle body. It sets the most air at wide open.")));
                    r.push(p(&format!("throttle.{n}.shaft"), "Conduits", &tf!("Throttle after {n}: spindle"), "mm", 1e3, 0.0, 20e-3, Rebuild, t!("Diameter of the spindle of the plate, in the way of the air even wide open.")));
                }
                crate::engine::ducts::DuctLink::Filter { a, .. } => {
                    let n = &d.pipes[a.pipe].name;
                    r.push(p(&format!("filter.{n}.area"), "Conduits", &tf!("Air filter after {n}: face area"), "cm²", 1e4, 50e-4, 3000e-4, Rebuild, t!("Face area of the element. Larger: less pressure lost.")));
                    r.push(p(&format!("filter.{n}.loss"), "Conduits", &tf!("Air filter after {n}: pressure drop"), "kPa", 1e-3, 100.0, 20e3, Rebuild, t!("Pressure lost across the element at its rated flow: a clogged filter loses more.")));
                }
                _ => {}
            }
        }
        for t in &d.turbos {
            let n = &t.name;
            r.push(p(&format!("turbo.{n}.size"), "Turbo", &tf!("{n}: size (compressor wheel)"), "mm", 1e3, 25e-3, 150e-3, Rebuild, t!("Diameter of the compressor wheel. The whole turbocharger follows at the same tip speeds: a larger one breathes more and takes longer to spin up.")));
        }
        for (li, l) in d.links.iter().enumerate() {
            if let crate::engine::ducts::DuctLink::Valve { a, .. } = l {
                let name = &d.pipes[a.pipe].name;
                r.push(p(&format!("valve.{name}.threshold"), "Turbo", &tf!("Opening threshold ({name})"), "bar", 1e-5, 0.0, 3e5, Rebuild, t!("Pressure difference at which the valve starts to open (wastegate: target boost; blow-off: boost − manifold difference).")));
                if d.vent_mouth(li).is_some() {
                    let kinds = [t!("to the atmosphere"), t!("recirculated"), t!("no valve")];
                    r.push(ParamSpec { apply: Hot, ..choice(&format!("valve.{name}.discharge"), "Turbo", &tf!("Discharge type ({name})"), &kinds, t!("When the throttle closes. To the atmosphere: “pschhh”. Recirculated: muffled rush, sent back to the intake (only the sound changes, the simulated gas still leaves to the atmosphere). No valve: it stays closed and the compressor surges, “stu-tu-tu”.")) });
                }
            }
            if let crate::engine::ducts::DuctLink::Orifice { a, .. } = l {
                let name = &d.pipes[a.pipe].name;
                r.push(p(&format!("orifice.{name}.diameter"), "Conduits", &tf!("Restriction after {name}"), "mm", 1e3, 2e-3, 200e-3, Rebuild, t!("Diameter of the fixed restriction (silencer, baffle).")));
            }
        }
    }
    r
}

/// Splits `kind.name.field` (pipe, volume and orifice parameters).
fn pipe_name(id: &str) -> Option<(&str, &str, &str)> {
    let (kind, rest) = id.split_once('.')?;
    let (name, field) = rest.rsplit_once('.')?;
    Some((kind, name, field))
}

/// Reads a parameter (SI) from a configuration.
pub fn get(cfg: &EngineConfig, id: &str) -> Option<f64> {
    Some(match id {
        "controls.throttle" => cfg.throttle,
        "controls.idle_throttle" => cfg.idle_throttle,
        "engine.cylinders" => cfg.cylinders.len() as f64,
        "engine.arrangement" => match cfg.arrangement {
            Arrangement::Inline => 0.0,
            Arrangement::V { .. } => 1.0,
            Arrangement::Flat => 2.0,
        },
        "engine.bank_angle" => if let Arrangement::V { bank_angle } = cfg.arrangement { bank_angle } else { return None },
        "engine.crank" => firing::crank_index(cfg) as f64,
        id if id.starts_with("crank.") || id.starts_with("firing.") => {
            let c = crank_cylinder(cfg, id)?;
            if id.starts_with("crank.") { firing::crank_phase(cfg, c) } else { cfg.cylinders[c].firing_angle }
        }
        "mixture.fuel" => cfg.fuel.index() as f64,
        "fuel_system.type" => conversion::fuel_system_index(&cfg.fuel_system.kind) as f64,
        "ignition.advance" => cfg.advance,
        "ignition.cranking_advance" => cfg.cranking_advance,
        "ignition.rev_limit" => cfg.rev_limit.min(20_000.0 / RPM),
        "ignition.n_plugs" => cfg.layout.plugs.len() as f64,
        "injector.x" => cfg.layout.injector?.x.si(),
        "injector.y" => cfg.layout.injector?.y.si(),
        id if id.starts_with("plug.") => {
            let (k, axis) = plug_id(id)?;
            let pl = cfg.layout.plugs.get(k)?;
            if axis { pl.y.si() } else { pl.x.si() }
        }
        "ignition.cyclic_variability" => cfg.cyclic_variability,
        "valves.drive" => f64::from(cfg.valve_drive == crate::engine::config::ValveDrive::Bucket),
        "valves.timing" => f64::from(cfg.cam_drive() == crate::engine::config::CamDrive::Chain),
        "charge_motion.model" => f64::from(cfg.charge_motion.enabled),
        "mixture.dissociation" => f64::from(cfg.dissociation),
        "ignition.flame_speed_constant" => cfg.flame_constant,
        "ignition.dilution_law" => crate::combustion::laminar_speed::DilutionLaw::ALL.iter().position(|(l, _)| *l == cfg.dilution).unwrap_or(0) as f64,
        "ignition.unburned_fuel" => cfg.unburned_fuel,
        "friction.constant" => cfg.friction.a,
        "friction.peak_pressure" => cfg.friction.b,
        "friction.speed" => cfg.friction.c,
        "friction.speed_squared" => cfg.friction.d,
        "charge_motion.tumble" => cfg.charge_motion.tumble,
        "charge_motion.swirl" => cfg.charge_motion.swirl,
        id if id.starts_with("ecu.") => {
            let e = &cfg.ecu;
            let on = |b: bool| f64::from(u8::from(b));
            match id {
                "ecu.enabled" => on(e.enabled),
                "ecu.closed_loop" => on(e.closed_loop),
                "ecu.learning" => on(e.learning),
                "ecu.gain" => e.gain,
                "ecu.limit" => e.limit,
                "ecu.learning_rate" => e.learning_rate,
                "ecu.switching" => on(e.sensor == crate::ecu::LambdaSensor::Switching),
                "ecu.sensor_time" => e.sensor_time,
                "ecu.sensor_heating" => e.sensor_heating,
                "ecu.injector_error" => e.injector_error,
                _ => return None,
            }
        }
        "mixture.octane" => cfg.octane,
        "mixture.phi" => cfg.phi,
        "starter.free_speed" => cfg.starter.free_speed,
        "starter.stall_torque" => cfg.starter.stall_torque,
        "starter.battery_voltage" => cfg.starter.battery_voltage,
        "starter.decompressor_lift" => if cfg.decompressor.enabled { cfg.decompressor.lift } else { 0.0 },
        "geometry.bore" => cfg.kin.bore.si(),
        "geometry.stroke" => cfg.kin.stroke.si(),
        "geometry.rod_length" => cfg.kin.rod_length.si(),
        "geometry.compression_ratio" => cfg.kin.compression_ratio,
        "chamber.dome_height" => cfg.chamber.dome_top(),
        "valves.n_intake" => cfg.layout.intake_valves().count() as f64,
        "valves.n_exhaust" => cfg.layout.exhaust_valves().count() as f64,
        "valves.intake_diameter" => cfg.layout.intake_valves().next()?.head_diameter.si(),
        "valves.exhaust_diameter" => cfg.layout.exhaust_valves().next()?.head_diameter.si(),
        "ignition.plug_hole_diameter" => cfg.layout.plug_hole_diameter.si(),
        "valves.intake_angle" | "valves.exhaust_angle" => match cfg.chamber.roof {
            crate::head::chamber::RoofShape::PentRoof { intake_angle, exhaust_angle } if cfg.two_stroke.is_none() => {
                if id == "valves.intake_angle" { intake_angle.si() } else { exhaust_angle.si() }
            }
            _ => return None,
        },
        "valves.intake_opening" => cfg.intake_law.opening.si(),
        "valves.intake_duration" => cfg.intake_law.duration.si(),
        "valves.intake_max_lift" => cfg.intake_law.max_lift.si(),
        "valves.exhaust_opening" => cfg.exhaust_law.opening.si(),
        "valves.exhaust_duration" => cfg.exhaust_law.duration.si(),
        "valves.exhaust_max_lift" => cfg.exhaust_law.max_lift.si(),
        "inertia.flywheel" => cfg.crank.j0,
        "thermal.ambient_temperature" => cfg.ambient_temperature,
        "thermal.acceleration" => cfg.thermal_acceleration,
        "simulation.rate_multiplier" => cfg.rate_multiplier,
        "simulation.cell_scale" => cfg.cell_scale,
        "simulation.precision" => f64::from(u8::from(cfg.precision)),
        "heat.law" => crate::heat::bargende::WallHeatLaw::ALL.iter().position(|l| l.0 == cfg.wall_heat).unwrap_or(0) as f64,
        "heat.surface_split" => f64::from(u8::from(cfg.surface_split.is_some())),
        "simulation.double_precision" => f64::from(u8::from(cfg.double_precision)),
        "simulation.multirate" => f64::from(u8::from(cfg.multirate)),
        "simulation.valve_substeps" => f64::from(u8::from(cfg.valve_substeps)),
        "simulation.threads" => cfg.threads as f64,
        "simulation.thermal_step" => cfg.thermal_step,
        "mixture.misfire" => f64::from(u8::from(cfg.misfire)),
        "diesel.cetane" => cfg.diesel.cetane,
        "diesel.premixed_duration" => cfg.diesel.premixed_duration,
        "diesel.mixing_constant" => cfg.diesel.mixing,
        "mixture.duct_combustion" => f64::from(u8::from(cfg.duct_combustion)),
        id if id.starts_with("fuel_system.") || id.starts_with("carburettor.") => fuel_get(cfg, id)?,
        "two_stroke.crankcase_compression_ratio" => {
            let ts = cfg.two_stroke.as_ref()?;
            (ts.crankcase.v_min + cfg.kin.displacement()) / ts.crankcase.v_min
        }
        id if id.starts_with("port.") && id.ends_with(".opens") => {
            let kind = port_kind(id)?;
            let ts = cfg.two_stroke.as_ref()?;
            let q = ts.ports.iter().find(|q| q.kind == kind)?;
            let a = crate::twostroke::angle_at_distance(&cfg.kin, q.open_at);
            if kind == crate::twostroke::PortKind::Intake { std::f64::consts::TAU - a } else { a }
        }
        _ => {
            let (kind, name, field) = pipe_name(id)?;
            let d = cfg.ducts.as_ref()?;
            match (kind, field) {
                ("pipe", "length") => d.pipes.iter().find(|p| p.name == name)?.length,
                ("pipe", "diameter") => {
                    let p = d.pipes.iter().find(|p| p.name == name)?;
                    0.5 * (p.d_left + p.d_right)
                }
                ("volume", "volume") => d.volumes.iter().find(|v| v.name == name)?.volume,
                ("turbo", "size") => d.turbos.iter().find(|t| t.name == name)?.compressor.tip_diameter,
                ("pipe", "diameter_left") => d.pipes.iter().find(|p| p.name == name)?.d_left,
                ("pipe", "diameter_right") => d.pipes.iter().find(|p| p.name == name)?.d_right,
                ("throttle", _) | ("filter", _) => {
                    use crate::engine::ducts::DuctLink as L;
                    let i = d.pipes.iter().position(|p| p.name == name)?;
                    d.links.iter().find_map(|l| match l {
                        L::Throttle { a, bore, shaft_diameter, .. } if a.pipe == i && kind == "throttle" => Some(if field == "bore" { *bore } else { *shaft_diameter }),
                        L::Filter { a, filter, .. } if a.pipe == i && kind == "filter" => Some(if field == "area" { filter.area } else { filter.rated_dp }),
                        _ => None,
                    })?
                }
                ("silencer", _) => {
                    let f = &d.perforates.iter().find(|f| d.pipes[f.pipe].name == name)?.perforate;
                    match field {
                        "porosity" => f.porosity,
                        "fibre" => f64::from(u8::from(f.absorbent.is_some())),
                        "resistivity" => f.absorbent?.resistivity,
                        "thickness" => f.absorbent?.thickness,
                        _ => return None,
                    }
                }
                ("orifice", "diameter") => {
                    let i = d.pipes.iter().position(|p| p.name == name)?;
                    d.links.iter().find_map(|l| match l {
                        crate::engine::ducts::DuctLink::Orifice { a, diameter, .. } if a.pipe == i => Some(*diameter),
                        _ => None,
                    })?
                }
                ("valve", "threshold") => {
                    let i = d.pipes.iter().position(|p| p.name == name)?;
                    d.links.iter().find_map(|l| match l {
                        crate::engine::ducts::DuctLink::Valve { a, threshold, .. } if a.pipe == i => Some(*threshold),
                        _ => None,
                    })?
                }
                ("valve", "discharge") => {
                    let i = d.pipes.iter().position(|p| p.name == name)?;
                    d.links.iter().find_map(|l| match l {
                        crate::engine::ducts::DuctLink::Valve { a, discharge, .. } if a.pipe == i => Some(*discharge as usize as f64),
                        _ => None,
                    })?
                }
                _ => return None,
            }
        }
    })
}

/// Cylinder (0-based, not the first) of a `crank.<k>` or `firing.<k>` id.
fn crank_cylinder(cfg: &EngineConfig, id: &str) -> Option<usize> {
    let k: usize = id.split_once('.')?.1.parse().ok()?;
    (2..=cfg.cylinders.len()).contains(&k).then(|| k - 1)
}

/// Plug index (0-based) and axis (false: x, true: y) of a `plug.<k>.<x|y>` id (k 1-based).
fn plug_id(id: &str) -> Option<(usize, bool)> {
    let mut it = id.split('.');
    let (_, k, axis) = (it.next()?, it.next()?.parse::<usize>().ok()?, it.next()?);
    if k == 0 || it.next().is_some() {
        return None;
    }
    match axis {
        "x" => Some((k - 1, false)),
        "y" => Some((k - 1, true)),
        _ => None,
    }
}

/// Port kind of a `port.<kind>.opens` id.
fn port_kind(id: &str) -> Option<crate::twostroke::PortKind> {
    use crate::twostroke::PortKind;
    Some(match id.split('.').nth(1)? {
        "exhaust" => PortKind::Exhaust,
        "transfer" => PortKind::Transfer,
        "intake" => PortKind::Intake,
        _ => return None,
    })
}

/// Splits `carburettor.<k>.<field>` (k from 1).
fn one_carburettor(id: &str) -> Option<(usize, &str)> {
    let (k, field) = id.strip_prefix("carburettor.")?.split_once('.')?;
    Some((k.parse::<usize>().ok()?.checked_sub(1)?, field))
}

/// Fuel-system parameter (SI), if it applies to the configuration's fuel system.
fn fuel_get(cfg: &EngineConfig, id: &str) -> Option<f64> {
    use crate::fuel::FuelSystemKind as K;
    let fs = &cfg.fuel_system;
    let carbs = if let K::Carburettor(list) = &fs.kind { Some(list) } else { None };
    if let Some((k, field)) = one_carburettor(id) {
        let k = carbs?.get(k)?;
        return Some(match field {
            "main_jet" => k.main_jet,
            "idle_jet" => k.idle_jet,
            "idle_screw" => k.idle_screw,
            _ => return None,
        });
    }
    // The first stands for all.
    let carb = carbs.and_then(|l| l.first());
    Some(match id {
        "fuel_system.main_jet" => carb?.main_jet,
        "fuel_system.idle_jet" => carb?.idle_jet,
        "fuel_system.idle_screw" => carb?.idle_screw,
        "fuel_system.float_head" => carb?.float_head,
        "fuel_system.pump_volume" => carb?.pump_volume,
        "fuel_system.start_of_injection" => fs.start_of_injection,
        "fuel_system.rail_pressure" => fs.rail_pressure,
        "fuel_system.dead_time" => fs.injector.dead_time,
        "fuel_system.injector_flow" => fs.injector.static_flow / cfg.fuel.rho_liquid,
        "fuel_system.injector_distance" => fs.injector_distance,
        "fuel_system.film_fraction" => fs.film.x,
        "fuel_system.film_time_constant" => fs.film.tau,
        "fuel_system.fuel_cut" => f64::from(u8::from(fs.fuel_cut)),
        "fuel_system.fuel_cut_speed" => fs.fuel_cut_speed,
        "fuel_system.full_load_quantity" => fs.quantity.as_ref()?.full_load,
        "fuel_system.smoke_lambda" => fs.quantity.as_ref()?.smoke_lambda,
        _ => return None,
    })
}

/// Writes a fuel-system parameter (SI).
fn fuel_set(cfg: &mut EngineConfig, id: &str, v: f64) -> Result<(), String> {
    use crate::fuel::FuelSystemKind as K;
    let rho = cfg.fuel.rho_liquid;
    let fs = &mut cfg.fuel_system;
    if let Some((k, field)) = one_carburettor(id) {
        let K::Carburettor(list) = &mut fs.kind else { return Err(tf!("'{id}' needs a carburettor")) };
        let k = list.get_mut(k).ok_or_else(|| tf!("unknown parameter '{id}'"))?;
        match field {
            "main_jet" => k.main_jet = v.max(0.0),
            "idle_jet" => k.idle_jet = v.max(0.0),
            "idle_screw" => k.idle_screw = v.max(0.0),
            _ => return Err(tf!("unknown parameter '{id}'")),
        }
        return Ok(());
    }
    let mut carb = |f: &mut dyn FnMut(&mut crate::fuel::Carburettor)| match &mut fs.kind {
        K::Carburettor(list) => {
            list.iter_mut().for_each(f);
            Ok(())
        }
        _ => Err(tf!("'{id}' needs a carburettor")),
    };
    match id {
        "fuel_system.main_jet" => carb(&mut |k| k.main_jet = v.max(0.0))?,
        "fuel_system.idle_jet" => carb(&mut |k| k.idle_jet = v.max(0.0))?,
        "fuel_system.idle_screw" => carb(&mut |k| k.idle_screw = v.max(0.0))?,
        "fuel_system.float_head" => carb(&mut |k| k.float_head = v.max(0.0))?,
        "fuel_system.pump_volume" => carb(&mut |k| k.pump_volume = v.max(0.0))?,
        "fuel_system.start_of_injection" => fs.start_of_injection = v.rem_euclid(4.0 * std::f64::consts::PI),
        "fuel_system.rail_pressure" => fs.rail_pressure = v.max(0.0),
        "fuel_system.dead_time" => fs.injector.dead_time = v.max(0.0),
        "fuel_system.injector_flow" => fs.injector.static_flow = v.max(0.0) * rho,
        "fuel_system.injector_distance" => fs.injector_distance = v.max(0.0),
        "fuel_system.film_fraction" => fs.film.x = v.clamp(0.0, 0.95),
        "fuel_system.film_time_constant" => fs.film.tau = v.max(1e-4),
        "fuel_system.fuel_cut" => fs.fuel_cut = v >= 0.5,
        "fuel_system.fuel_cut_speed" => fs.fuel_cut_speed = v.max(0.0),
        "fuel_system.full_load_quantity" => fs.quantity.as_mut().ok_or(t!("no quantity control"))?.full_load = v.max(0.0),
        "fuel_system.smoke_lambda" => fs.quantity.as_mut().ok_or(t!("no quantity control"))?.smoke_lambda = v.max(1.0),
        _ => return Err(tf!("unknown parameter '{id}'")),
    }
    Ok(())
}

/// Checks that the clearance volume fits the chamber and that a piston dome clears the plugs at TDC.
fn check_chamber(c: &EngineConfig) -> Result<(), String> {
    let vc = c.kin.clearance_volume();
    let gap = c.chamber.gap_for_volume(vc).ok_or_else(|| crate::engine::config::clearance_message(&c.chamber, vc))?;
    for p in &c.layout.plugs {
        if !c.chamber.contains(c.chamber.plug_point(p.x.si(), p.y.si(), p.protrusion.si()), gap) {
            return Err(t!("the piston dome hits the spark plug at TDC: lower the dome or the compression ratio").into());
        }
    }
    Ok(())
}

/// Moves plug `k` (0-based), both coordinates at once: a place may be free while the way to it one axis after
/// the other is not. Refused, with the reason, when a bridge or the piston dome would not clear it.
pub fn set_plug(cfg: &mut EngineConfig, k: usize, x: f64, y: f64) -> Result<(), String> {
    let mut c = cfg.clone();
    let pl = c.layout.plugs.get_mut(k).ok_or(t!("no such spark plug"))?;
    (pl.x, pl.y) = (Length::new(x), Length::new(y));
    c.layout.validate(c.min_bridge).map_err(|e| e.to_string())?;
    // The injector stays if it still validates, otherwise it is placed again.
    c.fit_injector();
    check_chamber(&c)?;
    *cfg = c;
    Ok(())
}

/// Position (m) nearest to (`x`, `y`) that [`set_plug`] accepts for plug `k`; `None` when there is none.
pub fn nearest_plug(cfg: &EngineConfig, k: usize, x: f64, y: f64) -> Option<(f64, f64)> {
    let protrusion = cfg.layout.plugs.get(k)?.protrusion.si();
    let gap = cfg.chamber.gap_for_volume(cfg.kin.clearance_volume())?;
    let clears = |x: f64, y: f64| cfg.chamber.contains(cfg.chamber.plug_point(x, y, protrusion), gap);
    cfg.layout.nearest_plug_place(k, [x, y], cfg.min_bridge, clears).map(|p| (p[0], p[1]))
}

/// Moves the direct injector, both coordinates at once (see [`set_plug`]).
pub fn set_injector(cfg: &mut EngineConfig, x: f64, y: f64) -> Result<(), String> {
    let mut c = cfg.clone();
    let mut inj = c.layout.injector.ok_or(t!("no direct injector"))?;
    (inj.x, inj.y) = (Length::new(x), Length::new(y));
    c.layout.injector = Some(inj);
    c.layout.validate_injector(c.min_bridge).map_err(|e| e.to_string())?;
    *cfg = c;
    Ok(())
}

/// Position (m) nearest to (`x`, `y`) that [`set_injector`] accepts; `None` when there is none.
pub fn nearest_injector(cfg: &EngineConfig, x: f64, y: f64) -> Option<(f64, f64)> {
    cfg.layout.injector?;
    cfg.layout.nearest_injector_place([x, y], cfg.min_bridge).map(|p| (p[0], p[1]))
}

/// Hole of the head moved by a parameter (plug index, `None` for the injector) and its axis (false: x).
fn hole_id(id: &str) -> Option<(Option<usize>, bool)> {
    match id {
        "injector.x" => Some((None, false)),
        "injector.y" => Some((None, true)),
        _ => id.starts_with("plug.").then(|| plug_id(id)).flatten().map(|(k, axis)| (Some(k), axis)),
    }
}

/// When `values` move a plug or the injector along both axes, replaces the position by the nearest one accepted
/// and returns true.
pub fn snap_hole(cfg: &EngineConfig, values: &mut [(String, f64)]) -> bool {
    let [(a, x), (b, y)] = values else { return false };
    let (Some((k, false)), Some((j, true))) = (hole_id(a), hole_id(b)) else { return false };
    if k != j {
        return false;
    }
    let near = match k {
        Some(k) => nearest_plug(cfg, k, *x, *y),
        None => nearest_injector(cfg, *x, *y),
    };
    let Some(p) = near else { return false };
    (*x, *y) = p;
    true
}

/// Writes several parameters (SI), the two coordinates of a plug or of the injector together. The error comes
/// with its parameter.
pub fn set_all(cfg: &mut EngineConfig, values: &[(String, f64)]) -> Result<(), (String, String)> {
    for (i, (id, v)) in values.iter().enumerate() {
        let done = match hole_id(id) {
            Some((k, axis)) => {
                let other = values.iter().position(|o| hole_id(&o.0) == Some((k, !axis)));
                match other {
                    // Moved with its first coordinate.
                    Some(j) if j < i => Ok(()),
                    Some(j) => {
                        let (x, y) = if axis { (values[j].1, *v) } else { (*v, values[j].1) };
                        match k {
                            Some(k) => set_plug(cfg, k, x, y),
                            None => set_injector(cfg, x, y),
                        }
                    }
                    None => set(cfg, id, *v),
                }
            }
            None => set(cfg, id, *v),
        };
        done.map_err(|e| (id.clone(), e))?;
    }
    Ok(())
}

/// Writes a parameter (SI) into a configuration and re-derives what depends on it.
pub fn set(cfg: &mut EngineConfig, id: &str, v: f64) -> Result<(), String> {
    let kin = |cfg: &EngineConfig, bore: f64, stroke: f64, rod: f64, cr: f64| {
        SliderCrank::new(Length::new(bore), Length::new(stroke), Length::new(rod), cfg.kin.pin_offset, cr).map_err(|e| e.to_string())
    };
    match id {
        "controls.throttle" => cfg.throttle = v.clamp(0.0, 1.0),
        "controls.idle_throttle" => cfg.idle_throttle = v.clamp(0.0, 1.0),
        "engine.cylinders" => conversion::set_cylinders(cfg, v.round().max(0.0) as usize, cfg.arrangement)?,
        "engine.arrangement" => {
            let a = match v.round() as i64 {
                1 if matches!(cfg.arrangement, Arrangement::V { .. }) => cfg.arrangement,
                1 => Arrangement::V { bank_angle: std::f64::consts::FRAC_PI_2 },
                2 => Arrangement::Flat,
                _ => Arrangement::Inline,
            };
            conversion::set_cylinders(cfg, cfg.cylinders.len(), a)?;
        }
        "engine.bank_angle" => firing::set_bank_angle(cfg, v)?,
        "engine.crank" => firing::set_crank(cfg, v.round().max(0.0) as usize),
        id if id.starts_with("crank.") || id.starts_with("firing.") => {
            let c = crank_cylinder(cfg, id).ok_or_else(|| tf!("unknown parameter '{id}'"))?;
            if id.starts_with("crank.") { firing::set_crank_phase(cfg, c, v) } else { firing::set_firing_angle(cfg, c, v) }
        }
        "mixture.fuel" => conversion::set_fuel(cfg, v.round().max(0.0) as usize)?,
        "fuel_system.type" => conversion::set_fuel_system(cfg, v.round().max(0.0) as usize)?,
        "mixture.misfire" => cfg.misfire = v >= 0.5,
        id if id.starts_with("injector.") => {
            // Refused, with the reason, when the nozzle would not keep its bridges.
            let inj = cfg.layout.injector.ok_or(t!("no direct injector"))?;
            let (x, y) = match id {
                "injector.x" => (v, inj.y.si()),
                "injector.y" => (inj.x.si(), v),
                _ => return Err(tf!("unknown parameter '{id}'")),
            };
            set_injector(cfg, x, y)?;
        }
        id if id.starts_with("plug.") => {
            let (k, axis) = plug_id(id).ok_or_else(|| tf!("unknown parameter '{id}'"))?;
            let pl = cfg.layout.plugs.get(k).ok_or(t!("no such spark plug"))?;
            let (x, y) = if axis { (pl.x.si(), v) } else { (v, pl.y.si()) };
            set_plug(cfg, k, x, y)?;
        }
        "diesel.cetane" => cfg.diesel.cetane = v,
        "diesel.premixed_duration" => cfg.diesel.premixed_duration = v.max(1e-3),
        "diesel.mixing_constant" => cfg.diesel.mixing = v.max(0.0),
        "mixture.duct_combustion" => cfg.duct_combustion = v >= 0.5,
        id if id.starts_with("fuel_system.") || id.starts_with("carburettor.") => fuel_set(cfg, id, v)?,
        "two_stroke.crankcase_compression_ratio" => {
            let kin = cfg.kin;
            let ts = cfg.two_stroke.as_mut().ok_or(t!("not a two-stroke engine"))?;
            ts.crankcase = crate::twostroke::Crankcase::from_ratio(&kin, v);
        }
        id if id.starts_with("port.") && id.ends_with(".opens") => {
            let kind = port_kind(id).ok_or(t!("unknown port"))?;
            let kin = cfg.kin;
            let ts = cfg.two_stroke.as_mut().ok_or(t!("not a two-stroke engine"))?;
            for q in ts.ports.iter_mut().filter(|q| q.kind == kind) {
                // Same width and corners; fully open at BDC (inlet: at TDC) again.
                *q = crate::twostroke::Port::from_timing(&kin, kind, q.count, q.width, v, None, q.r_lead, q.r_trail, q.cd);
            }
        }
        "ignition.advance" => cfg.advance = v,
        "ignition.cranking_advance" => cfg.cranking_advance = v,
        "ignition.rev_limit" => {
            cfg.rev_limit = v;
            if crate::ecu::has_ignition(cfg) {
                cfg.ecu.fit_speeds(crate::ecu::map_top(cfg));
            }
        }
        "ignition.cyclic_variability" => cfg.cyclic_variability = v.max(0.0),
        "valves.drive" => cfg.valve_drive = if v > 0.5 { crate::engine::config::ValveDrive::Bucket } else { crate::engine::config::ValveDrive::Finger },
        "valves.timing" => cfg.cam_drive = Some(if v > 0.5 { crate::engine::config::CamDrive::Chain } else { crate::engine::config::CamDrive::Belt }),
        "charge_motion.model" => cfg.charge_motion.enabled = v > 0.5,
        "mixture.dissociation" => cfg.dissociation = v > 0.5,
        "ignition.flame_speed_constant" => cfg.flame_constant = v,
        "ignition.dilution_law" => cfg.dilution = crate::combustion::laminar_speed::DilutionLaw::ALL[(v.max(0.0) as usize).min(3)].0,
        "ignition.unburned_fuel" => cfg.unburned_fuel = v,
        "friction.constant" => cfg.friction.a = v,
        "friction.peak_pressure" => cfg.friction.b = v,
        "friction.speed" => cfg.friction.c = v,
        "friction.speed_squared" => cfg.friction.d = v,
        "charge_motion.tumble" => cfg.charge_motion.tumble = v,
        "charge_motion.swirl" => cfg.charge_motion.swirl = v,
        "mixture.octane" => cfg.octane = v,
        "mixture.phi" => cfg.phi = v,
        "starter.free_speed" => cfg.starter.free_speed = v,
        "starter.stall_torque" => cfg.starter.stall_torque = v,
        "starter.battery_voltage" => cfg.starter.battery_voltage = v,
        "starter.decompressor_lift" => {
            cfg.decompressor.enabled = v > 0.0;
            if v > 0.0 {
                cfg.decompressor.lift = v;
            }
        }
        "geometry.bore" | "geometry.stroke" | "geometry.rod_length" | "geometry.compression_ratio" => {
            let (mut b, mut s, mut r, mut cr) = (cfg.kin.bore.si(), cfg.kin.stroke.si(), cfg.kin.rod_length.si(), cfg.kin.compression_ratio);
            match id {
                "geometry.bore" => b = v,
                "geometry.stroke" => s = v,
                "geometry.rod_length" => r = v,
                _ => cr = v,
            }
            let k = kin(cfg, b, s, r, cr)?;
            let mut c = cfg.clone();
            c.kin = k;
            c.chamber.bore = c.kin.bore;
            check_chamber(&c)?;
            if id == "geometry.bore" {
                c.layout.bore = c.kin.bore;
                let (ni, ne, np) = (c.layout.intake_valves().count(), c.layout.exhaust_valves().count(), c.layout.plugs.len());
                c = c.with_counts(ni, ne, np).map_err(|e| e.to_string())?;
            }
            *cfg = c;
        }
        "chamber.dome_height" => {
            use crate::head::chamber::PistonCrown;
            if matches!(cfg.chamber.crown, PistonCrown::Bowl { .. }) {
                return Err(t!("the piston has a bowl, not a dome").into());
            }
            let mut c = cfg.clone();
            c.chamber.crown = if v > 0.0 {
                PistonCrown::Dome { height: Length::new(v.min(c.chamber.max_roof_height())) }
            } else {
                PistonCrown::Flat
            };
            check_chamber(&c)?;
            *cfg = c;
        }
        "ignition.n_plugs" if cfg.two_stroke.is_some() => {
            // No valves: plugs on a circle of a quarter bore around the axis (one plug: central).
            let n = (v.round().max(1.0) as usize).min(4);
            let template = cfg.layout.plugs[0];
            let r = if n == 1 { 0.0 } else { 0.25 * cfg.kin.bore.si() };
            cfg.layout.plugs = (0..n)
                .map(|k| {
                    let a = std::f64::consts::TAU * k as f64 / n as f64;
                    crate::head::layout::SparkPlug { x: Length::new(r * a.cos()), y: Length::new(r * a.sin()), ..template }
                })
                .collect();
        }
        "valves.n_intake" | "valves.n_exhaust" | "ignition.n_plugs" => {
            let (mut ni, mut ne, mut np) = (cfg.layout.intake_valves().count(), cfg.layout.exhaust_valves().count(), cfg.layout.plugs.len());
            let n = v.round().max(0.0) as usize;
            match id {
                "valves.n_intake" => ni = n,
                "valves.n_exhaust" => ne = n,
                _ => np = n,
            }
            *cfg = cfg.with_counts(ni, ne, np).map_err(|e| e.to_string())?;
        }
        "valves.intake_diameter" | "valves.exhaust_diameter" | "ignition.plug_hole_diameter" => {
            use crate::flow::valve::ValveKind;
            let mut c = cfg.clone();
            let d = Length::new(v);
            if id == "ignition.plug_hole_diameter" {
                c.layout.plug_hole_diameter = d;
            } else {
                let kind = if id == "valves.intake_diameter" { ValveKind::Intake } else { ValveKind::Exhaust };
                for valve in c.layout.valves.iter_mut().filter(|x| x.kind == kind) {
                    // The stem follows the head in the same proportion.
                    valve.stem_diameter = valve.stem_diameter * (v / valve.head_diameter.si());
                    valve.head_diameter = d;
                }
            }
            // In place if every bridge holds, otherwise the head is laid out again.
            if c.layout.validate(c.min_bridge).is_err() {
                let (ni, ne, np) = (c.layout.intake_valves().count(), c.layout.exhaust_valves().count(), c.layout.plugs.len());
                c = c.with_counts(ni, ne, np).map_err(|e| e.to_string())?;
            }
            c.fit_injector();
            check_chamber(&c)?;
            *cfg = c;
        }
        "valves.intake_angle" | "valves.exhaust_angle" => {
            use crate::head::chamber::{PistonCrown, RoofShape};
            if !(1f64.to_radians()..=60f64.to_radians()).contains(&v) {
                return Err(t!("the valve angle must be between 1 and 60°").into());
            }
            let mut c = cfg.clone();
            match &mut c.chamber.roof {
                RoofShape::PentRoof { intake_angle, exhaust_angle } if c.two_stroke.is_none() => {
                    *(if id == "valves.intake_angle" { intake_angle } else { exhaust_angle }) = Angle::new(v);
                }
                _ => return Err(t!("the valve angles need a pent roof").into()),
            }
            // The dome stays under the new roof.
            let top = c.chamber.max_roof_height();
            if let PistonCrown::Dome { height } = &mut c.chamber.crown {
                *height = Length::new(height.si().min(top));
            }
            crate::engine::config::check_ridge(&c.chamber, &c.layout).map_err(|e| e.to_string())?;
            check_chamber(&c)?;
            *cfg = c;
        }
        "valves.intake_opening" => cfg.intake_law.opening = Angle::new(v),
        "valves.intake_duration" => cfg.intake_law.duration = Angle::new(v),
        "valves.intake_max_lift" => cfg.intake_law.max_lift = Length::new(v),
        "valves.exhaust_opening" => cfg.exhaust_law.opening = Angle::new(v),
        "valves.exhaust_duration" => cfg.exhaust_law.duration = Angle::new(v),
        "valves.exhaust_max_lift" => cfg.exhaust_law.max_lift = Length::new(v),
        "inertia.flywheel" => cfg.crank.j0 = v,
        "ecu.enabled" => cfg.ecu.enabled = v >= 0.5,
        "ecu.closed_loop" => cfg.ecu.closed_loop = v >= 0.5,
        "ecu.learning" => cfg.ecu.learning = v >= 0.5,
        "ecu.gain" => cfg.ecu.gain = v,
        "ecu.limit" => cfg.ecu.limit = v,
        "ecu.learning_rate" => cfg.ecu.learning_rate = v,
        "ecu.switching" => cfg.ecu.sensor = if v >= 0.5 { crate::ecu::LambdaSensor::Switching } else { crate::ecu::LambdaSensor::Wideband },
        "ecu.sensor_time" => cfg.ecu.sensor_time = v.max(1e-3),
        "ecu.sensor_heating" => cfg.ecu.sensor_heating = v,
        "ecu.injector_error" => cfg.ecu.injector_error = v,
        "thermal.ambient_temperature" => cfg.ambient_temperature = v,
        "thermal.acceleration" => cfg.thermal_acceleration = v.max(1.0),
        "simulation.rate_multiplier" => cfg.rate_multiplier = crate::engine::config::snap_rate(v),
        "simulation.cell_scale" => cfg.cell_scale = v.clamp(crate::engine::config::MIN_CELL_SCALE, crate::engine::config::MAX_CELL_SCALE),
        "simulation.precision" => cfg.apply_precision(v >= 0.5),
        "heat.law" => cfg.wall_heat = crate::heat::bargende::WallHeatLaw::ALL[(v.max(0.0) as usize).min(2)].0,
        "heat.surface_split" => cfg.surface_split = (v >= 0.5).then_some(crate::engine::config::SURFACE_SPLIT_LITERATURE),
        "simulation.double_precision" => cfg.double_precision = v >= 0.5,
        "simulation.multirate" => cfg.multirate = v >= 0.5,
        "simulation.valve_substeps" => cfg.valve_substeps = v >= 0.5,
        "simulation.threads" => cfg.threads = v.round().clamp(0.0, 16.0) as usize,
        "simulation.thermal_step" => cfg.thermal_step = v.clamp(1e-5, 1e-2),
        _ => {
            let (kind, name, field) = pipe_name(id).ok_or_else(|| tf!("unknown parameter '{id}'"))?;
            let d = cfg.ducts.as_mut().ok_or(t!("no ducts"))?;
            match (kind, field) {
                ("pipe", "length") => {
                    let i = d.pipes.iter().position(|p| p.name == name).ok_or(t!("unknown pipe"))?;
                    // A silencer keeps its perforated share of the pipe.
                    let k = v / d.pipes[i].length;
                    for f in d.perforates.iter_mut().filter(|f| f.pipe == i) {
                        f.range = (f.range.0 * k, f.range.1 * k);
                    }
                    d.pipes[i].length = v;
                }
                ("silencer", _) => {
                    let pipes = &d.pipes;
                    let f = &mut d.perforates.iter_mut().find(|f| pipes[f.pipe].name == name).ok_or(t!("unknown silencer"))?.perforate;
                    match (field, &mut f.absorbent) {
                        ("porosity", _) => f.porosity = v,
                        ("fibre", a) => *a = (v >= 0.5).then(|| a.unwrap_or(crate::engine::ducts::SILENCER_FIBRE)),
                        ("resistivity", Some(a)) => a.resistivity = v,
                        ("thickness", Some(a)) => a.thickness = v,
                        _ => return Err(tf!("'{id}' needs a silencer with fibre")),
                    }
                }
                ("pipe", "diameter") => {
                    let p = d.pipes.iter_mut().find(|p| p.name == name).ok_or(t!("unknown pipe"))?;
                    let k = v / (0.5 * (p.d_left + p.d_right));
                    p.d_left *= k;
                    p.d_right *= k;
                }
                ("volume", "volume") => d.volumes.iter_mut().find(|x| x.name == name).ok_or(t!("unknown volume"))?.volume = v,
                ("pipe", "diameter_left") => d.pipes.iter_mut().find(|p| p.name == name).ok_or(t!("unknown pipe"))?.d_left = v,
                ("pipe", "diameter_right") => d.pipes.iter_mut().find(|p| p.name == name).ok_or(t!("unknown pipe"))?.d_right = v,
                ("throttle", _) | ("filter", _) => {
                    use crate::engine::ducts::DuctLink as L;
                    let i = d.pipes.iter().position(|p| p.name == name).ok_or(t!("unknown pipe"))?;
                    for l in &mut d.links {
                        match l {
                            L::Throttle { a, bore, shaft_diameter, .. } if a.pipe == i && kind == "throttle" => {
                                if field == "bore" { *bore = v } else { *shaft_diameter = v.min(0.5 * *bore) }
                            }
                            L::Filter { a, filter, .. } if a.pipe == i && kind == "filter" => {
                                if field == "area" { filter.area = v } else { filter.rated_dp = v }
                            }
                            _ => {}
                        }
                    }
                }
                ("turbo", "size") => {
                    let turbo = d.turbos.iter_mut().find(|x| x.name == name).ok_or(t!("unknown turbo"))?;
                    let k = (v / turbo.compressor.tip_diameter).powi(2);
                    crate::engine::ducts::turbo::scale_turbo(turbo, k);
                }
                ("orifice", "diameter") => {
                    let i = d.pipes.iter().position(|p| p.name == name).ok_or(t!("unknown pipe"))?;
                    for l in &mut d.links {
                        if let crate::engine::ducts::DuctLink::Orifice { a, diameter, .. } = l {
                            if a.pipe == i {
                                *diameter = v;
                            }
                        }
                    }
                }
                ("valve", "threshold") => {
                    let i = d.pipes.iter().position(|p| p.name == name).ok_or(t!("unknown pipe"))?;
                    for l in &mut d.links {
                        if let crate::engine::ducts::DuctLink::Valve { a, threshold, .. } = l {
                            if a.pipe == i {
                                *threshold = v.max(0.0);
                            }
                        }
                    }
                }
                ("valve", "discharge") => {
                    let i = d.pipes.iter().position(|p| p.name == name).ok_or(t!("unknown pipe"))?;
                    d.set_discharge(i, crate::engine::ducts::Discharge::from_index(v.max(0.0).round() as usize));
                }
                _ => return Err(tf!("unknown parameter '{id}'")),
            }
        }
    }
    Ok(())
}

/// Applies a [`ApplyKind::Hot`] parameter to a running engine (its configuration copy and the live
/// state that mirrors it). Returns false if the parameter needs a rebuild or is unknown.
pub fn apply_hot(e: &mut Engine, id: &str, v: f64) -> bool {
    let hot = registry(&e.cfg).iter().any(|s| s.id == id && s.apply == ApplyKind::Hot);
    if !hot || set(&mut e.cfg, id, v).is_err() {
        return false;
    }
    match id {
        "controls.throttle" => {
            if let Some(d) = &mut e.ducts {
                d.throttle = e.cfg.throttle;
            }
        }
        "controls.idle_throttle" => {
            if let Some(d) = &mut e.ducts {
                d.idle = e.cfg.idle_throttle;
            }
        }
        "mixture.duct_combustion" => {
            let lim = e.cfg.duct_combustion.then(|| crate::combustion::flammability::phi_limits(&e.gas));
            if let Some(d) = &mut e.ducts {
                d.flame_limits = lim;
            }
        }
        "starter.free_speed" => e.starter.free_speed = e.cfg.starter.free_speed,
        "starter.stall_torque" => e.starter.stall_torque = e.cfg.starter.stall_torque,
        "starter.battery_voltage" => e.starter.battery_voltage = e.cfg.starter.battery_voltage,
        "simulation.threads" => e.set_threads(e.cfg.threads),
        "thermal.acceleration" => {
            e.walls.net.set_capacity_scale(e.cfg.thermal_acceleration);
            if let Some(d) = &mut e.ducts {
                d.set_capacity_scale(e.cfg.thermal_acceleration);
            }
        }
        _ => {
            // Type of discharge of a blow-off valve: the running ducts have their own copy.
            if let (Some(("valve", name, "discharge")), Some(d)) = (pipe_name(id), &mut e.ducts) {
                if let Some(i) = d.sys.pipes.iter().position(|p| p.name == name) {
                    std::sync::Arc::make_mut(&mut d.sys).set_discharge(i, crate::engine::ducts::Discharge::from_index(v.max(0.0).round() as usize));
                }
            }
        }
    }
    true
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cfg() -> EngineConfig {
        EngineConfig::from_toml(include_str!("../../../presets/single_cylinder_4t_si_ducts.toml")).unwrap()
    }

    #[test]
    fn valve_size_keeps_the_plug_in_place_or_is_refused() {
        let mut c = EngineConfig::from_toml(include_str!("../../../presets/inline4_4t_si.toml")).unwrap();
        let (plug, valve) = (c.layout.plugs[0], c.layout.valves[0]);
        // Smaller valves: nothing else moves, the plug gains room.
        set(&mut c, "valves.intake_diameter", 28e-3).unwrap();
        assert!((get(&c, "valves.intake_diameter").unwrap() - 28e-3).abs() < 1e-12);
        assert_eq!(c.layout.plugs[0], plug);
        assert_eq!((c.layout.valves[0].x, c.layout.valves[0].y), (valve.x, valve.y));
        assert!(c.layout.valves[0].stem_diameter.si() < valve.stem_diameter.si());
        assert!((get(&c, "valves.exhaust_diameter").unwrap() - 27e-3).abs() < 1e-12, "the other side is unchanged");
        // Far too large for the bore: refused, configuration untouched.
        let before = c.layout.clone();
        assert!(set(&mut c, "valves.intake_diameter", 60e-3).is_err());
        assert_eq!(c.layout, before);
        c.layout.validate(c.min_bridge).unwrap();
    }

    #[test]
    fn registry_is_consistent_and_readable() {
        let c = cfg();
        let r = registry(&c);
        let mut ids: Vec<_> = r.iter().map(|p| p.id.clone()).collect();
        ids.sort();
        ids.dedup();
        assert_eq!(ids.len(), r.len(), "duplicate ids");
        for p in &r {
            assert!(p.min < p.max, "{}", p.id);
            let v = get(&c, &p.id).unwrap_or_else(|| panic!("get {}", p.id));
            assert!(v.is_finite(), "{}", p.id);
        }
        assert!(r.iter().any(|p| p.id == "pipe.header.length"));
        // Fuel parameters follow the fuel system.
        assert!(!r.iter().any(|p| p.id == "fuel_system.main_jet"));
        let carb = EngineConfig::from_toml(include_str!("../../../presets/single_cylinder_4t_si_carb.toml")).unwrap();
        let rc = registry(&carb);
        for p in rc.iter().filter(|p| p.id.starts_with("fuel_system.")) {
            assert!(get(&carb, &p.id).unwrap().is_finite(), "{}", p.id);
        }
        let mut c2 = carb.clone();
        set(&mut c2, "fuel_system.main_jet", 1.3e-3).unwrap();
        assert!((get(&c2, "fuel_system.main_jet").unwrap() - 1.3e-3).abs() < 1e-15);
        assert!(set(&mut c.clone(), "fuel_system.main_jet", 1e-3).is_err());
        let pfi = EngineConfig::from_toml(include_str!("../../../presets/inline4_4t_si.toml")).unwrap();
        assert!(registry(&pfi).iter().any(|p| p.id == "fuel_system.start_of_injection"));
        // Turbo: valve thresholds.
        let tb = EngineConfig::from_toml(include_str!("../../../presets/inline4_4t_si_turbo.toml")).unwrap();
        let rt = registry(&tb);
        assert!((get(&tb, "valve.wg_pipe.threshold").unwrap() - 0.7e5).abs() < 1e-6);
        for p in &rt {
            assert!(get(&tb, &p.id).unwrap_or_else(|| panic!("get {}", p.id)).is_finite(), "{}", p.id);
        }
        // Diesel: no spark parameters, combustion and quantity parameters instead.
        let dsl = EngineConfig::from_toml(include_str!("../../../presets/single_cylinder_4t_diesel.toml")).unwrap();
        let rd = registry(&dsl);
        assert!(!rd.iter().any(|p| p.id == "ignition.advance"));
        for p in &rd {
            assert!(get(&dsl, &p.id).unwrap_or_else(|| panic!("get {}", p.id)).is_finite(), "{}", p.id);
        }
        // Two-stroke: no valve parameters, port timings instead.
        let ts = EngineConfig::from_toml(include_str!("../../../presets/single_cylinder_2t_125_gp.toml")).unwrap();
        let rt = registry(&ts);
        assert!(!rt.iter().any(|p| p.id.starts_with("valves.")));
        for p in &rt {
            assert!(get(&ts, &p.id).unwrap_or_else(|| panic!("get {}", p.id)).is_finite(), "{}", p.id);
        }
        assert!((get(&ts, "port.exhaust.opens").unwrap().to_degrees() - 81.0).abs() < 1e-6);
        assert!((get(&ts, "port.intake.opens").unwrap().to_degrees() - 210.0).abs() < 1e-6);
        assert!((get(&ts, "two_stroke.crankcase_compression_ratio").unwrap() - 1.5).abs() < 1e-12);
        let mut ts2 = ts.clone();
        set(&mut ts2, "port.exhaust.opens", 85f64.to_radians()).unwrap();
        assert!((get(&ts2, "port.exhaust.opens").unwrap().to_degrees() - 85.0).abs() < 1e-6);
    }

    #[test]
    fn set_rederives_dependent_data() {
        let mut c = cfg();
        set(&mut c, "geometry.stroke", 0.09).unwrap();
        assert!((c.kin.displacement() - std::f64::consts::PI / 4.0 * 0.086 * 0.086 * 0.09).abs() < 1e-9);
        set(&mut c, "ignition.n_plugs", 2.0).unwrap();
        assert_eq!(c.layout.plugs.len(), 2);
        set(&mut c, "pipe.header.diameter", 0.05).unwrap();
        assert!((get(&c, "pipe.header.diameter").unwrap() - 0.05).abs() < 1e-12);
        assert!(set(&mut c, "geometry.compression_ratio", 40.0).is_err());
        assert!(set(&mut c, "nope", 1.0).is_err());
    }

    #[test]
    fn spark_plug_moves_are_validated() {
        let mut c = cfg();
        let n = c.layout.plugs.len();
        assert!(n >= 1);
        let x0 = get(&c, "plug.1.x").unwrap();
        // A small move keeps every bridge.
        let y0 = get(&c, "plug.1.y").unwrap();
        set(&mut c, "plug.1.y", y0 + 0.5e-3).unwrap();
        assert!((get(&c, "plug.1.x").unwrap() - x0).abs() < 1e-15);
        // Onto a valve centre: rejected, configuration unchanged.
        let v = c.layout.valves[0];
        let before = c.clone();
        let mut trial = c.clone();
        let rx = set(&mut trial, "plug.1.x", v.x.si());
        let ry = set(&mut trial, "plug.1.y", v.y.si());
        assert!(rx.is_err() || ry.is_err(), "a plug on a valve centre must be rejected");
        let outside = 0.6 * c.kin.bore.si();
        assert!(set(&mut c, "plug.1.x", outside).is_err(), "outside the bore");
        assert_eq!(c.layout, before.layout);
        assert!(registry(&c).iter().any(|p| p.id == "plug.1.x"));
        assert!(get(&c, &format!("plug.{}.y", n + 1)).is_none());
    }

    /// The pointer may be anywhere: the plug takes a place that is accepted, the pointer's own when it is free,
    /// and never one farther than another free place.
    #[test]
    fn a_plug_goes_to_the_nearest_free_place() {
        for f in std::fs::read_dir(concat!(env!("CARGO_MANIFEST_DIR"), "/../../presets")).unwrap() {
            let cfg = EngineConfig::from_toml(&std::fs::read_to_string(f.unwrap().path()).unwrap()).unwrap();
            let r = 0.5 * cfg.kin.bore.si();
            let grid = |n: i32| (-n..=n).flat_map(move |i| (-n..=n).map(move |j| (1.2 * r * f64::from(i) / f64::from(n), 1.2 * r * f64::from(j) / f64::from(n))));
            for k in 0..cfg.layout.plugs.len() {
                let fits = |p: (f64, f64)| set_plug(&mut cfg.clone(), k, p.0, p.1).is_ok();
                let free: Vec<(f64, f64)> = grid(30).filter(|p| fits(*p)).collect();
                for q in grid(7) {
                    let p = nearest_plug(&cfg, k, q.0, q.1).unwrap_or_else(|| panic!("{}: no place for plug {k}", cfg.name));
                    assert!(fits(p), "{}: {p:?} is refused (pointer {q:?})", cfg.name);
                    let d = |a: (f64, f64)| (a.0 - q.0).hypot(a.1 - q.1);
                    if fits(q) {
                        assert_eq!(p, q);
                    }
                    let other = free.iter().map(|&a| d(a)).fold(f64::INFINITY, f64::min);
                    assert!(d(p) <= other + 1e-6, "{}: {p:?} at {} from {q:?}, a free place at {other}", cfg.name, d(p));
                }
            }
        }
    }

    /// As for the plugs: the injector goes where the pointer is, or to the nearest free place.
    #[test]
    fn the_injector_goes_to_the_nearest_free_place() {
        let cfg = EngineConfig::from_toml(include_str!("../../../presets/single_cylinder_4t_diesel.toml")).unwrap();
        let r = 0.5 * cfg.kin.bore.si();
        let grid = |n: i32| (-n..=n).flat_map(move |i| (-n..=n).map(move |j| (1.2 * r * f64::from(i) / f64::from(n), 1.2 * r * f64::from(j) / f64::from(n))));
        let fits = |p: (f64, f64)| set_injector(&mut cfg.clone(), p.0, p.1).is_ok();
        let free: Vec<(f64, f64)> = grid(30).filter(|p| fits(*p)).collect();
        for q in grid(7) {
            let p = nearest_injector(&cfg, q.0, q.1).expect("a place");
            assert!(fits(p), "{p:?} is refused (pointer {q:?})");
            let d = |a: (f64, f64)| (a.0 - q.0).hypot(a.1 - q.1);
            if fits(q) {
                assert_eq!(p, q);
            }
            assert!(d(p) <= free.iter().map(|&a| d(a)).fold(f64::INFINITY, f64::min) + 1e-6, "{p:?} from {q:?}");
        }
    }

    #[test]
    fn injector_moves_are_validated() {
        let mut c = EngineConfig::from_toml(include_str!("../../../presets/single_cylinder_4t_diesel.toml")).unwrap();
        assert!(c.layout.injector.is_some(), "a diesel gets an injector");
        c.layout.validate_injector(c.min_bridge).unwrap();
        assert!(registry(&c).iter().any(|p| p.id == "injector.x" && p.group == "Carburant"));
        assert!(!registry(&c).iter().any(|p| p.id == "fuel_system.injector_distance"));
        // A half-millimetre step from the placed point: accepted in at least one direction.
        let (x0, y0) = (get(&c, "injector.x").unwrap(), get(&c, "injector.y").unwrap());
        let legal = [(0.5e-3, 0.0), (-0.5e-3, 0.0), (0.0, 0.5e-3), (0.0, -0.5e-3)].into_iter().find(|&(dx, dy)| {
            let mut trial = c.clone();
            set(&mut trial, "injector.x", x0 + dx).is_ok() && set(&mut trial, "injector.y", y0 + dy).is_ok()
        });
        let (dx, dy) = legal.expect("a step from the placed injector is legal");
        set(&mut c, "injector.x", x0 + dx).unwrap();
        set(&mut c, "injector.y", y0 + dy).unwrap();
        assert!((get(&c, "injector.x").unwrap() - (x0 + dx)).abs() < 1e-15);
        // Onto a valve centre: refused (one of the two coordinates), configuration unchanged.
        let v = c.layout.valves[0];
        let mut trial = c.clone();
        let rx = set(&mut trial, "injector.x", v.x.si());
        let ry = set(&mut trial, "injector.y", v.y.si());
        assert!(rx.is_err() || ry.is_err(), "an injector on a valve centre must be rejected");
        // Outside the bore: refused, configuration untouched.
        let before = c.clone();
        let outside = 0.6 * c.kin.bore.si();
        let err = set(&mut c, "injector.x", outside).unwrap_err();
        assert!(err.contains("not inside the bore"), "{err}");
        assert_eq!(c.layout, before.layout);
        // Spark plugs and valves stay as they were: the diesel layout is the search result.
        assert!(c.layout.plugs.is_empty());
    }

    #[test]
    fn injector_is_on_every_direct_injection_engine() {
        let dir = concat!(env!("CARGO_MANIFEST_DIR"), "/../../presets");
        let mut presets: Vec<_> = std::fs::read_dir(dir).unwrap().map(|e| e.unwrap().path()).collect();
        presets.sort();
        let mut direct = 0;
        for path in presets.iter().filter(|p| p.extension().is_some_and(|e| e == "toml")) {
            let c = EngineConfig::load(path).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
            if c.two_stroke.is_some() {
                // No valves: the layout search does not apply.
                continue;
            }
            // Valves and plugs are those of the layout search, unless the preset gives their places: the injector changes
            // nothing else.
            if !std::fs::read_to_string(path).unwrap().contains("intake_x") {
                let r = c.with_counts(c.layout.intake_valves().count(), c.layout.exhaust_valves().count(), c.layout.plugs.len()).unwrap();
                assert_eq!(r.layout.valves, c.layout.valves, "{}", path.display());
                assert_eq!(r.layout.plugs, c.layout.plugs, "{}", path.display());
            }
            let is_direct = matches!(c.fuel_system.kind, crate::fuel::FuelSystemKind::DirectInjection);
            assert_eq!(c.layout.injector.is_some(), is_direct, "{}", path.display());
            if is_direct {
                direct += 1;
                c.layout.validate_injector(c.min_bridge).unwrap();
            }
        }
        assert!(direct >= 1);
        // The EPA two-litre direct-injection engine (validation data) gets one too.
        let epa = EngineConfig::from_toml(include_str!("../../../validation/epa_inline4_2.0l_di/engine.toml")).unwrap();
        assert!(epa.layout.injector.is_some());
        epa.layout.validate_injector(epa.min_bridge).unwrap();
    }

    #[test]
    fn injector_follows_the_fuel_system() {
        let mut c = EngineConfig::from_toml(include_str!("../../../presets/inline4_4t_si.toml")).unwrap();
        assert!(c.layout.injector.is_none());
        assert!(!registry(&c).iter().any(|p| p.id.starts_with("injector.")));
        assert!(registry(&c).iter().any(|p| p.id == "fuel_system.injector_distance"));
        let plugs = c.layout.plugs.clone();
        let valves = c.layout.valves.clone();
        set(&mut c, "fuel_system.type", 2.0).unwrap();
        assert!(c.layout.injector.is_some(), "direct injection adds the injector");
        c.layout.validate_injector(c.min_bridge).unwrap();
        assert!(registry(&c).iter().any(|p| p.id == "injector.x"));
        assert_eq!((c.layout.plugs.clone(), c.layout.valves.clone()), (plugs.clone(), valves.clone()));
        set(&mut c, "fuel_system.type", 1.0).unwrap();
        assert!(c.layout.injector.is_none(), "port injection removes it");
        assert!(get(&c, "fuel_system.injector_distance").is_some());
        set(&mut c, "fuel_system.injector_distance", 0.1).unwrap();
        assert!((get(&c, "fuel_system.injector_distance").unwrap() - 0.1).abs() < 1e-15);
        assert_eq!((c.layout.plugs.clone(), c.layout.valves.clone()), (plugs, valves));
    }

    #[test]
    fn piston_dome_allows_high_compression() {
        // 450 cc single: bore 97, stroke 60, CR 13.1 in the 18° pent-roof head of the preset.
        let mut c = cfg();
        let err = set(&mut c.clone(), "geometry.bore", 0.097).unwrap_err();
        assert!(err.contains("needs a piston dome of at least"), "{err}");
        set(&mut c, "chamber.dome_height", 11.5e-3).unwrap();
        set(&mut c, "geometry.bore", 0.097).unwrap();
        set(&mut c, "geometry.stroke", 0.060).unwrap();
        set(&mut c, "geometry.compression_ratio", 13.1).unwrap();
        assert!((get(&c, "chamber.dome_height").unwrap() - 11.5e-3).abs() < 1e-15);
        // A dome filling the roof leaves the clearance as a uniform gap (about 5 mm): the plug
        // (2 mm protrusion) clears it; at CR 40 the gap is 1.5 mm and the plug hits the piston.
        let mut full = c.clone();
        set(&mut full, "chamber.dome_height", c.chamber.max_roof_height()).unwrap();
        let err = set(&mut full, "geometry.compression_ratio", 40.0).unwrap_err();
        assert!(err.contains("spark plug"), "{err}");
        // Back to a flat crown: refused at CR 13.1, accepted at CR 7 (clearance 74 cc > roof 67 cc).
        assert!(set(&mut c.clone(), "chamber.dome_height", 0.0).is_err());
        set(&mut c, "geometry.compression_ratio", 7.0).unwrap();
        set(&mut c, "chamber.dome_height", 0.0).unwrap();
        assert_eq!(c.chamber.crown, crate::head::chamber::PistonCrown::Flat);
        assert!(registry(&c).iter().any(|p| p.id == "chamber.dome_height"));
    }

    #[test]
    fn valve_angles_shape_the_roof() {
        let deg = |x: f64| x.to_radians();
        let mut c = cfg();
        let (v0, gap0) = (c.chamber.roof_volume(), c.chamber.gap_for_volume(c.kin.clearance_volume()).unwrap());
        assert!((get(&c, "valves.intake_angle").unwrap() - deg(18.0)).abs() < 1e-12);
        set(&mut c, "valves.intake_angle", deg(12.0)).unwrap();
        assert!((get(&c, "valves.intake_angle").unwrap() - deg(12.0)).abs() < 1e-12);
        assert!((get(&c, "valves.exhaust_angle").unwrap() - deg(18.0)).abs() < 1e-12, "the other side is unchanged");
        // Flatter roof at the same compression ratio: the piston stops lower.
        assert!(c.chamber.roof_volume() < v0);
        assert!(c.chamber.gap_for_volume(c.kin.clearance_volume()).unwrap() > gap0);
        // Roof larger than the clearance volume: refused with the dome that would do, nothing changes.
        let before = c.clone();
        set(&mut c, "valves.exhaust_angle", deg(18.0)).unwrap();
        let mut tall = cfg();
        set(&mut tall, "valves.intake_angle", deg(19.0)).unwrap();
        let err = set(&mut tall, "valves.exhaust_angle", deg(30.0)).unwrap_err();
        assert!(err.contains("piston dome"), "{err}");
        assert_eq!(c.chamber, before.chamber);
        // Ridge over a valve centre: refused.
        let err = set(&mut c, "valves.intake_angle", deg(3.0)).unwrap_err();
        assert!(err.contains("ridge"), "{err}");
        assert_eq!(c.chamber, before.chamber);
        // A dome follows the roof down.
        set(&mut c, "geometry.compression_ratio", 9.0).unwrap();
        let top = c.chamber.max_roof_height();
        set(&mut c, "chamber.dome_height", top).unwrap();
        set(&mut c, "valves.exhaust_angle", deg(12.0)).unwrap();
        assert!(c.chamber.max_roof_height() < top);
        assert!((get(&c, "chamber.dome_height").unwrap() - c.chamber.max_roof_height()).abs() < 1e-12);
        // Flat heads and ported engines have no such setting.
        for text in [include_str!("../../../presets/single_cylinder_4t_diesel.toml"), include_str!("../../../presets/single_cylinder_2t_125_gp.toml")] {
            let mut c = EngineConfig::from_toml(text).unwrap();
            assert!(!registry(&c).iter().any(|p| p.id == "valves.intake_angle"));
            assert!(get(&c, "valves.intake_angle").is_none() && set(&mut c, "valves.intake_angle", deg(10.0)).is_err());
        }
        // Preset keys: one per side over the common one.
        let text = include_str!("../../../validation/reference/single_cylinder_4t_si.toml").replace("roof_angle =", "exhaust_valve_angle = \"14 deg\"\nroof_angle =");
        let c = EngineConfig::from_toml(&text).unwrap();
        assert!((get(&c, "valves.intake_angle").unwrap() - deg(18.0)).abs() < 1e-12);
        assert!((get(&c, "valves.exhaust_angle").unwrap() - deg(14.0)).abs() < 1e-12);
    }

    /// Until it is chosen the timing drive follows the number of cylinders; a choice is kept by a saved engine.
    #[test]
    fn timing_drive_is_a_chain_up_to_two_cylinders_until_it_is_chosen() {
        use crate::engine::config::CamDrive::{Belt, Chain};
        for (text, want) in [
            (include_str!("../../../presets/single_cylinder_4t_si_2v.toml"), Chain),
            (include_str!("../../../presets/v2_4t_si.toml"), Chain),
            (include_str!("../../../presets/inline3_4t_si.toml"), Belt),
        ] {
            let mut c = EngineConfig::from_toml(text).unwrap();
            assert_eq!(c.cam_drive(), want);
            // An engine saved before the setting existed has no such field.
            assert!(!c.to_saved().unwrap().contains("cam_drive"));
            let other = if want == Chain { Belt } else { Chain };
            set(&mut c, "valves.timing", f64::from(other == Chain)).unwrap();
            let back = EngineConfig::from_toml(&c.to_saved().unwrap()).unwrap();
            assert_eq!(back.cam_drive(), other);
            assert_eq!(get(&back, "valves.timing"), Some(f64::from(other == Chain)));
        }
        let text = include_str!("../../../presets/v2_4t_si.toml").replace("[valves]", "[valves]\ntiming = \"belt\"");
        assert_eq!(EngineConfig::from_toml(&text).unwrap().cam_drive(), Belt);
    }

    /// The thread count changes live (no rebuild): results do not depend on it.
    #[test]
    fn thread_count_is_hot() {
        let mut e = Engine::new(cfg(), 2000.0 * std::f64::consts::TAU / 60.0).unwrap();
        assert!(apply_hot(&mut e, "simulation.threads", 2.0));
        assert_eq!(e.ducts.as_ref().unwrap().threads(), 2);
        assert_eq!(get(&e.cfg, "simulation.threads").unwrap(), 2.0);
        for _ in 0..50 {
            e.step().unwrap();
        }
        assert!(apply_hot(&mut e, "simulation.threads", 1.0));
        assert_eq!(e.ducts.as_ref().unwrap().threads(), 1);
        e.step().unwrap();
    }
}
