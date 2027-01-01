//! Engine configuration built from a TOML preset.

use crate::{t, tf};
use super::ducts::DuctSystem;
use crate::cylinder::charge_motion::ChargeMotionConfig;
use crate::combustion::entrainment::{TurbulenceModel, TURBULENT_PRANDTL, ZIMONT_CONSTANT};
use crate::crank::CrankTrain;
use crate::flow::valve::{FlowTable, LiftLaw};
use crate::friction::chen_flynn::ChenFlynn;
use crate::fuel::FuelSystem;
use crate::twostroke::TwoStroke;
use crate::head::chamber::{Chamber, PistonCrown, RoofShape};
use crate::head::layout::{default_layout, HeadLayout, LayoutSpec};
use crate::heat::bargende::WallHeatLaw;
use crate::heat::woschni::Woschni;
use crate::kinematics::SliderCrank;
use crate::preset::{PresetError, Table};
use crate::thermal::engine_walls::{AirCooling, Blower, Cooling, ElectricFan, EngineWallsSpec};
use crate::thermal::materials::Material;
use crate::thermo::mixture::FuelSpec;
use crate::units::{Angle, Dim, Length, Mass};

/// Combustion model choice for a spark-ignition engine.
#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum CombustionKind {
    /// Turbulent entrainment with geometric flame fronts from every plug (default, §5.2).
    Flame,
    /// Wiebe law, duration scaled by the flame travel distance of the plug layout (§5.3).
    Wiebe,
    /// No combustion (motored engine).
    Motoring,
    /// Compression ignition of the injected fuel (architecture §12): Hardenberg & Hase delay,
    /// premixed Wiebe and mixing-controlled burning.
    Diesel,
}

/// Thermal initial condition.
#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum ThermalStart {
    /// All walls, coolant and oil at ambient temperature.
    Cold,
    /// Thermal steady state of the current operating point (computed at start-up).
    Warm,
}

/// Reservoir conditions at a port (milestone 1 has no ducts).
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Reservoir {
    /// Pressure, Pa.
    pub p: f64,
    /// Temperature, K.
    pub t: f64,
}

/// Arrangement of the cylinders around the crankshaft (drawing and source positions only: the
/// gas and crank dynamics depend on the firing angles alone, rigid crankshaft **[S]**).
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum Arrangement {
    /// All cylinders in one bank.
    Inline,
    /// Two banks separated by `bank_angle` (rad); odd-numbered cylinders on the left bank.
    V {
        /// Angle between the bank axes, rad.
        bank_angle: f64,
    },
    /// Two opposed banks (boxer / flat engine), odd-numbered cylinders on the left.
    Flat,
}

/// Engine cooling choice (architecture §23.5), independent of the engine type.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct CoolingConfig {
    /// Liquid or air cooling.
    pub cooling: Cooling,
    /// Electric radiator fan with thermoswitch (liquid cooling).
    pub fan: Option<ElectricFan>,
}

impl CoolingConfig {
    /// Copies the choice into the thermal model specification.
    pub fn apply(&self, spec: &mut EngineWallsSpec) {
        spec.cooling = self.cooling.clone();
        spec.fan = self.fan;
    }

    /// Reads `[cooling]`.
    ///
    /// ```toml
    /// [cooling]
    /// type = "liquid"              # liquid | air
    /// fan = true                   # liquid: electric fan with thermoswitch
    /// fan_on = "98 degC"
    /// fan_off = "93 degC"
    /// fan_air_speed = "6 m/s"
    /// fins_head = 16               # air: fin counts, height, thickness, material
    /// fins_barrel = 12
    /// fin_height = "40 mm"
    /// fin_thickness = "2.5 mm"
    /// fin_material = "aluminium"
    /// blower = true                # engine-driven cooling blower (shrouded engines)
    /// blower_air_speed = "30 m/s"  # air speed over the fins at blower_ref_speed
    /// blower_ref_speed = "3000 rpm"
    /// oil_cooler_ua = "0 W/K"
    /// ```
    fn from_table(t: &Table) -> Result<Self, PresetError> {
        let air = t.choice_or("cooling.type", &["liquid", "air"], "liquid")? == "air";
        let cooling = if air {
            let material = match t.choice_or("cooling.fin_material", &["aluminium", "cast_iron", "steel"], "aluminium")?.as_str() {
                "cast_iron" => Material::CastIron,
                "steel" => Material::CarbonSteel,
                _ => Material::AluminiumAlloy,
            };
            Cooling::Air(AirCooling {
                // Defaults: large air-cooled motorcycle cylinder, aluminium fins 30–45 mm high and
                // 2–3 mm thick at 7–10 mm pitch, i.e. about 0.5 m² of fin area for ~500 cc
                // (Biermann & Pinkel, NACA Report 488, 1934, fin proportions; Heywood 1988 §12.7;
                // typical, to verify). Smaller fins overheat at full load.
                fin_count_head: t.number_or("cooling.fins_head", 16.0)?.max(0.0) as usize,
                fin_count_barrel: t.number_or("cooling.fins_barrel", 12.0)?.max(0.0) as usize,
                fin_height: t.quantity_or("cooling.fin_height", Dim::Length, 0.040)?,
                fin_thickness: t.quantity_or("cooling.fin_thickness", Dim::Length, 0.0025)?,
                head_fin_width_ratio: if t.has("cooling.head_fin_width_ratio") {
                    Some(t.number("cooling.head_fin_width_ratio")?.clamp(1.0, 4.0))
                } else {
                    None
                },
                fin_material: material,
                blower: if t.boolean("cooling.blower").unwrap_or(false) {
                    Some(Blower {
                        // Shrouded engine-driven blowers deliver ≈ 25–40 m/s over the fins at mid
                        // speed (typical, to verify; Biermann & Pinkel, NACA Report 488, cooling-air
                        // velocities of the same order).
                        air_speed_at_ref: t.quantity_or("cooling.blower_air_speed", Dim::Velocity, 30.0)?,
                        ref_speed: t.quantity_or("cooling.blower_ref_speed", Dim::AngularVelocity, 3000.0 * std::f64::consts::TAU / 60.0)?,
                    })
                } else {
                    None
                },
                oil_cooler_ua: t.quantity_or("cooling.oil_cooler_ua", Dim::ThermalConductance, 0.0)?,
            })
        } else {
            Cooling::Liquid
        };
        // Usual automotive fan thermoswitch: on ≈ 95–100 °C, off 4–6 K lower (typical, to verify).
        let fan = (!air && t.boolean("cooling.fan").unwrap_or(false))
            .then(|| -> Result<ElectricFan, PresetError> {
                Ok(ElectricFan {
                    on_temperature: t.quantity_or("cooling.fan_on", Dim::Temperature, 371.15)?,
                    off_temperature: t.quantity_or("cooling.fan_off", Dim::Temperature, 366.15)?,
                    air_speed: t.quantity_or("cooling.fan_air_speed", Dim::Velocity, 6.0)?,
                })
            })
            .transpose()?;
        Ok(Self { cooling, fan })
    }
}

/// Place of one cylinder on the crankshaft.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct CylinderPlacement {
    /// Crank angle of this cylinder's firing TDC after the firing TDC of cylinder 1, rad, in
    /// [0, 4π). Its piston kinematics use the local angle θ − `firing_angle`.
    pub firing_angle: f64,
    /// Bank (0 = left / only bank, 1 = right bank).
    pub bank: usize,
    /// Position along the crankshaft axis from cylinder 1, m.
    pub axial: f64,
}

/// What stands between a cam and its valve.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub enum ValveDrive {
    /// Roller finger follower on a hydraulic lash adjuster (current car engines).
    #[default]
    Finger,
    /// Bucket tappet straight on the stem (motorcycle engines).
    Bucket,
}

/// What drives the camshafts from the crankshaft.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub enum CamDrive {
    /// Toothed belt, dry, behind a cover.
    #[default]
    Belt,
    /// Chain in oil, in a tunnel of the castings (motorcycle engines).
    Chain,
}

/// Complete description of a four-stroke SI engine with one or more identical cylinders.
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct EngineConfig {
    /// Duct network being drawn, while it is not complete: the engine runs with `ducts` meanwhile.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub duct_draft: Option<Box<super::ducts::draft::DuctDraft>>,
    /// Where the elements of the ducts are drawn. The simulation does not read it.
    #[serde(default, skip_serializing_if = "std::collections::BTreeMap::is_empty")]
    pub duct_places: super::ducts::draft::Places,
    /// How the cams drive the valves. It only changes the shapes drawn: the simulated lift is the law of the cam.
    #[serde(default)]
    pub valve_drive: ValveDrive,
    /// What drives the camshafts, for the shapes drawn only; `None`: see [`EngineConfig::cam_drive`].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cam_drive: Option<CamDrive>,
    /// Display name.
    pub name: String,
    /// Cylinders, in numbering order (cylinder 1 first).
    pub cylinders: Vec<CylinderPlacement>,
    /// Cylinder arrangement.
    pub arrangement: Arrangement,
    /// Crank kinematics.
    pub kin: SliderCrank,
    /// Combustion chamber geometry.
    pub chamber: Chamber,
    /// Valves and plugs.
    pub layout: HeadLayout,
    /// Minimum bridge used to validate the layout.
    pub min_bridge: Length,
    /// Intake cam law (shared by all intake valves).
    pub intake_law: LiftLaw,
    /// Exhaust cam law (shared by all exhaust valves).
    pub exhaust_law: LiftLaw,
    /// Two-stroke ports, crankcase pump and scavenging; `None` for a four-stroke engine.
    pub two_stroke: Option<TwoStroke>,
    /// Flow coefficients of the intake valves.
    pub flow_intake: FlowTable,
    /// Flow coefficients of the exhaust valves.
    pub flow_exhaust: FlowTable,
    /// Combustion model.
    pub combustion: CombustionKind,
    /// Spark advance before firing TDC at and above `advance_full_speed`, rad.
    pub advance: f64,
    /// Ignition cut above this speed (rev limiter), rad/s; infinite when absent.
    pub rev_limit: f64,
    /// Spark advance while cranking and at low speed (below `advance_start_speed`), rad.
    pub cranking_advance: f64,
    /// Speed below which `cranking_advance` applies, rad/s.
    pub advance_start_speed: f64,
    /// Speed from which `advance` applies (linear in between), rad/s.
    pub advance_full_speed: f64,
    /// Wiebe 0–100 % duration for a single central plug, rad.
    pub wiebe_duration: f64,
    /// Knock model enabled.
    pub knock: bool,
    /// Fuel octane number.
    pub octane: f64,
    /// Equivalence ratio of the fresh charge (premixed), or the target of the injection control unit.
    pub phi: f64,
    /// Fuel delivery (architecture §23.3).
    pub fuel_system: FuelSystem,
    /// Control unit: injection and ignition maps, lambda loop (architecture §36); off by default.
    pub ecu: crate::ecu::EcuConfig,
    /// Compression-ignition combustion parameters (used with [`CombustionKind::Diesel`]).
    pub diesel: crate::combustion::diesel::DieselModel,
    /// A charge outside the flammability limits at the spark is not lit (misfire) [SE].
    pub misfire: bool,
    /// Combustion of fuel–air mixture in the ducts (backfire, afterfire, architecture §23.4) [SE].
    pub duct_combustion: bool,
    /// Burned gas at chemical equilibrium ([`crate::thermo::equilibrium`]); `false`: complete combustion.
    pub dissociation: bool,
    /// Fuel.
    pub fuel: FuelSpec,
    /// Turbulence correlation of the flame model.
    pub turbulence: TurbulenceModel,
    /// Leading constant of the turbulent flame speed ([`crate::combustion::entrainment::turbulent_flame_speed`]).
    pub flame_constant: f64,
    /// Turbulent Prandtl number of the time a flame takes to develop after the spark
    /// ([`crate::combustion::entrainment::development_time`]).
    #[serde(default = "default_prandtl")]
    pub flame_prandtl: f64,
    /// Slowing down of the flame by the burned gas left in the charge or recirculated.
    #[serde(default)]
    pub dilution: crate::combustion::laminar_speed::DilutionLaw,
    /// Share of the fuel that escapes the flame (crevices, oil film, quenching) and leaves unburned.
    pub unburned_fuel: f64,
    /// Swirl, tumble and turbulence of the charge (architecture §38).
    pub charge_motion: ChargeMotionConfig,
    /// Law of the in-cylinder heat transfer while the valves are closed.
    #[serde(default)]
    pub wall_heat: WallHeatLaw,
    /// Woschni coefficients; `scale` applies to both laws.
    pub woschni: Woschni,
    /// Target cycle-mean split of the gas-side wall heat over head (with valves), piston and liner, or
    /// `None` for plain Woschni (one coefficient on every surface). See [`SURFACE_SPLIT_LITERATURE`].
    pub surface_split: Option<[f64; 3]>,
    /// Friction.
    pub friction: ChenFlynn,
    /// Crank-train inertia.
    pub crank: CrankTrain,
    /// Intake reservoir.
    pub intake: Reservoir,
    /// Exhaust reservoir.
    pub exhaust: Reservoir,
    /// Ambient temperature, K.
    pub ambient_temperature: f64,
    /// Ambient pressure, Pa (open pipe ends).
    pub ambient_pressure: f64,
    /// Intake and exhaust ducts (milestone 2). `None`: the ports open onto the constant-pressure
    /// reservoirs `intake` / `exhaust` (milestone 1).
    pub ducts: Option<DuctSystem>,
    /// Throttle opening, 0 (closed) to 1 (wide open).
    pub throttle: f64,
    /// Opening left by the idle stop screw when the throttle is released, 0..1.
    pub idle_throttle: f64,
    /// Standard deviation of ln(u′) from cycle to cycle (cyclic variability of the in-cylinder
    /// turbulence, **[SE]**); 0 disables it.
    pub cyclic_variability: f64,
    /// Seed of the cyclic-variability random sequence (deterministic).
    pub seed: u64,
    /// Electric starter.
    pub starter: super::starter::Starter,
    /// Automatic decompressor (acts on the first exhaust valve).
    pub decompressor: super::starter::Decompressor,
    /// Cooling.
    pub cooling: CoolingConfig,
    /// Thermal start.
    pub thermal_start: ThermalStart,
    /// Thermal acceleration factor (≥ 1).
    pub thermal_acceleration: f64,
    /// Threads stepping the pipes (0 = automatic from the cell count and the available cores).
    pub threads: usize,
    /// Internal rate = `rate_multiplier` × 48 kHz.
    pub rate_multiplier: f64,
    /// Factor on every pipe's cell size, in [`MIN_CELL_SCALE`, `MAX_CELL_SCALE`] (see
    /// [`EngineConfig::scaled_dx`]).
    pub cell_scale: f64,
    /// Re-solve the valve faces at each CFL sub-step of the port pipes (see
    /// [`crate::engine::duct_runtime::ValveCoupling`]); `false` holds the stage-averaged flux.
    pub valve_substeps: bool,
    /// Precision profile requested (see [`EngineConfig::apply_precision`]); informative once loaded,
    /// the numerical settings below carry the effect.
    pub precision: bool,
    /// Interior face fluxes of the pipes in double precision instead of single (see `pipe::faces`); on in
    /// the precision profile.
    pub double_precision: bool,
    /// Advances the pipes where a wave needs more than two steps to cross a cell every second step only (see
    /// `DuctRuntime::set_multirate`).
    pub multirate: bool,
    /// Wall thermal network step, s (architecture §3.3).
    pub thermal_step: f64,
    /// Flame table resolution (radius, gap).
    pub flame_table_size: (usize, usize),
}

/// Share of the fuel found unburned or partly burned in the exhaust gas of a warm spark-ignition engine: 1.5 to 2 %
/// (Cheng, Hamrin, Heywood, Hochgreb, Min and Norris 1993, SAE 932708).
pub const DEFAULT_UNBURNED_FUEL: f64 = 0.0175;
/// Tumble coefficient of the intake ports of a spark-ignition engine **[S]**.
pub const DEFAULT_TUMBLE: f64 = 0.15;
/// Value for the engines saved before this field.
fn default_prandtl() -> f64 {
    TURBULENT_PRANDTL
}

/// Swirl coefficient of the intake port of a diesel **[S]**.
pub const DEFAULT_SWIRL: f64 = 0.12;

/// Error text when the clearance volume is smaller than the chamber's fixed volume, with the piston
/// dome height that would make the compression ratio fit (if one can).
pub fn clearance_message(chamber: &Chamber, clearance: f64) -> String {
    let base = t!("compression ratio too high for the chamber shape (clearance volume below roof + bowl − dome volume)");
    match (chamber.crown, chamber.dome_height_for_volume(clearance)) {
        (PistonCrown::Bowl { .. }, _) | (_, None) => base.into(),
        (_, Some(h)) => tf!("{base}: needs a piston dome of at least {:.1} mm", h * 1e3),
    }
}

/// Puts a valve or a plug that is alone of its kind where the preset wants it (`valves.intake_x`, `valves.exhaust_x`,
/// `ignition.plug_x`, and the same with `_y`, 0 by default), instead of where the search of the layout put it.
fn place_items(t: &Table, layout: &mut HeadLayout, min_bridge: Length) -> Result<(), PresetError> {
    use crate::flow::valve::ValveKind;
    use crate::head::layout::LayoutError;
    let mut placed = None;
    for (name, what, kind) in [("valves.intake", "intake valves", Some(ValveKind::Intake)), ("valves.exhaust", "exhaust valves", Some(ValveKind::Exhaust)), ("ignition.plug", "spark plugs", None)] {
        let (kx, ky) = (format!("{name}_x"), format!("{name}_y"));
        if !t.has(&kx) {
            continue;
        }
        let (x, y) = (Length::new(t.quantity(&kx, Dim::Length)?), Length::new(t.quantity_or(&ky, Dim::Length, 0.0)?));
        let mut at: Vec<(&mut Length, &mut Length)> = match kind {
            Some(k) => layout.valves.iter_mut().filter(|v| v.kind == k).map(|v| (&mut v.x, &mut v.y)).collect(),
            None => layout.plugs.iter_mut().map(|p| (&mut p.x, &mut p.y)).collect(),
        };
        let value = at.len();
        let [(px, py)] = &mut at[..] else {
            return Err(PresetError::Invalid { key: kx, msg: LayoutError::CountOutOfRange { what, value, min: 1, max: 1 }.to_string() });
        };
        (**px, **py) = (x, y);
        placed = Some(kx);
    }
    match placed {
        Some(key) => layout.validate(min_bridge).map_err(|e| PresetError::Invalid { key, msg: e.to_string() }),
        None => Ok(()),
    }
}

/// Checks that every valve stands on the roof face of its side: unequal valve angles move the ridge of a
/// pent roof off the bore axis.
pub fn check_ridge(chamber: &Chamber, layout: &HeadLayout) -> Result<(), PresetError> {
    let Some(p) = chamber.pent() else { return Ok(()) };
    let ridge = p.ridge();
    if ridge == 0.0 {
        return Ok(());
    }
    // Room between the ridge and the centre of the valve that stands nearest to it.
    let room = layout.valves.iter().map(|v| if v.kind == crate::flow::valve::ValveKind::Intake { ridge - v.x.si() } else { v.x.si() - ridge }).fold(f64::MAX, f64::min);
    if room < 0.01 * chamber.bore.si() {
        return Err(PresetError::Invalid {
            key: "chamber".into(),
            msg: tf!("valve angles too different: the ridge of the roof, {:.1} mm off the bore axis, reaches the centre of a valve", ridge.abs() * 1e3),
        });
    }
    Ok(())
}

impl EngineConfig {
    /// Complete text of the engine as it is, settings changed since included, for [`EngineConfig::from_toml`].
    ///
    /// Unlike a preset, which is written by hand with units, it holds every field in SI units. A field added to
    /// the configuration later needs a `#[serde(default)]`, or the engines saved before cannot be read any more
    /// (`tests/saved.rs` checks it).
    pub fn to_saved(&self) -> Result<String, PresetError> {
        let invalid = |msg: String| PresetError::Invalid { key: "saved_engine".into(), msg };
        let state = toml::Value::try_from(self).map_err(|e| invalid(e.to_string()))?;
        let file = toml::Table::from_iter([("saved_engine".to_string(), state)]);
        let text = toml::to_string(&file).map_err(|e| invalid(e.to_string()))?;
        Ok(format!("# Engine saved by PistonForge {}. SI units.\n\n{text}", env!("CARGO_PKG_VERSION")))
    }

    /// Builds the configuration from a preset text, or from a saved engine ([`EngineConfig::to_saved`]).
    pub fn from_toml(text: &str) -> Result<Self, PresetError> {
        let t = Table::parse(text)?;
        if t.has("saved_engine") {
            #[derive(serde::Deserialize)]
            struct Saved {
                saved_engine: EngineConfig,
            }
            let mut c = toml::from_str::<Saved>(text)?.saved_engine;
            // Saved before the laws of architecture §39.3 and §39.7: they come with their own defaults.
            if !t.has("saved_engine.wall_heat") {
                c.wall_heat = WallHeatLaw::of(c.combustion);
                if (c.flame_constant - 0.70).abs() < 1e-9 {
                    c.flame_constant = ZIMONT_CONSTANT;
                }
            }
            // What the runtime cannot compute is refused here; the rest is reported by the application, the engine
            // still opens.
            if let Some(d) = &c.ducts {
                d.check_structure(c.cylinders.len())?;
            }
            c.duct_draft = c.duct_draft.filter(|d| d.is_sound());
            // Saved before the injector was positionable: a direct-injection engine gets one now.
            c.fit_injector();
            // Saved with maps that stop short of the limiter.
            if crate::ecu::has_ignition(&c) {
                c.ecu.fit_speeds(crate::ecu::map_top(&c));
            }
            return Ok(c);
        }
        let deg = |v: f64| Angle::new(v);
        let kin = SliderCrank::new(
            Length::new(t.quantity("geometry.bore", Dim::Length)?),
            Length::new(t.quantity("geometry.stroke", Dim::Length)?),
            Length::new(t.quantity("geometry.rod_length", Dim::Length)?),
            Length::new(t.quantity_or("geometry.pin_offset", Dim::Length, 0.0)?),
            t.number("geometry.compression_ratio")?,
        )
        .map_err(|e| PresetError::Invalid { key: "geometry".into(), msg: e.to_string() })?;

        let roof = match t.choice_or("chamber.roof", &["flat", "pent_roof", "hemispherical"], "flat")?.as_str() {
            "pent_roof" => {
                // One angle for both faces, or one per side.
                let side = |key: &str| -> Result<Angle, PresetError> {
                    let key = if t.has(key) { key } else { "chamber.roof_angle" };
                    let a = t.quantity(key, Dim::Angle)?;
                    if !(0.0..=std::f64::consts::FRAC_PI_3).contains(&a) {
                        return Err(PresetError::Invalid { key: key.into(), msg: t!("the valve angle must be between 0 and 60°").into() });
                    }
                    Ok(deg(a))
                };
                RoofShape::PentRoof { intake_angle: side("chamber.intake_valve_angle")?, exhaust_angle: side("chamber.exhaust_valve_angle")? }
            }
            "hemispherical" => RoofShape::Hemispherical,
            _ => RoofShape::Flat,
        };
        let crown = match t.choice_or("chamber.crown", &["flat", "bowl", "dome"], "flat")?.as_str() {
            "bowl" => PistonCrown::Bowl {
                diameter: Length::new(t.quantity("chamber.bowl_diameter", Dim::Length)?),
                depth: Length::new(t.quantity("chamber.bowl_depth", Dim::Length)?),
            },
            "dome" => PistonCrown::Dome { height: Length::new(t.quantity("chamber.dome_height", Dim::Length)?) },
            _ => PistonCrown::Flat,
        };
        let chamber = Chamber { bore: kin.bore, roof, crown };
        if let PistonCrown::Dome { height } = crown {
            let max = chamber.max_roof_height();
            if height.si() < 0.0 || height.si() > max + 1e-12 {
                return Err(PresetError::Invalid {
                    key: "chamber.dome_height".into(),
                    msg: tf!("dome height must be between 0 and the roof height ({:.2} mm)", max * 1e3),
                });
            }
        }
        if chamber.gap_for_volume(kin.clearance_volume()).is_none() {
            return Err(PresetError::Invalid { key: "geometry.compression_ratio".into(), msg: clearance_message(&chamber, kin.clearance_volume()) });
        }

        let combustion = match t.choice_or("ignition.model", &["flame", "wiebe", "motoring", "diesel"], "flame")?.as_str() {
            "wiebe" => CombustionKind::Wiebe,
            "motoring" => CombustionKind::Motoring,
            "diesel" => CombustionKind::Diesel,
            _ => CombustionKind::Flame,
        };
        let two_stroke_cycle = t.choice_or("engine.cycle", &["four_stroke", "two_stroke"], "four_stroke")? == "two_stroke";
        let min_bridge = Length::new(t.quantity_or("valves.min_bridge", Dim::Length, 3e-3)?);
        let n_plugs = t.count("ignition.n_plugs", 0, 4)?;
        if !matches!(combustion, CombustionKind::Motoring | CombustionKind::Diesel) && n_plugs == 0 {
            return Err(PresetError::Invalid { key: "ignition.n_plugs".into(), msg: t!("a spark-ignition engine needs at least one plug").into() });
        }
        let (layout, intake_law, exhaust_law, two_stroke) = if two_stroke_cycle {
            let ts = parse_two_stroke(&t, &kin)?;
            // No valves; the plugs on a circle around the bore axis (one plug: central).
            let plug_hole = Length::new(t.quantity_or("ignition.plug_hole_diameter", Dim::Length, 12e-3)?);
            let plugs = (0..n_plugs)
                .map(|k| {
                    let (rad, a) = if n_plugs == 1 { (0.0, 0.0) } else { (0.25 * kin.bore.si(), std::f64::consts::TAU * k as f64 / n_plugs as f64) };
                    crate::head::layout::SparkPlug {
                        x: Length::new(rad * a.cos()),
                        y: Length::new(rad * a.sin()),
                        protrusion: Length::new(2e-3),
                        advance_offset: Angle::new(0.0),
                    }
                })
                .collect();
            let layout = HeadLayout { bore: kin.bore, valves: Vec::new(), plugs, plug_hole_diameter: plug_hole, injector: None };
            // Cam laws are unused without valves.
            let none = LiftLaw {
                opening: deg(0.0),
                duration: deg(std::f64::consts::PI),
                max_lift: Length::new(1e-3),
                lash: Length::new(0.0),
                ramp_height: Length::new(0.0),
                ramp_duration: deg(0.1),
                acceleration_share: 0.27,
                cycle_angle: Angle::new(std::f64::consts::TAU),
            };
            (layout, none, none, Some(ts))
        } else {
            let spec = LayoutSpec {
            bore: kin.bore,
            n_intake: t.count("valves.n_intake", 1, 5)?,
            n_exhaust: t.count("valves.n_exhaust", 1, 4)?,
            n_plugs,
            intake_diameter: Length::new(t.quantity("valves.intake_diameter", Dim::Length)?),
            exhaust_diameter: Length::new(t.quantity("valves.exhaust_diameter", Dim::Length)?),
            intake_valve_mass: Mass::new(t.quantity("valves.intake_valve_mass", Dim::Mass)?),
            exhaust_valve_mass: Mass::new(t.quantity("valves.exhaust_valve_mass", Dim::Mass)?),
            plug_hole_diameter: Length::new(t.quantity_or("ignition.plug_hole_diameter", Dim::Length, 12e-3)?),
            min_bridge,
        };
            let mut layout = default_layout(&spec).map_err(|e| PresetError::Invalid { key: "valves".into(), msg: e.to_string() })?;
            place_items(&t, &mut layout, min_bridge)?;
            check_ridge(&chamber, &layout)?;
            let cycle = Angle::new(4.0 * std::f64::consts::PI);
            let law = |side: &str| -> Result<LiftLaw, PresetError> {
            // Timing of the full cam event, or at the valve lift `valves.timing_lift` of a data sheet.
            let reference = Length::new(t.quantity_or("valves.timing_lift", Dim::Length, 0.0)?);
            Ok(LiftLaw {
                opening: deg(t.quantity(&format!("valves.{side}_opening"), Dim::Angle)?),
                duration: deg(t.quantity(&format!("valves.{side}_duration"), Dim::Angle)?),
                max_lift: Length::new(t.quantity(&format!("valves.{side}_max_lift"), Dim::Length)?),
                lash: Length::new(t.quantity_or("valves.lash", Dim::Length, 0.15e-3)?),
                ramp_height: Length::new(t.quantity_or("valves.ramp_height", Dim::Length, 0.3e-3)?),
                ramp_duration: deg(t.quantity_or("valves.ramp_duration", Dim::Angle, 20f64.to_radians())?),
                acceleration_share: t.number_or("valves.acceleration_share", 0.27)?.clamp(0.1, 0.6),
                cycle_angle: cycle,
            }
            .with_timing_at(reference))
            };
            (layout, law("intake")?, law("exhaust")?, None)
        };

        let mut fuel = FuelSpec::by_key(&t.choice_or("mixture.fuel", &FuelSpec::KEYS, "isooctane")?).expect("checked key");
        // Analysis of a given fuel.
        fuel.lhv = t.quantity_or("mixture.lower_heating_value", Dim::SpecificEnergy, fuel.lhv)?;
        fuel.h = fuel.c * t.number_or("mixture.hydrogen_to_carbon", fuel.h / fuel.c)?;
        if combustion == CombustionKind::Diesel && fuel.name != "n-dodecane" {
            return Err(PresetError::Invalid { key: "mixture.fuel".into(), msg: t!("the diesel combustion model needs mixture.fuel = \"ndodecane\"").into() });
        }
        let thermal_start = match t.choice_or("thermal.start", &["warm", "cold"], "warm")?.as_str() {
            "cold" => ThermalStart::Cold,
            _ => ThermalStart::Warm,
        };
        let ambient = t.quantity_or("thermal.ambient_temperature", Dim::Temperature, 298.15)?;

        let cycle_angle = if two_stroke.is_some() { std::f64::consts::TAU } else { 4.0 * std::f64::consts::PI };
        let (cylinders, arrangement) = parse_cylinders(&t, kin.bore.si(), cycle_angle)?;
        let n_cyl = cylinders.len();
        if combustion != CombustionKind::Diesel && !t.has("ignition.advance") {
            return Err(PresetError::Missing("ignition.advance".into()));
        }
        let precision = bool_or(&t, "simulation.precision", false);
        let ducts = DuctSystem::from_table(&t, ambient, n_cyl)?;
        let fuel_system = FuelSystem::from_table(&t, ducts.as_ref(), ambient, fuel.rho_liquid)?;
        let mut cfg = Self {
            name: t.string("name").unwrap_or_else(|_| "unnamed".into()),
            cylinders,
            arrangement,
            kin,
            chamber,
            layout,
            min_bridge,
            intake_law,
            exhaust_law,
            two_stroke,
            flow_intake: FlowTable::default_intake(),
            flow_exhaust: FlowTable::default_exhaust(),
            combustion,
            advance: t.quantity_or("ignition.advance", Dim::Angle, if combustion == CombustionKind::Diesel { 0.0 } else { f64::NAN })?,
            // Ignition systems retard the spark at cranking so that early combustion does not kick
            // the engine backwards (typical 5–10° BTDC; manufacturer advance curves, to verify).
            rev_limit: t.quantity_or("ignition.rev_limit", Dim::AngularVelocity, f64::INFINITY)?,
            cranking_advance: t.quantity_or("ignition.cranking_advance", Dim::Angle, 10f64.to_radians())?,
            advance_start_speed: t.quantity_or("ignition.advance_start_speed", Dim::AngularVelocity, 800.0 * std::f64::consts::TAU / 60.0)?,
            advance_full_speed: t.quantity_or("ignition.advance_full_speed", Dim::AngularVelocity, 1800.0 * std::f64::consts::TAU / 60.0)?,
            wiebe_duration: t.quantity_or("ignition.wiebe_duration", Dim::Angle, 60f64.to_radians())?,
            knock: bool_or(&t, "ignition.knock", true),
            octane: t.number_or("mixture.octane", fuel.octane)?,
            phi: t.number_or("mixture.phi", 1.0)?,
            fuel_system,
            diesel: {
                let d = crate::combustion::diesel::DieselModel::default();
                crate::combustion::diesel::DieselModel {
                    cetane: t.number_or("diesel.cetane", d.cetane)?,
                    premixed_duration: t.quantity_or("diesel.premixed_duration", Dim::Angle, d.premixed_duration)?,
                    mixing: t.number_or("diesel.mixing_constant", d.mixing)?,
                }
            },
            // Built from the finished configuration, below.
            ecu: crate::ecu::EcuConfig::placeholder(),
            misfire: bool_or(&t, "mixture.misfire", true),
            duct_combustion: bool_or(&t, "mixture.duct_combustion", true),
            dissociation: bool_or(&t, "mixture.dissociation", true),
            fuel,
            turbulence: TurbulenceModel::default(),
            duct_draft: None,
            duct_places: Default::default(),
            valve_drive: if t.choice_or("valves.drive", &["finger", "bucket"], "finger")? == "bucket" { ValveDrive::Bucket } else { ValveDrive::Finger },
            cam_drive: match t.choice_or("valves.timing", &["auto", "belt", "chain"], "auto")?.as_str() {
                "belt" => Some(CamDrive::Belt),
                "chain" => Some(CamDrive::Chain),
                _ => None,
            },
            flame_constant: t.number_or("ignition.flame_speed_constant", ZIMONT_CONSTANT)?,
            flame_prandtl: TURBULENT_PRANDTL,
            dilution: {
                use crate::combustion::laminar_speed::DilutionLaw;
                let name = t.choice_or("ignition.dilution_law", &DilutionLaw::ALL.map(|(_, n)| n), "bhattacharya")?;
                let known = DilutionLaw::ALL.iter().find(|(_, n)| *n == name);
                known.map(|(l, _)| *l).ok_or_else(|| PresetError::Invalid { key: "ignition.dilution_law".into(), msg: format!("unknown law '{name}'") })?
            },
            unburned_fuel: t.number_or("ignition.unburned_fuel", DEFAULT_UNBURNED_FUEL)?.clamp(0.0, 0.2),
            charge_motion: {
                // Port coefficients **[S]**, to be measured on a flow bench: tumble ports for spark ignition,
                // a swirl port for the diesel (tumble ratio 1–1.5 and swirl ratio about 2 at valve closing).
                let diesel = combustion == CombustionKind::Diesel;
                ChargeMotionConfig {
                    enabled: t.choice_or("charge_motion.model", &["cascade", "algebraic"], "cascade")? == "cascade",
                    tumble: t.number_or("charge_motion.tumble_coefficient", if diesel { 0.0 } else { DEFAULT_TUMBLE })?,
                    swirl: t.number_or("charge_motion.swirl_coefficient", if diesel { DEFAULT_SWIRL } else { 0.0 })?,
                }
            },
            wall_heat: {
                let default = WallHeatLaw::of(combustion);
                let name = |law: WallHeatLaw| WallHeatLaw::ALL.iter().find(|l| l.0 == law).map_or("", |l| l.1);
                let key = t.choice_or("heat.law", &WallHeatLaw::ALL.map(|l| l.1), name(default))?;
                WallHeatLaw::ALL.iter().find(|l| l.1 == key).map_or(default, |l| l.0)
            },
            woschni: Woschni::default(),
            surface_split: if bool_or(&t, "heat.surface_split", true) { Some(SURFACE_SPLIT_LITERATURE) } else { None },
            friction: {
                let d = ChenFlynn::default();
                ChenFlynn {
                    a: t.quantity_or("friction.constant", Dim::Pressure, d.a)?,
                    b: t.number_or("friction.peak_pressure", d.b)?,
                    // Given in bar·s/m and bar·s²/m².
                    c: t.number_or("friction.speed", d.c / 1e5)? * 1e5,
                    d: t.number_or("friction.speed_squared", d.d / 1e5)? * 1e5,
                }
            },
            crank: CrankTrain {
                j0: t.quantity("inertia.flywheel", Dim::Inertia)?,
                m_alt: t.quantity("inertia.reciprocating_mass", Dim::Mass)?,
            },
            intake: Reservoir {
                p: t.quantity_or("boundaries.intake_pressure", Dim::Pressure, crate::units::P_STD.0)?,
                t: t.quantity_or("boundaries.intake_temperature", Dim::Temperature, ambient)?,
            },
            exhaust: Reservoir {
                p: t.quantity_or("boundaries.exhaust_pressure", Dim::Pressure, crate::units::P_STD.0)?,
                t: t.quantity_or("boundaries.exhaust_temperature", Dim::Temperature, 900.0)?,
            },
            ambient_temperature: ambient,
            ambient_pressure: t.quantity_or("boundaries.ambient_pressure", Dim::Pressure, crate::units::P_STD.0)?,
            ducts,
            throttle: t.quantity_or("controls.throttle", Dim::Ratio, 1.0)?.clamp(0.0, 1.0),
            idle_throttle: t.quantity_or("controls.idle_throttle", Dim::Ratio, 0.0)?.clamp(0.0, 1.0),
            cyclic_variability: t.number_or("ignition.cyclic_variability", 0.0)?.max(0.0),
            seed: t.number_or("simulation.seed", 1.0)? as u64,
            decompressor: {
                let d = super::starter::Decompressor::default();
                super::starter::Decompressor {
                    enabled: t.boolean("starter.decompressor").unwrap_or(false),
                    lift: t.quantity_or("starter.decompressor_lift", Dim::Length, d.lift)?,
                    start: -t.quantity_or("starter.decompressor_from_btdc", Dim::Angle, -d.start)?,
                    end: -t.quantity_or("starter.decompressor_to_btdc", Dim::Angle, -d.end)?,
                    cut_out_speed: t.quantity_or("starter.decompressor_cut_out", Dim::AngularVelocity, d.cut_out_speed)?,
                }
            },
            starter: {
                let d = super::starter::Starter::default();
                let v = t.quantity_or("starter.nominal_voltage", Dim::Voltage, d.nominal_voltage)?;
                super::starter::Starter {
                    free_speed: t.quantity_or("starter.free_speed", Dim::AngularVelocity, d.free_speed)?,
                    stall_torque: t.quantity_or("starter.stall_torque", Dim::Torque, d.stall_torque)?,
                    nominal_voltage: v,
                    battery_voltage: t.quantity_or("starter.battery_voltage", Dim::Voltage, v)?,
                    ..d
                }
            },
            cooling: CoolingConfig::from_table(&t)?,
            thermal_start,
            thermal_acceleration: t.number_or("thermal.acceleration", 1.0)?.max(1.0),
            threads: t.number_or("simulation.threads", 0.0)?.clamp(0.0, 16.0) as usize,
            rate_multiplier: snap_rate(t.number_or("simulation.rate_multiplier", if precision { PRECISION.rate_multiplier } else { 2.0 })?),
            cell_scale: t
                .number_or("simulation.cell_scale", if precision { PRECISION.cell_scale } else { 1.0 })?
                .clamp(MIN_CELL_SCALE, MAX_CELL_SCALE),
            valve_substeps: bool_or(&t, "simulation.valve_substeps", true),
            precision,
            double_precision: bool_or(&t, "simulation.double_precision", precision),
            multirate: bool_or(&t, "simulation.multirate", REAL_TIME.multirate),
            thermal_step: t
                .quantity_or("simulation.thermal_step", Dim::Time, if precision { PRECISION.thermal_step } else { REAL_TIME.thermal_step })?
                .clamp(1e-5, 1e-2),
            flame_table_size: if precision { PRECISION.flame_table_size } else { REAL_TIME.flame_table_size },
        };
        cfg.ecu = crate::ecu::EcuConfig::from_table(&t, &cfg)?;
        // Direct injection: the nozzle at the preset place when both keys are given, else where the
        // layout leaves room (see `fit_injector`).
        match (t.has("fuel_system.injector_x"), t.has("fuel_system.injector_y")) {
            (true, true) => {
                let x = Length::new(t.quantity("fuel_system.injector_x", Dim::Length)?);
                let y = Length::new(t.quantity("fuel_system.injector_y", Dim::Length)?);
                if matches!(cfg.fuel_system.kind, crate::fuel::FuelSystemKind::DirectInjection) {
                    cfg.layout.injector = Some(crate::head::layout::HeadInjector { x, y });
                    cfg.layout.validate_injector(cfg.min_bridge).map_err(|e| PresetError::Invalid {
                        key: "fuel_system.injector_x".into(),
                        msg: e.to_string(),
                    })?;
                }
            }
            (false, false) => {}
            _ => return Err(PresetError::Invalid { key: "fuel_system.injector_x".into(), msg: t!("the injector needs both injector_x and injector_y").into() }),
        }
        cfg.fit_injector();
        Ok(cfg)
    }

    /// Keeps the direct injector consistent with the fuel system. Direct injection: the injector
    /// stays where it is while it validates, otherwise (or when there is none) it is placed by
    /// [`HeadLayout::place_injector`] (diesel: near the axis, petrol: near the intake edge). Any
    /// other fuel system: no injector.
    pub fn fit_injector(&mut self) {
        if !matches!(self.fuel_system.kind, crate::fuel::FuelSystemKind::DirectInjection) {
            self.layout.injector = None;
            return;
        }
        let kept = self.layout.injector.is_some() && self.layout.validate_injector(self.min_bridge).is_ok();
        if !kept {
            let central = self.combustion == CombustionKind::Diesel;
            self.layout.place_injector(central, self.min_bridge);
        }
    }

    /// What drives the camshafts: the choice made for this engine, or else a chain up to two cylinders, as on
    /// motorcycles, and a belt beyond.
    pub fn cam_drive(&self) -> CamDrive {
        self.cam_drive.unwrap_or(if self.cylinders.len() > 2 { CamDrive::Belt } else { CamDrive::Chain })
    }

    /// Length of one engine cycle, rad: 4π (four-stroke) or 2π (two-stroke).
    pub fn cycle_angle(&self) -> f64 {
        if self.two_stroke.is_some() { std::f64::consts::TAU } else { 4.0 * std::f64::consts::PI }
    }

    /// Crankshaft revolutions per cycle (2 or 1).
    pub fn revolutions_per_cycle(&self) -> f64 {
        self.cycle_angle() / std::f64::consts::TAU
    }

    /// Spark advance at crank speed `omega` (rad/s): advance curve of the ignition system.
    pub fn effective_advance(&self, omega: f64) -> f64 {
        let w = omega.abs();
        if w <= self.advance_start_speed || self.advance_full_speed <= self.advance_start_speed {
            if w <= self.advance_start_speed { self.cranking_advance } else { self.advance }
        } else if w >= self.advance_full_speed {
            self.advance
        } else {
            let x = (w - self.advance_start_speed) / (self.advance_full_speed - self.advance_start_speed);
            self.cranking_advance + x * (self.advance - self.cranking_advance)
        }
    }

    /// Loads a preset file.
    pub fn load(path: impl AsRef<std::path::Path>) -> Result<Self, PresetError> {
        let text = std::fs::read_to_string(path.as_ref())
            .map_err(|e| PresetError::Invalid { key: path.as_ref().display().to_string(), msg: e.to_string() })?;
        Self::from_toml(&text)
    }

    /// Replaces the duct network by an edited one. Pipes are matched by name: the carburettor keeps
    /// its pipes when others were removed before them.
    pub fn set_ducts(&mut self, ducts: super::ducts::DuctSystem) -> Result<(), PresetError> {
        if let (crate::fuel::FuelSystemKind::Carburettor(list), Some(old)) = (&mut self.fuel_system.kind, &self.ducts) {
            for k in list {
                for p in [&mut k.venturi, &mut k.inlet, &mut k.idle_port] {
                    let name = &old.pipes[p.pipe].name;
                    let needed = || PresetError::Invalid { key: "pipe".into(), msg: tf!("the carburettor needs '{name}'") };
                    p.pipe = ducts.pipes.iter().position(|q| q.name == *name).ok_or_else(needed)?;
                }
                // Its slide stays just downstream of its venturi.
                let slide = |l: &super::ducts::DuctLink| matches!(l, super::ducts::DuctLink::Throttle { b, .. } if *b == k.idle_port);
                if !ducts.links.iter().any(slide) {
                    let name = &ducts.pipes[k.idle_port.pipe].name;
                    return Err(PresetError::Invalid { key: "pipe".into(), msg: tf!("the carburettor needs its slide before '{name}'") });
                }
            }
        }
        self.ecu.sensor_pipes.retain(|p| ducts.pipes.iter().any(|q| q.name == *p));
        self.ducts = Some(ducts);
        // Whatever was being drawn was a change of the former network.
        self.duct_draft = None;
        Ok(())
    }

    /// Rebuilds the head layout with new valve / plug counts (keeps diameters and masses).
    pub fn with_counts(&self, n_intake: usize, n_exhaust: usize, n_plugs: usize) -> Result<Self, PresetError> {
        let first = |exhaust: bool| {
            self.layout
                .valves
                .iter()
                .find(|v| matches!(v.kind, crate::flow::valve::ValveKind::Exhaust) == exhaust)
                .cloned()
                .expect("layout has both valve kinds")
        };
        let (vi, ve) = (first(false), first(true));
        let spec = LayoutSpec {
            bore: self.kin.bore,
            n_intake,
            n_exhaust,
            n_plugs,
            intake_diameter: vi.head_diameter,
            exhaust_diameter: ve.head_diameter,
            intake_valve_mass: vi.mass,
            exhaust_valve_mass: ve.mass,
            plug_hole_diameter: self.layout.plug_hole_diameter,
            min_bridge: self.min_bridge,
        };
        let mut c = self.clone();
        // The injector is kept where it is while it still validates (see `fit_injector`).
        let injector = self.layout.injector;
        c.layout = default_layout(&spec).map_err(|e| PresetError::Invalid { key: "valves".into(), msg: e.to_string() })?;
        c.layout.injector = injector;
        check_ridge(&c.chamber, &c.layout)?;
        c.fit_injector();
        Ok(c)
    }
}

/// Reads `[engine]`: cylinder count, arrangement and firing order (defaults: one cylinder).
///
/// Two-stroke data (`engine.cycle = "two_stroke"`):
///
/// ```toml
/// [two_stroke]
/// crankcase_compression_ratio = 1.5
/// scavenging = "YAM1"             # perfect_mixing | UNIFLOW | SCRE | YAM1 | YAM6 | CD | QUBCR (Blair 1990, Fig. 3.14)
/// # scavenging_slope = -1.6, scavenging_intercept = 0.2   # custom Blair characteristic
/// power_valve_drop = "4 mm"       # optional exhaust power valve
/// power_valve_from = "6000 rpm"
/// power_valve_to = "9000 rpm"
/// reed_petals = 6                 # optional reed valve; with an intake port, both in series
/// reed_material = "carbon_fibre"  # steel | glass_fibre | carbon_fibre (Fleck et al. via Blair 1990 §6.3.1)
/// reed_thickness = "0.6 mm"
/// reed_width = "23 mm"
/// reed_length = "38 mm"
/// reed_port_area = "1468 mm2"
///
/// [[port]]
/// kind = "exhaust"                # exhaust | transfer | intake
/// count = 1
/// width = "41 mm"                 # effective width of each port
/// opens = "81 deg"                # crank angle after TDC (intake: on the up stroke, e.g. "262 deg")
/// top_radius = "12 mm"
/// bottom_radius = "12 mm"
/// # height = "27 mm"              # default: fully open at BDC (intake: at TDC)
/// # cd = 0.75                     # Blair 1990, ProgList 5.1 [SE]
/// ```
fn parse_two_stroke(t: &Table, kin: &SliderCrank) -> Result<TwoStroke, PresetError> {
    use crate::twostroke::{Crankcase, Port, PortKind, PowerValve, Reed, Scavenging};
    let invalid = |key: &str, msg: String| PresetError::Invalid { key: key.into(), msg };
    let mut ports = Vec::new();
    for (i, p) in t.tables("port")?.iter().enumerate() {
        let key = |k: &str| format!("port[{i}].{k}");
        let kind = match p.choice("kind", &["exhaust", "transfer", "intake"]).map_err(|_| invalid(&key("kind"), t!("exhaust | transfer | intake").into()))?.as_str() {
            "exhaust" => PortKind::Exhaust,
            "transfer" => PortKind::Transfer,
            _ => PortKind::Intake,
        };
        let top = p.quantity_or("top_radius", Dim::Length, 0.0)?;
        let bottom = p.quantity_or("bottom_radius", Dim::Length, 0.0)?;
        let (lead, trail) = if kind == PortKind::Intake { (bottom, top) } else { (top, bottom) };
        let height = if p.has("height") { Some(p.quantity("height", Dim::Length)?) } else { None };
        // Discharge coefficient of the ports in Blair's engine model (ProgList 5.1: 0.75 for the
        // exhaust and transfer ports and for the inlet port) [SE].
        ports.push(Port::from_timing(
            kin,
            kind,
            p.count("count", 1, 16)?,
            p.quantity("width", Dim::Length)?,
            p.quantity("opens", Dim::Angle)?,
            height,
            lead,
            trail,
            p.number_or("cd", 0.75)?,
        ));
    }
    if !ports.iter().any(|p| p.kind == PortKind::Exhaust) || !ports.iter().any(|p| p.kind == PortKind::Transfer) {
        return Err(invalid("port", t!("a two-stroke engine needs exhaust and transfer ports").into()));
    }
    let scavenging = if t.has("two_stroke.scavenging_slope") {
        Scavenging::Blair { m: t.number("two_stroke.scavenging_slope")?, c: t.number_or("two_stroke.scavenging_intercept", 0.0)? }
    } else {
        let name = t.string("two_stroke.scavenging").unwrap_or_else(|_| "perfect_mixing".into());
        if name == "perfect_mixing" {
            Scavenging::PerfectMixing
        } else {
            Scavenging::blair_cylinder(&name).ok_or_else(|| invalid("two_stroke.scavenging", tf!("unknown cylinder '{name}'")))?
        }
    };
    let reed = if t.has("two_stroke.reed_petals") {
        // Petal materials measured by Fleck et al. (SAE 871654) in three-point bending, as reported by
        // Blair 1990 §6.3.1: steel 207 GPa / 7800 kg/m³, glass fibre 21.5 GPa / 1850 kg/m³, carbon
        // fibre 20.8 GPa / 1380 kg/m³.
        let (e, rho) = match t.choice_or("two_stroke.reed_material", &["steel", "glass_fibre", "carbon_fibre"], "steel")?.as_str() {
            "glass_fibre" => (21.5e9, 1850.0),
            "carbon_fibre" => (20.8e9, 1380.0),
            _ => (207e9, 7800.0),
        };
        Some(Reed {
            petals: t.count("two_stroke.reed_petals", 1, 16)?,
            width: t.quantity("two_stroke.reed_width", Dim::Length)?,
            length: t.quantity("two_stroke.reed_length", Dim::Length)?,
            thickness: t.quantity("two_stroke.reed_thickness", Dim::Length)?,
            young: t.quantity_or("two_stroke.reed_young", Dim::Pressure, e)?,
            density: t.number_or("two_stroke.reed_density", rho)?,
            port_area: t.quantity("two_stroke.reed_port_area", Dim::Area)?,
            // Stop plate at a tip lift of 0.3 × length (Blair 1990 eq. 6.3.12).
            max_lift_ratio: t.number_or("two_stroke.reed_max_lift_ratio", 0.3)?,
            // No checked source for the modal damping of a reed petal: illustrative [SE].
            damping: t.number_or("two_stroke.reed_damping", 0.05)?,
            cd: t.number_or("two_stroke.reed_cd", 0.75)?,
        })
    } else {
        if !ports.iter().any(|p| p.kind == PortKind::Intake) {
            return Err(invalid("port", t!("without a reed valve the crankcase needs an intake port").into()));
        }
        None
    };
    let power_valve = if t.has("two_stroke.power_valve_drop") {
        Some(PowerValve {
            max_drop: t.quantity("two_stroke.power_valve_drop", Dim::Length)?,
            from_speed: t.quantity("two_stroke.power_valve_from", Dim::AngularVelocity)?,
            to_speed: t.quantity("two_stroke.power_valve_to", Dim::AngularVelocity)?,
        })
    } else {
        None
    };
    Ok(TwoStroke {
        ports,
        crankcase: Crankcase::from_ratio(kin, t.number("two_stroke.crankcase_compression_ratio")?),
        reed,
        scavenging,
        power_valve,
    })
}

/// ```toml
/// [engine]
/// cylinders = 4
/// arrangement = "inline"          # inline | v | flat
/// bank_angle = "90 deg"           # v only
/// firing_order = [1, 3, 4, 2]     # even firing: 720°/N between consecutive firings
/// # firing_angles = ["0 deg", "270 deg", ...]   # per cylinder, overrides firing_order (uneven firing)
/// cylinder_pitch = "95 mm"        # bore spacing along the crankshaft
/// ```
fn parse_cylinders(t: &Table, bore: f64, cycle: f64) -> Result<(Vec<CylinderPlacement>, Arrangement), PresetError> {
    let invalid = |key: &str, msg: String| PresetError::Invalid { key: key.into(), msg };
    let n = if t.has("engine.cylinders") { t.count("engine.cylinders", 1, 32)? } else { 1 };
    let arrangement = match t.choice_or("engine.arrangement", &["inline", "v", "flat"], "inline")?.as_str() {
        "v" => Arrangement::V { bank_angle: t.quantity_or("engine.bank_angle", Dim::Angle, 90f64.to_radians())? },
        "flat" => Arrangement::Flat,
        _ => Arrangement::Inline,
    };
    let firing: Vec<f64> = if t.has("engine.firing_angles") {
        let a = t.strings("engine.firing_angles")?;
        if a.len() != n {
            return Err(invalid("engine.firing_angles", tf!("{} angles for {n} cylinders", a.len())));
        }
        a.iter()
            .map(|s| {
                crate::units::parse_quantity(s, Dim::Angle)
                    .map(|x| x.rem_euclid(cycle))
                    .map_err(|source| PresetError::Unit { key: "engine.firing_angles".into(), source })
            })
            .collect::<Result<_, _>>()?
    } else {
        let order: Vec<usize> = if t.has("engine.firing_order") {
            t.numbers("engine.firing_order")?.iter().map(|&x| x as usize).collect()
        } else {
            (1..=n).collect()
        };
        let mut sorted = order.clone();
        sorted.sort_unstable();
        if sorted != (1..=n).collect::<Vec<_>>() {
            return Err(invalid("engine.firing_order", tf!("must be a permutation of 1..{n}")));
        }
        let mut f = vec![0.0; n];
        for (k, &c) in order.iter().enumerate() {
            f[c - 1] = k as f64 * cycle / n as f64;
        }
        // Cylinder 1 is the angle reference.
        let f0 = f[0];
        f.iter().map(|x| (x - f0).rem_euclid(cycle)).collect()
    };
    // Bore pitch ≈ 1.1–1.25 B in production blocks (Heywood 1988 §1.8, order of magnitude) [typical].
    let pitch = t.quantity_or("engine.cylinder_pitch", Dim::Length, 1.15 * bore)?;
    Ok((place_cylinders(&firing, arrangement, pitch), arrangement))
}

/// Places cylinders of firing angles `firing` (rad): one bank, or two with the odd-numbered cylinders on the left.
pub(crate) fn place_cylinders(firing: &[f64], arrangement: Arrangement, pitch: f64) -> Vec<CylinderPlacement> {
    let two_banks = !matches!(arrangement, Arrangement::Inline);
    firing
        .iter()
        .enumerate()
        .map(|(i, &firing_angle)| CylinderPlacement {
            firing_angle,
            bank: if two_banks { i % 2 } else { 0 },
            axial: if two_banks { (i / 2) as f64 * pitch + (i % 2) as f64 * 0.5 * pitch } else { i as f64 * pitch },
        })
        .collect()
}

/// Published split of the gas-side heat transfer over the combustion chamber walls: head 37.6–39.8 %,
/// piston 33.5–34.7 %, liner 26.7–27.7 % (mid-range values here: 38.7 / 34.1 / 27.2 %) **[SE]**.
///
/// Source: A. Broatch, X. Margot, J. García-Tiscar, J. Escalona, "Validation and Analysis of Heat
/// Losses Prediction Using Conjugate Heat Transfer Simulation for an Internal Combustion Engine", SAE
/// Technical Paper 2019-24-0091, 2019 (spark-ignition engine, conjugate heat transfer validated against
/// measurements), as tabulated and used to tune per-surface Woschni multipliers of a light-duty DISI
/// engine in Z. Mills, C. Finney, J. A. Haynes, A. Trofimov, H. Wang, D. T. Pierce, "Impact of
/// Materials Properties on Higher-Temperature Engine Operation", SAE Int. J. Adv. & Curr. Prac. in
/// Mobility 4(2), 2021, doi:10.4271/2021-01-1142, Table 2 (same tuning procedure as here). The valves
/// are counted with the head [S]. Woschni (SAE 670931) applies one coefficient to every surface, which
/// over-weights the liner, exposed longest during the expansion.
pub const SURFACE_SPLIT_LITERATURE: [f64; 3] = [0.387, 0.341, 0.272];

/// Smallest factor on the pipe cell sizes.
pub const MIN_CELL_SCALE: f64 = 0.25;

/// Numerical settings of a fidelity profile.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct NumericalProfile {
    /// Internal rate multiplier of 48 kHz.
    pub rate_multiplier: f64,
    /// Factor on the pipe cell sizes.
    pub cell_scale: f64,
    /// Wall thermal network step, s.
    pub thermal_step: f64,
    /// Flame table resolution (radius, gap).
    pub flame_table_size: (usize, usize),
    /// Pipe face fluxes in double precision.
    pub double_precision: bool,
    /// Pipes with slow waves advanced every second step only.
    pub multirate: bool,
}

/// Real-time profile: 48 kHz, preset cells, walls every millisecond (architecture §3.3, §14).
pub const REAL_TIME: NumericalProfile = NumericalProfile { rate_multiplier: 1.0, cell_scale: 1.0, thermal_step: 1.0e-3, flame_table_size: (64, 32), double_precision: false, multirate: false };

/// Precision profile, for physical accuracy at the expense of real time (scientific use).
///
/// - 192 kHz with half-size cells: the CFL step of the finest hot exhaust cells (15 to 20 mm,
///   `|u| + a` up to about 1000 m/s, `0.8 dx / (|u| + a)` = 12 to 16 µs) exceeds the internal step
///   (5.2 µs), so the pipes need no sub-step and every face (valves, junctions, volumes, throttle) is
///   re-solved at every step: the explicit coupling is then consistent at the acoustic time scale.
///   The ten-cells-per-wavelength resolution of the ducts doubles (about 2.4 kHz cold, 3.2 kHz hot).
/// - Wall network every 0.1 ms (ten times the real-time rate; the cyclic wall temperature swing is
///   still not resolved, architecture §6.1 **[S]**).
/// - Flame tables at twice the resolution in radius and gap.
///
/// About 16 times the cost of the real-time profile (8 times the steps, half the cells). The
/// discretisation error left can be estimated with [`crate::engine::convergence`].
pub const PRECISION: NumericalProfile = NumericalProfile { rate_multiplier: 4.0, cell_scale: 0.5, thermal_step: 1.0e-4, flame_table_size: (128, 64), double_precision: true, multirate: false };

impl EngineConfig {
    /// Applies the precision profile (`true`) or the real-time profile (`false`) to the numerical
    /// settings. Each setting stays adjustable afterwards.
    pub fn apply_precision(&mut self, on: bool) {
        let p = if on { PRECISION } else { REAL_TIME };
        self.precision = on;
        self.double_precision = p.double_precision;
        self.multirate = p.multirate;
        self.rate_multiplier = p.rate_multiplier;
        self.cell_scale = p.cell_scale;
        self.thermal_step = p.thermal_step;
        self.flame_table_size = p.flame_table_size;
    }
}
/// Largest factor on the pipe cell sizes.
pub const MAX_CELL_SCALE: f64 = 3.0;

impl EngineConfig {
    /// Cell size of a pipe of `length` whose preset asks for `dx`, after the global factor
    /// [`EngineConfig::cell_scale`].
    ///
    /// The cost of the 1D solver grows as `1/dx²` (cells times CFL sub-steps), so a factor of 1.5
    /// divides it by about 2.2, at the price of the acoustic resolution: about ten cells per wavelength
    /// are needed for plane waves (architecture §7.4), so the highest well-resolved duct frequency falls
    /// in proportion to the factor **[S]**. A pipe that has at least three cells keeps at least three,
    /// so short ports and silencer sections keep a resolved interior.
    pub fn scaled_dx(&self, length: f64, dx: f64) -> f64 {
        let scaled = dx * self.cell_scale;
        if length / dx >= 3.0 { scaled.min(length / 3.0) } else { scaled }
    }
}

/// Lowest internal rate multiplier (20 kHz).
///
/// Accuracy relative to 48 kHz (converged cycles, IMEP), with the valve faces re-solved at each CFL
/// sub-step of the port pipes ([`EngineConfig::valve_substeps`]): ducted single cylinder -0.4 % at
/// 4000 rpm and -0.2 % at 7000 rpm for 24 and 20 kHz (holding the stage-averaged flux instead: -6 % and
/// -24 % at 20 kHz); inline-4 at 4000 rpm -2 % at 24 kHz and -3 % at 20 kHz, an error of the explicit
/// first-order coupling of the cylinders and the small collector volumes to the frozen pipe end states,
/// which only a smaller step reduces **[S]**. At 16 kHz the ducted single cylinder still diverges: the
/// junction and volume faces are held over the CFL sub-steps too. Reducing the step until no pipe needs
/// a sub-step (the precision profile, [`PRECISION`]) re-solves every face at every step.
pub const MIN_RATE_MULTIPLIER: f64 = 20.0 / 48.0;
/// Highest internal rate multiplier (192 kHz).
pub const MAX_RATE_MULTIPLIER: f64 = 4.0;

/// Internal rate multiplier of 48 kHz, clamped to [20, 192] kHz.
///
/// Any rate in the range is accepted: the sound is converted to 48 kHz by exact half-band stages at
/// 24, 48, 96 and 192 kHz and by a band-limited resampler otherwise. A rate within 0.25 kHz of one of
/// those four is moved onto it. Below 48 kHz the gas dynamics are still resolved to ~1.5 kHz by the duct
/// cells, but the sound has no content above about 0.45 times the internal rate, and the boundary
/// coupling loses accuracy (see [`MIN_RATE_MULTIPLIER`]) **[S]**. Above 48 kHz the computation is finer
/// and slower (offline).
pub fn snap_rate(x: f64) -> f64 {
    let x = if x.is_finite() { x.clamp(MIN_RATE_MULTIPLIER, MAX_RATE_MULTIPLIER) } else { 1.0 };
    for exact in [0.5, 1.0, 2.0, 4.0] {
        if (x - exact).abs() * 48.0 < 0.25 {
            return exact;
        }
    }
    x
}

fn bool_or(t: &Table, path: &str, default: bool) -> bool {
    t.boolean(path).unwrap_or(default)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_lone_valve_and_plug_go_where_the_preset_wants() {
        let two = include_str!("../../../../presets/single_cylinder_4t_si_2v.toml");
        let c = EngineConfig::from_toml(two).unwrap();
        let places: Vec<_> = c.layout.valves.iter().map(|v| (v.x.mm(), v.y.mm())).chain(c.layout.plugs.iter().map(|p| (p.x.mm(), p.y.mm()))).collect();
        for (p, x) in places.iter().zip([-20.0, 27.0, 4.5]) {
            assert!((p.0 - x).abs() < 1e-9 && p.1 == 0.0, "{places:?}");
        }
        // On top of the plug, and for one of two valves: refused.
        assert!(EngineConfig::from_toml(&two.replace("intake_x = \"-20 mm\"", "intake_x = \"0 mm\"")).is_err());
        assert!(EngineConfig::from_toml(&two.replace("n_exhaust = 1", "n_exhaust = 2")).is_err());
    }
}
