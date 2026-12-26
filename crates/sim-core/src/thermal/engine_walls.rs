//! Multi-cylinder thermal model of the engine structure, coolant and oil (architecture §6.2–§6.3, §10).
//!
//! # Scope and conventions
//!
//! All values in [`EngineWallsSpec`] are **per-cylinder shares** of a typical four-cylinder engine
//! (masses, coolant volume, jacket areas, pump flow, radiator UA). The model builds
//! `spec.cylinders` identical cylinders; the shared nodes (coolant, oil) get `N ×` the per-cylinder
//! share. With `cylinders = 1`, liquid cooling and no electric fan the network is exactly the
//! original single-cylinder model. Gas heat (Woschni, §4.7) and valve flow heat are deposited by the
//! caller on the nodes of each [`CylinderWalls`], via `walls.net.deposit(node, energy)`, before each
//! [`EngineWalls::step`].
//!
//! Units: SI throughout, raw `f64` (m, kg, J/K, W/K, K, rad/s, m/s), temperatures in kelvin.
//!
//! # Nodes
//! Per cylinder: head face (skin), head bulk, liner segments (default 3, from the deck downward),
//! piston crown, one node per valve, intake and exhaust port walls, block section. Shared: coolant
//! (liquid cooling only; one well-mixed node), oil sump, and the ambient boundary.
//!
//! # Links
//! - conduction G = kA/e: head face–bulk, liner–block, liner axial, port–head, valve guide;
//! - piston–liner rings/skirt, distributed over the segments [SE];
//! - piston–oil oil-jet cooling [SE];
//! - valve–head seat conductance, **only while the valve is seated** [SE];
//! - neighbouring cylinders `i`, `i+1` (inline/bank chain [S]): head bulk–head bulk and block–block with
//!   `cylinder_pitch_conductance` (see the field documentation);
//! - oil–block contact for every cylinder (oil sump) [SE]; oil–coolant exchange (liquid cooling, oil
//!   cooler and galleries, `oil_coolant_conductance`) [SE]; oil to ambient through the sump, max(natural, forced
//!   flat-plate convection at half the air speed) on `N ×` the area share [SE];
//! - **Liquid cooling**: head bulk and block to coolant (Dittus-Boelter jacket coefficient on the
//!   per-cylinder flow share, updated each step); coolant to ambient through the radiator (ε-NTU
//!   crossflow unmixed, Incropera 2011 §11.4, UA and air capacity `N ×`) × thermostat fraction;
//!   head bulk and block to ambient: natural convection plus radiation; thermostat with first-order lag;
//!   optional electric fan with thermoswitch hysteresis.
//! - **Air cooling** ([`Cooling::Air`]): no coolant node. Head bulk and block of each cylinder exchange
//!   with ambient through finned surfaces (see [`crate::thermal::air_cooling`]); conductances are
//!   recomputed every step from the air speed `max(ram, blower)` and the surface temperature. The oil
//!   exchanges with the ambient additionally through an oil cooler.
//!
//! # Radiator air flow
//! Without an electric fan (`fan = None`) the air factor of the radiator is the legacy
//! `fan_air_factor + (1 − fan_air_factor)·v/20 m/s`, capped at 1 (the constant floor stands for a
//! permanent fan or test-cell air). With an [`ElectricFan`] the floor is dropped and the factor is
//! `min(1, v_eff/20 m/s)` with `v_eff = max(vehicle air speed, fan speed while the fan is on)`.
//!
//! # Simplifications [S]
//! Coolant properties are frozen at the initial temperature for the heat capacity; boiling and
//! the pressure cap are not modelled; the liner is lumped as one wall per segment; jacket heat
//! transfer uses Dittus-Boelter even in the transition range (Re 2300–10⁴) and a laminar floor Nu = 3.66;
//! the cylinders are a chain (each links to its neighbours only); the two end cylinders of a
//! multi-cylinder engine have an extra bare end face of area (bore + 2·wall)² on head bulk and block,
//! exposed to the air (natural convection and radiation, or the finned-surface h when air cooled).

use crate::thermal::air_cooling::{AirProperties, AirSideModel, FinnedSurface};
use crate::thermal::convection::{dittus_boelter, nusselt_to_h};
use crate::thermal::coolant::{CoolantKind, CoolantProperties, Radiator, Thermostat};
use crate::thermal::materials::Material;
use crate::thermal::network::{LinkId, NodeId, ThermalNetwork};
use std::f64::consts::PI;

/// Laminar fully developed Nusselt number for constant wall temperature in a circular tube
/// (Incropera 2011, Table 8.1; used as a floor when the coolant flow is laminar or absent).
const NU_LAMINAR_CONSTANT_WALL: f64 = 3.66;

/// Reference air speed at which the radiator UA and the oil cooler UA are specified, m/s
/// (typical road speed, 72 km/h) [S].
const REF_AIR_SPEED: f64 = 20.0;

/// Exponent of the air-side oil-cooler conductance with air speed: UA ∝ v^0.6, close to the
/// Re^0.5–0.62 of the Churchill-Bernstein cross-flow law (Incropera 2011 eq. 7.56) [SE, to verify].
const OIL_COOLER_SPEED_EXPONENT: f64 = 0.6;

/// Lower air speed used for the oil cooler (natural/ambient draught), m/s [S].
const OIL_COOLER_MIN_SPEED: f64 = 0.5;

/// Specification of one valve of the cylinder head.
#[derive(Debug, Clone, PartialEq)]
pub struct WallValveSpec {
    /// `true` for an exhaust valve (stainless steel), `false` for an intake valve (carbon steel) [typical].
    pub exhaust: bool,
    /// Valve mass, kg. Typical 0.05–0.1 kg for a 30–35 mm intake head [typical].
    pub mass: f64,
    /// Face area exposed to the combustion gas, m². Used by the caller for the gas-side area [typical].
    pub face_area: f64,
    /// Seat contact area (annulus of the seat width), m². Typical width 2–3 mm on a 32 mm seat ≈ 2.5·10⁻⁴ m² [typical].
    pub seat_contact_area: f64,
    /// Stem diameter, m. Typical 6 mm [typical].
    pub stem_diameter: f64,
}

/// Engine-driven fan and shroud of an air-cooled engine (e.g. a flat-four): the air speed over the
/// fins is proportional to the engine speed [S].
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Blower {
    /// Air speed over the fins at the reference engine speed, m/s.
    pub air_speed_at_ref: f64,
    /// Reference engine speed, rad/s.
    pub ref_speed: f64,
}

/// Fins and oil cooler of an air-cooled engine, **per cylinder** for the fins.
///
/// Fins are approximated as straight plates (rectangular on the head, annular on the barrel) with an
/// adiabatic tip [S]; see [`crate::thermal::air_cooling`].
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct AirCooling {
    /// Number of fins on the head of one cylinder.
    pub fin_count_head: usize,
    /// Number of fins on the barrel of one cylinder.
    pub fin_count_barrel: usize,
    /// Fin height (radial or vertical extent from the root), m.
    pub fin_height: f64,
    /// Fin thickness, m.
    pub fin_thickness: f64,
    /// Width of the head fins as a multiple of the bore; `None`: bore + 2 liner walls (the earlier
    /// fixed geometry) [S]. Real air-cooled heads often carry fins over a longer fore-aft extent
    /// (port bosses included): set it from the part.
    pub head_fin_width_ratio: Option<f64>,
    /// Fin material (conductivity for the efficiency).
    pub fin_material: Material,
    /// Engine-driven blower, `None` = ram air only.
    pub blower: Option<Blower>,
    /// Oil cooler conductance oil→air **for the whole engine**, W/K, at 20 m/s air speed; `0` = none.
    /// Scaled with `(v/20)^0.6` [SE, to verify], with `v` the air speed `max(ram, blower)` (floor 0.5 m/s).
    pub oil_cooler_ua: f64,
}

impl AirCooling {
    /// A typical finned aluminium air-cooled cylinder (motorcycle-class): 10 head fins, 10 barrel
    /// fins, 30 mm high, 3 mm thick, no blower, no oil cooler. Typical, to verify against a real part
    /// (Heywood 1988 ch. 12 discusses air-cooled heat-rejection levels).
    pub fn typical() -> Self {
        Self {
            fin_count_head: 10,
            fin_count_barrel: 10,
            fin_height: 0.030,
            fin_thickness: 0.003,
            head_fin_width_ratio: None,
            fin_material: Material::AluminiumAlloy,
            blower: None,
            oil_cooler_ua: 0.0,
        }
    }
}

/// How the engine is cooled.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum Cooling {
    /// Liquid cooling with coolant jackets, a thermostat and a radiator.
    Liquid,
    /// Air cooling with finned head and barrel.
    Air(AirCooling),
}

/// Radiator fan with a thermoswitch and hysteresis on the coolant temperature (liquid cooling).
///
/// The fan switches on when the coolant reaches `on_temperature` and off when it falls to
/// `off_temperature`; while on, the radiator sees at least `air_speed`.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ElectricFan {
    /// Switch-on coolant temperature, K.
    pub on_temperature: f64,
    /// Switch-off coolant temperature, K (< `on_temperature`).
    pub off_temperature: f64,
    /// Air speed across the radiator produced by the fan, m/s.
    pub air_speed: f64,
}

impl ElectricFan {
    /// A typical passenger-car fan: on at 98 °C, off at 93 °C, 6 m/s across the radiator. Typical
    /// thermoswitches switch on at 92–102 °C with 4–8 K hysteresis; a 300 W fan gives roughly
    /// 4–6 m/s through a 0.25 m² core [typical, to verify].
    pub fn typical() -> Self {
        Self { on_temperature: 371.15, off_temperature: 366.15, air_speed: 6.0 }
    }
}

/// Full parameter set of [`EngineWalls`]. Build it with [`EngineWallsSpec::typical`] and modify
/// fields as needed. Every field is documented with its physical meaning and source or typical range.
#[derive(Debug, Clone, PartialEq)]
pub struct EngineWallsSpec {
    /// Number of cylinders N ≥ 1. Per-cylinder shares below are multiplied by N for the shared nodes.
    pub cylinders: usize,
    /// Cooling type.
    pub cooling: Cooling,
    /// Electric radiator fan (liquid cooling only). `None` keeps the constant `fan_air_factor` floor.
    pub fan: Option<ElectricFan>,
    /// Conductance between the head bulks, and between the block sections, of neighbouring cylinders
    /// (i, i+1), W/K [S]. A conduction estimate G = kA/L (Incropera 2011 eq. 3.1, Table A.1): head
    /// k ≈ 177 W/(m·K), cast-iron block k ≈ 52 W/(m·K), cross-section A of the structure between two
    /// bores ≈ 0.003–0.01 m², cylinder pitch L ≈ 0.1 m, i.e. 1.5–18 W/K. Default 5 W/K [typical, to verify].
    pub cylinder_pitch_conductance: f64,
    /// Cylinder bore, m.
    pub bore: f64,
    /// Stroke, m.
    pub stroke: f64,
    /// Distance from the deck to the piston crown at top dead centre, m. Typical 0.008–0.012 m [typical].
    pub deck_clearance: f64,
    /// Number of axial liner segments (K ≥ 1). Default 3 (architecture §6.2).
    pub liner_segments: usize,
    /// Valves of the head.
    pub valves: Vec<WallValveSpec>,
    /// Liner (sleeve) wall thickness, m. Typical 4–5 mm for a cast-iron sleeve [typical].
    pub liner_wall_thickness: f64,
    /// Liner-to-block conduction length, m (liner outer wall to the block bulk). Typical 0.01 m [S].
    pub liner_to_block_length: f64,
    /// Material of the cylinder head (combustion face, bulk, ports, valve seats).
    pub head_material: Material,
    /// Material of the block and liner.
    pub block_material: Material,
    /// Material of the piston.
    pub piston_material: Material,
    /// Thickness of the combustion-face skin node, m. Typical 3–4 mm [S].
    pub head_face_thickness: f64,
    /// Conduction length from the face skin to the head bulk, m. Typical 8–10 mm [S].
    pub head_face_to_bulk_length: f64,
    /// Combustion face area, m² (≈ bore area π B²/4 by default).
    pub head_face_area: f64,
    /// Head bulk mass per cylinder share, kg. Typical 4 kg (cylinder-head mass ≈ 12–15 kg for 4 cylinders) [typical].
    pub head_mass: f64,
    /// Block mass per cylinder share, kg. Typical 9 kg (cast-iron block ≈ 35 kg for 4 cylinders) [typical].
    pub block_mass: f64,
    /// Piston mass, kg. Typical 0.4–0.5 kg for an 86 mm aluminium piston [typical].
    pub piston_mass: f64,
    /// Mass of each port wall, kg. Typical 0.3 kg [typical].
    pub port_mass: f64,
    /// Coolant volume per cylinder share, m³ (whole loop incl. radiator ≈ 6 L for 4 cylinders). Typical 1.5 L [typical].
    pub coolant_volume: f64,
    /// Oil mass per cylinder share, kg (sump ≈ 4–5 kg for 4 cylinders) [typical].
    pub oil_mass: f64,
    /// Oil specific heat, J/(kg·K). Typical mineral engine oil 2000 J/(kg·K) at 100 °C [typical].
    pub oil_specific_heat: f64,
    /// Outer area of the oil sump and lower crankcase in contact with air, m² per cylinder share. A four-cylinder car has an oil pan of 0.15–0.2 m² plus ≈ 0.2 m² of lower-block/crankcase skirt: ≈ 0.1 m² per cylinder [typical, to verify].
    pub oil_sump_area: f64,
    /// Oil–block conductance, W/K, per cylinder block section [SE, to verify]. Stands for the oil
    /// wetting the crankcase, main-bearing housings, galleries and cylinder-base walls (splash,
    /// drain-back and pressurised galleries). Estimate: wetted block area ≈ 0.3 m² per cylinder times
    /// an oil-side coefficient of 200–400 W/(m²·K) for splashed/flowing oil films (order of magnitude
    /// of the oil-wall coefficients used in warm-up models, e.g. Shayler et al., SAE 931153 and
    /// follow-ups; typical, to verify) gives 60–120 W/K; default 100 W/K.
    pub oil_block_conductance: f64,
    /// Air cooling only: crankcase mass per cylinder share, kg (aluminium). With air cooling the
    /// finned barrel is a separate casting bolted on the crankcase, so the oil splashes on the
    /// crankcase, not on the barrel; the crankcase is its own node. 3 kg per cylinder [typical, to
    /// verify].
    pub crankcase_mass: f64,
    /// Air cooling only: outer crankcase area in contact with air above the sump, m² per cylinder
    /// share. 0.08 m² [typical, to verify].
    pub crankcase_outer_area: f64,
    /// Air cooling only: contact resistance of the bolted barrel–crankcase joint, m²·K/W. Default
    /// 2.75·10⁻⁴ m²·K/W: aluminium–aluminium interface with air in the gaps (Incropera 2011, Table
    /// 3.2, 10 µm roughness, 10⁵ N/m²).
    pub barrel_base_contact_resistance: f64,
    /// Oil–coolant conductance, W/K, per cylinder share (liquid cooling only) [SE, to verify]: the
    /// oil/water heat exchanger and oil galleries cast in the water-cooled block. Sizing from the duty:
    /// passenger-car oil coolers reject ≈ 2–4 kW at full load (≈ 3–5 % of the fuel energy, Taylor,
    /// *The Internal Combustion Engine in Theory and Practice* vol. 1, ch. 8 heat balance; typical,
    /// to verify) with an oil–coolant temperature difference of 30–40 K, i.e. ≈ 60–130 W/K for a
    /// four-cylinder engine, 15–30 W/K per cylinder. Default 30 W/K. Set 0 for an engine without
    /// oil cooler.
    pub oil_coolant_conductance: f64,
    /// Oil-jet cooling conductance piston–oil, W/K [SE, order of magnitude; to verify].
    pub oil_jet_conductance: f64,
    /// Piston ring and skirt conductance to the liner (total, shared over the segments), W/K [SE, order of magnitude; to verify].
    pub ring_conductance: f64,
    /// Conductance port wall to head bulk, W/K. Typical 20–50 W/K [typical].
    pub port_head_conductance: f64,
    /// Seat contact heat transfer coefficient, W/(m²·K), applied to `seat_contact_area` when the valve is seated.
    /// Order of magnitude 10⁴ to 5·10⁴ W/(m²·K) under valve-seat load [SE, to verify].
    pub seat_contact_h: f64,
    /// Guide contact heat transfer coefficient, W/(m²·K), applied to the guide area π d L_guide [SE, to verify].
    pub guide_contact_h: f64,
    /// Valve guide length, m. Typical 40 mm [typical].
    pub guide_length: f64,
    /// Effective thickness of a valve head as a fraction of its diameter. Tulip heads are 1.5–2.5 mm
    /// thick at the margin and thicker towards the stem; 0.1 of the diameter (3.2 mm on a 32 mm head)
    /// [typical, to verify].
    pub valve_head_thickness_ratio: f64,
    /// Free stem length between the valve head and the guide (in the port), m. Typical 30 mm [typical].
    pub stem_free_length: f64,
    /// Jacket wetted area around the head bulk, m² per cylinder share [typical].
    pub head_jacket_area: f64,
    /// Jacket wetted area around the block, m² per cylinder share [typical].
    pub block_jacket_area: f64,
    /// Jacket flow cross-section, m² per cylinder share [typical].
    pub jacket_flow_area: f64,
    /// Hydraulic diameter of the jacket passages, m. Typical 0.02 m [typical].
    pub jacket_hydraulic_diameter: f64,
    /// Coolant mass flow at `pump_ref_speed`, kg/s per cylinder share. Typical 0.25 kg/s at 3000 rpm (1 kg/s for 4 cylinders) [typical].
    pub pump_flow_ref: f64,
    /// Engine speed at which `pump_flow_ref` is delivered, rad/s. Default 3000 rpm = 314.16 rad/s.
    /// The pump flow is proportional to the engine speed [S].
    pub pump_ref_speed: f64,
    /// Coolant fluid.
    pub coolant: CoolantKind,
    /// Radiator (UA and air capacity rate per cylinder share). Typical values, see [`Radiator`].
    pub radiator: Radiator,
    /// Thermostat initial state and characteristics (88 °C set point, see [`Thermostat`]).
    pub thermostat: Thermostat,
    /// Natural-convection coefficient on outer walls and sump, W/(m²·K). Typical 8–10 W/(m²·K) [S].
    pub ambient_h: f64,
    /// Outer area of the head bulk exposed to air, m² per cylinder share [typical].
    pub head_outer_area: f64,
    /// Outer area of the block exposed to air, m² per cylinder share [typical].
    pub block_outer_area: f64,
    /// Share of the friction heat deposited in the oil, the block and the coolant, in that order.
    /// Default `[0.5, 0.3, 0.2]` [S]; the three shares should sum to 1. With air cooling the coolant
    /// share goes to the block sections. The block share is split equally over the cylinders.
    pub friction_split: [f64; 3],
    /// Radiator air-flow factor supplied by the cooling fan when the vehicle is stationary
    /// (fraction of the full road air flow, 0–1). Typical electric fans give 40–60 % of road air
    /// flow [typical, S]; on a dynamometer it stands for the test-cell cooling air. Ignored when
    /// `fan` is `Some`.
    pub fan_air_factor: f64,
    /// Forced-convection correlation of the finned surfaces (air cooling only), see
    /// [`AirSideModel`]. Default `Auto`: fin-passage law with a blower, bluff-cylinder law without.
    pub air_side_model: AirSideModel,
    /// Ambient air temperature, K. Default 298.15 K (25 °C).
    pub ambient_temperature: f64,
    /// Initial temperature of all nodes, K. Default equal to the ambient temperature (cold start).
    pub initial_temperature: f64,
}

impl EngineWallsSpec {
    /// Typical parameters for a cast-iron block and aluminium head of a naturally aspirated
    /// four-cylinder engine of the given bore, stroke and valves. Each value is a per-cylinder share
    /// and is either sourced in its field documentation or flagged as typical or [S]/[SE].
    ///
    /// One cylinder, liquid cooling, no electric fan (set `cylinders`, `cooling`, `fan` as needed).
    /// The coolant thermostat opens between 88 °C and 100 °C (start at 88 °C, 12 K span), 15 s time
    /// constant. The radiator is sized for a steady rejection of a few kilowatts per cylinder at
    /// road speed [typical]. Liner count 3, friction split 50/30/20 % oil/block/coolant [S].
    pub fn typical(bore: f64, stroke: f64, valves: Vec<WallValveSpec>) -> Self {
        let ambient = 298.15;
        let deck_clearance = 0.010;
        let liner_segments = 3;
        let liner_wall_thickness = 0.004;
        Self {
            cylinders: 1,
            cooling: Cooling::Liquid,
            fan: None,
            cylinder_pitch_conductance: 5.0,
            bore,
            stroke,
            deck_clearance,
            liner_segments,
            valves,
            liner_wall_thickness,
            liner_to_block_length: 0.010,
            head_material: Material::AluminiumAlloy,
            block_material: Material::CastIron,
            piston_material: Material::AluminiumAlloy,
            head_face_thickness: 0.004,
            head_face_to_bulk_length: 0.010,
            head_face_area: 0.25 * PI * bore * bore,
            head_mass: 4.0,
            block_mass: 9.0,
            piston_mass: 0.45,
            port_mass: 0.3,
            coolant_volume: 1.5e-3,
            oil_mass: 1.2,
            oil_specific_heat: 2000.0,
            oil_sump_area: 0.10,
            oil_block_conductance: 100.0,
            crankcase_mass: 3.0,
            crankcase_outer_area: 0.08,
            barrel_base_contact_resistance: 2.75e-4,
            oil_coolant_conductance: 30.0,
            oil_jet_conductance: 80.0,
            ring_conductance: 120.0,
            port_head_conductance: 35.0,
            seat_contact_h: 5.0e4,
            guide_contact_h: 2000.0,
            guide_length: 0.040,
            valve_head_thickness_ratio: 0.1,
            stem_free_length: 0.030,
            head_jacket_area: 0.02,
            block_jacket_area: 0.04,
            jacket_flow_area: 3.0e-4,
            jacket_hydraulic_diameter: 0.02,
            pump_flow_ref: 0.25,
            pump_ref_speed: 3000.0 * 2.0 * PI / 60.0,
            coolant: CoolantKind::Glycol50,
            radiator: Radiator { ua_full: 500.0, c_air_full: 6000.0 },
            thermostat: Thermostat {
                t_open: 361.15,
                delta_full: 12.0,
                time_constant: 15.0,
                bypass_fraction: 0.0,
                opening: 0.0,
            },
            ambient_h: 8.0,
            head_outer_area: 0.04,
            block_outer_area: 0.06,
            friction_split: [0.5, 0.3, 0.2],
            fan_air_factor: 0.5,
            air_side_model: AirSideModel::Auto,
            ambient_temperature: ambient,
            initial_temperature: ambient,
        }
    }
}

/// Nodes of one cylinder of an [`EngineWalls`] network.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CylinderWalls {
    /// Combustion face (skin) of the cylinder head.
    pub head_face: NodeId,
    /// Bulk of the cylinder head.
    pub head_bulk: NodeId,
    /// Liner segments, from the deck downward (index 0 is the top segment).
    pub liner: Vec<NodeId>,
    /// Piston crown and body.
    pub piston: NodeId,
    /// Valve nodes, in the order of `spec.valves`.
    pub valves: Vec<NodeId>,
    /// Intake port wall.
    pub intake_port: NodeId,
    /// Exhaust port wall.
    pub exhaust_port: NodeId,
    /// Block section (outside the liner).
    pub block: NodeId,
}

/// Private per-cylinder link handles.
#[derive(Debug, Clone)]
struct CylinderLinks {
    seat_links: Vec<LinkId>,
    /// Liquid: head bulk–coolant and block–coolant jacket links. Air: head bulk–ambient and
    /// block–ambient finned links.
    head_link: LinkId,
    block_link: LinkId,
    /// Extra bare area of the end face (m²) for the first and last cylinder of a multi-cylinder engine.
    end_area: f64,
}

/// Private state of the air-cooled variant.
#[derive(Debug, Clone)]
struct AirState {
    cooling: AirCooling,
    head_surface: FinnedSurface,
    barrel_surface: FinnedSurface,
    oil_cooler_link: Option<LinkId>,
}

/// Fraction of the free-stream (or blower) air speed seen by the crankcase/sump, which sits in the
/// wake of the fins or under the body [S]. Underbody flow of road vehicles is typically 50–80 % of
/// the vehicle speed (Hucho, *Aerodynamics of Road Vehicles*; typical, to verify); the lower end is
/// taken, and for air-cooled engines the blower air is directed to the fins first.
const SUMP_AIR_FRACTION: f64 = 0.5;

/// Characteristic length of the sump wall along the flow, m [S] (typical oil pan 0.3 m).
const SUMP_FLOW_LENGTH: f64 = 0.3;

/// Private state of the liquid-cooled variant.
#[derive(Debug, Clone)]
struct LiquidState {
    coolant: NodeId,
    radiator_link: LinkId,
    thermostat: Thermostat,
    fan_on: bool,
}

/// Multi-cylinder thermal model. See the module documentation for the node and link structure.
#[derive(Debug, Clone)]
pub struct EngineWalls {
    /// The underlying thermal network. Gas and friction heat are deposited on its nodes; the
    /// caller may also inspect temperatures and the energy balance.
    pub net: ThermalNetwork,
    /// Per-cylinder nodes, index = cylinder.
    pub cylinders: Vec<CylinderWalls>,
    /// Coolant (whole-loop, well mixed). `None` when air cooled.
    pub coolant: Option<NodeId>,
    /// Engine oil in the (shared) sump.
    pub oil: NodeId,
    /// Crankcase (air cooling only, shared).
    pub crankcase: Option<NodeId>,
    /// Ambient air, a fixed-temperature boundary.
    pub ambient: NodeId,

    spec: EngineWallsSpec,
    links: Vec<CylinderLinks>,
    seat_conductance: Vec<f64>,
    liquid: Option<LiquidState>,
    air: Option<AirState>,
    sump_link: LinkId,
    crankcase_link: Option<LinkId>,
}

impl EngineWalls {
    /// Builds the network from `spec`. Valves start **seated** (closed). All nodes start at
    /// `spec.initial_temperature`.
    ///
    /// # Panics
    /// Panics if `spec.liner_segments` or `spec.cylinders` is zero or a capacity is not positive
    /// (zero masses).
    pub fn build(spec: &EngineWallsSpec) -> Self {
        assert!(spec.liner_segments >= 1, "at least one liner segment is required");
        assert!(spec.cylinders >= 1, "at least one cylinder is required");
        let t0 = spec.initial_temperature;
        let k_seg = spec.liner_segments;
        let n_cyl = spec.cylinders;
        let n_f = n_cyl as f64;
        let mut net = ThermalNetwork::new();

        let ambient = net.add_boundary("ambient", spec.ambient_temperature);

        let head_cp = spec.head_material.specific_heat().si();
        let head_rho = spec.head_material.density().si();
        let head_k = spec.head_material.conductivity().si();
        let block_cp = spec.block_material.specific_heat().si();
        let block_k = spec.block_material.conductivity().si();

        // Shared nodes: coolant (liquid only) and oil, N times the per-cylinder share.
        let coolant = if matches!(spec.cooling, Cooling::Liquid) {
            let props = CoolantProperties::at(spec.coolant, t0);
            let cap = props.density * props.specific_heat * spec.coolant_volume * n_f;
            Some(net.add_node("coolant", cap, t0))
        } else {
            None
        };
        let oil = net.add_node("oil", spec.oil_mass * spec.oil_specific_heat * n_f, t0);
        // Air cooling: crankcase node between the oil and the barrels (see `crankcase_mass`).
        let crankcase = if coolant.is_none() {
            let alu = crate::thermal::materials::Material::AluminiumAlloy;
            let cc = net.add_node("crankcase", spec.crankcase_mass * alu.specific_heat().si() * n_f, t0);
            net.add_conductance(oil, cc, spec.oil_block_conductance * n_f);
            Some(cc)
        } else {
            None
        };

        // Geometry shared by all cylinders.
        let stroke_clearance = spec.stroke + spec.deck_clearance;
        let seg_len = stroke_clearance / k_seg as f64;
        let liner_seg_mass = spec.block_material.density().si() * PI * spec.bore * seg_len * spec.liner_wall_thickness;
        let outer_seg_area = PI * spec.bore * seg_len;
        let axial_area = PI * spec.bore * spec.liner_wall_thickness;
        // End face of an end cylinder, ≈ (bore + 2 wall)² [S] (square section of one cylinder envelope).
        let envelope = spec.bore + 2.0 * spec.liner_wall_thickness;
        let end_face_area = envelope * envelope;

        let mut cylinders: Vec<CylinderWalls> = Vec::with_capacity(n_cyl);
        let mut links: Vec<CylinderLinks> = Vec::with_capacity(n_cyl);
        let mut seat_conductance = Vec::with_capacity(spec.valves.len());

        for c in 0..n_cyl {
            let is_end = n_cyl >= 2 && (c == 0 || c == n_cyl - 1);
            let end_area = if is_end { end_face_area } else { 0.0 };

            // Head: combustion-face skin and bulk.
            let face_cap = head_rho * head_cp * spec.head_face_area * spec.head_face_thickness;
            let head_face = net.add_node("head_face", face_cap, t0);
            let head_bulk = net.add_node("head_bulk", spec.head_mass * head_cp, t0);
            net.add_conductance(head_face, head_bulk, head_k * spec.head_face_area / spec.head_face_to_bulk_length);
            // The face is exposed to the gas only (through the caller's deposits): no link to ambient.

            // Liner segments: stacked from the deck downward and conducting axially.
            let mut liner = Vec::with_capacity(k_seg);
            for _ in 0..k_seg {
                liner.push(net.add_node("liner", liner_seg_mass * block_cp, t0));
            }
            for s in 0..k_seg.saturating_sub(1) {
                net.add_conductance(liner[s], liner[s + 1], block_k * axial_area / seg_len);
            }

            let piston = net.add_node("piston", spec.piston_mass * spec.piston_material.specific_heat().si(), t0);

            let mut valves = Vec::with_capacity(spec.valves.len());
            for v in &spec.valves {
                let m = if v.exhaust { Material::StainlessSteel } else { Material::CarbonSteel };
                valves.push(net.add_node("valve", v.mass * m.specific_heat().si(), t0));
            }

            let intake_port = net.add_node("intake_port", spec.port_mass * head_cp, t0);
            let exhaust_port = net.add_node("exhaust_port", spec.port_mass * head_cp, t0);
            let block = net.add_node("block", spec.block_mass * block_cp, t0);

            // Liner to block (conduction through the sleeve wall to the block bulk).
            for &node in &liner {
                net.add_conductance(node, block, block_k * outer_seg_area / spec.liner_to_block_length);
            }

            // Piston: rings and skirt to every liner segment, oil jet to the oil.
            for &node in &liner {
                net.add_conductance(piston, node, spec.ring_conductance / k_seg as f64);
            }
            net.add_conductance(piston, oil, spec.oil_jet_conductance);

            // Oil contact with this block section (liquid cooling), or barrel base on the crankcase
            // (air cooling): flange annulus of outer diameter 1.6 bore [typical] conducting over 30 mm
            // of aluminium [typical], in series with the bolted-joint contact resistance.
            match crankcase {
                None => {
                    net.add_conductance(oil, block, spec.oil_block_conductance);
                }
                Some(cc) => {
                    let area = PI / 4.0 * ((1.6 * spec.bore).powi(2) - spec.bore * spec.bore);
                    let k_alu = crate::thermal::materials::Material::AluminiumAlloy.conductivity().si();
                    let r = 0.030 / (k_alu * area) + spec.barrel_base_contact_resistance / area;
                    net.add_conductance(cc, block, 1.0 / r);
                }
            }
            // Oil gallery / oil cooler exchange with the coolant (liquid cooling).
            if let Some(cool) = coolant {
                if spec.oil_coolant_conductance > 0.0 {
                    net.add_conductance(oil, cool, spec.oil_coolant_conductance);
                }
            }

            // Outer surfaces and cooling of head and block.
            let (head_link, block_link) = if let Some(cool) = coolant {
                // Natural convection and radiation on the outer walls (end faces added for end cylinders).
                let (a_head, a_block) = (spec.head_outer_area, spec.block_outer_area);
                net.add_conductance(head_bulk, ambient, spec.ambient_h * a_head);
                net.add_radiation(head_bulk, ambient, a_head, spec.head_material.emissivity());
                net.add_conductance(block, ambient, spec.ambient_h * a_block);
                net.add_radiation(block, ambient, a_block, spec.block_material.emissivity());
                if end_area > 0.0 {
                    net.add_conductance(head_bulk, ambient, spec.ambient_h * end_area);
                    net.add_radiation(head_bulk, ambient, end_area, spec.head_material.emissivity());
                    net.add_conductance(block, ambient, spec.ambient_h * end_area);
                    net.add_radiation(block, ambient, end_area, spec.block_material.emissivity());
                }
                // Jacket coupling (coefficients set at every step).
                (net.add_conductance(head_bulk, cool, 0.0), net.add_conductance(block, cool, 0.0))
            } else {
                // Finned conductances to ambient (set at every step).
                (net.add_conductance(head_bulk, ambient, 0.0), net.add_conductance(block, ambient, 0.0))
            };

            // Ports into the head bulk.
            net.add_conductance(intake_port, head_bulk, spec.port_head_conductance);
            net.add_conductance(exhaust_port, head_bulk, spec.port_head_conductance);

            // Valves: seat (only when seated) and guide (always), each in series with the conduction
            // inside the valve from its mean temperature [S, lumped valve node]:
            // - head disk to the seat rim: the face receives a nearly uniform flux, so the radial
            //   conduction of a disk of thickness t with uniform generation gives a mean-to-rim
            //   difference Q / (8 π k t) (T(r) = T_rim + q̇ (R² − r²)/(4k), mean over the area q̇ R²/(8k);
            //   Incropera 2011 §3.5.2, radial systems with generation), i.e. R_disk = 1/(8 π k t);
            // - free stem to the guide: R_stem = L / (k π d²/4).
            // Without them the lumped valve would sit a few kelvins above the head, whereas the seat
            // path carries about three quarters of the exhaust-valve heat across a temperature drop of
            // several hundred kelvins (Heywood 1988 §12.7).
            let mut seat_links = Vec::with_capacity(spec.valves.len());
            for (i, v) in spec.valves.iter().enumerate() {
                let k = if v.exhaust { Material::StainlessSteel } else { Material::CarbonSteel }.conductivity().si();
                let d_head = (4.0 * v.face_area / PI).sqrt();
                let r_disk = 1.0 / (8.0 * PI * k * spec.valve_head_thickness_ratio * d_head);
                let r_stem = spec.stem_free_length / (k * PI * v.stem_diameter * v.stem_diameter / 4.0);
                let g_contact = spec.seat_contact_h * v.seat_contact_area;
                let g_seat = 1.0 / (r_disk + 1.0 / g_contact);
                seat_links.push(net.add_conductance(valves[i], head_bulk, g_seat));
                if c == 0 {
                    seat_conductance.push(g_seat);
                }
                let g_guide_contact = spec.guide_contact_h * PI * v.stem_diameter * spec.guide_length;
                net.add_conductance(valves[i], head_bulk, 1.0 / (r_stem + 1.0 / g_guide_contact));
            }

            cylinders.push(CylinderWalls { head_face, head_bulk, liner, piston, valves, intake_port, exhaust_port, block });
            links.push(CylinderLinks { seat_links, head_link, block_link, end_area });
        }

        // Neighbouring cylinders: head bulk–head bulk and block–block [S].
        for c in 0..n_cyl.saturating_sub(1) {
            net.add_conductance(cylinders[c].head_bulk, cylinders[c + 1].head_bulk, spec.cylinder_pitch_conductance);
            net.add_conductance(cylinders[c].block, cylinders[c + 1].block, spec.cylinder_pitch_conductance);
        }

        // Oil sump to ambient: natural convection on N times the area share.
        let sump_link = net.add_conductance(oil, ambient, spec.ambient_h * spec.oil_sump_area * n_f);
        let crankcase_link = crankcase.map(|cc| net.add_conductance(cc, ambient, spec.ambient_h * spec.crankcase_outer_area * n_f));

        let (liquid, air) = match (&spec.cooling, coolant) {
            (Cooling::Liquid, Some(cool)) => {
                let radiator_link = net.add_conductance(cool, ambient, 0.0);
                (Some(LiquidState { coolant: cool, radiator_link, thermostat: spec.thermostat, fan_on: false }), None)
            }
            (Cooling::Air(a), _) => {
                // Head fins: rectangular plates across the head, `head_fin_width_ratio` bores wide, or
                // bore + 2 walls by default [S].
                let head_width = a.head_fin_width_ratio.map_or(spec.bore + 2.0 * spec.liner_wall_thickness, |r| r * spec.bore);
                let r_root = 0.5 * spec.bore + spec.liner_wall_thickness;
                // Envelope diameter used for h: finned barrel outer diameter.
                let diameter = 2.0 * (r_root + a.fin_height + 0.5 * a.fin_thickness);
                let fin_k = a.fin_material.conductivity().si();
                let passage = match spec.air_side_model {
                    AirSideModel::Auto => a.blower.is_some(),
                    AirSideModel::BluffCylinder => false,
                    AirSideModel::FinPassage => true,
                };
                // Finned stack lengths for the fin pitch: the barrel fins span the liner height
                // (stroke + deck clearance); the head fins span ≈ 0.8 bore (typical head height
                // 60-80 mm for an 86 mm bore, to verify) [S].
                let barrel_stack = spec.stroke + spec.deck_clearance;
                let head_stack = 0.8 * spec.bore;
                let head_surface = FinnedSurface::rectangular(
                    a.fin_count_head,
                    head_width,
                    a.fin_height,
                    a.fin_thickness,
                    fin_k,
                    spec.head_outer_area,
                    spec.head_material.emissivity(),
                    diameter,
                    head_stack,
                    passage,
                );
                let barrel_surface = FinnedSurface::annular(
                    a.fin_count_barrel,
                    r_root,
                    a.fin_height,
                    a.fin_thickness,
                    fin_k,
                    spec.block_outer_area,
                    spec.block_material.emissivity(),
                    diameter,
                    barrel_stack,
                    passage,
                );
                let oil_cooler_link =
                    if a.oil_cooler_ua > 0.0 { Some(net.add_conductance(oil, ambient, 0.0)) } else { None };
                (None, Some(AirState { cooling: a.clone(), head_surface, barrel_surface, oil_cooler_link }))
            }
            (Cooling::Liquid, None) => unreachable!("liquid cooling always creates the coolant node"),
        };

        let mut walls =
            Self { net, cylinders, coolant, oil, crankcase, ambient, spec: spec.clone(), links, seat_conductance, liquid, air, sump_link, crankcase_link };
        // Valves start seated.
        for c in 0..n_cyl {
            for v in 0..spec.valves.len() {
                walls.set_valve_seated(c, v, true);
            }
        }
        walls
    }

    /// Sets whether valve `valve` of cylinder `cylinder` is seated. The seat conductance is present
    /// only when seated; the guide conductance is always present.
    ///
    /// # Panics
    /// Panics if `cylinder` or `valve` is out of range.
    pub fn set_valve_seated(&mut self, cylinder: usize, valve: usize, seated: bool) {
        let g = if seated { self.seat_conductance[valve] } else { 0.0 };
        self.net.set_conductance(self.links[cylinder].seat_links[valve], g);
    }

    /// Sets the seat conductance of valve `valve` of cylinder `cylinder` to `fraction` (0..1) of its
    /// seated value: the cycle-averaged contact used by the thermal-only steady-state integration
    /// (fraction of the time the valve is seated).
    ///
    /// # Panics
    /// Panics if `cylinder` or `valve` is out of range.
    pub fn set_valve_seat_fraction(&mut self, cylinder: usize, valve: usize, fraction: f64) {
        let g = self.seat_conductance[valve] * fraction.clamp(0.0, 1.0);
        self.net.set_conductance(self.links[cylinder].seat_links[valve], g);
    }

    /// Liner area (m²) of liner segment `segment` that lies above the piston crown, i.e. the part of
    /// the segment that is exposed to the gas. `gap_to_crown` is the distance from the deck to the
    /// piston crown (m, = deck clearance at TDC up to stroke + clearance at BDC).
    ///
    /// Segments split the height from the deck (0) to `stroke + deck_clearance` into K equal parts.
    ///
    /// # Panics
    /// Panics if `segment ≥ liner_segments`.
    pub fn liner_segment_exposed_area(&self, segment: usize, gap_to_crown: f64) -> f64 {
        let k = self.spec.liner_segments;
        assert!(segment < k, "segment {segment} out of range (K = {k})");
        let seg_len = (self.spec.stroke + self.spec.deck_clearance) / k as f64;
        let top = segment as f64 * seg_len;
        let bottom = top + seg_len;
        let overlap = (bottom.min(gap_to_crown) - top).max(0.0);
        PI * self.spec.bore * overlap
    }

    /// Area (m²) of the valve face exposed to the gas, from the spec (same head on every cylinder).
    ///
    /// # Panics
    /// Panics if `valve` is out of range.
    pub fn valve_face_area(&self, valve: usize) -> f64 {
        self.spec.valves[valve].face_area
    }

    /// Splits the friction heat (J) of the **whole engine** between the oil, the block sections and
    /// the coolant according to `friction_split` and deposits it for the next step [S]. The block
    /// share is split equally over the cylinders; with air cooling the coolant share goes to the
    /// block sections too.
    pub fn deposit_friction_heat(&mut self, energy: f64) {
        let n = self.spec.cylinders as f64;
        let [s_oil, s_block, s_cool] = self.spec.friction_split;
        self.net.deposit(self.oil, energy * s_oil);
        let to_blocks = match self.coolant {
            Some(cool) => {
                self.net.deposit(cool, energy * s_cool);
                energy * s_block
            }
            None => energy * (s_block + s_cool),
        };
        for cyl in &self.cylinders {
            self.net.deposit(cyl.block, to_blocks / n);
        }
    }

    /// Advances the model by `dt` seconds at engine speed `engine_speed` (rad/s) and air speed
    /// `air_speed` (m/s): the relative air at the radiator face for liquid cooling, the ram air over
    /// the fins for air cooling.
    ///
    /// Liquid order: pump flow ∝ speed → Dittus-Boelter jacket coefficient at the coolant state →
    /// thermostat opening → fan thermoswitch → radiator conductance ε-NTU → network step. Air order:
    /// air speed `max(ram, blower)` → fin conductances at the current temperatures → oil cooler →
    /// network step.
    pub fn step(&mut self, dt: f64, engine_speed: f64, air_speed: f64) {
        let sump_speed = if self.liquid.is_some() {
            self.update_liquid(dt, engine_speed, air_speed);
            air_speed
        } else {
            self.update_air(engine_speed, air_speed)
        };
        self.update_sump(sump_speed);
        self.net.step(dt);
    }

    fn update_liquid(&mut self, dt: f64, engine_speed: f64, air_speed: f64) {
        let n = self.spec.cylinders as f64;
        let Some(liquid) = self.liquid.as_mut() else { return };
        let t_cool = self.net.temperature(liquid.coolant);
        let props = CoolantProperties::at(self.spec.coolant, t_cool);

        // Pump flow proportional to speed (per-cylinder share).
        let mdot = self.spec.pump_flow_ref * engine_speed.max(0.0) / self.spec.pump_ref_speed;

        // Jacket convection coefficient from the coolant state (Dittus-Boelter, heated coolant [SE]).
        let re = mdot * self.spec.jacket_hydraulic_diameter / (self.spec.jacket_flow_area * props.viscosity);
        let pr = props.viscosity * props.specific_heat / props.conductivity;
        let nu = if re > 2300.0 { dittus_boelter(re, pr, true) } else { NU_LAMINAR_CONSTANT_WALL };
        let h_jacket = nusselt_to_h(nu, props.conductivity, self.spec.jacket_hydraulic_diameter);
        for l in &self.links {
            self.net.set_conductance(l.head_link, h_jacket * self.spec.head_jacket_area);
            self.net.set_conductance(l.block_link, h_jacket * self.spec.block_jacket_area);
        }

        // Thermostat: fraction of the flow through the radiator.
        let fraction = liquid.thermostat.update(t_cool, dt);

        // Fan thermoswitch with hysteresis, and the radiator air factor.
        let air_factor = match self.spec.fan {
            Some(f) => {
                if t_cool >= f.on_temperature {
                    liquid.fan_on = true;
                } else if t_cool <= f.off_temperature {
                    liquid.fan_on = false;
                }
                let v_eff = if liquid.fan_on { air_speed.max(f.air_speed) } else { air_speed };
                (v_eff.max(0.0) / REF_AIR_SPEED).min(1.0)
            }
            None => {
                // Legacy constant floor for a permanent fan or test-cell air [S].
                let floor = self.spec.fan_air_factor.clamp(0.0, 1.0);
                (floor + (1.0 - floor) * (air_speed.max(0.0) / REF_AIR_SPEED)).min(1.0)
            }
        };

        // Radiator of the whole engine: UA, air capacity and coolant leg scale with N (ε C_min is
        // homogeneous of degree one in them).
        let c_leg = fraction * mdot * n * props.specific_heat;
        let radiator = Radiator { ua_full: self.spec.radiator.ua_full * n, c_air_full: self.spec.radiator.c_air_full * n };
        let g_rad = radiator.conductance(c_leg, air_factor);
        self.net.set_conductance(liquid.radiator_link, g_rad);
    }

    /// Sump-to-ambient conductance: the larger of natural convection (`ambient_h`) and forced
    /// convection on a flat wall, Nu_L = 0.037 Re_L^0.8 Pr^(1/3) (Incropera 2011 eq. 7.41, turbulent
    /// flat plate, Re_L > 5·10⁵; a laminar-to-turbulent mix would be lower [S]) at the sump air speed.
    fn update_sump(&mut self, speed: f64) {
        let t_amb = self.net.temperature(self.ambient);
        let t_oil = self.net.temperature(self.oil);
        let props = AirProperties::at(0.5 * (t_amb + t_oil));
        let v = SUMP_AIR_FRACTION * speed.max(0.0);
        let re = props.density * v * SUMP_FLOW_LENGTH / props.viscosity;
        let nu = 0.037 * re.powf(0.8) * props.prandtl().powf(1.0 / 3.0);
        let h = self.spec.ambient_h.max(nusselt_to_h(nu, props.conductivity, SUMP_FLOW_LENGTH));
        let n = self.spec.cylinders as f64;
        self.net.set_conductance(self.sump_link, h * self.spec.oil_sump_area * n);
        if let Some(l) = self.crankcase_link {
            // Same air flow and law as the sump wall [S].
            self.net.set_conductance(l, h * self.spec.crankcase_outer_area * n);
        }
    }

    /// Updates the air-cooled conductances; returns the air speed over the engine (m/s).
    fn update_air(&mut self, engine_speed: f64, air_speed: f64) -> f64 {
        let Some(air) = self.air.as_ref() else { return 0.0 };
        let t_amb = self.net.temperature(self.ambient);
        // Air speed over the fins: the larger of ram air and the engine-driven blower [S].
        let blower = air.cooling.blower.map_or(0.0, |b| b.air_speed_at_ref * engine_speed.max(0.0) / b.ref_speed);
        let v = air_speed.max(0.0).max(blower);
        for (cyl, l) in self.cylinders.iter().zip(&self.links) {
            let g_head = air.head_surface.conductance(self.net.temperature(cyl.head_bulk), t_amb, v, l.end_area);
            let g_block = air.barrel_surface.conductance(self.net.temperature(cyl.block), t_amb, v, l.end_area);
            self.net.set_conductance(l.head_link, g_head);
            self.net.set_conductance(l.block_link, g_block);
        }
        if let Some(link) = air.oil_cooler_link {
            let factor = (v.max(OIL_COOLER_MIN_SPEED) / REF_AIR_SPEED).powf(OIL_COOLER_SPEED_EXPONENT);
            self.net.set_conductance(link, air.cooling.oil_cooler_ua * factor);
        }
        v
    }

    /// Coolant temperature, K; `None` when air cooled.
    pub fn coolant_temperature(&self) -> Option<f64> {
        self.coolant.map(|c| self.net.temperature(c))
    }

    /// Oil temperature, K.
    pub fn oil_temperature(&self) -> f64 {
        self.net.temperature(self.oil)
    }

    /// Current thermostat opening (0 closed, 1 fully open); `None` when air cooled.
    pub fn thermostat_opening(&self) -> Option<f64> {
        self.liquid.as_ref().map(|l| l.thermostat.opening)
    }

    /// `true` while the electric radiator fan is on (always `false` without fan or when air cooled).
    pub fn fan_on(&self) -> bool {
        self.liquid.as_ref().is_some_and(|l| l.fan_on)
    }

    /// Mean head bulk temperature over the cylinders, K (the "engine temperature" of air-cooled engines).
    pub fn head_temperature(&self) -> f64 {
        let sum: f64 = self.cylinders.iter().map(|c| self.net.temperature(c.head_bulk)).sum();
        sum / self.cylinders.len() as f64
    }

    /// The specification this model was built from.
    pub fn spec(&self) -> &EngineWallsSpec {
        &self.spec
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn valves() -> Vec<WallValveSpec> {
        vec![
            WallValveSpec { exhaust: false, mass: 0.06, face_area: 8.0e-4, seat_contact_area: 2.5e-4, stem_diameter: 0.006 },
            WallValveSpec { exhaust: true, mass: 0.07, face_area: 6.5e-4, seat_contact_area: 2.5e-4, stem_diameter: 0.006 },
        ]
    }

    fn spec_n(n: usize) -> EngineWallsSpec {
        let mut s = EngineWallsSpec::typical(0.086, 0.086, valves());
        s.cylinders = n;
        s
    }

    fn air_spec(n: usize) -> EngineWallsSpec {
        let mut s = spec_n(n);
        s.cooling = Cooling::Air(AirCooling::typical());
        s
    }

    fn walls() -> EngineWalls {
        EngineWalls::build(&spec_n(1))
    }

    /// Typical heat input of cylinder `c` (W), split over the gas-exposed nodes.
    fn deposit_gas_heat(w: &mut EngineWalls, c: usize, power: f64, dt: f64) {
        let e = power * dt;
        let cyl = w.cylinders[c].clone();
        // Shares sum to 1.
        w.net.deposit(cyl.head_face, 0.40 * e);
        for &l in &cyl.liner {
            w.net.deposit(l, 0.10 * e);
        }
        w.net.deposit(cyl.piston, 0.12 * e);
        w.net.deposit(cyl.valves[1], 0.08 * e); // exhaust valve
        w.net.deposit(cyl.valves[0], 0.03 * e); // intake valve
        w.net.deposit(cyl.exhaust_port, 0.04 * e);
        w.net.deposit(cyl.intake_port, 0.03 * e);
    }

    #[test]
    fn build_creates_expected_nodes() {
        let w = walls();
        assert_eq!(w.cylinders[0].liner.len(), 3);
        assert_eq!(w.cylinders[0].valves.len(), 2);
        // ambient + head face + head bulk + 3 liner + piston + 2 valves + 2 ports + block + coolant + oil
        assert_eq!(w.net.node_count(), 1 + 2 + 3 + 1 + 2 + 2 + 1 + 1 + 1);
        assert_eq!(w.net.name(w.coolant.unwrap()), "coolant");
        let w3 = EngineWalls::build(&spec_n(3));
        assert_eq!(w3.net.node_count(), 1 + 2 + 3 * 11);
        let wa = EngineWalls::build(&air_spec(2));
        assert!(wa.coolant.is_none() && wa.coolant_temperature().is_none() && wa.thermostat_opening().is_none());
        // ambient + oil + crankcase + 2 × 11 per-cylinder nodes.
        assert_eq!(wa.net.node_count(), 1 + 1 + 1 + 2 * 11);
        assert_eq!(wa.net.name(wa.crankcase.unwrap()), "crankcase");
        assert!(w.crankcase.is_none());
    }

    #[test]
    fn long_run_with_thermostat_regulates_near_set_point() {
        let mut w = walls();
        let dt = 0.5;
        let speed = 3000.0 * 2.0 * PI / 60.0;
        for _ in 0..12_000 {
            // 4 kW of gas heat per cylinder share at constant conditions.
            deposit_gas_heat(&mut w, 0, 4000.0, dt);
            w.deposit_friction_heat(300.0 * dt);
            w.step(dt, speed, 15.0);
        }
        let t_cool_c = w.coolant_temperature().unwrap() - 273.15;
        assert!((85.0..100.0).contains(&t_cool_c), "coolant at {t_cool_c} °C");
        let opening = w.thermostat_opening().unwrap();
        assert!(opening > 0.0 && opening < 0.5, "thermostat opening {opening}");
        assert!(w.oil_temperature() > w.coolant_temperature().unwrap() - 30.0);
    }

    #[test]
    fn energy_balance_is_exact_single_cylinder() {
        let mut w = walls();
        let dt = 0.5;
        let speed = 2500.0 * 2.0 * PI / 60.0;
        let stored0 = w.net.stored_energy();
        let mut deposited = 0.0;
        for step in 0..4000 {
            let power = 2000.0 + 1500.0 * ((step as f64) * 0.01).sin();
            deposit_gas_heat(&mut w, 0, power, dt);
            deposited += power * dt;
            w.deposit_friction_heat(200.0 * dt);
            deposited += 200.0 * dt;
            w.step(dt, speed, 10.0);
        }
        let lhs = w.net.stored_energy() - stored0;
        let rhs = deposited - w.net.energy_to_boundaries();
        assert!((lhs - rhs).abs() < 1e-9 * deposited.abs().max(1.0), "balance error {}", lhs - rhs);
    }

    /// Runs a deterministic scenario and returns the relative energy-balance error.
    fn balance_error(mut w: EngineWalls, steps: usize) -> f64 {
        let dt = 0.5;
        let n = w.cylinders.len();
        let stored0 = w.net.stored_energy();
        let mut deposited = 0.0;
        for step in 0..steps {
            for c in 0..n {
                // Different load on each cylinder, varying in time.
                let power = (1500.0 + 300.0 * c as f64) * (1.0 + 0.5 * ((step as f64) * 0.013 + c as f64).sin());
                deposit_gas_heat(&mut w, c, power, dt);
                deposited += power * dt;
            }
            w.deposit_friction_heat(400.0 * dt);
            deposited += 400.0 * dt;
            w.set_valve_seated(0, 1, step % 5 < 3);
            w.step(dt, 150.0 + 100.0 * ((step as f64) * 0.004).sin(), 5.0 + 4.0 * ((step as f64) * 0.007).cos());
        }
        let lhs = w.net.stored_energy() - stored0;
        let rhs = deposited - w.net.energy_to_boundaries();
        (lhs - rhs).abs() / deposited
    }

    #[test]
    fn energy_balance_three_cylinders_liquid_with_fan() {
        let mut s = spec_n(3);
        s.fan = Some(ElectricFan::typical());
        let err = balance_error(EngineWalls::build(&s), 3000);
        assert!(err < 1e-9, "relative balance error {err}");
    }

    #[test]
    fn energy_balance_two_cylinders_air_cooled_with_blower_and_oil_cooler() {
        let mut s = air_spec(2);
        s.cooling = Cooling::Air(AirCooling {
            blower: Some(Blower { air_speed_at_ref: 12.0, ref_speed: 300.0 }),
            oil_cooler_ua: 30.0,
            ..AirCooling::typical()
        });
        let err = balance_error(EngineWalls::build(&s), 3000);
        assert!(err < 1e-9, "relative balance error {err}");
    }

    #[test]
    fn seated_valve_cools_faster_than_open_valve() {
        let run = |seated: bool| {
            let mut w = walls();
            w.set_valve_seated(0, 1, seated);
            let node = w.cylinders[0].valves[1];
            w.net.set_temperature(node, 900.0);
            for _ in 0..1200 {
                w.step(0.5, 0.0, 0.0); // no coolant flow, no air: only the valve path matters
            }
            w.net.temperature(node)
        };
        let t_seated = run(true);
        let t_open = run(false);
        assert!(t_seated < t_open, "seated {t_seated} K should be cooler than open {t_open} K");
    }

    #[test]
    fn valve_seat_state_is_per_cylinder() {
        let mut w = EngineWalls::build(&spec_n(2));
        w.set_valve_seated(1, 0, false);
        for c in 0..2 {
            let node = w.cylinders[c].valves[0];
            w.net.set_temperature(node, 900.0);
        }
        for _ in 0..1200 {
            w.step(0.5, 0.0, 0.0);
        }
        let t0 = w.net.temperature(w.cylinders[0].valves[0]);
        let t1 = w.net.temperature(w.cylinders[1].valves[0]);
        assert!(t0 < t1, "seated cylinder 0 valve {t0} should be cooler than unseated cylinder 1 valve {t1}");
    }

    #[test]
    fn exposed_area_matches_geometry() {
        let w = walls();
        let stroke_clearance = 0.086 + 0.010;
        let full = w.liner_segment_exposed_area(0, stroke_clearance) + w.liner_segment_exposed_area(1, stroke_clearance) + w.liner_segment_exposed_area(2, stroke_clearance);
        assert!((full - PI * 0.086 * stroke_clearance).abs() < 1e-12);
        // Crown at 2/3 of the stroke + clearance: the top two segments are exposed fully, the third not at all.
        let gap = 2.0 * stroke_clearance / 3.0;
        assert!(w.liner_segment_exposed_area(2, gap) < 1e-12);
        assert!((w.liner_segment_exposed_area(0, gap) - PI * 0.086 * stroke_clearance / 3.0).abs() < 1e-12);
        assert_eq!(w.liner_segment_exposed_area(0, 0.0), 0.0);
    }

    /// Recorded from the single-cylinder model (re-recorded when the oil heat paths were revised: oil-block
    /// 100 W/K, oil-coolant 30 W/K, forced-convection sump; and when the valve head and stem conduction
    /// were put in series with the seat and guide contacts; and with the measured viscosity of the coolant;
    /// `PRINT_BASELINE=1` prints it) with the
    /// scenario of `single_cylinder_regression`: temperatures (K) of head face, head bulk, liner 0..2,
    /// piston, valve 0, valve 1, intake port, exhaust port, block, coolant, oil, thermostat opening.
    const BASELINE: [f64; 14] = [
        3.9539499509200726e2,
        3.87280398645236e2,
        3.7254987207382106e2,
        3.725498720738234e2,
        3.7254987207382106e2,
        3.7228409815641555e2,
        4.045830903861752e2,
        7.579799516179369e2,
        3.897543886122827e2,
        3.903408297298429e2,
        3.681065065520727e2,
        3.616206107528818e2,
        3.6863141425688946e2,
        4.1887151669780735e-2,
    ];

    #[test]
    fn single_cylinder_regression() {
        let mut w = walls();
        let dt = 0.5;
        for step in 0..1200 {
            let e = (3000.0 + 1000.0 * ((step as f64) * 0.02).sin()) * dt;
            let c = w.cylinders[0].clone();
            w.net.deposit(c.head_face, 0.4 * e);
            for &l in &c.liner {
                w.net.deposit(l, 0.1 * e);
            }
            w.net.deposit(c.piston, 0.12 * e);
            w.net.deposit(c.valves[1], 0.08 * e);
            w.net.deposit(c.valves[0], 0.03 * e);
            w.net.deposit(c.exhaust_port, 0.04 * e);
            w.net.deposit(c.intake_port, 0.03 * e);
            w.deposit_friction_heat(250.0 * dt);
            w.set_valve_seated(0, 1, step % 7 < 4);
            let speed = if step < 600 { 200.0 } else { 350.0 };
            let air = if step < 900 { 3.0 } else { 15.0 };
            w.step(dt, speed, air);
        }
        let c = &w.cylinders[0];
        let got = [
            w.net.temperature(c.head_face),
            w.net.temperature(c.head_bulk),
            w.net.temperature(c.liner[0]),
            w.net.temperature(c.liner[1]),
            w.net.temperature(c.liner[2]),
            w.net.temperature(c.piston),
            w.net.temperature(c.valves[0]),
            w.net.temperature(c.valves[1]),
            w.net.temperature(c.intake_port),
            w.net.temperature(c.exhaust_port),
            w.net.temperature(c.block),
            w.coolant_temperature().unwrap(),
            w.oil_temperature(),
            w.thermostat_opening().unwrap(),
        ];
        if std::env::var_os("PRINT_BASELINE").is_some() {
            for g in &got {
                println!("BASELINE {g:e}");
            }
        }
        for (i, (g, b)) in got.iter().zip(BASELINE).enumerate() {
            assert!((g - b).abs() < 1e-9, "quantity {i}: {g} vs baseline {b}");
        }
        assert!(!w.fan_on());
    }

    #[test]
    fn symmetric_heating_gives_symmetric_temperatures() {
        for air in [false, true] {
            let mut w = EngineWalls::build(&if air { air_spec(4) } else { spec_n(4) });
            let dt = 0.5;
            for _ in 0..2400 {
                for c in 0..4 {
                    deposit_gas_heat(&mut w, c, 800.0, dt);
                }
                w.step(dt, 250.0, 8.0);
            }
            let hb = |c: usize| w.net.temperature(w.cylinders[c].head_bulk);
            let bl = |c: usize| w.net.temperature(w.cylinders[c].block);
            assert!((hb(0) - hb(3)).abs() < 1e-9 && (hb(1) - hb(2)).abs() < 1e-9, "air {air}: head asymmetry");
            assert!((bl(0) - bl(3)).abs() < 1e-9 && (bl(1) - bl(2)).abs() < 1e-9, "air {air}: block asymmetry");
            // Middle cylinders have no end face to lose heat through: hotter than the ends.
            assert!(hb(1) > hb(0) + 1e-6, "air {air}: middle {} not hotter than end {}", hb(1), hb(0));
            assert!(bl(1) > bl(0) + 1e-6, "air {air}: block middle not hotter");
        }
    }

    #[test]
    fn conduction_between_cylinders_spreads_heat() {
        let mut w = EngineWalls::build(&spec_n(3));
        let dt = 0.5;
        for _ in 0..2000 {
            deposit_gas_heat(&mut w, 0, 2000.0, dt); // only cylinder 0 fires
            w.step(dt, 250.0, 8.0);
        }
        let hb = |c: usize| w.net.temperature(w.cylinders[c].head_bulk);
        assert!(hb(0) > hb(1) && hb(1) > hb(2), "{} {} {}", hb(0), hb(1), hb(2));
    }

    #[test]
    fn fan_thermoswitch_has_hysteresis() {
        let mut s = spec_n(1);
        s.fan = Some(ElectricFan { on_temperature: 371.15, off_temperature: 366.15, air_speed: 6.0 });
        let mut w = EngineWalls::build(&s);
        let speed = 250.0;
        // Below on-temperature: off.
        w.step(0.5, speed, 0.0);
        assert!(!w.fan_on());
        // Heat the coolant above the on-temperature: fan on.
        let cool = w.coolant.unwrap();
        w.net.set_temperature(cool, 373.0);
        w.step(0.1, speed, 0.0);
        assert!(w.fan_on());
        // In the hysteresis band the fan stays on.
        w.net.set_temperature(cool, 368.0);
        w.step(0.01, speed, 0.0);
        assert!(w.fan_on());
        // At or below the off-temperature: off, and it stays off in the band.
        w.net.set_temperature(cool, 365.0);
        w.step(0.01, speed, 0.0);
        assert!(!w.fan_on());
        w.net.set_temperature(cool, 368.0);
        w.step(0.01, speed, 0.0);
        assert!(!w.fan_on());
    }

    #[test]
    fn fan_raises_radiator_conductance_at_standstill() {
        let rejected = |fan: Option<ElectricFan>| {
            let mut s = spec_n(1);
            s.fan = fan;
            s.fan_air_factor = 0.0;
            s.thermostat.opening = 1.0;
            s.thermostat.time_constant = 0.0;
            let mut w = EngineWalls::build(&s);
            w.net.set_temperature(w.coolant.unwrap(), 380.0);
            w.step(0.01, 250.0, 0.0);
            w.net.energy_to_boundaries()
        };
        let none = rejected(None);
        let with_fan = rejected(Some(ElectricFan { on_temperature: 350.0, ..ElectricFan::typical() }));
        assert!(with_fan > none, "fan {with_fan} J vs none {none} J");
    }

    #[test]
    fn air_cooled_head_is_hotter_without_air() {
        let run = |air_speed: f64| {
            let mut w = EngineWalls::build(&air_spec(1));
            let dt = 0.5;
            for _ in 0..1200 {
                deposit_gas_heat(&mut w, 0, 1500.0, dt);
                w.step(dt, 200.0, air_speed);
            }
            w.head_temperature()
        };
        let still = run(0.0);
        let fast = run(20.0);
        assert!(still > fast + 20.0, "still {still} K vs 20 m/s {fast} K");
    }

    #[test]
    fn blower_cools_proportionally_to_engine_speed() {
        let run = |speed: f64| {
            let mut s = air_spec(1);
            s.cooling = Cooling::Air(AirCooling {
                blower: Some(Blower { air_speed_at_ref: 15.0, ref_speed: 300.0 }),
                ..AirCooling::typical()
            });
            let mut w = EngineWalls::build(&s);
            for _ in 0..1200 {
                deposit_gas_heat(&mut w, 0, 1500.0, 0.5);
                w.step(0.5, speed, 0.0);
            }
            w.head_temperature()
        };
        assert!(run(30.0) > run(300.0) + 10.0);
    }

    #[test]
    fn oil_cooler_lowers_oil_temperature() {
        let run = |ua: f64| {
            let mut s = air_spec(1);
            s.cooling = Cooling::Air(AirCooling { oil_cooler_ua: ua, ..AirCooling::typical() });
            let mut w = EngineWalls::build(&s);
            for _ in 0..2400 {
                deposit_gas_heat(&mut w, 0, 300.0, 0.5);
                w.deposit_friction_heat(200.0 * 0.5);
                w.step(0.5, 200.0, 10.0);
            }
            w.oil_temperature()
        };
        assert!(run(40.0) < run(0.0) - 1.0);
    }

    #[test]
    fn friction_heat_is_fully_deposited() {
        for s in [spec_n(3), air_spec(2)] {
            let mut w = EngineWalls::build(&s);
            w.deposit_friction_heat(1000.0);
            assert!((w.net.pending_deposits() - 1000.0).abs() < 1e-9);
        }
    }

    #[test]
    fn oil_has_coolant_path_and_sump_cools_with_air_speed() {
        let run = |oil_coolant: f64, air: f64| {
            let mut spec = spec_n(1);
            spec.oil_coolant_conductance = oil_coolant;
            let mut w = EngineWalls::build(&spec);
            for _ in 0..4000 {
                deposit_gas_heat(&mut w, 0, 6000.0, 1.0);
                w.deposit_friction_heat(3000.0);
                w.step(1.0, 400.0, air);
            }
            w.oil_temperature()
        };
        assert!(run(30.0, 0.0) < run(0.0, 0.0) - 5.0, "oil-coolant path must lower the oil temperature");
        assert!(run(30.0, 25.0) < run(30.0, 0.0), "sump must cool better with air speed");
    }

    #[test]
    fn passage_model_cools_better_than_bluff_body_with_blower() {
        let build = |model: AirSideModel| {
            let mut s = air_spec(1);
            if let Cooling::Air(a) = &mut s.cooling {
                a.blower = Some(Blower { air_speed_at_ref: 25.0, ref_speed: 314.16 });
            }
            s.air_side_model = model;
            let mut w = EngineWalls::build(&s);
            for _ in 0..6000 {
                deposit_gas_heat(&mut w, 0, 5000.0, 1.0);
                w.deposit_friction_heat(2000.0);
                w.step(1.0, 400.0, 0.0);
            }
            w.head_temperature()
        };
        assert!(build(AirSideModel::FinPassage) < build(AirSideModel::BluffCylinder) - 10.0);
        assert_eq!(build(AirSideModel::Auto), build(AirSideModel::FinPassage));
    }
}
