//! Description of the intake and exhaust duct systems of an engine, read from the preset
//! (milestone 2, architecture §3.2, §6.4, §7).
//!
//! A duct system is a graph of 1D pipes and 0D volumes joined by links. Every pipe end must be used
//! by exactly one link. TOML layout:
//!
//! ```toml
//! [[pipe]]
//! name = "runner"
//! length = "200 mm"
//! diameter = "36 mm"        # or diameter_left / diameter_right (linear taper)
//! dx = "12 mm"              # target cell length
//! wall = "aluminium"        # cast_iron | aluminium | steel | stainless
//! wall_thickness = "3 mm"
//! heat = "colburn"          # colburn | engine (laws measured on running engines) | adiabatic | "<h> W/m2K"
//! friction = "blasius"      # blasius | haaland | inviscid
//! head_port = "intake"      # optional: wall owned by the engine head (intake | exhaust)
//! cylinder = 1              # cylinder of that head port (1-based, default 1)
//!
//! [[volume]]
//! name = "airbox"
//! volume = "5 L"
//!
//! [[link]]
//! type = "open"             # open | closed | valves | junction | volume | throttle | orifice | filter
//! port = "snorkel:left"
//! # pressure = "1.6 bar"      # gas outside when it is not the ambient air (test bench): pressure, temperature,
//! # temperature = "45 degC"   # and mass fraction of burned gas
//! # burned_fraction = 0.1
//!
//! [[link]]
//! type = "valves"
//! kind = "intake"
//! cylinder = 2              # 1-based, default 1; every cylinder needs one intake and one exhaust link
//! port = "port2:right"
//!
//! [[link]]
//! type = "filter"           # air filter element (Darcy-Forchheimer) between two pipe ends
//! upstream = "snorkel:right"
//! downstream = "clean_side:left"
//! area = "300 cm2"          # filter face area (optional, default 300 cm²)
//! rated_flow = "0.1 kg/s"   # pressure drop `rated_dp` at `rated_flow`
//! rated_dp = "2.5 kPa"
//!
//! [[perforate]]             # perforated section of a pipe (silencers), not a link
//! pipe = "core"
//! from = "50 mm"            # section along the pipe (default: whole pipe)
//! to = "350 mm"
//! volume = "chamber"        # either a 0D volume ...
//! # outer = "annulus"       # ... or a concentric pipe (same cell size)
//! porosity = 0.08           # open-area ratio
//! hole_diameter = "3.5 mm"
//! absorbent_resistivity = "20000 Pa*s/m2"   # optional fibre fill (Delany & Bazley range)
//! absorbent_thickness = "25 mm"
//! ```

pub mod draft;
pub mod edit;
mod graft;
pub mod resize;
pub mod turbo;

use crate::{t, tf};
use crate::flow::face::End;
use crate::flow::valve::ValveKind;
use crate::network::{Absorbent, AirFilter, Perforate};
use crate::preset::{PresetError, Table};
use crate::thermal::materials::Material;
use crate::units::Dim;

/// Friction model of a pipe.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum DuctFriction {
    /// No wall friction.
    Inviscid,
    /// Blasius smooth-pipe law.
    Blasius,
    /// Haaland 1983 with a wall roughness, m.
    Haaland(f64),
}

/// Gas-side wall heat transfer model of a pipe.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum DuctHeat {
    /// No heat transfer.
    Adiabatic,
    /// Constant coefficient, W/(m²·K).
    Constant(f64),
    /// Colburn analogy.
    Colburn,
    /// Laws measured on running engines, chosen by the place of the pipe: intake, exhaust port, exhaust pipe.
    #[serde(alias = "CatonHeywood")]
    Engine,
}

/// One pipe of the duct system.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct DuctPipe {
    /// Unique name.
    pub name: String,
    /// Length, m.
    pub length: f64,
    /// Diameter at the left end, m.
    pub d_left: f64,
    /// Diameter at the right end, m.
    pub d_right: f64,
    /// Target cell length, m.
    pub dx: f64,
    /// Friction model.
    pub friction: DuctFriction,
    /// Heat transfer model.
    pub heat: DuctHeat,
    /// Wall material.
    pub wall: Material,
    /// Wall thickness, m.
    pub wall_thickness: f64,
    /// Optional insulation (conductivity W/(m·K), thickness m).
    pub insulation: Option<(f64, f64)>,
    /// Outer emissivity (defaults to the material value).
    pub emissivity: f64,
    /// Port in the cylinder head: its wall is the engine's port wall node instead of its own.
    pub head_port: Option<ValveKind>,
    /// Cylinder (0-based) whose head carries this port (meaningful with `head_port`).
    pub cylinder: usize,
    /// Initial gas and wall temperature, K.
    pub initial_temperature: f64,
}

/// One 0D volume (airbox, plenum, expansion chamber).
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct DuctVolume {
    /// Unique name.
    pub name: String,
    /// Volume, m³.
    pub volume: f64,
    /// Initial temperature, K.
    pub initial_temperature: f64,
    /// Heat conductance of the walls to ambient air, W/K (intercooler `UA`; 0 = adiabatic).
    pub heat_conductance: f64,
}

/// A pipe end.
#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct PortRef {
    /// Pipe index.
    pub pipe: usize,
    /// End of the pipe.
    pub end: End,
}

/// Gas outside an open end. By default the ambient air (the fresh mixture on the intake side of a premixed engine).
#[derive(Debug, Clone, Copy, PartialEq, Default, serde::Serialize, serde::Deserialize)]
pub struct Outside {
    /// Imposed pressure, Pa.
    pub pressure: Option<f64>,
    /// Imposed temperature, K.
    pub temperature: Option<f64>,
    /// Mass fraction of burned gas mixed with it (recirculated exhaust gas).
    pub burned: f64,
}

/// A link of the duct graph.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum DuctLink {
    /// All the valves of a kind of one cylinder open onto this pipe end (siamese port **[S]**).
    Valves {
        /// Cylinder, 0-based.
        cylinder: usize,
        /// Intake or exhaust valves.
        kind: ValveKind,
        /// Pipe end.
        port: PortRef,
    },
    /// Open end to the atmosphere; an acoustic source.
    Open {
        /// Pipe end.
        port: PortRef,
        /// Apply the 0.6 r end correction.
        end_correction: bool,
        /// Sound track the mouth radiates into.
        track: String,
        /// Mouth position relative to the crankshaft centre, m.
        position: [f64; 3],
        /// Gas outside this end when it is not the ambient air: a bench that imposes a boost or a back pressure, or recirculated
        /// exhaust gas.
        #[serde(default)]
        outside: Outside,
    },
    /// Closed (reflecting) end.
    Closed {
        /// Pipe end.
        port: PortRef,
    },
    /// Constant-pressure junction of several pipe ends.
    Junction {
        /// Pipe ends.
        ports: Vec<PortRef>,
    },
    /// Pipe end opening into a 0D volume.
    Volume {
        /// Volume index.
        volume: usize,
        /// Pipe end.
        port: PortRef,
        /// Inflow loss coefficient (pipe drawing from the volume).
        loss: f64,
    },
    /// Butterfly throttle between two pipe ends.
    Throttle {
        /// Upstream pipe end.
        a: PortRef,
        /// Downstream pipe end.
        b: PortRef,
        /// Throttle bore, m.
        bore: f64,
        /// Spindle diameter, m.
        shaft_diameter: f64,
        /// Plate angle when closed, rad (from the plane normal to the bore axis).
        closed_angle: f64,
    },
    /// Fixed restriction (calibrated orifice, restrictive silencer core, baffle) between two pipe
    /// ends: quasi-steady orifice of effective area `cd · πd²/4` **[S]**.
    Orifice {
        /// Upstream pipe end.
        a: PortRef,
        /// Downstream pipe end.
        b: PortRef,
        /// Orifice diameter, m.
        diameter: f64,
        /// Discharge coefficient.
        cd: f64,
    },
    /// Air filter element between two pipe ends (Darcy-Forchheimer loss **[SE]**).
    Filter {
        /// Dirty side.
        a: PortRef,
        /// Clean side.
        b: PortRef,
        /// Element.
        filter: AirFilter,
    },
    /// Compressor of turbocharger `turbo` from the inlet end `a` to the outlet end `b`.
    Compressor {
        /// Inlet pipe end.
        a: PortRef,
        /// Outlet pipe end.
        b: PortRef,
        /// Index in [`DuctSystem::turbos`].
        turbo: usize,
    },
    /// Turbine of turbocharger `turbo` from the inlet end `a` to the outlet end `b`.
    Turbine {
        /// Inlet pipe end.
        a: PortRef,
        /// Outlet pipe end.
        b: PortRef,
        /// Index in [`DuctSystem::turbos`].
        turbo: usize,
    },
    /// Pressure-actuated valve (wastegate, blow-off valve) between two pipe ends: an orifice whose
    /// opening fraction is `clamp((p_sense − p_reference − threshold)/span, 0, 1)` (diaphragm against a
    /// preloaded spring, quasi-static **[S]**).
    Valve {
        /// Upstream pipe end.
        a: PortRef,
        /// Downstream pipe end.
        b: PortRef,
        /// Full-open diameter, m.
        diameter: f64,
        /// Discharge coefficient.
        cd: f64,
        /// Pressure acting on the diaphragm.
        sense: Sense,
        /// Pressure on the other side of the diaphragm (`None`: ambient).
        reference: Option<Sense>,
        /// Pressure difference at which the valve starts to open, Pa.
        threshold: f64,
        /// Further pressure difference to open fully, Pa.
        span: f64,
        /// Where the gas goes (blow-off valves with a mouth of their own; see
        /// [`DuctSystem::vent_mouth`]).
        discharge: Discharge,
    },
}

/// Discharge of a blow-off valve (preset key `discharge` of a `valve` link).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub enum Discharge {
    /// Vented to the atmosphere.
    #[default]
    Atmosphere,
    /// Recirculated to the compressor inlet. Only the sound differs from [`Self::Atmosphere`]: the
    /// simulated gas still leaves through the mouth **[S]**.
    Recirculated,
    /// No blow-off valve: kept closed, the compressor surges when the throttle closes.
    None,
}

impl Discharge {
    /// Preset keys, in the order of the parameter values.
    pub const KEYS: [&'static str; 3] = ["atmosphere", "recirculated", "none"];

    /// Value of a preset key.
    pub fn from_key(key: &str) -> Option<Self> {
        Self::KEYS.iter().position(|k| *k == key).map(Self::from_index)
    }

    /// Value of a parameter index (the last one beyond the range).
    pub fn from_index(i: usize) -> Self {
        match i {
            0 => Self::Atmosphere,
            1 => Self::Recirculated,
            _ => Self::None,
        }
    }
}

/// Where a valve actuator reads a pressure.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum Sense {
    /// A pipe end (its frozen end pressure).
    Port(PortRef),
    /// A 0D volume.
    Volume(usize),
}

/// What the outside of a perforated section opens onto.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum PerforateTarget {
    /// A 0D volume (expansion chamber, resonator cavity).
    Volume(usize),
    /// The cells of another pipe (concentric annulus), aligned from its left end.
    Pipe(usize),
}

/// A perforated pipe section (silencer element, architecture §10, §23.2).
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct DuctPerforate {
    /// Perforated pipe.
    pub pipe: usize,
    /// Start and end of the section along the pipe, m.
    pub range: (f64, f64),
    /// Outside.
    pub target: PerforateTarget,
    /// Holes and fill.
    pub perforate: Perforate,
}

/// A complete duct system (intake and exhaust in one graph).
#[derive(Debug, Clone, PartialEq, Default, serde::Serialize, serde::Deserialize)]
pub struct DuctSystem {
    /// Pipes.
    pub pipes: Vec<DuctPipe>,
    /// Volumes.
    pub volumes: Vec<DuctVolume>,
    /// Links.
    pub links: Vec<DuctLink>,
    /// Perforated sections.
    pub perforates: Vec<DuctPerforate>,
    /// Turbochargers.
    pub turbos: Vec<crate::network::Turbocharger>,
}

/// Length of the core of an added silencer, m (inline-4 preset).
const SILENCER_CORE: f64 = 0.42;
/// Unperforated length at each end of the core, m (inline-4 preset).
const SILENCER_END: f64 = 0.03;
/// Shell volume of an added silencer, m³ (inline-4 preset).
const SILENCER_SHELL: f64 = 6e-3;
/// Fibre of an added silencer: basalt or glass wool, range of Delany & Bazley 1970 (inline-4 preset).
pub const SILENCER_FIBRE: Absorbent = Absorbent { resistivity: 15_000.0, thickness: 0.04 };

fn invalid(key: &str, msg: impl Into<String>) -> PresetError {
    PresetError::Invalid { key: key.into(), msg: msg.into() }
}

/// Nodes reached from `start`, itself included, nearest first.
fn reach(adj: &[Vec<usize>], start: usize) -> Vec<usize> {
    let mut seen = vec![false; adj.len()];
    seen[start] = true;
    let mut out = vec![start];
    let mut i = 0;
    while i < out.len() {
        for &m in &adj[out[i]] {
            if !std::mem::replace(&mut seen[m], true) {
                out.push(m);
            }
        }
        i += 1;
    }
    out
}

/// 1-based `cylinder` key (default 1) converted to a 0-based index.
fn cylinder_index(t: &Table, key: &str, cylinders: usize) -> Result<usize, PresetError> {
    let c = t.number_or("cylinder", 1.0)?;
    if c < 1.0 || c > cylinders as f64 || c.fract() != 0.0 {
        return Err(invalid(key, tf!("cylinder {c} out of 1..{cylinders}")));
    }
    Ok(c as usize - 1)
}

fn material(t: &Table, key: &str, default: Material) -> Result<Material, PresetError> {
    Ok(match t.choice_or(key, &["cast_iron", "aluminium", "steel", "stainless"], "")?.as_str() {
        "cast_iron" => Material::CastIron,
        "aluminium" => Material::AluminiumAlloy,
        "steel" => Material::CarbonSteel,
        "stainless" => Material::StainlessSteel,
        _ => default,
    })
}

impl DuctSystem {
    /// Sets the type of discharge of the valves fed by pipe `pipe`.
    pub fn set_discharge(&mut self, pipe: usize, to: Discharge) {
        for l in &mut self.links {
            if let DuctLink::Valve { a, discharge, .. } = l {
                if a.pipe == pipe {
                    *discharge = to;
                }
            }
        }
    }

    /// Mouth (in the order of the open links) of blow-off valve `link`: a valve held by the manifold
    /// pressure whose outlet pipe opens to the outside. `None` for any other link, wastegates included.
    pub fn vent_mouth(&self, link: usize) -> Option<usize> {
        let DuctLink::Valve { b, reference: Some(_), .. } = &self.links[link] else { return None };
        self.links.iter().filter_map(|l| if let DuctLink::Open { port, .. } = l { Some(port) } else { None }).position(|p| p.pipe == b.pipe && p.end != b.end)
    }

    /// Reads `[[pipe]]`, `[[volume]]` and `[[link]]`. Returns `None` if the preset has no pipes
    /// (milestone-1 constant-pressure reservoirs).
    pub fn from_table(t: &Table, ambient_temperature: f64, cylinders: usize) -> Result<Option<Self>, PresetError> {
        let pipe_tables = t.tables("pipe")?;
        if pipe_tables.is_empty() {
            return Ok(None);
        }
        let mut sys = DuctSystem::default();
        for (i, p) in pipe_tables.iter().enumerate() {
            let key = |k: &str| format!("pipe[{i}].{k}");
            let name = p.string("name").map_err(|_| PresetError::Missing(key("name")))?;
            let (d_left, d_right) = if p.has("diameter") {
                let d = p.quantity("diameter", Dim::Length)?;
                (d, d)
            } else {
                (p.quantity("diameter_left", Dim::Length)?, p.quantity("diameter_right", Dim::Length)?)
            };
            let length = p.quantity("length", Dim::Length)?;
            if length <= 0.0 || d_left <= 0.0 || d_right <= 0.0 {
                return Err(invalid(&key("length"), t!("length and diameters must be positive")));
            }
            let friction = match p.choice_or("friction", &["blasius", "haaland", "inviscid"], "blasius")?.as_str() {
                "inviscid" => DuctFriction::Inviscid,
                // Drawn steel tube roughness ≈ 0.0015 mm, commercial steel 0.045 mm
                // (Moody chart values, White, Fluid Mechanics, Table 6.1).
                "haaland" => DuctFriction::Haaland(p.quantity_or("roughness", Dim::Length, 0.045e-3)?),
                _ => DuctFriction::Blasius,
            };
            let heat = match p.string("heat").unwrap_or_else(|_| "colburn".into()).as_str() {
                "colburn" => DuctHeat::Colburn,
                // `caton_heywood`: former name, for the ports only.
                "engine" | "caton_heywood" => DuctHeat::Engine,
                "adiabatic" => DuctHeat::Adiabatic,
                other => DuctHeat::Constant(
                    crate::units::parse_quantity(other, Dim::HeatTransferCoeff)
                        .map_err(|source| PresetError::Unit { key: key("heat"), source })?,
                ),
            };
            let head_port = match p.choice_or("head_port", &["intake", "exhaust", "none"], "none")?.as_str() {
                "intake" => Some(ValveKind::Intake),
                "exhaust" => Some(ValveKind::Exhaust),
                _ => None,
            };
            let wall = material(p, "wall", Material::CarbonSteel)?;
            let insulation = if p.has("insulation_thickness") {
                Some((p.quantity("insulation_conductivity", Dim::ThermalConductivity)?, p.quantity("insulation_thickness", Dim::Length)?))
            } else {
                None
            };
            sys.pipes.push(DuctPipe {
                name,
                length,
                d_left,
                d_right,
                dx: p.quantity_or("dx", Dim::Length, 0.015)?,
                friction,
                heat,
                wall,
                // 1.5 mm: typical motorcycle header tube wall (order of magnitude).
                wall_thickness: p.quantity_or("wall_thickness", Dim::Length, 1.5e-3)?,
                insulation,
                emissivity: p.number_or("emissivity", wall.emissivity())?,
                head_port,
                cylinder: cylinder_index(p, &key("cylinder"), cylinders)?,
                initial_temperature: p.quantity_or("initial_temperature", Dim::Temperature, ambient_temperature)?,
            });
        }
        for (i, v) in t.tables("volume")?.iter().enumerate() {
            sys.volumes.push(DuctVolume {
                name: v.string("name").map_err(|_| PresetError::Missing(format!("volume[{i}].name")))?,
                volume: v.quantity("volume", Dim::Volume)?,
                initial_temperature: v.quantity_or("initial_temperature", Dim::Temperature, ambient_temperature)?,
                heat_conductance: v.quantity_or("heat_conductance", Dim::ThermalConductance, 0.0)?,
            });
        }
        for (i, tb) in t.tables("turbo")?.iter().enumerate() {
            let key = |k: &str| format!("turbo[{i}].{k}");
            let rpm = std::f64::consts::TAU / 60.0;
            sys.turbos.push(crate::network::Turbocharger {
                name: tb.string("name").map_err(|_| PresetError::Missing(key("name")))?,
                compressor: crate::network::Compressor {
                    tip_diameter: tb.quantity("compressor_tip_diameter", Dim::Length)?,
                    blades: tb.number("compressor_blades")?,
                    backsweep: tb.quantity("compressor_backsweep", Dim::Angle)?,
                    exit_width: tb.quantity("compressor_exit_width", Dim::Length)?,
                    eta_max: tb.number("compressor_peak_efficiency")?,
                    design_flow_coefficient: tb.number("compressor_design_flow_coefficient")?,
                    inducer_diameter: tb.quantity("compressor_inducer_diameter", Dim::Length)?,
                    duct_length: tb.quantity_or("compressor_duct_length", Dim::Length, 0.3)?,
                },
                turbine: crate::network::Turbine {
                    tip_diameter: tb.quantity("turbine_tip_diameter", Dim::Length)?,
                    nozzle_area: tb.quantity("turbine_nozzle_area", Dim::Area)?,
                    eta_max: tb.number("turbine_peak_efficiency")?,
                },
                inertia: tb.quantity("inertia", Dim::Inertia)?,
                bearing: tb.number_or("bearing_friction", 0.0)?,
                initial_speed: tb.quantity_or("initial_speed", Dim::AngularVelocity, 30_000.0 * rpm)?,
            });
        }
        for (i, l) in t.tables("link")?.iter().enumerate() {
            let key = |k: &str| format!("link[{i}].{k}");
            let port = |k: &str| -> Result<PortRef, PresetError> { sys.port(&l.string(k).map_err(|_| PresetError::Missing(key(k)))?, &key(k)) };
            // "ports": the two-stroke equivalent of "valves" (intake = crankcase inlet, exhaust = exhaust port).
            let kinds = ["open", "closed", "valves", "ports", "junction", "volume", "throttle", "orifice", "filter", "compressor", "turbine", "valve"];
            let turbo = |k: &str| -> Result<usize, PresetError> {
                let name = l.string(k).map_err(|_| PresetError::Missing(key(k)))?;
                sys.turbos.iter().position(|t| t.name == name).ok_or_else(|| invalid(&key(k), tf!("unknown turbo '{name}'")))
            };
            let sense = |k: &str| -> Result<Sense, PresetError> {
                let v = l.string(k).map_err(|_| PresetError::Missing(key(k)))?;
                if let Some(vi) = sys.volumes.iter().position(|x| x.name == v) {
                    Ok(Sense::Volume(vi))
                } else {
                    Ok(Sense::Port(sys.port(&v, &key(k))?))
                }
            };
            let link = match l.choice("type", &kinds)?.as_str() {
                "open" => DuctLink::Open {
                    port: port("port")?,
                    end_correction: l.boolean("end_correction").unwrap_or(false),
                    track: l.string("track").unwrap_or_else(|_| "exhaust".into()),
                    position: [
                        l.quantity_or("x", Dim::Length, 0.0)?,
                        l.quantity_or("y", Dim::Length, 0.0)?,
                        l.quantity_or("z", Dim::Length, 0.0)?,
                    ],
                    outside: Outside {
                        pressure: l.has("pressure").then(|| l.quantity("pressure", Dim::Pressure)).transpose()?,
                        temperature: l.has("temperature").then(|| l.quantity("temperature", Dim::Temperature)).transpose()?,
                        burned: l.number_or("burned_fraction", 0.0)?,
                    },
                },
                "closed" => DuctLink::Closed { port: port("port")? },
                "valves" | "ports" => DuctLink::Valves {
                    cylinder: cylinder_index(l, &key("cylinder"), cylinders)?,
                    kind: match l.choice("kind", &["intake", "exhaust"])?.as_str() {
                        "intake" => ValveKind::Intake,
                        _ => ValveKind::Exhaust,
                    },
                    port: port("port")?,
                },
                "junction" => {
                    let names = match l.has("ports") {
                        true => l.strings("ports")?,
                        false => return Err(PresetError::Missing(key("ports"))),
                    };
                    if names.len() < 2 {
                        return Err(invalid(&key("ports"), t!("a junction needs at least two pipe ends")));
                    }
                    DuctLink::Junction { ports: names.iter().map(|n| sys.port(n, &key("ports"))).collect::<Result<_, _>>()? }
                }
                "volume" => {
                    let name = l.string("volume").map_err(|_| PresetError::Missing(key("volume")))?;
                    let volume = sys
                        .volumes
                        .iter()
                        .position(|v| v.name == name)
                        .ok_or_else(|| invalid(&key("volume"), tf!("unknown volume '{name}'")))?;
                    DuctLink::Volume { volume, port: port("port")?, loss: l.number_or("loss", 0.0)? }
                }
                "compressor" => DuctLink::Compressor { a: port("upstream")?, b: port("downstream")?, turbo: turbo("turbo")? },
                "turbine" => DuctLink::Turbine { a: port("upstream")?, b: port("downstream")?, turbo: turbo("turbo")? },
                "valve" => DuctLink::Valve {
                    a: port("upstream")?,
                    b: port("downstream")?,
                    diameter: l.quantity("diameter", Dim::Length)?,
                    cd: l.number_or("cd", 0.61)?,
                    sense: sense("sense")?,
                    reference: if l.has("reference") { Some(sense("reference")?) } else { None },
                    threshold: l.quantity("threshold", Dim::Pressure)?,
                    span: l.quantity("span", Dim::Pressure)?.max(1.0),
                    discharge: if l.has("discharge") {
                        let k = l.string("discharge")?;
                        Discharge::from_key(&k).ok_or_else(|| invalid(&key("discharge"), tf!("'{k}' (expected {})", Discharge::KEYS.join(", "))))?
                    } else {
                        Discharge::default()
                    },
                },
                "orifice" => DuctLink::Orifice {
                    a: port("upstream")?,
                    b: port("downstream")?,
                    diameter: l.quantity("diameter", Dim::Length)?,
                    // Sharp-edged thin orifice, Cd ≈ 0.61 at high Reynolds number (ISO 5167-2;
                    // Idelchik, Handbook of Hydraulic Resistance, §4).
                    cd: l.number_or("cd", 0.61)?,
                },
                "filter" => DuctLink::Filter {
                    a: port("upstream")?,
                    b: port("downstream")?,
                    filter: AirFilter {
                        // Panel filter of a small car / large motorcycle: ~300 cm² face, ~2.5 kPa at
                        // 0.1 kg/s when clean (typical, to verify; see network::filter).
                        area: l.quantity_or("area", Dim::Area, 0.03)?,
                        rated_flow: l.quantity_or("rated_flow", Dim::MassFlow, 0.1)?,
                        rated_dp: l.quantity_or("rated_dp", Dim::Pressure, 2500.0)?,
                        linear_share: l.number_or("linear_share", 0.5)?.clamp(0.0, 1.0),
                        enabled: l.boolean("enabled").unwrap_or(true),
                    },
                },
                _ => DuctLink::Throttle {
                    a: port("upstream")?,
                    b: port("downstream")?,
                    bore: l.quantity("bore", Dim::Length)?,
                    shaft_diameter: l.quantity_or("shaft_diameter", Dim::Length, 0.0)?,
                    // 5–10° closed angle is usual so that the plate does not jam
                    // (Heywood 1988 §7.2.1).
                    closed_angle: l.quantity_or("closed_angle", Dim::Angle, 8f64.to_radians())?,
                },
            };
            sys.links.push(link);
        }
        for (i, f) in t.tables("perforate")?.iter().enumerate() {
            let key = |k: &str| format!("perforate[{i}].{k}");
            let name = f.string("pipe").map_err(|_| PresetError::Missing(key("pipe")))?;
            let pipe = sys.pipes.iter().position(|p| p.name == name).ok_or_else(|| invalid(&key("pipe"), tf!("unknown pipe '{name}'")))?;
            let length = sys.pipes[pipe].length;
            let range = (f.quantity_or("from", Dim::Length, 0.0)?, f.quantity_or("to", Dim::Length, length)?.min(length));
            if !(range.0 >= 0.0 && range.1 > range.0) {
                return Err(invalid(&key("from"), t!("empty perforated section")));
            }
            let target = if f.has("volume") {
                let v = f.string("volume")?;
                PerforateTarget::Volume(sys.volumes.iter().position(|x| x.name == v).ok_or_else(|| invalid(&key("volume"), tf!("unknown volume '{v}'")))?)
            } else {
                let o = f.string("outer").map_err(|_| PresetError::Missing(key("volume")))?;
                PerforateTarget::Pipe(sys.pipes.iter().position(|x| x.name == o).ok_or_else(|| invalid(&key("outer"), tf!("unknown pipe '{o}'")))?)
            };
            let absorbent = if f.has("absorbent_resistivity") {
                Some(Absorbent {
                    resistivity: f.quantity("absorbent_resistivity", Dim::FlowResistivity)?,
                    thickness: f.quantity_or("absorbent_thickness", Dim::Length, 0.025)?,
                })
            } else {
                None
            };
            sys.perforates.push(DuctPerforate {
                pipe,
                range,
                target,
                perforate: Perforate {
                    // Silencer perforates: porosity 3–20 %, holes 2.5–5 mm (Munjal 2014, ch. on
                    // perforated elements; typical, to verify).
                    porosity: f.number_or("porosity", 0.08)?.clamp(0.0, 1.0),
                    hole_diameter: f.quantity_or("hole_diameter", Dim::Length, 3.5e-3)?,
                    // Discharge coefficient of short perforations 0.6–0.8 (typical, to verify).
                    cd: f.number_or("cd", 0.7)?,
                    absorbent,
                },
            });
        }
        sys.validate(cylinders)?;
        Ok(Some(sys))
    }

    /// Resolves `"<pipe>:left|right"` (preset key `key`, for error messages).
    pub fn port(&self, s: &str, key: &str) -> Result<PortRef, PresetError> {
        let (name, end) = s.rsplit_once(':').ok_or_else(|| invalid(key, tf!("'{s}': expected '<pipe>:left' or '<pipe>:right'")))?;
        let end = match end {
            "left" => End::Left,
            "right" => End::Right,
            _ => return Err(invalid(key, tf!("'{s}': end must be 'left' or 'right'"))),
        };
        let pipe = self.pipes.iter().position(|p| p.name == name).ok_or_else(|| invalid(key, tf!("unknown pipe '{name}'")))?;
        Ok(PortRef { pipe, end })
    }

    /// Pipe ends used by a link.
    pub fn link_ports(link: &DuctLink) -> Vec<PortRef> {
        match link {
            DuctLink::Valves { port, .. } | DuctLink::Open { port, .. } | DuctLink::Closed { port } | DuctLink::Volume { port, .. } => vec![*port],
            DuctLink::Junction { ports } => ports.clone(),
            DuctLink::Throttle { a, b, .. }
            | DuctLink::Orifice { a, b, .. }
            | DuctLink::Filter { a, b, .. }
            | DuctLink::Compressor { a, b, .. }
            | DuctLink::Turbine { a, b, .. }
            | DuctLink::Valve { a, b, .. } => vec![*a, *b],
        }
    }

    /// Checks that the network can be computed ([`DuctSystem::check_structure`]) and that it is a sensible engine
    /// ([`DuctSystem::check_circuit`]). The messages name the element or the cylinder and say what to do.
    pub fn validate(&self, cylinders: usize) -> Result<(), PresetError> {
        self.check_structure(cylinders)?;
        self.check_circuit(cylinders)
    }

    /// What the runtime needs: unique pipe names, references to existing elements, every pipe end used exactly
    /// once and one pipe end for each valve kind of each cylinder.
    pub fn check_structure(&self, cylinders: usize) -> Result<(), PresetError> {
        for (i, p) in self.pipes.iter().enumerate() {
            if self.pipes[..i].iter().any(|q| q.name == p.name) {
                return Err(invalid("pipe", tf!("duplicate pipe name '{}'", p.name)));
            }
        }
        let missing = || invalid("link", t!("a link refers to an element that does not exist"));
        let (np, nv) = (self.pipes.len(), self.volumes.len());
        let mut used = vec![[0usize; 2]; np];
        for l in &self.links {
            for p in Self::link_ports(l) {
                used.get_mut(p.pipe).ok_or_else(missing)?[(p.end == End::Right) as usize] += 1;
            }
            let sensed = |s: &Sense| match s {
                Sense::Port(p) => p.pipe < np,
                Sense::Volume(v) => *v < nv,
            };
            let found = match l {
                DuctLink::Volume { volume, .. } => *volume < nv,
                DuctLink::Compressor { turbo, .. } | DuctLink::Turbine { turbo, .. } => *turbo < self.turbos.len(),
                DuctLink::Valve { sense, reference, .. } => sensed(sense) && reference.as_ref().is_none_or(sensed),
                _ => true,
            };
            if !found {
                return Err(missing());
            }
        }
        for f in &self.perforates {
            let target = match f.target {
                PerforateTarget::Volume(v) => v < nv,
                PerforateTarget::Pipe(q) => q < np,
            };
            if f.pipe >= np || !target {
                return Err(missing());
            }
        }
        for (i, u) in used.iter().enumerate() {
            for (e, &n) in u.iter().enumerate() {
                if n == 1 {
                    continue;
                }
                let name = &self.pipes[i].name;
                let end = if e == 0 { t!("left") } else { t!("right") };
                return Err(invalid("link", match n {
                    0 => tf!("the {end} end of '{name}' is free: connect it to another element or to an inlet or outlet, or close it"),
                    _ => tf!("the {end} end of '{name}' is connected {n} times: keep only one connection"),
                }));
            }
        }
        for c in 0..cylinders {
            for kind in [ValveKind::Intake, ValveKind::Exhaust] {
                let n = self
                    .links
                    .iter()
                    .filter(|l| matches!(l, DuctLink::Valves { kind: k, cylinder, .. } if *k == kind && *cylinder == c))
                    .count();
                if n == 1 {
                    continue;
                }
                let k = c + 1;
                return Err(invalid("link", match (kind, n) {
                    (ValveKind::Intake, 0) => tf!("cylinder {k} has no intake duct: connect its intake valves to a pipe end"),
                    (ValveKind::Exhaust, 0) => tf!("cylinder {k} has no exhaust duct: connect its exhaust valves to a pipe end"),
                    (ValveKind::Intake, _) => tf!("the intake valves of cylinder {k} open onto {n} pipe ends: keep only one"),
                    (ValveKind::Exhaust, _) => tf!("the exhaust valves of cylinder {k} open onto {n} pipe ends: keep only one"),
                }));
            }
        }
        Ok(())
    }

    /// What makes an engine of the network: positive sizes, no element left aside, air for every intake and a way
    /// out for every exhaust. Call after [`DuctSystem::check_structure`].
    pub fn check_circuit(&self, cylinders: usize) -> Result<(), PresetError> {
        for p in &self.pipes {
            let name = &p.name;
            if !(p.length > 0.0 && p.d_left > 0.0 && p.d_right > 0.0) {
                return Err(invalid("pipe", tf!("'{name}': length and diameters must be positive")));
            }
        }
        let np = self.pipes.len();
        for (i, v) in self.volumes.iter().enumerate() {
            let name = &v.name;
            if self.volumes[..i].iter().any(|w| w.name == v.name) {
                return Err(invalid("volume", tf!("two volumes are named '{name}': rename one")));
            }
            if v.volume.is_nan() || v.volume <= 0.0 {
                return Err(invalid("volume", tf!("'{name}': the volume must be positive")));
            }
            let used = self.links.iter().any(|l| matches!(l, DuctLink::Volume { volume, .. } if *volume == i)) || self.perforates.iter().any(|f| f.target == PerforateTarget::Volume(i));
            if !used {
                return Err(invalid("volume", tf!("volume '{name}' has no pipe: connect one to it or remove it")));
            }
        }
        // Every element belongs to the circuit of a cylinder.
        let all = self.adjacency(true);
        let mut seen = vec![false; np + self.volumes.len()];
        for l in &self.links {
            if let DuctLink::Valves { cylinder, port, .. } = l
                && *cylinder < cylinders
            {
                for n in reach(&all, port.pipe) {
                    seen[n] = true;
                }
            }
        }
        if let Some(n) = seen.iter().position(|s| !s) {
            let name = if n < np { &self.pipes[n].name } else { &self.volumes[n - np].name };
            return Err(invalid("link", tf!("'{name}' is connected to no cylinder: connect it to the circuit or remove it")));
        }
        // Gas goes through the ducts, not through a wastegate or a blow-off valve.
        let flow = self.adjacency(false);
        let mouth: Vec<usize> = self.links.iter().filter_map(|l| if let DuctLink::Open { port, .. } = l { Some(port.pipe) } else { None }).collect();
        for c in 0..cylinders {
            for kind in [ValveKind::Intake, ValveKind::Exhaust] {
                let Some(port) = self.valve_port(c, kind) else { continue };
                let path = reach(&flow, port.pipe);
                if path.iter().any(|n| mouth.contains(n)) {
                    continue;
                }
                // The far end of the dead branch.
                let pipe = &self.pipes[path.into_iter().rfind(|&n| n < np).unwrap_or(port.pipe)].name;
                let k = c + 1;
                return Err(invalid("link", match kind {
                    ValveKind::Intake => tf!("cylinder {k} gets no air: connect '{pipe}' to the plenum or to an air inlet"),
                    ValveKind::Exhaust => tf!("the exhaust of cylinder {k} has no way out: connect '{pipe}' to the collector or to an outlet"),
                }));
            }
        }
        Ok(())
    }

    /// Neighbours of every pipe and volume (volumes numbered after the pipes). `all`: including what joins
    /// elements without the engine's gas flowing that way (wastegate, blow-off valve, perforated wall).
    fn adjacency(&self, all: bool) -> Vec<Vec<usize>> {
        let np = self.pipes.len();
        let mut adj = vec![Vec::new(); np + self.volumes.len()];
        let mut join = |a: usize, b: usize| {
            if a != b {
                adj[a].push(b);
                adj[b].push(a);
            }
        };
        for l in &self.links {
            match l {
                DuctLink::Volume { volume, port, .. } => join(port.pipe, np + volume),
                DuctLink::Valve { .. } if !all => {}
                _ => {
                    let p = Self::link_ports(l);
                    for (k, a) in p.iter().enumerate() {
                        p[k + 1..].iter().for_each(|b| join(a.pipe, b.pipe));
                    }
                }
            }
        }
        if all {
            for f in &self.perforates {
                join(f.pipe, match f.target { PerforateTarget::Volume(v) => np + v, PerforateTarget::Pipe(q) => q });
            }
        }
        adj
    }

    /// Exhaust pipes that can carry a silencer, in flow order from the valves, with their downstream
    /// end: every exhaust pipe outside the cylinder head that is not already perforated.
    pub fn silencer_sites(&self) -> Vec<(usize, End)> {
        let mut seen = vec![false; self.pipes.len()];
        let mut out = Vec::new();
        // (pipe, end the gas enters by)
        let mut q: std::collections::VecDeque<PortRef> =
            self.links.iter().filter_map(|l| if let DuctLink::Valves { kind: ValveKind::Exhaust, port, .. } = l { Some(*port) } else { None }).collect();
        while let Some(at) = q.pop_front() {
            if std::mem::replace(&mut seen[at.pipe], true) {
                continue;
            }
            let end = if at.end == End::Left { End::Right } else { End::Left };
            let used = self.perforates.iter().any(|f| f.pipe == at.pipe || f.target == PerforateTarget::Pipe(at.pipe));
            if self.pipes[at.pipe].head_port.is_none() && !used {
                out.push((at.pipe, end));
            }
            let far = PortRef { pipe: at.pipe, end };
            for l in self.links.iter().filter(|l| Self::link_ports(l).contains(&far)) {
                match l {
                    DuctLink::Volume { volume, .. } => {
                        q.extend(self.links.iter().filter_map(|m| match m {
                            DuctLink::Volume { volume: v, port, .. } if v == volume && *port != far => Some(*port),
                            _ => None,
                        }));
                    }
                    _ => q.extend(Self::link_ports(l).into_iter().filter(|p| *p != far)),
                }
            }
        }
        out
    }

    /// First free name `base`, `base2`, `base3`… among pipes and volumes.
    fn free_name(&self, base: &str) -> String {
        let taken = |n: &str| self.pipes.iter().any(|p| p.name == n) || self.volumes.iter().any(|v| v.name == n);
        (1..).map(|k| if k == 1 { base.to_string() } else { format!("{base}{k}") }).find(|n| !taken(n) && !taken(&format!("{n}_enveloppe"))).unwrap_or_default()
    }

    /// Makes pipe `pipe` the perforated core of an absorptive silencer: a new shell volume around it,
    /// packed with fibre. Starting values: the silencer of the inline-4 preset (perforate and fibre
    /// ranges of Munjal 2014 and Delany & Bazley 1970; typical, to verify).
    pub fn silence_pipe(&mut self, pipe: usize, cylinders: usize) -> Result<(), PresetError> {
        if !self.silencer_sites().iter().any(|s| s.0 == pipe) {
            return Err(invalid("perforate", t!("this pipe cannot carry a silencer")));
        }
        self.wrap_pipe(pipe);
        self.validate(cylinders)
    }

    /// Puts a packed shell around a pipe.
    fn wrap_pipe(&mut self, pipe: usize) {
        let p = &self.pipes[pipe];
        let (length, temperature) = (p.length, p.initial_temperature);
        let name = self.free_name(&format!("{}_enveloppe", p.name));
        self.volumes.push(DuctVolume { name, volume: SILENCER_SHELL, initial_temperature: temperature, heat_conductance: 0.0 });
        // Plain ends of 30 mm, as in the preset, at most a tenth of a short pipe.
        let end = SILENCER_END.min(0.1 * length);
        self.perforates.push(DuctPerforate {
            pipe,
            range: (end, length - end),
            target: PerforateTarget::Volume(self.volumes.len() - 1),
            perforate: Perforate { porosity: 0.10, hole_diameter: 3.5e-3, cd: 0.7, absorbent: Some(SILENCER_FIBRE) },
        });
    }

    /// Inserts a silencer after the downstream end of exhaust pipe `after`: a 420 mm core of the same
    /// diameter and its shell. Returns the index of the core pipe.
    pub fn insert_silencer(&mut self, after: usize, cylinders: usize) -> Result<usize, PresetError> {
        let (_, end) = *self.silencer_sites().iter().find(|s| s.0 == after).ok_or_else(|| invalid("perforate", t!("no silencer can follow this pipe")))?;
        let old = PortRef { pipe: after, end };
        let src = &self.pipes[after];
        let d = if end == End::Right { src.d_right } else { src.d_left };
        let core = DuctPipe {
            name: self.free_name("silencieux"),
            length: SILENCER_CORE,
            d_left: d,
            d_right: d,
            wall: Material::StainlessSteel,
            wall_thickness: 1.0e-3,
            emissivity: Material::StainlessSteel.emissivity(),
            insulation: None,
            head_port: None,
            ..src.clone()
        };
        let new = self.pipes.len();
        self.pipes.push(core);
        // Whatever followed the pipe now follows the core.
        for l in &mut self.links {
            for p in Self::link_ports_mut(l) {
                if *p == old {
                    *p = PortRef { pipe: new, end: End::Right };
                }
            }
        }
        self.links.push(DuctLink::Junction { ports: vec![old, PortRef { pipe: new, end: End::Left }] });
        self.silence_pipe(new, cylinders)?;
        Ok(new)
    }

    /// Removes silencer `k` (index in [`DuctSystem::perforates`]). Its core stays as a plain tube of
    /// the same length, or goes away with `delete_core`, its neighbours being joined.
    pub fn remove_silencer(&mut self, k: usize, delete_core: bool, cylinders: usize) -> Result<(), PresetError> {
        if k >= self.perforates.len() {
            return Err(invalid("perforate", t!("no such silencer")));
        }
        let mut s = self.clone();
        let f = s.perforates.remove(k);
        if let PerforateTarget::Volume(v) = f.target {
            let used = s.perforates.iter().any(|g| g.target == PerforateTarget::Volume(v))
                || s.links.iter().any(|l| match l {
                    DuctLink::Volume { volume, .. } => *volume == v,
                    DuctLink::Valve { sense, reference, .. } => *sense == Sense::Volume(v) || *reference == Some(Sense::Volume(v)),
                    _ => false,
                });
            if !used {
                s.remove_volume(v);
            }
        }
        if delete_core {
            s.remove_pipe(f.pipe)?;
        }
        s.validate(cylinders)?;
        *self = s;
        Ok(())
    }

    /// Removes a volume that nothing refers to and renumbers the others.
    fn remove_volume(&mut self, v: usize) {
        self.volumes.remove(v);
        let fix = |i: &mut usize| *i -= (*i > v) as usize;
        for l in &mut self.links {
            match l {
                DuctLink::Volume { volume, .. } => fix(volume),
                DuctLink::Valve { sense, reference, .. } => {
                    for x in std::iter::once(sense).chain(reference.as_mut()) {
                        if let Sense::Volume(i) = x {
                            fix(i);
                        }
                    }
                }
                _ => {}
            }
        }
        for f in &mut self.perforates {
            if let PerforateTarget::Volume(i) = &mut f.target {
                fix(i);
            }
        }
    }

    /// Removes a pipe held by a plain two-pipe junction on one side at least: the other pipe of the
    /// junction takes its place in the link of the opposite end.
    fn remove_pipe(&mut self, pipe: usize) -> Result<(), PresetError> {
        let mine = |p: &PortRef| p.pipe == pipe;
        let joint = self.links.iter().position(|l| matches!(l, DuctLink::Junction { ports } if ports.len() == 2 && ports.iter().filter(|p| mine(p)).count() == 1));
        let j = joint.ok_or_else(|| invalid("pipe", tf!("'{}' is not between two pipes: it cannot be removed, only replaced by a plain tube", self.pipes[pipe].name)))?;
        let senses = |x: &Sense| matches!(x, Sense::Port(p) if mine(p));
        if self.links.iter().any(|l| matches!(l, DuctLink::Valve { sense, reference, .. } if senses(sense) || reference.as_ref().is_some_and(senses))) {
            return Err(invalid("pipe", tf!("a valve reads the pressure of '{}'", self.pipes[pipe].name)));
        }
        let DuctLink::Junction { ports } = self.links.remove(j) else { unreachable!("checked above") };
        let (gone, stays) = if mine(&ports[0]) { (ports[0], ports[1]) } else { (ports[1], ports[0]) };
        for l in &mut self.links {
            for p in Self::link_ports_mut(l) {
                if p.pipe == pipe && p.end != gone.end {
                    *p = stays;
                }
            }
        }
        self.pipes.remove(pipe);
        let fix = |i: &mut usize| *i -= (*i > pipe) as usize;
        for l in &mut self.links {
            for p in Self::link_ports_mut(l) {
                fix(&mut p.pipe);
            }
            if let DuctLink::Valve { sense, reference, .. } = l {
                for x in std::iter::once(sense).chain(reference.as_mut()) {
                    if let Sense::Port(p) = x {
                        fix(&mut p.pipe);
                    }
                }
            }
        }
        for f in &mut self.perforates {
            fix(&mut f.pipe);
            if let PerforateTarget::Pipe(i) = &mut f.target {
                fix(i);
            }
        }
        Ok(())
    }

    fn link_ports_mut(link: &mut DuctLink) -> Vec<&mut PortRef> {
        match link {
            DuctLink::Valves { port, .. } | DuctLink::Open { port, .. } | DuctLink::Closed { port } | DuctLink::Volume { port, .. } => vec![port],
            DuctLink::Junction { ports } => ports.iter_mut().collect(),
            DuctLink::Throttle { a, b, .. }
            | DuctLink::Orifice { a, b, .. }
            | DuctLink::Filter { a, b, .. }
            | DuctLink::Compressor { a, b, .. }
            | DuctLink::Turbine { a, b, .. }
            | DuctLink::Valve { a, b, .. } => vec![a, b],
        }
    }

    /// Which cylinder each pipe and volume serves (settings per cylinder in the UI).
    ///
    /// Breadth-first from the valve links of every cylinder at once: an element first reached from
    /// one cylinder only belongs to it, with a role (intake or exhaust side, distance from the valves,
    /// slot among the elements of that distance); an element first reached from several cylinders at
    /// the same distance is shared, and so is everything beyond it. Cylinders built from the same
    /// template give equal roles to their matching elements.
    pub fn ownership(&self, cylinders: usize) -> DuctOwnership {
        #[derive(Clone, Copy, PartialEq, Eq)]
        enum Node {
            Pipe(usize),
            Vol(usize),
        }
        let np = self.pipes.len();
        let idx = |n: Node| match n {
            Node::Pipe(i) => i,
            Node::Vol(j) => np + j,
        };
        let total = np + self.volumes.len();
        // Neighbours of every node, in link order (deterministic traversal).
        let mut adj: Vec<Vec<Node>> = vec![Vec::new(); total];
        let join = |a: Node, b: Node, adj: &mut Vec<Vec<Node>>| {
            if a != b {
                if !adj[idx(a)].contains(&b) {
                    adj[idx(a)].push(b);
                }
                if !adj[idx(b)].contains(&a) {
                    adj[idx(b)].push(a);
                }
            }
        };
        for l in &self.links {
            match l {
                DuctLink::Junction { ports } => {
                    for (k, a) in ports.iter().enumerate() {
                        for b in &ports[k + 1..] {
                            join(Node::Pipe(a.pipe), Node::Pipe(b.pipe), &mut adj);
                        }
                    }
                }
                DuctLink::Volume { volume, port, .. } => join(Node::Pipe(port.pipe), Node::Vol(*volume), &mut adj),
                DuctLink::Throttle { a, b, .. }
                | DuctLink::Orifice { a, b, .. }
                | DuctLink::Filter { a, b, .. }
                | DuctLink::Compressor { a, b, .. }
                | DuctLink::Turbine { a, b, .. }
                | DuctLink::Valve { a, b, .. } => join(Node::Pipe(a.pipe), Node::Pipe(b.pipe), &mut adj),
                DuctLink::Valves { .. } | DuctLink::Open { .. } | DuctLink::Closed { .. } => {}
            }
        }
        for pf in &self.perforates {
            let t = match pf.target {
                PerforateTarget::Volume(v) => Node::Vol(v),
                PerforateTarget::Pipe(q) => Node::Pipe(q),
            };
            join(Node::Pipe(pf.pipe), t, &mut adj);
        }
        // Owner, side and depth of the visited nodes; frontier of (node, cylinder, exhaust).
        let mut owner: Vec<Option<DuctOwner>> = vec![None; total];
        let mut frontier: Vec<(Node, usize, bool)> = Vec::new();
        for c in 0..cylinders {
            for kind in [ValveKind::Intake, ValveKind::Exhaust] {
                for l in &self.links {
                    if let DuctLink::Valves { cylinder, kind: k, port } = l {
                        if *cylinder == c && *k == kind {
                            frontier.push((Node::Pipe(port.pipe), c, kind == ValveKind::Exhaust));
                        }
                    }
                }
            }
        }
        let mut depth = 0;
        let mut slots: std::collections::HashMap<(usize, bool, usize, bool), usize> = std::collections::HashMap::new();
        while !frontier.is_empty() {
            // Cylinders reaching each new node at this depth, in frontier order.
            let mut reached: Vec<(Node, Vec<usize>, bool)> = Vec::new();
            for &(n, c, ex) in &frontier {
                if owner[idx(n)].is_some() {
                    continue;
                }
                match reached.iter_mut().find(|r| r.0 == n) {
                    Some(r) => {
                        if !r.1.contains(&c) {
                            r.1.push(c);
                        }
                    }
                    None => reached.push((n, vec![c], ex)),
                }
            }
            let mut next = Vec::new();
            for (n, cyls, ex) in reached {
                if cyls.len() > 1 {
                    owner[idx(n)] = Some(DuctOwner::Shared);
                    continue;
                }
                let c = cyls[0];
                let volume = matches!(n, Node::Vol(_));
                let slot = slots.entry((c, ex, depth, volume)).or_insert(0);
                owner[idx(n)] = Some(DuctOwner::Cylinder { cylinder: c, role: DuctRole { exhaust: ex, depth, slot: *slot, volume } });
                *slot += 1;
                for &m in &adj[idx(n)] {
                    if owner[idx(m)].is_none() {
                        next.push((m, c, ex));
                    }
                }
            }
            frontier = next;
            depth += 1;
        }
        let owner: Vec<DuctOwner> = owner.into_iter().map(|o| o.unwrap_or(DuctOwner::Shared)).collect();
        DuctOwnership { pipes: owner[..np].to_vec(), volumes: owner[np..].to_vec() }
    }
}

/// Position of a duct element in the network of its cylinder: equal roles on two cylinders mean
/// "the same element" of each.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct DuctRole {
    /// Exhaust side (false: intake).
    pub exhaust: bool,
    /// Distance from the valves in elements (0: the port itself).
    pub depth: usize,
    /// Order among the elements of the same cylinder, side, depth and kind.
    pub slot: usize,
    /// A 0D volume (false: a pipe).
    pub volume: bool,
}

/// Cylinder served by a duct element.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DuctOwner {
    /// Serves this cylinder only.
    Cylinder {
        /// Cylinder, 0-based.
        cylinder: usize,
        /// Role in that cylinder's network.
        role: DuctRole,
    },
    /// Shared by several cylinders (plenum, collector, silencer…).
    Shared,
}

/// Owner of every pipe and volume, in [`DuctSystem`] order.
#[derive(Debug, Clone, PartialEq)]
pub struct DuctOwnership {
    /// Owner of each pipe.
    pub pipes: Vec<DuctOwner>,
    /// Owner of each volume.
    pub volumes: Vec<DuctOwner>,
}

#[cfg(test)]
mod tests {
    use super::*;

    const DOC: &str = r#"
[[pipe]]
name = "a"
length = "300 mm"
diameter = "36 mm"
[[pipe]]
name = "b"
length = "500 mm"
diameter_left = "30 mm"
diameter_right = "40 mm"
heat = "50 W/m2K"
[[pipe]]
name = "s"
length = "100 mm"
diameter = "50 mm"
[[volume]]
name = "box"
volume = "5 L"
[[link]]
type = "open"
port = "s:left"
[[link]]
type = "volume"
volume = "box"
port = "s:right"
[[link]]
type = "valves"
kind = "intake"
port = "a:right"
[[link]]
type = "volume"
volume = "box"
port = "a:left"
[[link]]
type = "valves"
kind = "exhaust"
port = "b:left"
[[link]]
type = "open"
port = "b:right"
"#;

    #[test]
    fn parses_and_validates_a_graph() {
        let t = Table::parse(DOC).unwrap();
        let s = DuctSystem::from_table(&t, 298.0, 1).unwrap().unwrap();
        assert_eq!(s.pipes.len(), 3);
        assert_eq!(s.pipes[1].heat, DuctHeat::Constant(50.0));
        assert!((s.volumes[0].volume - 5e-3).abs() < 1e-12);
        assert_eq!(s.links.len(), 6);
    }

    #[test]
    fn dangling_end_is_refused() {
        let doc = DOC.replace("[[link]]\ntype = \"open\"\nport = \"b:right\"\n", "");
        let t = Table::parse(&doc).unwrap();
        assert!(DuctSystem::from_table(&t, 298.0, 1).is_err());
    }

    /// A network that cannot make an engine is refused, naming what to correct.
    #[test]
    fn invalid_circuits_are_refused_with_what_to_correct() {
        let good = DuctSystem::from_table(&Table::parse(DOC).unwrap(), 298.0, 1).unwrap().unwrap();
        let check = |edit: &dyn Fn(&mut DuctSystem), words: &[&str]| {
            let mut d = good.clone();
            edit(&mut d);
            let e = d.validate(1).expect_err("refused").to_string();
            assert!(words.iter().all(|w| e.contains(w)), "{e}");
        };
        let plug = |d: &mut DuctSystem, pipe: &str| {
            let k = d.pipes.iter().position(|p| p.name == pipe).unwrap();
            let l = d.links.iter().position(|l| matches!(l, DuctLink::Open { port, .. } if port.pipe == k)).unwrap();
            d.links[l] = DuctLink::Closed { port: DuctSystem::link_ports(&d.links[l])[0] };
        };
        // A mouth replaced by a plug: no air in, no way out.
        check(&|d| plug(d, "s"), &["cylinder 1", "air", "'s'"]);
        check(&|d| plug(d, "b"), &["cylinder 1", "'b'"]);
        check(&|d| {
            let mut p = d.pipes[0].clone();
            p.name = "lost".into();
            d.pipes.push(p);
            d.links.push(DuctLink::Closed { port: PortRef { pipe: 3, end: End::Left } });
            d.links.push(DuctLink::Closed { port: PortRef { pipe: 3, end: End::Right } });
        }, &["'lost'"]);
        check(&|d| d.volumes.push(DuctVolume { name: "empty".into(), ..d.volumes[0].clone() }), &["'empty'"]);
        check(&|d| d.pipes[1].length = 0.0, &["'b'"]);
    }

    #[test]
    fn reference_preset_ducts_are_valid() {
        let text = include_str!("../../../../presets/single_cylinder_4t_si_ducts.toml");
        let cfg = crate::engine::EngineConfig::from_toml(text).unwrap();
        let d = cfg.ducts.expect("ducted preset");
        assert_eq!(d.pipes.len(), 7);
        assert_eq!(d.volumes.len(), 1);
        assert!(d.links.iter().any(|l| matches!(l, DuctLink::Throttle { .. })));
    }

    #[test]
    fn ownership_splits_runners_from_shared_parts() {
        let cfg = crate::engine::EngineConfig::from_toml(include_str!("../../../../presets/inline4_4t_si.toml")).unwrap();
        let d = cfg.ducts.as_ref().unwrap();
        let own = d.ownership(4);
        let of = |name: &str| own.pipes[d.pipes.iter().position(|p| p.name == name).unwrap()];
        let role = |name: &str, c: usize| match of(name) {
            DuctOwner::Cylinder { cylinder, role } => {
                assert_eq!(cylinder, c, "{name}");
                role
            }
            DuctOwner::Shared => panic!("{name} should belong to cylinder {}", c + 1),
        };
        for c in 0..4 {
            let k = c + 1;
            assert_eq!(role(&format!("intake_port{k}"), c), role("intake_port1", 0));
            assert_eq!(role(&format!("runner{k}"), c), role("runner1", 0));
            assert_eq!(role(&format!("primary{k}"), c), role("primary1", 0));
            assert!(!role(&format!("intake_port{k}"), c).exhaust && role(&format!("primary{k}"), c).exhaust);
        }
        assert_eq!(role("runner1", 0).depth, 1);
        for vol in ["plenum", "merge14", "collector"] {
            let j = d.volumes.iter().position(|v| v.name == vol).unwrap();
            assert_eq!(own.volumes[j], DuctOwner::Shared, "{vol}");
        }
        for name in ["secondary14", "front_pipe", "tailpipe", "snorkel"] {
            assert_eq!(of(name), DuctOwner::Shared, "{name}");
        }
    }

    #[test]
    fn no_pipes_means_reservoirs() {
        let t = Table::parse("name = \"x\"\n").unwrap();
        assert!(DuctSystem::from_table(&t, 298.0, 1).unwrap().is_none());
    }

    /// Runs a silent, spinning engine for some steps and checks that every pressure stays physical.
    fn runs(cfg: &crate::engine::EngineConfig) {
        let mut e = crate::engine::Engine::new(cfg.clone(), 300.0).unwrap();
        for _ in 0..4000 {
            e.step().unwrap();
        }
        let s = e.snapshot();
        assert!(s.pipes.iter().flatten().all(|c| c.p.is_finite() && c.p > 1e4 && c.p < 1e7));
    }

    #[test]
    fn silencers_can_be_added_replaced_and_deleted() {
        for preset in [include_str!("../../../../presets/inline4_4t_si.toml"), include_str!("../../../../presets/single_cylinder_4t_si_ducts.toml"), include_str!("../../../../presets/v8_4t_si.toml"), include_str!("../../../../presets/inline4_4t_si_turbo.toml")] {
            let cfg = crate::engine::EngineConfig::from_toml(preset).unwrap();
            let n = cfg.cylinders.len();
            let d0 = cfg.ducts.clone().unwrap();
            // Added after every possible pipe, then deleted: the network comes back.
            let sites = d0.silencer_sites();
            assert!(!sites.is_empty());
            for &(pipe, _) in &sites {
                let mut d = d0.clone();
                let core = d.insert_silencer(pipe, n).unwrap();
                assert_eq!((d.pipes.len(), d.volumes.len(), d.perforates.len()), (d0.pipes.len() + 1, d0.volumes.len() + 1, d0.perforates.len() + 1));
                assert_eq!(d.pipes[core].d_left, if sites.iter().find(|s| s.0 == pipe).unwrap().1 == End::Right { d0.pipes[pipe].d_right } else { d0.pipes[pipe].d_left });
                d.remove_silencer(d.perforates.len() - 1, true, n).unwrap();
                assert_eq!((&d.pipes, &d.volumes, &d.perforates), (&d0.pipes, &d0.volumes, &d0.perforates));
                let sorted = |d: &DuctSystem| {
                    let mut v: Vec<String> = d.links.iter().map(|l| if let DuctLink::Junction { ports } = l { let mut p: Vec<String> = ports.iter().map(|p| format!("{p:?}")).collect(); p.sort(); p.join("+") } else { format!("{l:?}") }).collect();
                    v.sort();
                    v
                };
                assert_eq!(sorted(&d), sorted(&d0));
            }
            // The last pipe gets one and the engine runs.
            let mut c = cfg.clone();
            c.ducts.as_mut().unwrap().insert_silencer(sites[sites.len() - 1].0, n).unwrap();
            runs(&c);
            // A pipe turned into a silencer, then back to a plain tube.
            let mut d = d0.clone();
            d.silence_pipe(sites[0].0, n).unwrap();
            assert!(d.silence_pipe(sites[0].0, n).is_err(), "already a silencer");
            d.remove_silencer(d.perforates.len() - 1, false, n).unwrap();
            assert_eq!(d, d0);
            // The preset's own silencer goes away.
            if !d0.perforates.is_empty() {
                let mut c = cfg.clone();
                let d = c.ducts.as_mut().unwrap();
                d.remove_silencer(0, true, n).unwrap();
                assert_eq!((d.pipes.len(), d.volumes.len()), (d0.pipes.len() - 1, d0.volumes.len() - 1));
                runs(&c);
            }
        }
    }
}
