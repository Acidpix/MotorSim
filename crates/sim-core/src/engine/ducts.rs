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
//! heat = "colburn"          # colburn | caton_heywood | adiabatic | "<h> W/m2K"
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

use crate::flow::face::End;
use crate::flow::valve::ValveKind;
use crate::network::{Absorbent, AirFilter, Perforate};
use crate::preset::{PresetError, Table};
use crate::thermal::materials::Material;
use crate::units::Dim;

/// Friction model of a pipe.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum DuctFriction {
    /// No wall friction.
    Inviscid,
    /// Blasius smooth-pipe law.
    Blasius,
    /// Haaland 1983 with a wall roughness, m.
    Haaland(f64),
}

/// Gas-side wall heat transfer model of a pipe.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum DuctHeat {
    /// No heat transfer.
    Adiabatic,
    /// Constant coefficient, W/(m²·K).
    Constant(f64),
    /// Colburn analogy.
    Colburn,
    /// Caton & Heywood 1981 port correlation.
    CatonHeywood,
}

/// One pipe of the duct system.
#[derive(Debug, Clone, PartialEq)]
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
#[derive(Debug, Clone, PartialEq)]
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
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PortRef {
    /// Pipe index.
    pub pipe: usize,
    /// End of the pipe.
    pub end: End,
}

/// A link of the duct graph.
#[derive(Debug, Clone, PartialEq)]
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
    },
}

/// Where a valve actuator reads a pressure.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Sense {
    /// A pipe end (its frozen end pressure).
    Port(PortRef),
    /// A 0D volume.
    Volume(usize),
}

/// What the outside of a perforated section opens onto.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum PerforateTarget {
    /// A 0D volume (expansion chamber, resonator cavity).
    Volume(usize),
    /// The cells of another pipe (concentric annulus), aligned from its left end.
    Pipe(usize),
}

/// A perforated pipe section (silencer element, architecture §10, §23.2).
#[derive(Debug, Clone, PartialEq)]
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
#[derive(Debug, Clone, PartialEq, Default)]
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

fn invalid(key: &str, msg: impl Into<String>) -> PresetError {
    PresetError::Invalid { key: key.into(), msg: msg.into() }
}

/// 1-based `cylinder` key (default 1) converted to a 0-based index.
fn cylinder_index(t: &Table, key: &str, cylinders: usize) -> Result<usize, PresetError> {
    let c = t.number_or("cylinder", 1.0)?;
    if c < 1.0 || c > cylinders as f64 || c.fract() != 0.0 {
        return Err(invalid(key, format!("cylinder {c} out of 1..{cylinders}")));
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
                return Err(invalid(&key("length"), "length and diameters must be positive"));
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
                "caton_heywood" => DuctHeat::CatonHeywood,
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
                sys.turbos.iter().position(|t| t.name == name).ok_or_else(|| invalid(&key(k), format!("unknown turbo '{name}'")))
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
                        return Err(invalid(&key("ports"), "a junction needs at least two pipe ends"));
                    }
                    DuctLink::Junction { ports: names.iter().map(|n| sys.port(n, &key("ports"))).collect::<Result<_, _>>()? }
                }
                "volume" => {
                    let name = l.string("volume").map_err(|_| PresetError::Missing(key("volume")))?;
                    let volume = sys
                        .volumes
                        .iter()
                        .position(|v| v.name == name)
                        .ok_or_else(|| invalid(&key("volume"), format!("unknown volume '{name}'")))?;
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
            let pipe = sys.pipes.iter().position(|p| p.name == name).ok_or_else(|| invalid(&key("pipe"), format!("unknown pipe '{name}'")))?;
            let length = sys.pipes[pipe].length;
            let range = (f.quantity_or("from", Dim::Length, 0.0)?, f.quantity_or("to", Dim::Length, length)?.min(length));
            if !(range.0 >= 0.0 && range.1 > range.0) {
                return Err(invalid(&key("from"), "empty perforated section"));
            }
            let target = if f.has("volume") {
                let v = f.string("volume")?;
                PerforateTarget::Volume(sys.volumes.iter().position(|x| x.name == v).ok_or_else(|| invalid(&key("volume"), format!("unknown volume '{v}'")))?)
            } else {
                let o = f.string("outer").map_err(|_| PresetError::Missing(key("volume")))?;
                PerforateTarget::Pipe(sys.pipes.iter().position(|x| x.name == o).ok_or_else(|| invalid(&key("outer"), format!("unknown pipe '{o}'")))?)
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
        let (name, end) = s.rsplit_once(':').ok_or_else(|| invalid(key, format!("'{s}': expected '<pipe>:left' or '<pipe>:right'")))?;
        let end = match end {
            "left" => End::Left,
            "right" => End::Right,
            _ => return Err(invalid(key, format!("'{s}': end must be 'left' or 'right'"))),
        };
        let pipe = self.pipes.iter().position(|p| p.name == name).ok_or_else(|| invalid(key, format!("unknown pipe '{name}'")))?;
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

    /// Checks that every pipe end is used exactly once, that each valve kind of each cylinder has
    /// exactly one port and that pipe names are unique.
    pub fn validate(&self, cylinders: usize) -> Result<(), PresetError> {
        for (i, p) in self.pipes.iter().enumerate() {
            if self.pipes[..i].iter().any(|q| q.name == p.name) {
                return Err(invalid("pipe", format!("duplicate pipe name '{}'", p.name)));
            }
        }
        let mut used = vec![[0usize; 2]; self.pipes.len()];
        for l in &self.links {
            for p in Self::link_ports(l) {
                used[p.pipe][(p.end == End::Right) as usize] += 1;
            }
        }
        for (i, u) in used.iter().enumerate() {
            for (e, n) in u.iter().enumerate() {
                if *n != 1 {
                    let end = if e == 0 { "left" } else { "right" };
                    return Err(invalid("link", format!("pipe end '{}:{end}' is used by {n} links (exactly one required)", self.pipes[i].name)));
                }
            }
        }
        for c in 0..cylinders {
            for kind in [ValveKind::Intake, ValveKind::Exhaust] {
                let n = self
                    .links
                    .iter()
                    .filter(|l| matches!(l, DuctLink::Valves { kind: k, cylinder, .. } if *k == kind && *cylinder == c))
                    .count();
                if n != 1 {
                    return Err(invalid("link", format!("{kind:?} valves of cylinder {} must open onto exactly one pipe end (found {n})", c + 1)));
                }
            }
        }
        Ok(())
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
[[volume]]
name = "box"
volume = "5 L"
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
        assert_eq!(s.pipes.len(), 2);
        assert_eq!(s.pipes[1].heat, DuctHeat::Constant(50.0));
        assert!((s.volumes[0].volume - 5e-3).abs() < 1e-12);
        assert_eq!(s.links.len(), 4);
    }

    #[test]
    fn dangling_end_is_refused() {
        let doc = DOC.replace("[[link]]\ntype = \"open\"\nport = \"b:right\"\n", "");
        let t = Table::parse(&doc).unwrap();
        assert!(DuctSystem::from_table(&t, 298.0, 1).is_err());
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
}
