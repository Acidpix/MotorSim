//! Engine state for display (architecture §2, "indépendance 2D"): `sim-core` exposes numbers and an
//! abstract geometry; all drawing happens in the application.

use super::ducts::{DuctHeat, DuctLink};
use super::sim::{CycleResult, Engine, SPARKS, SPRAYS, Spark, SprayPulse};
use crate::cylinder::ZoneMode;
use crate::flow::face::End;
use crate::flow::valve::{LiftLaw, ValveKind};
use crate::fuel::FuelSystemKind;
use crate::head::chamber::RoofShape;
use crate::head::chamber::PentProfile;
use crate::thermal::engine_walls::Cooling;
use crate::thermal::materials::Material;

/// Roof shape of the combustion chamber.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub enum RoofGeom {
    /// Flat head.
    #[default]
    Flat,
    /// Pent roof; angles of the intake and exhaust valves to the cylinder axis, rad (inclination of
    /// their faces to the deck plane).
    PentRoof(f64, f64),
    /// Hemispherical head (cap of radius B/2).
    Hemispherical,
}

impl RoofGeom {
    /// Cross-section of the pent roof over a bore of radius `radius` (`None` for another head). Angles
    /// that cannot be drawn are replaced.
    pub fn pent(self, radius: f64) -> Option<PentProfile> {
        let sane = |a: f64| if a.is_finite() { a.clamp(1e-3, 1.2) } else { 0.3 };
        match self {
            RoofGeom::PentRoof(i, e) => Some(PentProfile::new(radius, sane(i), sane(e))),
            _ => None,
        }
    }
}

/// One valve in the head plane.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ValveGeom {
    /// Exhaust valve (false: intake).
    pub exhaust: bool,
    /// Centre in the head plane, m (origin on the bore axis; +x towards the exhaust side).
    pub x: f64,
    /// Centre in the head plane, m.
    pub y: f64,
    /// Head diameter, m.
    pub head_diameter: f64,
    /// Stem diameter, m.
    pub stem_diameter: f64,
}

/// One pipe of the duct system.
#[derive(Debug, Clone, PartialEq)]
pub struct PipeGeom {
    /// Name from the preset.
    pub name: String,
    /// Exhaust side (false: intake side).
    pub exhaust: bool,
    /// Length, m.
    pub length: f64,
    /// Diameter at the left end, m.
    pub d_left: f64,
    /// Diameter at the right end, m.
    pub d_right: f64,
    /// Number of cells.
    pub n_cells: usize,
    /// Outer wall emissivity (the value used for the radiative loss of the wall nodes).
    pub emissivity: f64,
    /// Port cast in the cylinder head (its wall belongs to the head).
    pub head_port: bool,
    /// Wall thickness, m (0 for a head port).
    pub wall_thickness: f64,
    /// Wall material.
    pub wall: Material,
    /// No wall heat transfer: a plastic or rubber duct in practice.
    pub adiabatic: bool,
}

impl Default for PipeGeom {
    fn default() -> Self {
        PipeGeom {
            name: String::new(),
            exhaust: false,
            length: 0.0,
            d_left: 0.0,
            d_right: 0.0,
            n_cells: 0,
            emissivity: 0.0,
            head_port: false,
            wall_thickness: 0.0015,
            wall: Material::CarbonSteel,
            adiabatic: false,
        }
    }
}

/// Wheels of a turbocharger, for drawing.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TurboGeom {
    /// Compressor wheel tip (exducer) diameter, m.
    pub compressor_tip: f64,
    /// Compressor inducer diameter, m.
    pub compressor_inducer: f64,
    /// Compressor blades at the exit, main and splitter.
    pub compressor_blades: f64,
    /// Exit blade angle from radial, rad.
    pub backsweep: f64,
    /// Compressor blade height at the exit, m.
    pub exit_width: f64,
    /// Turbine wheel tip diameter, m.
    pub turbine_tip: f64,
}

/// A connection of the duct graph, for drawing.
#[derive(Debug, Clone, PartialEq)]
pub enum LinkGeom {
    /// Valves of a side of one cylinder open onto `(pipe, right_end)`.
    Valves {
        /// Cylinder, 0-based.
        cylinder: usize,
        /// Exhaust valves (false: intake).
        exhaust: bool,
        /// Pipe index and whether it is the right end.
        port: (usize, bool),
    },
    /// Open end (sound source).
    Open {
        /// Pipe end.
        port: (usize, bool),
    },
    /// Closed end.
    Closed {
        /// Pipe end.
        port: (usize, bool),
    },
    /// Junction of several pipe ends.
    Junction {
        /// Pipe ends.
        ports: Vec<(usize, bool)>,
    },
    /// Pipe end opening into a 0D volume.
    Volume {
        /// Volume index.
        volume: usize,
        /// Pipe end.
        port: (usize, bool),
    },
    /// Throttle between two pipe ends.
    Throttle {
        /// Upstream end.
        a: (usize, bool),
        /// Downstream end.
        b: (usize, bool),
    },
    /// Air filter element between two pipe ends.
    Filter {
        /// Dirty side.
        a: (usize, bool),
        /// Clean side.
        b: (usize, bool),
    },
    /// Fixed orifice between two pipe ends (also pressure-actuated valves).
    Orifice {
        /// Upstream end.
        a: (usize, bool),
        /// Downstream end.
        b: (usize, bool),
    },
    /// Compressor or turbine of a turbocharger between two pipe ends.
    Turbo {
        /// Turbocharger index (order of [`EngineSnapshot::turbos`]).
        turbo: usize,
        /// Turbine (false: compressor).
        turbine: bool,
        /// Inlet end.
        a: (usize, bool),
        /// Outlet end.
        b: (usize, bool),
    },
}

/// Static geometry (constant until the engine is rebuilt).
#[derive(Debug, Clone, PartialEq, Default)]
pub struct EngineGeometry {
    /// How the cams drive the valves.
    pub valve_drive: crate::engine::config::ValveDrive,
    /// What drives the camshafts.
    pub cam_drive: crate::engine::config::CamDrive,
    /// Bore, m.
    pub bore: f64,
    /// Stroke, m.
    pub stroke: f64,
    /// Connecting-rod length, m.
    pub rod_length: f64,
    /// Piston-pin offset, m.
    pub pin_offset: f64,
    /// Gap between piston crown and deck plane at TDC, m.
    pub deck_clearance: f64,
    /// Roof shape.
    pub roof: RoofGeom,
    /// Height of the piston dome top above the crown plane, m (0: flat crown or bowl). The dome
    /// surface is the roof surface lowered by `max roof height − dome_height` and clipped at the
    /// crown plane (`Chamber::dome_height`).
    pub dome_height: f64,
    /// Bowl in the piston crown: radius and depth, m.
    pub bowl: Option<(f64, f64)>,
    /// Injector of each cylinder.
    pub injector: Option<InjectorGeom>,
    /// Port injection: pipe of each cylinder's injector and distance from its end nearest the valves, m.
    pub injector_sites: Vec<(usize, f64)>,
    /// Carburettors.
    pub carburettors: Vec<CarburettorGeom>,
    /// Ports and crankcase of a two-stroke.
    pub two_stroke: Option<TwoStrokeGeom>,
    /// Reed valve block of each cylinder (two-strokes).
    pub reed: Option<ReedGeom>,
    /// Valves.
    pub valves: Vec<ValveGeom>,
    /// Spark plug positions in the head plane, m.
    pub plugs: Vec<[f64; 2]>,
    /// Pipes.
    pub pipes: Vec<PipeGeom>,
    /// Volumes: name and volume (m³).
    pub volumes: Vec<(String, f64)>,
    /// Duct graph connections.
    pub links: Vec<LinkGeom>,
    /// Volumes that cool their gas (intercoolers).
    pub coolers: Vec<usize>,
    /// Turbochargers, in the order of [`EngineSnapshot::turbos`].
    pub turbos: Vec<TurboGeom>,
    /// Lift laws of the intake and exhaust valves, m, sampled evenly over one cycle from the
    /// firing TDC (empty without valves).
    pub lift_curves: [Vec<f64>; 2],
    /// Compression ignition: burns as fuel jets instead of a spreading flame.
    pub diesel: bool,
    /// Air-cooled engine (finned barrels and heads).
    pub air_cooled: bool,
    /// Silencers: perforated sections of pipes.
    pub silencers: Vec<SilencerGeom>,
    /// Cylinders: firing angle (rad), bank, position along the crankshaft (m).
    pub cylinders: Vec<CylinderGeom>,
    /// Angle between the banks, rad (0 for an inline engine, π for a flat engine).
    pub bank_angle: f64,
    /// Cycle angle, rad (4π).
    pub cycle_angle: f64,
    /// Valve events in degrees relative to firing TDC: (intake opening, intake closing, exhaust
    /// opening, exhaust closing), as lift-off / seating angles.
    pub valve_events_deg: [f64; 4],
}

impl EngineGeometry {
    /// Pipe and distance from its end nearest the valves of the single injector that feeds all the cylinders, if so.
    pub fn single_point(&self) -> Option<(usize, f64)> {
        let first = *self.injector_sites.first()?;
        let n = self.cylinders.len();
        (n > 1 && self.injector_sites.len() == n && self.injector_sites.iter().all(|s| s.0 == first.0)).then_some(first)
    }
}

impl EngineGeometry {
    /// Takes the cam laws of the engine: its lift curves and valve events. The only part of the
    /// geometry that changes on a running engine, the cam settings being applied at once.
    pub fn set_cam_laws(&mut self, intake: &LiftLaw, exhaust: &LiftLaw) {
        let cycle = self.cycle_angle;
        self.lift_curves = if self.valves.is_empty() { Default::default() } else { [intake, exhaust].map(|law| (0..240).map(|i| law.lift(cycle * i as f64 / 240.0)).collect()) };
        let deg = |theta: f64| {
            let a = theta.rem_euclid(cycle);
            (if a > 0.5 * cycle { a - cycle } else { a }).to_degrees()
        };
        self.valve_events_deg = [intake.valve_opening(), intake.closing(), exhaust.valve_opening(), exhaust.closing()].map(|a| deg(a.si()));
    }

    /// Whether `other` is the same engine, its cam settings aside.
    pub fn same_but_cams(&self, other: &EngineGeometry) -> bool {
        let mut g = other.clone();
        g.lift_curves = self.lift_curves.clone();
        g.valve_events_deg = self.valve_events_deg;
        *self == g
    }
}

/// Place of an injector.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum InjectorPlace {
    /// In the combustion chamber, at this place of the head plane, m.
    Chamber([f64; 2]),
    /// In the intake port, at this distance from the valve end of its pipe, m.
    Port(f64),
}

/// Injector and the fuel it sprays.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct InjectorGeom {
    /// Place.
    pub place: InjectorPlace,
    /// Static mass flow (kg/s) at a pressure difference (Pa).
    pub flow: (f64, f64),
    /// Density of the liquid, kg/m³.
    pub rho_liquid: f64,
    /// Most fuel of one opening, kg: a stoichiometric cylinder of air at 1.2 kg/m³, or the full-load quantity.
    pub full_mass: f64,
}

/// What a two-stroke has instead of valves.
#[derive(Debug, Clone, PartialEq)]
pub struct TwoStrokeGeom {
    /// Groups of ports in the wall of each cylinder.
    pub ports: Vec<crate::twostroke::Port>,
    /// Volume of the crankcase of a cylinder at bottom dead centre, m³.
    pub crankcase: f64,
}

/// Reed valve block on a two-stroke crankcase inlet.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ReedGeom {
    /// Number of petals.
    pub petals: usize,
    /// Width of a petal, m.
    pub width: f64,
    /// Free length of a petal, m.
    pub length: f64,
}

/// Carburettor on the intake duct.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CarburettorGeom {
    /// Pipe before the throat of the venturi, and whether the throat is its right end.
    pub inlet: (usize, bool),
    /// Pipe after the throat, and whether the throat is its right end.
    pub outlet: (usize, bool),
    /// Diameter of the main jet, m.
    pub main_jet: f64,
    /// Fuel of a stoichiometric filling at 1.2 kg/m³ of the cylinders it feeds, kg.
    pub full_mass: f64,
    /// The cylinders it feeds, one bit each.
    pub cylinders: u64,
}

/// A perforated pipe section and what surrounds it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SilencerGeom {
    /// Perforated pipe.
    pub pipe: usize,
    /// Shell volume (`None`: the outside is another pipe).
    pub shell: Option<usize>,
    /// Start and end of the section, m from the left end.
    pub range: (f64, f64),
}

/// Place of one cylinder.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CylinderGeom {
    /// Firing angle after cylinder 1, rad.
    pub firing_angle: f64,
    /// Bank (0 left / only, 1 right).
    pub bank: usize,
    /// Position along the crankshaft, m.
    pub axial: f64,
}

/// Gas under the piston of a two-stroke.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct CrankcaseSample {
    /// Pressure, Pa.
    pub p: f64,
    /// Temperature, K.
    pub t: f64,
    /// Volume, m³.
    pub volume: f64,
    /// Density, kg/m³.
    pub density: f64,
    /// Fuel-vapour mass fraction.
    pub y_fuel: f64,
    /// Burned-gas mass fraction.
    pub y_burned: f64,
    /// Mass gone since the start from the intake to the crankcase, from the crankcase to the cylinder, from the cylinder
    /// to the exhaust, what came back taken off, kg: two instants give the mean flows between them.
    pub passed: [f64; 3],
    /// Fuel and burned fractions of the gas at the exhaust port (scavenging model).
    pub leaving: [f64; 2],
    /// How far the power valve lowers the top of the exhaust port, m.
    pub edge_shift: f64,
}

/// Instantaneous state of one cylinder.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct CylinderSample {
    /// Under the piston of a two-stroke.
    pub crankcase: Option<CrankcaseSample>,
    /// Tip lift of the reed petals of a two-stroke, m (0 without reeds).
    pub reed_lift: f64,
    /// Local crank angle relative to this cylinder's firing TDC, deg in (−360, 360].
    pub angle_atdc_deg: f64,
    /// Piston distance from TDC, m.
    pub piston_from_tdc: f64,
    /// Lift of each valve, m.
    pub valve_lifts: Vec<f64>,
    /// Cylinder pressure, Pa.
    pub p: f64,
    /// Unburned (or single-zone) temperature, K.
    pub t_unburned: f64,
    /// Burned-zone temperature, K.
    pub t_burned: f64,
    /// Two-zone combustion in progress.
    pub burning: bool,
    /// Burned fraction of the charge.
    pub burned_fraction: f64,
    /// Flame radius around each plug, m.
    pub flame_radius: f64,
    /// Mean density of the charge, kg/m³.
    pub density: f64,
    /// Fuel-vapour mass fraction of the unburned zone (of the whole charge outside combustion).
    pub y_fuel: f64,
    /// Burned-gas mass fraction of the whole charge, residuals included.
    pub y_burned: f64,
    /// Volume of the cylinder, m³.
    pub volume: f64,
    /// Angular speed of the swirl, rad/s, positive from the exhaust side (+x) towards +y.
    pub swirl: f64,
    /// Amplitude `A` of the tumble cell `ψ = A sin(πx/B) sin(πz/H)`, m²/s, positive when the gas goes to the exhaust
    /// side under the head.
    pub tumble: f64,
    /// Turbulence intensity, m/s.
    pub u_prime: f64,
    /// Eddy viscosity, m²/s.
    pub nu_t: f64,
    /// Gas speed through the intake and the exhaust valves, m/s, positive into the cylinder.
    pub valve_jets: [f64; 2],
    /// No gas passes the intake, the exhaust valves (or ports): the ducts end there as on a wall.
    pub shut: [bool; 2],
    /// Last openings of the injector, oldest first; entries without mass are unused.
    pub sprays: [SprayPulse; SPRAYS],
    /// Last sparks of its plugs, oldest first; entries of number 0 are unused.
    pub sparks: [Spark; SPARKS],
}

/// Gas state of one pipe cell.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct CellSample {
    /// Pressure, Pa.
    pub p: f64,
    /// Temperature, K.
    pub t: f64,
    /// Velocity, m/s (+ towards the right end).
    pub u: f64,
    /// Burned-gas mass fraction.
    pub y_burned: f64,
    /// Fuel-vapour mass fraction.
    pub y_fuel: f64,
    /// Way gone by the gas since the start, m: `∫u dt`. Two instants give the mean velocity between them.
    pub way: f64,
}

/// Load on the crankshaft.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct LoadSample {
    /// Torque taken by the load, N·m (0 at imposed speed: see the torque of the last cycle).
    pub torque: f64,
    /// Vehicle speed, m/s, and engine speed without clutch slip, rad/s (`None` in neutral).
    pub vehicle: Option<(f64, Option<f64>)>,
}

/// State of the control unit.
#[derive(Debug, Clone, PartialEq)]
pub struct EcuSample {
    /// Load on the axis of the maps (Pa or throttle opening).
    pub load: f64,
    /// Intake pressure and temperature it sees, Pa and K.
    pub intake: (f64, f64),
    /// Lambda sensors and their loops.
    pub banks: Vec<BankSample>,
    /// Electrical width of the last injection (longest of the cylinders), s, and its share of the cycle.
    pub injection: (f64, f64),
    /// Learned correction map.
    pub learned: std::sync::Arc<crate::ecu::Map2>,
}

/// A lambda sensor and its loop.
#[derive(Debug, Clone, PartialEq)]
pub struct BankSample {
    /// Pipe that holds the sensor.
    pub pipe: String,
    /// Cylinders it watches.
    pub cylinders: Vec<usize>,
    /// λ of a wideband sensor.
    pub lambda: f64,
    /// Voltage of a switching sensor, V.
    pub voltage: f64,
    /// Target λ.
    pub target: f64,
    /// Fuel correction (fraction).
    pub correction: f64,
    /// State of the loop.
    pub status: crate::ecu::LoopStatus,
}

/// Instantaneous state for display.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct EngineSnapshot {
    /// Simulated time, s.
    pub time: f64,
    /// Unwrapped crank angle, rad.
    pub theta: f64,
    /// Cylinder shown in detail (`Engine::trace_cylinder`), 0-based.
    pub focus: usize,
    /// Crank angle relative to the focus cylinder's firing TDC, degrees in (−360, 360].
    pub angle_atdc_deg: f64,
    /// Crank speed, rad/s.
    pub omega: f64,
    /// Piston distance from TDC (focus cylinder), m.
    pub piston_from_tdc: f64,
    /// Lift of every valve of the focus cylinder, m (order of `EngineGeometry::valves`).
    pub valve_lifts: Vec<f64>,
    /// Focus cylinder pressure, Pa.
    pub p: f64,
    /// Unburned-zone (or single-zone) temperature, K.
    pub t_unburned: f64,
    /// Burned-zone temperature, K (equal to `t_unburned` with one zone).
    pub t_burned: f64,
    /// Two zones active (combustion in progress).
    pub burning: bool,
    /// Burned mass fraction of the cylinder charge.
    pub burned_fraction: f64,
    /// Flame radius around every plug, m (0 outside combustion).
    pub flame_radius: f64,
    /// Every cylinder.
    pub cylinders: Vec<CylinderSample>,
    /// Wall-node names and temperatures of the focus cylinder and of the shared nodes, K.
    pub walls: Vec<(&'static str, f64)>,
    /// Coolant temperature, K (`None` when air cooled).
    pub coolant: Option<f64>,
    /// Mean cylinder-head temperature, K.
    pub head: f64,
    /// Oil temperature, K.
    pub oil: f64,
    /// Thermostat opening, 0..1 (`None` when air cooled).
    pub thermostat: Option<f64>,
    /// Electric fan running.
    pub fan: bool,
    /// Gas in every pipe cell.
    pub pipes: Vec<Vec<CellSample>>,
    /// Wall-node temperatures of every pipe, K.
    pub pipe_walls: Vec<Vec<f64>>,
    /// Pressure and temperature of every volume.
    pub volumes: Vec<(f64, f64)>,
    /// Throttle command, 0..1.
    pub throttle: f64,
    /// Fuel that leaves the jets of each carburettor, kg/s.
    pub jet_flows: Vec<f64>,
    /// Starter engaged.
    pub starter: bool,
    /// Battery terminal voltage, V.
    pub battery_voltage: f64,
    /// Ignition on.
    pub ignition: bool,
    /// Spark advance in use, degrees BTDC.
    pub advance_deg: f64,
    /// Number of completed cycles.
    pub cycles: usize,
    /// Turbochargers: shaft speed (rad/s), compressor pressure ratio and mass flow (kg/s), compressor
    /// and turbine powers (W).
    pub turbos: Vec<(f64, f64, f64, [f64; 2])>,
    /// Opening fraction of the pressure-actuated valves (wastegate, blow-off), with their pipe name.
    pub valves: Vec<(String, f64)>,
    /// Load on the crankshaft.
    pub load: LoadSample,
    /// Control unit, when it drives the engine.
    pub ecu: Option<EcuSample>,
    /// Last completed cycle.
    pub last_cycle: Option<CycleResult>,
}

impl EngineSnapshot {
    /// The injector of cylinder `c` is open.
    pub fn injecting(&self, c: usize) -> bool {
        // An open injector was last booked at the start of the step that ends now.
        self.cylinders.get(c).is_some_and(|s| s.sprays.iter().any(|p| p.mass > 0.0 && p.end >= self.time - 1e-9))
    }
}

fn port(p: &super::ducts::PortRef) -> (usize, bool) {
    (p.pipe, p.end == End::Right)
}

impl Engine {
    /// Static geometry for drawing.
    pub fn geometry(&self) -> EngineGeometry {
        let cfg = &self.cfg;
        let mut geometry = EngineGeometry {
            valve_drive: cfg.valve_drive,
            cam_drive: cfg.cam_drive(),
            bore: cfg.kin.bore.si(),
            stroke: cfg.kin.stroke.si(),
            rod_length: cfg.kin.rod_length.si(),
            pin_offset: cfg.kin.pin_offset.si(),
            deck_clearance: self.deck_gap(),
            roof: match cfg.chamber.roof {
                RoofShape::Flat => RoofGeom::Flat,
                RoofShape::PentRoof { intake_angle, exhaust_angle } => RoofGeom::PentRoof(intake_angle.si(), exhaust_angle.si()),
                RoofShape::Hemispherical => RoofGeom::Hemispherical,
            },
            dome_height: cfg.chamber.dome_top(),
            bowl: cfg.chamber.bowl_dims(),
            injector: self.injector_geometry(),
            injector_sites: self.injector_sites(),
            carburettors: self.carburettor_geometry(),
            two_stroke: cfg.two_stroke.as_ref().map(|t| TwoStrokeGeom { ports: t.ports.clone(), crankcase: t.crankcase.v_min }),
            reed: cfg.two_stroke.as_ref().and_then(|t| t.reed.as_ref()).map(|r| ReedGeom { petals: r.petals, width: r.width, length: r.length }),
            valves: cfg
                .layout
                .valves
                .iter()
                .map(|v| ValveGeom {
                    exhaust: v.kind == ValveKind::Exhaust,
                    x: v.x.si(),
                    y: v.y.si(),
                    head_diameter: v.head_diameter.si(),
                    stem_diameter: v.stem_diameter.si(),
                })
                .collect(),
            plugs: cfg.layout.plugs.iter().map(|p| [p.x.si(), p.y.si()]).collect(),
            pipes: self
                .ducts
                .as_ref()
                .map(|d| {
                    d.sys
                        .pipes
                        .iter()
                        .zip(&d.pipes)
                        .zip(&d.side)
                        .map(|((s, p), side)| PipeGeom {
                            name: s.name.clone(),
                            exhaust: *side == super::duct_runtime::DuctSide::Exhaust,
                            length: s.length,
                            d_left: s.d_left,
                            d_right: s.d_right,
                            n_cells: p.n_cells(),
                            emissivity: s.emissivity,
                            head_port: s.head_port.is_some(),
                            wall_thickness: if s.head_port.is_some() { 0.0 } else { s.wall_thickness },
                            wall: s.wall,
                            adiabatic: s.heat == DuctHeat::Adiabatic,
                        })
                        .collect()
                })
                .unwrap_or_default(),
            volumes: self.ducts.as_ref().map(|d| d.sys.volumes.iter().map(|v| (v.name.clone(), v.volume)).collect()).unwrap_or_default(),
            silencers: self
                .ducts
                .as_ref()
                .map(|d| {
                    d.sys
                        .perforates
                        .iter()
                        .map(|f| SilencerGeom {
                            pipe: f.pipe,
                            shell: if let super::ducts::PerforateTarget::Volume(v) = f.target { Some(v) } else { None },
                            range: f.range,
                        })
                        .collect()
                })
                .unwrap_or_default(),
            links: self
                .ducts
                .as_ref()
                .map(|d| {
                    d.sys
                        .links
                        .iter()
                        .map(|l| match l {
                            DuctLink::Valves { cylinder, kind, port: p } => {
                                LinkGeom::Valves { cylinder: *cylinder, exhaust: *kind == ValveKind::Exhaust, port: port(p) }
                            }
                            DuctLink::Open { port: p, .. } => LinkGeom::Open { port: port(p) },
                            DuctLink::Closed { port: p } => LinkGeom::Closed { port: port(p) },
                            DuctLink::Junction { ports } => LinkGeom::Junction { ports: ports.iter().map(port).collect() },
                            DuctLink::Volume { volume, port: p, .. } => LinkGeom::Volume { volume: *volume, port: port(p) },
                            DuctLink::Throttle { a, b, .. } => LinkGeom::Throttle { a: port(a), b: port(b) },
                            DuctLink::Orifice { a, b, .. } => LinkGeom::Orifice { a: port(a), b: port(b) },
                            DuctLink::Filter { a, b, .. } => LinkGeom::Filter { a: port(a), b: port(b) },
                            DuctLink::Compressor { a, b, turbo } => LinkGeom::Turbo { turbo: *turbo, turbine: false, a: port(a), b: port(b) },
                            DuctLink::Turbine { a, b, turbo } => LinkGeom::Turbo { turbo: *turbo, turbine: true, a: port(a), b: port(b) },
                            DuctLink::Valve { a, b, .. } => LinkGeom::Orifice { a: port(a), b: port(b) },
                        })
                        .collect()
                })
                .unwrap_or_default(),
            coolers: self.ducts.as_ref().map(|d| (0..d.sys.volumes.len()).filter(|&i| d.sys.volumes[i].heat_conductance > 0.0).collect()).unwrap_or_default(),
            turbos: self
                .ducts
                .as_ref()
                .map(|d| {
                    d.sys
                        .turbos
                        .iter()
                        .map(|t| TurboGeom {
                            compressor_tip: t.compressor.tip_diameter,
                            compressor_inducer: t.compressor.inducer_diameter,
                            compressor_blades: t.compressor.blades,
                            backsweep: t.compressor.backsweep,
                            exit_width: t.compressor.exit_width,
                            turbine_tip: t.turbine.tip_diameter,
                        })
                        .collect()
                })
                .unwrap_or_default(),
            lift_curves: Default::default(),
            diesel: cfg.combustion == super::config::CombustionKind::Diesel,
            air_cooled: matches!(cfg.cooling.cooling, Cooling::Air(_)),
            cylinders: cfg.cylinders.iter().map(|c| CylinderGeom { firing_angle: c.firing_angle, bank: c.bank, axial: c.axial }).collect(),
            bank_angle: match cfg.arrangement {
                super::config::Arrangement::Inline => 0.0,
                super::config::Arrangement::V { bank_angle } => bank_angle,
                super::config::Arrangement::Flat => std::f64::consts::PI,
            },
            cycle_angle: self.cycle_angle(),
            valve_events_deg: [0.0; 4],
        };
        geometry.set_cam_laws(&cfg.intake_law, &cfg.exhaust_law);
        geometry
    }

    fn carburettor_geometry(&self) -> Vec<CarburettorGeom> {
        let (FuelSystemKind::Carburettor(list), Some(d)) = (&self.cfg.fuel_system.kind, &self.ducts) else { return Vec::new() };
        let n = self.cfg.cylinders.len();
        let service = d.sys.throttle_service(n);
        let cylinder = 1.2 * self.cfg.kin.displacement() / self.stoichiometric_air();
        list.iter()
            .filter_map(|k| {
                let throat = port(&k.venturi);
                let outlet = d.sys.links.iter().find_map(|l| match l {
                    DuctLink::Junction { ports } if ports.len() == 2 => {
                        let [a, b] = [port(&ports[0]), port(&ports[1])];
                        if a == throat { Some(b) } else if b == throat { Some(a) } else { None }
                    }
                    _ => None,
                })?;
                let fed = service.iter().find(|s| matches!(d.sys.links[s.0], DuctLink::Throttle { b, .. } if b == k.idle_port)).map_or(0, |s| s.1);
                Some(CarburettorGeom { inlet: throat, outlet, main_jet: k.main_jet, full_mass: cylinder * f64::from(fed.count_ones().max(1)), cylinders: fed })
            })
            .collect()
    }

    fn injector_sites(&self) -> Vec<(usize, f64)> {
        let fs = &self.cfg.fuel_system;
        let Some(d) = self.cfg.ducts.as_ref().filter(|_| matches!(fs.kind, FuelSystemKind::PortInjection)) else { return Vec::new() };
        (0..self.cfg.cylinders.len())
            .filter_map(|c| {
                let p = fs.injector_port(d, c)?;
                Some((p.pipe, fs.injector_distance.min(d.pipes[p.pipe].length)))
            })
            .collect()
    }

    fn injector_geometry(&self) -> Option<InjectorGeom> {
        let fs = &self.cfg.fuel_system;
        let place = match fs.kind {
            FuelSystemKind::DirectInjection => InjectorPlace::Chamber(self.cfg.layout.injector.map_or([0.0; 2], |i| [i.x.si(), i.y.si()])),
            FuelSystemKind::PortInjection => InjectorPlace::Port(fs.injector_distance),
            _ => return None,
        };
        let full_mass = fs.quantity.as_ref().map_or(1.2 * self.cfg.kin.displacement() / self.stoichiometric_air(), |q| q.full_load);
        Some(InjectorGeom { place, flow: (fs.injector.static_flow, fs.injector.dp_rated), rho_liquid: self.cfg.fuel.rho_liquid, full_mass })
    }

    /// Instantaneous state of cylinder `c`.
    pub fn cylinder_sample(&self, c: usize) -> CylinderSample {
        let th = self.cylinder_thermo(c);
        let local = self.local_theta(c);
        let st = self.cylinder_state(c);
        let (mu, mb): (f64, f64) = (st.mu.iter().sum(), st.mb.iter().sum());
        let m = (mu + mb).max(1e-12);
        let [swirl, tumble, u_prime, nu_t] = self.charge_flow(c);
        CylinderSample {
            volume: self.cfg.kin.volume(local),
            swirl,
            tumble,
            u_prime,
            nu_t,
            valve_jets: self.valve_jets(c),
            shut: self.ducts.as_ref().and_then(|d| d.valve_flux_mean.get(c)).map_or([false; 2], |f| [f[0].mass == 0.0, f[1].mass == 0.0]),
            sprays: self.sprays(c),
            sparks: self.sparks(c),
            crankcase: self.crankcase_sample(c),
            reed_lift: self.reed_lift(c),
            angle_atdc_deg: self.angle_deg_pub(local),
            piston_from_tdc: self.cfg.kin.distance_from_tdc(local),
            valve_lifts: (0..self.cfg.layout.valves.len()).map(|i| self.cylinder_valve_lift(c, i)).collect(),
            p: th.p,
            t_unburned: th.t_u,
            t_burned: th.t_b,
            burning: self.cylinder_zone_mode(c) == ZoneMode::Two,
            burned_fraction: self.burned_fraction(c),
            flame_radius: self.flame_radius_of(c),
            density: m / self.cfg.kin.volume(local).max(1e-9),
            y_fuel: if mu > 0.0 { st.mu[1] / mu } else { 0.0 },
            y_burned: (st.mu[2] + st.mb[2]) / m,
        }
    }

    /// Instantaneous state for display.
    pub fn snapshot(&self) -> EngineSnapshot {
        let focus = self.trace_cylinder.min(self.n_cylinders() - 1);
        let cylinders: Vec<CylinderSample> = (0..self.n_cylinders()).map(|c| self.cylinder_sample(c)).collect();
        let f = cylinders[focus].clone();
        let walls = &self.walls;
        let cw = &walls.cylinders[focus];
        let t = |n| walls.net.temperature(n);
        let mut wall_list: Vec<(&'static str, f64)> = vec![("head_face", t(cw.head_face)), ("head_bulk", t(cw.head_bulk))];
        wall_list.extend(cw.liner.iter().map(|&n| ("liner", t(n))));
        wall_list.push(("piston", t(cw.piston)));
        wall_list.extend(cw.valves.iter().map(|&n| ("valve", t(n))));
        wall_list.push(("intake_port", t(cw.intake_port)));
        wall_list.push(("exhaust_port", t(cw.exhaust_port)));
        wall_list.push(("block", t(cw.block)));
        if let Some(n) = walls.coolant {
            wall_list.push(("coolant", t(n)));
        }
        wall_list.push(("oil", t(walls.oil)));
        EngineSnapshot {
            time: self.time(),
            theta: self.theta(),
            focus,
            angle_atdc_deg: f.angle_atdc_deg,
            omega: self.omega(),
            piston_from_tdc: f.piston_from_tdc,
            valve_lifts: f.valve_lifts.clone(),
            p: f.p,
            t_unburned: f.t_unburned,
            t_burned: f.t_burned,
            burning: f.burning,
            burned_fraction: f.burned_fraction,
            flame_radius: f.flame_radius,
            cylinders,
            walls: wall_list,
            coolant: walls.coolant_temperature(),
            head: walls.head_temperature(),
            oil: walls.oil_temperature(),
            thermostat: walls.thermostat_opening(),
            fan: walls.fan_on(),
            pipes: self
                .ducts
                .as_ref()
                .map(|d| {
                    d.pipes
                        .iter()
                        .enumerate()
                        .map(|(k, p)| {
                            (0..p.n_cells())
                                .map(|i| {
                                    let c = p.cell(i);
                                    CellSample { p: c.p, t: c.t, u: c.u, y_burned: c.y[2], y_fuel: c.y[1], way: d.ways[k][i] }
                                })
                                .collect()
                        })
                        .collect()
                })
                .unwrap_or_default(),
            pipe_walls: self.ducts.as_ref().map(|d| d.pipes.iter().map(|p| p.wall_temperatures().to_vec()).collect()).unwrap_or_default(),
            volumes: self.ducts.as_ref().map(|d| d.volume_states()).unwrap_or_default(),
            throttle: self.ducts.as_ref().map(|d| d.throttle).unwrap_or(1.0),
            jet_flows: self.jet_flows(),
            starter: self.starter.engaged,
            battery_voltage: self.starter.terminal_voltage(self.omega()),
            ignition: self.ignition,
            advance_deg: self.spark_advance().to_degrees(),
            cycles: self.cycles,
            turbos: self.ducts.as_ref().map(|d| d.turbos.iter().map(|t| (t.omega, t.pressure_ratio, t.mdot_compressor, t.power)).collect()).unwrap_or_default(),
            valves: self
                .ducts
                .as_ref()
                .map(|d| {
                    d.sys
                        .links
                        .iter()
                        .enumerate()
                        .filter_map(|(li, l)| match l {
                            super::ducts::DuctLink::Valve { a, .. } => Some((d.sys.pipes[a.pipe].name.clone(), d.valve_opening[li])),
                            _ => None,
                        })
                        .collect()
                })
                .unwrap_or_default(),
            load: LoadSample {
                torque: self.load.torque_peek(self.omega()),
                vehicle: match &self.load {
                    crate::load::Load::Vehicle(d) => Some((d.speed(), d.synchronous_speed())),
                    _ => None,
                },
            },
            ecu: self.cfg.ecu.enabled.then(|| {
                let width = (0..self.n_cylinders()).map(|c| self.injection_width(c)).fold(0.0, f64::max);
                EcuSample {
                    load: self.ecu.load(&self.cfg.ecu),
                    intake: (self.ecu.pressure, self.ecu.temperature),
                    banks: self
                        .ecu
                        .banks
                        .iter()
                        .map(|b| BankSample {
                            pipe: self.ducts.as_ref().map(|d| d.sys.pipes[b.tap.pipe].name.clone()).unwrap_or_default(),
                            cylinders: b.tap.cylinders.clone(),
                            lambda: b.lambda,
                            voltage: b.voltage,
                            target: b.target,
                            correction: b.correction,
                            status: b.status,
                        })
                        .collect(),
                    injection: (width, width * self.omega().abs() / self.cycle_angle()),
                    learned: std::sync::Arc::new(self.ecu.learned.clone()),
                }
            }),
            last_cycle: self.last_cycle.clone(),
        }
    }
}
