//! Engine state for display (architecture §2, "indépendance 2D"): `sim-core` exposes numbers and an
//! abstract geometry; all drawing happens in the application.

use super::ducts::DuctLink;
use super::single_cylinder::{CycleResult, SingleCylinderEngine};
use crate::cylinder::ZoneMode;
use crate::flow::face::End;
use crate::flow::valve::ValveKind;
use crate::head::chamber::RoofShape;

/// Roof shape of the combustion chamber.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum RoofGeom {
    /// Flat head.
    Flat,
    /// Pent roof; inclination of each face to the deck plane, rad.
    PentRoof(f64),
    /// Hemispherical head (cap of radius B/2).
    Hemispherical,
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
}

/// A connection of the duct graph, for drawing.
#[derive(Debug, Clone, PartialEq)]
pub enum LinkGeom {
    /// Valves of a side open onto `(pipe, right_end)`.
    Valves {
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
    /// Fixed orifice between two pipe ends.
    Orifice {
        /// Upstream end.
        a: (usize, bool),
        /// Downstream end.
        b: (usize, bool),
    },
}

/// Static geometry (constant until the engine is rebuilt).
#[derive(Debug, Clone, PartialEq)]
pub struct EngineGeometry {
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
    /// Cycle angle, rad (4π).
    pub cycle_angle: f64,
    /// Valve events in degrees relative to firing TDC: (intake opening, intake closing, exhaust
    /// opening, exhaust closing), as lift-off / seating angles.
    pub valve_events_deg: [f64; 4],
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
}

/// Instantaneous state for display.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct EngineSnapshot {
    /// Simulated time, s.
    pub time: f64,
    /// Unwrapped crank angle, rad.
    pub theta: f64,
    /// Crank angle relative to firing TDC, degrees in (−360, 360].
    pub angle_atdc_deg: f64,
    /// Crank speed, rad/s.
    pub omega: f64,
    /// Piston distance from TDC, m.
    pub piston_from_tdc: f64,
    /// Lift of every valve, m (order of `EngineGeometry::valves`).
    pub valve_lifts: Vec<f64>,
    /// Cylinder pressure, Pa.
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
    /// Wall-node names and temperatures, K.
    pub walls: Vec<(&'static str, f64)>,
    /// Coolant temperature, K.
    pub coolant: f64,
    /// Oil temperature, K.
    pub oil: f64,
    /// Thermostat opening, 0..1.
    pub thermostat: f64,
    /// Gas in every pipe cell.
    pub pipes: Vec<Vec<CellSample>>,
    /// Wall-node temperatures of every pipe, K.
    pub pipe_walls: Vec<Vec<f64>>,
    /// Pressure and temperature of every volume.
    pub volumes: Vec<(f64, f64)>,
    /// Throttle command, 0..1.
    pub throttle: f64,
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
    /// Last completed cycle.
    pub last_cycle: Option<CycleResult>,
}

fn port(p: &super::ducts::PortRef) -> (usize, bool) {
    (p.pipe, p.end == End::Right)
}

impl SingleCylinderEngine {
    /// Static geometry for drawing.
    pub fn geometry(&self) -> EngineGeometry {
        let cfg = &self.cfg;
        let deg = |x: f64| SingleCylinderEngine::angle_atdc_deg(x);
        let il = &cfg.intake_law;
        let el = &cfg.exhaust_law;
        EngineGeometry {
            bore: cfg.kin.bore.si(),
            stroke: cfg.kin.stroke.si(),
            rod_length: cfg.kin.rod_length.si(),
            pin_offset: cfg.kin.pin_offset.si(),
            deck_clearance: self.deck_gap(),
            roof: match cfg.chamber.roof {
                RoofShape::Flat => RoofGeom::Flat,
                RoofShape::PentRoof { roof_angle } => RoofGeom::PentRoof(roof_angle.si()),
                RoofShape::Hemispherical => RoofGeom::Hemispherical,
            },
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
                        })
                        .collect()
                })
                .unwrap_or_default(),
            volumes: self.ducts.as_ref().map(|d| d.sys.volumes.iter().map(|v| (v.name.clone(), v.volume)).collect()).unwrap_or_default(),
            links: self
                .ducts
                .as_ref()
                .map(|d| {
                    d.sys
                        .links
                        .iter()
                        .map(|l| match l {
                            DuctLink::Valves { kind, port: p } => LinkGeom::Valves { exhaust: *kind == ValveKind::Exhaust, port: port(p) },
                            DuctLink::Open { port: p, .. } => LinkGeom::Open { port: port(p) },
                            DuctLink::Closed { port: p } => LinkGeom::Closed { port: port(p) },
                            DuctLink::Junction { ports } => LinkGeom::Junction { ports: ports.iter().map(port).collect() },
                            DuctLink::Volume { volume, port: p, .. } => LinkGeom::Volume { volume: *volume, port: port(p) },
                            DuctLink::Throttle { a, b, .. } => LinkGeom::Throttle { a: port(a), b: port(b) },
                            DuctLink::Orifice { a, b, .. } => LinkGeom::Orifice { a: port(a), b: port(b) },
                        })
                        .collect()
                })
                .unwrap_or_default(),
            cycle_angle: super::single_cylinder::CYCLE,
            valve_events_deg: [deg(il.valve_opening().si()), deg(il.closing().si()), deg(el.valve_opening().si()), deg(el.closing().si())],
        }
    }

    /// Instantaneous state for display.
    pub fn snapshot(&self) -> EngineSnapshot {
        let th = self.thermo();
        let st = self.cylinder();
        let burned = crate::thermo::mixture::total(&st.mb);
        let walls = &self.walls;
        EngineSnapshot {
            time: self.time(),
            theta: self.theta(),
            angle_atdc_deg: SingleCylinderEngine::angle_atdc_deg(self.theta()),
            omega: self.omega(),
            piston_from_tdc: self.cfg.kin.distance_from_tdc(self.theta()),
            valve_lifts: (0..self.cfg.layout.valves.len()).map(|i| self.valve_lift(i)).collect(),
            p: th.p,
            t_unburned: th.t_u,
            t_burned: th.t_b,
            burning: self.zone_mode() == ZoneMode::Two,
            burned_fraction: self.burned_fraction(burned),
            flame_radius: self.current_flame_radius(),
            walls: (0..walls.net.node_count()).map(|n| (walls.net.name(n), walls.net.temperature(n))).collect(),
            coolant: walls.coolant_temperature(),
            oil: walls.oil_temperature(),
            thermostat: walls.thermostat_opening(),
            pipes: self
                .ducts
                .as_ref()
                .map(|d| {
                    d.pipes
                        .iter()
                        .map(|p| {
                            (0..p.n_cells())
                                .map(|i| {
                                    let c = p.cell(i);
                                    CellSample { p: c.p, t: c.t, u: c.u, y_burned: c.y[2], y_fuel: c.y[1] }
                                })
                                .collect()
                        })
                        .collect()
                })
                .unwrap_or_default(),
            pipe_walls: self.ducts.as_ref().map(|d| d.pipes.iter().map(|p| p.wall_temperatures().to_vec()).collect()).unwrap_or_default(),
            volumes: self.ducts.as_ref().map(|d| d.volume_states()).unwrap_or_default(),
            throttle: self.ducts.as_ref().map(|d| d.throttle).unwrap_or(1.0),
            starter: self.starter.engaged,
            battery_voltage: self.starter.terminal_voltage(self.omega()),
            ignition: self.ignition,
            advance_deg: self.cfg.effective_advance(self.omega()).to_degrees(),
            cycles: self.cycles,
            last_cycle: self.last_cycle.clone(),
        }
    }
}
