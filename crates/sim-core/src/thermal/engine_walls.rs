//! Per-cylinder thermal model of the engine structure, coolant and oil (architecture §6.2–§6.3).
//!
//! # Scope and conventions
//!
//! All values in [`EngineWallsSpec`] are **per-cylinder shares** of a typical four-cylinder engine
//! (masses, coolant volume, jacket areas, pump flow, radiator UA). The model simulates one
//! representative cylinder: the coolant node stands for the coolant of the whole engine per cylinder
//! share, so that each cylinder can be simulated with its own gas heat. Gas heat (Woschni, §4.7) and
//! valve flow heat are deposited by the caller on the nodes exposed in this struct, via
//! `walls.net.deposit(node, energy)`, before each [`EngineWalls::step`].
//!
//! Units: SI throughout, raw `f64` (m, kg, J/K, W/K, K, rad/s, m/s), temperatures in kelvin.
//!
//! # Nodes
//! head face (skin), head bulk, liner segments (default 3, from the deck downward), piston crown,
//! one node per valve, intake and exhaust port walls, block, coolant, oil, and the ambient boundary.
//!
//! # Links
//! - conduction G = kA/e: head face–bulk, liner–block, liner axial, port–head, valve guide;
//! - piston–liner rings/skirt, distributed over the segments [SE];
//! - piston–oil oil-jet cooling [SE];
//! - valve–head seat conductance, **only while the valve is seated** [SE];
//! - head bulk and block to coolant, Dittus-Boelter jacket coefficient, updated each step;
//! - coolant to ambient through the radiator, ε-NTU × thermostat fraction, updated each step;
//! - block, head bulk and oil to ambient: natural convection plus radiation;
//! - oil–block contact (oil sump) [SE]; oil–coolant exchanger not modelled [S].
//!
//! # Simplifications [S]
//! Coolant properties are frozen at the initial temperature for the heat capacity; boiling and
//! the pressure cap are not modelled; the liner is lumped as one wall per segment; jacket heat
//! transfer uses Dittus-Boelter even in the transition range (Re 2300–10⁴) and a laminar floor Nu = 3.66.

use crate::thermal::convection::{dittus_boelter, nusselt_to_h};
use crate::thermal::coolant::{CoolantKind, CoolantProperties, Radiator, Thermostat};
use crate::thermal::materials::Material;
use crate::thermal::network::{LinkId, NodeId, ThermalNetwork};
use std::f64::consts::PI;

/// Laminar fully developed Nusselt number for constant wall temperature in a circular tube
/// (Incropera 2011, Table 8.1; used as a floor when the coolant flow is laminar or absent).
const NU_LAMINAR_CONSTANT_WALL: f64 = 3.66;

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

/// Full parameter set of [`EngineWalls`]. Build it with [`EngineWallsSpec::typical`] and modify
/// fields as needed. Every field is documented with its physical meaning and source or typical range.
#[derive(Debug, Clone, PartialEq)]
pub struct EngineWallsSpec {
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
    /// Outer area of the oil sump in contact with air, m². Typical 0.05 m² per cylinder share [typical].
    pub oil_sump_area: f64,
    /// Oil–block conductance (sump to block, convective in the oil), W/K. Typical 100–200 W/K per engine, shared [SE, to verify].
    pub oil_block_conductance: f64,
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
    /// Default `[0.5, 0.3, 0.2]` [S]; the three shares should sum to 1.
    pub friction_split: [f64; 3],
    /// Radiator air-flow factor supplied by the cooling fan when the vehicle is stationary
    /// (fraction of the full road air flow, 0–1). Typical electric fans give 40–60 % of road air
    /// flow [typical, S]; on a dynamometer it stands for the test-cell cooling air.
    pub fan_air_factor: f64,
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
    /// The coolant thermostat opens between 88 °C and 100 °C (start at 88 °C, 12 K span), 15 s time
    /// constant. The radiator is sized for a steady rejection of a few kilowatts per cylinder at
    /// road speed [typical]. Liner count 3, friction split 50/30/20 % oil/block/coolant [S].
    pub fn typical(bore: f64, stroke: f64, valves: Vec<WallValveSpec>) -> Self {
        let ambient = 298.15;
        let deck_clearance = 0.010;
        let liner_segments = 3;
        let liner_wall_thickness = 0.004;
        Self {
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
            oil_sump_area: 0.05,
            oil_block_conductance: 40.0,
            oil_jet_conductance: 80.0,
            ring_conductance: 120.0,
            port_head_conductance: 35.0,
            seat_contact_h: 5.0e4,
            guide_contact_h: 2000.0,
            guide_length: 0.040,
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
            ambient_temperature: ambient,
            initial_temperature: ambient,
        }
    }
}

/// Per-cylinder thermal model. See the module documentation for the node and link structure.
#[derive(Debug, Clone)]
pub struct EngineWalls {
    /// The underlying thermal network. Gas and friction heat are deposited on its nodes; the
    /// caller may also inspect temperatures and the energy balance.
    pub net: ThermalNetwork,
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
    /// Engine block (outside the liner).
    pub block: NodeId,
    /// Coolant (whole-loop share per cylinder, well mixed).
    pub coolant: NodeId,
    /// Engine oil in the sump share.
    pub oil: NodeId,
    /// Ambient air, a fixed-temperature boundary.
    pub ambient: NodeId,

    spec: EngineWallsSpec,
    thermostat: Thermostat,
    seat_links: Vec<LinkId>,
    seat_conductance: Vec<f64>,
    head_coolant_link: LinkId,
    block_coolant_link: LinkId,
    radiator_link: LinkId,
    friction_nodes: [NodeId; 3],
}

impl EngineWalls {
    /// Builds the network from `spec`. Valves start **seated** (closed). All nodes start at
    /// `spec.initial_temperature`.
    ///
    /// # Panics
    /// Panics if `spec.liner_segments` is zero or a capacity is not positive (zero masses).
    pub fn build(spec: &EngineWallsSpec) -> Self {
        assert!(spec.liner_segments >= 1, "at least one liner segment is required");
        let t0 = spec.initial_temperature;
        let k_seg = spec.liner_segments;
        let mut net = ThermalNetwork::new();

        let ambient = net.add_boundary("ambient", spec.ambient_temperature);

        let head_cp = spec.head_material.specific_heat().si();
        let head_rho = spec.head_material.density().si();
        let head_k = spec.head_material.conductivity().si();
        let block_cp = spec.block_material.specific_heat().si();
        let block_k = spec.block_material.conductivity().si();

        // Head: combustion-face skin and bulk.
        let face_cap = head_rho * head_cp * spec.head_face_area * spec.head_face_thickness;
        let head_face = net.add_node("head_face", face_cap, t0);
        let head_bulk = net.add_node("head_bulk", spec.head_mass * head_cp, t0);
        net.add_conductance(head_face, head_bulk, head_k * spec.head_face_area / spec.head_face_to_bulk_length);
        // The face is exposed to the gas only (through the caller's deposits): no link to ambient.

        // Liner segments: the sleeve wall of each segment is a node; the segments are stacked
        // from the deck downward and conduct axially.
        let stroke_clearance = spec.stroke + spec.deck_clearance;
        let seg_len = stroke_clearance / k_seg as f64;
        let liner_seg_mass = spec.block_material.density().si() * PI * spec.bore * seg_len * spec.liner_wall_thickness;
        let outer_seg_area = PI * spec.bore * seg_len;
        let mut liner = Vec::with_capacity(k_seg);
        for _ in 0..k_seg {
            liner.push(net.add_node("liner", liner_seg_mass * block_cp, t0));
        }
        let axial_area = PI * spec.bore * spec.liner_wall_thickness;
        for s in 0..k_seg.saturating_sub(1) {
            net.add_conductance(liner[s], liner[s + 1], block_k * axial_area / seg_len);
        }

        // Piston crown and body.
        let piston = net.add_node("piston", spec.piston_mass * spec.piston_material.specific_heat().si(), t0);

        // Valves.
        let mut valves = Vec::with_capacity(spec.valves.len());
        for v in &spec.valves {
            let m = if v.exhaust { Material::StainlessSteel } else { Material::CarbonSteel };
            valves.push(net.add_node("valve", v.mass * m.specific_heat().si(), t0));
        }

        // Ports.
        let intake_port = net.add_node("intake_port", spec.port_mass * head_cp, t0);
        let exhaust_port = net.add_node("exhaust_port", spec.port_mass * head_cp, t0);

        // Block, coolant, oil.
        let block = net.add_node("block", spec.block_mass * block_cp, t0);
        let coolant_props = CoolantProperties::at(spec.coolant, t0);
        let coolant_cap = coolant_props.density * coolant_props.specific_heat * spec.coolant_volume;
        let coolant = net.add_node("coolant", coolant_cap, t0);
        let oil = net.add_node("oil", spec.oil_mass * spec.oil_specific_heat, t0);

        // Liner to block (conduction through the sleeve wall to the block bulk).
        for &node in &liner {
            net.add_conductance(node, block, block_k * outer_seg_area / spec.liner_to_block_length);
        }

        // Piston: rings and skirt to every liner segment, oil jet to the oil.
        for &node in &liner {
            net.add_conductance(piston, node, spec.ring_conductance / k_seg as f64);
        }
        net.add_conductance(piston, oil, spec.oil_jet_conductance);

        // Oil: contact with the block and natural convection on the sump.
        net.add_conductance(oil, block, spec.oil_block_conductance);
        net.add_conductance(oil, ambient, spec.ambient_h * spec.oil_sump_area);

        // Outer surfaces of head and block: convection and radiation to ambient.
        net.add_conductance(head_bulk, ambient, spec.ambient_h * spec.head_outer_area);
        net.add_radiation(head_bulk, ambient, spec.head_outer_area, spec.head_material.emissivity());
        net.add_conductance(block, ambient, spec.ambient_h * spec.block_outer_area);
        net.add_radiation(block, ambient, spec.block_outer_area, spec.block_material.emissivity());

        // Jacket coupling (coefficients set at every step) and radiator (set at every step).
        let head_coolant_link = net.add_conductance(head_bulk, coolant, 0.0);
        let block_coolant_link = net.add_conductance(block, coolant, 0.0);
        let radiator_link = net.add_conductance(coolant, ambient, 0.0);

        // Ports into the head bulk.
        net.add_conductance(intake_port, head_bulk, spec.port_head_conductance);
        net.add_conductance(exhaust_port, head_bulk, spec.port_head_conductance);

        // Valves: seat (only when seated) and guide (always).
        let mut seat_links = Vec::with_capacity(spec.valves.len());
        let mut seat_conductance = Vec::with_capacity(spec.valves.len());
        for (i, v) in spec.valves.iter().enumerate() {
            let g_seat = spec.seat_contact_h * v.seat_contact_area;
            let seat = net.add_conductance(valves[i], head_bulk, g_seat);
            seat_links.push(seat);
            seat_conductance.push(g_seat);
            let g_guide = spec.guide_contact_h * PI * v.stem_diameter * spec.guide_length;
            net.add_conductance(valves[i], head_bulk, g_guide);
        }

        let friction_nodes = [oil, block, coolant];
        let mut walls = Self {
            net,
            head_face,
            head_bulk,
            liner,
            piston,
            valves,
            intake_port,
            exhaust_port,
            block,
            coolant,
            oil,
            ambient,
            spec: spec.clone(),
            thermostat: spec.thermostat,
            seat_links,
            seat_conductance,
            head_coolant_link,
            block_coolant_link,
            radiator_link,
            friction_nodes,
        };
        // Valves start seated.
        for i in 0..walls.valves.len() {
            walls.set_valve_seated(i, true);
        }
        walls
    }

    /// Sets whether valve `valve` is seated. The seat conductance is present only when seated; the
    /// guide conductance is always present.
    ///
    /// # Panics
    /// Panics if `valve` is out of range.
    pub fn set_valve_seated(&mut self, valve: usize, seated: bool) {
        let g = if seated { self.seat_conductance[valve] } else { 0.0 };
        self.net.set_conductance(self.seat_links[valve], g);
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

    /// Area (m²) of the valve face exposed to the gas, from the spec.
    ///
    /// # Panics
    /// Panics if `valve` is out of range.
    pub fn valve_face_area(&self, valve: usize) -> f64 {
        self.spec.valves[valve].face_area
    }

    /// Splits friction heat (J) between the oil, the block and the coolant according to
    /// `friction_split` and deposits it on those nodes for the next step [S].
    pub fn deposit_friction_heat(&mut self, energy: f64) {
        for (node, share) in self.friction_nodes.iter().zip(self.spec.friction_split) {
            self.net.deposit(*node, energy * share);
        }
    }

    /// Advances the model by `dt` seconds at engine speed `engine_speed` (rad/s) and radiator air
    /// speed `air_speed` (m/s, relative air at the radiator face).
    ///
    /// Order: pump flow ∝ speed → Dittus-Boelter jacket coefficient at the coolant state → thermostat
    /// opening → radiator conductance ε-NTU → network step.
    pub fn step(&mut self, dt: f64, engine_speed: f64, air_speed: f64) {
        let t_cool = self.net.temperature(self.coolant);
        let props = CoolantProperties::at(self.spec.coolant, t_cool);

        // Pump flow proportional to speed.
        let mdot = self.spec.pump_flow_ref * engine_speed.max(0.0) / self.spec.pump_ref_speed;

        // Jacket convection coefficient from the coolant state (Dittus-Boelter, heated coolant [SE]).
        let re = mdot * self.spec.jacket_hydraulic_diameter / (self.spec.jacket_flow_area * props.viscosity);
        let pr = props.viscosity * props.specific_heat / props.conductivity;
        let nu = if re > 2300.0 { dittus_boelter(re, pr, true) } else { NU_LAMINAR_CONSTANT_WALL };
        let h_jacket = nusselt_to_h(nu, props.conductivity, self.spec.jacket_hydraulic_diameter);
        self.net.set_conductance(self.head_coolant_link, h_jacket * self.spec.head_jacket_area);
        self.net.set_conductance(self.block_coolant_link, h_jacket * self.spec.block_jacket_area);

        // Thermostat: fraction of the flow through the radiator.
        let fraction = self.thermostat.update(t_cool, dt);

        // Radiator: ε-NTU on the coolant leg, air flow factor with the fan floor `fan_air_factor` [S].
        let c_leg = fraction * mdot * props.specific_heat;
        let fan = self.spec.fan_air_factor.clamp(0.0, 1.0);
        let air_factor = (fan + (1.0 - fan) * (air_speed.max(0.0) / 20.0)).min(1.0);
        let g_rad = self.spec.radiator.conductance(c_leg, air_factor);
        self.net.set_conductance(self.radiator_link, g_rad);

        self.net.step(dt);
    }

    /// Coolant temperature, K.
    pub fn coolant_temperature(&self) -> f64 {
        self.net.temperature(self.coolant)
    }

    /// Oil temperature, K.
    pub fn oil_temperature(&self) -> f64 {
        self.net.temperature(self.oil)
    }

    /// Current thermostat opening (0 closed, 1 fully open).
    pub fn thermostat_opening(&self) -> f64 {
        self.thermostat.opening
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

    fn walls() -> EngineWalls {
        let spec = EngineWallsSpec::typical(0.086, 0.086, valves());
        EngineWalls::build(&spec)
    }

    /// Typical heat input per cylinder (W), split over the gas-exposed nodes.
    fn deposit_gas_heat(w: &mut EngineWalls, power: f64, dt: f64) {
        let e = power * dt;
        // Shares sum to 1.
        w.net.deposit(w.head_face, 0.40 * e);
        for &l in &w.liner {
            w.net.deposit(l, 0.10 * e);
        }
        w.net.deposit(w.piston, 0.12 * e);
        w.net.deposit(w.valves[1], 0.08 * e); // exhaust valve
        w.net.deposit(w.valves[0], 0.03 * e); // intake valve
        w.net.deposit(w.exhaust_port, 0.04 * e);
        w.net.deposit(w.intake_port, 0.03 * e);
    }

    #[test]
    fn build_creates_expected_nodes() {
        let w = walls();
        assert_eq!(w.liner.len(), 3);
        assert_eq!(w.valves.len(), 2);
        // ambient + head face + head bulk + 3 liner + piston + 2 valves + 2 ports + block + coolant + oil
        assert_eq!(w.net.node_count(), 1 + 2 + 3 + 1 + 2 + 2 + 1 + 1 + 1);
        assert_eq!(w.net.name(w.coolant), "coolant");
    }

    #[test]
    fn long_run_with_thermostat_regulates_near_set_point() {
        let mut w = walls();
        let dt = 0.5;
        let speed = 3000.0 * 2.0 * PI / 60.0;
        let mut energy_in = 0.0;
        for _ in 0..12_000 {
            // 4 kW of gas heat per cylinder share at constant conditions.
            deposit_gas_heat(&mut w, 4000.0, dt);
            w.deposit_friction_heat(300.0 * dt);
            energy_in += (4000.0 + 300.0) * dt;
            w.step(dt, speed, 15.0);
        }
        let t_cool_c = w.coolant_temperature() - 273.15;
        assert!((85.0..100.0).contains(&t_cool_c), "coolant at {t_cool_c} °C");
        let opening = w.thermostat_opening();
        assert!(opening > 0.0 && opening < 0.5, "thermostat opening {opening}");
        assert!(w.oil_temperature() > w.coolant_temperature() - 30.0);
        assert!(energy_in > 0.0);
    }

    #[test]
    fn energy_balance_is_exact_over_the_run() {
        let mut w = walls();
        let dt = 0.5;
        let speed = 2500.0 * 2.0 * PI / 60.0;
        let stored0 = w.net.stored_energy();
        let mut deposited = 0.0;
        for step in 0..4000 {
            let power = 2000.0 + 1500.0 * ((step as f64) * 0.01).sin();
            deposit_gas_heat(&mut w, power, dt);
            deposited += power * dt;
            w.deposit_friction_heat(200.0 * dt);
            deposited += 200.0 * dt;
            w.step(dt, speed, 10.0);
        }
        let lhs = w.net.stored_energy() - stored0;
        let rhs = deposited - w.net.energy_to_boundaries();
        assert!((lhs - rhs).abs() < 1e-5 * deposited.abs().max(1.0), "balance error {}", lhs - rhs);
    }

    #[test]
    fn seated_valve_cools_faster_than_open_valve() {
        let run = |seated: bool| {
            let mut w = walls();
            w.set_valve_seated(1, seated);
            let node = w.valves[1];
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
}
