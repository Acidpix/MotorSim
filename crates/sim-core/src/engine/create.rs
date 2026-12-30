//! A new engine from its main choices (architecture §37.4): a reference engine of the wanted cycle is resized to
//! the bore and stroke, then given its cylinders, cooling and turbocharger.
//!
//! The resize is the classical similarity of engines at the same mean piston speed **[S]**: transverse sizes
//! follow the bore, pipe lengths and times follow the stroke, volumes and masses follow the displacement.

use super::config::{Arrangement, EngineConfig};
use super::conversion;
use super::ducts::DuctLink;
use crate::ecu::{EcuConfig, LoadAxis};
use crate::thermal::engine_walls::{AirCooling, Blower, Cooling};
use crate::units::{Length, Mass};
use std::f64::consts::TAU;

const RPM: f64 = TAU / 60.0;
/// Bore accepted, m (as in the settings).
pub const BORE_RANGE: (f64, f64) = (40e-3, 140e-3);
/// Stroke accepted, m.
pub const STROKE_RANGE: (f64, f64) = (30e-3, 140e-3);

/// Working cycle of a new engine.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Cycle {
    /// Four-stroke, spark ignition.
    Petrol,
    /// Four-stroke, compression ignition.
    Diesel,
    /// Two-stroke, spark ignition.
    TwoStroke,
}

/// Main choices of a new engine.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct NewEngine {
    /// Working cycle.
    pub cycle: Cycle,
    /// Number of cylinders.
    pub cylinders: usize,
    /// Their arrangement (inline when the number is odd).
    pub arrangement: Arrangement,
    /// Bore, m.
    pub bore: f64,
    /// Stroke, m.
    pub stroke: f64,
    /// Turbocharged (four-stroke only).
    pub turbo: bool,
    /// Air-cooled with a blower, otherwise liquid-cooled.
    pub air_cooled: bool,
}

impl Default for NewEngine {
    fn default() -> Self {
        NewEngine { cycle: Cycle::Petrol, cylinders: 4, arrangement: Arrangement::Inline, bore: 86e-3, stroke: 86e-3, turbo: false, air_cooled: false }
    }
}

impl NewEngine {
    /// Total displacement, m³.
    pub fn displacement(&self) -> f64 {
        std::f64::consts::FRAC_PI_4 * self.bore * self.bore * self.stroke * self.cylinders as f64
    }

    /// Reference engine: its text. A shipped engine of the same architecture is taken when there is one, its
    /// manifolds and idle already set.
    fn base(&self) -> &'static str {
        macro_rules! preset {
            ($n:literal) => {
                include_str!(concat!("../../../../presets/", $n, ".toml"))
            };
        }
        match (self.cycle, self.turbo) {
            (Cycle::TwoStroke, _) => preset!("single_cylinder_2t_125_gp"),
            // The turbocharged diesel starts from the petrol turbo engine, then changes fuel.
            (_, true) => preset!("inline4_4t_si_turbo"),
            (Cycle::Diesel, false) => preset!("single_cylinder_4t_diesel"),
            (Cycle::Petrol, false) => match (self.arrangement, self.cylinders) {
                (Arrangement::Inline, 2) => preset!("inline2_4t_si"),
                (Arrangement::Inline, 3) => preset!("inline3_4t_si"),
                (Arrangement::Inline, 6) => preset!("inline6_4t_si"),
                (Arrangement::V { .. }, 2) => preset!("v2_4t_si"),
                (Arrangement::V { .. }, 6) => preset!("v6_4t_si"),
                (Arrangement::V { .. }, 8) => preset!("v8_4t_si"),
                (Arrangement::V { .. }, 12) => preset!("v12_4t_si"),
                (Arrangement::Flat, 2) => preset!("flat2_4t_si"),
                (Arrangement::Flat, 4) => preset!("flat4_4t_si"),
                _ => preset!("inline4_4t_si"),
            },
        }
    }

    /// The engine, named `name`, or why these choices do not go together.
    pub fn build(&self, name: &str) -> Result<EngineConfig, String> {
        let mut cfg = EngineConfig::from_toml(self.base()).map_err(|e| e.to_string())?;
        let petrol_turbo_base = self.turbo && self.cycle != Cycle::TwoStroke;
        if petrol_turbo_base && self.cycle == Cycle::Diesel {
            let diesel = crate::thermo::mixture::FuelSpec::KEYS.iter().position(|k| *k == "ndodecane").unwrap_or(0);
            conversion::set_fuel(&mut cfg, diesel)?;
        }
        resize(&mut cfg, self.bore, self.stroke)?;
        conversion::set_cylinders(&mut cfg, self.cylinders, self.arrangement)?;
        // Few cylinders cut out of a larger engine: flywheel and starter of the single-cylinder preset at least,
        // for the size of one cylinder.
        let one = cfg.kin.displacement() / 0.4996e-3;
        cfg.crank.j0 = cfg.crank.j0.max(0.06 * one);
        cfg.starter.stall_torque = cfg.starter.stall_torque.max((60.0 * one).min(400.0));
        // Few large cylinders do not turn over compression without a decompressor; more of them help one another.
        if one > 1.2 && self.cylinders <= 2 && self.cycle != Cycle::Diesel {
            cfg.decompressor.enabled = true;
        }
        if self.air_cooled {
            let mut air = AirCooling::typical();
            air.fin_count_head = 16;
            air.fin_count_barrel = 12;
            air.fin_height = 0.040 * self.bore / 86e-3;
            // An engine-driven blower: the new engine also cools on a test bench [S].
            air.blower = Some(Blower { air_speed_at_ref: 30.0, ref_speed: 3000.0 * RPM });
            cfg.cooling.cooling = Cooling::Air(air);
            cfg.cooling.fan = None;
        }
        cfg.name = name.into();
        Ok(cfg)
    }
}

/// Gives `cfg` another bore and stroke, everything else following.
fn resize(cfg: &mut EngineConfig, bore: f64, stroke: f64) -> Result<(), String> {
    let old = cfg.kin;
    let kb = bore / old.bore.si();
    let ks = stroke / old.stroke.si();
    if (kb - 1.0).abs() < 1e-9 && (ks - 1.0).abs() < 1e-9 {
        return Ok(());
    }
    let kv = kb * kb * ks;
    let scale = |l: Length, k: f64| Length::new(l.si() * k);
    cfg.kin = crate::kinematics::SliderCrank::new(Length::new(bore), Length::new(stroke), scale(old.rod_length, ks), scale(old.pin_offset, ks), old.compression_ratio)
        .map_err(|e| e.to_string())?;

    // Chamber and head: the same shape at the new bore.
    cfg.chamber.bore = cfg.kin.bore;
    use crate::head::chamber::{PistonCrown, RoofShape};
    cfg.chamber.crown = match cfg.chamber.crown {
        PistonCrown::Flat => PistonCrown::Flat,
        PistonCrown::Bowl { diameter, depth } => PistonCrown::Bowl { diameter: scale(diameter, kb), depth: scale(depth, ks) },
        PistonCrown::Dome { height } => PistonCrown::Dome { height: scale(height, kb) },
    };
    // A short stroke leaves too little clearance volume under a steep roof: flatter until it holds.
    if let RoofShape::PentRoof { intake_angle, exhaust_angle } = cfg.chamber.roof {
        let mut k = 1.0;
        while cfg.chamber.gap_for_volume(cfg.kin.clearance_volume()).is_none_or(|g| g <= 0.5e-3) {
            k -= 0.1;
            if k <= 0.05 {
                cfg.chamber.roof = RoofShape::Flat;
                break;
            }
            cfg.chamber.roof = RoofShape::PentRoof { intake_angle: intake_angle * k, exhaust_angle: exhaust_angle * k };
        }
    }
    cfg.layout.bore = cfg.kin.bore;
    cfg.layout.plug_hole_diameter = scale(cfg.layout.plug_hole_diameter, kb.min(1.2));
    cfg.min_bridge = scale(cfg.min_bridge, kb);
    for v in &mut cfg.layout.valves {
        for l in [&mut v.head_diameter, &mut v.seat_width, &mut v.stem_diameter, &mut v.x, &mut v.y] {
            *l = scale(*l, kb);
        }
        v.mass = Mass::new(v.mass.si() * kb.powi(3));
    }
    for p in &mut cfg.layout.plugs {
        p.x = scale(p.x, kb);
        p.y = scale(p.y, kb);
        p.protrusion = scale(p.protrusion, kb.min(1.0));
    }
    if let Some(inj) = &mut cfg.layout.injector {
        inj.x = scale(inj.x, kb);
        inj.y = scale(inj.y, kb);
    }
    for law in [&mut cfg.intake_law, &mut cfg.exhaust_law] {
        law.max_lift = scale(law.max_lift, kb);
        law.ramp_height = scale(law.ramp_height, kb);
        law.lash = scale(law.lash, kb);
    }
    if !cfg.layout.valves.is_empty() {
        cfg.layout.validate(cfg.min_bridge).map_err(|e| e.to_string())?;
    }
    // The scaled injector stays if it still validates, otherwise it is placed again.
    cfg.fit_injector();

    // Speeds at the same mean piston speed.
    let speed = |w: f64| w / ks;
    if cfg.rev_limit.is_finite() {
        cfg.rev_limit = speed(cfg.rev_limit).clamp(2500.0 * RPM, 16_000.0 * RPM);
    }
    cfg.advance_full_speed = speed(cfg.advance_full_speed).max(cfg.advance_start_speed);

    cfg.crank.j0 *= kv;
    cfg.crank.m_alt *= kv;
    cfg.starter.stall_torque = (cfg.starter.stall_torque * kv).clamp(10.0, 400.0);

    // Same mass per cycle over the same crank angle.
    cfg.fuel_system.injector.static_flow *= kv / ks;
    if let Some(q) = &mut cfg.fuel_system.quantity {
        q.full_load *= kv;
        q.rated_speed = speed(q.rated_speed);
        q.high_idle_speed = speed(q.high_idle_speed);
    }

    if let Some(ts) = &mut cfg.two_stroke {
        for p in &mut ts.ports {
            p.width *= kb;
            p.height *= ks;
            p.open_at *= ks;
            p.r_lead *= kb.min(ks);
            p.r_trail *= kb.min(ks);
        }
        ts.crankcase.v_min *= kv;
        if let Some(r) = &mut ts.reed {
            r.width *= kb;
            r.length *= kb;
            r.thickness *= kb;
            r.port_area *= kb * kb;
        }
        if let Some(v) = &mut ts.power_valve {
            v.max_drop *= ks;
            v.from_speed = speed(v.from_speed);
            v.to_speed = speed(v.to_speed);
        }
    }

    if let Some(d) = &mut cfg.ducts {
        scale_ducts(d, kb, ks);
    }
    // Jets of a carburettor follow its venturi, the idle circuit and the pump the displacement [S].
    if let crate::fuel::FuelSystemKind::Carburettor(list) = &mut cfg.fuel_system.kind {
        for k in list {
            k.main_jet *= kb;
            for d in [&mut k.idle_jet, &mut k.idle_screw, &mut k.progression.1] {
                *d *= kv.sqrt();
            }
            k.pump_volume *= kv;
        }
    }

    if crate::ecu::has_ignition(cfg) {
        let axis = if cfg.ecu.load_axis == LoadAxis::Throttle { LoadAxis::Throttle } else { LoadAxis::Pressure };
        let enabled = cfg.ecu.enabled;
        let sensor_pipes = std::mem::take(&mut cfg.ecu.sensor_pipes);
        cfg.ecu = EcuConfig::estimate(cfg, axis);
        cfg.ecu.enabled = enabled;
        cfg.ecu.sensor_pipes = sensor_pipes;
    }
    Ok(())
}

/// Ducts of an engine for another one whose bore is `kb` times and stroke `ks` times theirs: sections follow the
/// bore, lengths the stroke, volumes the displacement.
pub(super) fn scale_ducts(d: &mut super::ducts::DuctSystem, kb: f64, ks: f64) {
    let kv = kb * kb * ks;
    // Bounded: very short or very long pipes leave what the references were checked on.
    let kl = ks.clamp(0.6, 1.6);
    for p in &mut d.pipes {
        p.length *= kl;
        // At least four cells in the shortened pipes.
        p.dx = p.dx.min(p.length / 4.0);
        p.d_left *= kb;
        p.d_right *= kb;
    }
    for v in &mut d.volumes {
        v.volume *= kv;
        v.heat_conductance *= kb * kb;
    }
    for f in &mut d.perforates {
        f.range = (f.range.0 * kl, f.range.1 * kl);
    }
    for l in &mut d.links {
        match l {
            DuctLink::Throttle { bore, shaft_diameter, .. } => {
                *bore *= kb;
                *shaft_diameter *= kb;
            }
            DuctLink::Orifice { diameter, .. } | DuctLink::Valve { diameter, .. } => *diameter *= kb,
            DuctLink::Filter { filter, .. } => {
                filter.area *= kb * kb;
                filter.rated_flow *= kb * kb;
            }
            _ => {}
        }
    }
    // Similar turbocharger at the same tip speeds, for a flow that follows the piston area.
    for t in &mut d.turbos {
        t.compressor.tip_diameter *= kb;
        t.compressor.exit_width *= kb;
        t.compressor.inducer_diameter *= kb;
        t.turbine.tip_diameter *= kb;
        t.turbine.nozzle_area *= kb * kb;
        t.inertia *= kb.powi(5);
        t.bearing *= kb.powi(4);
        t.initial_speed /= kb;
    }
}
