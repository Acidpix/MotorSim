//! Parameter metadata registry (architecture §9).
//!
//! Each adjustable parameter declares its unit, bounds, tooltip, whether it applies to the current
//! engine configuration and how a change is applied. The UI (milestone 4) is generated from this
//! registry; `sim-core` uses it to validate changes.

/// How a parameter change takes effect.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ApplyKind {
    /// At the next time step.
    Hot,
    /// At the next cycle, after background recomputation (e.g. flame tables).
    Deferred,
    /// Requires conservative remeshing of 1D pipes.
    Remesh,
    /// Requires rebuilding the engine (audio cross-fade).
    Rebuild,
}

/// Engine features used to hide parameters that do not apply.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Features {
    /// Spark ignition (false: compression ignition).
    pub spark_ignition: bool,
    /// Poppet valves present.
    pub poppet_valves: bool,
    /// Combustion model is the turbulent flame (false: Wiebe).
    pub flame_model: bool,
    /// Knock model enabled.
    pub knock_model: bool,
}

/// Metadata of one adjustable parameter.
#[derive(Debug, Clone)]
pub struct ParamSpec {
    /// Stable identifier (dotted path, same as the preset key).
    pub id: &'static str,
    /// Short label.
    pub label: &'static str,
    /// Display unit (values are stored in SI; `display_scale` converts SI → display).
    pub unit: &'static str,
    /// SI value × `display_scale` = displayed value.
    pub display_scale: f64,
    /// Minimum, SI.
    pub min: f64,
    /// Maximum, SI.
    pub max: f64,
    /// Tooltip.
    pub tooltip: &'static str,
    /// Applicability predicate.
    pub applicable: fn(&Features) -> bool,
    /// How a change is applied.
    pub apply: ApplyKind,
}

impl ParamSpec {
    /// Clamps a value to the bounds.
    pub fn clamp(&self, v: f64) -> f64 {
        v.clamp(self.min, self.max)
    }
}

fn always(_: &Features) -> bool {
    true
}
fn spark(f: &Features) -> bool {
    f.spark_ignition
}
fn valves(f: &Features) -> bool {
    f.poppet_valves
}
fn wiebe(f: &Features) -> bool {
    f.spark_ignition && !f.flame_model
}
fn flame(f: &Features) -> bool {
    f.spark_ignition && f.flame_model
}
fn knock(f: &Features) -> bool {
    f.spark_ignition && f.knock_model
}

const DEG: f64 = 180.0 / std::f64::consts::PI;

/// Parameters of the single-cylinder four-stroke spark-ignition engine (milestone 1).
pub fn single_cylinder_si() -> Vec<ParamSpec> {
    vec![
        ParamSpec { id: "operating.speed", label: "Engine speed", unit: "rpm", display_scale: 60.0 / std::f64::consts::TAU, min: 500.0 * std::f64::consts::TAU / 60.0, max: 12_000.0 * std::f64::consts::TAU / 60.0, tooltip: "Crankshaft speed held by the dynamometer.", applicable: always, apply: ApplyKind::Hot },
        ParamSpec { id: "mixture.phi", label: "Equivalence ratio", unit: "-", display_scale: 1.0, min: 0.6, max: 1.5, tooltip: "Fuel/air ratio divided by the stoichiometric ratio (1 = stoichiometric, > 1 rich).", applicable: spark, apply: ApplyKind::Hot },
        ParamSpec { id: "ignition.advance", label: "Spark advance", unit: "deg BTDC", display_scale: DEG, min: -10f64.to_radians(), max: 60f64.to_radians(), tooltip: "Crank angle before top dead centre at which the plugs fire.", applicable: spark, apply: ApplyKind::Hot },
        ParamSpec { id: "ignition.n_plugs", label: "Spark plugs per cylinder", unit: "-", display_scale: 1.0, min: 1.0, max: 4.0, tooltip: "More plugs start more flame fronts: faster combustion, less knock.", applicable: spark, apply: ApplyKind::Deferred },
        ParamSpec { id: "ignition.wiebe_duration", label: "Wiebe burn duration", unit: "deg", display_scale: DEG, min: 20f64.to_radians(), max: 120f64.to_radians(), tooltip: "0-100 % burn duration of the Wiebe law (semi-empirical).", applicable: wiebe, apply: ApplyKind::Hot },
        ParamSpec { id: "ignition.turbulence_cu", label: "Turbulence intensity factor", unit: "-", display_scale: 1.0, min: 0.1, max: 2.0, tooltip: "u' = C_u·S̄p·(ρ/ρ_IVC)^(1/3) (semi-empirical).", applicable: flame, apply: ApplyKind::Hot },
        ParamSpec { id: "mixture.octane", label: "Octane number", unit: "-", display_scale: 1.0, min: 70.0, max: 110.0, tooltip: "Fuel octane number used by the knock delay correlation (Douaud-Eyzat).", applicable: knock, apply: ApplyKind::Hot },
        ParamSpec { id: "geometry.compression_ratio", label: "Compression ratio", unit: "-", display_scale: 1.0, min: 6.0, max: 16.0, tooltip: "(V_d + V_c)/V_c.", applicable: always, apply: ApplyKind::Rebuild },
        ParamSpec { id: "valves.n_intake", label: "Intake valves", unit: "-", display_scale: 1.0, min: 1.0, max: 5.0, tooltip: "Number of intake valves per cylinder.", applicable: valves, apply: ApplyKind::Rebuild },
        ParamSpec { id: "valves.n_exhaust", label: "Exhaust valves", unit: "-", display_scale: 1.0, min: 1.0, max: 4.0, tooltip: "Number of exhaust valves per cylinder.", applicable: valves, apply: ApplyKind::Rebuild },
        ParamSpec { id: "valves.intake_opening", label: "Intake opening", unit: "deg", display_scale: DEG, min: 0.0, max: 720f64.to_radians(), tooltip: "Crank angle (0 = firing TDC) at which the intake cam event starts.", applicable: valves, apply: ApplyKind::Hot },
        ParamSpec { id: "valves.exhaust_opening", label: "Exhaust opening", unit: "deg", display_scale: DEG, min: 0.0, max: 720f64.to_radians(), tooltip: "Crank angle (0 = firing TDC) at which the exhaust cam event starts.", applicable: valves, apply: ApplyKind::Hot },
        ParamSpec { id: "ambient.temperature", label: "Ambient temperature", unit: "°C", display_scale: 1.0, min: 233.15, max: 323.15, tooltip: "Air temperature (intake and cooling).", applicable: always, apply: ApplyKind::Hot },
        ParamSpec { id: "thermal.acceleration", label: "Thermal acceleration", unit: "×", display_scale: 1.0, min: 1.0, max: 1000.0, tooltip: "Divides wall heat capacities to warm up faster. Transient is non-physical when > 1; steady state is exact.", applicable: always, apply: ApplyKind::Hot },
    ]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn registry_is_consistent() {
        let r = single_cylinder_si();
        let mut ids: Vec<_> = r.iter().map(|p| p.id).collect();
        ids.sort();
        ids.dedup();
        assert_eq!(ids.len(), r.len(), "duplicate ids");
        for p in &r {
            assert!(p.min < p.max, "{}", p.id);
            assert!(!p.tooltip.is_empty());
        }
        let diesel = Features { spark_ignition: false, poppet_valves: true, ..Default::default() };
        assert!(!r.iter().find(|p| p.id == "ignition.n_plugs").map(|p| (p.applicable)(&diesel)).unwrap());
    }
}
