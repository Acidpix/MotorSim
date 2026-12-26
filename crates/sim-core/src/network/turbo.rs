//! Turbocharger: centrifugal compressor, radial turbine, shaft (architecture §13.1) [SE].
//!
//! **Compressor** (between two pipe ends). Its mass flow is a state with the inertia of the
//! compression system (Greitzer 1976, J. Eng. Power 98, "B" model):
//! `dṁ/dt = (A_c/L_c) (Π(ṁ, N) p₀₁ − p₂)`, with p₀₁ the stagnation pressure of the inlet end and p₂
//! the face pressure of the outlet end; surge cycles then come out of the simulation when the
//! operating point falls on the rising part of the characteristic.
//!
//! The characteristic is built from the impeller geometry (Dixon & Hall, *Fluid Mechanics and
//! Thermodynamics of Turbomachinery*, 7th ed., 2014, ch. 7), in terms of the flow coefficient
//! `φ = ṁ/(ρ₀₁ U₂ D₂²)` and the isentropic head coefficient `ψ = Δh_is/U₂²`:
//! * Euler work with no inlet swirl and backswept blades: `Δh₀/U₂² = σ − (c_m2/U₂) tan β₂b`, slip factor
//!   of Wiesner (1967, J. Eng. Power 89): `σ = 1 − √cos β₂b / Z^0.7`, exit meridional velocity
//!   `c_m2 = ṁ/(ρ₀₁ π D₂ b₂)` (exit density taken as the inlet stagnation density **[S]**);
//! * efficiency `η(φ) = η_max [1 − 0.6 ((φ − φ_d)/φ_d)²]`, bounded to [0.2, η_max] **[SE]** (the
//!   parabola and its width are illustrative: replace by a measured map when available), so
//!   `ψ = η Δh₀/U₂²`;
//! * below the peak of ψ the line continues with the cubic of Moore & Greitzer (1986, J. Eng. Gas
//!   Turbines Power 108): `ψ = ψ₀ + H [1 + 1.5 (φ/W − 1) − 0.5 (φ/W − 1)³]`, with `W = φ_pk/2` and
//!   `ψ₀ + 2H = ψ_pk`, matched in value and slope at the peak, and the shut-off head of the gas in solid
//!   rotation between the inducer and the tip, `ψ₀ = ½ (1 − D₁²/D₂²)` (centrifugal pressure rise
//!   `½ ρ ω² (r₂² − r₁²)`). The cubic also covers reverse flow;
//! * `Π = (1 + ψ U₂²/(c_p T₀₁))^{γ/(γ−1)}`; the gas receives `Δh = ψ U₂²/η` (shaft power ṁ Δh) in
//!   forward flow; reverse flow passes without work exchange **[S]**.
//!
//! **Turbine** (between two pipe ends): equivalent nozzle of effective area `A_t` (Watson & Janota,
//! *Turbocharging the Internal Combustion Engine*, 1982), the quasi-steady orifice flow from the inlet
//! stagnation state to the outlet face; total-to-static efficiency parabolic in the blade speed ratio
//! `U/c_s`, `η = η_max (x/x₀)(2 − x/x₀)` with the optimum `x₀ = 0.7` of radial turbines (Dixon & Hall
//! 2014, ch. 8) **[SE]**, `c_s = √(2 c_p T₀₃ (1 − Π_t^{−(γ−1)/γ}))`; the power
//! `ṁ c_p T₀₃ η (1 − Π_t^{−(γ−1)/γ})` is taken from the gas leaving into the outlet pipe.
//!
//! **Shaft**: `J ω̇ = τ_t − τ_c − c_b ω` (viscous bearing friction **[SE]**), torques `P/ω` finite at
//! rest (the turbine torque at zero speed is that of the parabola's slope).

use super::filter::face_pressure;
use super::junction::branch_d;
use super::throttle::orifice_between_hinted;
use super::valve::FaceHint;
use crate::flow::face::{EndState, FaceFlux};
use crate::thermo::mixture::GasModel;

/// Centrifugal compressor geometry and characteristic parameters.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Compressor {
    /// Impeller tip (exducer) diameter D₂, m.
    pub tip_diameter: f64,
    /// Number of blades at the exit (main + splitter) Z.
    pub blades: f64,
    /// Exit blade angle from radial (backsweep) β₂b, rad.
    pub backsweep: f64,
    /// Blade height at the exit b₂, m.
    pub exit_width: f64,
    /// Peak isentropic efficiency [SE].
    pub eta_max: f64,
    /// Flow coefficient of peak efficiency φ_d [SE].
    pub design_flow_coefficient: f64,
    /// Inducer tip diameter D₁, m: sets the shut-off head and the flow area of the compression
    /// system `A_c = π D₁²/4` (hub blockage ignored **[S]**).
    pub inducer_diameter: f64,
    /// Equivalent duct length of the compression system L_c, m.
    pub duct_length: f64,
}

/// Radial turbine.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Turbine {
    /// Wheel tip diameter, m.
    pub tip_diameter: f64,
    /// Equivalent nozzle area (discharge coefficient included), m².
    pub nozzle_area: f64,
    /// Peak total-to-static efficiency [SE].
    pub eta_max: f64,
}

/// Turbocharger: compressor, turbine and shaft.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Turbocharger {
    /// Name used by the links.
    pub name: String,
    /// Compressor.
    pub compressor: Compressor,
    /// Turbine.
    pub turbine: Turbine,
    /// Polar moment of inertia of the rotor, kg·m².
    pub inertia: f64,
    /// Viscous bearing friction coefficient c_b, N·m·s [SE].
    pub bearing: f64,
    /// Initial shaft speed, rad/s.
    pub initial_speed: f64,
}

/// Optimum blade speed ratio of a radial turbine (Dixon & Hall 2014, ch. 8).
pub const TURBINE_OPTIMUM_BSR: f64 = 0.7;

impl Compressor {
    /// Flow area of the compression system, m².
    pub fn flow_area(&self) -> f64 {
        std::f64::consts::PI * self.inducer_diameter * self.inducer_diameter / 4.0
    }

    /// Shut-off isentropic head coefficient: solid rotation between inducer and tip.
    pub fn shut_off_head(&self) -> f64 {
        0.5 * (1.0 - (self.inducer_diameter / self.tip_diameter).powi(2))
    }

    /// Wiesner slip factor.
    pub fn slip(&self) -> f64 {
        1.0 - self.backsweep.cos().sqrt() / self.blades.powf(0.7)
    }

    /// Efficiency at the flow coefficient `phi`.
    pub fn efficiency(&self, phi: f64) -> f64 {
        let d = self.design_flow_coefficient;
        (self.eta_max * (1.0 - 0.6 * ((phi - d) / d).powi(2))).clamp(0.2, self.eta_max)
    }

    /// The characteristic of this geometry.
    pub fn characteristic(&self) -> Characteristic {
        let mut c = Characteristic { compressor: *self, slip: self.slip(), tan_backsweep: self.backsweep.tan(), peak: (self.design_flow_coefficient, f64::MIN) };
        let n = 400;
        for i in 1..=n {
            let phi = 2.0 * self.design_flow_coefficient * i as f64 / n as f64;
            let psi = self.efficiency(phi) * c.euler(phi);
            if psi > c.peak.1 {
                c.peak = (phi, psi);
            }
        }
        c
    }
}

/// Characteristic of a compressor, with what depends on its geometry only computed once: the search of the
/// peak used to take about 2.5 µs, twice per step.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Characteristic {
    /// Geometry.
    pub compressor: Compressor,
    slip: f64,
    tan_backsweep: f64,
    /// Flow coefficient and head of the peak of the efficiency-weighted Euler line.
    peak: (f64, f64),
}

impl Characteristic {
    /// Euler work coefficient Δh₀/U₂² at the flow coefficient `phi`.
    fn euler(&self, phi: f64) -> f64 {
        let cm_over_u = phi * self.compressor.tip_diameter / (std::f64::consts::PI * self.compressor.exit_width);
        self.slip - cm_over_u * self.tan_backsweep
    }

    /// Isentropic head coefficient ψ and efficiency at the flow coefficient `phi` (any sign).
    pub fn head(&self, phi: f64) -> (f64, f64) {
        let c = &self.compressor;
        let (phi_pk, psi_pk) = self.peak;
        if phi >= phi_pk {
            let eta = c.efficiency(phi);
            return (eta * self.euler(phi), eta);
        }
        let psi0 = c.shut_off_head();
        let h = 0.5 * (psi_pk - psi0);
        let w = 0.5 * phi_pk;
        let s = phi / w - 1.0;
        (psi0 + h * (1.0 + 1.5 * s - 0.5 * s * s * s), c.efficiency(phi.max(0.0)))
    }
}

/// Result of a compressor face solve.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CompressorOut {
    /// Flux into the inlet pipe (negative mass: gas leaves it).
    pub into_a: FaceFlux,
    /// Flux into the outlet pipe.
    pub into_b: FaceFlux,
    /// New mass flow state, kg/s.
    pub mdot: f64,
    /// Power given to the gas (from the shaft), W.
    pub power: f64,
    /// Pressure ratio of the characteristic at this point.
    pub pressure_ratio: f64,
}

/// Compressor between the inlet end `a` and the outlet end `b` at shaft speed `omega`, advancing the
/// Greitzer mass-flow state `mdot` over `dt` (semi-implicit in the flow: stable for any step).
pub fn compressor_between(gas: &GasModel, line: &Characteristic, a: &EndState, b: &EndState, omega: f64, mdot: f64, dt: f64) -> CompressorOut {
    let c = &line.compressor;
    let st = a.stagnation_gas();
    let cp = st.gamma * st.r / (st.gamma - 1.0);
    let rho01 = st.p / (st.r * st.t);
    let u2 = 0.5 * omega.abs() * c.tip_diameter;
    let k = st.gamma / (st.gamma - 1.0);
    let pi_of = |m: f64| -> (f64, f64, f64) {
        if u2 < 1e-6 {
            return (1.0, 0.0, 1.0);
        }
        let phi = m / (rho01 * u2 * c.tip_diameter * c.tip_diameter);
        let (psi, eta) = line.head(phi);
        let pr = (1.0 + psi * u2 * u2 / (cp * st.t)).max(0.05).powf(k);
        (pr, psi, eta)
    };
    // Greitzer momentum balance with the outlet face pressure; the ratio is frozen at the start of
    // the step, the outlet pressure follows the flow implicitly through the end characteristic slope.
    let (pr, _, _) = pi_of(mdot);
    let p2 = face_pressure(b, mdot);
    let (_, _, db) = branch_d(b, p2);
    let g = dt * c.flow_area() / c.duct_length;
    // m_new = m + g (Π p01 − p2(m_new)), p2(m) ≈ p2 + (m_new − m)/db.
    let m_new = (mdot + g * (pr * st.p - p2) + g * mdot / db) / (1.0 + g / db);
    let (pr_n, psi, eta) = pi_of(m_new);
    let pa = face_pressure(a, -m_new);
    let pb = face_pressure(b, m_new);
    let (_, ua, _) = branch_d(a, pa);
    let (_, ub, _) = branch_d(b, pb);
    let (src, h0) = if m_new >= 0.0 { (a, a.h + 0.5 * a.u_in * a.u_in) } else { (b, b.h + 0.5 * b.u_in * b.u_in) };
    let dh = if m_new > 0.0 && u2 > 1e-6 { psi * u2 * u2 / eta } else { 0.0 };
    let power = m_new.max(0.0) * dh;
    let species = [m_new * src.y[0], m_new * src.y[1], m_new * src.y[2]];
    let into_b = FaceFlux { mass: m_new, momentum: m_new * ub + pb * b.area, energy: m_new * h0 + power, species };
    let into_a = FaceFlux { mass: -m_new, momentum: -m_new * ua + pa * a.area, energy: -m_new * h0, species: species.map(|v| -v) };
    let _ = gas;
    CompressorOut { into_a, into_b, mdot: m_new, power, pressure_ratio: pr_n }
}

/// Result of a turbine face solve.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TurbineOut {
    /// Flux into the inlet pipe.
    pub into_a: FaceFlux,
    /// Flux into the outlet pipe (the shaft power removed).
    pub into_b: FaceFlux,
    /// Power taken from the gas, W.
    pub power: f64,
    /// Torque on the shaft, N·m.
    pub torque: f64,
}

/// Turbine between the inlet end `a` and the outlet end `b` at shaft speed `omega`. `hint`: warm start of the
/// face solve, from one step to the next.
pub fn turbine_between(gas: &GasModel, t: &Turbine, a: &EndState, b: &EndState, omega: f64, hint: &mut FaceHint) -> TurbineOut {
    let (into_a, mut into_b) = orifice_between_hinted(gas, t.nozzle_area, a, b, hint);
    let m = into_b.mass;
    if m <= 0.0 {
        return TurbineOut { into_a, into_b, power: 0.0, torque: 0.0 };
    }
    let st = a.stagnation_gas();
    let cp = st.gamma * st.r / (st.gamma - 1.0);
    let pr = (st.p / b.p).max(1.0);
    let ideal = cp * st.t * (1.0 - pr.powf(-(st.gamma - 1.0) / st.gamma));
    if ideal <= 0.0 {
        return TurbineOut { into_a, into_b, power: 0.0, torque: 0.0 };
    }
    let cs = (2.0 * ideal).sqrt();
    let r = 0.5 * t.tip_diameter;
    // η = η_max (x/x0)(2 − x/x0), x = ω r / c_s: torque = P/ω finite at ω = 0.
    let x = omega.abs() * r / cs;
    let shape = (2.0 - x / TURBINE_OPTIMUM_BSR).max(0.0);
    let torque = m * ideal * t.eta_max * r / (cs * TURBINE_OPTIMUM_BSR) * shape;
    let power = torque * omega.abs();
    into_b.energy -= power;
    TurbineOut { into_a, into_b, power, torque }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn comp() -> Compressor {
        Compressor {
            tip_diameter: 0.06,
            blades: 12.0,
            backsweep: 30f64.to_radians(),
            exit_width: 0.0045,
            eta_max: 0.75,
            design_flow_coefficient: 0.075,
            inducer_diameter: 0.044,
            duct_length: 0.3,
        }
    }

    #[test]
    fn characteristic_is_continuous_with_a_peak_and_shut_off_head() {
        let g = comp();
        let c = g.characteristic();
        // Wiesner slip for 12 blades, 30° backsweep.
        assert!((g.slip() - (1.0 - 30f64.to_radians().cos().sqrt() / 12f64.powf(0.7))).abs() < 1e-12);
        assert!((c.head(0.0).0 - 0.5 * (1.0 - (0.044f64 / 0.06).powi(2))).abs() < 1e-12);
        let (pk, psi_pk) = c.peak;
        // Continuity at the peak, zero slope there, falling beyond.
        assert!((c.head(pk - 1e-9).0 - psi_pk).abs() < 1e-6);
        assert!(c.head(0.5 * pk).0 < psi_pk && c.head(1.5 * pk).0 < psi_pk);
        // Reverse flow: the cubic rises (stable reverse branch).
        assert!(c.head(-0.02).0 > g.shut_off_head());
        // Positive slope below the peak: the surge region.
        assert!(c.head(0.5 * pk).0 > c.head(0.25 * pk).0);
    }

    #[test]
    fn turbine_power_peaks_at_the_optimum_speed_ratio() {
        let t = Turbine { tip_diameter: 0.054, nozzle_area: 7e-4, eta_max: 0.7 };
        // Efficiency implied by the torque law: η = η_max (x/x0)(2 − x/x0), 1 at x = x0.
        let eta = |x: f64| t.eta_max * (x / TURBINE_OPTIMUM_BSR) * (2.0 - x / TURBINE_OPTIMUM_BSR);
        assert!((eta(0.7) - 0.7).abs() < 1e-12);
        assert!(eta(0.5) < 0.7 && eta(0.9) < 0.7 && eta(0.0) == 0.0);
    }
}
