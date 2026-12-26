//! Large-scale motion and turbulence of the cylinder charge, zero-dimensional (architecture §38).
//!
//! Four quantities per unit mass of charge follow the whole cycle, one cascade:
//! intake jets → swirl, tumble and disordered mean motion → turbulence → heat.
//!
//! - **Swirl**: solid-body rotation about the cylinder axis, specific angular momentum `j`. Kept by the
//!   compression, spun up in a piston bowl (smaller radius of gyration), slowed by wall friction.
//! - **Tumble**: one Taylor–Green cell `ψ = A sin(πx/B) sin(πz/H)` filling the bore `B` and the mean
//!   chamber height `H = V/(πB²/4)` **[S]** (the vortex shape used by the 0D tumble models that follow
//!   Fogla et al. 2017). Integrals of the cell, exact:
//!   circulation `Γ = 4A (B/H + H/B)`, angular momentum `8A/π²`, energy `E = A²π²/8 (1/B² + 1/H²)`,
//!   and the shear production with an eddy viscosity `ν_t`: `dE/dt = −2π² ν_t (1/B² + 1/H²) E`.
//!   Without friction the circulation is kept (Kelvin), so the vortex spins up as the piston rises; the
//!   `1/H²` of the decay then breaks it down into turbulence near TDC, without a fitted decay function.
//! - **Disordered mean motion** `K`: the kinetic energy of the jets that is in neither vortex. Production of
//!   turbulence `0.3307 c_β K √k / L_g`, `c_β = 1.5`, `L_g = min(H, B/2)` (Poulos and Heywood 1983,
//!   SAE 830334; same coefficients in the theses that use the model).
//! - **Turbulence** `k = 3/2 u′²`: production by the three above and by wall friction, amplification by
//!   compression `+2/3 k d ln ρ/dt` (dilatation term of the k–ε model), dissipation
//!   `ε = u′³/l_T` (Tennekes and Lumley 1972) with the integral scale of the flame model,
//!   `l_T = 0.2 min(H, B/2)` ([`integral_scale`]): the same `ε` as in its Taylor microscale. Eddy viscosity
//!   `ν_t = C_μ k²/ε`, `C_μ = 0.09` (Launder and Spalding 1974).
//!
//! The jets enter at the speed that the mass flow has in the effective valve area (vena contracta). The
//! share of their momentum that turns the charge is a property of the ports: the flow-bench coefficients
//! `C = 2 T/(ṁ v B)`, `T` the torque of the charge on the rig, given at `L/D = 0.25` and proportional to
//! `L/D` below **[S]** (tumble is weak at low lift: El-Adawy et al. 2017). The tumble part of the momentum
//! goes towards the exhaust side; passing beside the cylinder axis it also makes swirl, so a closed or
//! late intake valve gives swirl by itself **[SE]**.
//!
//! **Direct injection**: the fuel leaves the nozzle at `√(2 Δp/ρ_liquid)` (Bernoulli) and gives all its kinetic
//! energy to the disordered motion of the charge **[S]** (upper bound: a part is lost in the wakes of the
//! droplets). The sprays of the injector are taken as balanced: no swirl, no tumble. Early injection dies out
//! before the spark; injection near TDC (diesel) feeds the turbulence that mixes the fuel.
//!
//! Simplifications **[S]**: no squish production, no displacement of the flame by
//! the mean flow; the work of spinning the vortices up (some 10 J/kg) is not taken from the gas energy.

use crate::combustion::entrainment::integral_scale;
use std::f64::consts::PI;

/// `C_μ` of the k–ε model.
const C_MU: f64 = 0.09;
/// Production coefficient of the disordered motion, `0.3307 c_β`.
const C_CASCADE: f64 = 0.3307 * 1.5;
/// Residual turbulence that starts the cascade, m²/s².
const K_MIN: f64 = 1e-4;
/// Lowest turbulence intensity over the mean piston speed, stirred by the piston itself **[S]**. Below the
/// measured range (0.3–0.6 near TDC); it only acts on a charge that did not enter through the valves, as in
/// the first cycle after a start.
const FLOOR: f64 = 0.2;
/// Lift over head diameter at which the port coefficients are given.
pub const REFERENCE_LIFT: f64 = 0.25;

/// Charge-motion model and port coefficients.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ChargeMotionConfig {
    /// `true`: this model gives the turbulence of the combustion. `false`: algebraic correlation
    /// `u′ = C_u S̄_p (ρ_u/ρ_IVC)^⅓`, blind to the ports.
    pub enabled: bool,
    /// Tumble coefficient of the intake ports at `L/D = 0.25`.
    pub tumble: f64,
    /// Swirl coefficient of the intake ports at `L/D = 0.25` (helical or tangential ports), in addition to the
    /// swirl made by unequal intake valves.
    pub swirl: f64,
}

/// Chamber shape seen by the motion.
#[derive(Debug, Clone, Copy)]
pub struct ChamberShape {
    /// Bore, m.
    pub bore: f64,
    /// Bowl in the piston: diameter and volume, SI (zero without a bowl).
    pub bowl: (f64, f64),
}

/// Gas, or fuel injected into the cylinder, entering during one step.
#[derive(Debug, Clone, Copy, Default)]
pub struct Inflow {
    /// Entered mass, kg.
    pub mass: f64,
    /// Jet speed, m/s.
    pub speed: f64,
    /// Tumble and swirl torque over `mass flow · speed`, m.
    pub tumble_arm: f64,
    /// See `tumble_arm`.
    pub swirl_arm: f64,
}

/// Motion of the charge of one cylinder, per unit mass.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct ChargeMotion {
    /// Specific angular momentum about the cylinder axis, m²/s.
    pub swirl: f64,
    /// Circulation of the tumble cell `Γ`, m²/s.
    pub tumble: f64,
    /// Energy of the disordered mean motion, m²/s².
    pub mean: f64,
    /// Turbulent kinetic energy, m²/s².
    pub k: f64,
    /// Mass and volume at the end of the last step (0 before the first).
    last: (f64, f64),
}

impl ChamberShape {
    /// Mean chamber height, m.
    pub fn height(&self, v: f64) -> f64 {
        v / (0.25 * PI * self.bore * self.bore)
    }

    /// Specific moment of inertia about the cylinder axis, m².
    fn swirl_inertia(&self, v: f64) -> f64 {
        let (d, vb) = self.bowl;
        let vb = vb.min(v);
        ((v - vb) * self.bore * self.bore + vb * d * d) / (8.0 * v)
    }

    /// Cell stream function amplitude over circulation, and cell energy over circulation squared.
    fn cell(&self, h: f64) -> (f64, f64) {
        let b = self.bore;
        let a = 0.25 / (b / h + h / b);
        (a, a * a * PI * PI / 8.0 * (1.0 / (b * b) + 1.0 / (h * h)))
    }
}

impl ChargeMotion {
    /// Charge at the start of a simulation at mean piston speed `sp`: turbulence of the end of an intake stroke,
    /// `u′ = S̄_p` **[S]** (replaced by the first real intake stroke).
    pub fn initial(sp: f64) -> Self {
        Self { k: (1.5 * sp * sp).max(K_MIN), ..Self::default() }
    }

    /// Turbulence intensity of the mean charge, m/s.
    pub fn u_prime(&self) -> f64 {
        (2.0 / 3.0 * self.k).sqrt()
    }

    /// Turbulence intensity of the unburned gas of density `rho_u`: rapid distortion of the mean turbulence
    /// by the compression that the burned gas makes.
    pub fn u_prime_unburned(&self, rho_u: f64, m: f64, v: f64) -> f64 {
        self.u_prime() * (rho_u * v / m).cbrt()
    }

    /// Angular speed of the swirl, rad/s.
    pub fn swirl_speed(&self, shape: &ChamberShape, v: f64) -> f64 {
        self.swirl / shape.swirl_inertia(v)
    }

    /// Angular speed of the solid cylinder of gas with the angular momentum of the tumble, rad/s (the usual
    /// definition of the tumble ratio, once divided by the crank speed).
    pub fn tumble_speed(&self, shape: &ChamberShape, v: f64) -> f64 {
        let h = shape.height(v);
        let j = 8.0 / (PI * PI) * shape.cell(h).0 * self.tumble;
        j / (shape.bore * shape.bore / 16.0 + h * h / 12.0)
    }

    /// Kinetic energy of the tumble, J/kg.
    pub fn tumble_energy(&self, shape: &ChamberShape, v: f64) -> f64 {
        shape.cell(shape.height(v)).1 * self.tumble * self.tumble
    }

    /// Kinetic energy of the two vortices, J/kg.
    fn ordered(&self, shape: &ChamberShape, v: f64) -> f64 {
        0.5 * self.swirl * self.swirl / shape.swirl_inertia(v) + shape.cell(shape.height(v)).1 * self.tumble * self.tumble
    }

    /// Advances over `dt` with the charge at mass `m` (kg), volume `v` (m³) and kinematic viscosity `nu`
    /// (m²/s) at the end of the step. `piston_speed`: mean piston speed, m/s.
    #[allow(clippy::too_many_arguments)]
    pub fn step(&mut self, shape: &ChamberShape, m: f64, v: f64, nu: f64, piston_speed: f64, inflows: &[Inflow], dt: f64) {
        let b = shape.bore;
        let h = shape.height(v);
        // Entering gas: momentum and energy mixed into the charge.
        for inflow in inflows.iter().filter(|i| i.mass > 0.0) {
            let share = (inflow.mass / m).min(1.0);
            let before = self.ordered(shape, v) + self.mean;
            self.swirl += share * (inflow.speed * inflow.swirl_arm - self.swirl);
            let j_to_gamma = PI * PI / 8.0 / shape.cell(h).0;
            self.tumble += share * (inflow.speed * inflow.tumble_arm * j_to_gamma - self.tumble);
            self.k *= 1.0 - share;
            self.mean = ((1.0 - share) * before + share * 0.5 * inflow.speed * inflow.speed - self.ordered(shape, v)).max(0.0);
        }
        let k_min = K_MIN.max(1.5 * (FLOOR * piston_speed).powi(2));
        self.k = self.k.max(k_min);
        let root = self.k.sqrt();
        // Length of the k–ε model for which `ε = C_μ^¾ k^{3/2}/L = u′³/l_T`.
        let length = C_MU.powf(0.75) * 1.5f64.powf(1.5) * integral_scale(h, b);
        let mut produced = 0.0;

        // Tumble: shear of the cell, then friction on the walls around it.
        let e = shape.cell(h).1 * self.tumble * self.tumble;
        if e > 0.0 {
            let nu_t = C_MU.powf(0.25) * root * length;
            let speed = (2.0 * e).sqrt();
            let wall = 0.5 * PI * b * b + PI * b * h;
            let rate = 2.0 * PI * PI * (nu_t + nu) * (1.0 / (b * b) + 1.0 / (h * h)) + friction(speed * b / nu) * speed * wall / v;
            let kept = (-rate * dt).exp();
            self.tumble *= kept.sqrt();
            produced += e * (1.0 - kept);
        }
        // Swirl: friction torque on the liner, the head and the piston (flat-plate coefficient).
        if self.swirl != 0.0 {
            let inertia = shape.swirl_inertia(v);
            let w = (self.swirl / inertia).abs();
            let r = 0.5 * b;
            let torque = friction(w * r * b / nu) * PI * w * w * r.powi(4) * (h + 0.4 * r); // over ρ
            let kept = (-torque * dt / (v * self.swirl.abs())).exp();
            let e = 0.5 * self.swirl * self.swirl / inertia;
            self.swirl *= kept;
            produced += e * (1.0 - kept * kept);
        }
        // Disordered motion: cascade.
        let kept = (-C_CASCADE * root / h.min(0.5 * b) * dt).exp();
        produced += self.mean * (1.0 - kept);
        self.mean *= kept;
        // Turbulence, implicit in its dissipation.
        let squeeze = if self.last.0 > 0.0 { (m * self.last.1 / (self.last.0 * v)).cbrt().powi(2) } else { 1.0 };
        self.k = ((self.k * squeeze + produced) / (1.0 + C_MU.powf(0.75) * root / length * dt)).max(k_min);
        self.last = (m, v);
    }
}

/// Mean friction coefficient `τ/(½ρU²)` of a flat plate in turbulent flow, `0.074 Re^−0.2` (Schlichting,
/// *Boundary-Layer Theory*).
fn friction(re: f64) -> f64 {
    0.074 * re.max(1.0).powf(-0.2)
}

#[cfg(test)]
mod tests {
    use super::*;

    const SHAPE: ChamberShape = ChamberShape { bore: 0.086, bowl: (0.0, 0.0) };
    const AREA: f64 = 0.25 * PI * 0.086 * 0.086;

    #[test]
    fn cell_integrals_match_a_numerical_sum() {
        let (b, h, a) = (0.086, 0.05, 0.3);
        let n = 400;
        let (mut e, mut j, mut gamma, mut shear) = (0.0, 0.0, 0.0, 0.0);
        for i in 0..n {
            for l in 0..n {
                let (x, z) = ((i as f64 + 0.5) / n as f64 * b, (l as f64 + 0.5) / n as f64 * h);
                let (sx, cx) = (PI * x / b).sin_cos();
                let (sz, cz) = (PI * z / h).sin_cos();
                let (u, w) = (a * PI / h * sx * cz, -a * PI / b * cx * sz);
                e += 0.5 * (u * u + w * w);
                j += (z - 0.5 * h) * u - (x - 0.5 * b) * w;
                let (uz, wx, ux) = (-a * (PI / h).powi(2) * sx * sz, a * (PI / b).powi(2) * sx * sz, a * PI * PI / (b * h) * cx * cz);
                gamma += wx - uz;
                shear += 4.0 * ux * ux + (uz + wx).powi(2);
            }
        }
        let c = 1.0 / (n * n) as f64;
        let shape = ChamberShape { bore: b, bowl: (0.0, 0.0) };
        let (amp, energy) = shape.cell(h);
        let g = gamma * c * b * h;
        assert!((amp * g / a - 1.0).abs() < 1e-4, "circulation");
        assert!((energy * g * g / (e * c) - 1.0).abs() < 1e-4, "energy");
        assert!((j.abs() * c / (8.0 * a / (PI * PI)) - 1.0).abs() < 1e-3, "angular momentum");
        assert!((shear / e / (2.0 * PI * PI * (1.0 / (b * b) + 1.0 / (h * h))) - 1.0).abs() < 1e-3, "decay rate");
    }

    /// No inflow, no compression: every energy only goes down the cascade.
    #[test]
    fn total_energy_never_grows_at_constant_volume() {
        let v = AREA * 0.09;
        let mut c = ChargeMotion { swirl: 0.3, tumble: 2.0, mean: 100.0, k: 20.0, last: (6e-4, v) };
        let total = |c: &ChargeMotion| c.ordered(&SHAPE, v) + c.mean + c.k;
        let mut last = total(&c);
        for _ in 0..2000 {
            c.step(&SHAPE, 6e-4, v, 1.5e-5, 0.0, &[], 2e-5);
            assert!(total(&c) <= last * (1.0 + 1e-12));
            last = total(&c);
        }
    }

    /// The inflow brings exactly its kinetic energy.
    #[test]
    fn inflow_energy_is_shared_without_loss_or_gain() {
        let v = AREA * 0.05;
        let mut c = ChargeMotion::default();
        let i = Inflow { mass: 1e-5, speed: 80.0, tumble_arm: 0.01, swirl_arm: 0.004 };
        c.step(&SHAPE, 2e-4, v, 1.5e-5, 0.0, &[i], 1e-12);
        let e = c.ordered(&SHAPE, v) + c.mean + c.k;
        assert!((e / (0.5 * 80.0 * 80.0 * 0.05) - 1.0).abs() < 1e-3, "{e}");
        // Angular momentum about the cylinder axis.
        assert!((c.swirl / (0.05 * 80.0 * 0.004) - 1.0).abs() < 1e-6);
    }

    /// Compression from BDC to TDC: the tumble spins up, then breaks down and feeds the turbulence.
    #[test]
    fn tumble_breaks_down_near_tdc() {
        let run = |tumble: f64| {
            let (m, omega, dt) = (6e-4, 314.0, 1e-5);
            let height = |a: f64| 0.0095 + 0.043 * (1.0 - a.cos());
            let mut c = ChargeMotion { swirl: 0.0, tumble, mean: 0.0, k: 6.0, last: (m, AREA * height(PI)) };
            let start = c.tumble_speed(&SHAPE, AREA * height(PI));
            let mut peak: f64 = 0.0;
            let mut a = -PI;
            while a < 0.0 {
                a += omega * dt;
                let v = AREA * height(a);
                c.step(&SHAPE, m, v, 2e-5 * v / (AREA * 0.09), 0.0, &[], dt);
                peak = peak.max(c.tumble_speed(&SHAPE, v));
            }
            (start, peak, c.tumble_speed(&SHAPE, AREA * height(0.0)), c.u_prime())
        };
        let (start, peak, end, u) = run(2.5);
        let (.., u0) = run(0.0);
        assert!(peak > 1.02 * start, "spin-up: {start} → {peak} rad/s");
        assert!(end < 0.5 * peak, "breakdown: {peak} → {end} rad/s");
        assert!(u > 1.3 * u0, "u′ {u} with tumble, {u0} without");
    }

    #[test]
    fn a_bowl_spins_the_swirl_up() {
        let bowl = ChamberShape { bore: 0.086, bowl: (0.045, 24e-6) };
        let c = ChargeMotion { swirl: 0.5, ..Default::default() };
        let ratio = c.swirl_speed(&bowl, 30e-6) / c.swirl_speed(&bowl, 530e-6);
        assert!(ratio > 2.0 && ratio < (0.086f64 / 0.045).powi(2), "{ratio}");
    }
}
