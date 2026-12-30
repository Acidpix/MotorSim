//! Large-scale motion and turbulence of the cylinder charge, zero-dimensional (architecture §38).
//!
//! Four quantities per unit mass of charge follow the whole cycle: swirl, tumble, turbulent kinetic energy and its
//! dissipation rate. The intake jets feed the vortices and the turbulence, the vortices break down into turbulence, and
//! the turbulence into heat.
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
//! - **Turbulence**: k–ε model of one uniform gas, `k = 3/2 u′²`, with the terms and constants of the in-cylinder model of
//!   Fogla et al. 2017 (SAE 2017-01-0542), as given by M. Guarnieri (thesis, Politecnico di Torino, 2018, §3.2):
//!   `C_in` = 0.18 of the kinetic energy of the jets that is in neither vortex becomes turbulence of scale
//!   `L_g = 0.19 min(H, B/2)`, `H` including the depth of a piston bowl for the gas inside it **[S]**; the decay of the vortices adds to it; compression amplifies `k` (`+2/3 k d ln ρ/dt`) and `ε`
//!   (`+2 ε d ln ρ/dt`); `dε/dt = −1.92 ε²/k` when left alone (Launder and Spalding 1974). Eddy viscosity
//!   `ν_t = 0.09 k²/ε`.
//!   The source keeps a part `1 − α_in` of the jets in a mean motion that feeds the turbulence later, without giving
//!   `α_in`. Here `α_in = 1` **[identified]**: the history of `k` then follows the CFD of the two engines of the same
//!   thesis (figs. 5.3, 5.4, 5.31), see the test `turbulence_follows_the_published_cfd` in `tests/charge_motion.rs`.
//!
//! The jets enter at the speed that the mass flow has in the effective valve area (vena contracta). The
//! share of their momentum that turns the charge is a property of the ports: the flow-bench coefficients
//! `C = 2 T/(ṁ v B)`, `T` the torque of the charge on the rig, given at `L/D = 0.25` and proportional to
//! `L/D` below **[S]** (tumble is weak at low lift: El-Adawy et al. 2017). The tumble part of the momentum
//! goes towards the exhaust side; passing beside the cylinder axis it also makes swirl, so a closed or
//! late intake valve gives swirl by itself **[SE]**.
//!
//! **Direct injection**: the fuel leaves the nozzle at `√(2 Δp/ρ_liquid)` (Bernoulli) and feeds the turbulence as
//! the intake jets do **[S]**. The sprays of the injector are taken as balanced: no swirl, no tumble. Early injection dies out
//! before the spark; injection near TDC (diesel) feeds the turbulence that mixes the fuel. The scale of the turbulence made by a
//! spray that crosses the chamber is `0.19 ∛V` instead of `L_g` **[S]**: `∛V` is the length of the mixing law of Chmela
//! and Orthaber (see [`crate::combustion::diesel`]).
//!
//! Simplifications **[S]**: no squish production, no displacement of the flame by
//! the mean flow; the work of spinning the vortices up (some 10 J/kg) is not taken from the gas energy.

use std::f64::consts::PI;

/// `C_μ` of the k–ε model.
const C_MU: f64 = 0.09;
/// Share of the kinetic energy of the jets that stirs the charge (`C_in`): the rest is lost at once in the shear of the jets.
const C_IN: f64 = 0.18;
/// Geometric length scale over the smaller of the chamber height and the bore radius (`C_len`).
pub const C_LEN: f64 = 0.19;
/// Lowest turbulent kinetic energy, m²/s² (numerical floor).
const K_MIN: f64 = 1e-4;
/// Lowest turbulence intensity over the mean piston speed, stirred by the piston itself **[S]**. Below the
/// measured range (0.3–0.6 near TDC); it acts on a charge that did not enter through the valves, as in the first cycle
/// after a start.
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
    /// Length scale of the turbulence it makes, m; 0: that of the intake jets.
    pub scale: f64,
}

/// Motion of the charge of one cylinder, per unit mass.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct ChargeMotion {
    /// Specific angular momentum about the cylinder axis, m²/s.
    pub swirl: f64,
    /// Circulation of the tumble cell `Γ`, m²/s.
    pub tumble: f64,
    /// Turbulent kinetic energy, m²/s².
    pub k: f64,
    /// Dissipation rate of the turbulence, m²/s³.
    pub eps: f64,
    /// Mass and volume at the end of the last step (0 before the first).
    last: (f64, f64),
}

impl ChamberShape {
    /// Mean chamber height, m.
    pub fn height(&self, v: f64) -> f64 {
        v / (0.25 * PI * self.bore * self.bore)
    }

    /// Largest size of an eddy: the smaller of the bore radius and the height of the gas, averaged over the gas inside and
    /// outside the bowl, m.
    fn eddy_room(&self, v: f64) -> f64 {
        let (d, vb) = self.bowl;
        let vb = vb.min(v);
        let bowl = if d > 0.0 { vb / v * vb / (0.25 * PI * d * d) } else { 0.0 };
        (self.height(v - vb) + bowl).min(0.5 * self.bore)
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
        let k = (1.5 * sp * sp).max(K_MIN);
        // Integral scale of 5 mm.
        Self { k, eps: (2.0 / 3.0 * k).powf(1.5) / 5e-3, ..Self::default() }
    }

    /// Turbulence intensity of the mean charge, m/s.
    pub fn u_prime(&self) -> f64 {
        (2.0 / 3.0 * self.k).sqrt()
    }

    /// Integral length scale `l_T = u′³/ε`, m.
    pub fn integral_scale(&self) -> f64 {
        self.u_prime().powi(3) / self.eps.max(1e-9)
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

    /// Amplitude `A` of the stream function of the tumble cell, m²/s; positive when the gas goes to the exhaust side at
    /// the top of the cell.
    pub fn cell_amplitude(&self, shape: &ChamberShape, v: f64) -> f64 {
        shape.cell(shape.height(v)).0 * self.tumble
    }

    /// Eddy viscosity `ν_t = C_μ k²/ε`, m²/s.
    pub fn eddy_viscosity(&self) -> f64 {
        C_MU * self.k * self.k / self.eps.max(1e-9)
    }

    /// Kinetic energy of the tumble, J/kg.
    pub fn tumble_energy(&self, shape: &ChamberShape, v: f64) -> f64 {
        shape.cell(shape.height(v)).1 * self.tumble * self.tumble
    }

    /// Kinetic energy of the two vortices, J/kg.
    pub fn ordered(&self, shape: &ChamberShape, v: f64) -> f64 {
        0.5 * self.swirl * self.swirl / shape.swirl_inertia(v) + shape.cell(shape.height(v)).1 * self.tumble * self.tumble
    }

    /// Advances over `dt` with the charge at mass `m` (kg), volume `v` (m³) and kinematic viscosity `nu`
    /// (m²/s) at the end of the step. `piston_speed`: mean piston speed, m/s.
    #[allow(clippy::too_many_arguments)]
    pub fn step(&mut self, shape: &ChamberShape, m: f64, v: f64, nu: f64, piston_speed: f64, inflows: &[Inflow], dt: f64) {
        let b = shape.bore;
        let h = shape.height(v);
        let room = shape.eddy_room(v);
        let l_g = C_LEN * room;
        // The shape does not change during the step.
        let (cell, inertia) = (shape.cell(h), shape.swirl_inertia(v));
        let ordered = |c: &Self| 0.5 * c.swirl * c.swirl / inertia + cell.1 * c.tumble * c.tumble;
        // Entering gas: momentum and energy mixed into the charge.
        for inflow in inflows.iter().filter(|i| i.mass > 0.0) {
            let share = (inflow.mass / m).min(1.0);
            let before = ordered(self);
            self.swirl += share * (inflow.speed * inflow.swirl_arm - self.swirl);
            let j_to_gamma = PI * PI / 8.0 / cell.0;
            self.tumble += share * (inflow.speed * inflow.tumble_arm * j_to_gamma - self.tumble);
            // Energy of the jet that is in neither vortex.
            let entered = C_IN * (share * 0.5 * inflow.speed * inflow.speed - (ordered(self) - (1.0 - share) * before)).max(0.0);
            self.eps = (1.0 - share) * self.eps + entered * self.k.sqrt() / if inflow.scale > 0.0 { inflow.scale } else { l_g };
            self.k = (1.0 - share) * self.k + entered;
        }
        let k_min = K_MIN.max(1.5 * (FLOOR * piston_speed).powi(2));
        self.k = self.k.max(k_min);
        // Eddies no larger than the chamber lets them be.
        let largest = |k: f64| (2.0 / 3.0 * k).powf(1.5) / (0.5 * room);
        self.eps = self.eps.max(largest(self.k));
        let root = self.k.sqrt();
        let nu_t = C_MU * self.k * self.k / self.eps;
        let mut produced = 0.0;

        // Tumble: shear of the cell, then friction on the walls around it.
        let e = cell.1 * self.tumble * self.tumble;
        if e > 0.0 {
            let speed = (2.0 * e).sqrt();
            let wall = 0.5 * PI * b * b + PI * b * h;
            let rate = 2.0 * PI * PI * (nu_t + nu) * (1.0 / (b * b) + 1.0 / (h * h)) + friction(speed * b / nu) * speed * wall / v;
            let kept = (-rate * dt).exp();
            self.tumble *= kept.sqrt();
            produced += e * (1.0 - kept);
        }
        // Swirl: friction torque on the liner, the head and the piston (flat-plate coefficient).
        if self.swirl != 0.0 {
            let w = (self.swirl / inertia).abs();
            let r = 0.5 * b;
            let torque = friction(w * r * b / nu) * PI * w * w * r.powi(4) * (h + 0.4 * r); // over ρ
            let kept = (-torque * dt / (v * self.swirl.abs())).exp();
            let e = 0.5 * self.swirl * self.swirl / inertia;
            self.swirl *= kept;
            produced += e * (1.0 - kept * kept);
        }
        // Turbulence and its dissipation rate, implicit in their sinks. `strain`: relative growth of the density.
        let strain = if self.last.0 > 0.0 { (m * self.last.1 / (self.last.0 * v)).ln() } else { 0.0 };
        let rate = self.eps / self.k;
        let dilatation = nu_t * strain * strain / dt;
        let eps_made = produced * root / l_g - 0.88 * rate * dilatation;
        self.eps = (self.eps * (2.0 * strain).exp() + eps_made.max(0.0)) / (1.0 + 1.92 * rate * dt);
        self.k = ((self.k * (2.0 / 3.0 * strain).exp() + (produced - 2.0 / 3.0 * dilatation).max(0.0)) / (1.0 + rate * dt)).max(k_min);
        self.eps = self.eps.max(largest(self.k));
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
        let mut c = ChargeMotion { swirl: 0.3, tumble: 2.0, k: 20.0, eps: 1e4, last: (6e-4, v) };
        let total = |c: &ChargeMotion| c.ordered(&SHAPE, v) + c.k;
        let mut last = total(&c);
        for _ in 0..2000 {
            c.step(&SHAPE, 6e-4, v, 1.5e-5, 0.0, &[], 2e-5);
            assert!(total(&c) <= last * (1.0 + 1e-12));
            last = total(&c);
        }
    }

    /// The energy of the inflow goes to the vortices, and `C_IN` of the rest to the turbulence.
    #[test]
    fn inflow_energy_feeds_the_vortices_and_the_turbulence() {
        let v = AREA * 0.05;
        let mut c = ChargeMotion::default();
        let i = Inflow { mass: 1e-5, speed: 80.0, tumble_arm: 0.01, swirl_arm: 0.004, scale: 0.0 };
        c.step(&SHAPE, 2e-4, v, 1.5e-5, 0.0, &[i], 1e-12);
        let e = c.ordered(&SHAPE, v) + c.k / C_IN;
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
            let mut c = ChargeMotion { swirl: 0.0, tumble, k: 6.0, eps: 2e3, last: (m, AREA * height(PI)) };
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

    /// The gas in a bowl keeps room for its eddies at TDC; without a bowl it is the height of the chamber.
    #[test]
    fn a_bowl_leaves_room_for_the_eddies() {
        let flat = SHAPE.eddy_room(AREA * 5e-3);
        assert!((flat - 5e-3).abs() < 1e-12);
        let bowl = ChamberShape { bore: 0.086, bowl: (0.045, 24e-6) };
        let (depth, gap) = (24e-6 / (0.25 * PI * 0.045 * 0.045), 5e-6 / AREA);
        assert!((bowl.eddy_room(29e-6) - (gap + 24.0 / 29.0 * depth)).abs() < 1e-9);
        // Never more than the bore radius.
        assert_eq!(bowl.eddy_room(530e-6), 0.043);
    }

    #[test]
    fn a_bowl_spins_the_swirl_up() {
        let bowl = ChamberShape { bore: 0.086, bowl: (0.045, 24e-6) };
        let c = ChargeMotion { swirl: 0.5, ..Default::default() };
        let ratio = c.swirl_speed(&bowl, 30e-6) / c.swirl_speed(&bowl, 530e-6);
        assert!(ratio > 2.0 && ratio < (0.086f64 / 0.045).powi(2), "{ratio}");
    }
}
