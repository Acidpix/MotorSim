//! Zero-dimensional cylinder gas: one zone, or two zones (unburned / burned) during combustion
//! (architecture §4.3, §5.1).
//!
//! The integrated quantities are the lump masses of each zone, the **total** internal energy `U` and,
//! in two-zone mode, the specific entropy `s_u` of the unburned zone. The temperatures and the common
//! pressure are recovered algebraically:
//!
//! * single zone: `U = m·u(T)`, `p = m R T / V`;
//! * two zones (Ferguson & Kirkpatrick 2015, ch. 4; Heywood 1988 §14.4): unknowns `T_u`, `T_b`, with
//!   `p = (m_u R_u T_u + m_b R_b T_b)/V`, solving
//!   `s0_u(T_u) − R_u ln(p/p_ref) = s_u` (unburned gas compressed isentropically, corrected by its own
//!   heat losses through `ds_u = −δQ_u/(m_u T_u)`) and `m_u u_u(T_u) + m_b u_b(T_b) = U`.
//!
//! Because `U` itself is integrated, energy is conserved exactly whatever the zone split.
//!
//! The burned zone is at chemical equilibrium ([`crate::thermo::equilibrium`]): `R_b` and `u_b` also depend on the
//! pressure. After the end of the flame a single zone of products follows the same equilibrium
//! ([`ZoneMode::Products`]) until it freezes; [`CylinderState::freeze`] then takes out the chemical energy that the
//! lumps cannot hold (carbon monoxide and hydrogen, lost with the exhaust gas).

pub mod charge_motion;

use crate::tf;
use crate::thermo::mixture::{fractions, total, Composition, GasModel};
use crate::thermo::species::P_REF;

/// Zone configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ZoneMode {
    /// Fully mixed single zone.
    Single,
    /// Unburned and burned zones at a common pressure.
    Two,
    /// Fully mixed products at chemical equilibrium, after the flame.
    Products,
}

/// Integrated state of the cylinder gas.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CylinderState {
    /// Lump masses of the unburned zone (the whole charge in single-zone mode), kg.
    pub mu: Composition,
    /// Lump masses of the burned zone (zero in single-zone mode), kg.
    pub mb: Composition,
    /// Total internal energy (absolute), J.
    pub u: f64,
    /// Specific entropy of the unburned zone, J/(kg·K) (two-zone mode only).
    pub s_u: f64,
}

/// Temperatures and pressure recovered from a [`CylinderState`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Thermo {
    /// Pressure, Pa.
    pub p: f64,
    /// Unburned-zone (or single-zone) temperature, K.
    pub t_u: f64,
    /// Burned-zone temperature, K (equal to `t_u` in single-zone mode).
    pub t_b: f64,
    /// Mass-averaged temperature p·V/(m·R), K (used by Woschni).
    pub t_mean: f64,
    /// Number of Newton iterations used.
    pub iterations: u32,
}

/// Failure of the two-zone solver.
#[derive(Debug, Clone, thiserror::Error, PartialEq)]
pub enum ZoneError {
    /// Newton iteration did not converge.
    #[error("{}", tf!("two-zone solver did not converge (T_u = {t_u:.1} K, T_b = {t_b:.1} K)", t_u = .t_u, t_b = .t_b))]
    NoConvergence {
        /// Last unburned temperature.
        t_u: f64,
        /// Last burned temperature.
        t_b: f64,
    },
}

impl CylinderState {
    /// Single-zone state from lump masses, temperature.
    pub fn single(gas: &GasModel, m: Composition, t: f64) -> Self {
        let y = fractions(&m);
        Self { mu: m, mb: [0.0; 3], u: total(&m) * gas.u(&y, t), s_u: 0.0 }
    }

    /// Total mass, kg.
    pub fn mass(&self) -> f64 {
        total(&self.mu) + total(&self.mb)
    }

    /// Total lump masses.
    pub fn masses(&self) -> Composition {
        [self.mu[0] + self.mb[0], self.mu[1] + self.mb[1], self.mu[2] + self.mb[2]]
    }

    /// Recovers temperatures and pressure. `guess` is the previous solution (warm start).
    pub fn thermo(&self, gas: &GasModel, mode: ZoneMode, v: f64, guess: &Thermo) -> Result<Thermo, ZoneError> {
        match mode {
            ZoneMode::Single => {
                let m = total(&self.mu);
                let y = fractions(&self.mu);
                let t = gas.t_from_u(&y, self.u / m, guess.t_u);
                let p = m * gas.r(&y) * t / v;
                Ok(Thermo { p, t_u: t, t_b: t, t_mean: t, iterations: 0 })
            }
            ZoneMode::Two => self.solve_two_zone(gas, v, guess),
            ZoneMode::Products => self.solve_products(gas, v, guess),
        }
    }

    fn solve_products(&self, gas: &GasModel, v: f64, guess: &Thermo) -> Result<Thermo, ZoneError> {
        let m = total(&self.mu);
        let y = fractions(&self.mu);
        let (mut t, mut p) = (guess.t_u, guess.p);
        for it in 1..=60 {
            let g = gas.products(&y, t, p);
            let dt = (g.u - self.u / m) / g.cv;
            t = (t - dt).clamp(150.0, 6000.0);
            // Pressure of the new temperature; the composition follows it at the next iteration.
            let next = m * (g.r - g.dr_dt * dt) * t / v;
            let dp = next - p;
            p = next;
            if dt.abs() < 1e-9 * t && dp.abs() < 1e-9 * p {
                return Ok(Thermo { p, t_u: t, t_b: t, t_mean: t, iterations: it });
            }
        }
        Err(ZoneError::NoConvergence { t_u: t, t_b: t })
    }

    /// Ends the equilibrium of the products at the solution `th`: from now on the gas is made of the lumps only, at the
    /// same temperature. Returns the chemical energy taken out of the gas, J (carbon monoxide, hydrogen and other
    /// species that the lumps do not represent).
    pub fn freeze(&mut self, gas: &GasModel, mode: ZoneMode, th: &Thermo) -> f64 {
        let (m, t) = match mode {
            ZoneMode::Single => return 0.0,
            ZoneMode::Two => (&self.mb, th.t_b),
            ZoneMode::Products => (&self.mu, th.t_u),
        };
        let mass = total(m);
        if mass <= 0.0 {
            return 0.0;
        }
        let lost = mass * gas.products(&fractions(m), t, th.p).du;
        self.u -= lost;
        lost
    }

    fn solve_two_zone(&self, gas: &GasModel, v: f64, guess: &Thermo) -> Result<Thermo, ZoneError> {
        let (mu, mb) = (total(&self.mu), total(&self.mb));
        let (yu, yb) = (fractions(&self.mu), fractions(&self.mb));
        let ru = gas.r(&yu);
        let (mut tu, mut tb) = (guess.t_u, guess.t_b.max(guess.t_u));
        // Pressure at which the equilibrium of the burned zone is evaluated: the one of the last iteration.
        let mut p_eq = guess.p;
        let mut last = f64::INFINITY;
        for it in 1..=60 {
            let b = gas.products(&yb, tb, p_eq);
            let rb = b.r;
            let p = (mu * ru * tu + mb * rb * tb) / v;
            let settled = (p - p_eq).abs() < 1e-7 * p;
            p_eq = p;
            // Residuals: entropy of the unburned zone, total energy (scaled per unit mass).
            let r1 = gas.s0(&yu, tu) - ru * (p / P_REF).ln() - self.s_u;
            let r2 = (mu * gas.u(&yu, tu) + mb * b.u - self.u) / (mu + mb);
            let (cpu, cvu, cvb) = (gas.cp(&yu, tu), gas.cv(&yu, tu), b.cv);
            let j11 = cpu / tu - ru * (mu * ru / v) / p;
            let j12 = -ru * (mb * (rb + b.dr_dt * tb) / v) / p;
            let j21 = mu * cvu / (mu + mb);
            let j22 = mb * cvb / (mu + mb);
            let det = j11 * j22 - j12 * j21;
            let dtu = (r1 * j22 - r2 * j12) / det;
            let dtb = (j11 * r2 - j21 * r1) / det;
            last = (dtu / tu).abs();
            // Damped update keeping temperatures physical.
            tu = (tu - dtu).clamp(150.0, 4000.0);
            tb = (tb - dtb).clamp(150.0, 6000.0);
            // Converged on the increments, or on the residuals: when the unburned zone is nearly
            // consumed (end of combustion, knock) its temperature hardly affects the residuals and
            // the increments of T_u can oscillate at the 1e-6 level while p and U are exact.
            let small_steps = dtu.abs() < 1e-9 * tu && dtb.abs() < 1e-7 * tb;
            let small_residuals = r1.abs() < 1e-9 * cpu && r2.abs() < 1e-9 * cvb * tb && dtb.abs() < 1e-5 * tb;
            if settled && (small_steps || (it > 8 && small_residuals) || (mu < 1e-9 * (mu + mb) && dtb.abs() < 1e-7 * tb)) {
                let p = (mu * ru * tu + mb * rb * tb) / v;
                let t_mean = p * v / (mu * ru + mb * rb);
                return Ok(Thermo { p, t_u: tu, t_b: tb, t_mean, iterations: it });
            }
        }
        // The NASA polynomials jump by a few 1e-4 K at the joint of their two ranges (1000 K). A solution inside the
        // jump has no exact root and the iteration goes from one side to the other: either is right to the jump. A
        // small burned zone amplifies the difference: its temperature then comes from the energy balance alone.
        if last < 1e-5 {
            let target = (self.u - mu * gas.u(&yu, tu)) / mb;
            for _ in 0..20 {
                let b = gas.products(&yb, tb, p_eq);
                tb = (tb - (b.u - target) / b.cv).clamp(150.0, 6000.0);
            }
            let rb = gas.products(&yb, tb, p_eq).r;
            let p = (mu * ru * tu + mb * rb * tb) / v;
            let t_mean = p * v / (mu * ru + mb * rb);
            return Ok(Thermo { p, t_u: tu, t_b: tb, t_mean, iterations: 60 });
        }
        Err(ZoneError::NoConvergence { t_u: tu, t_b: tb })
    }

    /// Switches from single to two zones: the unburned zone keeps the whole charge and its entropy
    /// is initialised from the current state; the burned zone starts empty.
    pub fn enter_two_zone(&mut self, gas: &GasModel, th: &Thermo) {
        let yu = fractions(&self.mu);
        self.s_u = gas.s0(&yu, th.t_u) - gas.r(&yu) * (th.p / P_REF).ln();
        self.mb = [0.0; 3];
    }

    /// Moves `dm` kg of unburned gas into the burned zone, burning it completely on the way.
    /// Total mass and energy are unchanged; the unburned specific entropy is unchanged.
    pub fn transfer_to_burned(&mut self, gas: &GasModel, dm: f64) {
        let mu = total(&self.mu);
        let dm = dm.clamp(0.0, mu);
        let yu = fractions(&self.mu);
        let parcel = [yu[0] * dm, yu[1] * dm, yu[2] * dm];
        let burned = gas.burn(&parcel);
        for k in 0..3 {
            self.mu[k] -= parcel[k];
            self.mb[k] += burned[k];
        }
    }

    /// Back to a single zone (constant U and V): all gas merged into `mu`.
    pub fn collapse(&mut self) {
        for k in 0..3 {
            self.mu[k] += self.mb[k];
            self.mb[k] = 0.0;
        }
        self.s_u = 0.0;
    }

    /// Burned-zone volume at the given thermodynamic solution, m³.
    pub fn burned_volume(&self, gas: &GasModel, th: &Thermo) -> f64 {
        let mb = total(&self.mb);
        if mb <= 0.0 { 0.0 } else { mb * gas.products(&fractions(&self.mb), th.t_b, th.p).r * th.t_b / th.p }
    }

    /// Unburned-zone density, kg/m³.
    pub fn unburned_density(&self, gas: &GasModel, th: &Thermo) -> f64 {
        th.p / (gas.r(&fractions(&self.mu)) * th.t_u)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::thermo::mixture::FuelSpec;

    fn gas() -> GasModel {
        GasModel::new(FuelSpec::isooctane())
    }

    fn charge(g: &GasModel) -> CylinderState {
        let y = g.fresh_mixture(1.0, 0.05);
        let m = 5.5e-4;
        CylinderState::single(g, [y[0] * m, y[1] * m, y[2] * m], 700.0)
    }

    #[test]
    fn two_zone_without_burning_equals_single_zone() {
        let g = gas();
        let v = 6.0e-5;
        let mut s = charge(&g);
        let guess = Thermo { p: 1e6, t_u: 600.0, t_b: 600.0, t_mean: 600.0, iterations: 0 };
        let one = s.thermo(&g, ZoneMode::Single, v, &guess).unwrap();
        s.enter_two_zone(&g, &one);
        // Tiny burned mass would make T_b ill-defined; with zero burned mass the energy equation only
        // involves T_u, so check with an infinitesimal transfer that p and T_u are unchanged.
        s.transfer_to_burned(&g, 1e-12);
        let two = s.thermo(&g, ZoneMode::Two, v, &Thermo { t_b: 2400.0, ..one }).unwrap();
        assert!((two.p - one.p).abs() / one.p < 1e-6, "{} vs {}", two.p, one.p);
        assert!((two.t_u - one.t_u).abs() < 1e-3);
    }

    /// The NASA polynomials jump by a few 1e-4 K at 1000 K: an unburned zone whose solution falls in the jump has no
    /// exact root, and must not stop the simulation.
    #[test]
    fn unburned_gas_at_the_polynomial_joint_is_solved() {
        let g = gas();
        let (v, t_b) = (4.0e-5, 2400.0);
        for share in [0.5, 0.02, 1e-3, 1e-4] {
            let mut s = charge(&g);
            s.transfer_to_burned(&g, share * s.mass());
            // A state exactly at the joint, then its entropy swept over ± 0.02 K.
            let (mu, mb, yu, yb) = (total(&s.mu), total(&s.mb), fractions(&s.mu), fractions(&s.mb));
            let p = (mu * g.r(&yu) * 1000.0 + mb * g.r(&yb) * t_b) / v;
            s.u = mu * g.u(&yu, 1000.0) + mb * g.u(&yb, t_b);
            let s_u = g.s0(&yu, 1000.0) - g.r(&yu) * (p / P_REF).ln();
            let mut jump = 0;
            for start in [998.0, 1002.0] {
                for k in -4000..=4000 {
                    s.s_u = s_u + 0.025 * k as f64 / 4000.0;
                    let guess = Thermo { p, t_u: start, t_b, t_mean: start, iterations: 0 };
                    let th = s.thermo(&g, ZoneMode::Two, v, &guess).unwrap_or_else(|e| panic!("{share} burned, step {k} from {start} K: {e}"));
                    jump += usize::from(th.iterations == 60);
                    assert!((th.t_u - 1000.0).abs() < 0.2, "{share}: {}", th.t_u);
                    let u = mu * g.u(&yu, th.t_u) + mb * g.u(&yb, th.t_b);
                    assert!((u - s.u).abs() < 1e-6 * s.mass() * 1e6, "{share}: energy off by {} J", u - s.u);
                }
            }
            assert!(jump > 0, "{share}: the sweep must meet the jump");
        }
    }

    #[test]
    fn burning_raises_pressure_and_conserves_energy_and_mass() {
        let g = gas();
        let v = 6.0e-5;
        let mut s = charge(&g);
        let (m0, u0) = (s.mass(), s.u);
        let guess = Thermo { p: 1e6, t_u: 700.0, t_b: 700.0, t_mean: 700.0, iterations: 0 };
        let one = s.thermo(&g, ZoneMode::Single, v, &guess).unwrap();
        s.enter_two_zone(&g, &one);
        let mut th = Thermo { t_b: 2500.0, ..one };
        for _ in 0..10 {
            s.transfer_to_burned(&g, 0.05 * m0);
            th = s.thermo(&g, ZoneMode::Two, v, &th).unwrap();
        }
        assert!((s.mass() - m0).abs() < 1e-18);
        assert_eq!(s.u, u0);
        assert!(th.p > 2.0 * one.p);
        assert!(th.t_b > 2200.0 && th.t_u > one.t_u);
        // Unburned zone was compressed isentropically: T_u/T_u0 ≈ (p/p0)^((γ−1)/γ).
        let gam = g.gamma(&fractions(&s.mu), 0.5 * (th.t_u + one.t_u));
        let expect = one.t_u * (th.p / one.p).powf((gam - 1.0) / gam);
        assert!((th.t_u - expect).abs() / expect < 0.01, "{} vs {expect}", th.t_u);
        // Collapsing at constant U gives one temperature between the zone temperatures.
        s.collapse();
        let c = s.thermo(&g, ZoneMode::Single, v, &th).unwrap();
        assert!((c.p - th.p).abs() / th.p < 0.02);
        assert!(c.t_u > th.t_u && c.t_u < th.t_b);
    }
}
