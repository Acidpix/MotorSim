//! Crankshaft dynamics with position-dependent inertia (architecture §4.2).
//!
//! The connecting rod is replaced by two point masses (small end, reciprocating; big end, rotating)
//! that keep its mass and centre of gravity but not its own moment of inertia **[S]**
//! (Heywood 1988 §2.2 / standard engine dynamics). The shaft is rigid **[S]**.
//!
//! Lagrange's equation for the single degree of freedom θ with kinetic energy ½J(θ)θ̇²:
//! `J(θ) θ̈ + ½ J′(θ) θ̇² = T_gas − T_friction − T_load`,
//! `J(θ) = J₀ + Σᵢ m_alt (ds/dθ(θ + φᵢ))²`.

use crate::kinematics::SliderCrank;

/// Mass properties of the crank train.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct CrankTrain {
    /// Constant rotating inertia (flywheel, crankshaft, big-end masses, rigidly coupled load), kg·m².
    pub j0: f64,
    /// Reciprocating mass per cylinder (piston assembly + small-end share of the rod), kg.
    pub m_alt: f64,
}

impl CrankTrain {
    /// J(θ) for cylinders at phase offsets `phases` (rad), plus `extra` inertia (e.g. vehicle), kg·m².
    pub fn inertia(&self, kin: &SliderCrank, theta: f64, phases: &[f64], extra: f64) -> f64 {
        self.j0 + extra + phases.iter().map(|&ph| self.m_alt * kin.ds_dtheta(theta - ph).powi(2)).sum::<f64>()
    }

    /// dJ/dθ, kg·m²/rad.
    pub fn dinertia_dtheta(&self, kin: &SliderCrank, theta: f64, phases: &[f64]) -> f64 {
        phases
            .iter()
            .map(|&ph| 2.0 * self.m_alt * kin.ds_dtheta(theta - ph) * kin.d2s_dtheta2(theta - ph))
            .sum()
    }

    /// Angular acceleration θ̈ for a net applied torque `torque` (N·m) at speed `omega` (rad/s).
    pub fn acceleration(&self, kin: &SliderCrank, theta: f64, omega: f64, torque: f64, phases: &[f64], extra: f64) -> f64 {
        let j = self.inertia(kin, theta, phases, extra);
        (torque - 0.5 * self.dinertia_dtheta(kin, theta, phases) * omega * omega) / j
    }

    /// Terms of one cylinder in J(θ) and dJ/dθ, from the derivatives of its pin position.
    pub fn cylinder_inertia(&self, ds: f64, d2s: f64) -> [f64; 2] {
        [self.m_alt * ds.powi(2), 2.0 * self.m_alt * ds * d2s]
    }

    /// [`CrankTrain::acceleration`] from the terms of the cylinders ([`CrankTrain::cylinder_inertia`]), in the
    /// order of their phases.
    pub fn acceleration_from(&self, omega: f64, torque: f64, cylinders: impl Iterator<Item = [f64; 2]> + Clone) -> f64 {
        let j = self.j0 + cylinders.clone().map(|c| c[0]).sum::<f64>();
        (torque - 0.5 * cylinders.map(|c| c[1]).sum::<f64>() * omega * omega) / j
    }

    /// Kinetic energy ½J(θ)θ̇², J.
    pub fn kinetic_energy(&self, kin: &SliderCrank, theta: f64, omega: f64, phases: &[f64], extra: f64) -> f64 {
        0.5 * self.inertia(kin, theta, phases, extra) * omega * omega
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::units::Length;

    #[test]
    fn acceleration_from_the_motion_of_the_cylinders_is_the_same_to_the_bit() {
        let mm = Length::from_mm;
        let kin = SliderCrank::new(mm(86.0), mm(86.0), mm(143.0), mm(0.8), 10.0).unwrap();
        let ct = CrankTrain { j0: 0.05, m_alt: 0.6 };
        let phases: Vec<f64> = (0..12).map(|i| i as f64 * std::f64::consts::FRAC_PI_3).collect();
        for i in 0..500 {
            let theta = i as f64 * 0.173;
            let terms = phases.iter().map(|ph| {
                let m = kin.motion(theta - ph);
                ct.cylinder_inertia(m.ds, m.d2s)
            });
            let (a, b) = (ct.acceleration(&kin, theta, 400.0, 55.0, &phases, 0.0), ct.acceleration_from(400.0, 55.0, terms));
            assert_eq!(a.to_bits(), b.to_bits());
        }
    }

    #[test]
    fn free_rotation_conserves_kinetic_energy() {
        // With no applied torque, ½J(θ)ω² is a constant of motion: integrate with RK4 and check.
        let kin = SliderCrank::new(Length::from_mm(86.0), Length::from_mm(86.0), Length::from_mm(143.0), Length::ZERO, 10.0)
            .unwrap();
        let ct = CrankTrain { j0: 0.05, m_alt: 0.6 };
        let ph = [0.0];
        let (mut th, mut om) = (0.3, 300.0);
        let e0 = ct.kinetic_energy(&kin, th, om, &ph, 0.0);
        let f = |th: f64, om: f64| (om, ct.acceleration(&kin, th, om, 0.0, &ph, 0.0));
        let dt = 1e-5;
        for _ in 0..20_000 {
            let (a1, b1) = f(th, om);
            let (a2, b2) = f(th + 0.5 * dt * a1, om + 0.5 * dt * b1);
            let (a3, b3) = f(th + 0.5 * dt * a2, om + 0.5 * dt * b2);
            let (a4, b4) = f(th + dt * a3, om + dt * b3);
            th += dt / 6.0 * (a1 + 2.0 * a2 + 2.0 * a3 + a4);
            om += dt / 6.0 * (b1 + 2.0 * b2 + 2.0 * b3 + b4);
        }
        let e1 = ct.kinetic_energy(&kin, th, om, &ph, 0.0);
        assert!((e1 - e0).abs() / e0 < 1e-8, "{e0} -> {e1}");
    }
}
