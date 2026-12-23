//! Engine loads (architecture §4.9).

/// Standard gravity, m/s² (CGPM 1901, exact).
pub const G0: f64 = 9.806_65;

/// Vehicle driven through a fixed gear, no driveline losses or wheel slip **[S]**.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Vehicle {
    /// Vehicle mass, kg.
    pub mass: f64,
    /// Wheel rolling radius, m.
    pub wheel_radius: f64,
    /// Overall ratio engine speed / wheel speed (gear × final drive).
    pub overall_ratio: f64,
    /// Rolling resistance coefficient (≈ 0.010–0.015 for car tyres on asphalt, Gillespie 1992 §4, typical).
    pub crr: f64,
    /// Drag area C_x·S, m².
    pub cd_area: f64,
    /// Road grade angle, rad.
    pub grade: f64,
    /// Air density, kg/m³.
    pub air_density: f64,
}

impl Vehicle {
    /// Road speed for an engine speed, m/s.
    pub fn speed(&self, omega: f64) -> f64 {
        omega / self.overall_ratio * self.wheel_radius
    }

    /// Resisting torque at the crankshaft, N·m.
    pub fn torque(&self, omega: f64) -> f64 {
        let v = self.speed(omega);
        let f = self.mass * G0 * (self.crr * self.grade.cos() + self.grade.sin())
            + 0.5 * self.air_density * self.cd_area * v * v.abs();
        f * self.wheel_radius / self.overall_ratio
    }

    /// Vehicle translational inertia seen at the crankshaft, kg·m².
    pub fn equivalent_inertia(&self) -> f64 {
        self.mass * (self.wheel_radius / self.overall_ratio).powi(2)
    }
}

/// Load applied to the crankshaft.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Load {
    /// Ideal dynamometer holding the speed exactly (absorbs whatever torque is produced).
    ImposedSpeed {
        /// Held speed, rad/s.
        omega: f64,
    },
    /// Constant brake torque, N·m.
    Brake {
        /// Torque, N·m.
        torque: f64,
    },
    /// Dynamometer whose brake torque is set by a PI speed controller.
    SpeedPi {
        /// Target speed, rad/s.
        target: f64,
        /// Proportional gain, N·m/(rad/s).
        kp: f64,
        /// Integral gain, N·m/rad.
        ki: f64,
        /// Integrator state, N·m.
        integral: f64,
        /// Maximum brake torque (≥ 0, the dyno only absorbs), N·m.
        max_torque: f64,
    },
    /// Vehicle in gear.
    Vehicle(Vehicle),
    /// No external load (neutral, idling, starting).
    Free,
}

impl Load {
    /// Imposed speed, if any.
    pub fn imposed_speed(&self) -> Option<f64> {
        match self {
            Load::ImposedSpeed { omega } => Some(*omega),
            _ => None,
        }
    }

    /// Resisting torque (N·m) at speed `omega`; `dt` advances the controller state.
    pub fn torque(&mut self, omega: f64, dt: f64) -> f64 {
        match self {
            Load::ImposedSpeed { .. } => 0.0,
            Load::Brake { torque } => *torque,
            Load::SpeedPi { target, kp, ki, integral, max_torque } => {
                let e = omega - *target;
                let unclamped = *kp * e + *integral + *ki * e * dt;
                // Anti-windup: integrate only while not saturated.
                if unclamped > 0.0 && unclamped < *max_torque {
                    *integral += *ki * e * dt;
                }
                (*kp * e + *integral).clamp(0.0, *max_torque)
            }
            Load::Vehicle(v) => v.torque(omega),
            Load::Free => 0.0,
        }
    }

    /// Torque without advancing controller state (for intermediate integration stages).
    pub fn torque_peek(&self, omega: f64) -> f64 {
        let mut copy = *self;
        copy.torque(omega, 0.0)
    }

    /// Additional inertia carried by the crankshaft, kg·m².
    pub fn extra_inertia(&self) -> f64 {
        match self {
            Load::Vehicle(v) => v.equivalent_inertia(),
            _ => 0.0,
        }
    }

    /// Cooling air speed implied by the load (vehicle speed), m/s.
    pub fn air_speed(&self, omega: f64) -> f64 {
        match self {
            Load::Vehicle(v) => v.speed(omega),
            _ => 0.0,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn vehicle_torque_balance() {
        let v = Vehicle { mass: 1200.0, wheel_radius: 0.3, overall_ratio: 3.0, crr: 0.012, cd_area: 0.65, grade: 0.0, air_density: 1.2 };
        let omega = 100.0;
        let speed = v.speed(omega);
        assert!((speed - 10.0).abs() < 1e-12);
        let f = 1200.0 * G0 * 0.012 + 0.5 * 1.2 * 0.65 * 100.0;
        assert!((v.torque(omega) - f * 0.1).abs() < 1e-9);
        assert!((v.equivalent_inertia() - 1200.0 * 0.01).abs() < 1e-12);
    }

    #[test]
    fn pi_controller_brakes_overspeed_only() {
        let mut l = Load::SpeedPi { target: 300.0, kp: 1.0, ki: 10.0, integral: 0.0, max_torque: 200.0 };
        assert_eq!(l.torque(250.0, 1e-3), 0.0);
        assert!(l.torque(310.0, 1e-3) > 9.9);
        assert_eq!(l.torque(1000.0, 1e-3), 200.0);
    }
}
