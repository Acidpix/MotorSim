//! Engine loads (architecture §4.9).

/// Standard gravity, m/s² (CGPM 1901, exact).
pub const G0: f64 = 9.806_65;

/// Largest number of forward gears.
pub const MAX_GEARS: usize = 8;

/// Tyre–road adhesion limiting the brakes, dry asphalt (typical, 0.7–0.9).
const MU_BRAKES: f64 = 0.8;

/// Body and gearing of a vehicle. The wheels do not slip and the transmission has no friction loss **[S]**.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Vehicle {
    /// Vehicle mass with its driver, kg.
    pub mass: f64,
    /// Wheel rolling radius, m.
    pub wheel_radius: f64,
    /// Overall ratio engine speed / wheel speed of every gear (gear × final drive); 0 after the last.
    pub ratios: [f64; MAX_GEARS],
    /// Rolling resistance coefficient (≈ 0.010–0.015 for car tyres on asphalt, Gillespie 1992 §4, typical).
    pub crr: f64,
    /// Drag area C_x·S, m².
    pub cd_area: f64,
    /// Road grade angle, rad (positive uphill).
    pub grade: f64,
    /// Air density, kg/m³.
    pub air_density: f64,
    /// Torsional stiffness of the driven axle, at the wheels, N·m/rad.
    pub stiffness: f64,
    /// Torsional damping of the driven axle, at the wheels, N·m·s/rad.
    pub damping: f64,
}

impl Vehicle {
    /// Number of forward gears.
    pub fn gears(&self) -> usize {
        self.ratios.iter().take_while(|r| **r > 0.0).count()
    }

    /// Overall ratio of a gear (1-based), `None` in neutral.
    pub fn ratio(&self, gear: usize) -> Option<f64> {
        self.ratios.get(gear.checked_sub(1)?).copied().filter(|r| *r > 0.0)
    }

    /// Road resistance at the speed `v` (m/s, ≥ 0): rolling, grade and drag, N.
    pub fn resistance(&self, v: f64) -> f64 {
        self.mass * G0 * (self.crr * self.grade.cos() + self.grade.sin()) + 0.5 * self.air_density * self.cd_area * v * v
    }

    /// Vehicle translational inertia seen at the crankshaft with the clutch closed, kg·m².
    pub fn equivalent_inertia(&self, gear: usize) -> f64 {
        self.ratio(gear).map_or(0.0, |i| self.mass * (self.wheel_radius / i).powi(2))
    }
}

/// A vehicle rolling behind the engine: friction clutch, gearbox, elastic axle and vehicle mass.
///
/// The clutch and the axle are a spring and a damper in series with dry friction: the twist grows
/// with the speed difference until the torque reaches what the clutch can carry, then the clutch
/// slips at that torque. The vehicle has its own speed; its mass reaches the crankshaft only through
/// the transmitted torque. The clutch is automatic (closes with engine speed, like a centrifugal
/// clutch) and gears change without torque interruption, like a double-clutch gearbox **[S]**.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Drive {
    /// Body and gearing.
    pub vehicle: Vehicle,
    /// Selected gear, 0 = neutral.
    pub gear: usize,
    /// Brake pedal, 0..1.
    pub brake: f64,
    /// Largest torque of the closed clutch, at the crankshaft, N·m.
    pub clutch_capacity: f64,
    /// Engine speeds at which the clutch starts to bite and is fully closed, rad/s.
    pub clutch_speeds: (f64, f64),
    /// State: vehicle speed, m/s.
    speed: f64,
    /// State: twist of the transmission seen at the crankshaft, rad.
    twist: f64,
}

impl Drive {
    /// Vehicle at rest in neutral.
    pub fn new(vehicle: Vehicle, clutch_capacity: f64, clutch_speeds: (f64, f64)) -> Self {
        Drive { vehicle, gear: 0, brake: 0.0, clutch_capacity, clutch_speeds, speed: 0.0, twist: 0.0 }
    }

    /// Vehicle speed, m/s.
    pub fn speed(&self) -> f64 {
        self.speed
    }

    /// Engine speed at which the clutch would not slip in the current gear, rad/s.
    pub fn synchronous_speed(&self) -> Option<f64> {
        self.vehicle.ratio(self.gear).map(|i| self.speed / self.vehicle.wheel_radius * i)
    }

    /// Takes over the motion of `old` (settings or gear changed while rolling). The transmitted
    /// torque is continuous through a gear change.
    pub fn resume(&mut self, old: &Drive) {
        self.speed = old.speed;
        self.twist = match (old.vehicle.ratio(old.gear), self.vehicle.ratio(self.gear)) {
            (Some(a), Some(b)) => old.twist * (old.vehicle.stiffness / (a * a)) / (self.vehicle.stiffness / (b * b)),
            _ => 0.0,
        };
    }

    /// Torque the clutch can carry at the engine speed `omega`, N·m.
    fn capacity(&self, omega: f64) -> f64 {
        let (a, b) = self.clutch_speeds;
        let x = ((omega - a) / (b - a)).clamp(0.0, 1.0);
        self.clutch_capacity * x * x * (3.0 - 2.0 * x)
    }

    /// Torque taken from the crankshaft at speed `omega`; `dt` advances the vehicle and the twist.
    fn torque(&mut self, omega: f64, dt: f64) -> f64 {
        let v = &self.vehicle;
        let (mut torque, mut force) = (0.0, 0.0);
        if let Some(i) = v.ratio(self.gear) {
            // Axle stiffness and damping seen at the crankshaft.
            let (k, c) = (v.stiffness / (i * i), v.damping / (i * i));
            let slip = omega - self.speed / v.wheel_radius * i;
            let twist = self.twist + slip * dt;
            let elastic = k * twist + c * slip;
            let cap = self.capacity(omega);
            torque = elastic.clamp(-cap, cap);
            // Slipping: the spring keeps the twist that gives the friction torque.
            self.twist = if torque == elastic { twist } else { (torque - c * slip) / k };
            force = torque * i / v.wheel_radius;
        }
        // The vehicle never rolls backwards: at rest the driver holds it **[S]**.
        let brakes = self.brake.clamp(0.0, 1.0) * MU_BRAKES * v.mass * G0;
        self.speed = (self.speed + dt * (force - v.resistance(self.speed) - brakes) / v.mass).max(0.0);
        torque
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
    /// Brake of constant torque. It only opposes the rotation (smoothed over 1 rad/s at standstill **[S]**).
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
    /// Vehicle behind a clutch and a gearbox.
    Vehicle(Drive),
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
            Load::Brake { torque } => *torque * omega.tanh(),
            Load::SpeedPi { target, kp, ki, integral, max_torque } => {
                let e = omega - *target;
                let unclamped = *kp * e + *integral + *ki * e * dt;
                // Anti-windup: integrate only while not saturated.
                if unclamped > 0.0 && unclamped < *max_torque {
                    *integral += *ki * e * dt;
                }
                (*kp * e + *integral).clamp(0.0, *max_torque)
            }
            Load::Vehicle(d) => d.torque(omega, dt),
            Load::Free => 0.0,
        }
    }

    /// Torque without advancing controller state (for intermediate integration stages).
    pub fn torque_peek(&self, omega: f64) -> f64 {
        let mut copy = *self;
        copy.torque(omega, 0.0)
    }

    /// Cooling air speed implied by the load (vehicle speed), m/s.
    pub fn air_speed(&self) -> f64 {
        match self {
            Load::Vehicle(d) => d.speed,
            _ => 0.0,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn car() -> Drive {
        let mut ratios = [0.0; MAX_GEARS];
        ratios[..3].copy_from_slice(&[14.0, 8.0, 5.0]);
        let v = Vehicle { mass: 1200.0, wheel_radius: 0.3, ratios, crr: 0.012, cd_area: 0.65, grade: 0.0, air_density: 1.2, stiffness: 20_000.0, damping: 100.0 };
        Drive::new(v, 300.0, (120.0, 240.0))
    }

    /// Rotor of inertia `j` with a constant torque against the load; returns the final speed.
    fn spin(l: &mut Load, mut w: f64, torque: f64, j: f64, time: f64) -> f64 {
        let dt = 1.0 / 48_000.0;
        for _ in 0..(time / dt) as usize {
            let a = |w: f64| (torque - l.torque_peek(w)) / j;
            let a0 = a(w);
            w += 0.5 * dt * (a0 + a(w + dt * a0));
            l.torque(w, dt);
        }
        w
    }

    fn drive(l: &Load) -> Drive {
        match l {
            Load::Vehicle(d) => *d,
            _ => unreachable!(),
        }
    }

    #[test]
    fn road_resistance_terms() {
        let mut v = car().vehicle;
        assert!((v.resistance(10.0) - (1200.0 * G0 * 0.012 + 0.5 * 1.2 * 0.65 * 100.0)).abs() < 1e-9);
        v.grade = 0.1;
        assert!((v.resistance(0.0) - 1200.0 * G0 * (0.012 * 0.1f64.cos() + 0.1f64.sin())).abs() < 1e-9);
        assert!((v.equivalent_inertia(2) - 1200.0 * (0.3 / 8.0f64).powi(2)).abs() < 1e-12);
        assert_eq!((v.gears(), v.ratio(0), v.ratio(4)), (3, None, None));
    }

    /// Clutch closed: engine and vehicle accelerate as one inertia J + m (r/i)².
    #[test]
    fn closed_clutch_accelerates_the_whole_mass() {
        let mut d = car();
        d.gear = 2;
        d.speed = 300.0 / 8.0 * 0.3;
        let mut l = Load::Vehicle(d);
        let w1 = spin(&mut l, 300.0, 100.0, 0.15, 1.0);
        let d = drive(&l);
        assert!((d.synchronous_speed().unwrap() / w1 - 1.0).abs() < 2e-3, "slip");
        let v = &d.vehicle;
        let road = v.resistance(0.5 * (11.25 + d.speed)) * 0.3 / 8.0;
        let expected = 300.0 + (100.0 - road) / (0.15 + v.equivalent_inertia(2));
        assert!((w1 - 300.0) / (expected - 300.0) > 0.98 && (w1 - 300.0) / (expected - 300.0) < 1.02, "{w1} for {expected}");
    }

    /// Top speed: the drag, rolling and grade force equals the wheel force.
    #[test]
    fn steady_speed_balances_the_road() {
        let mut d = car();
        d.gear = 3;
        d.speed = 30.0;
        d.vehicle.mass = 50.0; // reaches its steady speed quickly
        let mut l = Load::Vehicle(d);
        spin(&mut l, 500.0, 60.0, 0.15, 20.0);
        let d = drive(&l);
        assert!((d.vehicle.resistance(d.speed) * 0.3 / 5.0 / 60.0 - 1.0).abs() < 1e-3);
    }

    /// Pulling away from rest, then changing up: the torque never exceeds the clutch, the engine
    /// stays between the biting speed and its speed before the change, and the clutch ends locked.
    #[test]
    fn pulls_away_and_changes_gear() {
        let mut d = car();
        d.gear = 1;
        let mut l = Load::Vehicle(d);
        let w = spin(&mut l, 100.0, 150.0, 0.15, 3.0);
        assert!(drive(&l).speed > 5.0 && w > 240.0, "{w}");
        let old = drive(&l);
        let mut d = old;
        d.gear = 2;
        d.resume(&old);
        assert_eq!(d.speed, old.speed);
        l = Load::Vehicle(d);
        let mut w2 = w;
        for _ in 0..200 {
            w2 = spin(&mut l, w2, 150.0, 0.15, 0.01);
            assert!(l.torque_peek(w2).abs() <= 300.0 && w2 > 120.0 && w2 <= w * 1.01);
        }
        assert!((drive(&l).synchronous_speed().unwrap() / w2 - 1.0).abs() < 0.01);
    }

    /// Neutral takes no torque; brakes stop the vehicle and hold it on a slope.
    #[test]
    fn neutral_and_brakes() {
        let mut d = car();
        d.speed = 20.0;
        d.vehicle.grade = 0.1;
        d.brake = 1.0;
        let mut l = Load::Vehicle(d);
        assert_eq!(l.torque_peek(400.0), 0.0);
        spin(&mut l, 300.0, 0.0, 0.15, 4.0);
        assert_eq!(drive(&l).speed, 0.0);
    }

    #[test]
    fn brake_only_opposes_the_rotation() {
        let l = Load::Brake { torque: 80.0 };
        assert_eq!(l.torque_peek(0.0), 0.0);
        assert!((l.torque_peek(200.0) - 80.0).abs() < 1e-9 && l.torque_peek(-200.0) < -79.0);
    }

    #[test]
    fn pi_controller_brakes_overspeed_only() {
        let mut l = Load::SpeedPi { target: 300.0, kp: 1.0, ki: 10.0, integral: 0.0, max_torque: 200.0 };
        assert_eq!(l.torque(250.0, 1e-3), 0.0);
        assert!(l.torque(310.0, 1e-3) > 9.9);
        assert_eq!(l.torque(1000.0, 1e-3), 200.0);
    }
}
