//! Poppet valves: cam lift law, discharge-coefficient tables and reference areas
//! (architecture §4.6, Heywood 1988 §6.3).
//!
//! # Cam event and lift
//!
//! The cam profile is a symmetric event of total duration [`LiftLaw::duration`] starting at
//! [`LiftLaw::opening`] (both measured in crank angle, cam event *including* its ramps). Its
//! half-duration is `H = duration / 2`; for `u` measured from the start of the event:
//!
//! 1. **Lash take-up ramp** `0 ≤ u ≤ R` (`R = ramp_duration`): constant velocity, lift from 0 to
//!    `ramp_height` (`h_r`). Slope `h_r / R`.
//! 2. **Main event** `R ≤ u ≤ H`: quintic polynomial in `τ = (u − R)/(H − R)` with lift `h_r` and
//!    slope `h_r/R` (continuous with the ramp) at `τ = 0`, lift `max_lift` with zero slope and
//!    zero acceleration at `τ = 1`. Acceleration is zero at both ends, so the profile is C² at the
//!    ramp junction and at the peak.
//! 3. The closing side mirrors the opening side (`u > H` uses `duration − u`): the event is
//!    symmetric about its midpoint by default **[S]**.
//!
//! The cam lift is `cam(θ)`. The valve lift is `max(cam(θ) − lash, 0)`: the lash is taken up
//! before the valve moves. The valve lift is therefore C¹ everywhere except where the cam crosses
//! the lash value. There the slope jumps from 0 to the cam slope, which is the physical velocity
//! jump of valve-train impact. The seating velocity is the cam slope at the lash crossing on the
//! closing side; with `lash < ramp_height` it equals `ramp_height / ramp_duration`, which is small
//! and finite by design.
//!
//! Preconditions: `0 ≤ lash`, `0 ≤ ramp_height ≤ max_lift`, `0 < ramp_duration < duration / 2`,
//! `duration < cycle_angle`.
//!
//! # Discharge coefficients and areas
//!
//! The curtain area `A_R = π d_inner L` is capped by the port area `π/4 (d_inner² − d_stem²)`,
//! where `d_inner = head_diameter − 2 · seat_width` is the inner seat diameter. Using the inner
//! seat diameter for the curtain area is a deliberate choice **[S]**: the curtain opens at the
//! seat, and the head diameter overstates the flow path (value to verify against Heywood §6.3).
//! The discharge coefficient `C_D(L/d)` is tabulated, with `d` the head diameter **[SE]**.
//!
//! Angles are in radians and lifts in metres in the raw `f64` functions.

use crate::units::{Angle, Length, Mass};
use std::f64::consts::PI;

/// Valve group: intake or exhaust.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ValveKind {
    /// Intake valve.
    Intake,
    /// Exhaust valve.
    Exhaust,
}

/// Cam lift law of one valve group, including lash take-up ramps.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LiftLaw {
    /// Crank angle at which the cam event (including its ramps) starts.
    pub opening: Angle,
    /// Total cam-event duration, ramps included (crank angle).
    pub duration: Angle,
    /// Peak cam lift, before the lash is subtracted. Peak valve lift is `max_lift − lash`.
    pub max_lift: Length,
    /// Valve-train lash (clearance between cam and follower, closed when lift is 0).
    pub lash: Length,
    /// Cam lift reached at the end of each lash take-up ramp.
    pub ramp_height: Length,
    /// Crank-angle duration of each lash take-up ramp.
    pub ramp_duration: Angle,
    /// Length of one engine cycle: 720° for four-stroke, 360° for two-stroke.
    pub cycle_angle: Angle,
}

impl LiftLaw {
    /// Half of the cam-event duration (raw radians).
    #[inline]
    fn half(&self) -> f64 {
        0.5 * self.duration.si()
    }

    /// Local event coordinate `u ∈ [0, duration]` for a crank angle `theta` (rad), or `None` if
    /// `theta` (modulo the cycle) lies outside the cam event. Handles wrap-around at the cycle end.
    fn local_phase(&self, theta: f64) -> Option<f64> {
        let cycle = self.cycle_angle.si();
        let start = self.opening.si();
        let d = self.duration.si();
        let base = crate::units::wrap(theta, cycle);
        for x in [base - cycle, base, base + cycle] {
            let u = x - start;
            if (0.0..=d).contains(&u) {
                return Some(u);
            }
        }
        None
    }

    /// Cam lift and its slope with respect to the event coordinate `u ∈ [0, duration]`.
    /// Returns `(lift in m, d lift / d u in m/rad)`.
    fn cam(&self, u: f64) -> (f64, f64) {
        let h = self.half();
        let r = self.ramp_duration.si().max(f64::MIN_POSITIVE);
        let hr = self.ramp_height.si();
        let peak = self.max_lift.si();
        let mirrored = u > h;
        let v = if mirrored { self.duration.si() - u } else { u };
        let sign = if mirrored { -1.0 } else { 1.0 };
        if v <= r {
            return (hr * v / r, sign * hr / r);
        }
        let delta = h - r;
        let tau = ((v - r) / delta).clamp(0.0, 1.0);
        // Quintic with value hr, slope w (per tau), zero curvature at tau = 0,
        // and value peak, zero slope, zero curvature at tau = 1.
        let w = hr / r * delta;
        let dd = peak - hr;
        let c3 = -6.0 * w + 10.0 * dd;
        let c4 = 8.0 * w - 15.0 * dd;
        let c5 = 3.0 * (2.0 * dd - w);
        let lift = hr + tau * (w + tau * tau * (c3 + tau * (c4 + tau * c5)));
        let slope_tau = w + tau * tau * (3.0 * c3 + tau * (4.0 * c4 + 5.0 * c5 * tau));
        (lift, sign * slope_tau / delta)
    }

    /// Cam lift at crank angle `theta` (rad), wrapped modulo the cycle. Zero outside the event.
    fn cam_at(&self, theta: f64) -> Option<(f64, f64)> {
        self.local_phase(theta).map(|u| self.cam(u))
    }

    /// Valve lift in metres at crank angle `theta` (rad), wrapped modulo `cycle_angle`:
    /// `max(cam − lash, 0)`.
    pub fn lift(&self, theta: f64) -> f64 {
        match self.cam_at(theta) {
            Some((cam, _)) => (cam - self.lash.si()).max(0.0),
            None => 0.0,
        }
    }

    /// Valve lift derivative `dL/dθ` in m/rad. Zero while the valve is closed.
    pub fn dlift_dtheta(&self, theta: f64) -> f64 {
        match self.cam_at(theta) {
            Some((cam, slope)) if cam > self.lash.si() => slope,
            _ => 0.0,
        }
    }

    /// True when the valve lifts off its seat at crank angle `theta` (rad).
    pub fn is_open(&self, theta: f64) -> bool {
        self.lift(theta) > 0.0
    }

    /// Crank angle at which the valve lifts off its seat (absolute, not wrapped), i.e. where the
    /// cam crosses the lash value on the opening side. Returns the event midpoint when the lash is
    /// never taken up (`lash ≥ max_lift`).
    pub fn valve_opening(&self) -> Angle {
        Angle::new(self.opening.si() + self.opening_phase())
    }

    /// Crank angle at which the valve seats (absolute, not wrapped), i.e. where the cam falls back
    /// to the lash value on the closing side.
    pub fn closing(&self) -> Angle {
        Angle::new(self.opening.si() + self.closing_phase())
    }

    /// Seating velocity `|dL/dθ|` at closing, in m/rad. Zero when the valve never opens.
    pub fn seating_velocity(&self) -> f64 {
        let u = self.closing_phase();
        if self.lash.si() >= self.max_lift.si() {
            return 0.0;
        }
        self.cam(u).1.abs()
    }

    /// Event coordinate where the valve lifts off (opening side), by bisection on the cam lift.
    fn opening_phase(&self) -> f64 {
        let lash = self.lash.si();
        let peak = self.max_lift.si();
        if lash >= peak {
            return self.half();
        }
        if lash <= 0.0 {
            return 0.0;
        }
        bisect(0.0, self.half(), |u| self.cam(u).0 - lash)
    }

    /// Event coordinate where the valve seats (closing side), by bisection on the cam lift.
    fn closing_phase(&self) -> f64 {
        let lash = self.lash.si();
        let peak = self.max_lift.si();
        let d = self.duration.si();
        if lash >= peak {
            return self.half();
        }
        if lash <= 0.0 {
            return d;
        }
        bisect(self.half(), d, |u| self.cam(u).0 - lash)
    }
}

/// Bisection for a sign change of `f` on `[lo, hi]` (`f(lo) > 0 ≥ f(hi)` or the reverse).
fn bisect(mut lo: f64, mut hi: f64, f: impl Fn(f64) -> f64) -> f64 {
    let f_lo = f(lo);
    for _ in 0..80 {
        let mid = 0.5 * (lo + hi);
        if (f(mid) > 0.0) == (f_lo > 0.0) {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    0.5 * (lo + hi)
}

/// Discharge coefficient as a function of `L/d` (the valve lift over the head diameter),
/// by linear interpolation of `(L/d, C_D)` points, clamped outside the table.
#[derive(Debug, Clone, PartialEq)]
pub struct CdTable {
    /// Points `(L/d, C_D)`, sorted by increasing `L/d`.
    pub points: Vec<(f64, f64)>,
}

impl CdTable {
    /// Indicative intake-valve discharge coefficients **[SE]**.
    ///
    /// Shape from Heywood (1988) §6.3 and Blair (1999) (flow-coefficient curves of poppet valves
    /// with a 45° seat). The numerical values are indicative and must be checked against those
    /// sources (value to verify against Blair 1999 and Heywood 1988 fig. 6-x).
    pub fn default_intake() -> Self {
        Self {
            points: vec![
                (0.00, 0.00),
                (0.05, 0.25),
                (0.10, 0.40),
                (0.15, 0.52),
                (0.20, 0.60),
                (0.30, 0.72),
                (0.40, 0.78),
                (0.60, 0.84),
                (1.00, 0.87),
            ],
        }
    }

    /// Indicative exhaust-valve discharge coefficients **[SE]**, lower than intake at equal `L/d`
    /// because of the hotter, less tapered port (value to verify against Blair 1999).
    pub fn default_exhaust() -> Self {
        Self {
            points: vec![
                (0.00, 0.00),
                (0.05, 0.22),
                (0.10, 0.36),
                (0.15, 0.46),
                (0.20, 0.54),
                (0.30, 0.66),
                (0.40, 0.72),
                (0.60, 0.78),
                (1.00, 0.80),
            ],
        }
    }

    /// Constant `C_D = 1`, used when tables are disabled (architecture §16).
    pub fn unity() -> Self {
        Self {
            points: vec![(0.0, 1.0), (1.0, 1.0)],
        }
    }

    /// Discharge coefficient at `l_over_d = L/d`. Linear between points, clamped outside.
    /// An empty table returns 1.0.
    pub fn cd(&self, l_over_d: f64) -> f64 {
        let pts = &self.points;
        let (first, last) = match (pts.first(), pts.last()) {
            (Some(f), Some(l)) => (*f, *l),
            _ => return 1.0,
        };
        if l_over_d <= first.0 {
            return first.1;
        }
        if l_over_d >= last.0 {
            return last.1;
        }
        for w in pts.windows(2) {
            let (x0, y0) = w[0];
            let (x1, y1) = w[1];
            if l_over_d <= x1 {
                if x1 <= x0 {
                    return y1;
                }
                return y0 + (y1 - y0) * (l_over_d - x0) / (x1 - x0);
            }
        }
        last.1
    }
}

/// One poppet valve: geometry, position in the head plane and cam-phase modifiers.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Valve {
    /// Intake or exhaust.
    pub kind: ValveKind,
    /// Head (valve disc) diameter.
    pub head_diameter: Length,
    /// Seat width (annulus between the head edge and the inner seat diameter).
    pub seat_width: Length,
    /// Stem diameter.
    pub stem_diameter: Length,
    /// Valve-train mass, for impact and thermal models.
    pub mass: Mass,
    /// Position of the valve centre in the head plane (x), origin on the bore axis.
    pub x: Length,
    /// Position of the valve centre in the head plane (y).
    pub y: Length,
    /// Multiplicative factor on the cam lift (valve deactivation uses 0), dimensionless.
    pub lift_scale: f64,
    /// Crank-angle shift applied to the cam profile for this valve (swirl, cam dispersion).
    pub phase_offset: Angle,
}

impl Valve {
    /// Inner seat diameter `d_inner = head_diameter − 2 · seat_width` in metres (raw SI).
    #[inline]
    pub fn inner_diameter(&self) -> f64 {
        self.head_diameter.si() - 2.0 * self.seat_width.si()
    }

    /// Reference (flow) area in m² at valve lift `lift` (m): the curtain area `π d_inner L`
    /// capped by the port area `π/4 (d_inner² − d_stem²)`. Negative lift is treated as zero.
    pub fn reference_area(&self, lift: f64) -> f64 {
        let d_in = self.inner_diameter();
        let d_st = self.stem_diameter.si();
        let curtain = PI * d_in * lift.max(0.0);
        let port = 0.25 * PI * (d_in * d_in - d_st * d_st);
        curtain.min(port)
    }

    /// Effective flow area `C_D(L/d) · A_R(L)` in m², with `d` the head diameter.
    pub fn effective_area(&self, lift: f64, cd: &CdTable) -> f64 {
        let l_over_d = lift.max(0.0) / self.head_diameter.si();
        self.reference_area(lift) * cd.cd(l_over_d)
    }

    /// Lift of this valve at crank angle `theta` (rad): `lift_scale · law(θ − phase_offset)`, in m.
    pub fn lift(&self, law: &LiftLaw, theta: f64) -> f64 {
        self.lift_scale * law.lift(theta - self.phase_offset.si())
    }

    /// Lift derivative of this valve at crank angle `theta` (rad), in m/rad.
    pub fn dlift_dtheta(&self, law: &LiftLaw, theta: f64) -> f64 {
        self.lift_scale * law.dlift_dtheta(theta - self.phase_offset.si())
    }

    /// Valve head (face) area `π/4 d²` in m².
    pub fn face_area(&self) -> f64 {
        0.25 * PI * self.head_diameter.si() * self.head_diameter.si()
    }

    /// Annular seat contact area `π/4 (d² − d_inner²)` in m², used by the seat heat-transfer model.
    pub fn seat_contact_area(&self) -> f64 {
        let d = self.head_diameter.si();
        let di = self.inner_diameter();
        0.25 * PI * (d * d - di * di)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn law() -> LiftLaw {
        LiftLaw {
            opening: Angle::from_deg(350.0),
            duration: Angle::from_deg(240.0),
            max_lift: Length::from_mm(10.0),
            lash: Length::from_mm(0.25),
            ramp_height: Length::from_mm(0.5),
            ramp_duration: Angle::from_deg(20.0),
            cycle_angle: Angle::from_deg(720.0),
        }
    }

    fn valve() -> Valve {
        Valve {
            kind: ValveKind::Intake,
            head_diameter: Length::from_mm(33.0),
            seat_width: Length::from_mm(2.0),
            stem_diameter: Length::from_mm(6.0),
            mass: Mass::from_g(60.0),
            x: Length::from_mm(-12.0),
            y: Length::from_mm(15.0),
            lift_scale: 1.0,
            phase_offset: Angle::ZERO,
        }
    }

    #[test]
    fn peak_lift_is_max_minus_lash() {
        let l = law();
        let centre = l.opening.si() + 0.5 * l.duration.si();
        assert!((l.lift(centre) - (l.max_lift.si() - l.lash.si())).abs() < 1e-12);
        let mut peak: f64 = 0.0;
        for k in 0..=4800 {
            let th = l.opening.si() + k as f64 * l.duration.si() / 4800.0;
            peak = peak.max(l.lift(th));
        }
        assert!((peak - (l.max_lift.si() - l.lash.si())).abs() < 1e-9);
    }

    #[test]
    fn zero_outside_event_and_when_closed() {
        let l = law();
        let before = l.opening.si() - Angle::from_deg(5.0).si();
        let after = l.opening.si() + l.duration.si() + Angle::from_deg(5.0).si();
        assert_eq!(l.lift(before), 0.0);
        assert_eq!(l.lift(after), 0.0);
        assert_eq!(l.dlift_dtheta(before), 0.0);
        assert!(!l.is_open(before));
        assert!(l.is_open(l.opening.si() + 0.5 * l.duration.si()));
    }

    #[test]
    fn wraps_over_cycle_end() {
        let mut l = law();
        l.opening = Angle::from_deg(650.0);
        let th = Angle::from_deg(710.0).si(); // 650 + 60, inside the event
        let wrapped = Angle::from_deg(710.0 - 720.0).si();
        assert!(l.lift(th) > 0.0);
        assert!((l.lift(th) - l.lift(wrapped)).abs() < 1e-15);
        assert!((l.lift(th) - l.lift(th + 4.0 * PI)).abs() < 1e-15);
        assert!((l.dlift_dtheta(th) - l.dlift_dtheta(wrapped)).abs() < 1e-15);
    }

    #[test]
    fn lift_is_continuous_and_derivative_matches_fd() {
        let mut l = law();
        l.lash = Length::ZERO; // no lash crossing: the whole profile is smooth
        let h = 1e-7;
        let t0 = l.opening.si();
        let d = l.duration.si();
        let knots = [
            l.ramp_duration.si(),
            0.5 * d,
            d - l.ramp_duration.si(),
        ];
        for &k in &knots {
            let left = l.dlift_dtheta(t0 + k - 1e-7);
            let right = l.dlift_dtheta(t0 + k + 1e-7);
            assert!((left - right).abs() < 1e-5, "slope jump at knot {k}: {left} vs {right}");
            let vl = l.lift(t0 + k - 1e-7);
            let vr = l.lift(t0 + k + 1e-7);
            assert!((vl - vr).abs() < 1e-9);
        }
        let mut max_slope: f64 = 0.0;
        for k in 1..400 {
            let th = t0 + k as f64 * d / 400.0 + 0.0013;
            let fd = (l.lift(th + h) - l.lift(th - h)) / (2.0 * h);
            max_slope = max_slope.max(fd.abs());
            assert!((l.dlift_dtheta(th) - fd).abs() < 1e-6 * (1.0 + max_slope), "th={th}");
        }
    }

    #[test]
    fn seating_velocity_is_small_and_finite() {
        let l = law();
        let v = l.seating_velocity();
        // Seat is reached on the closing ramp: slope = ramp_height / ramp_duration.
        let ramp_slope = l.ramp_height.si() / l.ramp_duration.si();
        assert!(v.is_finite());
        assert!((v - ramp_slope).abs() < 1e-9 * ramp_slope);
        // Crossing points: opening at 10 deg into the event, closing at 10 deg before the end.
        assert!((l.valve_opening().si() - Angle::from_deg(360.0).si()).abs() < 1e-7);
        assert!((l.closing().si() - Angle::from_deg(580.0).si()).abs() < 1e-7);
        // Lift is zero just after closing.
        assert_eq!(l.lift(l.closing().si() + 1e-6), 0.0);
        assert!(l.lift(l.closing().si() - 1e-6) > 0.0);
    }

    #[test]
    fn cd_table_interpolates_and_clamps() {
        let t = CdTable::default_intake();
        assert_eq!(t.cd(-1.0), 0.0);
        assert_eq!(t.cd(5.0), 0.87);
        assert!((t.cd(0.075) - 0.325).abs() < 1e-12);
        assert_eq!(CdTable::unity().cd(0.3), 1.0);
    }

    #[test]
    fn reference_area_is_capped_by_port() {
        let v = valve();
        let small = v.reference_area(0.001);
        assert!((small - PI * v.inner_diameter() * 0.001).abs() < 1e-15);
        let big = v.reference_area(0.05);
        let port = 0.25 * PI * (v.inner_diameter().powi(2) - 0.006f64.powi(2));
        assert!((big - port).abs() < 1e-15);
    }

    #[test]
    fn identical_valves_add_up() {
        let v = valve();
        let cd = CdTable::default_intake();
        let single = v.effective_area(0.008, &cd);
        let total: f64 = (0..4).map(|_| v.effective_area(0.008, &cd)).sum();
        assert!((total - 4.0 * single).abs() < 1e-15);
        assert!(single > 0.0);
    }

    #[test]
    fn valve_areas() {
        let v = valve();
        let d = 0.033f64;
        assert!((v.face_area() - PI * d * d / 4.0).abs() < 1e-15);
        assert!((v.seat_contact_area() - PI / 4.0 * (d * d - 0.029f64.powi(2))).abs() < 1e-15);
    }
}
