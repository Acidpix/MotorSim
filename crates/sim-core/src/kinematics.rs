//! Exact slider-crank kinematics (architecture §4.1, Heywood 1988 §2.2).
//!
//! Geometry: crank radius `r = stroke / 2`, connecting-rod length `l`, gudgeon-pin offset `e`
//! (cylinder axis shifted by `e` from the crank axis), bore `B`, piston area `A_p = π B² / 4`.
//! The piston-pin position measured along the cylinder axis from the crank axis is
//!
//! `s(θ) = r cos θ + sqrt(l² − (r sin θ − e)²)`,
//!
//! and the rod angle β satisfies `sin β = (r sin θ − e) / l` (Heywood eq. 2.2–2.4).
//!
//! Conventions:
//! - θ is the crank angle in radians. For `e = 0`, θ = 0 is top dead centre (TDC) and θ = π is
//!   bottom dead centre (BDC). With a pin offset the geometric TDC lies at [`SliderCrank::tdc_angle`],
//!   which is not zero in general.
//! - Hot functions take and return raw `f64` in SI units (m, m², m³, rad, m/rad, ...).
//! - Displacement with a pin offset is the true stroke `s_max − s_min` (Heywood eq. 2.6 generalised
//!   to offset cranks); with `e = 0` it reduces to `A_p · 2r`.

use crate::{t, tf};
use crate::units::Length;
use std::f64::consts::PI;

/// Name of a dimension or of a counted part, as an error message shows it. The errors keep the
/// identifier.
pub(crate) fn quantity_name(id: &'static str) -> &'static str {
    match id {
        "bore" => t!("bore"),
        "stroke" => t!("stroke"),
        "rod_length" => t!("rod length"),
        "pin_offset" => t!("pin offset"),
        "intake valves" => t!("intake valves"),
        "exhaust valves" => t!("exhaust valves"),
        "spark plugs" => t!("spark plugs"),
        "intake diameter" => t!("intake diameter"),
        "exhaust diameter" => t!("exhaust diameter"),
        "min bridge" => t!("minimum bridge"),
        "plug hole diameter" => t!("plug hole diameter"),
        other => other,
    }
}

/// Errors raised when building a [`SliderCrank`].
#[derive(Debug, thiserror::Error, PartialEq)]
pub enum KinematicsError {
    /// A dimension that must be strictly positive is not.
    #[error("{}", tf!("{name} must be strictly positive, got {value} m", name = quantity_name(.name), value = .value))]
    NonPositive {
        /// Name of the offending parameter.
        name: &'static str,
        /// Offending value in SI units.
        value: f64,
    },
    /// A value that must be finite is NaN or infinite.
    #[error("{}", tf!("{name} must be finite, got {value}", name = quantity_name(.name), value = .value))]
    NonFinite {
        /// Name of the offending parameter.
        name: &'static str,
        /// Offending value.
        value: f64,
    },
    /// The connecting rod is not longer than crank radius plus pin offset.
    #[error("{}", tf!("connecting rod too short: l = {rod} m must exceed crank radius + |pin offset| = {min} m", rod = .rod, min = .min))]
    RodTooShort {
        /// Connecting-rod length in metres.
        rod: f64,
        /// Minimum admissible rod length (`r + |e|`) in metres.
        min: f64,
    },
    /// The compression ratio must be greater than 1.
    #[error("{}", tf!("compression ratio must be greater than 1, got {r}", r = .0))]
    CompressionRatio(f64),
}

/// Piston position and chamber volume at one crank angle (see [`SliderCrank::motion`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PistonMotion {
    /// Distance from top dead centre, m.
    pub distance: f64,
    /// `ds/dθ` of the pin position, m/rad.
    pub ds: f64,
    /// `d²s/dθ²`, m/rad².
    pub d2s: f64,
    /// Chamber volume, m³.
    pub volume: f64,
    /// `dV/dθ`, m³/rad.
    pub dvolume: f64,
}

/// Slider-crank mechanism of one cylinder.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct SliderCrank {
    /// Cylinder bore `B`.
    pub bore: Length,
    /// Full stroke (twice the crank radius).
    pub stroke: Length,
    /// Connecting-rod length `l` (centre-to-centre).
    pub rod_length: Length,
    /// Gudgeon-pin offset `e` (signed; zero for an in-line crank).
    pub pin_offset: Length,
    /// Geometric compression ratio `ε = (V_d + V_c) / V_c`.
    pub compression_ratio: f64,
}

impl SliderCrank {
    /// Builds a validated slider-crank.
    ///
    /// Requires positive bore, stroke, rod length, finite pin offset, compression ratio > 1 and
    /// `l > r + |e|` (so that the square root in [`SliderCrank::s`] stays positive for every θ).
    pub fn new(
        bore: Length,
        stroke: Length,
        rod_length: Length,
        pin_offset: Length,
        compression_ratio: f64,
    ) -> Result<Self, KinematicsError> {
        for (name, v) in [
            ("bore", bore.si()),
            ("stroke", stroke.si()),
            ("rod_length", rod_length.si()),
        ] {
            if !(v > 0.0 && v.is_finite()) {
                return Err(KinematicsError::NonPositive { name, value: v });
            }
        }
        if !pin_offset.si().is_finite() {
            return Err(KinematicsError::NonFinite {
                name: "pin_offset",
                value: pin_offset.si(),
            });
        }
        if !(compression_ratio > 1.0 && compression_ratio.is_finite()) {
            return Err(KinematicsError::CompressionRatio(compression_ratio));
        }
        let crank = Self {
            bore,
            stroke,
            rod_length,
            pin_offset,
            compression_ratio,
        };
        let min = crank.crank_radius() + crank.e().abs();
        if crank.l().is_nan() || crank.l() <= min {
            return Err(KinematicsError::RodTooShort {
                rod: crank.l(),
                min,
            });
        }
        Ok(crank)
    }

    /// Crank radius `r = stroke / 2` in metres.
    #[inline]
    pub fn crank_radius(&self) -> f64 {
        0.5 * self.stroke.si()
    }

    /// Piston area `A_p = π B² / 4` in m².
    #[inline]
    pub fn piston_area(&self) -> f64 {
        PI * self.bore.si() * self.bore.si() * 0.25
    }

    /// Pin offset `e` in metres (raw SI).
    #[inline]
    fn e(&self) -> f64 {
        self.pin_offset.si()
    }

    /// Rod length `l` in metres (raw SI).
    #[inline]
    fn l(&self) -> f64 {
        self.rod_length.si()
    }

    /// Maximum pin distance `s_max = sqrt((l + r)² − e²)` in metres (top dead centre).
    ///
    /// Exact maximum of `s(θ)`: the pin lies on the line `y = e`, and its distance from the crank
    /// axis is at most `l + r`, attained when crank pin, crank axis and pin are aligned.
    #[inline]
    pub fn s_max(&self) -> f64 {
        let a = self.l() + self.crank_radius();
        (a * a - self.e() * self.e()).sqrt()
    }

    /// Minimum pin distance `s_min = sqrt((l − r)² − e²)` in metres (bottom dead centre).
    #[inline]
    pub fn s_min(&self) -> f64 {
        let a = self.l() - self.crank_radius();
        (a * a - self.e() * self.e()).sqrt()
    }

    /// Swept volume `V_d = A_p (s_max − s_min)` in m³ (true stroke, see module docs).
    #[inline]
    pub fn displacement(&self) -> f64 {
        self.piston_area() * (self.s_max() - self.s_min())
    }

    /// Clearance volume `V_c = V_d / (ε − 1)` in m³.
    #[inline]
    pub fn clearance_volume(&self) -> f64 {
        self.displacement() / (self.compression_ratio - 1.0)
    }

    /// Pin position along the cylinder axis, in metres (see module docs for the formula).
    #[inline]
    pub fn s(&self, theta: f64) -> f64 {
        let r = self.crank_radius();
        let u = self.u(theta);
        r * theta.cos() + (self.l() * self.l() - u * u).sqrt()
    }

    /// `u(θ) = r sin θ − e`: transverse position of the crank pin relative to the pin axis.
    #[inline]
    fn u(&self, theta: f64) -> f64 {
        self.crank_radius() * theta.sin() - self.e()
    }

    /// First derivative `ds/dθ` in m/rad, exact:
    /// `−r sin θ − u r cos θ / sqrt(l² − u²)`.
    #[inline]
    pub fn ds_dtheta(&self, theta: f64) -> f64 {
        let r = self.crank_radius();
        let u = self.u(theta);
        let sq = (self.l() * self.l() - u * u).sqrt();
        -r * theta.sin() - u * r * theta.cos() / sq
    }

    /// Second derivative `d²s/dθ²` in m/rad², exact:
    /// `−r cos θ + r sin θ · u / S − r² cos² θ · l² / S³`, with `S = sqrt(l² − u²)`.
    #[inline]
    pub fn d2s_dtheta2(&self, theta: f64) -> f64 {
        let r = self.crank_radius();
        let (sin, cos) = theta.sin_cos();
        let u = self.u(theta);
        let l = self.l();
        let sq = (l * l - u * u).sqrt();
        -r * cos + r * sin * u / sq - r * r * cos * cos * l * l / (sq * sq * sq)
    }

    /// Piston position, chamber volume and their derivatives at `theta`, from one sine, cosine and rod
    /// square root (equal to the separate functions to round-off).
    #[inline]
    pub fn motion(&self, theta: f64) -> PistonMotion {
        let r = self.crank_radius();
        let (sin, cos) = theta.sin_cos();
        let u = r * sin - self.e();
        let sq = (self.l() * self.l() - u * u).sqrt();
        let (s_max, area) = (self.s_max(), self.piston_area());
        let distance = s_max - (r * cos + sq);
        let ds = -r * sin - u * r * cos / sq;
        let l = self.l();
        let d2s = -r * cos + r * sin * u / sq - r * r * cos * cos * l * l / (sq * sq * sq);
        let clearance = area * (s_max - self.s_min()) / (self.compression_ratio - 1.0);
        PistonMotion { distance, ds, d2s, volume: clearance + area * distance, dvolume: -area * ds }
    }

    /// Distance from TDC `s_max − s(θ)` in metres, always ≥ 0.
    #[inline]
    pub fn distance_from_tdc(&self, theta: f64) -> f64 {
        self.s_max() - self.s(theta)
    }

    /// In-cylinder volume `V(θ) = V_c + A_p (s_max − s(θ))` in m³.
    #[inline]
    pub fn volume(&self, theta: f64) -> f64 {
        self.clearance_volume() + self.piston_area() * self.distance_from_tdc(theta)
    }

    /// Volume derivative `dV/dθ = −A_p ds/dθ` in m³/rad.
    #[inline]
    pub fn dvolume_dtheta(&self, theta: f64) -> f64 {
        -self.piston_area() * self.ds_dtheta(theta)
    }

    /// Rod angle β in radians, `sin β = (r sin θ − e) / l`.
    #[inline]
    pub fn rod_angle(&self, theta: f64) -> f64 {
        (self.u(theta) / self.l()).asin()
    }

    /// Crank angle of geometric TDC in radians, `atan2(e, s_max)`.
    ///
    /// At TDC the crank axis, crank pin and piston pin are collinear, so the crank pin direction is
    /// proportional to `(s_max, e)`. For `e = 0` this returns 0.
    #[inline]
    pub fn tdc_angle(&self) -> f64 {
        self.e().atan2(self.s_max())
    }

    /// Mean piston speed `2 · stroke · N` in m/s, with `omega` the crank angular velocity in rad/s
    /// and `N = ω / (2π)` in rev/s.
    #[inline]
    pub fn mean_piston_speed(&self, omega: f64) -> f64 {
        2.0 * self.stroke.si() * omega / (2.0 * PI)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn engine(offset_mm: f64) -> SliderCrank {
        // 86 mm bore, 86 mm stroke, 140 mm rod, compression ratio 10.5.
        SliderCrank::new(
            Length::from_mm(86.0),
            Length::from_mm(86.0),
            Length::from_mm(140.0),
            Length::from_mm(offset_mm),
            10.5,
        )
        .unwrap()
    }

    #[test]
    fn validation_rejects_bad_input() {
        let m = Length::from_mm;
        assert!(matches!(
            SliderCrank::new(m(0.0), m(86.0), m(140.0), m(0.0), 10.0),
            Err(KinematicsError::NonPositive { name: "bore", .. })
        ));
        assert!(matches!(
            SliderCrank::new(m(86.0), m(86.0), m(140.0), m(0.0), 1.0),
            Err(KinematicsError::CompressionRatio(_))
        ));
        // l must exceed r + |e| = 43 + 10 = 53 mm.
        assert!(matches!(
            SliderCrank::new(m(86.0), m(86.0), m(50.0), m(-10.0), 10.0),
            Err(KinematicsError::RodTooShort { .. })
        ));
        assert!(SliderCrank::new(m(86.0), m(86.0), m(60.0), m(-10.0), 10.0).is_ok());
    }

    #[test]
    fn volume_at_tdc_is_clearance() {
        for e in [0.0, 5.0, -8.0] {
            let c = engine(e);
            let tdc = c.tdc_angle();
            assert!(c.distance_from_tdc(tdc).abs() < 1e-12, "offset {e}");
            assert!((c.volume(tdc) - c.clearance_volume()).abs() < 1e-15 * c.volume(tdc).abs().max(1.0));
            // And the distance is non-negative everywhere.
            for k in 0..720 {
                let th = k as f64 * PI / 360.0;
                assert!(c.distance_from_tdc(th) >= -1e-12);
            }
        }
    }

    #[test]
    fn bdc_volume_is_clearance_plus_displacement_when_inline() {
        let c = engine(0.0);
        assert!((c.volume(PI) - (c.clearance_volume() + c.displacement())).abs() < 1e-12);
        let expected_vd = c.piston_area() * 2.0 * c.crank_radius();
        assert!((c.displacement() - expected_vd).abs() < 1e-12);
        assert!((c.clearance_volume() * (c.compression_ratio - 1.0) - c.displacement()).abs() < 1e-12);
    }

    #[test]
    fn analytic_derivatives_match_central_differences() {
        let h = 1e-6;
        for e in [0.0, 6.0, -9.0] {
            let c = engine(e);
            for k in 0..73 {
                let th = k as f64 * 0.1 + 0.03;
                let ds_fd = (c.s(th + h) - c.s(th - h)) / (2.0 * h);
                let d2_fd = (c.ds_dtheta(th + h) - c.ds_dtheta(th - h)) / (2.0 * h);
                let dv_fd = (c.volume(th + h) - c.volume(th - h)) / (2.0 * h);
                assert!((c.ds_dtheta(th) - ds_fd).abs() < 1e-7, "ds e={e} th={th}");
                assert!((c.d2s_dtheta2(th) - d2_fd).abs() < 1e-7, "d2s e={e} th={th}");
                assert!((c.dvolume_dtheta(th) - dv_fd).abs() < 1e-11, "dV e={e} th={th}");
            }
        }
    }

    #[test]
    fn rod_angle_and_mean_speed() {
        let c = engine(0.0);
        // Rod angle bounded by asin(r / l).
        let max = (c.crank_radius() / c.l()).asin();
        for k in 0..360 {
            assert!(c.rod_angle(k as f64 * PI / 180.0).abs() <= max + 1e-12);
        }
        // 3000 rpm, 86 mm stroke: 2 * 0.086 * 50 = 8.6 m/s.
        let omega = crate::units::AngularVelocity::from_rpm(3000.0).si();
        assert!((c.mean_piston_speed(omega) - 8.6).abs() < 1e-9);
    }

    #[test]
    fn offset_stroke_is_true_stroke() {
        let c = engine(8.0);
        // s_max and s_min are attained: s(tdc) = s_max, and s is never above s_max.
        assert!((c.s(c.tdc_angle()) - c.s_max()).abs() < 1e-12);
        let mut min = f64::MAX;
        for k in 0..3600 {
            min = min.min(c.s(k as f64 * PI / 1800.0));
        }
        assert!((min - c.s_min()).abs() < 1e-6);
    }
}
