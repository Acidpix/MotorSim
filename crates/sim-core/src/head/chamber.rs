//! Combustion chamber geometry: cylinder-head roof, piston crown and optional bowl (architecture §4.4).
//!
//! Coordinates: origin on the bore axis in the deck (gasket) plane, `z` positive toward the
//! crankshaft. The roof occupies `-roof_height(x, y) <= z <= 0`, the piston crown plane is at
//! `z = gap >= 0`, and an optional bowl occupies `gap <= z <= gap + depth` inside radius `d/2`.
//! A domed crown rises above the crown plane: the piston surface is `z = gap - dome_height(x, y)`.
//!
//! All coefficients here are exact geometry, not empirical fits; the only simplifications are
//! flagged **[S]**: the bowl is a cylinder with a flat floor, the hemispherical head is a
//! sphere of radius `B/2` centred in the deck plane, and the dome is the roof surface shifted
//! toward the crankshaft (no valve reliefs, no fire-land chamfer).

use crate::units::{Angle, Length};
use std::f64::consts::PI;

/// Shape of the cylinder-head underside (roof) above the bore.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum RoofShape {
    /// Flat head: the roof lies in the deck plane (`z = 0`).
    Flat,
    /// Pent roof [S]: two planes rising from the bore edge at `x = ±B/2` to a ridge along `y`, see
    /// [`PentProfile`]. The valves stand square to their face: the inclination of a face to the deck
    /// plane is the angle of its valves to the cylinder axis, and the included valve angle is the sum
    /// of both.
    PentRoof {
        /// Angle of the intake valves to the cylinder axis (face on the `x < 0` side).
        intake_angle: Angle,
        /// Angle of the exhaust valves to the cylinder axis (face on the `x > 0` side).
        exhaust_angle: Angle,
    },
    /// Hemispherical head [S]: spherical cap of radius `B/2` whose base is the bore circle in the
    /// deck plane (sphere centre in the deck plane), so the roof height at the axis is `B/2`.
    Hemispherical,
}

impl RoofShape {
    /// Pent roof with the same angle on both sides.
    pub fn pent(angle: Angle) -> Self {
        RoofShape::PentRoof { intake_angle: angle, exhaust_angle: angle }
    }
}

/// Cross-section of a pent roof: `h(x) = min(t_i (R + x), t_e (R − x))`. The ridge moves away from the
/// bore axis, towards the steeper face, when the slopes differ.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PentProfile {
    /// Bore radius `R`, m.
    pub radius: f64,
    /// Slope of the intake face (`x < 0`), `t_i = tan θ_i`.
    pub intake_slope: f64,
    /// Slope of the exhaust face (`x > 0`), `t_e = tan θ_e`.
    pub exhaust_slope: f64,
}

impl PentProfile {
    /// Profile over a bore of radius `radius` (m) with face angles in rad.
    pub fn new(radius: f64, intake_angle: f64, exhaust_angle: f64) -> Self {
        Self { radius, intake_slope: intake_angle.tan(), exhaust_slope: exhaust_angle.tan() }
    }

    /// `x` of the ridge, m: `R (t_e − t_i)/(t_e + t_i)`.
    #[inline]
    pub fn ridge(&self) -> f64 {
        let sum = self.exhaust_slope + self.intake_slope;
        if sum > 0.0 { self.radius * (self.exhaust_slope - self.intake_slope) / sum } else { 0.0 }
    }

    /// Height of the ridge, m: `2 R t_i t_e/(t_i + t_e)`.
    #[inline]
    pub fn top(&self) -> f64 {
        self.exhaust_slope * (self.radius - self.ridge())
    }

    /// Height of the roof at `x`, m (zero outside the bore).
    #[inline]
    pub fn height(&self, x: f64) -> f64 {
        (self.intake_slope * (self.radius + x)).min(self.exhaust_slope * (self.radius - x)).max(0.0)
    }

    /// Slope of the face over `x`.
    #[inline]
    pub fn slope(&self, x: f64) -> f64 {
        if x < self.ridge() { self.intake_slope } else { self.exhaust_slope }
    }

    /// Ends of the section of the roof at height `s`: `(x on the intake face, x on the exhaust face)`.
    fn section(&self, s: f64) -> (f64, f64) {
        let r = self.radius;
        if s <= 0.0 { (-r, r) } else { (-r + s / self.intake_slope, r - s / self.exhaust_slope) }
    }

    /// Volume between the roof and the plane at height `s`, inside the bore (m³):
    /// `2 t_i ∫ (x − x₁) √(R² − x²) dx` up to the ridge, plus the same on the exhaust side. Exact.
    fn volume_above(&self, s: f64) -> f64 {
        if self.top() <= s.max(0.0) {
            return 0.0;
        }
        let (r, xr) = (self.radius, self.ridge());
        let (x1, x2) = self.section(s);
        let area = |a: f64, b: f64| strip_area(r, b) - strip_area(r, a);
        let moment = |a: f64, b: f64| strip_moment(r, b) - strip_moment(r, a);
        2.0 * self.intake_slope * (moment(x1, xr) - x1 * area(x1, xr)) + 2.0 * self.exhaust_slope * (x2 * area(xr, x2) - moment(xr, x2))
    }

    /// Projected and true area of the part of the roof above height `s` (m²).
    fn area_above(&self, s: f64) -> (f64, f64) {
        if self.top() < s {
            return (0.0, 0.0);
        }
        let (r, xr) = (self.radius, self.ridge());
        let (x1, x2) = self.section(s);
        let intake = 2.0 * (strip_area(r, xr) - strip_area(r, x1));
        let exhaust = 2.0 * (strip_area(r, x2) - strip_area(r, xr));
        (intake + exhaust, intake * secant(self.intake_slope) + exhaust * secant(self.exhaust_slope))
    }

    /// `∮ min(h, s) R dφ` along the bore edge `x = R cos φ` (m²), exact. On the exhaust face
    /// `h = t_e R (1 − cos φ)` reaches `s` at `cos φ₀ = 1 − s/(t_e R)`, and the ridge is at `φ_r`:
    /// `2 R [t_e R (φ₀ − sin φ₀) + s (φ_r − φ₀)]`; the intake face is its mirror image.
    fn edge_area(&self, s: f64) -> f64 {
        let r = self.radius;
        let phi_r = (self.ridge() / r).clamp(-1.0, 1.0).acos();
        let face = |slope: f64, end: f64| {
            let rt = r * slope;
            let phi0 = if rt > 0.0 { (1.0 - s / rt).clamp(-1.0, 1.0).acos().min(end) } else { end };
            2.0 * r * (rt * (phi0 - phi0.sin()) + s * (end - phi0))
        };
        face(self.exhaust_slope, phi_r) + face(self.intake_slope, PI - phi_r)
    }
}

/// `1/cos θ` from `tan θ`.
#[inline]
fn secant(slope: f64) -> f64 {
    slope.hypot(1.0)
}

/// Piston crown shape.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum PistonCrown {
    /// Flat crown at `z = gap`.
    Flat,
    /// Cylindrical bowl with a flat floor [S], cut into the crown: `gap <= z <= gap + depth`,
    /// `r <= diameter/2`.
    Bowl {
        /// Bowl diameter.
        diameter: Length,
        /// Bowl depth below the crown plane.
        depth: Length,
    },
    /// Domed crown [S] following the roof: the dome surface is the roof surface shifted by
    /// `s = max_roof_height − height` toward the crankshaft and clipped at the crown plane,
    /// `dome(x, y) = max(0, roof_height(x, y) − s)`. The gas layer between dome and roof is then
    /// `gap + min(roof_height, s)` thick: `gap` at the squish band, `gap + s` over the dome.
    /// Pent roof: a pent-shaped dome of the same face angles; hemispherical head: a spherical cap
    /// of the head sphere. `height` (dome top above the crown plane) is at most the roof height.
    Dome {
        /// Height of the dome top above the crown plane.
        height: Length,
    },
}

/// Cylinder-head combustion chamber description.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Chamber {
    /// Bore diameter `B`.
    pub bore: Length,
    /// Roof (cylinder-head underside) shape.
    pub roof: RoofShape,
    /// Piston crown shape.
    pub crown: PistonCrown,
}

/// Wetted wall areas of the chamber at a given gap, in m².
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct SurfaceAreas {
    /// Cylinder-head surface (roof).
    pub head: f64,
    /// Piston crown including the bowl wall and floor.
    pub piston: f64,
    /// Liner area between roof edge and crown plane.
    pub liner: f64,
}

impl Chamber {
    /// Bore radius `B/2` in metres.
    #[inline]
    pub fn radius(&self) -> f64 {
        0.5 * self.bore.si()
    }

    /// Cross-section of the pent roof, or `None` for another head.
    #[inline]
    pub fn pent(&self) -> Option<PentProfile> {
        match self.roof {
            RoofShape::PentRoof { intake_angle, exhaust_angle } => Some(PentProfile::new(self.radius(), intake_angle.si(), exhaust_angle.si())),
            _ => None,
        }
    }

    /// Bowl radius and depth in metres, or `None` for a flat crown.
    #[inline]
    pub fn bowl_dims(&self) -> Option<(f64, f64)> {
        match self.crown {
            PistonCrown::Flat | PistonCrown::Dome { .. } => None,
            PistonCrown::Bowl { diameter, depth } => Some((0.5 * diameter.si(), depth.si())),
        }
    }

    /// Dome height above the crown plane in metres (0 without a dome), clamped to the roof height.
    #[inline]
    pub fn dome_top(&self) -> f64 {
        match self.crown {
            PistonCrown::Dome { height } => height.si().clamp(0.0, self.max_roof_height()),
            _ => 0.0,
        }
    }

    /// Offset `s` between roof and dome surfaces (m): thickness of the gas layer over the dome at
    /// zero gap.
    #[inline]
    fn dome_offset(&self) -> f64 {
        self.max_roof_height() - self.dome_top()
    }

    /// Height of the piston surface above the crown plane at `(x, y)` (m, ≥ 0): the dome, or 0.
    #[inline]
    pub fn dome_height(&self, x: f64, y: f64) -> f64 {
        if self.dome_top() <= 0.0 {
            return 0.0;
        }
        (self.roof_height(x, y) - self.dome_offset()).max(0.0)
    }

    /// Area element `dA_surface / dA_projected` of the piston crown at `(x, y)` (≥ 1).
    pub fn crown_area_element(&self, x: f64, y: f64) -> f64 {
        if self.dome_height(x, y) > 0.0 { self.roof_area_element(x, y) } else { 1.0 }
    }

    /// Volume of the dome above the crown plane (m³); 0 without a dome.
    ///
    /// Pent roof: part of the roof volume above the offset plane, exact. Hemispherical: spherical cap `πH²(3R − H)/3`.
    pub fn dome_volume(&self) -> f64 {
        let h = self.dome_top();
        if h <= 0.0 {
            return 0.0;
        }
        let r = self.radius();
        match self.roof {
            RoofShape::Flat => 0.0,
            RoofShape::PentRoof { .. } => self.pent().map_or(0.0, |p| p.volume_above(self.dome_offset())),
            RoofShape::Hemispherical => PI * h * h * (3.0 * r - h) / 3.0,
        }
    }

    /// Smallest dome height (m) that brings the chamber volume at zero gap down to `v` (m³), or
    /// `None` if even a dome filling the roof cannot (bowl larger than `v`) or `v` already fits
    /// without a dome (returns `Some(0)`).
    pub fn dome_height_for_volume(&self, v: f64) -> Option<f64> {
        let with = |h: f64| Chamber { crown: PistonCrown::Dome { height: Length::new(h) }, ..*self };
        let fixed = |c: &Chamber| c.roof_volume() + c.bowl_volume() - c.dome_volume();
        let base = Chamber { crown: PistonCrown::Flat, ..*self };
        if fixed(&base) <= v {
            return Some(0.0);
        }
        let h_max = self.max_roof_height();
        if h_max <= 0.0 || fixed(&with(h_max)) > v {
            return None;
        }
        let (mut lo, mut hi) = (0.0, h_max);
        for _ in 0..60 {
            let mid = 0.5 * (lo + hi);
            if fixed(&with(mid)) > v { lo = mid } else { hi = mid }
        }
        Some(hi)
    }

    /// Piston area `A_p = π B²/4` in m².
    #[inline]
    pub fn piston_area(&self) -> f64 {
        PI * self.radius() * self.radius()
    }

    /// Maximum roof height above the deck plane (m, ≥ 0), used for sampling bounds.
    pub fn max_roof_height(&self) -> f64 {
        let r = self.radius();
        match self.roof {
            RoofShape::Flat => 0.0,
            RoofShape::PentRoof { .. } => self.pent().map_or(0.0, |p| p.top()),
            RoofShape::Hemispherical => r,
        }
    }

    /// Height of the roof surface above the deck plane at `(x, y)` (m, ≥ 0, zero outside the bore).
    #[inline]
    pub fn roof_height(&self, x: f64, y: f64) -> f64 {
        let r = self.radius();
        match self.roof {
            RoofShape::Flat => 0.0,
            RoofShape::PentRoof { .. } => self.pent().map_or(0.0, |p| p.height(x)),
            RoofShape::Hemispherical => (r * r - x * x - y * y).max(0.0).sqrt(),
        }
    }

    /// `z` of the roof surface at `(x, y)` in metres (≤ 0).
    #[inline]
    pub fn roof_z(&self, x: f64, y: f64) -> f64 {
        -self.roof_height(x, y)
    }

    /// Area element `dA_surface / dA_projected` of the roof at `(x, y)` (dimensionless, ≥ 1).
    /// Used to weight surface samples; the hemispherical value diverges at the bore edge.
    pub fn roof_area_element(&self, x: f64, y: f64) -> f64 {
        let r = self.radius();
        match self.roof {
            RoofShape::Flat => 1.0,
            RoofShape::PentRoof { .. } => self.pent().map_or(1.0, |p| secant(p.slope(x))),
            RoofShape::Hemispherical => {
                let d2 = r * r - x * x - y * y;
                if d2 <= 0.0 { f64::INFINITY } else { r / d2.sqrt() }
            }
        }
    }

    /// Volume between the roof surface and the deck plane, inside the bore (m³).
    ///
    /// Flat: 0. Pent roof: exact integral of [`PentProfile::height`] over the bore disc (equal angles:
    /// `tan θ · B³/8 · (π − 4/3)`). Hemispherical: `(2/3)π (B/2)³`.
    pub fn roof_volume(&self) -> f64 {
        let r = self.radius();
        match self.roof {
            RoofShape::Flat => 0.0,
            RoofShape::PentRoof { .. } => self.pent().map_or(0.0, |p| p.volume_above(0.0)),
            RoofShape::Hemispherical => 2.0 / 3.0 * PI * r.powi(3),
        }
    }

    /// Volume of the bowl (flat-floored cylinder, [S]) in m³; 0 for a flat crown.
    pub fn bowl_volume(&self) -> f64 {
        match self.bowl_dims() {
            None => 0.0,
            Some((rb, depth)) => PI * rb * rb * depth,
        }
    }

    /// Total chamber volume at piston gap `gap` (m): roof + bowl − dome + `A_p · gap`.
    pub fn volume(&self, gap: f64) -> f64 {
        self.roof_volume() + self.bowl_volume() - self.dome_volume() + self.piston_area() * gap
    }

    /// Gap giving chamber volume `v` (m³), or `None` if `v` is below roof + bowl − dome volume.
    pub fn gap_for_volume(&self, v: f64) -> Option<f64> {
        let fixed = self.roof_volume() + self.bowl_volume() - self.dome_volume();
        if v < fixed {
            None
        } else {
            Some((v - fixed) / self.piston_area())
        }
    }

    /// Whether point `p = [x, y, z]` (m) lies inside the chamber at gap `gap`.
    pub fn contains(&self, p: [f64; 3], gap: f64) -> bool {
        let [x, y, z] = p;
        let r = self.radius();
        let r2 = x * x + y * y;
        if r2 > r * r {
            return false;
        }
        if z >= self.roof_z(x, y) && z <= gap - self.dome_height(x, y) {
            return true;
        }
        match self.bowl_dims() {
            Some((rb, depth)) => r2 <= rb * rb && z >= gap && z <= gap + depth,
            None => false,
        }
    }

    /// Wetted wall areas at gap `gap` (m²).
    ///
    /// - `head`: roof surface (flat: `πB²/4`; pent: footprint of each face `· sec θ`; hemispherical: `2π(B/2)²`).
    /// - `piston`: crown `πB²/4` (the bowl opening is replaced by the bowl floor) plus bowl wall
    ///   `π d · depth`; with a dome, the dome surface replaces its footprint (pent: footprint
    ///   `· sec θ`; hemispherical cap: `2πRH`).
    /// - `liner`: `∫ (gap − z_roof,edge(θ)) · (B/2) dθ`. For flat and hemispherical heads this is
    ///   `π B · gap` as in the architecture document; for a pent roof the liner extends down to the
    ///   roof edge, which is higher than the deck plane at `y = ±B/2` (exact integral, [S] on the
    ///   liner boundary).
    pub fn surface_areas(&self, gap: f64) -> SurfaceAreas {
        let r = self.radius();
        let head = match self.roof {
            RoofShape::Flat => PI * r * r,
            RoofShape::PentRoof { .. } => self.pent().map_or(0.0, |p| p.area_above(0.0).1),
            RoofShape::Hemispherical => 2.0 * PI * r * r,
        };
        let bowl_wall = match self.bowl_dims() {
            None => 0.0,
            Some((rb, depth)) => 2.0 * PI * rb * depth,
        };
        let h = self.dome_top();
        let dome_extra = if h <= 0.0 {
            0.0
        } else {
            match self.roof {
                RoofShape::Flat => 0.0,
                RoofShape::PentRoof { .. } => self.pent().map_or(0.0, |p| {
                    let (flat, area) = p.area_above(self.dome_offset());
                    area - flat
                }),
                RoofShape::Hemispherical => {
                    let s = r - h;
                    2.0 * PI * r * h - PI * (r * r - s * s)
                }
            }
        };
        let piston = PI * r * r + bowl_wall + dome_extra;
        // Exposed liner height at the bore edge: gap + min(roof height, s).
        let edge_extra = self.pent().map_or(0.0, |p| p.edge_area(self.dome_offset()));
        let liner = 2.0 * PI * r * gap + edge_extra;
        SurfaceAreas { head, piston, liner }
    }

    /// Electrode tip location for a plug at `(x, y)` in the roof, protruding `protrusion` (m, ≥ 0)
    /// below the roof surface into the chamber.
    pub fn plug_point(&self, x: f64, y: f64, protrusion: f64) -> [f64; 3] {
        [x, y, self.roof_z(x, y) + protrusion]
    }
}

/// `∫₀^a √(R² − x²) dx`, `−R ≤ a ≤ R`: half the area of the strip `0 < x < a` of the disc of radius `R`.
fn strip_area(r: f64, a: f64) -> f64 {
    let a = a.clamp(-r, r);
    0.5 * (a * (r * r - a * a).max(0.0).sqrt() + r * r * (a / r).asin())
}

/// `∫₀^a x √(R² − x²) dx`, `−R ≤ a ≤ R`.
fn strip_moment(r: f64, a: f64) -> f64 {
    let a = a.clamp(-r, r);
    (r.powi(3) - (r * r - a * a).max(0.0).powf(1.5)) / 3.0
}

#[cfg(test)]
mod tests {
    use super::*;

    fn flat(bore_mm: f64) -> Chamber {
        Chamber { bore: Length::from_mm(bore_mm), roof: RoofShape::Flat, crown: PistonCrown::Flat }
    }

    /// Midpoint-rule integral of `roof_height` over the bore disc (independent of the analytic formula).
    fn numeric_roof_volume(c: &Chamber, n: usize) -> f64 {
        let r = c.radius();
        let h = 2.0 * r / n as f64;
        let mut sum = 0.0;
        for i in 0..n {
            for j in 0..n {
                let x = -r + (i as f64 + 0.5) * h;
                let y = -r + (j as f64 + 0.5) * h;
                if x * x + y * y <= r * r {
                    sum += -c.roof_z(x, y) * h * h;
                }
            }
        }
        sum
    }

    #[test]
    fn flat_roof_volume_is_piston_area_times_gap() {
        let c = flat(86.0);
        let gap = 0.012;
        assert!((c.volume(gap) - c.piston_area() * gap).abs() < 1e-15);
        assert_eq!(c.roof_volume(), 0.0);
        assert_eq!(c.bowl_volume(), 0.0);
    }

    #[test]
    fn pent_roof_volume_matches_analytic_and_numeric() {
        let c = Chamber {
            bore: Length::from_mm(86.0),
            roof: RoofShape::pent(Angle::from_deg(15.0)),
            crown: PistonCrown::Flat,
        };
        let r = c.radius();
        let analytic = 15f64.to_radians().tan() * r.powi(3) * (PI - 4.0 / 3.0);
        assert!((c.roof_volume() - analytic).abs() / analytic < 1e-12);
        let numeric = numeric_roof_volume(&c, 600);
        assert!((numeric - analytic).abs() / analytic < 2e-3, "numeric {numeric} analytic {analytic}");
        // Ridge height at the axis of the bore edge: the roof rises by r·tan α at x = 0.
        assert!((c.roof_z(0.0, 0.0) + r * 15f64.to_radians().tan()).abs() < 1e-15);
        // The roof edge at x = ±B/2 is at the deck plane.
        assert!(c.roof_z(r, 0.0).abs() < 1e-15);
    }

    #[test]
    fn hemispherical_volume_matches_analytic_and_numeric() {
        let c = Chamber { bore: Length::from_mm(86.0), roof: RoofShape::Hemispherical, crown: PistonCrown::Flat };
        let r = c.radius();
        let analytic = 2.0 / 3.0 * PI * r.powi(3);
        assert!((c.roof_volume() - analytic).abs() / analytic < 1e-12);
        let numeric = numeric_roof_volume(&c, 600);
        assert!((numeric - analytic).abs() / analytic < 2e-3, "numeric {numeric} analytic {analytic}");
        assert!((c.max_roof_height() - r).abs() < 1e-15);
    }

    #[test]
    fn bowl_adds_cylinder_volume_and_wall_area() {
        let c = Chamber {
            bore: Length::from_mm(86.0),
            roof: RoofShape::Flat,
            crown: PistonCrown::Bowl { diameter: Length::from_mm(50.0), depth: Length::from_mm(8.0) },
        };
        let expected = PI * 0.025f64.powi(2) * 0.008;
        assert!((c.bowl_volume() - expected).abs() < 1e-15);
        let gap = 0.01;
        assert!((c.volume(gap) - (c.piston_area() * gap + expected)).abs() < 1e-15);
        let s = c.surface_areas(gap);
        assert!((s.piston - (PI * 0.043f64.powi(2) + PI * 0.05 * 0.008)).abs() < 1e-12);
        // A point in the bowl is inside; a point at the same radius above the crown is not.
        assert!(c.contains([0.0, 0.0, gap + 0.004], gap));
        assert!(!c.contains([0.03, 0.0, gap + 0.004], gap));
    }

    #[test]
    fn gap_for_volume_is_inverse_of_volume() {
        for roof in [
            RoofShape::Flat,
            RoofShape::pent(Angle::from_deg(12.0)),
            RoofShape::Hemispherical,
        ] {
            let c = Chamber {
                bore: Length::from_mm(84.0),
                roof,
                crown: PistonCrown::Bowl { diameter: Length::from_mm(40.0), depth: Length::from_mm(6.0) },
            };
            for gap in [0.0, 0.003, 0.02] {
                let v = c.volume(gap);
                let g = c.gap_for_volume(v).expect("volume above fixed part");
                assert!((g - gap).abs() < 1e-12);
            }
            let below = c.roof_volume() + c.bowl_volume() - 1e-9;
            assert!(c.gap_for_volume(below).is_none());
        }
    }

    #[test]
    fn surface_areas_analytic() {
        let c = flat(86.0);
        let gap = 0.01;
        let s = c.surface_areas(gap);
        assert!((s.head - PI * 0.043f64.powi(2)).abs() < 1e-12);
        assert!((s.piston - PI * 0.043f64.powi(2)).abs() < 1e-12);
        assert!((s.liner - PI * 0.086 * gap).abs() < 1e-12);

        let p = Chamber {
            bore: Length::from_mm(86.0),
            roof: RoofShape::pent(Angle::from_deg(15.0)),
            crown: PistonCrown::Flat,
        };
        let sp = p.surface_areas(gap);
        let tan = 15f64.to_radians().tan();
        assert!((sp.head - PI * 0.043f64.powi(2) / 15f64.to_radians().cos()).abs() < 1e-12);
        // Liner integral over θ of (gap + h_edge(θ)) · r with h_edge = r(1 − |cos θ|) tan α.
        let n = 20000;
        let mut num = 0.0;
        for i in 0..n {
            let th = (i as f64 + 0.5) / n as f64 * 2.0 * PI;
            let h_edge = 0.043 * (1.0 - th.cos().abs()) * tan;
            num += (gap + h_edge) * 0.043 * (2.0 * PI / n as f64);
        }
        assert!((sp.liner - num).abs() / num < 1e-4);
    }

    #[test]
    fn contains_respects_roof_and_crown() {
        let c = flat(86.0);
        assert!(c.contains([0.0, 0.0, 0.0], 0.01));
        assert!(c.contains([0.0, 0.0, 0.005], 0.01));
        assert!(!c.contains([0.0, 0.0, 0.011], 0.01));
        assert!(!c.contains([0.0, 0.0, -0.001], 0.01));
        assert!(!c.contains([0.05, 0.0, 0.005], 0.01));
    }

    fn domed(roof: RoofShape, h_mm: f64) -> Chamber {
        Chamber { bore: Length::from_mm(97.0), roof, crown: PistonCrown::Dome { height: Length::from_mm(h_mm) } }
    }

    /// Midpoint-rule integrals over the bore disc of the dome height and of the crown area element.
    fn numeric_dome(c: &Chamber, n: usize) -> (f64, f64) {
        let r = c.radius();
        let h = 2.0 * r / n as f64;
        let (mut vol, mut area) = (0.0, 0.0);
        for i in 0..n {
            for j in 0..n {
                let x = -r + (i as f64 + 0.5) * h;
                let y = -r + (j as f64 + 0.5) * h;
                if x * x + y * y <= r * r {
                    vol += c.dome_height(x, y) * h * h;
                    area += c.crown_area_element(x, y) * h * h;
                }
            }
        }
        (vol, area)
    }

    #[test]
    fn dome_volume_and_area_match_numeric() {
        for (roof, h) in [
            (RoofShape::pent(Angle::from_deg(18.0)), 11.5),
            (RoofShape::pent(Angle::from_deg(12.0)), 3.0),
            (uneven(12.0, 14.0), 6.0),
            (uneven(10.0, 25.0), 9.0),
            (uneven(25.0, 10.0), 2.0),
            (RoofShape::Hemispherical, 20.0),
        ] {
            let c = domed(roof, h);
            let (vol, area) = numeric_dome(&c, 1200);
            assert!((vol - c.dome_volume()).abs() / c.dome_volume() < 2e-3, "{roof:?}: {vol} vs {}", c.dome_volume());
            let s = c.surface_areas(0.0);
            assert!((area - s.piston).abs() / s.piston < 2e-3, "{roof:?}: {area} vs {}", s.piston);
            // Gas layer over the dome top: s = roof height − dome height.
            let s_off = c.max_roof_height() - h * 1e-3;
            let x = c.pent().map_or(0.0, |p| p.ridge());
            assert!((c.roof_height(x, 0.0) - c.dome_height(x, 0.0) - s_off).abs() < 1e-12);
        }
        // A dome filling the whole roof has the roof volume.
        let p = Chamber { roof: RoofShape::pent(Angle::from_deg(18.0)), ..flat(97.0) };
        let full = Chamber { crown: PistonCrown::Dome { height: Length::new(p.max_roof_height()) }, ..p };
        assert!((full.dome_volume() - p.roof_volume()).abs() / p.roof_volume() < 1e-12);
        assert!(full.volume(0.0).abs() < 1e-15);
        // A flat roof leaves no room for a dome.
        assert_eq!(domed(RoofShape::Flat, 5.0).dome_volume(), 0.0);
    }

    #[test]
    fn dome_liner_area_matches_numeric() {
        for (roof, h) in [(uneven(18.0, 18.0), 11.5), (uneven(12.0, 14.0), 6.0), (uneven(10.0, 25.0), 9.0), (uneven(10.0, 25.0), 0.0)] {
            let c = domed(roof, h);
            let r = c.radius();
            let gap = 0.002;
            let n = 200_000;
            let mut num = 0.0;
            for i in 0..n {
                let th = (i as f64 + 0.5) / n as f64 * 2.0 * PI;
                let (x, y) = (r * th.cos(), r * th.sin());
                num += (gap - c.dome_height(x, y) - c.roof_z(x, y)) * r * (2.0 * PI / n as f64);
            }
            let s = c.surface_areas(gap);
            assert!((s.liner - num).abs() / num < 1e-5, "{} vs {num}", s.liner);
        }
    }

    fn uneven(intake: f64, exhaust: f64) -> RoofShape {
        RoofShape::PentRoof { intake_angle: Angle::from_deg(intake), exhaust_angle: Angle::from_deg(exhaust) }
    }

    #[test]
    fn uneven_valve_angles_shift_the_ridge() {
        let c = Chamber { roof: uneven(12.0, 20.0), ..flat(86.0) };
        let (r, ti, te) = (c.radius(), 12f64.to_radians().tan(), 20f64.to_radians().tan());
        let p = c.pent().unwrap();
        // Both faces start at the bore edge; the ridge moves towards the steeper one.
        assert!(p.ridge() > 0.0 && (ti * (r + p.ridge()) - te * (r - p.ridge())).abs() < 1e-15);
        assert!((c.max_roof_height() - 2.0 * r * ti * te / (ti + te)).abs() < 1e-15);
        assert!(c.roof_height(r, 0.0).abs() < 1e-15 && c.roof_height(-r, 0.0).abs() < 1e-15);
        assert!((numeric_roof_volume(&c, 1200) / c.roof_volume() - 1.0).abs() < 1e-3);
        let s = c.surface_areas(0.0);
        // Swapping the sides mirrors the chamber.
        let m = Chamber { roof: uneven(20.0, 12.0), ..c };
        let q = m.surface_areas(0.0);
        assert!((c.roof_volume() / m.roof_volume() - 1.0).abs() < 1e-12);
        assert!((s.head / q.head - 1.0).abs() < 1e-12 && (s.liner / q.liner - 1.0).abs() < 1e-12);
        // Equal angles: the closed forms of the symmetric roof.
        let e = Chamber { roof: uneven(18.0, 18.0), ..flat(86.0) };
        let t = 18f64.to_radians().tan();
        let a = e.surface_areas(0.0);
        assert_eq!(e.pent().unwrap().ridge(), 0.0);
        assert!((e.roof_volume() / (t * r.powi(3) * (PI - 4.0 / 3.0)) - 1.0).abs() < 1e-12);
        assert!((a.head / (PI * r * r / 18f64.to_radians().cos()) - 1.0).abs() < 1e-12);
        assert!((a.liner / (t * r * r * (2.0 * PI - 4.0)) - 1.0).abs() < 1e-12);
    }

    #[test]
    fn dome_lowers_clearance_and_is_solved_for() {
        // 450 cc single: bore 97, stroke 60, CR 13.1, 18° pent roof. Clearance 36.6 cc is below the
        // roof volume (67 cc): impossible with a flat crown, possible with a dome.
        let p = Chamber { roof: RoofShape::pent(Angle::from_deg(18.0)), ..flat(97.0) };
        let vd = PI / 4.0 * 0.097f64.powi(2) * 0.060;
        let vc = vd / 12.1;
        assert!(p.gap_for_volume(vc).is_none());
        let h = p.dome_height_for_volume(vc).unwrap();
        let c = Chamber { crown: PistonCrown::Dome { height: Length::new(h) }, ..p };
        assert!(c.gap_for_volume(vc).unwrap().abs() < 1e-9);
        assert!(h > 0.0 && h < c.max_roof_height());
        let d = domed(p.roof, 11.5);
        let gap = d.gap_for_volume(vc).unwrap();
        assert!((d.volume(gap) - vc).abs() < 1e-15);
        // Inside: just above the dome top; outside: inside the dome.
        let top = gap - d.dome_height(0.0, 0.0);
        assert!(d.contains([0.0, 0.0, top - 1e-4], gap));
        assert!(!d.contains([0.0, 0.0, top + 1e-4], gap));
        assert_eq!(flat(97.0).dome_height_for_volume(vc), Some(0.0));
    }

    #[test]
    fn plug_point_sits_below_roof() {
        let c = Chamber {
            bore: Length::from_mm(86.0),
            roof: RoofShape::Hemispherical,
            crown: PistonCrown::Flat,
        };
        let p = c.plug_point(0.0, 0.0, 0.002);
        assert!((p[2] - (-c.radius() + 0.002)).abs() < 1e-15);
    }
}
