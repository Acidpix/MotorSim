//! Combustion chamber geometry: cylinder-head roof, piston crown and optional bowl (architecture §4.4).
//!
//! Coordinates: origin on the bore axis in the deck (gasket) plane, `z` positive toward the
//! crankshaft. The roof occupies `-roof_height(x, y) <= z <= 0`, the piston crown plane is at
//! `z = gap >= 0`, and an optional bowl occupies `gap <= z <= gap + depth` inside radius `d/2`.
//!
//! All coefficients here are exact geometry, not empirical fits; the only simplifications are
//! flagged **[S]**: the bowl is a cylinder with a flat floor, and the hemispherical head is a
//! sphere of radius `B/2` centred in the deck plane.

use crate::units::{Angle, Length};
use std::f64::consts::PI;

/// Shape of the cylinder-head underside (roof) above the bore.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum RoofShape {
    /// Flat head: the roof lies in the deck plane (`z = 0`).
    Flat,
    /// Pent roof: two planes rising from the bore edge at `x = ±B/2` to a ridge along `y` at `x = 0`.
    /// `roof_angle` is the inclination of each face to the deck plane [S]:
    /// `h(x) = (B/2 − |x|)·tan(roof_angle)`. (If the preset gives the *included* angle between the
    /// faces, the inclination is `(180° − included)/2`.)
    PentRoof {
        /// Inclination of each roof face to the deck plane.
        roof_angle: Angle,
    },
    /// Hemispherical head [S]: spherical cap of radius `B/2` whose base is the bore circle in the
    /// deck plane (sphere centre in the deck plane), so the roof height at the axis is `B/2`.
    Hemispherical,
}

/// Piston crown shape.
#[derive(Debug, Clone, Copy, PartialEq)]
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
}

/// Cylinder-head combustion chamber description.
#[derive(Debug, Clone, Copy, PartialEq)]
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

    /// Bowl radius and depth in metres, or `None` for a flat crown.
    #[inline]
    pub fn bowl_dims(&self) -> Option<(f64, f64)> {
        match self.crown {
            PistonCrown::Flat => None,
            PistonCrown::Bowl { diameter, depth } => Some((0.5 * diameter.si(), depth.si())),
        }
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
            RoofShape::PentRoof { roof_angle } => r * roof_angle.si().tan(),
            RoofShape::Hemispherical => r,
        }
    }

    /// Height of the roof surface above the deck plane at `(x, y)` (m, ≥ 0, zero outside the bore).
    #[inline]
    fn roof_height(&self, x: f64, y: f64) -> f64 {
        let r = self.radius();
        match self.roof {
            RoofShape::Flat => 0.0,
            RoofShape::PentRoof { roof_angle } => (r - x.abs()).max(0.0) * roof_angle.si().tan(),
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
            RoofShape::PentRoof { roof_angle } => 1.0 / roof_angle.si().cos(),
            RoofShape::Hemispherical => {
                let d2 = r * r - x * x - y * y;
                if d2 <= 0.0 { f64::INFINITY } else { r / d2.sqrt() }
            }
        }
    }

    /// Volume between the roof surface and the deck plane, inside the bore (m³).
    ///
    /// Flat: 0. Pent roof: `tan θ · B³/8 · (π − 4/3)` [exact integral of `(B/2 − |x|) tan θ` over the
    /// bore disc]. Hemispherical: `(2/3)π (B/2)³`.
    pub fn roof_volume(&self) -> f64 {
        let r = self.radius();
        match self.roof {
            RoofShape::Flat => 0.0,
            RoofShape::PentRoof { roof_angle } => roof_angle.si().tan() * r.powi(3) * (PI - 4.0 / 3.0),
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

    /// Total chamber volume at piston gap `gap` (m): roof + bowl + `A_p · gap`.
    pub fn volume(&self, gap: f64) -> f64 {
        self.roof_volume() + self.bowl_volume() + self.piston_area() * gap
    }

    /// Gap giving chamber volume `v` (m³), or `None` if `v` is below roof + bowl volume.
    pub fn gap_for_volume(&self, v: f64) -> Option<f64> {
        let fixed = self.roof_volume() + self.bowl_volume();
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
        if z >= self.roof_z(x, y) && z <= gap {
            return true;
        }
        match self.bowl_dims() {
            Some((rb, depth)) => r2 <= rb * rb && z >= gap && z <= gap + depth,
            None => false,
        }
    }

    /// Wetted wall areas at gap `gap` (m²).
    ///
    /// - `head`: roof surface (flat: `πB²/4`; pent: `πB²/4 · sec θ`; hemispherical: `2π(B/2)²`).
    /// - `piston`: crown `πB²/4` (the bowl opening is replaced by the bowl floor) plus bowl wall
    ///   `π d · depth`.
    /// - `liner`: `∫ (gap − z_roof,edge(θ)) · (B/2) dθ`. For flat and hemispherical heads this is
    ///   `π B · gap` as in the architecture document; for a pent roof the liner extends down to the
    ///   roof edge, which is higher than the deck plane at `y = ±B/2` (exact integral, [S] on the
    ///   liner boundary).
    pub fn surface_areas(&self, gap: f64) -> SurfaceAreas {
        let r = self.radius();
        let head = match self.roof {
            RoofShape::Flat => PI * r * r,
            RoofShape::PentRoof { roof_angle } => PI * r * r / roof_angle.si().cos(),
            RoofShape::Hemispherical => 2.0 * PI * r * r,
        };
        let bowl_wall = match self.bowl_dims() {
            None => 0.0,
            Some((rb, depth)) => 2.0 * PI * rb * depth,
        };
        let piston = PI * r * r + bowl_wall;
        // Edge roof height at angle θ: (r − r|cos θ|) tan α for pent; the integral over θ is
        // r · tan α · r · (2π − 4).
        let edge_extra = match self.roof {
            RoofShape::PentRoof { roof_angle } => r * r * roof_angle.si().tan() * (2.0 * PI - 4.0),
            _ => 0.0,
        };
        let liner = 2.0 * PI * r * gap + edge_extra;
        SurfaceAreas { head, piston, liner }
    }

    /// Electrode tip location for a plug at `(x, y)` in the roof, protruding `protrusion` (m, ≥ 0)
    /// below the roof surface into the chamber.
    pub fn plug_point(&self, x: f64, y: f64, protrusion: f64) -> [f64; 3] {
        [x, y, self.roof_z(x, y) + protrusion]
    }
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
            roof: RoofShape::PentRoof { roof_angle: Angle::from_deg(15.0) },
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
            RoofShape::PentRoof { roof_angle: Angle::from_deg(12.0) },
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
            roof: RoofShape::PentRoof { roof_angle: Angle::from_deg(15.0) },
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
