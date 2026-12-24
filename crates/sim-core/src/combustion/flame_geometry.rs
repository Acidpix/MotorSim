//! Flame-front geometry tables for the multi-plug turbulent-entrainment model (architecture §5.2) [SE].
//!
//! Each spark plug emits a spherical front of common radius `r`. All plugs share one radius
//! (simultaneous ignition) [S]; per-plug ignition offsets are handled by the caller. The tables
//! give, for a grid of radii `r` and gaps `h`:
//!
//! - `volume(r, h)`: volume of (union of spheres) ∩ chamber;
//! - `area(r, h)`: free flame-front area, i.e. the union boundary inside the chamber, excluding
//!   parts inside another sphere or outside the chamber;
//! - `wetted(r, h)`: wall areas inside the burned region (head, piston, liner).
//!
//! Method: volumes and wetted areas are weighted quasi-random (Halton) samples of the chamber
//! volume and of its wall surfaces, sorted by nearest-plug distance so that every radius is a
//! prefix sum. The free front area uses a Fibonacci lattice on each sphere. Consistency check:
//! `dV/dr = area`. Values are bilinearly interpolated in `(r, gap)`.
//!
//! Simplifications **[S]**: common front radius for all plugs; laminar-like spherical propagation
//! inside the sphere (no swirl or tumble convection); sampling error of order 0.5–2 % at the
//! sample counts used here.

use crate::head::chamber::Chamber;
use std::f64::consts::PI;

/// Quasi-random samples of the chamber volume per gap (Halton 3-D).
const INTERIOR_SAMPLES: usize = 1 << 17;
/// Volume samples per gap for the maximum-travel pass (the maximum is set by the boundary samples).
const TRAVEL_SAMPLES: usize = 1 << 14;
/// Quasi-random samples per wall surface per gap.
const SURFACE_SAMPLES: usize = 4096;
/// Fibonacci-lattice directions per sphere for the free-front area.
const FIBONACCI_DIRECTIONS: usize = 2048;
/// Safety factor applied to the maximum travel distance so that the largest tabulated radius
/// encloses the whole chamber, whatever the sampling error.
const TRAVEL_MARGIN: f64 = 1.05;

/// Radical inverse of `i` in base `base` (Halton sequence), in `[0, 1)`.
fn halton(mut i: usize, base: usize) -> f64 {
    let b = base as f64;
    let mut f = 1.0;
    let mut r = 0.0;
    while i > 0 {
        f /= b;
        r += f * (i % base) as f64;
        i /= base;
    }
    r
}

/// Distance from `p` to the nearest plug (m); `INFINITY` if there are no plugs.
fn nearest(p: [f64; 3], plugs: &[[f64; 3]]) -> f64 {
    plugs
        .iter()
        .map(|q| {
            let d = [p[0] - q[0], p[1] - q[1], p[2] - q[2]];
            (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt()
        })
        .fold(f64::INFINITY, f64::min)
}

/// Removes exact duplicate plug positions (duplicated plugs would cancel each other's free area).
fn dedup_plugs(points: &[[f64; 3]]) -> Vec<[f64; 3]> {
    let mut out: Vec<[f64; 3]> = Vec::with_capacity(points.len());
    for &p in points {
        if !out.contains(&p) {
            out.push(p);
        }
    }
    out
}

/// Cumulative weight at each tabulated radius: `out[j]` = total weight of the `(distance, weight)`
/// pairs with `distance <= radii[j]`. Each sample is binned into the first radius that reaches it,
/// then prefix-summed, so no sort is needed. `radii` must be non-decreasing.
fn binned_cumulative(pairs: &[(f64, f64)], radii: &[f64]) -> Vec<f64> {
    let last = radii.len() - 1;
    let mut acc = vec![0.0; radii.len()];
    for &(d, w) in pairs {
        if w <= 0.0 || d > radii[last] {
            continue;
        }
        let dr = radii[1];
        let mut j = if dr > 0.0 { ((d / dr).ceil() as usize).min(last) } else { 0 };
        while j > 0 && radii[j - 1] >= d {
            j -= 1;
        }
        while radii[j] < d {
            j += 1;
        }
        acc[j] += w;
    }
    let mut run = 0.0;
    for a in acc.iter_mut() {
        run += *a;
        *a = run;
    }
    acc
}

/// Gap-dependent samples of the chamber volume and wall surfaces, with their nearest-plug distances.
struct GapSamples {
    /// Chamber volume samples `(distance, volume weight m³)`, inside points only.
    interior: Vec<(f64, f64)>,
    /// Roof surface samples `(distance, area weight m²)`.
    head: Vec<(f64, f64)>,
    /// Piston crown and bowl samples `(distance, area weight m²)`.
    piston: Vec<(f64, f64)>,
    /// Liner samples `(distance, area weight m²)`.
    liner: Vec<(f64, f64)>,
    /// Largest nearest-plug distance over the chamber (m).
    travel: f64,
}

/// Roof surface samples `(position, area weight)`; independent of the gap.
fn roof_samples(chamber: &Chamber) -> Vec<([f64; 3], f64)> {
    use crate::head::chamber::RoofShape;
    let r = chamber.radius();
    let n = SURFACE_SAMPLES;
    let mut out = Vec::with_capacity(n);
    match chamber.roof {
        RoofShape::Hemispherical => {
            // Area of a sphere cap is proportional to its height: sample the depth h ∈ [0, r]
            // uniformly; dA = 2π r dh.
            let w = 2.0 * PI * r * r / n as f64;
            for i in 1..=n {
                let h = r * halton(i, 2);
                let rho = (r * r - h * h).max(0.0).sqrt();
                let phi = 2.0 * PI * halton(i, 3);
                out.push(([rho * phi.cos(), rho * phi.sin(), -h], w));
            }
        }
        _ => {
            let disk = PI * r * r / n as f64;
            for i in 1..=n {
                let rho = r * halton(i, 2).sqrt();
                let phi = 2.0 * PI * halton(i, 3);
                let (x, y) = (rho * phi.cos(), rho * phi.sin());
                let w = chamber.roof_area_element(x, y) * disk;
                out.push(([x, y, chamber.roof_z(x, y)], w));
            }
        }
    }
    out
}

impl GapSamples {
    /// `n_interior` quasi-random volume samples (the full count for tables, fewer for the travel pass).
    fn new(chamber: &Chamber, plugs: &[[f64; 3]], gap: f64, roof: &[([f64; 3], f64)], n_interior: usize) -> Self {
        let r = chamber.radius();
        let (rb, depth) = chamber.bowl_dims().unwrap_or((0.0, 0.0));
        let z_lo = -chamber.max_roof_height();
        let z_hi = gap + depth;
        let height = z_hi - z_lo;

        // Volume: Halton points in the bounding box, weight = box volume / N for inside points.
        let w_vol = (2.0 * r) * (2.0 * r) * height / n_interior as f64;
        let mut interior = Vec::new();
        for i in 1..=n_interior {
            let p = [
                (2.0 * halton(i, 2) - 1.0) * r,
                (2.0 * halton(i, 3) - 1.0) * r,
                z_lo + halton(i, 5) * height,
            ];
            if chamber.contains(p, gap) {
                interior.push((nearest(p, plugs), w_vol));
            }
        }

        // Head: roof samples are gap-independent.
        let head: Vec<(f64, f64)> = roof.iter().map(|&(p, w)| (nearest(p, plugs), w)).collect();

        // Piston: crown annulus (bowl radius .. r) on the crown surface (z = gap minus the dome),
        // bowl floor and bowl wall.
        let n = SURFACE_SAMPLES;
        let mut piston = Vec::with_capacity(3 * n);
        let w_crown = PI * (r * r - rb * rb) / n as f64;
        for i in 1..=n {
            let rho = (rb * rb + halton(i, 2) * (r * r - rb * rb)).sqrt();
            let phi = 2.0 * PI * halton(i, 3);
            let (x, y) = (rho * phi.cos(), rho * phi.sin());
            let p = [x, y, gap - chamber.dome_height(x, y)];
            piston.push((nearest(p, plugs), w_crown * chamber.crown_area_element(x, y)));
        }
        if rb > 0.0 {
            let w_floor = PI * rb * rb / n as f64;
            for i in 1..=n {
                let rho = rb * halton(i, 2).sqrt();
                let phi = 2.0 * PI * halton(i, 3);
                let p = [rho * phi.cos(), rho * phi.sin(), gap + depth];
                piston.push((nearest(p, plugs), w_floor));
            }
            let w_wall = 2.0 * PI * rb * depth / n as f64;
            for i in 1..=n {
                let phi = 2.0 * PI * halton(i, 2);
                let z = gap + depth * halton(i, 3);
                let p = [rb * phi.cos(), rb * phi.sin(), z];
                piston.push((nearest(p, plugs), w_wall));
            }
        }

        // Liner: from the roof edge (z_edge(θ)) up to the piston surface at the bore edge, area
        // element r dθ dz.
        let mut liner = Vec::with_capacity(n);
        for i in 1..=n {
            let th = 2.0 * PI * halton(i, 2);
            let (c, s) = (th.cos(), th.sin());
            let z_edge = chamber.roof_z(r * c, r * s);
            let z_piston = gap - chamber.dome_height(r * c, r * s);
            let z = z_edge + halton(i, 3) * (z_piston - z_edge);
            let p = [r * c, r * s, z];
            let w = 2.0 * PI * r * (z_piston - z_edge) / n as f64;
            liner.push((nearest(p, plugs), w));
        }

        let travel = interior
            .iter()
            .chain(head.iter())
            .chain(piston.iter())
            .chain(liner.iter())
            .filter(|(_, w)| *w > 0.0)
            .map(|(d, _)| *d)
            .fold(0.0, f64::max);

        Self { interior, head, piston, liner, travel }
    }
}

/// Unit directions of a Fibonacci lattice on the sphere.
fn fibonacci_directions(n: usize) -> Vec<[f64; 3]> {
    let golden = PI * (3.0 - 5f64.sqrt());
    (0..n)
        .map(|i| {
            let z = 1.0 - (2.0 * i as f64 + 1.0) / n as f64;
            let rho = (1.0 - z * z).max(0.0).sqrt();
            let phi = golden * i as f64;
            [rho * phi.cos(), rho * phi.sin(), z]
        })
        .collect()
}

/// Free front area (m²) at radius `r` and gap `gap`: sum over spheres of the lattice fraction that
/// lies inside the chamber and outside every other sphere.
fn free_front_area(chamber: &Chamber, plugs: &[[f64; 3]], gap: f64, r: f64, dirs: &[[f64; 3]]) -> f64 {
    if r <= 0.0 || plugs.is_empty() {
        return 0.0;
    }
    let r2 = r * r;
    let mut total = 0.0;
    for (i, p) in plugs.iter().enumerate() {
        let mut free = 0usize;
        for u in dirs {
            let q = [p[0] + r * u[0], p[1] + r * u[1], p[2] + r * u[2]];
            if !chamber.contains(q, gap) {
                continue;
            }
            let covered = plugs.iter().enumerate().any(|(j, pj)| {
                if j == i {
                    return false;
                }
                let d = [q[0] - pj[0], q[1] - pj[1], q[2] - pj[2]];
                d[0] * d[0] + d[1] * d[1] + d[2] * d[2] < r2
            });
            if !covered {
                free += 1;
            }
        }
        total += 4.0 * PI * r2 * free as f64 / dirs.len() as f64;
    }
    total
}

/// Tables of flame volume, free front area and wetted wall areas over `(r, gap)`.
#[derive(Debug, Clone, PartialEq)]
pub struct FlameTables {
    r_max: f64,
    gap_min: f64,
    gap_max: f64,
    n_radius: usize,
    n_gap: usize,
    /// Row-major `[gap][radius]`.
    volume_tab: Vec<f64>,
    area_tab: Vec<f64>,
    wet_head_tab: Vec<f64>,
    wet_piston_tab: Vec<f64>,
    wet_liner_tab: Vec<f64>,
}

impl FlameTables {
    /// Builds the tables for `chamber`, plugs at `ignition_points` (m), gaps in `[gap_min, gap_max]`
    /// (m) and `n_radius` radii in `[0, max_radius]`. Deterministic.
    ///
    /// `n_radius` is raised to at least 2. If `gap_max <= gap_min`, a single gap row at `gap_min`
    /// is built and queries ignore the gap argument.
    pub fn compute(
        chamber: &Chamber,
        ignition_points: &[[f64; 3]],
        gap_min: f64,
        gap_max: f64,
        n_radius: usize,
        n_gap: usize,
    ) -> FlameTables {
        let plugs = dedup_plugs(ignition_points);
        let n_radius = n_radius.max(2);
        let (gap_max, n_gap) = if gap_max > gap_min { (gap_max, n_gap.max(2)) } else { (gap_min, 1) };
        let gaps: Vec<f64> = (0..n_gap)
            .map(|i| {
                if n_gap == 1 {
                    gap_min
                } else {
                    gap_min + (gap_max - gap_min) * i as f64 / (n_gap - 1) as f64
                }
            })
            .collect();

        let roof = roof_samples(chamber);
        let r_max = if plugs.is_empty() {
            chamber.radius()
        } else {
            let travel = gaps
                .iter()
                .map(|&g| GapSamples::new(chamber, &plugs, g, &roof, TRAVEL_SAMPLES).travel)
                .fold(0.0, f64::max);
            (travel * TRAVEL_MARGIN).max(1e-9)
        };
        let radii: Vec<f64> = (0..n_radius).map(|j| r_max * j as f64 / (n_radius - 1) as f64).collect();

        let dirs = fibonacci_directions(FIBONACCI_DIRECTIONS);
        let len = n_gap * n_radius;
        let mut t = FlameTables {
            r_max,
            gap_min,
            gap_max,
            n_radius,
            n_gap,
            volume_tab: vec![0.0; len],
            area_tab: vec![0.0; len],
            wet_head_tab: vec![0.0; len],
            wet_piston_tab: vec![0.0; len],
            wet_liner_tab: vec![0.0; len],
        };
        for (i, &g) in gaps.iter().enumerate() {
            let s = GapSamples::new(chamber, &plugs, g, &roof, INTERIOR_SAMPLES);
            let vol = binned_cumulative(&s.interior, &radii);
            let head = binned_cumulative(&s.head, &radii);
            let piston = binned_cumulative(&s.piston, &radii);
            let liner = binned_cumulative(&s.liner, &radii);
            for (j, &r) in radii.iter().enumerate() {
                let k = i * n_radius + j;
                t.volume_tab[k] = vol[j];
                t.wet_head_tab[k] = head[j];
                t.wet_piston_tab[k] = piston[j];
                t.wet_liner_tab[k] = liner[j];
                t.area_tab[k] = free_front_area(chamber, &plugs, g, r, &dirs);
            }
        }
        t
    }

    /// Largest tabulated radius (m); at this radius the flame covers the whole chamber.
    pub fn max_radius(&self) -> f64 {
        self.r_max
    }

    /// Gap rows on both sides of `gap`, and the weight of the second.
    #[inline]
    fn gap_rows(&self, gap: f64) -> (usize, usize, f64) {
        if self.n_gap == 1 {
            return (0, 0, 0.0);
        }
        let s = ((gap - self.gap_min) / (self.gap_max - self.gap_min)).clamp(0.0, 1.0) * (self.n_gap - 1) as f64;
        let i0 = (s.floor() as usize).min(self.n_gap - 2);
        (i0, i0 + 1, s - i0 as f64)
    }

    /// Bilinear interpolation of a row-major table at `(r, gap)`; arguments are clamped to the grid.
    fn interp(&self, tab: &[f64], r: f64, gap: f64) -> f64 {
        let nr = self.n_radius;
        let x = if self.r_max > 0.0 {
            (r / self.r_max * (nr - 1) as f64).clamp(0.0, (nr - 1) as f64)
        } else {
            0.0
        };
        let j0 = (x.floor() as usize).min(nr - 2);
        let fj = x - j0 as f64;
        let (i0, i1, fi) = self.gap_rows(gap);
        let v = |i: usize, j: usize| tab[i * nr + j];
        let lo = v(i0, j0) * (1.0 - fj) + v(i0, j0 + 1) * fj;
        let hi = v(i1, j0) * (1.0 - fj) + v(i1, j0 + 1) * fj;
        lo * (1.0 - fi) + hi * fi
    }

    /// Volume of (union of spheres of radius `r` at the plugs) ∩ chamber, m³.
    pub fn volume(&self, r: f64, gap: f64) -> f64 {
        self.interp(&self.volume_tab, r, gap)
    }

    /// Free flame-front area (m²), see module documentation.
    pub fn area(&self, r: f64, gap: f64) -> f64 {
        self.interp(&self.area_tab, r, gap)
    }

    /// Wetted wall areas inside the burned region (m²).
    pub fn wetted(&self, r: f64, gap: f64) -> crate::head::chamber::SurfaceAreas {
        crate::head::chamber::SurfaceAreas {
            head: self.interp(&self.wet_head_tab, r, gap),
            piston: self.interp(&self.wet_piston_tab, r, gap),
            liner: self.interp(&self.wet_liner_tab, r, gap),
        }
    }

    /// Front radius (m) whose burned volume equals `v` at `gap`; clamped to `[0, max_radius]`.
    /// Bisection on the monotonic `volume(r, gap)`.
    pub fn radius_for_volume(&self, v: f64, gap: f64) -> f64 {
        if v <= 0.0 {
            return 0.0;
        }
        // At a given gap the volume is linear between the radii of the table: find the interval by
        // bisection on the nodes, then invert the line.
        let nr = self.n_radius;
        let (i0, i1, fi) = self.gap_rows(gap);
        let at = |j: usize| self.volume_tab[i0 * nr + j] * (1.0 - fi) + self.volume_tab[i1 * nr + j] * fi;
        if v >= at(nr - 1) {
            return self.r_max;
        }
        let (mut lo, mut hi) = (0, nr - 1);
        while hi - lo > 1 {
            let mid = (lo + hi) / 2;
            if at(mid) < v {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        let (a, b) = (at(lo), at(hi));
        let f = if b > a { ((v - a) / (b - a)).clamp(0.0, 1.0) } else { 0.0 };
        (lo as f64 + f) / (nr - 1) as f64 * self.r_max
    }

    /// Largest distance (m) from any chamber point to its nearest ignition point at `gap`.
    /// Evaluated on quasi-random interior samples and on the wall surfaces. Returns `INFINITY`
    /// if `ignition_points` is empty.
    pub fn max_travel_distance(chamber: &Chamber, ignition_points: &[[f64; 3]], gap: f64) -> f64 {
        let plugs = dedup_plugs(ignition_points);
        if plugs.is_empty() {
            return f64::INFINITY;
        }
        let roof = roof_samples(chamber);
        GapSamples::new(chamber, &plugs, gap, &roof, TRAVEL_SAMPLES).travel
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::head::chamber::{PistonCrown, RoofShape};
    use crate::units::{Angle, Length};

    const BORE: f64 = 0.086;
    const GAP: f64 = 0.02;

    fn flat_chamber() -> Chamber {
        Chamber { bore: Length::new(BORE), roof: RoofShape::Flat, crown: PistonCrown::Flat }
    }

    fn coarse(ch: &Chamber, plugs: &[[f64; 3]]) -> FlameTables {
        FlameTables::compute(ch, plugs, 0.01, 0.03, 40, 5)
    }

    #[test]
    fn single_plug_volume_small_radius() {
        // V = (2/3)π r³ for r < gap (sphere fully above the deck plane, below the crown).
        let ch = flat_chamber();
        let t = coarse(&ch, &[[0.0, 0.0, 0.0]]);
        let r = 0.017;
        let exact = 2.0 / 3.0 * PI * r * r * r;
        let v = t.volume(r, GAP);
        assert!((v - exact).abs() / exact < 0.05, "v {v} exact {exact}");
    }

    #[test]
    fn single_plug_volume_cap_regime() {
        // V = π(r² h − h³/3) for gap ≤ r ≤ B/2, h = gap.
        let ch = flat_chamber();
        let t = coarse(&ch, &[[0.0, 0.0, 0.0]]);
        let r = 0.03;
        let h = GAP;
        let exact = PI * (r * r * h - h * h * h / 3.0);
        let v = t.volume(r, GAP);
        assert!((v - exact).abs() / exact < 0.02, "v {v} exact {exact}");
    }

    #[test]
    fn single_plug_area_matches_analytic() {
        let ch = flat_chamber();
        let t = coarse(&ch, &[[0.0, 0.0, 0.0]]);
        // r < gap: hemisphere above the deck plane.
        let r = 0.015;
        assert!((t.area(r, GAP) - 2.0 * PI * r * r).abs() / (2.0 * PI * r * r) < 0.02);
        // gap ≤ r ≤ B/2: spherical zone of height h = gap, A = 2π r h.
        let r = 0.03;
        let exact = 2.0 * PI * r * GAP;
        assert!((t.area(r, GAP) - exact).abs() / exact < 0.02, "area {} exact {exact}", t.area(r, GAP));
    }

    #[test]
    fn two_plugs_area_below_twice_single_once_overlapping() {
        let ch = flat_chamber();
        let p1 = [-0.01, 0.0, 0.0];
        let p2 = [0.01, 0.0, 0.0];
        let single = coarse(&ch, &[p1]);
        let double = coarse(&ch, &[p1, p2]);
        let r = 0.015; // spheres overlap: centres 20 mm apart, radius 15 mm.
        let a1 = single.area(r, GAP);
        let a2 = double.area(r, GAP);
        assert!(a2 < 2.0 * a1, "a2 {a2} 2*a1 {}", 2.0 * a1);
        assert!(a2 > a1);
    }

    #[test]
    fn volume_derivative_matches_area() {
        let ch = flat_chamber();
        let plugs = [[-0.01, 0.0, 0.0], [0.01, 0.0, 0.0]];
        let t = FlameTables::compute(&ch, &plugs, GAP, GAP, 48, 1);
        let dr = t.max_radius() / 47.0;
        let r = 0.012;
        let dvdr = (t.volume(r + dr, GAP) - t.volume(r - dr, GAP)) / (2.0 * dr);
        let a = t.area(r, GAP);
        assert!((dvdr - a).abs() / a < 0.1, "dV/dr {dvdr} area {a}");
    }

    #[test]
    fn radius_for_volume_inverts_volume() {
        let ch = flat_chamber();
        let t = coarse(&ch, &[[0.0, 0.0, 0.0]]);
        for r in [0.01, 0.02, 0.035] {
            let v = t.volume(r, GAP);
            let back = t.radius_for_volume(v, GAP);
            assert!((back - r).abs() < 1e-6, "r {r} back {back}");
        }
        assert_eq!(t.radius_for_volume(-1.0, GAP), 0.0);
        assert_eq!(t.radius_for_volume(1.0, GAP), t.max_radius());
    }

    #[test]
    fn full_flame_covers_chamber_and_wets_everything() {
        let ch = flat_chamber();
        let t = coarse(&ch, &[[0.0, 0.0, 0.0]]);
        let rmax = t.max_radius();
        let total = ch.volume(GAP);
        assert!((t.volume(rmax, GAP) - total).abs() / total < 0.02);
        let w = t.wetted(rmax, GAP);
        let s = ch.surface_areas(GAP);
        assert!((w.head - s.head).abs() / s.head < 0.02);
        assert!((w.piston - s.piston).abs() / s.piston < 0.02);
        assert!((w.liner - s.liner).abs() / s.liner < 0.02);
    }

    #[test]
    fn max_travel_distance_flat_single_plug() {
        // Farthest chamber point from the axis plug: rim at the crown, distance sqrt(R² + gap²).
        let ch = flat_chamber();
        let d = FlameTables::max_travel_distance(&ch, &[[0.0, 0.0, 0.0]], GAP);
        let exact = ((BORE / 2.0).powi(2) + GAP * GAP).sqrt();
        assert!((d - exact).abs() / exact < 0.02, "d {d} exact {exact}");
    }

    #[test]
    fn domed_piston_full_flame_covers_chamber_and_wets_everything() {
        // 97 mm bore, 18° pent roof, 11.5 mm dome (450 cc single, CR ≈ 13): the sampled volume and
        // wall areas must match the exact dome geometry of `Chamber`.
        for roof in [RoofShape::PentRoof { roof_angle: Angle::from_deg(18.0) }, RoofShape::Hemispherical] {
            let ch = Chamber { bore: Length::from_mm(97.0), roof, crown: PistonCrown::Dome { height: Length::from_mm(11.5) } };
            let plug = ch.plug_point(0.0, 0.0, 0.002);
            let gap = 0.002;
            let t = FlameTables::compute(&ch, &[plug], gap, gap, 40, 1);
            let rmax = t.max_radius();
            let total = ch.volume(gap);
            let v = t.volume(rmax, gap);
            assert!((v - total).abs() / total < 0.02, "{roof:?}: v {v} total {total}");
            let w = t.wetted(rmax, gap);
            let s = ch.surface_areas(gap);
            assert!((w.head - s.head).abs() / s.head < 0.02, "{roof:?}: head {} {}", w.head, s.head);
            assert!((w.piston - s.piston).abs() / s.piston < 0.02, "{roof:?}: piston {} {}", w.piston, s.piston);
            assert!((w.liner - s.liner).abs() / s.liner < 0.02, "{roof:?}: liner {} {}", w.liner, s.liner);
        }
    }

    #[test]
    fn pent_roof_compute_runs_and_is_monotonic() {
        let ch = Chamber {
            bore: Length::new(BORE),
            roof: RoofShape::PentRoof { roof_angle: Angle::from_deg(15.0) },
            crown: PistonCrown::Flat,
        };
        let plug = ch.plug_point(0.0, 0.0, 0.0);
        let t = coarse(&ch, &[plug]);
        let mut prev = 0.0;
        for k in 0..=10 {
            let r = t.max_radius() * k as f64 / 10.0;
            let v = t.volume(r, 0.015);
            assert!(v + 1e-12 >= prev);
            prev = v;
        }
    }
}

#[cfg(test)]
mod timing {
    use super::*;
    use crate::head::chamber::{PistonCrown, RoofShape};
    use crate::units::{Angle, Length};

    /// Release-mode budget check for a 64 × 32 table with two plugs in a pent-roof chamber.
    /// Run with `cargo test --release -- --ignored`.
    #[test]
    #[ignore]
    fn table_64x32_is_fast_in_release() {
        let ch = Chamber {
            bore: Length::new(0.086),
            roof: RoofShape::PentRoof { roof_angle: Angle::from_deg(15.0) },
            crown: PistonCrown::Bowl { diameter: Length::new(0.05), depth: Length::new(0.008) },
        };
        let plugs = [ch.plug_point(-0.012, 0.0, 0.0), ch.plug_point(0.012, 0.0, 0.0)];
        let start = std::time::Instant::now();
        let t = FlameTables::compute(&ch, &plugs, 0.005, 0.08, 64, 32);
        let elapsed = start.elapsed().as_secs_f64();
        assert!(t.max_radius() > 0.0);

        assert!(elapsed < 1.0, "table took {elapsed:.3} s");
    }
}
