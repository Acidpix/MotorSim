//! Procedural triangle meshes (metres, right-handed, counter-clockwise front faces).

use glam::{Mat3, Mat4, Vec2, Vec3};
use std::f32::consts::TAU;

/// Indexed triangle mesh with one normal per vertex.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Mesh {
    /// Vertex positions.
    pub positions: Vec<Vec3>,
    /// Unit vertex normals.
    pub normals: Vec<Vec3>,
    /// Triangles, three indices each, counter-clockwise seen from the side the normals point to.
    pub indices: Vec<u32>,
    /// Position of every vertex in the cells of a pipe (0 at the left end, `n_cells` at the right
    /// one); empty for a mesh of uniform colour.
    pub coords: Vec<f32>,
}

impl Mesh {
    /// Adds a vertex and returns its index.
    pub fn vertex(&mut self, p: Vec3, n: Vec3) -> u32 {
        self.positions.push(p);
        self.normals.push(n.normalize_or_zero());
        (self.positions.len() - 1) as u32
    }

    /// Adds a triangle.
    pub fn tri(&mut self, a: u32, b: u32, c: u32) {
        self.indices.extend_from_slice(&[a, b, c]);
    }

    /// Adds a quad `a b c d` (counter-clockwise).
    pub fn quad(&mut self, a: u32, b: u32, c: u32, d: u32) {
        self.tri(a, b, c);
        self.tri(a, c, d);
    }

    /// Number of triangles.
    pub fn triangle_count(&self) -> usize {
        self.indices.len() / 3
    }

    /// Appends another mesh.
    pub fn append(&mut self, o: &Mesh) {
        let base = self.positions.len() as u32;
        if !self.coords.is_empty() || !o.coords.is_empty() {
            self.coords.resize(self.positions.len(), 0.0);
            self.coords.extend_from_slice(&o.coords);
            self.coords.resize(self.positions.len() + o.positions.len(), 0.0);
        }
        self.positions.extend_from_slice(&o.positions);
        self.normals.extend_from_slice(&o.normals);
        self.indices.extend(o.indices.iter().map(|i| i + base));
    }

    /// The mesh transformed by `m` (normals by the inverse transpose; winding kept for a
    /// mirroring transform by reversing the triangles).
    pub fn transformed(&self, m: Mat4) -> Mesh {
        let n = Mat3::from_mat4(m).inverse().transpose();
        let mut out = Mesh {
            positions: self.positions.iter().map(|&p| m.transform_point3(p)).collect(),
            normals: self.normals.iter().map(|&v| (n * v).normalize_or_zero()).collect(),
            indices: self.indices.clone(),
            coords: self.coords.clone(),
        };
        if Mat3::from_mat4(m).determinant() < 0.0 {
            for t in out.indices.chunks_mut(3) {
                t.swap(1, 2);
            }
        }
        out
    }

    /// The same surface facing the other way.
    pub fn flipped(&self) -> Mesh {
        let mut out = self.clone();
        for n in &mut out.normals {
            *n = -*n;
        }
        for t in out.indices.chunks_mut(3) {
            t.swap(1, 2);
        }
        out
    }

    /// Axis-aligned bounds `(min, max)`; zero for an empty mesh.
    pub fn bounds(&self) -> (Vec3, Vec3) {
        if self.positions.is_empty() {
            return (Vec3::ZERO, Vec3::ZERO);
        }
        self.positions.iter().fold((Vec3::splat(f32::MAX), Vec3::splat(f32::MIN)), |(a, b), &p| (a.min(p), b.max(p)))
    }

    /// Surface of revolution about +z. `profile` is a polyline of `(r, z)` points running so that
    /// the outside is on its right (bottom axis → outer wall upwards → top axis). Every profile
    /// edge is a band with its own normal: edges between bands stay sharp.
    pub fn lathe(profile: &[(f32, f32)], segments: usize) -> Mesh {
        let mut m = Mesh::default();
        let seg = segments.max(3);
        for w in profile.windows(2) {
            let (r0, z0) = w[0];
            let (r1, z1) = w[1];
            let (dr, dz) = (r1 - r0, z1 - z0);
            if dr.abs() + dz.abs() < 1e-9 {
                continue;
            }
            let (nr, nz) = (dz, -dr);
            let base = m.positions.len() as u32;
            for k in 0..=seg {
                let a = TAU * k as f32 / seg as f32;
                let (c, s) = (a.cos(), a.sin());
                let n = Vec3::new(nr * c, nr * s, nz);
                m.vertex(Vec3::new(r0 * c, r0 * s, z0), n);
                m.vertex(Vec3::new(r1 * c, r1 * s, z1), n);
            }
            for k in 0..seg as u32 {
                let (v00, v10, v01, v11) = (base + 2 * k, base + 2 * k + 1, base + 2 * k + 2, base + 2 * k + 3);
                m.quad(v00, v01, v11, v10);
            }
        }
        m
    }

    /// Surface of revolution about +z, as [`Mesh::lathe`], whose corners are rounded to about `round`: machined parts
    /// have no sharp edges, and the rounding catches the light. A profile that ends where it starts is closed.
    pub fn lathe_soft(profile: &[(f32, f32)], segments: usize, round: f32) -> Mesh {
        let mut q: Vec<Vec2> = Vec::with_capacity(profile.len());
        for &(r, z) in profile {
            if q.last().is_none_or(|p| p.distance(Vec2::new(r, z)) > 1e-7) {
                q.push(Vec2::new(r, z));
            }
        }
        let mut m = Mesh::default();
        if q.len() < 2 {
            return m;
        }
        let closed = q[0].distance(q[q.len() - 1]) < 1e-7;
        let n = q.len();
        let normal = |a: Vec2, b: Vec2| { let e = (b - a).normalize_or_zero(); Vec2::new(e.y, -e.x) };
        // Points of the rounded profile with their normals.
        let mut line: Vec<(Vec2, Vec2)> = Vec::new();
        for i in 0..n {
            let before = if i > 0 { Some(q[i - 1]) } else if closed { Some(q[n - 2]) } else { None };
            let after = if i + 1 < n { Some(q[i + 1]) } else if closed { Some(q[1]) } else { None };
            let p = q[i];
            match (before, after) {
                // Not on the axis, where there is no edge.
                (Some(a), Some(b)) if p.x > 1e-6 => {
                    let (na, nb) = (normal(a, p), normal(p, b));
                    let c = round.min(0.45 * p.distance(a)).min(0.45 * p.distance(b)).min(0.45 * p.x);
                    let (from, to) = (p + (a - p).normalize_or_zero() * c, p + (b - p).normalize_or_zero() * c);
                    if c < 1e-8 {
                        // No rounding: the surface is smooth where the edges turn little, sharp elsewhere.
                        if na.dot(nb) > 0.7 { line.push((p, (na + nb).normalize_or(nb))) } else { line.extend([(p, na), (p, nb)]) }
                        continue;
                    }
                    let steps = if na.dot(nb) > 0.98 { 1 } else { 4 };
                    for k in 0..=steps {
                        let t = k as f32 / steps as f32;
                        // Quadratic arc, tangent to both edges.
                        let at = from * (1.0 - t) * (1.0 - t) + p * 2.0 * t * (1.0 - t) + to * t * t;
                        let way = (p - from) * (1.0 - t) + (to - p) * t;
                        line.push((at, normal(Vec2::ZERO, way)));
                    }
                }
                (Some(a), Some(b)) => line.extend([(p, normal(a, p)), (p, normal(p, b))]),
                (Some(a), None) => line.push((p, normal(a, p))),
                (None, Some(b)) => line.push((p, normal(p, b))),
                (None, None) => {}
            }
        }
        if closed {
            // The rounding of the join was made at both ends.
            let k = line.len() - line.iter().rposition(|l| l.0.distance(line[0].0) < 1e-7).unwrap_or(line.len() - 1) - 1;
            line.truncate(line.len() - k);
        }
        let seg = segments.max(3);
        for k in 0..=seg {
            let (s, c) = (TAU * k as f32 / seg as f32).sin_cos();
            for &(p, n) in &line {
                m.vertex(Vec3::new(p.x * c, p.x * s, p.y), Vec3::new(n.x * c, n.x * s, n.y));
            }
        }
        let row = line.len() as u32;
        for k in 0..seg as u32 {
            for i in 0..row - 1 {
                if line[i as usize].0.distance(line[i as usize + 1].0) > 1e-8 {
                    let v = k * row + i;
                    m.quad(v, v + row, v + row + 1, v + 1);
                }
            }
        }
        m
    }

    /// Surface of revolution with normals averaged at the profile points (smooth along the
    /// profile), for fillets, tori and spheres.
    pub fn lathe_smooth(profile: &[(f32, f32)], segments: usize) -> Mesh {
        let mut m = Mesh::default();
        let seg = segments.max(3);
        let np = profile.len();
        if np < 2 {
            return m;
        }
        let edge_n = |i: usize| -> Vec2 {
            let (r0, z0) = profile[i];
            let (r1, z1) = profile[i + 1];
            Vec2::new(z1 - z0, -(r1 - r0)).normalize_or_zero()
        };
        let pn: Vec<Vec2> = (0..np)
            .map(|i| {
                let a = if i > 0 { edge_n(i - 1) } else { Vec2::ZERO };
                let b = if i + 1 < np { edge_n(i) } else { Vec2::ZERO };
                (a + b).normalize_or_zero()
            })
            .collect();
        for k in 0..=seg {
            let a = TAU * k as f32 / seg as f32;
            let (c, s) = (a.cos(), a.sin());
            for (i, &(r, z)) in profile.iter().enumerate() {
                m.vertex(Vec3::new(r * c, r * s, z), Vec3::new(pn[i].x * c, pn[i].x * s, pn[i].y));
            }
        }
        let row = np as u32;
        for k in 0..seg as u32 {
            for i in 0..(np - 1) as u32 {
                let v00 = k * row + i;
                let v10 = v00 + 1;
                let v01 = v00 + row;
                let v11 = v01 + 1;
                m.quad(v00, v01, v11, v10);
            }
        }
        m
    }

    /// Closed cylinder of radius 1 from z = 0 to z = 1.
    pub fn cylinder(segments: usize) -> Mesh {
        Mesh::lathe(&[(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)], segments)
    }

    /// Open cylindrical surface of radius 1 from z = 0 to z = 1 seen from inside (normals inward).
    pub fn tube_inward(segments: usize) -> Mesh {
        Mesh::lathe(&[(1.0, 1.0), (1.0, 0.0)], segments)
    }

    /// Closed thick tube (annulus) between radii `r_in` and 1, z from 0 to 1.
    pub fn annulus(r_in: f32, segments: usize) -> Mesh {
        Mesh::lathe(&[(r_in, 0.0), (1.0, 0.0), (1.0, 1.0), (r_in, 1.0), (r_in, 0.0)], segments)
    }

    /// Unit sphere centred at the origin.
    pub fn sphere(segments: usize, rings: usize) -> Mesh {
        let rings = rings.max(2);
        let profile: Vec<(f32, f32)> = (0..=rings)
            .map(|i| {
                let a = std::f32::consts::PI * (i as f32 / rings as f32 - 0.5);
                (a.cos().max(0.0), a.sin())
            })
            .collect();
        let mut m = Mesh::lathe_smooth(&profile, segments);
        // Exact radial normals.
        for (p, n) in m.positions.iter().zip(m.normals.iter_mut()) {
            *n = p.normalize_or_zero();
        }
        m
    }

    /// Unit cube `[-0.5, 0.5]³` with flat faces.
    pub fn cuboid() -> Mesh {
        let mut m = Mesh::default();
        let faces = [
            (Vec3::X, Vec3::Y, Vec3::Z),
            (-Vec3::X, Vec3::Z, Vec3::Y),
            (Vec3::Y, Vec3::Z, Vec3::X),
            (-Vec3::Y, Vec3::X, Vec3::Z),
            (Vec3::Z, Vec3::X, Vec3::Y),
            (-Vec3::Z, Vec3::Y, Vec3::X),
        ];
        for (n, u, v) in faces {
            let c = n * 0.5;
            let a = m.vertex(c - u * 0.5 - v * 0.5, n);
            let b = m.vertex(c + u * 0.5 - v * 0.5, n);
            let cc = m.vertex(c + u * 0.5 + v * 0.5, n);
            let d = m.vertex(c - u * 0.5 + v * 0.5, n);
            // u × v = n for every face above, so a b c d is counter-clockwise seen from outside.
            m.quad(a, b, cc, d);
        }
        m
    }

    /// Box between two corners.
    pub fn block(min: Vec3, max: Vec3) -> Mesh {
        Mesh::cuboid().transformed(Mat4::from_translation((min + max) * 0.5) * Mat4::from_scale(max - min))
    }

    /// Torus about +z, major radius `big`, minor radius `small`.
    pub fn torus(big: f32, small: f32, segments: usize, sides: usize) -> Mesh {
        let sides = sides.max(3);
        let profile: Vec<(f32, f32)> = (0..=sides)
            .map(|i| {
                let a = -std::f32::consts::FRAC_PI_2 + TAU * i as f32 / sides as f32;
                (big + small * a.cos(), small * a.sin())
            })
            .collect();
        Mesh::lathe_smooth(&profile, segments)
    }

    /// Open tube swept along `path` with the radius `radius(i)` at point `i` (parallel-transport
    /// frames, smooth normals).
    pub fn sweep(path: &[Vec3], radius: impl Fn(usize) -> f32, segments: usize) -> Mesh {
        Mesh::sweep_between(path, [None; 2], radius, segments)
    }

    /// Same with the directions of the path at its ends, when they are known better than by its
    /// last points: the end rings are square to them.
    pub fn sweep_between(path: &[Vec3], ends: [Option<Vec3>; 2], radius: impl Fn(usize) -> f32, segments: usize) -> Mesh {
        let mut m = Mesh::default();
        let n = path.len();
        if n < 2 {
            return m;
        }
        let seg = segments.max(3);
        let tangent = |i: usize| -> Vec3 {
            if let Some(t) = if i == 0 { ends[0] } else if i + 1 == n { ends[1] } else { None } {
                return t;
            }
            let a = path[i.saturating_sub(1)];
            let b = path[(i + 1).min(n - 1)];
            (b - a).normalize_or(Vec3::Z)
        };
        let mut t = tangent(0);
        let mut u = t.any_orthonormal_vector();
        for (i, &pi) in path.iter().enumerate() {
            let ti = tangent(i);
            // Parallel transport: rotate the frame by the change of tangent.
            let axis = t.cross(ti);
            if axis.length_squared() > 1e-12 {
                let ang = t.dot(ti).clamp(-1.0, 1.0).acos();
                u = glam::Quat::from_axis_angle(axis.normalize(), ang) * u;
            }
            t = ti;
            u = (u - t * u.dot(t)).normalize_or(t.any_orthonormal_vector());
            let v = t.cross(u);
            let r = radius(i);
            for k in 0..=seg {
                let a = TAU * k as f32 / seg as f32;
                let d = u * a.cos() + v * a.sin();
                m.vertex(pi + d * r, d);
            }
        }
        let row = (seg + 1) as u32;
        for i in 0..(n - 1) as u32 {
            for k in 0..seg as u32 {
                let v00 = i * row + k;
                let v01 = v00 + 1;
                let v10 = v00 + row;
                let v11 = v10 + 1;
                m.quad(v00, v01, v11, v10);
            }
        }
        m
    }

    /// Helical coil of wire radius `wire` about +z, coil radius `radius`, from z = 0 to 1.
    pub fn helix(radius: f32, wire: f32, turns: f32, per_turn: usize, sides: usize) -> Mesh {
        let n = ((turns * per_turn as f32).ceil() as usize).max(2);
        let path: Vec<Vec3> = (0..=n)
            .map(|i| {
                let f = i as f32 / n as f32;
                let a = TAU * turns * f;
                Vec3::new(radius * a.cos(), radius * a.sin(), f)
            })
            .collect();
        Mesh::sweep(&path, |_| wire, sides)
    }

    /// Prism from a counter-clockwise outline (star-shaped about its centroid) between z0 and z1.
    pub fn extrude(outline: &[Vec2], z0: f32, z1: f32) -> Mesh {
        let mut m = Mesh::default();
        let n = outline.len();
        if n < 3 {
            return m;
        }
        let c = outline.iter().copied().sum::<Vec2>() / n as f32;
        for (z, up) in [(z0, false), (z1, true)] {
            let nz = if up { Vec3::Z } else { -Vec3::Z };
            let ci = m.vertex(c.extend(z), nz);
            let base = m.positions.len() as u32;
            for p in outline {
                m.vertex(p.extend(z), nz);
            }
            for i in 0..n as u32 {
                let (a, b) = (base + i, base + (i + 1) % n as u32);
                if up { m.tri(ci, a, b) } else { m.tri(ci, b, a) }
            }
        }
        for i in 0..n {
            let a = outline[i];
            let b = outline[(i + 1) % n];
            let e = b - a;
            let nn = Vec3::new(e.y, -e.x, 0.0);
            let v0 = m.vertex(a.extend(z0), nn);
            let v1 = m.vertex(b.extend(z0), nn);
            let v2 = m.vertex(b.extend(z1), nn);
            let v3 = m.vertex(a.extend(z1), nn);
            m.quad(v0, v1, v2, v3);
        }
        m
    }

    /// Plane `z = z` over the rectangle `[min, max]` with round holes, facing +z (`up`) or −z.
    /// The holes are sorted along x; each one sits in its own cell, split half-way between
    /// neighbouring holes, so every cell is star-shaped about its hole centre.
    pub fn plate_with_holes(min: Vec2, max: Vec2, holes: &[(Vec2, f32)], z: f32, up: bool, segments: usize) -> Mesh {
        let mut m = Mesh::default();
        let mut hs: Vec<(Vec2, f32)> = holes.to_vec();
        hs.sort_by(|a, b| a.0.x.total_cmp(&b.0.x));
        let nz = if up { Vec3::Z } else { -Vec3::Z };
        if hs.is_empty() {
            let v = [min, Vec2::new(max.x, min.y), max, Vec2::new(min.x, max.y)].map(|p| m.vertex(p.extend(z), nz));
            if up { m.quad(v[0], v[1], v[2], v[3]) } else { m.quad(v[0], v[3], v[2], v[1]) }
            return m;
        }
        for (i, &(c, r)) in hs.iter().enumerate() {
            let x0 = if i == 0 { min.x } else { 0.5 * (hs[i - 1].0.x + c.x) };
            let x1 = if i + 1 == hs.len() { max.x } else { 0.5 * (hs[i + 1].0.x + c.x) };
            let (lo, hi) = (Vec2::new(x0, min.y), Vec2::new(x1, max.y));
            let mut angles: Vec<f32> = (0..segments.max(8)).map(|k| TAU * k as f32 / segments.max(8) as f32).collect();
            for corner in [lo, Vec2::new(hi.x, lo.y), hi, Vec2::new(lo.x, hi.y)] {
                angles.push((corner - c).to_angle().rem_euclid(TAU));
            }
            angles.sort_by(f32::total_cmp);
            angles.dedup_by(|a, b| (*a - *b).abs() < 1e-6);
            let ring = |a: f32| -> (Vec2, Vec2) {
                let d = Vec2::from_angle(a);
                // Distance to the rectangle boundary along d.
                let tx = if d.x > 1e-9 { (hi.x - c.x) / d.x } else if d.x < -1e-9 { (lo.x - c.x) / d.x } else { f32::MAX };
                let ty = if d.y > 1e-9 { (hi.y - c.y) / d.y } else if d.y < -1e-9 { (lo.y - c.y) / d.y } else { f32::MAX };
                (c + d * r, c + d * tx.min(ty).max(r))
            };
            let k = angles.len();
            for j in 0..k {
                let (a0, a1) = (angles[j], if j + 1 < k { angles[j + 1] } else { angles[0] + TAU });
                let (i0, o0) = ring(a0);
                let (i1, o1) = ring(a1);
                let v = [i0, o0, o1, i1].map(|p| m.vertex(p.extend(z), nz));
                if up { m.quad(v[0], v[1], v[2], v[3]) } else { m.quad(v[0], v[3], v[2], v[1]) }
            }
        }
        m
    }

    /// Flat convex polygon in the plane z = 0 facing +z (fan from the first point).
    pub fn polygon(points: &[Vec2]) -> Mesh {
        let mut m = Mesh::default();
        let v: Vec<u32> = points.iter().map(|p| m.vertex(p.extend(0.0), Vec3::Z)).collect();
        for i in 1..v.len().saturating_sub(1) {
            m.tri(v[0], v[i], v[i + 1]);
        }
        m
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Signed volume by the divergence theorem: positive for a closed outward-facing mesh.
    fn volume(m: &Mesh) -> f32 {
        m.indices.chunks(3).map(|t| m.positions[t[0] as usize].dot(m.positions[t[1] as usize].cross(m.positions[t[2] as usize])) / 6.0).sum()
    }

    /// Normals agree with the winding (geometric normal of each triangle).
    fn winding_matches_normals(m: &Mesh) -> bool {
        m.indices.chunks(3).all(|t| {
            let [a, b, c] = [t[0], t[1], t[2]].map(|i| m.positions[i as usize]);
            let g = (b - a).cross(c - a);
            g.length() < 1e-9 || t.iter().all(|&i| m.normals[i as usize].dot(g) >= -1e-6)
        })
    }

    #[test]
    fn closed_solids_have_the_analytic_volume() {
        let cyl = Mesh::cylinder(256);
        assert!((volume(&cyl) - std::f32::consts::PI).abs() < 1e-3, "{}", volume(&cyl));
        assert!((volume(&Mesh::cuboid()) - 1.0).abs() < 1e-6);
        let s = Mesh::sphere(256, 128);
        assert!((volume(&s) - 4.0 / 3.0 * std::f32::consts::PI).abs() < 2e-3, "{}", volume(&s));
        let a = Mesh::annulus(0.5, 256);
        assert!((volume(&a) - std::f32::consts::PI * 0.75).abs() < 1e-3);
        let t = Mesh::torus(2.0, 0.5, 256, 64);
        // 64-gon cross-section: area smaller by sin(2π/64)/(2π/64) ≈ 0.9984.
        assert!((volume(&t) / (2.0 * std::f32::consts::PI.powi(2) * 2.0 * 0.25) - 1.0).abs() < 3e-3, "{}", volume(&t));
        let e = Mesh::extrude(&[Vec2::new(0.0, 0.0), Vec2::new(2.0, 0.0), Vec2::new(2.0, 1.0), Vec2::new(0.0, 1.0)], 0.0, 3.0);
        assert!((volume(&e) - 6.0).abs() < 1e-5);
        for m in [&cyl, &s, &a, &t, &e, &Mesh::cuboid()] {
            assert!(winding_matches_normals(m));
        }
    }

    #[test]
    fn inward_tube_faces_the_axis() {
        let m = Mesh::tube_inward(32);
        assert!(winding_matches_normals(&m));
        assert!(m.positions.iter().zip(&m.normals).all(|(p, n)| Vec2::new(p.x, p.y).dot(Vec2::new(n.x, n.y)) < 0.0));
    }

    #[test]
    fn plate_area_excludes_the_holes() {
        let holes = [(Vec2::new(-1.0, 0.0), 0.4), (Vec2::new(1.0, 0.0), 0.4)];
        let m = Mesh::plate_with_holes(Vec2::new(-2.0, -1.0), Vec2::new(2.0, 1.0), &holes, 0.0, true, 256);
        let area: f32 = m.indices.chunks(3).map(|t| {
            let [a, b, c] = [t[0], t[1], t[2]].map(|i| m.positions[i as usize]);
            (b - a).cross(c - a).z / 2.0
        }).sum();
        let expect = 8.0 - 2.0 * std::f32::consts::PI * 0.16;
        assert!((area - expect).abs() < 2e-3, "{area} vs {expect}");
        let down = Mesh::plate_with_holes(Vec2::new(-2.0, -1.0), Vec2::new(2.0, 1.0), &holes, 0.0, false, 64);
        assert!(winding_matches_normals(&down) && winding_matches_normals(&m));
    }

    #[test]
    fn mirroring_keeps_outward_winding() {
        let m = Mesh::cylinder(32).transformed(Mat4::from_scale(Vec3::new(-1.0, 1.0, 1.0)));
        assert!(volume(&m) > 0.0 && winding_matches_normals(&m));
    }

    /// Rounded corners take a little matter off and leave the surface closed, its normals outwards.
    #[test]
    fn soft_lathe_is_closed_and_a_little_smaller() {
        let volume = |m: &Mesh| m.indices.chunks(3).map(|t| { let [a, b, c] = [t[0], t[1], t[2]].map(|i| m.positions[i as usize]); a.dot(b.cross(c)) }).sum::<f32>() / 6.0;
        for profile in [&[(0.0, 0.0), (1.0, 0.0), (1.0, 2.0), (0.0, 2.0)][..], &[(0.5, 0.0), (1.0, 0.0), (1.0, 2.0), (0.5, 2.0), (0.5, 0.0)]] {
            let (hard, soft) = (Mesh::lathe(profile, 64), Mesh::lathe_soft(profile, 64, 0.05));
            let (a, b) = (volume(&hard), volume(&soft));
            assert!(b < a && b > 0.98 * a, "{a} {b}");
            for t in soft.indices.chunks(3) {
                let [p, q, r] = [t[0], t[1], t[2]].map(|i| soft.positions[i as usize]);
                let n = (q - p).cross(r - p);
                assert!(n.length() < 1e-9 || t.iter().all(|&i| n.normalize().dot(soft.normals[i as usize]) > 0.5));
            }
        }
    }
}
