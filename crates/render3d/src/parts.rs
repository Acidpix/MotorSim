//! Duct hardware built around the routed centre lines: thick tubes, flanges, clamps, cast and
//! welded vessels, turbochargers, silencers, filters. Diameters, wall thicknesses, volumes and
//! turbocharger wheels are the simulated ones; bolts, beads, clamps and ribs are illustrative **[S]**.

use crate::mesh::Mesh;
use crate::route::{BOX_ROUND, Element, ElementKind, Layout, Port, RoutedPipe, Shape, hermite, silencer_edge, turbo_spacing};
use crate::sdf::{Branch, Prim, Solid};
use glam::{Mat4, Quat, Vec2, Vec3};
use sim_core::engine::snapshot::{EngineGeometry, TurboGeom};
use sim_core::thermal::materials::Material as WallMaterial;
use std::f32::consts::{FRAC_PI_2, PI, TAU};

/// Surface state of a part.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Finish {
    /// Wall of a pipe, in its simulated material.
    Wall(WallMaterial),
    /// Moulded plastic.
    Plastic,
    /// Silicone or rubber hose.
    Rubber,
    /// As-cast aluminium.
    CastAluminium,
    /// Machined aluminium.
    Machined,
    /// Cast iron.
    CastIron,
    /// Zinc-plated fasteners and clamps.
    Bolt,
    /// Weld bead.
    Weld,
    /// Filter paper.
    Paper,
}

/// Where a part takes its temperature and gas colours from.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Source {
    /// Cold hardware.
    None,
    /// Along a pipe: the mesh coordinates run over its cells.
    Pipe(usize),
    /// End of a pipe (`true`: right end).
    PipeEnd(usize, bool),
}

/// Families of parts that can be hidden.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, serde::Serialize, serde::Deserialize)]
pub enum Group {
    /// Pipes, vessels and fittings.
    Ducts,
    /// Turbochargers.
    Turbo,
    /// Small hardware (bolts, beads, clamps).
    Details,
}

/// A fixed part, in world coordinates.
#[derive(Debug, Clone, PartialEq)]
pub struct Part {
    /// Surface.
    pub mesh: Mesh,
    /// Finish.
    pub finish: Finish,
    /// Temperature source.
    pub source: Source,
    /// Gas side of a wall.
    pub inside: bool,
    /// Volume whose gas wets the surface.
    pub volume: Option<usize>,
    /// Port surface cast in the head (part of the head solid).
    pub in_head: bool,
    /// Family.
    pub group: Group,
}

/// Fineness of the meshes, 1 for the normal one.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Detail(pub f32);

impl Detail {
    fn segments(self, n: usize) -> usize {
        ((n as f32 * self.0) as usize).max(10)
    }
}

pub(crate) fn pose(p: Vec3, z: Vec3) -> Mat4 {
    Mat4::from_rotation_translation(Quat::from_rotation_arc(Vec3::Z, z.normalize_or(Vec3::Z)), p)
}

/// Pose with x as close as possible to `x`.
fn pose_x(p: Vec3, z: Vec3, x: Vec3) -> Mat4 {
    let z = z.normalize_or(Vec3::Z);
    let x = (x - z * x.dot(z)).try_normalize().unwrap_or_else(|| z.any_orthonormal_vector());
    Mat4::from_cols(x.extend(0.0), z.cross(x).extend(0.0), z.extend(0.0), p.extend(1.0))
}

/// Outer and inner surfaces of a pipe, with the cell coordinate `s · n_cells` at every vertex.
/// The ends are closed by annuli on the outer surface, square to `ends`: the directions out of the
/// pipe at its left and right ends, where what it meets gives them.
pub fn tube(p: &RoutedPipe, ends: [Option<Vec3>; 2], wall: f32, n_cells: usize, segs: usize) -> (Mesh, Mesh) {
    let r = |s: f32| 0.5 * (p.d[0] + (p.d[1] - p.d[0]) * s);
    // Points closer than an eighth of the diameter add nothing.
    let len = crate::route::length(&p.path).max(1e-4);
    let step = 0.12 * p.d[0].min(p.d[1]).max(0.004) / len;
    let (mut path, mut s) = (Vec::new(), Vec::new());
    for (i, (&q, &f)) in p.path.iter().zip(&p.s).enumerate() {
        if i == 0 || i + 1 == p.path.len() || f - s.last().copied().unwrap_or(0.0) > step {
            path.push(q);
            s.push(f);
        }
    }
    let sweep = |e: f32| {
        let mut m = Mesh::sweep_between(&path, [ends[0].map(|e| -e), ends[1]], |i| r(s[i]) + e, segs);
        m.coords = s.iter().flat_map(|&f| std::iter::repeat_n(f * n_cells as f32, segs + 1)).collect();
        m
    };
    let inner = sweep(0.0).flipped();
    let mut outer = sweep(wall);
    if wall > 0.0 {
        let row = segs + 1;
        for (first, end) in [(0usize, true), (path.len() - 1, false)] {
            let n = ends[usize::from(!end)].unwrap_or_else(|| if end { path[0] - path[1] } else { path[path.len() - 1] - path[path.len() - 2] }.normalize_or(Vec3::Z));
            for k in 0..segs {
                let c = s[first] * n_cells as f32;
                let q = [outer.positions[first * row + k], outer.positions[first * row + k + 1], inner.positions[first * row + k + 1], inner.positions[first * row + k]];
                let v = q.map(|p| outer.vertex(p, n));
                outer.coords.extend([c; 4]);
                if end { outer.quad(v[3], v[2], v[1], v[0]) } else { outer.quad(v[0], v[1], v[2], v[3]) }
            }
        }
    }
    (outer, inner)
}

/// Ring of rectangular section with small chamfers, from z = −h to h.
pub(crate) fn ring(r_in: f32, r_out: f32, h: f32, segs: usize) -> Mesh {
    let c = (0.25 * (r_out - r_in)).min(0.4 * h).min(0.0015);
    Mesh::lathe(&[(r_in, -h), (r_out - c, -h), (r_out, -h + c), (r_out, h - c), (r_out - c, h), (r_in, h), (r_in, -h)], segs)
}

/// Hexagon-head screw: washer face at z = 0, across flats `af`.
pub(crate) fn bolt(af: f32) -> Mesh {
    let r = af / 3f32.sqrt();
    // Head: a hexagon whose corners are turned off by the 30° chamfer of every standard head.
    let (n, zt) = (24usize, 0.62 * af);
    let hex = |k: usize| { let a = TAU * k as f32 / n as f32; let c = 0.5 * af / (((a + TAU / 12.0) % (TAU / 6.0)) - TAU / 12.0).cos(); (Vec2::from_angle(a) * c, c) };
    let mut m = Mesh::lathe_soft(&[(0.0, 0.0), (1.18 * r, 0.0), (1.18 * r, 0.07 * af), (0.95 * r, 0.14 * af), (0.0, 0.14 * af)], 24, 0.03 * af);
    let top = |c: f32| zt - (c - 0.47 * af).max(0.0) * 0.577;
    let flat = |k: usize| Vec2::from_angle(((k as f32 + 0.5) / 4.0 + 0.5).floor() * TAU / 6.0);
    for k in 0..n {
        let ((p, cp), (q, cq)) = (hex(k), hex(k + 1));
        let side = flat(k).extend(0.0);
        let v = [p.extend(0.12 * af), q.extend(0.12 * af), q.extend(top(cq)), p.extend(top(cp))].map(|x| m.vertex(x, side));
        m.quad(v[0], v[1], v[2], v[3]);
        let (pi, qi) = (p.normalize() * 0.47 * af, q.normalize() * 0.47 * af);
        let slope = |u: Vec2| (u.normalize() * 0.5).extend(0.866);
        let v = [(p.extend(top(cp)), slope(p)), (q.extend(top(cq)), slope(q)), (qi.extend(zt), slope(q)), (pi.extend(zt), slope(p))].map(|(x, n)| m.vertex(x, n));
        m.quad(v[0], v[1], v[2], v[3]);
        let v = [Vec2::ZERO.extend(zt), pi.extend(zt), qi.extend(zt)].map(|x| m.vertex(x, Vec3::Z));
        m.tri(v[0], v[1], v[2]);
    }
    m
}

/// Two-bolt flange plate around a hole of radius `r` (rounded lozenge), z from 0 to `t`, bolts
/// along ±x. Returns the plate and its screws.
fn flange(r: f32, t: f32, segs: usize) -> (Mesh, Mesh) {
    let af = (0.45 * r).clamp(0.006, 0.013);
    let e = r + 0.75 * af + 0.002;
    // Hull of a disc and two ears.
    let mut pts = Vec::new();
    for k in 0..segs {
        let u = Vec2::from_angle(TAU * k as f32 / segs as f32);
        let ear = 0.85 * af;
        let body = r + 0.004;
        // Support function of the hull.
        let s = (body).max(e * u.x.abs() + ear);
        pts.push((u, s));
    }
    // Radial distance of the hull boundary: the smallest s(v) / (u·v).
    let outline: Vec<Vec2> = pts.iter().map(|&(u, _)| u * pts.iter().filter_map(|&(v, s)| { let c = u.dot(v); (c > 0.05).then_some(s / c) }).fold(f32::MAX, f32::min)).collect();
    let mut m = Mesh::default();
    let n = outline.len();
    for (z, up) in [(0.0, false), (t, true)] {
        let nz = if up { Vec3::Z } else { -Vec3::Z };
        for k in 0..n {
            let (a, b) = (outline[k], outline[(k + 1) % n]);
            let v = [a.normalize() * r, a, b, b.normalize() * r].map(|p| m.vertex(p.extend(z), nz));
            if up { m.quad(v[0], v[1], v[2], v[3]) } else { m.quad(v[3], v[2], v[1], v[0]) }
        }
    }
    for k in 0..n {
        let (a, b) = (outline[k], outline[(k + 1) % n]);
        let e = b - a;
        let nn = Vec3::new(e.y, -e.x, 0.0);
        let v = [a.extend(0.0), b.extend(0.0), b.extend(t), a.extend(t)].map(|p| m.vertex(p, nn));
        m.quad(v[0], v[1], v[2], v[3]);
        let (a, b) = (a.normalize() * r, b.normalize() * r);
        let v = [(a, 0.0), (b, 0.0), (b, t), (a, t)].map(|(p, z)| m.vertex(p.extend(z), -p.extend(0.0)));
        m.quad(v[3], v[2], v[1], v[0]);
    }
    let mut screws = Mesh::default();
    for s in [-1.0, 1.0] {
        screws.append(&bolt(af).transformed(Mat4::from_translation(Vec3::new(s * e, 0.0, t))));
    }
    (m, screws)
}

/// Hose clamp of radius `r`: band and screw housing.
fn clamp_band(r: f32, segs: usize) -> Mesh {
    let mut m = ring(r, r + 0.0012, 0.0045, segs);
    m.append(&Mesh::block(Vec3::new(r, -0.007, -0.0055), Vec3::new(r + 0.0065, 0.007, 0.0055)));
    m.append(&bolt(0.0055).transformed(Mat4::from_translation(Vec3::new(r + 0.0035, 0.007, 0.0)) * Mat4::from_rotation_x(-FRAC_PI_2)));
    m
}

/// Half width of the weld bead on a tube of radius `r`.
fn bead(r: f32) -> f32 {
    (0.085 * r).clamp(0.0014, 0.0032)
}

/// Weld bead on a tube of radius `r`: a low crown with the ripples of the solidified pool.
fn weld(r: f32, segs: usize) -> Mesh {
    let w = bead(r);
    let h = 0.42 * w;
    let ripples = (TAU * r / (0.9 * w)).round().max(12.0);
    let n = (ripples as usize * 4).max(segs);
    const K: usize = 8;
    let mut m = Mesh::default();
    for i in 0..=n {
        let a = TAU * i as f32 / n as f32;
        let (u, v) = (Vec2::from_angle(a), Vec2::from_angle(a).perp());
        for k in 0..=K {
            let t = PI * k as f32 / K as f32;
            // Crescents: the ripples lag towards the edges of the pool.
            let f = ripples * a + 1.6 * t.cos().powi(2);
            let (top, slope) = (h * t.sin() * (1.0 + 0.05 * f.sin()), h * t.sin() * 0.05 * f.cos() * ripples / r);
            let nn = u.extend(0.0) * t.sin() * w - v.extend(0.0) * slope * w + Vec3::Z * -t.cos() * h;
            m.vertex((u * (r + top)).extend(-w * t.cos()), nn.normalize_or(u.extend(0.0)));
        }
        for z in [w, -w] {
            m.vertex((u * r).extend(z), -u.extend(0.0));
        }
    }
    let row = (K + 3) as u32;
    for i in 0..n as u32 {
        let (a, b) = (i * row, (i + 1) * row);
        for k in (0..K as u32).chain([K as u32 + 1]) {
            m.quad(a + k, b + k, b + k + 1, a + k + 1);
        }
    }
    m
}

/// Conical collar that closes the step between a pipe of outer radius `ro` that ends at z = 0 and a
/// thinner one of radius `ri` that goes on towards +z. Returns it with its length.
fn reducer(ro: f32, ri: f32, segs: usize) -> (Mesh, f32) {
    let l = 1.8 * (ro - ri) + 0.002;
    let curve: Vec<(f32, f32)> = (0..=10).map(|k| { let f = k as f32 / 10.0; (ro + (ri + 0.0002 - ro) * f * f * (3.0 - 2.0 * f), l * f) }).collect();
    let mut m = Mesh::lathe_smooth(&curve, segs);
    m.append(&Mesh::lathe(&[(ri, 0.0), (ro, 0.0)], segs));
    m.append(&Mesh::lathe(&[(ri + 0.0002, l), (ri, l), (ri, 0.0)], segs));
    (m, l)
}

/// Rubber coupler between two pipes of outer radii `ra` (z < 0) and `rb`, half length `h`.
fn coupler(ra: f32, rb: f32, h: f32, segs: usize) -> Mesh {
    let t = 0.0035;
    // The cone lies on the thinner pipe, clear of the end of the other one.
    let c = (1.6 * (ra - rb).abs() + 0.003).min(0.5 * h);
    let (z0, z1) = if ra >= rb { (0.0005, c) } else { (-c, -0.0005) };
    let mut p = vec![(ra, -h), (ra + t, -h)];
    p.extend([(ra + t, z0 - 0.002), (rb + t, z1 + 0.002), (rb + t, h), (rb, h), (rb, z1), (ra, z0), (ra, -h)]);
    Mesh::lathe(&p, segs)
}

/// Impeller blades and hub. Meridional curves are quarter ellipses from the axial face (radius
/// `r1`, z = `h`) to the radial face (radius `r2`, height `b2` at z = 0); the wheel turns from x
/// to y. `lead` is the wrap of the axial face ahead of the rotation, `lag` that of the tip behind.
#[allow(clippy::too_many_arguments)]
fn impeller(r1: f32, r2: f32, b2: f32, h: f32, blades: usize, splitters: bool, lead: f32, lag: f32) -> Mesh {
    let rh = 0.32 * r1;
    let hub = |m: f32| -> (f32, f32) { let a = m * FRAC_PI_2; (rh + (r2 - rh) * (1.0 - a.cos()), h * (1.0 - a.sin())) };
    let shroud = |m: f32| -> (f32, f32) { let a = m * FRAC_PI_2; (r1 + (r2 - r1) * (1.0 - a.cos()), b2 + (h - b2) * (1.0 - a.sin())) };
    let mut prof = vec![(0.0, -0.06 * r2), (r2, -0.06 * r2)];
    prof.extend((0..=24).map(|k| hub(1.0 - k as f32 / 24.0)));
    prof.extend([(rh, h + 0.12 * r1), (0.6 * rh, h + 0.3 * r1), (0.0, h + 0.32 * r1)]);
    let mut m = Mesh::lathe_smooth(&prof, 64);
    let t = 0.022 * r2;
    const N: usize = 18;
    const K: usize = 6;
    for b in 0..blades {
        let m0 = if splitters && b % 2 == 1 { 0.35 } else { 0.0 };
        let base = TAU * b as f32 / blades as f32;
        let p = |i: usize, j: usize, side: f32| -> Vec3 {
            let u = m0 + (1.0 - m0) * i as f32 / N as f32;
            let v = j as f32 / K as f32;
            let ((ra, za), (rb, zb)) = (hub(u), shroud(u));
            let (r, z) = (ra + (rb - ra) * v, za + (zb - za) * v);
            // The axial-face angle grows with the radius, like the relative flow.
            let th = base + lead * (0.6 + 0.4 * v) * (1.0 - u).powi(2) - lag * u * u;
            let edge = (1.0 - v * 0.55) * (4.0 * (i as f32 / N as f32 + 0.06).min(0.25));
            let q = Vec3::new(r * th.cos(), r * th.sin(), z);
            q + Vec3::new(-th.sin(), th.cos(), 0.0) * side * 0.5 * t * edge
        };
        for side in [-1.0f32, 1.0] {
            let mut idx = [[0u32; K + 1]; N + 1];
            for (i, row) in idx.iter_mut().enumerate() {
                for (j, v) in row.iter_mut().enumerate() {
                    let (i0, i1, j0, j1) = (i.saturating_sub(1), (i + 1).min(N), j.saturating_sub(1), (j + 1).min(K));
                    let n = (p(i1, j, side) - p(i0, j, side)).cross(p(i, j1, side) - p(i, j0, side));
                    let th = p(i, j, side).truncate().normalize_or(Vec2::X);
                    let s = if n.dot(Vec3::new(-th.y, th.x, 0.0)) * side < 0.0 { -1.0 } else { 1.0 };
                    *v = m.vertex(p(i, j, side), n * s);
                }
            }
            for i in 0..N {
                for j in 0..K {
                    let q = [idx[i][j], idx[i + 1][j], idx[i + 1][j + 1], idx[i][j + 1]];
                    let g = (m.positions[q[1] as usize] - m.positions[q[0] as usize]).cross(m.positions[q[2] as usize] - m.positions[q[0] as usize]);
                    if g.dot(m.normals[q[0] as usize]) >= 0.0 { m.quad(q[0], q[1], q[2], q[3]) } else { m.quad(q[3], q[2], q[1], q[0]) }
                }
            }
        }
        // Tip and leading edges.
        let mut strip = |a: Vec<Vec3>, b: Vec<Vec3>, n: Vec3| {
            for w in 0..a.len() - 1 {
                let q = [a[w], b[w], b[w + 1], a[w + 1]];
                let g = (q[1] - q[0]).cross(q[2] - q[0]);
                let q = if g.dot(n) >= 0.0 { q } else { [q[3], q[2], q[1], q[0]] };
                let v = q.map(|p| m.vertex(p, n));
                m.quad(v[0], v[1], v[2], v[3]);
            }
        };
        strip((0..=N).map(|i| p(i, K, -1.0)).collect(), (0..=N).map(|i| p(i, K, 1.0)).collect(), (p(N / 2, K, 0.0) - p(N / 2, 0, 0.0)).normalize());
        strip((0..=K).map(|j| p(0, j, -1.0)).collect(), (0..=K).map(|j| p(0, j, 1.0)).collect(), Vec3::Z);
        strip((0..=K).map(|j| p(N, j, -1.0)).collect(), (0..=K).map(|j| p(N, j, 1.0)).collect(), p(N, 0, 0.0).with_z(0.0).normalize());
    }
    m
}

/// Compressor wheel at its place on the shaft (local frame of the turbocharger).
pub fn compressor_wheel(g: &TurboGeom, d: [f32; 4]) -> Mesh {
    let (r1, r2) = (0.5 * g.compressor_inducer as f32, 0.5 * g.compressor_tip as f32);
    let n = (g.compressor_blades.round() as usize).clamp(4, 24);
    impeller(r1, r2, g.exit_width as f32, 0.95 * r2, n, n >= 10 && n % 2 == 0, 0.85, 0.5 * (g.backsweep as f32).tan().max(0.0) + 0.02)
        .transformed(Mat4::from_translation(Vec3::Z * turbo_spacing(g, d)))
}

/// Turbine wheel (local frame of the turbocharger); the simulation gives its tip diameter only.
pub fn turbine_wheel(g: &TurboGeom) -> Mesh {
    let r2 = 0.5 * g.turbine_tip as f32;
    impeller(0.84 * r2, r2, 0.24 * r2, 0.85 * r2, 11, false, -0.75, 0.0).transformed(Mat4::from_scale(Vec3::new(1.0, 1.0, -1.0)))
}

/// Outer and inner solids of a volute. `inlet`: the section shrinks along the rotation (turbine)
/// instead of growing (compressor). `r` wheel radius, `d` pipe bore, `wall` casing thickness.
fn volute(r: f32, d: f32, wall: f32, port: Vec3, inlet: bool, rot: Quat, z: f32) -> (Vec<Prim>, Vec<Prim>) {
    let at = |th: f32, rad: f32| rot * Vec3::new(rad * th.cos(), rad * th.sin(), 0.0) + Vec3::Z * z;
    let n = 26;
    let a = |f: f32| 0.5 * d * (0.10 + 0.90 * f).sqrt();
    let sec = |k: usize| {
        let f = k as f32 / n as f32;
        let th = TAU * f;
        let area = if inlet { 1.0 - f } else { f };
        let rr = a(area);
        (at(th, 1.25 * r + rr), rr)
    };
    let (mut o, mut i) = (Vec::new(), Vec::new());
    for k in 0..n {
        let ((p, ra), (q, rb)) = (sec(k), sec(k + 1));
        o.push(Prim::Round { a: p, b: q, ra: ra + wall, rb: rb + wall });
        i.push(Prim::Round { a: p, b: q, ra, rb });
    }
    let big = sec(if inlet { 0 } else { n }).0;
    o.push(Prim::Cone { a: big, b: port, ra: 0.5 * d + wall, rb: 0.5 * d + wall });
    i.push(Prim::Cone { a: big, b: port, ra: 0.5 * d, rb: 0.5 * d });
    (o, i)
}

/// Cast housings of a turbocharger, wheels excluded: `(turbine, compressor, centre, hardware)`,
/// each housing as (outside, inside).
fn turbo_housings(e: &Element, g: &TurboGeom, clocking: f32, detail: Detail) -> ([(Mesh, Mesh); 2], Mesh, Mesh) {
    let inv = e.frame.inverse();
    let local: Vec<(Vec3, Vec3)> = e.ports.iter().map(|p| (inv.transform_point3(p.pos), inv.transform_vector3(p.out))).collect();
    let d = [e.ports[0].d, e.ports[1].d, e.ports[2].d, e.ports[3].d];
    let (rt, rc) = (0.5 * g.turbine_tip as f32, 0.5 * g.compressor_tip as f32);
    let zc = turbo_spacing(g, d);
    let cell = 0.0026 / detail.0.clamp(0.4, 2.0);
    let open = |k: usize, r: f32| (local[k].0, local[k].1, r);
    let build = |outer: Vec<Prim>, inner: Vec<Prim>, blend: f32, ports: [usize; 2], w: f32| -> (Mesh, Mesh) {
        let o: Vec<_> = ports.iter().map(|&k| open(k, 0.5 * d[k] + 0.6 * w)).collect();
        let i: Vec<_> = ports.iter().map(|&k| open(k, 0.5 * d[k] + 0.6 * w)).collect();
        (Solid { add: outer, blend, ..Default::default() }.mesh(cell, &o).transformed(e.frame), Solid { add: inner, blend: 0.3 * blend, ..Default::default() }.mesh(cell, &i).flipped().transformed(e.frame))
    };
    // Turbine: scroll, wheel cavity, axial outlet with its flange.
    let w = 0.0045;
    let (mut o, mut i) = volute(rt, d[0], w, local[0].0, true, Quat::IDENTITY, 0.0);
    let out = local[1].0;
    o.push(Prim::Cone { a: Vec3::Z * 0.35 * rt, b: Vec3::Z * -0.45 * rt, ra: 1.45 * rt, rb: 1.3 * rt });
    o.push(Prim::Cone { a: Vec3::Z * -0.3 * rt, b: out, ra: 1.1 * rt + w, rb: 0.5 * d[1] + w });
    i.push(Prim::Cone { a: Vec3::Z * 0.12 * rt, b: Vec3::Z * -0.12 * rt, ra: 1.4 * rt, rb: 1.4 * rt });
    i.push(Prim::Cone { a: Vec3::Z * 0.10 * rt, b: Vec3::Z * -0.95 * rt, ra: 1.03 * rt, rb: 0.88 * rt });
    i.push(Prim::Cone { a: Vec3::Z * -0.9 * rt, b: out, ra: 0.88 * rt, rb: 0.5 * d[1] });
    let turbine = build(o, i, 0.007, [0, 1], w);
    // Compressor: scroll, diffuser, bell-mouthed inlet.
    let w = 0.0035;
    let q = Quat::from_rotation_z(clocking);
    let (mut o, mut i) = volute(rc, d[3], w, local[3].0, false, q, zc);
    let r1 = 0.5 * g.compressor_inducer as f32;
    let inl = local[2].0;
    let at = |z: f32| Vec3::Z * (zc + z);
    o.push(Prim::Cone { a: at(-0.25 * rc), b: at(0.35 * rc), ra: 1.5 * rc, rb: 1.35 * rc });
    o.push(Prim::Cone { a: at(0.2 * rc), b: inl, ra: 1.08 * rc, rb: 0.5 * d[2] + w });
    let b2 = g.exit_width as f32;
    i.push(Prim::Cone { a: at(-0.02 * rc), b: at(1.1 * b2), ra: 1.4 * rc, rb: 1.4 * rc });
    i.push(Prim::Cone { a: at(-0.02 * rc), b: at(0.95 * rc), ra: 1.02 * rc, rb: 1.03 * r1 });
    i.push(Prim::Cone { a: at(0.9 * rc), b: inl, ra: 1.03 * r1, rb: 0.5 * d[2] });
    let compressor = build(o, i, 0.006, [2, 3], w);
    // Bearing housing with cooling grooves and oil connections.
    let (za, zb) = (0.35 * rt, zc - 0.25 * rc);
    let l = zb - za;
    let rm = 0.62 * rt;
    let mut prof = vec![(0.0, za), (1.2 * rt, za), (1.2 * rt, za + 0.12 * l), (0.9 * rt, za + 0.16 * l), (rm, za + 0.24 * l)];
    for k in 0..3 {
        let z = za + l * (0.32 + 0.11 * k as f32);
        prof.extend([(rm, z), (rm * 1.22, z + 0.01 * l), (rm * 1.22, z + 0.05 * l), (rm, z + 0.06 * l)]);
    }
    prof.extend([(rm, za + 0.72 * l), (1.0 * rc, za + 0.84 * l), (1.38 * rc, za + 0.88 * l), (1.38 * rc, zb), (0.0, zb)]);
    let mut centre = Mesh::lathe(&prof, detail.segments(64));
    let zm = 0.5 * (za + zb);
    // Oil feed on the higher side, drain below.
    let up = inv.transform_vector3(Vec3::Z).with_z(0.0).normalize_or(Vec3::X);
    let mut hw = Mesh::default();
    for (s, r) in [(1.0, 0.0055), (-1.0, 0.0085)] {
        centre.append(&Mesh::lathe(&[(0.0, 0.0), (2.2 * r, 0.0), (2.2 * r, 0.35 * rt), (0.0, 0.35 * rt)], 24).transformed(pose(Vec3::Z * zm + up * s * rm * 0.9, up * s)));
        hw.append(&Mesh::lathe(&[(0.0, 0.0), (r, 0.0), (r, 0.030), (0.0, 0.030)], 20).transformed(pose(Vec3::Z * zm + up * s * (rm * 0.9 + 0.35 * rt), up * s)));
    }
    for k in 0..8 {
        let a = Vec2::from_angle(TAU * (k as f32 + 0.5) / 8.0);
        hw.append(&bolt(0.008).transformed(pose((a * 1.27 * rc).extend(za + 0.88 * l), -Vec3::Z)));
        hw.append(&bolt(0.008).transformed(pose((a * 1.1 * rt).extend(za + 0.12 * l), Vec3::Z)));
    }
    // V-band rings at the housings.
    ([turbine, compressor], centre.transformed(e.frame), hw.transformed(e.frame))
}

/// Outside and inside of a vessel with fillets at its pipes.
fn vessel(e: &Element, shape: Shape, wall: f32, detail: Detail) -> (Mesh, Mesh, Mesh) {
    let h = e.half;
    let p = |z: f32| e.frame.transform_point3(Vec3::Z * z);
    let body = |g: f32| -> Vec<Prim> {
        match shape {
            Shape::Merge { r0, r1 } => vec![Prim::Cone { a: p(-h.z), b: p(h.z), ra: r0 + g, rb: r1 + g }],
            Shape::Can => vec![Prim::Cone { a: p(-h.z - g), b: p(h.z + g), ra: h.x + g, rb: h.x + g }],
            Shape::Plenum => vec![Prim::Round { a: p(-(h.z - h.x)), b: p(h.z - h.x), ra: h.x + g, rb: h.x + g }],
            Shape::Box | Shape::Cooler => vec![Prim::Slab { inv: e.frame.inverse(), half: h + Vec3::splat(g), round: BOX_ROUND * h.min_element() + g }],
        }
    };
    let axis = e.frame.z_axis.truncate();
    let (mut outer, mut inner) = (Solid { add: body(wall), ..Default::default() }, Solid { add: body(0.0), ..Default::default() });
    if matches!(shape, Shape::Merge { .. }) {
        // A collector is the pipes growing into one another, not a drum with holes: each one goes
        // on from its end and bends into the axis.
        outer.add.clear();
        inner.add.clear();
        for q in &e.ports {
            let along = q.out.dot(axis);
            let r = 0.5 * q.d;
            let (target, into) = if along < -0.5 { (p(0.55 * h.z), axis) } else if along > 0.5 { (p(-0.1 * h.z), -axis) } else { (p(0.0), (p(0.0) - q.pos).normalize_or(-q.out)) };
            let end = r * if along < -0.5 { 0.95 } else { 1.0 };
            let line = hermite(q.pos, -q.out, target, into, q.pos.distance(target), 10);
            let n = (line.len() - 1) as f32;
            let tube = |r0: f32, r1: f32| Branch {
                parts: line.windows(2).enumerate().map(|(i, w)| Prim::Round { a: w[0], b: w[1], ra: r0 + (r1 - r0) * i as f32 / n, rb: r0 + (r1 - r0) * (i + 1) as f32 / n }).collect(),
                mouth: (q.pos, q.out),
            };
            outer.branches.push(tube(r + q.wall, end + wall));
            inner.branches.push(tube(r, end));
        }
    } else {
        for q in &e.ports {
            let r = 0.5 * q.d;
            let depth = if shape == Shape::Plenum { 0.6 * h.x } else { 0.15 * h.min_element() };
            outer.add.push(Prim::Cone { a: q.pos, b: q.pos - q.out * depth, ra: r + q.wall + 0.002, rb: r + wall + 0.35 * r });
            inner.add.push(Prim::Cone { a: q.pos + q.out * 0.001, b: q.pos - q.out * depth, ra: r, rb: 1.35 * r });
        }
    }
    let blend = match shape {
        Shape::Merge { .. } => 0.14 * h.x,
        Shape::Plenum => 0.022,
        _ => 0.010,
    };
    let size = h.max_element();
    let cell = (size / 40.0).clamp(0.0020, 0.0055) / detail.0.clamp(0.4, 2.0);
    let open: Vec<(Vec3, Vec3, f32)> = e.ports.iter().map(|q| (q.pos, q.out, 0.5 * q.d + 0.7 * q.wall)).collect();
    for s in [&mut outer, &mut inner] {
        s.blend = blend;
        s.mouths = open.clone();
    }
    let lift = if outer.branches.is_empty() { 0.001 } else { 0.0 };
    let mut o = outer.mesh(cell, &open);
    let i = inner.mesh(cell, &open.iter().map(|q| (q.0 + q.1 * lift, q.1, q.2)).collect::<Vec<_>>()).flipped();
    let mut trim = Mesh::default();
    match shape {
        Shape::Cooler => {
            // Core: tube rows and corrugated fins between the two tanks.
            let core = 0.72 * h.z;
            let rows = ((2.0 * core) / 0.0095).round().max(3.0) as usize;
            for k in 0..=rows {
                let z = core * (2.0 * k as f32 / rows as f32 - 1.0);
                let t = Mat4::from_translation(Vec3::Z * z) * Mat4::from_scale(Vec3::new(2.0 * (h.x + 0.004), 2.0 * (h.y + 0.004), 0.0022));
                trim.append(&Mesh::cuboid().transformed(e.frame * t));
            }
            let cols = ((2.0 * h.x) / 0.0042).round().max(4.0) as usize;
            for k in 0..=cols {
                let x = h.x * (2.0 * k as f32 / cols as f32 - 1.0);
                let t = Mat4::from_translation(Vec3::X * x) * Mat4::from_scale(Vec3::new(0.0006, 2.0 * (h.y + 0.0032), 2.0 * core));
                trim.append(&Mesh::cuboid().transformed(e.frame * t));
            }
        }
        Shape::Box => {
            // Split line of the lid with its clips, and stiffening ribs.
            for k in 0..5 {
                let z = h.z * (0.72 * (k as f32 - 2.0) / 2.0);
                let g = 0.0055;
                let s = Vec3::new(2.0 * (h.x - BOX_ROUND * h.y), 2.0 * (h.y + g), 0.0035);
                o.append(&Mesh::cuboid().transformed(e.frame * Mat4::from_translation(Vec3::Z * z) * Mat4::from_scale(s)));
            }
            for (sx, z) in [(-1.0, -0.55), (-1.0, 0.55), (1.0, -0.55), (1.0, 0.55)] {
                trim.append(&Mesh::block(Vec3::new(-0.004, -0.018, -0.010), Vec3::new(0.004, 0.018, 0.010)).transformed(e.frame * Mat4::from_translation(Vec3::new(sx * (h.x + 0.005), 0.0, z * h.z))));
            }
        }
        _ => {}
    }
    (o, i, trim)
}

/// Pleated filter element around the pipe axis, z from −h to h, on pipes of outer radii `pipes`
/// (z < 0 and z > 0): paper and rubber end caps.
fn filter_element(pipes: [f32; 2], r_out: f32, h: f32, segs: usize) -> (Mesh, Mesh) {
    let n = ((TAU * r_out / 0.0065) as usize).max(24);
    let rp = pipes[0].max(pipes[1]);
    let r_out = r_out.max(rp + 0.022);
    let r_in = rp + 0.45 * (r_out - rp);
    // Folded sheet: the same zigzag outside and, a little lower, inside.
    let mut paper = Mesh::default();
    let zigzag = |low: f32, high: f32| -> Vec<Vec2> { (0..2 * n).map(|k| Vec2::from_angle(TAU * k as f32 / (2 * n) as f32) * if k % 2 == 0 { high } else { low }).collect() };
    for (line, out) in [(zigzag(0.9 * r_out, r_out), true), (zigzag(r_in, r_in + 0.1 * r_out), false)] {
        for k in 0..line.len() {
            let (a, b) = (line[k], line[(k + 1) % line.len()]);
            let e = b - a;
            let nn = Vec3::new(e.y, -e.x, 0.0).normalize() * if out { 1.0 } else { -1.0 };
            let z = 0.88 * h;
            let v = [a.extend(-z), b.extend(-z), b.extend(z), a.extend(z)].map(|p| paper.vertex(p, nn));
            if out { paper.quad(v[0], v[1], v[2], v[3]) } else { paper.quad(v[3], v[2], v[1], v[0]) }
        }
    }
    let mut caps = Mesh::default();
    for (s, rp) in [(-1.0f32, pipes[0]), (1.0, pipes[1])] {
        // Disc over the pleats with a collar on the pipe.
        let (z0, z1, z2) = (0.86 * h, h, 1.25 * h);
        let mut p = vec![(rp, z0), (1.03 * r_out, z0), (1.03 * r_out, z1 - 0.001), (1.03 * r_out - 0.001, z1), (rp + 0.005, z1), (rp + 0.005, z2 - 0.001), (rp + 0.004, z2), (rp, z2), (rp, z0)];
        if s < 0.0 {
            p.iter_mut().for_each(|q| q.1 = -q.1);
            p.reverse();
        }
        caps.append(&Mesh::lathe(&p, segs));
    }
    (paper, caps)
}

/// Outer radius of the pipe that passes nearest to `p`, not counting the ports cast in the head.
fn pipe_outside(geom: &EngineGeometry, layout: &Layout, p: Vec3) -> Option<f32> {
    let mut best = (0.05f32, None);
    for (g, q) in geom.pipes.iter().zip(&layout.pipes) {
        let Some(q) = q.as_ref().filter(|q| !q.head_port) else { continue };
        for (w, s) in q.path.windows(2).zip(q.s.windows(2)) {
            let d = w[1] - w[0];
            let t = ((p - w[0]).dot(d) / d.length_squared().max(1e-12)).clamp(0.0, 1.0);
            let far = p.distance(w[0] + d * t);
            if far < best.0 {
                best = (far, Some(0.5 * (q.d[0] + (q.d[1] - q.d[0]) * (s[0] + (s[1] - s[0]) * t)) + g.wall_thickness.max(0.0008) as f32));
            }
        }
    }
    best.1
}

/// Directions out of the pipes at their left and right ends, as what they meet has them: the port of
/// an element, the face of the head, or half-way with the next pipe.
fn end_directions(geom: &EngineGeometry, layout: &Layout) -> Vec<[Option<Vec3>; 2]> {
    let own = |(p, right): (usize, bool)| -> Option<(Vec3, Vec3)> {
        let q = layout.pipes.get(p)?.as_ref()?;
        let n = q.path.len();
        let (a, b) = if right { (q.path[n - 1], q.path[n - 2]) } else { (q.path[0], q.path[1]) };
        Some((a, (a - b).normalize_or(Vec3::Z)))
    };
    let mut out = vec![[None; 2]; layout.pipes.len()];
    for l in &geom.links {
        use sim_core::engine::snapshot::LinkGeom;
        let LinkGeom::Junction { ports } = l else { continue };
        if let [a, b] = ports[..] && let (Some(x), Some(y)) = (own(a), own(b)) && x.0.distance(y.0) < 0.004 {
            let head = |p: usize| geom.pipes[p].head_port;
            let d = if head(b.0) { -y.1 } else if head(a.0) { x.1 } else { (x.1 - y.1).normalize_or(x.1) };
            out[a.0][usize::from(a.1)] = Some(d);
            out[b.0][usize::from(b.1)] = Some(-d);
        }
    }
    for q in layout.elements.iter().flat_map(|e| &e.ports) {
        for (p, ends) in out.iter_mut().enumerate() {
            for right in [false, true] {
                if let Some((at, d)) = own((p, right)) && at.distance(q.pos) < 0.004 && d.dot(q.out) < -0.9 {
                    ends[usize::from(right)] = Some(-q.out);
                }
            }
        }
    }
    out
}

/// Every fixed part of a placed duct system.
pub fn build(geom: &EngineGeometry, layout: &Layout, detail: Detail) -> Vec<Part> {
    let mut out: Vec<Part> = Vec::new();
    let segs = detail.segments(48);
    let part = |mesh: Mesh, finish: Finish, source: Source, group: Group| Part { mesh, finish, source, inside: false, volume: None, in_head: false, group };
    let finish = |p: usize| pipe_finish(geom, p);
    let ends = end_directions(geom, layout);
    for (i, p) in layout.pipes.iter().enumerate() {
        let Some(p) = p else { continue };
        let g = &geom.pipes[i];
        let wall = if p.head_port { 0.0 } else { g.wall_thickness.max(0.0008) as f32 };
        let (outer, inner) = tube(p, ends[i], wall, g.n_cells.max(1), segs);
        if !p.head_port {
            out.push(part(outer, finish(i), Source::Pipe(i), Group::Ducts));
        }
        out.push(Part { inside: true, in_head: p.head_port, ..part(inner, finish(i), Source::Pipe(i), Group::Ducts) });
    }
    // Joints between two pipes, and flanges on the head.
    let end = |(p, right): (usize, bool)| -> Option<(Vec3, Vec3, f32, f32)> {
        let q = layout.pipes.get(p)?.as_ref()?;
        let n = q.path.len();
        let (a, b) = if right { (q.path[n - 1], q.path[n - 2]) } else { (q.path[0], q.path[1]) };
        // Position, direction out of the pipe, bore radius, wall.
        Some((a, ends[p][usize::from(right)].unwrap_or_else(|| (a - b).normalize_or(Vec3::Z)), 0.5 * q.d[usize::from(right)], if q.head_port { 0.0 } else { geom.pipes[p].wall_thickness.max(0.0008) as f32 }))
    };
    let hot = |p: usize| geom.pipes[p].exhaust;
    // `face`: direction out of the head, when a port cast in it gives it.
    let fit = |a: (usize, bool), head: bool, face: Option<Vec3>, out: &mut Vec<Part>| {
        let Some((q, n, r, w)) = end(a) else { return };
        let n = face.map_or(n, |f| -f);
        let ro = r + w;
        if head {
            let (m, s) = flange(ro + 0.0002, if hot(a.0) { 0.010 } else { 0.012 }, segs);
            let f = pose_x(q, -n, Vec3::X);
            out.push(part(m.transformed(f), if hot(a.0) { Finish::Wall(geom.pipes[a.0].wall) } else { Finish::Machined }, Source::PipeEnd(a.0, a.1), Group::Ducts));
            out.push(part(s.transformed(f), Finish::Bolt, Source::None, Group::Details));
            if hot(a.0) {
                out.push(part(weld(ro, segs).transformed(pose(q - n * 0.0105, n)), Finish::Weld, Source::PipeEnd(a.0, a.1), Group::Details));
            }
        }
    };
    for l in &geom.links {
        use sim_core::engine::snapshot::LinkGeom;
        match l {
            LinkGeom::Junction { ports } if ports.len() == 2 => {
                let heads: Vec<bool> = ports.iter().map(|p| geom.pipes.get(p.0).is_some_and(|g| g.head_port)).collect();
                if heads[0] != heads[1] {
                    fit(ports[usize::from(heads[0])], true, end(ports[usize::from(heads[1])]).map(|e| e.1), &mut out);
                    continue;
                }
                let (Some(a), Some(b)) = (end(ports[0]), end(ports[1])) else { continue };
                let (ra, rb) = (a.2 + a.3, b.2 + b.3);
                if hot(ports[0].0) {
                    // The thicker pipe, and the direction of the thinner one.
                    let (thick, thin, port) = if ra >= rb { (ra, rb, ports[0]) } else { (rb, ra, ports[1]) };
                    let to = if ra >= rb { a.1 } else { -a.1 };
                    let src = Source::PipeEnd(port.0, port.1);
                    let mut seam = 0.0;
                    if thick - thin > 0.0008 {
                        let (collar, l) = reducer(thick, thin, segs);
                        out.push(part(collar.transformed(pose(a.0, to)), finish(port.0), src, Group::Ducts));
                        seam = l;
                    }
                    out.push(part(weld(if seam > 0.0 { thin } else { thick }, segs).transformed(pose(a.0 + to * seam, to)), Finish::Weld, src, Group::Details));
                } else {
                    let h = 0.55 * ra.max(rb) + 0.010;
                    out.push(part(coupler(ra, rb, h, segs).transformed(pose(a.0, a.1)), Finish::Rubber, Source::None, Group::Ducts));
                    for (s, r) in [(-0.76, ra), (0.76, rb)] {
                        out.push(part(clamp_band(r + 0.0036, segs).transformed(pose_x(a.0 + a.1 * s * h, a.1, Vec3::Z)), Finish::Bolt, Source::None, Group::Details));
                    }
                }
            }
            LinkGeom::Valves { port, .. } if geom.pipes.get(port.0).is_some_and(|g| !g.head_port) => fit(*port, true, None, &mut out),
            LinkGeom::Open { port } => {
                // Rolled edge of an open end.
                if let Some((q, n, r, w)) = end(*port) {
                    let t = (1.6 * w).max(0.0022);
                    let bead = Mesh::torus(r + w + 0.3 * t, t, segs, 12).transformed(pose(q - n * t, n));
                    out.push(part(bead, finish(port.0), Source::PipeEnd(port.0, port.1), Group::Ducts));
                }
            }
            _ => {}
        }
    }
    // Vessels and housings take most of the time: one task per element, results in order.
    let next = std::sync::atomic::AtomicUsize::new(0);
    let done: std::sync::Mutex<Vec<(usize, Vec<Part>)>> = std::sync::Mutex::new(Vec::new());
    let threads = std::thread::available_parallelism().map_or(2, |n| n.get() / 2).clamp(1, 6);
    std::thread::scope(|s| {
        for _ in 0..threads {
            s.spawn(|| {
                loop {
                    let i = next.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                    let Some(e) = layout.elements.get(i) else { break };
                    let parts = element(geom, layout, e, detail);
                    done.lock().unwrap().push((i, parts));
                }
            });
        }
    });
    let mut done = done.into_inner().unwrap();
    done.sort_by_key(|d| d.0);
    out.extend(done.into_iter().flat_map(|d| d.1));
    out
}

/// Surface of a pipe wall.
fn pipe_finish(geom: &EngineGeometry, p: usize) -> Finish {
    let g = &geom.pipes[p];
    if g.adiabatic && !g.exhaust { Finish::Plastic } else { Finish::Wall(g.wall) }
}

/// Parts of one element.
fn element(geom: &EngineGeometry, layout: &Layout, e: &Element, detail: Detail) -> Vec<Part> {
    let mut out: Vec<Part> = Vec::new();
    let segs = detail.segments(48);
    let part = |mesh: Mesh, finish: Finish, source: Source, group: Group| Part { mesh, finish, source, inside: false, volume: None, in_head: false, group };
    let finish = |p: usize| pipe_finish(geom, p);
    {
        let f = e.frame;
        match e.kind {
            ElementKind::Throttle => {
                let r = e.half.x;
                let h = e.half.z;
                let wall = 0.0045;
                let body = Solid {
                    add: vec![
                        Prim::Cone { a: Vec3::Z * -h, b: Vec3::Z * h, ra: r + wall, rb: r + wall },
                        Prim::Cone { a: Vec3::X * -(r + 0.016), b: Vec3::X * (r + 0.016), ra: 0.010, rb: 0.010 },
                    ],
                    cut: vec![Prim::Cone { a: Vec3::Z * -2.0 * h, b: Vec3::Z * 2.0 * h, ra: r + 0.0031, rb: r + 0.0031 }],
                    blend: 0.012,
                    ..Default::default()
                };
                let mut m = body.mesh(0.0018 / detail.0.clamp(0.4, 2.0), &[]);
                for s in [-1.0f32, 1.0] {
                    m.append(&ring(r + 0.003, r + 0.008, 0.0036, segs).transformed(Mat4::from_translation(Vec3::Z * s * (h - 0.0035))));
                    let mut screws = Mesh::default();
                    for k in 0..4 {
                        let u = Vec2::from_angle(TAU * (k as f32 + 0.5) / 4.0) * (r + 0.0088);
                        screws.append(&Mesh::lathe(&[(0.0, -0.0036), (0.0068, -0.0036), (0.0068, 0.0036), (0.0, 0.0036)], 20).transformed(Mat4::from_translation(u.extend(s * (h - 0.0035)))));
                    }
                    m.append(&screws);
                    for k in 0..4 {
                        let u = Vec2::from_angle(TAU * (k as f32 + 0.5) / 4.0) * (r + 0.0088);
                        out.push(part(bolt(0.007).transformed(f * Mat4::from_translation(u.extend(s * h)) * if s < 0.0 { Mat4::from_rotation_x(PI) } else { Mat4::IDENTITY }), Finish::Bolt, Source::None, Group::Details));
                    }
                }
                out.push(part(m.transformed(f), Finish::CastAluminium, Source::None, Group::Ducts));
                // Cable pulley.
                let pulley = Mesh::lathe(&[(0.0, 0.0), (0.021, 0.0), (0.021, 0.002), (0.017, 0.004), (0.021, 0.006), (0.021, 0.008), (0.0, 0.008)], 40).transformed(f * pose(Vec3::X * (r + 0.017), Vec3::X));
                out.push(part(pulley, Finish::Bolt, Source::None, Group::Details));
            }
            ElementKind::Filter => {
                let side = |s: f32| pipe_outside(geom, layout, f.transform_point3(Vec3::Z * s * 1.8 * e.half.z)).unwrap_or(e.half.x + 0.002);
                let (paper, caps) = filter_element([side(-1.0), side(1.0)], 1.9 * e.half.x, 1.6 * e.half.z, segs);
                out.push(part(paper.transformed(f), Finish::Paper, Source::None, Group::Ducts));
                out.push(part(caps.transformed(f), Finish::Rubber, Source::None, Group::Ducts));
            }
            ElementKind::Orifice => {
                let r = e.half.x + 0.0025;
                let mut m = Mesh::default();
                for s in [-1.0f32, 1.0] {
                    let pipe = pipe_outside(geom, layout, f.transform_point3(Vec3::Z * s * 0.005)).unwrap_or(r);
                    m.append(&ring(pipe, r.max(pipe) + 0.009, 0.003, segs).transformed(Mat4::from_translation(Vec3::Z * s * 0.0032)));
                }
                // Diaphragm actuator on the side.
                let act = Mesh::lathe_smooth(&[(0.0, 0.0), (0.008, 0.001), (0.009, 0.014), (0.022, 0.018), (0.024, 0.021), (0.024, 0.024), (0.022, 0.027), (0.018, 0.036), (0.006, 0.040), (0.0, 0.040)], segs);
                m.append(&act.transformed(pose(Vec3::X * (r + 0.004), Vec3::X)));
                out.push(part(m.transformed(f), if e.exhaust { Finish::CastIron } else { Finish::Machined }, Source::None, Group::Ducts));
            }
            ElementKind::Silencer { volume } => {
                let (r, h) = (e.half.x, e.half.z);
                let core = layout.pipes.iter().enumerate().find(|(i, _)| geom.silencers.iter().any(|s| s.pipe == *i && s.shell == Some(volume)));
                let ri = core.and_then(|(i, p)| p.as_ref().map(|p| 0.5 * p.d[0].max(p.d[1]) + geom.pipes[i].wall_thickness as f32)).unwrap_or(0.4 * r);
                let src = core.map(|(i, _)| Source::PipeEnd(i, false)).unwrap_or(Source::None);
                // Rolled can with dished ends; the inside follows at the sheet thickness.
                let c = silencer_edge(r, ri, h);
                let prof = |g: f32| -> Vec<(f32, f32)> {
                    let mut v = vec![(ri, -h - g)];
                    v.extend((0..=8).map(|k| { let a = FRAC_PI_2 * k as f32 / 8.0; (r + g - c + c * a.sin(), -h - g + c * (1.0 - a.cos())) }));
                    v.extend((0..=8).rev().map(|k| { let a = FRAC_PI_2 * k as f32 / 8.0; (r + g - c + c * a.sin(), h + g - c * (1.0 - a.cos())) }));
                    v.push((ri, h + g));
                    v
                };
                out.push(part(Mesh::lathe_smooth(&prof(0.0012), detail.segments(72)).transformed(f), Finish::Wall(WallMaterial::StainlessSteel), src, Group::Ducts));
                out.push(Part { inside: true, volume: Some(volume), ..part(Mesh::lathe_smooth(&prof(0.0), detail.segments(72)).flipped().transformed(f), Finish::Wall(WallMaterial::StainlessSteel), src, Group::Ducts) });
                let mut seams = Mesh::default();
                for s in [-1.0f32, 1.0] {
                    seams.append(&weld(ri, segs).transformed(Mat4::from_translation(Vec3::Z * s * h)));
                    seams.append(&Mesh::torus(r, 0.0016, segs, 8).transformed(Mat4::from_translation(Vec3::Z * s * (h - c))));
                }
                out.push(part(seams.transformed(f), Finish::Weld, src, Group::Details));
            }
            ElementKind::Turbo { turbo, clocking } => {
                let Some(g) = geom.turbos.get(turbo) else { return out };
                let src = |k: usize| nearest_end(geom, layout, &e.ports[k]);
                let ([t, c], centre, hw) = turbo_housings(e, g, clocking, detail);
                out.push(part(t.0, Finish::CastIron, src(0), Group::Turbo));
                out.push(Part { inside: true, ..part(t.1, Finish::CastIron, src(0), Group::Turbo) });
                out.push(part(c.0, Finish::CastAluminium, Source::None, Group::Turbo));
                out.push(Part { inside: true, ..part(c.1, Finish::Machined, src(3), Group::Turbo) });
                out.push(part(centre, Finish::CastIron, Source::None, Group::Turbo));
                out.push(part(hw, Finish::Bolt, Source::None, Group::Turbo));
                for (k, q) in e.ports.iter().enumerate() {
                    out.extend(joint(q, k < 2, src(k), segs, &part));
                }
            }
            ElementKind::Vessel { volume, shape } => {
                let src = e.ports.iter().map(|q| nearest_end(geom, layout, q)).find(|s| *s != Source::None).unwrap_or(Source::None);
                let (fin, wall) = match (e.exhaust, shape) {
                    (true, _) => (match src { Source::PipeEnd(p, _) => finish(p), _ => Finish::Wall(WallMaterial::StainlessSteel) }, 0.002),
                    (false, Shape::Plenum | Shape::Cooler) => (Finish::CastAluminium, 0.0035),
                    (false, Shape::Merge { .. }) => (Finish::Machined, 0.003),
                    _ => (Finish::Plastic, 0.0025),
                };
                let (o, i, trim) = vessel(e, shape, wall, detail);
                out.push(part(o, fin, src, Group::Ducts));
                out.push(Part { inside: true, volume, ..part(i, fin, src, Group::Ducts) });
                if !trim.positions.is_empty() {
                    out.push(part(trim, if shape == Shape::Cooler { Finish::Machined } else { Finish::Bolt }, Source::None, Group::Ducts));
                }
                for q in &e.ports {
                    out.extend(joint(q, e.exhaust, nearest_end(geom, layout, q), segs, &part));
                }
            }
        }
    }
    out
}

/// Weld (hot side) or bead ring with clamp (cold side) where a pipe meets an element.
fn joint(q: &Port, hot: bool, src: Source, segs: usize, part: &dyn Fn(Mesh, Finish, Source, Group) -> Part) -> Vec<Part> {
    let ro = 0.5 * q.d + q.wall;
    // The sleeve holds the pipe just outside the wall.
    let at = q.pos + q.out * 0.0085;
    if hot {
        vec![part(weld(ro, segs).transformed(pose(q.pos, q.out)), Finish::Weld, src, Group::Details)]
    } else {
        vec![
            part(ring(ro, ro + 0.0032, 0.007, segs).transformed(pose(at, q.out)), Finish::Rubber, Source::None, Group::Ducts),
            part(clamp_band(ro + 0.0033, segs).transformed(pose_x(at, q.out, Vec3::Z)), Finish::Bolt, Source::None, Group::Details),
        ]
    }
}

/// The pipe end at a port.
fn nearest_end(geom: &EngineGeometry, layout: &Layout, q: &Port) -> Source {
    let mut best = (0.004f32, Source::None);
    for (i, p) in layout.pipes.iter().enumerate() {
        let Some(p) = p else { continue };
        if geom.pipes[i].head_port {
            continue;
        }
        for (right, x) in [(false, p.path[0]), (true, *p.path.last().unwrap())] {
            let d = x.distance(q.pos);
            if d < best.0 {
                best = (d, Source::PipeEnd(i, right));
            }
        }
    }
    best.1
}
