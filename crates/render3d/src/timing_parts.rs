//! Shapes of the timing drive (see [`crate::timing`]): belts with their print, sprockets, rollers, tensioner, back
//! plate and cover. Proportions taken from photographs of automotive belt drives **[S]**.
//!
//! Wheels have their axis along +z, towards the front of the engine; what is fixed is in the world frame.

use crate::engine_parts::{HeadPlan, JOURNAL};
use crate::mesh::Mesh;
use crate::parts::bolt;
use crate::scene::bank_frame;
use crate::timing::{BACK, Belt, Drive, LAND, Role, TOOTH, Wheel};
use glam::{Mat4, Vec2, Vec3, Vec4};
use std::f32::consts::{PI, TAU};

/// Shapes of a belt over one tooth of its way.
pub const BELT_POSES: u32 = 16;

/// Radius of the round part of a belt tooth, and of the fillet at its root, over the pitch.
const ROUND: f32 = 0.321;
const FILLET: f32 = 0.085;

/// Places along the crankshaft, from the front of the crankcase, m.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Layers {
    /// Front face of the back plate.
    pub plate: f32,
    /// Edges of the belts between the camshafts.
    pub link: [f32; 2],
    /// Edges of the main belt.
    pub belt: [f32; 2],
    /// Inner face of the cover.
    pub inside: f32,
    /// Front of the cover.
    pub front: f32,
}

impl Layers {
    /// Layers of a drive.
    pub fn new(drive: &Drive) -> Layers {
        let k = drive.k;
        let link = [0.009 * k, 0.019 * k];
        let from = if drive.links.is_empty() { 0.0095 * k } else { 0.0235 * k };
        let belt = [from, from + 0.024 * k];
        Layers { plate: 0.0032 * k, link, belt, inside: belt[1] + 0.0108 * k, front: belt[1] + 0.0143 * k }
    }
}

/// Radius of the nose of the crankshaft that carries the sprocket.
pub fn nose(drive: &Drive) -> f32 {
    let w = &drive.belt.wheels[0];
    w.r - (LAND + TOOTH) * drive.belt.pitch - 0.0032 * drive.k
}

/// World place of a wheel: axis along the crankshaft at `x`, turned by `angle` from +y to +z.
pub fn wheel_pose(x: f32, c: Vec2, angle: f32) -> Mat4 {
    Mat4::from_translation(Vec3::new(x, c.x, c.y)) * Mat4::from_rotation_x(angle) * flat()
}

/// Maps a shape drawn in (y, z), its thickness along +z, to the world.
fn flat() -> Mat4 {
    Mat4::from_cols(Vec4::Y, Vec4::Z, Vec4::X, Vec4::W)
}

// ---- Flat shapes ----

fn circle(c: Vec2, r: f32, n: usize) -> Vec<Vec2> {
    (0..n).map(|i| c + Vec2::from_angle(TAU * i as f32 / n as f32) * r).collect()
}

/// Outward normal at each point of a counter-clockwise outline.
fn normals(l: &[Vec2]) -> Vec<Vec2> {
    let n = l.len();
    (0..n).map(|i| {
        let side = |a: Vec2, b: Vec2| -(b - a).normalize_or_zero().perp();
        (side(l[(i + n - 1) % n], l[i]) + side(l[i], l[(i + 1) % n])).normalize_or(Vec2::X)
    }).collect()
}

/// The outline moved inwards by `by`.
fn inset(l: &[Vec2], by: f32) -> Vec<Vec2> {
    l.iter().zip(normals(l)).map(|(&p, n)| p - n * by).collect()
}

/// Triangles of a counter-clockwise outline with counter-clockwise holes (ear clipping; each hole is joined to the
/// outline by a cut: D. Eberly, "Triangulation by ear clipping", 2002).
fn triangles(outline: &[Vec2], holes: &[Vec<Vec2>]) -> Vec<[Vec2; 3]> {
    let mut poly: Vec<Vec2> = outline.to_vec();
    let mut holes: Vec<&Vec<Vec2>> = holes.iter().filter(|h| h.len() > 2).collect();
    let right = |h: &[Vec2]| (0..h.len()).max_by(|&a, &b| h[a].x.total_cmp(&h[b].x)).unwrap_or(0);
    holes.sort_by(|a, b| b[right(b)].x.total_cmp(&a[right(a)].x));
    let crosses = |a: Vec2, b: Vec2, c: Vec2, d: Vec2| {
        let s = |p: Vec2, q: Vec2, r: Vec2| (q - p).perp_dot(r - p);
        s(a, b, c) * s(a, b, d) < 0.0 && s(c, d, a) * s(c, d, b) < 0.0
    };
    for h in holes {
        let m = right(h);
        let mut order: Vec<usize> = (0..poly.len()).collect();
        order.sort_by(|&a, &b| poly[a].distance_squared(h[m]).total_cmp(&poly[b].distance_squared(h[m])));
        let n = poly.len();
        let seen = order.into_iter().find(|&i| {
            // The cut leaves the outline on its inner side.
            let (p, a, b) = (poly[i], poly[(i + n - 1) % n], poly[(i + 1) % n]);
            let (inwards, d) = ((b - p).perp_dot(h[m] - p) > 0.0, (h[m] - p).perp_dot(a - p) > 0.0);
            let within = if (p - a).perp_dot(b - p) >= 0.0 { inwards && d } else { inwards || d };
            within && (0..n).all(|j| !crosses(p, h[m], poly[j], poly[(j + 1) % n])) && (0..h.len()).all(|j| !crosses(p, h[m], h[j], h[(j + 1) % h.len()]))
        });
        let Some(i) = seen else { continue };
        let cut: Vec<Vec2> = (0..=h.len()).map(|j| h[(m + h.len() * 2 - j) % h.len()]).chain([poly[i]]).collect();
        poly.splice(i + 1..i + 1, cut);
    }
    let mut idx: Vec<usize> = (0..poly.len()).collect();
    let mut out = Vec::with_capacity(poly.len());
    let mut from = 0;
    while idx.len() > 3 {
        let n = idx.len();
        let ear = (0..n).map(|k| (from + k) % n).find(|&k| {
            let (a, b, c) = (poly[idx[(k + n - 1) % n]], poly[idx[k]], poly[idx[(k + 1) % n]]);
            if (b - a).perp_dot(c - b) <= 1e-14 {
                return false;
            }
            idx.iter().all(|&i| {
                let p = poly[i];
                p == a || p == b || p == c || (b - a).perp_dot(p - a) < 0.0 || (c - b).perp_dot(p - b) < 0.0 || (a - c).perp_dot(p - c) < 0.0
            })
        });
        // What is left is flat.
        let k = ear.unwrap_or_else(|| (0..n).min_by(|&x, &y| { let s = |k: usize| (poly[idx[k]] - poly[idx[(k + n - 1) % n]]).perp_dot(poly[idx[(k + 1) % n]] - poly[idx[k]]).abs(); s(x).total_cmp(&s(y)) }).unwrap_or(0));
        if ear.is_some() {
            out.push([poly[idx[(k + n - 1) % n]], poly[idx[k]], poly[idx[(k + 1) % n]]]);
        }
        idx.remove(k);
        // Going round spreads the ears, for better triangles.
        from = (k + 1) % idx.len();
    }
    if let [a, b, c] = idx[..] {
        out.push([poly[a], poly[b], poly[c]]);
    }
    out
}

/// Flat face at `z`.
fn face(m: &mut Mesh, outline: &[Vec2], holes: &[Vec<Vec2>], z: f32, up: bool) {
    for t in triangles(outline, holes) {
        let v = t.map(|p| m.vertex(p.extend(z), if up { Vec3::Z } else { -Vec3::Z }));
        if up { m.tri(v[0], v[1], v[2]) } else { m.tri(v[2], v[1], v[0]) }
    }
}

/// Wall along a closed outline through `line`: for each ring, how far it is moved inwards and its height. The outside
/// is on the outer side of the outline when the heights go up.
fn wall(m: &mut Mesh, l: &[Vec2], line: &[(f32, f32)]) {
    let (n, nn) = (l.len(), normals(l));
    // Corners sharper than 35° stay sharp.
    let sharp: Vec<bool> = (0..n).map(|i| (l[i] - l[(i + n - 1) % n]).normalize_or_zero().dot((l[(i + 1) % n] - l[i]).normalize_or_zero()) < 0.82).collect();
    for s in line.windows(2) {
        let ((a, za), (b, zb)) = (s[0], s[1]);
        let slope = Vec2::new(zb - za, b - a).normalize_or(Vec2::X);
        for i in 0..n {
            let j = (i + 1) % n;
            let side = -(l[j] - l[i]).normalize_or(Vec2::X).perp();
            let (na, nb) = (if sharp[i] { side } else { nn[i] }, if sharp[j] { side } else { nn[j] });
            let up = |u: Vec2| (u * slope.x).extend(slope.y).normalize_or(Vec3::Z);
            let q = [(l[i] - nn[i] * a).extend(za), (l[j] - nn[j] * a).extend(za), (l[j] - nn[j] * b).extend(zb), (l[i] - nn[i] * b).extend(zb)];
            let v = [m.vertex(q[0], up(na)), m.vertex(q[1], up(nb)), m.vertex(q[2], up(nb)), m.vertex(q[3], up(na))];
            m.quad(v[0], v[1], v[2], v[3]);
        }
    }
}

/// Plate of an outline with holes between `z0` and `z1`, all its edges broken by `c`.
fn plate(outline: &[Vec2], holes: &[Vec<Vec2>], z0: f32, z1: f32, c: f32) -> Mesh {
    let mut m = Mesh::default();
    wall(&mut m, outline, &[(c, z0), (0.0, z0 + c), (0.0, z1 - c), (c, z1)]);
    for h in holes {
        wall(&mut m, h, &[(-c, z1), (0.0, z1 - c), (0.0, z0 + c), (-c, z0)]);
    }
    let (o, h) = (inset(outline, c), holes.iter().map(|h| inset(h, -c)).collect::<Vec<_>>());
    face(&mut m, &o, &h, z0, false);
    face(&mut m, &o, &h, z1, true);
    m
}

/// Solid of revolution of a closed profile with rounded edges.
fn turned(p: &[(f32, f32)], round: f32) -> Mesh {
    let mut p = p.to_vec();
    if p[0].0 > 1e-6 {
        p.push(p[0]);
    }
    Mesh::lathe_soft(&p, 96, round)
}

/// Hull of discs, counter-clockwise.
fn around(discs: &[(Vec2, f32)]) -> Vec<Vec2> {
    crate::scene::hull(discs.iter().flat_map(|&(c, r)| circle(c, r, 48)).collect())
}

fn moved(m: &Mesh, v: Vec3) -> Mesh {
    m.transformed(Mat4::from_translation(v))
}

// ---- Belt ----

/// Section of a tooth: place along the belt and height towards the teeth from the pitch line, from one root to the
/// other. `grow`: play around it, for the gap of a sprocket.
fn tooth(pitch: f32, grow: f32) -> Vec<Vec2> {
    let (r, f) = (ROUND * pitch + grow, FILLET * pitch);
    let (land, centre) = (LAND * pitch, (LAND + TOOTH - ROUND) * pitch);
    let mut half: Vec<Vec2> = (0..=3).map(|i| { let a = 0.5 * PI * i as f32 / 3.0; Vec2::new(-(r + f) + f * a.sin(), land + f - f * a.cos()) }).collect();
    half.extend((0..=5).map(|i| { let a = 0.5 * PI * i as f32 / 5.0; Vec2::new(-r * a.cos(), centre + r * a.sin()) }));
    let other: Vec<Vec2> = half.iter().rev().skip(1).map(|p| Vec2::new(-p.x, p.y)).collect();
    half.extend(other);
    half
}

/// A belt `w` wide from x = 0, run on by `shift`: the rubber of its back and edges, then the fabric of its teeth (world
/// axes).
pub fn belt_mesh(belt: &Belt, shift: f32, w: f32) -> (Mesh, Mesh) {
    let (p, back) = (belt.pitch, BACK * belt.pitch);
    let section = tooth(p, 0.0);
    let n = belt.teeth().max(1);
    // Whole teeth close the loop exactly.
    let step = belt.length / n as f32;
    let (mut inner, mut outer) = (Vec::new(), Vec::new());
    for i in 0..n {
        for q in &section {
            let (c, t) = belt.at(i as f32 * step + shift + q.x);
            inner.push(c - t.perp() * q.y);
            outer.push((c + t.perp() * back, t.perp()));
        }
    }
    let k = inner.len();
    let at = |v: Vec2, x: f32| Vec3::new(x, v.x, v.y);
    let (mut rubber, mut fabric) = (Mesh::default(), Mesh::default());
    let normal = |i: usize| -(inner[(i + 1) % k] - inner[(i + k - 1) % k]).normalize_or(Vec2::X).perp();
    for i in 0..k {
        let j = (i + 1) % k;
        // Seen from the front the belt runs clockwise: its back is on the left of its way.
        let v = [(i, 0.0), (j, 0.0), (j, w), (i, w)].map(|(i, x)| fabric.vertex(at(inner[i], x), at(normal(i), 0.0)));
        fabric.quad(v[0], v[1], v[2], v[3]);
        let v = [(i, 0.0), (i, w), (j, w), (j, 0.0)].map(|(i, x)| rubber.vertex(at(outer[i].0, x), at(outer[i].1, 0.0)));
        rubber.quad(v[0], v[1], v[2], v[3]);
        for (x, nn) in [(0.0, -Vec3::X), (w, Vec3::X)] {
            let v = [inner[i], inner[j], outer[j].0, outer[i].0].map(|q| rubber.vertex(at(q, x), nn));
            if x > 0.0 { rubber.quad(v[0], v[3], v[2], v[1]) } else { rubber.quad(v[0], v[1], v[2], v[3]) }
        }
    }
    (rubber, fabric)
}

/// Strokes of a character on a grid 4 wide and 6 high.
fn strokes(c: char) -> &'static [&'static [(f32, f32)]] {
    match c {
        '0' | 'O' => &[&[(1.0, 0.0), (3.0, 0.0), (4.0, 1.0), (4.0, 5.0), (3.0, 6.0), (1.0, 6.0), (0.0, 5.0), (0.0, 1.0), (1.0, 0.0)]],
        '1' => &[&[(0.8, 4.8), (2.2, 6.0), (2.2, 0.0)]],
        '2' => &[&[(0.0, 5.0), (1.0, 6.0), (3.0, 6.0), (4.0, 5.0), (4.0, 3.8), (0.0, 0.0), (4.0, 0.0)]],
        '3' => &[&[(0.0, 5.2), (1.0, 6.0), (3.0, 6.0), (4.0, 5.2), (4.0, 3.8), (3.0, 3.1), (1.5, 3.1)], &[(3.0, 3.1), (4.0, 2.4), (4.0, 0.9), (3.0, 0.0), (1.0, 0.0), (0.0, 0.8)]],
        '4' => &[&[(3.0, 0.0), (3.0, 6.0), (0.0, 1.8), (4.0, 1.8)]],
        '5' => &[&[(3.8, 6.0), (0.4, 6.0), (0.2, 3.4), (3.0, 3.4), (4.0, 2.5), (4.0, 1.0), (3.0, 0.0), (1.0, 0.0), (0.0, 0.8)]],
        '6' => &[&[(3.6, 5.6), (2.6, 6.0), (1.2, 6.0), (0.0, 4.6), (0.0, 1.0), (1.0, 0.0), (3.0, 0.0), (4.0, 1.0), (4.0, 2.4), (3.0, 3.4), (1.0, 3.4), (0.0, 2.6)]],
        '7' => &[&[(0.0, 6.0), (4.0, 6.0), (1.4, 0.0)]],
        '8' => &[&[(1.0, 3.2), (0.2, 4.0), (0.2, 5.2), (1.0, 6.0), (3.0, 6.0), (3.8, 5.2), (3.8, 4.0), (3.0, 3.2), (1.0, 3.2), (0.0, 2.3), (0.0, 0.9), (1.0, 0.0), (3.0, 0.0), (4.0, 0.9), (4.0, 2.3), (3.0, 3.2)]],
        '9' => &[&[(0.4, 0.4), (1.4, 0.0), (2.8, 0.0), (4.0, 1.4), (4.0, 5.0), (3.0, 6.0), (1.0, 6.0), (0.0, 5.0), (0.0, 3.6), (1.0, 2.6), (3.0, 2.6), (4.0, 3.4)]],
        'E' => &[&[(4.0, 6.0), (0.0, 6.0), (0.0, 0.0), (4.0, 0.0)], &[(0.0, 3.1), (3.2, 3.1)]],
        'F' => &[&[(4.0, 6.0), (0.0, 6.0), (0.0, 0.0)], &[(0.0, 3.1), (3.2, 3.1)]],
        'G' => &[&[(4.0, 5.0), (3.0, 6.0), (1.0, 6.0), (0.0, 5.0), (0.0, 1.0), (1.0, 0.0), (3.0, 0.0), (4.0, 1.0), (4.0, 2.8), (2.3, 2.8)]],
        'I' => &[&[(2.0, 0.0), (2.0, 6.0)]],
        'M' => &[&[(0.0, 0.0), (0.0, 6.0), (2.0, 2.6), (4.0, 6.0), (4.0, 0.0)]],
        'N' => &[&[(0.0, 0.0), (0.0, 6.0), (4.0, 0.0), (4.0, 6.0)]],
        'P' => &[&[(0.0, 0.0), (0.0, 6.0), (3.0, 6.0), (4.0, 5.2), (4.0, 3.6), (3.0, 2.8), (0.0, 2.8)]],
        'R' => &[&[(0.0, 0.0), (0.0, 6.0), (3.0, 6.0), (4.0, 5.2), (4.0, 3.7), (3.0, 2.9), (0.0, 2.9)], &[(2.0, 2.9), (4.0, 0.0)]],
        'S' => &[&[(4.0, 5.1), (3.0, 6.0), (1.0, 6.0), (0.0, 5.1), (0.0, 4.0), (1.0, 3.2), (3.0, 2.8), (4.0, 2.0), (4.0, 0.9), (3.0, 0.0), (1.0, 0.0), (0.0, 0.9)]],
        'T' => &[&[(0.0, 6.0), (4.0, 6.0)], &[(2.0, 6.0), (2.0, 0.0)]],
        'X' => &[&[(0.3, 0.6), (3.7, 5.0)], &[(0.3, 5.0), (3.7, 0.6)]],
        '.' => &[&[(2.0, 0.0), (2.0, 0.3)]],
        _ => &[],
    }
}

/// Ink above the back of the belt, and under it: a mark is flat where the belt bends.
const INK: [f32; 2] = [-0.00012, 0.00007];

fn stroke(a: Vec2, b: Vec2, w: f32) -> Mesh {
    let u = (b - a).normalize_or(Vec2::X) * 0.5 * w;
    let end = |c: Vec2, u: Vec2| (0..=5).map(move |i| c + Vec2::from_angle(PI * (i as f32 / 5.0 - 0.5)).rotate(u));
    Mesh::extrude(&end(b, u).chain(end(a, -u)).collect::<Vec<_>>(), INK[0], INK[1])
}

/// A mark on the back of the belt: its mesh (along the way of the belt, towards the engine, off the belt) and its
/// place along the belt at rest, m.
#[derive(Debug, Clone)]
pub struct Mark {
    /// Index in [`Print::shapes`].
    pub shape: usize,
    /// Path length.
    pub at: f32,
}

/// Print of a belt.
#[derive(Debug, Clone, Default)]
pub struct Print {
    /// Shapes of the marks.
    pub shapes: Vec<Mesh>,
    /// Marks on the belt.
    pub marks: Vec<Mark>,
}

/// White print on the back of the main belt `w` wide: name and size on two lines, arrows along its way, and a line
/// across it at the timing mark of every sprocket. The size printed is that of this belt.
pub fn print(drive: &Drive, w: f32) -> Print {
    let belt = &drive.belt;
    let k = w / 0.024;
    let (high, step) = (0.0046 * k, 0.0046 * k);
    let lines = ["PISTONFORGE".to_string(), format!("{} X {:.0} {}M", belt.teeth(), w * 1e3, (belt.pitch * 1e4).round() / 10.0)];
    let columns = lines.iter().map(|l| l.chars().count()).max().unwrap_or(0);
    let mut out = Print::default();
    // The letters above one another share a shape.
    let mut text = Vec::new();
    for c in 0..columns {
        let mut m = Mesh::default();
        for (l, middle) in lines.iter().zip([0.21 * w, -0.21 * w]) {
            let from = (columns - l.chars().count()) / 2;
            let Some(ch) = c.checked_sub(from).and_then(|i| l.chars().nth(i)) else { continue };
            for s in strokes(ch) {
                for q in s.windows(2) {
                    let at = |p: (f32, f32)| Vec2::new((p.0 - 2.0) / 6.0 * high, (p.1 - 3.0) / 6.0 * high + middle);
                    m.append(&stroke(at(q[0]), at(q[1]), 0.125 * high));
                }
            }
        }
        if !m.positions.is_empty() {
            out.shapes.push(m);
            text.push((out.shapes.len() - 1, c as f32 * step));
        }
    }
    // Arrow: a shaft and a head.
    let mut arrow = stroke(Vec2::new(-0.0045 * k, 0.0), Vec2::new(0.0015 * k, 0.0), 0.0012 * k);
    arrow.append(&Mesh::extrude(&[Vec2::new(0.0045 * k, 0.0), Vec2::new(0.0010 * k, 0.0028 * k), Vec2::new(0.0010 * k, -0.0028 * k)], INK[0], INK[1]));
    let line = Mesh::extrude(&[Vec2::new(0.0006 * k, -0.46 * w), Vec2::new(0.0006 * k, 0.46 * w), Vec2::new(-0.0006 * k, 0.46 * w), Vec2::new(-0.0006 * k, -0.46 * w)], INK[0], INK[1]);
    let (arrow_id, line_id) = (out.shapes.len(), out.shapes.len() + 1);
    out.shapes.extend([arrow, line]);
    let mut lines_at = Vec::new();
    for (i, u) in timed(drive) {
        lines_at.push(belt.tooth_towards(i, u));
    }
    // Whole prints between the timing marks.
    let block = columns as f32 * step + 0.020 * k;
    lines_at.sort_by(f32::total_cmp);
    for (i, &from) in lines_at.iter().enumerate() {
        let to = lines_at.get(i + 1).copied().unwrap_or(lines_at[0] + belt.length);
        let room = to - from - 0.012 * k;
        let n = (room / (1.25 * block)).floor() as usize;
        for j in 0..n {
            let start = from + 0.006 * k + room * (j as f32 + 0.5) / n as f32 - 0.5 * block + 0.004 * k;
            out.marks.extend(text.iter().map(|&(shape, x)| Mark { shape, at: start + x }));
            out.marks.push(Mark { shape: arrow_id, at: start + columns as f32 * step + 0.008 * k });
        }
    }
    out.marks.extend(lines_at.into_iter().map(|at| Mark { shape: line_id, at }));
    out
}

/// Sprockets that carry a timing mark, and where it stands at the firing dead centre of the first cylinder: away from
/// the crankshaft on the camshafts, below on the crankshaft.
fn timed(drive: &Drive) -> impl Iterator<Item = (usize, Vec2)> + '_ {
    drive.belt.wheels.iter().enumerate().filter(|(_, w)| w.teeth > 0).map(|(i, w)| (i, w.c.normalize_or(-Vec2::Y)))
}

/// Angle of the timing mark of sprocket `i` on the sprocket itself, whose gap is at angle 0.
pub fn mark_angle(belt: &Belt, i: usize) -> f32 {
    let w = &belt.wheels[i];
    let s = belt.tooth_towards(i, w.c.normalize_or(-Vec2::Y));
    (belt.at(s).0 - w.c).to_angle() - belt.phase(i)
}

/// Place of a mark at path length `s` of the belt, whose edge towards the engine is at `x`, `w` wide.
pub fn mark_pose(belt: &Belt, s: f32, x: f32, w: f32) -> Mat4 {
    let (c, t) = belt.at(s);
    let out = t.perp();
    let p = c + out * BACK * belt.pitch;
    Mat4::from_cols(Vec4::new(0.0, t.x, t.y, 0.0), -Vec4::X, Vec4::new(0.0, out.x, out.y, 0.0), Vec4::new(x + 0.5 * w, p.x, p.y, 1.0))
}

// ---- Wheels ----

/// Outline of a sprocket, a gap at angle 0.
fn gear(w: &Wheel, pitch: f32) -> Vec<Vec2> {
    let section = tooth(pitch, 0.012 * pitch);
    let mut l = Vec::with_capacity(w.teeth * (section.len() + 2));
    for i in 0..w.teeth {
        let a = TAU * i as f32 / w.teeth as f32;
        l.extend(section.iter().map(|q| Vec2::from_angle(a + q.x / w.r) * (w.r - q.y - 0.008 * pitch)));
        // Crown of the tooth.
        l.push(Vec2::from_angle(a + 0.5 * pitch / w.r) * (w.r - (LAND + 0.008) * pitch));
    }
    l
}

/// A sprocket in its parts.
#[derive(Debug, Clone, Default)]
pub struct Sprocket {
    /// Sintered wheel.
    pub body: Mesh,
    /// Screws and washers.
    pub screw: Mesh,
    /// White paint of its timing mark.
    pub paint: Mesh,
}

/// Mark painted on the rim, in the direction `a`, between radii `r0` and `r1` at height `z`.
fn dash(a: f32, r0: f32, r1: f32, z: f32, half: f32) -> Mesh {
    let (u, v) = (Vec2::from_angle(a), Vec2::from_angle(a).perp() * half);
    Mesh::extrude(&[u * r0 - v, u * r1 - v, u * r1 + v, u * r0 + v], z - 0.0002, z + 0.00008)
}

/// Sprocket of a camshaft, from z = 0 to `width`, on a shaft of radius `shaft` that ends inside its hub. `mark`:
/// direction of its timing mark. Four flared arms join the rim to the hub, as on most sintered wheels; a wheel too
/// small for them is solid.
pub fn cam_sprocket(w: &Wheel, pitch: f32, width: f32, shaft: f32, k: f32, mark: Option<f32>) -> Sprocket {
    let root = w.r - (LAND + TOOTH + 0.02) * pitch;
    let rim = root - (0.0036 * k).min(0.3 * root);
    let hub = (shaft + 0.0045 * k).min(0.62 * rim);
    let c = 0.0004 * k;
    let mut s = Sprocket::default();
    let (z0, z1) = (0.32 * width, 0.62 * width);
    if rim - hub < 0.007 * k {
        s.body = plate(&gear(w, pitch), &[], 0.0, width, c);
    } else {
        s.body = plate(&gear(w, pitch), &[circle(Vec2::ZERO, rim, 120)], 0.0, width, c);
        // Windows: a sector between the hub and the rim, its corners rounded.
        let (r0, r1) = (hub + 0.0028 * k, rim - 0.0026 * k);
        let windows: Vec<Vec<Vec2>> = (0..4).map(|i| window(r0, r1, 0.5 * PI * i as f32 + 0.25 * PI, k)).collect();
        s.body.append(&plate(&circle(Vec2::ZERO, rim - 0.00004, 120), &windows, z0, z1, 0.0006 * k));
        // Hub, a little proud of its web, closed over the end of the shaft.
        s.body.append(&turned(&[(0.0, z1 - 0.0004 * k), (hub, z1 - 0.0004 * k), (hub - 0.0008 * k, 0.86 * width), (0.0, 0.86 * width)], 0.0007 * k));
        s.body.append(&turned(&[(shaft + 0.0001, 0.02 * width), (hub, 0.02 * width), (hub, z0 + 0.0004 * k), (shaft + 0.0001, z0 + 0.0004 * k)], 0.0006 * k));
    }
    let top = if rim - hub < 0.007 * k { width } else { 0.86 * width };
    let af = (0.017 * k).min(1.15 * hub);
    let washer = (0.80 * af).min(hub - 0.0004 * k);
    s.screw = turned(&[(0.0, top), (washer, top), (washer, top + 0.0022 * k), (0.0, top + 0.0022 * k)], 0.0005 * k);
    s.screw.append(&moved(&bolt(af), Vec3::Z * (top + 0.0022 * k)));
    if let Some(a) = mark {
        s.paint = dash(a, rim + 0.0004 * k, root - 0.0004 * k, width, 0.0008 * k);
    }
    s
}

/// Window of a wheel around the direction `a`: its arms flare towards the rim.
fn window(r0: f32, r1: f32, a: f32, k: f32) -> Vec<Vec2> {
    // Half width of the arms at the hub and at the rim.
    let half = [0.0042 * k.min(r1 / 0.03), 0.0058 * k.min(r1 / 0.03)];
    let side = |r: f32, h: f32| 0.25 * PI - (h / r).min(0.6).asin();
    let mut p: Vec<Vec2> = Vec::new();
    let (b0, b1) = (side(r0, half[0]), side(r1, half[1]));
    p.extend((0..=6).map(|i| Vec2::from_angle(a + b0 * (1.0 - i as f32 / 3.0)) * r0));
    p.extend((0..=14).map(|i| Vec2::from_angle(a + b1 * (i as f32 / 7.0 - 1.0)) * r1));
    rounded(&p, (0.30 * (r1 - r0)).min(0.7 * r0 * b0))
}

/// Rounds the sharp corners of a closed outline over the length `c` of their sides.
fn rounded(l: &[Vec2], c: f32) -> Vec<Vec2> {
    let n = l.len();
    let turn = |i: usize| (l[i] - l[(i + n - 1) % n]).normalize_or_zero().dot((l[(i + 1) % n] - l[i]).normalize_or_zero());
    let corners: Vec<bool> = (0..n).map(|i| turn(i) < 0.6).collect();
    // Walks from corner `i` along the outline by `c`.
    let walk = |i: usize, way: isize| {
        let (mut p, mut j, mut left) = (l[i], i, c);
        loop {
            let q = (j as isize + way).rem_euclid(n as isize) as usize;
            let d = p.distance(l[q]);
            if d >= left || corners[q] {
                return p.lerp(l[q], (left / d.max(1e-9)).min(0.45));
            }
            (p, j, left) = (l[q], q, left - d);
        }
    };
    let mut out = Vec::new();
    for i in 0..n {
        if corners[i] {
            let (a, b) = (walk(i, -1), walk(i, 1));
            out.extend((0..=8).map(|s| s as f32 / 8.0).map(|t| a * (1.0 - t) * (1.0 - t) + l[i] * 2.0 * t * (1.0 - t) + b * t * t));
        } else if (0..n).filter(|&j| corners[j]).all(|j| l[j].distance(l[i]) > 1.02 * c) {
            out.push(l[i]);
        }
    }
    out
}

/// Sprocket of the crankshaft with its guide flange towards the engine, from z = 0 to `width`, bored to `bore`.
pub fn crank_sprocket(w: &Wheel, pitch: f32, width: f32, bore: f32, k: f32, mark: f32) -> Sprocket {
    let root = w.r - (LAND + TOOTH + 0.02) * pitch;
    let mut body = plate(&gear(w, pitch), &[circle(Vec2::ZERO, bore + 0.0001, 72)], 0.0, width, 0.0004 * k);
    let r = w.r + 0.9 * BACK * pitch;
    body.append(&turned(&[(bore + 0.0001, -0.0022 * k), (r, -0.0030 * k), (r + 0.0006 * k, -0.0018 * k), (root, -0.0002 * k), (bore + 0.0001, -0.0002 * k)], 0.0004 * k));
    // Key.
    let h = 0.0022 * k;
    let screw = Mesh::extrude(&[Vec2::new(-h, bore - 0.001 * k), Vec2::new(h, bore - 0.001 * k), Vec2::new(h, bore + 0.0016 * k), Vec2::new(-h, bore + 0.0016 * k)], 0.5 * width, width + 0.0004 * k);
    Sprocket { body, screw, paint: dash(mark, bore + 0.0004 * k, root - 0.0003 * k, width, 0.0007 * k) }
}

/// A roller in its parts, from z = 0 to `width`.
#[derive(Debug, Clone, Default)]
pub struct Roller {
    /// Turned drum, which turns with the belt.
    pub drum: Mesh,
    /// Lip seal of its bearing.
    pub seal: Mesh,
}

/// Roller of radius `r`: a drum on a ball bearing whose seal shows on both sides.
pub fn roller(r: f32, width: f32, k: f32) -> Roller {
    let (e, race, z) = (0.0032 * k, 0.70 * r, 0.24 * width);
    let mut drum = turned(&[(r - e, 0.0), (r - 0.0006 * k, 0.0), (r, 0.0010 * k), (r, width - 0.0010 * k), (r - 0.0006 * k, width), (r - e, width), (r - e - 0.0008 * k, width - z), (race - 0.0015 * k, width - z), (race - 0.0015 * k, z), (r - e - 0.0008 * k, z)], 0.0006 * k);
    // Outer race, proud of the drum.
    drum.append(&turned(&[(race - 0.0034 * k, z - 0.0012 * k), (race, z - 0.0012 * k), (race, width - z + 0.0012 * k), (race - 0.0034 * k, width - z + 0.0012 * k)], 0.0004 * k));
    let seal = turned(&[(0.44 * r + 0.0002, z + 0.0002), (race - 0.0036 * k, z + 0.0002), (race - 0.0036 * k, width - z - 0.0002), (0.62 * race, width - z - 0.0006 * k), (0.44 * r + 0.0002, width - z - 0.0002)], 0.0004 * k);
    Roller { drum, seal }
}

// ---- Fixed parts ----

/// The fixed parts of the drive, in the world frame.
#[derive(Debug, Clone, Default)]
pub struct Fixed {
    /// Back plate.
    pub plate: Mesh,
    /// Zinc-plated and turned parts: studs, screws, arm and spring of the tensioner.
    pub mounts: Mesh,
    /// Shaft seals.
    pub seals: Mesh,
    /// White paint of the fixed timing marks.
    pub paint: Mesh,
    /// Cover.
    pub cover: Mesh,
    /// Its screws.
    pub screws: Mesh,
}

/// Arm and spring of the tensioner: end of the arm, post of the spring.
fn spring_ends(drive: &Drive) -> Option<(Wheel, Vec2, Vec2)> {
    let k = drive.k;
    let (w, push) = drive.push()?;
    let end = w.c - push * (w.r + 0.0065 * k);
    // The spring lies where there is the most room, across the arm rather than along it.
    let to = |p: Vec2, (a, b): (Vec2, Vec2)| { let e = b - a; p.distance(a + e * ((p - a).dot(e) / e.length_squared().max(1e-12)).clamp(0.0, 1.0)) };
    let free = |p: Vec2| {
        let others = drive.belts().flat_map(|b| &b.wheels).filter(|o| **o != w).map(|o| p.distance(o.c) - o.r - if o.role == Role::Crank { 0.010 * k } else { 0.004 * k });
        drive.spans().map(|s| to(p, s) - 0.004 * k).chain(others).chain([p.distance(w.c) - w.r]).fold(f32::MAX, f32::min)
    };
    let score = |p: Vec2| (1..=6).map(|i| free(end.lerp(p, i as f32 / 6.0))).fold(f32::MAX, f32::min).min(0.012 * k);
    let post = (-20..=20).map(|i| (i as f32 * 5.0).to_radians()).map(|a| (a, end - Vec2::from_angle(a).rotate(push) * 0.034 * k));
    let post = post.max_by(|a, b| (score(a.1) - 0.002 * k * (a.0.abs() - 1.3).abs()).total_cmp(&(score(b.1) - 0.002 * k * (b.0.abs() - 1.3).abs())))?.1;
    Some((w, end, post))
}

/// Outline around the drive and `more` discs, `margin` off the belt.
fn outline(drive: &Drive, margin: f32, more: &[(Vec2, f32)]) -> Vec<Vec2> {
    let reach = BACK * drive.belt.pitch + margin;
    let mut shapes: Vec<(Vec2, Vec2, f32)> = drive.spans().map(|(a, b)| (a, b, reach)).collect();
    shapes.extend(drive.belts().flat_map(|b| b.wheels.iter().map(move |w| (w.c, w.c, w.r + BACK * b.pitch + margin))));
    shapes.extend(more.iter().map(|&(c, r)| (c, c, r)));
    let top = drive.belt.wheels.iter().map(|w| w.c.y).fold(0.0, f32::max);
    let c = Vec2::new(0.0, 0.35 * top);
    // Full sides from the crankshaft to each head, as cast covers have; the valley of a V stays open.
    let mut banks: Vec<usize> = drive.belt.wheels.iter().filter_map(|w| if let Role::Cam { bank, .. } = w.role { Some(bank) } else { None }).collect();
    banks.dedup();
    let sides: Vec<Vec<Vec2>> = banks.iter().map(|&k| {
        let mine = |p: Vec2| banks.len() < 2 || drive.belt.wheels.iter().any(|w| matches!(w.role, Role::Cam { bank, .. } if bank == k) && w.c.x * p.x > 0.0) || p.x.abs() < 0.01 * drive.k;
        around(&shapes.iter().filter(|s| s.0 == s.1 && mine(s.0)).map(|s| (s.0, s.2)).collect::<Vec<_>>())
    }).collect();
    let hulls = sides.iter().flat_map(|h| (0..h.len()).map(move |i| (h[i], h[(i + 1) % h.len()])));
    shapes.extend(hulls.map(|(a, b)| (a, b, 0.0)));
    // Farthest point of the shapes in each direction, then evened out without coming nearer.
    const N: usize = 420;
    let far = |u: Vec2| {
        let disc = |p: Vec2, r: f32| { let (l, h) = ((p - c).dot(u), (p - c).perp_dot(u)); if h.abs() < r { l + (r * r - h * h).sqrt() } else { 0.0 } };
        shapes.iter().map(|&(a, b, r)| {
            let mut m = disc(a, r).max(disc(b, r));
            let n = (b - a).perp().normalize_or_zero() * r;
            for (p, q) in [(a + n, b + n), (a - n, b - n)] {
                let (e, d) = (q - p, u.perp_dot(q - p));
                if a != b && d.abs() > 1e-9 {
                    let s = (p - c).perp_dot(u) / d;
                    if (0.0..=1.0).contains(&s) { m = m.max((p + e * s - c).dot(u)) }
                }
            }
            m
        }).fold(0.0, f32::max)
    };
    let raw: Vec<f32> = (0..N).map(|i| far(Vec2::from_angle(TAU * i as f32 / N as f32))).collect();
    const H: usize = 5;
    let near = |l: &[f32], i: usize| (0..=2 * H).map(|j| l[(i + N + j - H) % N]).collect::<Vec<_>>();
    let wide: Vec<f32> = (0..N).map(|i| near(&raw, i).into_iter().fold(0.0, f32::max)).collect();
    (0..N).map(|i| c + Vec2::from_angle(TAU * i as f32 / N as f32) * (near(&wide, i).iter().sum::<f32>() / (2 * H + 1) as f32)).collect()
}

/// Boxes around the drive: `(world to box, corners)`. One along each bank, which leaves the valley of a wide V free; a
/// single one for a narrow V, whose valley has no room for a duct in front of the heads. `x0`: front of the crankcase; `crank`: as for [`fixed`].
pub fn boxes(drive: &Drive, tilt: &[f32], x0: f32, crank: f32) -> Vec<(Mat4, Vec3, Vec3)> {
    let edge = edge(drive, crank);
    let (ear, front) = (0.0095 * drive.k, Layers::new(drive).front);
    let wide = tilt.len() > 1 && (tilt[0] - tilt[1]).abs() > 1.3;
    let tilt = if wide { tilt } else { &[0.0] };
    tilt.iter().map(|&tau| {
        // The half of the drive on the side of the bank, about its crankshaft.
        let mine = |p: &&Vec2| tilt.len() < 2 || -tau * p.x > -0.02 * drive.k;
        let inv = bank_frame(tau, x0).inverse();
        let at = edge.iter().filter(mine).map(|p| inv.transform_point3(Vec3::new(x0, p.x, p.y)));
        let (lo, hi) = at.fold((Vec3::MAX, Vec3::MIN), |(l, h), p| (l.min(p), h.max(p)));
        (inv, Vec3::new(lo.x - ear, -front, lo.z - ear), Vec3::new(hi.x + ear, 0.0, hi.z + ear))
    }).collect()
}

/// Outline of the back plate and of the cover.
fn edge(drive: &Drive, crank: f32) -> Vec<Vec2> {
    let k = drive.k;
    let mut more = vec![(Vec2::ZERO, crank + 2.6 * 0.0055 * k)];
    if let Some((_, end, post)) = spring_ends(drive) {
        more.extend([(end, 0.0115 * k), (post, 0.0125 * k)]);
    }
    outline(drive, 0.0095 * k, &more)
}

/// Shaft radius of the camshaft `cam`.
pub fn shaft_radius(plan: &HeadPlan, cam: usize) -> f32 {
    JOURNAL * plan.cams[cam].base
}

/// Builds the fixed parts. `x0`: front of the crankcase; `crank`: radius of the crankshaft through the back plate;
/// `hub`: radius of the opening of the cover around it.
pub fn fixed(drive: &Drive, plan: &HeadPlan, x0: f32, crank: f32, hub: f32) -> Fixed {
    let k = drive.k;
    let l = Layers::new(drive);
    let world = |x: f32| Mat4::from_translation(Vec3::X * (x0 + x)) * flat();
    let mut out = Fixed::default();
    let lip = 0.0055 * k;
    let spring = spring_ends(drive);
    let edge = edge(drive, crank);

    // Back plate, open around the shafts, with their seals.
    let mut shafts = vec![(Vec2::ZERO, crank)];
    for w in drive.belts().flat_map(|b| &b.wheels) {
        if let Role::Cam { cam, .. } = w.role && !shafts.iter().any(|s| s.0 == w.c) {
            shafts.push((w.c, shaft_radius(plan, cam)));
        }
    }
    let holes: Vec<Vec<Vec2>> = shafts.iter().map(|&(c, r)| circle(c, r + lip, 60)).collect();
    out.plate = plate(&edge, &holes, 0.0003, l.plate, 0.0004 * k);
    for &(c, r) in &shafts {
        let s = turned(&[(r + 0.0003, 0.0008), (r + lip - 0.0002, 0.0008), (r + lip - 0.0002, l.plate + 0.0008 * k), (r + 0.55 * lip, l.plate + 0.0008 * k), (r + 0.4 * lip, l.plate - 0.0008 * k), (r + 0.0003, l.plate + 0.0002 * k)], 0.0003 * k);
        out.seals.append(&moved(&s, c.extend(0.0)));
    }

    // Studs and screws of the rollers.
    let (z0, z1) = (l.belt[0] - 0.0015 * k, l.belt[1] + 0.0015 * k);
    let width = z1 - z0;
    for w in drive.belt.wheels.iter().filter(|w| w.teeth == 0) {
        let r = w.r - BACK * drive.belt.pitch;
        let ring = 0.44 * r;
        let (a, b) = (z0 + 0.22 * width, z1 - 0.22 * width);
        // Spacer, inner race.
        out.mounts.append(&moved(&turned(&[(0.0, l.plate), (0.80 * ring, l.plate), (0.80 * ring, a), (ring, a), (ring, b), (0.0, b)], 0.0004 * k), w.c.extend(0.0)));
        let af = (0.014 * k).min(1.1 * ring);
        if w.role == Role::Tensioner {
            continue;
        }
        out.mounts.append(&moved(&turned(&[(0.0, b), (0.92 * ring, b), (0.92 * ring, b + 0.0018 * k), (0.0, b + 0.0018 * k)], 0.0004 * k), w.c.extend(0.0)));
        out.mounts.append(&moved(&bolt(af), w.c.extend(b + 0.0018 * k)));
    }
    if let Some((w, end, post)) = spring {
        let r = w.r - BACK * drive.belt.pitch;
        let ring = 0.44 * r;
        let b = z1 - 0.22 * width;
        let u = (w.c - end).normalize();
        // Stamped arm behind the drum, its lug for the spring.
        let arm = around(&[(w.c, 0.72 * r), (end, 0.0042 * k)]);
        let eye = circle(end, 0.0016 * k, 20);
        out.mounts.append(&plate(&arm, &[circle(w.c, 0.80 * ring + 0.0001, 40), eye], l.plate + 0.0010 * k, l.plate + 0.0030 * k, 0.0003 * k));
        // Eccentric in front: a flange off the axis of the drum, with the hexagon it is set by, its screw and pointer.
        let off = u.perp() * 0.22 * ring;
        let key: Vec<Vec2> = (0..6).map(|i| w.c + off * 3.3 + Vec2::from_angle(TAU * i as f32 / 6.0) * 0.20 * ring).collect();
        let disc = circle(w.c + off, 1.12 * ring, 72);
        out.mounts.append(&plate(&disc, &[key], b, b + 0.0026 * k, 0.0004 * k));
        out.mounts.append(&moved(&bolt((0.013 * k).min(0.80 * ring)), (w.c - off * 0.9).extend(b + 0.0026 * k)));
        let tip = w.c + u * 1.62 * ring;
        out.mounts.append(&plate(&[w.c + u * 0.95 * ring - u.perp() * 0.34 * ring, w.c + u * 0.95 * ring + u.perp() * 0.34 * ring, tip + u.perp() * 0.05 * ring, tip - u.perp() * 0.05 * ring].into_iter().rev().collect::<Vec<_>>(), &[], b + 0.0002 * k, b + 0.0016 * k, 0.0002 * k));
        // Post, then the tension spring between its two hooks.
        let z = l.plate + 0.0065 * k;
        out.mounts.append(&moved(&turned(&[(0.0, l.plate), (0.0042 * k, l.plate), (0.0042 * k, l.plate + 0.0022 * k), (0.0024 * k, l.plate + 0.0022 * k), (0.0024 * k, z + 0.0020 * k), (0.0036 * k, z + 0.0022 * k), (0.0036 * k, z + 0.0036 * k), (0.0, z + 0.0036 * k)], 0.0003 * k), post.extend(0.0)));
        let pin = turned(&[(0.0, l.plate + 0.0004 * k), (0.0015 * k, l.plate + 0.0004 * k), (0.0015 * k, z + 0.0018 * k), (0.0026 * k, z + 0.0020 * k), (0.0026 * k, z + 0.0030 * k), (0.0, z + 0.0030 * k)], 0.0002 * k);
        out.mounts.append(&moved(&pin, end.extend(0.0)));
        out.mounts.append(&coil(end.extend(z), post.extend(z), 0.0036 * k, 0.00062 * k));
    }

    // Fixed timing marks beside the belt, facing those of the sprockets.
    for (i, u) in timed(drive) {
        let w = &drive.belt.wheels[i];
        let s = drive.belt.tooth_towards(i, u);
        let a = (drive.belt.at(s).0 - w.c).normalize_or(u);
        let r = w.r + BACK * drive.belt.pitch;
        let p = |x: f32, y: f32| w.c + a * (r + x * k) + a.perp() * y * k;
        let mut tab = plate(&[p(0.0022, 0.0), p(0.0072, -0.0028), p(0.0072, 0.0028)], &[], l.plate - 0.0002, l.plate + 0.0016 * k, 0.0003 * k);
        out.plate.append(&tab);
        tab = Mesh::extrude(&[p(0.0032, 0.0), p(0.0066, -0.0019), p(0.0066, 0.0019)], l.plate + 0.0014 * k, l.plate + 0.0016 * k + 0.00008);
        out.paint.append(&tab);
    }

    // Cover: a shell on the edge of the plate, its front face open around the hub of the pulley.
    let (t, round) = (0.0032 * k, 0.0060 * k);
    let foot = l.plate + 0.0002;
    let mut line = vec![(t, foot), (0.0, foot), (0.0, l.front - round)];
    line.extend((1..=5).map(|i| { let a = 0.5 * PI * i as f32 / 5.0; (round * (1.0 - a.cos()), l.front - round * (1.0 - a.sin())) }));
    let eye = circle(Vec2::ZERO, hub, 72);
    wall(&mut out.cover, &edge, &line);
    wall(&mut out.cover, &edge, &[(t + 0.4 * round, l.inside), (t, l.inside - 0.4 * round), (t, foot)]);
    wall(&mut out.cover, &eye, &[(0.0, l.front), (0.0, l.inside)]);
    face(&mut out.cover, &inset(&edge, round), std::slice::from_ref(&eye), l.front, true);
    face(&mut out.cover, &inset(&edge, t + 0.4 * round), std::slice::from_ref(&eye), l.inside, false);
    // Raised panel, with rings over the camshafts, and a lip around the crankshaft.
    let top = l.front + 0.0011 * k;
    out.cover.append(&plate(&inset(&edge, 0.0125 * k), &[circle(Vec2::ZERO, hub + 0.0125 * k, 72)], l.front - 0.0006 * k, top, 0.0008 * k));
    for w in drive.belt.wheels.iter().filter(|w| matches!(w.role, Role::Cam { .. })) {
        let r = 0.80 * w.r;
        let bead = |r: f32| turned(&[(r - 0.0022 * k, top - 0.0006 * k), (r + 0.0022 * k, top - 0.0006 * k), (r + 0.0012 * k, top + 0.0014 * k), (r - 0.0012 * k, top + 0.0014 * k)], 0.0005 * k);
        out.cover.append(&moved(&bead(r), w.c.extend(0.0)));
        out.cover.append(&moved(&bead(0.45 * r), w.c.extend(0.0)));
    }
    out.cover.append(&turned(&[(hub, l.front - 0.0006 * k), (hub + 0.0075 * k, l.front - 0.0006 * k), (hub + 0.0060 * k, l.front + 0.0022 * k), (hub, l.front + 0.0022 * k)], 0.0006 * k));
    // Screws in ears around the edge.
    let len: f32 = (0..edge.len()).map(|i| edge[i].distance(edge[(i + 1) % edge.len()])).sum();
    let n = ((len / (0.095 * k)).round() as usize).clamp(6, 30);
    let nn = normals(&edge);
    let (mut run, mut next) = (0.0, 0.5 * len / n as f32);
    for i in 0..edge.len() {
        run += edge[i].distance(edge[(i + 1) % edge.len()]);
        if run < next {
            continue;
        }
        next += len / n as f32;
        let c = edge[i] + nn[i] * 0.0030 * k;
        let h = foot + 0.0085 * k;
        let ear = |r: f32, a: f32, b: f32| moved(&turned(&[(0.0, a), (r, a), (r, b), (0.0, b)], 0.0006 * k), c.extend(0.0));
        out.plate.append(&ear(0.0062 * k, 0.0003, l.plate));
        out.cover.append(&ear(0.0062 * k, foot, h));
        out.screws.append(&moved(&bolt(0.0078 * k), c.extend(h)));
    }
    for m in [&mut out.plate, &mut out.mounts, &mut out.seals, &mut out.paint, &mut out.cover, &mut out.screws] {
        *m = m.transformed(world(0.0));
    }
    out
}

/// Tension spring from `a` to `b` with a loop at each end.
fn coil(a: Vec3, b: Vec3, r: f32, wire: f32) -> Mesh {
    let u = (b - a).normalize_or(Vec3::X);
    let (v, w) = (u.cross(Vec3::Z).normalize_or(Vec3::Y), Vec3::Z);
    let l = a.distance(b);
    let hook = 1.0 * r;
    let from = 2.0 * hook + r;
    let turns = ((l - 2.0 * from) / (3.1 * wire)).floor().max(3.0);
    let mut path: Vec<Vec3> = Vec::new();
    // Loops lie in the plane of the drive, around their pins.
    path.extend((0..=16).map(|i| { let t = -0.75 * PI + 1.75 * PI * i as f32 / 16.0; a + (u * -t.cos() + v * t.sin()) * hook * 0.8 }));
    let n = (turns * 18.0) as usize;
    path.extend((0..=n).map(|i| { let f = i as f32 / n as f32; let t = TAU * turns * f; a + u * (from + (l - 2.0 * from) * f) + (v * t.sin() + w * t.cos()) * r }));
    path.extend((0..=16).map(|i| { let t = PI + 1.75 * PI * i as f32 / 16.0; b + (u * t.cos() + v * t.sin()) * hook * 0.8 }));
    Mesh::sweep(&path, |_| wire, 10)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn volume(m: &Mesh) -> f32 {
        m.indices.chunks(3).map(|t| { let [a, b, c] = [t[0], t[1], t[2]].map(|i| m.positions[i as usize]); a.dot(b.cross(c)) }).sum::<f32>() / 6.0
    }

    #[test]
    fn plates_are_closed_around_their_holes() {
        let holes = vec![circle(Vec2::new(0.2, 0.1), 0.1, 40), circle(Vec2::new(-0.3, 0.0), 0.15, 40), circle(Vec2::new(0.1, -0.4), 0.12, 40)];
        let area = |l: &[Vec2]| (0..l.len()).map(|i| l[i].perp_dot(l[(i + 1) % l.len()])).sum::<f32>() * 0.5;
        let o = circle(Vec2::ZERO, 1.0, 100);
        let want = area(&o) - holes.iter().map(|h| area(h)).sum::<f32>();
        let got: f32 = triangles(&o, &holes).iter().map(|t| 0.5 * (t[1] - t[0]).perp_dot(t[2] - t[0])).sum();
        assert!((got / want - 1.0).abs() < 1e-3, "{got} {want}");
        // The windows of small and large sprockets.
        for (hub, rim) in [(0.0128f32, 0.0276f32), (0.0128, 0.0367), (0.0128, 0.0428), (0.0153, 0.050), (0.008, 0.016)] {
            for c in [0.0, 0.0006] {
                let o = circle(Vec2::ZERO, rim - c, 120);
                let w: Vec<_> = (0..4).map(|i| inset(&window(hub + 0.0028, rim - 0.0026, 0.5 * PI * (i as f32 + 0.5), 1.0), -c)).collect();
                assert!(w.iter().all(|w| area(w) > 0.0));
                let want = area(&o) - w.iter().map(|h| area(h)).sum::<f32>();
                let got: f32 = triangles(&o, &w).iter().map(|t| 0.5 * (t[1] - t[0]).perp_dot(t[2] - t[0])).sum();
                assert!((got / want - 1.0).abs() < 1e-3, "{hub} {rim} {c}: {got} {want}");
            }
        }
        let v = volume(&plate(&o, &holes, 0.0, 0.5, 0.0));
        assert!((v / (0.5 * want) - 1.0).abs() < 1e-3, "{v}");
    }
}
