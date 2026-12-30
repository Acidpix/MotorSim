//! Lighter versions of the heavy meshes, for the views from afar.
//!
//! The vertices are gathered by cells of a grid, each cell moving all of its vertices to their mean position
//! (J. Rossignac and P. Borrel, "Multi-resolution 3D approximations for rendering complex scenes", 1993). The place
//! depends on the position alone, so that a closed solid stays closed, as the caps of the sections require.

use crate::mesh::Mesh;
use glam::{Vec3, Vec4};
use std::collections::HashMap;
use std::hash::{BuildHasherDefault, Hasher};

/// Sizes of the cells, m.
const CELLS: [f32; 3] = [0.001, 0.002, 0.005];
/// A mesh of fewer triangles has no lighter version.
const HEAVY: usize = 4_000;
/// A cell of a lighter mesh covers no more than this in the image, pixels: the mean of its vertices is within half a
/// cell of the surface, under a pixel.
const LARGEST: f32 = 2.0;

/// A lighter version of a mesh.
#[derive(Debug, Clone)]
pub struct Lighter {
    /// Size of its cells, about how far its vertices have moved at most, m.
    pub cell: f32,
    /// The mesh.
    pub mesh: Mesh,
}

/// Mixes the bits of an integer key: the standard hash takes most of the time here.
#[derive(Default)]
struct Mix(u64);

impl Hasher for Mix {
    fn finish(&self) -> u64 {
        self.0 ^ (self.0 >> 29)
    }
    fn write(&mut self, bytes: &[u8]) {
        bytes.iter().for_each(|&b| self.write_u64(b as u64));
    }
    fn write_u64(&mut self, x: u64) {
        self.0 = (self.0 ^ x).wrapping_mul(0x9E37_79B9_7F4A_7C15).rotate_left(23).wrapping_mul(0xD6E8_FEB8_6659_FD93);
    }
}

type Table<V> = HashMap<u64, V, BuildHasherDefault<Mix>>;

/// `m` with its vertices gathered in cells of size `cell`.
fn gather(m: &Mesh, cell: f32) -> Mesh {
    let key = |p: Vec3| {
        // The same cells for every mesh, so that parts that touch move alike; their limits off the planes of symmetry,
        // where the seams of the solids of revolution are.
        let c = ((p / cell + 0.37).floor().as_ivec3() + (1 << 19)).as_uvec3();
        c.x as u64 | (c.y as u64) << 20 | (c.z as u64) << 40
    };
    // Places weigh as much as the faces around them, mm², and normals as its square: a small rounding must not tilt
    // nor shade a large flat face.
    let mut weight = vec![1e-6f32; m.positions.len()];
    for t in m.indices.chunks_exact(3) {
        let [a, b, c] = [0, 1, 2].map(|k| m.positions[t[k] as usize]);
        let area = 1e6 * (b - a).cross(c - a).length();
        t.iter().for_each(|&i| weight[i as usize] += area);
    }
    let mut places: Table<Vec4> = Table::default();
    for (&p, &w) in m.positions.iter().zip(&weight) {
        *places.entry(key(p)).or_default() += p.extend(1.0) * w;
    }
    // Faces of different directions keep their own normals, at the same place.
    let coord = |i: usize| m.coords.get(i).copied().unwrap_or(0.0);
    let mut made: Table<u32> = Table::default();
    let mut out = Mesh::default();
    let mut to = Vec::with_capacity(m.positions.len());
    for (i, (&p, &n)) in m.positions.iter().zip(&m.normals).enumerate() {
        let k = key(p);
        let a = n.abs();
        let axis = if a.x >= a.y && a.x >= a.z { 0 } else if a.y >= a.z { 1 } else { 2 };
        let side = 2 * axis as u64 + (n[axis] < 0.0) as u64;
        let v = *made.entry(k | side << 60).or_insert_with(|| {
            let q = places[&k];
            if !m.coords.is_empty() {
                out.coords.push(coord(i));
            }
            out.positions.push(q.truncate() / q.w);
            out.normals.push(Vec3::ZERO);
            out.positions.len() as u32 - 1
        });
        out.normals[v as usize] += n * weight[i] * weight[i];
        to.push(v);
    }
    out.normals.iter_mut().for_each(|n| *n = n.normalize_or(Vec3::Z));
    for t in m.indices.chunks_exact(3) {
        let t = [0, 1, 2].map(|k| to[t[k] as usize]);
        let p = t.map(|v| out.positions[v as usize]);
        if p[0] != p[1] && p[1] != p[2] && p[2] != p[0] {
            out.indices.extend(t);
        }
    }
    out
}

/// Lighter versions of `m`, finest first; none when it is light already.
pub fn lighter(m: &Mesh) -> Vec<Lighter> {
    let mut out: Vec<Lighter> = Vec::new();
    for cell in CELLS {
        let from = out.last().map_or(m, |l| &l.mesh);
        let (lo, hi) = m.bounds();
        if from.triangle_count() < HEAVY || lo.abs().max(hi.abs()).max_element() > cell * 5e5 {
            break;
        }
        // From the whole mesh each time: the moves do not add up.
        let mesh = gather(m, cell);
        if mesh.triangle_count() * 10 < from.triangle_count() * 7 {
            out.push(Lighter { cell, mesh });
        }
    }
    out
}

/// Lighter versions of each of the `meshes`, made side by side.
pub fn all(meshes: &[Mesh]) -> Vec<Vec<Lighter>> {
    use std::sync::Mutex;
    use std::sync::atomic::{AtomicUsize, Ordering};
    let next = AtomicUsize::new(0);
    let out: Vec<Mutex<Vec<Lighter>>> = meshes.iter().map(|_| Mutex::default()).collect();
    let threads = std::thread::available_parallelism().map_or(2, |n| n.get() / 2).clamp(1, 8);
    std::thread::scope(|s| {
        for _ in 0..threads {
            s.spawn(|| {
                while let Some((m, o)) = { let i = next.fetch_add(1, Ordering::Relaxed); meshes.get(i).zip(out.get(i)) } {
                    *o.lock().unwrap() = lighter(m);
                }
            });
        }
    });
    out.into_iter().map(|o| o.into_inner().unwrap()).collect()
}

/// Which version to draw where a length of 1 m covers `scale` pixels at most: the coarsest of the `cells` (finest
/// first) whose cells stay under [`LARGEST`], 0 for the whole mesh.
pub fn choose(cells: impl Iterator<Item = f32>, scale: f32) -> usize {
    cells.take_while(|c| c * scale < LARGEST).count()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Every edge of a closed mesh, by the places of its ends, is crossed as often one way as the other.
    fn closed(m: &Mesh) -> bool {
        // The seam of a solid of revolution comes twice, to the rounding.
        let at = |i: u32| (m.positions[i as usize] * 1e6).round().as_ivec3();
        let mut edges: HashMap<_, i32> = HashMap::new();
        for t in m.indices.chunks_exact(3) {
            for (a, b) in [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])] {
                let (a, b) = (at(a), at(b));
                let first = a.to_array() < b.to_array();
                *edges.entry(if first { (a, b) } else { (b, a) }).or_default() += if a == b { 0 } else if first { 1 } else { -1 };
            }
        }
        edges.values().all(|&n| n == 0)
    }

    #[test]
    fn lighter_meshes_stay_closed_and_near() {
        let m = Mesh::torus(0.05, 0.012, 400, 120);
        assert!(closed(&m));
        let l = lighter(&m);
        assert!(l.len() >= 2);
        let mut last = m.triangle_count();
        for l in &l {
            assert!(closed(&l.mesh), "cell {}", l.cell);
            assert!(l.mesh.triangle_count() < last);
            last = l.mesh.triangle_count();
            for (p, n) in l.mesh.positions.iter().zip(&l.mesh.normals) {
                let away = (glam::Vec2::new(p.truncate().length() - 0.05, p.z).length() - 0.012).abs();
                assert!(away < 0.5 * l.cell && (n.length() - 1.0).abs() < 1e-3, "{away} for cells of {}", l.cell);
            }
        }
        assert!(lighter(&Mesh::cylinder(64)).is_empty());
    }

    /// The rounded rim of a disc does not shade its flat face.
    #[test]
    fn large_flat_faces_stay_flat() {
        let m = Mesh::lathe_soft(&[(0.0, 0.0), (0.1, 0.0), (0.1, 0.02), (0.0, 0.02)], 720, 0.001);
        let l = lighter(&m);
        assert!(!l.is_empty());
        for l in &l {
            // The faces that reach the axis are those of the flat ends.
            let mut seen = 0;
            for t in l.mesh.indices.chunks_exact(3) {
                if t.iter().any(|&i| l.mesh.positions[i as usize].truncate().length() < 1e-4) {
                    seen += 1;
                    assert!(t.iter().all(|&i| l.mesh.normals[i as usize].z.abs() > 0.9999), "cell {}", l.cell);
                }
            }
            assert!(seen > 100);
        }
    }

    #[test]
    fn the_whole_mesh_is_kept_from_near() {
        assert_eq!(choose(CELLS.into_iter(), 5000.0), 0);
        assert_eq!(choose(CELLS.into_iter(), 1500.0), 1);
        assert_eq!(choose(CELLS.into_iter(), 10.0), 3);
    }
}
