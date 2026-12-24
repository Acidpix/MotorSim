//! Bounding-volume hierarchies for the path tracer: binned surface-area heuristic (I. Wald,
//! "On fast construction of SAH-based bounding volume hierarchies", IEEE RT 2007), flattened
//! with the two children of a node stored next to each other.

use glam::Vec3;

/// Flattened node (32 bytes, the layout of the WGSL `Node`).
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, bytemuck::Pod, bytemuck::Zeroable)]
pub struct Node {
    /// Box minimum.
    pub min: [f32; 3],
    /// Internal node: index of the left child (the right one follows). Leaf: first primitive.
    pub a: u32,
    /// Box maximum.
    pub max: [f32; 3],
    /// 0 for an internal node, else the number of primitives of the leaf.
    pub count: u32,
}

/// Axis-aligned box.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Aabb {
    /// Minimum corner.
    pub min: Vec3,
    /// Maximum corner.
    pub max: Vec3,
}

impl Aabb {
    /// The empty box.
    pub const EMPTY: Aabb = Aabb { min: Vec3::splat(f32::MAX), max: Vec3::splat(f32::MIN) };

    /// Grows to contain `o`.
    pub fn union(self, o: Aabb) -> Aabb {
        Aabb { min: self.min.min(o.min), max: self.max.max(o.max) }
    }

    /// Grows to contain `p`.
    pub fn grow(self, p: Vec3) -> Aabb {
        Aabb { min: self.min.min(p), max: self.max.max(p) }
    }

    /// Half the surface area (enough for the SAH ratios); 0 when empty.
    pub fn half_area(&self) -> f32 {
        let d = self.max - self.min;
        if d.x < 0.0 { 0.0 } else { d.x * d.y + d.y * d.z + d.z * d.x }
    }

    /// Centre.
    pub fn centre(&self) -> Vec3 {
        (self.min + self.max) * 0.5
    }
}

const BINS: usize = 12;

/// Builds a BVH over `prims`. Returns the nodes (root at index 0, child and primitive indices
/// local) and the primitive order of the leaves.
pub fn build(prims: &[Aabb], max_leaf: usize) -> (Vec<Node>, Vec<u32>) {
    let n = prims.len();
    let mut order: Vec<u32> = (0..n as u32).collect();
    let mut nodes = vec![Node { min: [0.0; 3], a: 0, max: [0.0; 3], count: 0 }];
    if n == 0 {
        // A root with an inverted box: no ray enters it, so its children are never read.
        return (vec![Node { min: [1.0; 3], a: 0, max: [-1.0; 3], count: 0 }], order);
    }
    let centres: Vec<Vec3> = prims.iter().map(|b| b.centre()).collect();
    let mut stack = vec![(0usize, 0usize, n)];
    while let Some((ni, s, e)) = stack.pop() {
        let mut bb = Aabb::EMPTY;
        let mut cb = Aabb::EMPTY;
        for &i in &order[s..e] {
            bb = bb.union(prims[i as usize]);
            cb = cb.grow(centres[i as usize]);
        }
        nodes[ni].min = bb.min.to_array();
        nodes[ni].max = bb.max.to_array();
        let count = e - s;
        let make_leaf = |nodes: &mut Vec<Node>| {
            nodes[ni].a = s as u32;
            nodes[ni].count = count as u32;
        };
        if count <= max_leaf {
            make_leaf(&mut nodes);
            continue;
        }
        let ext = cb.max - cb.min;
        let axis = if ext.x >= ext.y && ext.x >= ext.z { 0 } else if ext.y >= ext.z { 1 } else { 2 };
        let (lo, span) = (cb.min[axis], ext[axis]);
        let mid = if span <= 1e-12 {
            // All centres coincide: split the range in two.
            s + count / 2
        } else {
            let bin_of = |i: u32| (((centres[i as usize][axis] - lo) / span * BINS as f32) as usize).min(BINS - 1);
            let mut bins = [(0usize, Aabb::EMPTY); BINS];
            for &i in &order[s..e] {
                let b = &mut bins[bin_of(i)];
                b.0 += 1;
                b.1 = b.1.union(prims[i as usize]);
            }
            // Sweep: cost of splitting after bin k.
            let mut right = [(0usize, 0.0f32); BINS];
            let (mut rc, mut rb) = (0usize, Aabb::EMPTY);
            for k in (1..BINS).rev() {
                rc += bins[k].0;
                rb = rb.union(bins[k].1);
                right[k] = (rc, rb.half_area());
            }
            let (mut best, mut best_k) = (f32::MAX, 0usize);
            let (mut lc, mut lb) = (0usize, Aabb::EMPTY);
            for k in 0..BINS - 1 {
                lc += bins[k].0;
                lb = lb.union(bins[k].1);
                let (rcount, rarea) = right[k + 1];
                if lc == 0 || rcount == 0 {
                    continue;
                }
                let cost = lb.half_area() * lc as f32 + rarea * rcount as f32;
                if cost < best {
                    best = cost;
                    best_k = k;
                }
            }
            let leaf_cost = bb.half_area() * count as f32;
            if best >= leaf_cost && count <= 4 * max_leaf {
                make_leaf(&mut nodes);
                continue;
            }
            if best == f32::MAX {
                s + count / 2
            } else {
                let slice = &mut order[s..e];
                let mut l = 0;
                for r in 0..slice.len() {
                    if bin_of(slice[r]) <= best_k {
                        slice.swap(l, r);
                        l += 1;
                    }
                }
                s + l
            }
        };
        let mid = if mid <= s || mid >= e { s + count / 2 } else { mid };
        let left = nodes.len();
        nodes.push(Node { min: [0.0; 3], a: 0, max: [0.0; 3], count: 0 });
        nodes.push(Node { min: [0.0; 3], a: 0, max: [0.0; 3], count: 0 });
        nodes[ni].a = left as u32;
        nodes[ni].count = 0;
        stack.push((left, s, mid));
        stack.push((left + 1, mid, e));
    }
    (nodes, order)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tri_box(i: usize) -> Aabb {
        let p = Vec3::new((i % 17) as f32, (i / 17 % 13) as f32, (i / 221) as f32);
        Aabb { min: p, max: p + Vec3::splat(0.5) }
    }

    /// Every primitive is in exactly one leaf, and every node box contains its children.
    fn check(nodes: &[Node], order: &[u32], prims: &[Aabb]) {
        let mut seen = vec![0; prims.len()];
        let mut stack = vec![0usize];
        while let Some(i) = stack.pop() {
            let n = nodes[i];
            let inside = |b: Aabb| (0..3).all(|k| b.min[k] >= n.min[k] - 1e-6 && b.max[k] <= n.max[k] + 1e-6);
            if n.count == 0 {
                for c in [n.a as usize, n.a as usize + 1] {
                    let cn = nodes[c];
                    if cn.min[0] <= cn.max[0] {
                        assert!(inside(Aabb { min: Vec3::from(cn.min), max: Vec3::from(cn.max) }));
                    }
                    stack.push(c);
                }
            } else {
                for &p in &order[n.a as usize..(n.a + n.count) as usize] {
                    assert!(inside(prims[p as usize]));
                    seen[p as usize] += 1;
                }
            }
        }
        assert!(seen.iter().all(|&s| s == 1));
    }

    #[test]
    fn every_primitive_lands_in_one_leaf() {
        for n in [1, 2, 3, 7, 100, 5000] {
            let prims: Vec<Aabb> = (0..n).map(tri_box).collect();
            let (nodes, order) = build(&prims, 4);
            check(&nodes, &order, &prims);
        }
        // Coincident centres.
        let prims = vec![Aabb { min: Vec3::ZERO, max: Vec3::ONE }; 50];
        let (nodes, order) = build(&prims, 4);
        check(&nodes, &order, &prims);
    }

    #[test]
    fn empty_input_gives_a_tree_no_ray_enters() {
        let (nodes, order) = build(&[], 4);
        assert!(order.is_empty());
        assert!(nodes.len() == 1 && nodes[0].min[0] > nodes[0].max[0]);
    }
}
