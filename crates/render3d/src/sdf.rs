//! Smooth solids from signed distance fields: rounded primitives joined by smooth unions (cast and
//! welded parts have no sharp inner corners), meshed by dual contouring (T. Ju et al., "Dual
//! contouring of Hermite data", SIGGRAPH 2002): the vertex of a cell stands where the tangent
//! planes of the surface meet, so machined edges come out straight and sharp. Normals are those of
//! the solid, one per face along an edge, so shading does not show the grid.

use crate::mesh::Mesh;
use glam::{Mat4, Vec2, Vec3, Vec4};
use std::sync::Arc;

/// A primitive, in metres.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Prim {
    /// Cone frustum with flat ends from `a` (radius `ra`) to `b` (radius `rb`).
    Cone {
        /// First end.
        a: Vec3,
        /// Second end.
        b: Vec3,
        /// Radius at `a`.
        ra: f32,
        /// Radius at `b`.
        rb: f32,
    },
    /// Disc from `a` to `b` whose edges are rounded to `round`.
    Disc {
        /// Centre of a face.
        a: Vec3,
        /// Centre of the other.
        b: Vec3,
        /// Radius.
        r: f32,
        /// Edge radius.
        round: f32,
    },
    /// Capsule-like cone with spherical ends (`ra` at `a`, `rb` at `b`).
    Round {
        /// First centre.
        a: Vec3,
        /// Second centre.
        b: Vec3,
        /// Radius at `a`.
        ra: f32,
        /// Radius at `b`.
        rb: f32,
    },
    /// Box with rounded edges: world → local transform, half extents (rounding included), edge radius.
    Slab {
        /// World to local.
        inv: Mat4,
        /// Half extents.
        half: Vec3,
        /// Edge radius.
        round: f32,
    },
    /// Combustion chamber under a pent roof: cylinder of radius `r` about z above z = `z0`, below
    /// the two planes `z = slopes[0] (r0 + x)` and `z = slopes[1] (r0 − x)`, all offset outwards by `grow`.
    Roof {
        /// World to local (deck at z = 0).
        inv: Mat4,
        /// Cylinder radius.
        r: f32,
        /// Slopes of the faces on the −x and +x sides.
        slopes: [f32; 2],
        /// Half width at which the roof meets the deck.
        r0: f32,
        /// Lower end.
        z0: f32,
        /// Offset of every face.
        grow: f32,
    },
    /// Duct whose section, a rectangle with rounded corners across local z, goes smoothly from one to another.
    Loft {
        /// World to local: the first section at z = 0.
        inv: Mat4,
        /// Length.
        len: f32,
        /// Half widths along x and y and corner radius of the two sections.
        ends: [[f32; 3]; 2],
    },
}

impl Prim {
    /// The same primitive in the axes that the rigid transform `m` takes it to.
    pub fn moved(&self, m: Mat4) -> Prim {
        let (at, back) = (|p: Vec3| m.transform_point3(p), m.inverse());
        match *self {
            Prim::Cone { a, b, ra, rb } => Prim::Cone { a: at(a), b: at(b), ra, rb },
            Prim::Disc { a, b, r, round } => Prim::Disc { a: at(a), b: at(b), r, round },
            Prim::Round { a, b, ra, rb } => Prim::Round { a: at(a), b: at(b), ra, rb },
            Prim::Slab { inv, half, round } => Prim::Slab { inv: inv * back, half, round },
            Prim::Roof { inv, r, slopes, r0, z0, grow } => Prim::Roof { inv: inv * back, r, slopes, r0, z0, grow },
            Prim::Loft { inv, len, ends } => Prim::Loft { inv: inv * back, len, ends },
        }
    }

    /// Signed distance (exact or a close lower bound), negative inside.
    pub fn distance(&self, p: Vec3) -> f32 {
        match *self {
            Prim::Cone { a, b, ra, rb } => {
                // Capped cone (I. Quilez, "Distance functions": sdCappedCone, arbitrary axis).
                let rba = rb - ra;
                let baba = (b - a).length_squared().max(1e-12);
                let papa = (p - a).length_squared();
                let paba = (p - a).dot(b - a) / baba;
                let x = (papa - paba * paba * baba).max(0.0).sqrt();
                let cax = (x - if paba < 0.5 { ra } else { rb }).max(0.0);
                let cay = (paba - 0.5).abs() - 0.5;
                let k = rba * rba + baba;
                let f = ((rba * (x - ra) + paba * baba) / k).clamp(0.0, 1.0);
                let cbx = x - ra - f * rba;
                let cby = paba - f;
                let s = if cbx < 0.0 && cay < 0.0 { -1.0 } else { 1.0 };
                s * (cax * cax + cay * cay * baba).min(cbx * cbx + cby * cby * baba).sqrt()
            }
            Prim::Disc { a, b, r, round } => {
                let e = b - a;
                let l = e.length().max(1e-9);
                let t = (p - a).dot(e) / l;
                let q = glam::Vec2::new((p - a - e * (t / l)).length() - r, (t - 0.5 * l).abs() - 0.5 * l) + round;
                q.max(glam::Vec2::ZERO).length() + q.max_element().min(0.0) - round
            }
            Prim::Round { a, b, ra, rb } => {
                let ba = b - a;
                let t = ((p - a).dot(ba) / ba.length_squared().max(1e-12)).clamp(0.0, 1.0);
                (p - a - ba * t).length() - (ra + (rb - ra) * t)
            }
            Prim::Slab { inv, half, round } => {
                let q = inv.transform_point3(p).abs() - half + Vec3::splat(round);
                q.max(Vec3::ZERO).length() + q.max_element().min(0.0) - round
            }
            Prim::Roof { inv, r, slopes, r0, z0, grow } => {
                let q = inv.transform_point3(p);
                let face = |slope: f32, x: f32| (q.z - slope * (r0 + x)) / (1.0 + slope * slope).sqrt();
                (q.truncate().length() - r).max(face(slopes[0], q.x)).max(face(slopes[1], -q.x)).max(z0 - q.z) - grow
            }
            Prim::Loft { inv, len, ends: [a, b] } => {
                let q = inv.transform_point3(p);
                let t = (q.z / len).clamp(0.0, 1.0);
                let t = t * t * (3.0 - 2.0 * t);
                let [x, y, round] = std::array::from_fn(|i| a[i] + (b[i] - a[i]) * t);
                let e = q.truncate().abs() - glam::Vec2::new(x, y) + round;
                let side = e.max(glam::Vec2::ZERO).length() + e.max_element().min(0.0) - round;
                // Steepest at the middle: 1.5 times the mean slope.
                let slope = 1.5 * (b[0] - a[0]).abs().max((b[1] - a[1]).abs()) / len;
                (side / (1.0 + slope * slope).sqrt()).max(-q.z).max(q.z - len)
            }
        }
    }

    /// Bounds `(min, max)`.
    pub fn bounds(&self) -> (Vec3, Vec3) {
        match *self {
            Prim::Cone { a, b, ra, rb } | Prim::Round { a, b, ra, rb } => ((a - Vec3::splat(ra)).min(b - Vec3::splat(rb)), (a + Vec3::splat(ra)).max(b + Vec3::splat(rb))),
            Prim::Disc { a, b, r, .. } => (a.min(b) - r, a.max(b) + r),
            Prim::Slab { inv, half, .. } => {
                let m = inv.inverse();
                let c = m.transform_point3(Vec3::ZERO);
                let e = m.x_axis.truncate().abs() * half.x + m.y_axis.truncate().abs() * half.y + m.z_axis.truncate().abs() * half.z;
                (c - e, c + e)
            }
            Prim::Roof { inv, r, slopes, r0, z0, grow } => {
                let m = inv.inverse();
                let k = r + 2.0 * r0 * slopes[0].min(slopes[1]).abs() + z0.abs() + grow;
                let c = m.transform_point3(Vec3::ZERO);
                (c - Vec3::splat(k), c + Vec3::splat(k))
            }
            Prim::Loft { inv, len, ends: [a, b] } => {
                let m = inv.inverse();
                let (x, y) = (a[0].max(b[0]), a[1].max(b[1]));
                (0..8).map(|i| m.transform_point3(Vec3::new(if i & 1 == 0 { -x } else { x }, if i & 2 == 0 { -y } else { y }, if i & 4 == 0 { 0.0 } else { len }))).fold((Vec3::MAX, Vec3::MIN), |(l, h), p| (l.min(p), h.max(p)))
            }
        }
    }
}

/// Solid of an outline drawn in the (y, z) plane, between two planes across x, and on the inner side of other planes.
#[derive(Debug, Clone, PartialEq)]
pub struct Prism {
    /// From the axes of the solid to those of the outline.
    pub to: Mat4,
    /// Closed outline, counter-clockwise (not necessarily convex).
    pub outline: Arc<[Vec2]>,
    /// Ends along x.
    pub x: [f32; 2],
    /// Planes `n·p + w ≤ 0` parallel to x (axes of the outline).
    pub clips: Vec<Vec4>,
}

/// Signed distance to a closed outline, negative inside (I. Quilez, "2D distance functions": sdPolygon).
pub(crate) fn outline_distance(l: &[Vec2], p: Vec2) -> f32 {
    let (mut d, mut s) = (f32::MAX, 1.0f32);
    for i in 0..l.len() {
        let (a, b) = (l[i], l[(i + l.len() - 1) % l.len()]);
        let (e, w) = (b - a, p - a);
        d = d.min((w - e * (w.dot(e) / e.length_squared().max(1e-14)).clamp(0.0, 1.0)).length_squared());
        let c = [p.y >= a.y, p.y < b.y, e.x * w.y > e.y * w.x];
        if c == [true; 3] || c == [false; 3] { s = -s }
    }
    s * d.sqrt()
}

impl Prism {
    /// Signed distance or a lower bound, negative inside.
    pub fn distance(&self, p: Vec3) -> f32 {
        let q = self.to.transform_point3(p);
        let d = self.clips.iter().map(|c| c.dot(q.extend(1.0))).fold((self.x[0] - q.x).max(q.x - self.x[1]), f32::max);
        d.max(outline_distance(&self.outline, Vec2::new(q.y, q.z)))
    }

    /// Bounds `(min, max)`.
    pub fn bounds(&self) -> (Vec3, Vec3) {
        // What the planes leave of the outline (Sutherland and Hodgman 1974).
        let mut l = self.outline.to_vec();
        for c in &self.clips {
            let side = |p: Vec2| c.y * p.x + c.z * p.y + c.w;
            l = (0..l.len()).flat_map(|i| {
                let (a, b) = (l[i], l[(i + 1) % l.len()]);
                let (u, v) = (side(a), side(b));
                let cross = ((u < 0.0) != (v < 0.0)).then(|| a.lerp(b, u / (u - v)));
                (u <= 0.0).then_some(a).into_iter().chain(cross)
            }).collect();
        }
        let back = self.to.inverse();
        l.iter().flat_map(|p| self.x.map(|x| back.transform_point3(Vec3::new(x, p.x, p.y)))).fold((Vec3::MAX, Vec3::MIN), |(l, h), p| (l.min(p), h.max(p)))
    }

    /// The same prism in the axes that `m` takes it to.
    pub fn moved(&self, m: Mat4) -> Prism {
        Prism { to: self.to * m.inverse(), ..self.clone() }
    }
}

/// Primitives joined with fillets of about `blend` metres, then hollowed by `cut`.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Solid {
    /// Joined primitives.
    pub add: Vec<Prim>,
    /// Prisms joined to them with the same fillets.
    pub prisms: Vec<Prism>,
    /// Bent tubes, joined with the same fillets to one another and to the primitives.
    pub branches: Vec<Branch>,
    /// Places where the solid must have exactly the section of its primitives, because a pipe goes
    /// on from there: centre, outward unit normal, radius. The fillets vanish towards them.
    pub mouths: Vec<(Vec3, Vec3, f32)>,
    /// Removed primitives (sharp edges).
    pub cut: Vec<Prim>,
    /// Removed prisms (sharp edges).
    pub pockets: Vec<Prism>,
    /// Removed first, leaving an edge rounded over about this many metres.
    pub eased: Vec<(Prim, f32)>,
    /// Removed cavities, each of primitives joined with fillets (ports).
    pub hollow: Vec<Cavity>,
    /// Joined after the removal (bosses inside a cavity).
    pub then: Vec<Prim>,
    /// Joined after that without any fillet: faces in the same plane stay flat.
    pub plain: Vec<Prim>,
    /// Removed last (bores through the bosses).
    pub last: Vec<Prim>,
    /// Closed cavities of the casting (coolant).
    pub jacket: Option<Jacket>,
    /// Removed after everything else, into those cavities too (holes of the coolant).
    pub drill: Vec<Prim>,
    /// Fillet size, m.
    pub blend: f32,
    /// Where the solid is, when its removals leave much less than its primitives.
    pub within: Option<(Vec3, Vec3)>,
}

/// Cavities that leave a wall of even thickness around everything else: outside, bores, ports. Where the solid is too
/// thin for two walls there is none.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Jacket {
    /// Where they may be.
    pub within: Prim,
    /// Thickness of the walls, m.
    pub wall: f32,
    /// Fillet size, m.
    pub blend: f32,
}

/// A tube of successive primitives, cut square at its mouth.
#[derive(Debug, Clone, PartialEq)]
pub struct Branch {
    /// Primitives along the tube.
    pub parts: Vec<Prim>,
    /// Centre of the mouth and its outward unit normal.
    pub mouth: (Vec3, Vec3),
}

impl Branch {
    fn distance(&self, p: Vec3) -> f32 {
        self.parts.iter().map(|q| q.distance(p)).fold(f32::MAX, f32::min).max((p - self.mouth.0).dot(self.mouth.1))
    }
}

/// A cavity of primitives joined with fillets of about `blend` metres.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Cavity {
    /// Joined primitives.
    pub parts: Vec<Prim>,
    /// Fillet size, m.
    pub blend: f32,
    /// Rings that the cavity ends in.
    pub throats: Vec<Throat>,
}

/// Round end of a cavity: exactly the bore of a ring set in the solid, then a rounded widening above the ring. Beside it
/// the cavity stays above the ring.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Throat {
    /// Centre of the foot of the ring and unit axis, into the cavity.
    pub foot: Vec3,
    pub axis: Vec3,
    /// Radius of the bore.
    pub r: f32,
    /// Height of the ring.
    pub ring: f32,
    /// Height of the widening.
    pub flare: f32,
    /// Up: the floor of the cavity leaves the lowest side of the widening level, then goes down gently.
    pub up: Vec3,
}

impl Cavity {
    /// Signed distance, negative inside.
    pub fn distance(&self, p: Vec3) -> f32 {
        let free = self.parts.iter().fold(f32::MAX, |d, q| if d == f32::MAX { q.distance(p) } else { smin(d, q.distance(p), self.blend) });
        let (mut room, mut bores) = (f32::MAX, f32::MAX);
        for t in &self.throats {
            let v = p - t.foot;
            let h = v.dot(t.axis);
            let bore = (v - t.axis * h).length() - t.r;
            let top = t.ring + t.flare;
            let low = t.foot + t.axis * top - (t.up - t.axis * t.up.dot(t.axis)).normalize_or_zero() * t.r;
            let far = (bore - 0.4 * t.r).max(0.0);
            let floor = (low - p).dot(t.up) - 0.4 * far * far / (far + t.r);
            room = room.min(smin(bore, (top - h).max(floor), t.flare));
            // Through the foot, for the cavity to open there.
            bores = bores.min(bore.max(h - top).max(-0.0045 - h));
        }
        if self.throats.is_empty() { free } else { (-smin(-free, -room, 0.5 * self.blend)).min(bores) }
    }
}

/// Polynomial smooth minimum (I. Quilez, "Smooth minimum", quadratic form).
fn smin(a: f32, b: f32, k: f32) -> f32 {
    if k <= 0.0 {
        return a.min(b);
    }
    let h = (k - (a - b).abs()).max(0.0) / k;
    a.min(b) - h * h * k * 0.25
}

/// Runs `work` on each item, on several threads when there are more than a few (`count`, about), and returns the results
/// in the order of the items.
fn in_order<I: Send, R: Send>(items: impl Iterator<Item = I> + Send, count: usize, work: impl Fn(I) -> R + Sync) -> Vec<R> {
    // Half of the threads of the machine: the others belong to the simulation.
    let threads = std::thread::available_parallelism().map_or(1, |n| n.get() / 2).min(count / 2);
    if threads < 2 {
        return items.map(work).collect();
    }
    let items = std::sync::Mutex::new(items.enumerate());
    let mut done: Vec<(usize, R)> = std::thread::scope(|s| {
        let run = || {
            let mut mine = Vec::new();
            loop {
                // Released before the work.
                let Some((i, item)) = items.lock().ok().and_then(|mut n| n.next()) else { return mine };
                mine.push((i, work(item)));
            }
        };
        let others: Vec<_> = (1..threads).map(|_| s.spawn(run)).collect();
        let mut done = run();
        for t in others {
            done.extend(t.join().unwrap_or_else(|e| std::panic::resume_unwind(e)));
        }
        done
    });
    done.sort_unstable_by_key(|d| d.0);
    done.into_iter().map(|d| d.1).collect()
}

impl Solid {
    /// Signed distance, negative inside.
    pub fn distance(&self, p: Vec3) -> f32 {
        let mut d = f32::MAX;
        let blend = self.fillet(p);
        for e in self.add.iter().map(|q| q.distance(p)).chain(self.prisms.iter().map(|b| b.distance(p))).chain(self.branches.iter().map(|b| b.distance(p))) {
            d = if d == f32::MAX { e } else { smin(d, e, blend) };
        }
        for (q, k) in &self.eased {
            d = -smin(-d, q.distance(p), *k);
        }
        for q in &self.cut {
            d = d.max(-q.distance(p));
        }
        for q in &self.pockets {
            d = d.max(-q.distance(p));
        }
        for q in &self.hollow {
            d = d.max(-q.distance(p));
        }
        for q in &self.then {
            d = smin(d, q.distance(p), 0.5 * self.blend);
        }
        for q in &self.plain {
            d = d.min(q.distance(p));
        }
        for q in &self.last {
            d = d.max(-q.distance(p));
        }
        if let Some(j) = &self.jacket {
            d = d.max(smin(-j.within.distance(p), -d - j.wall, j.blend));
        }
        for q in &self.drill {
            d = d.max(-q.distance(p));
        }
        d
    }

    /// Fillet size at `p`: grows from nothing at the mouths to its full value.
    fn fillet(&self, p: Vec3) -> f32 {
        let mut f = 1.0f32;
        for &(o, n, r) in &self.mouths {
            let v = p - o;
            let deep = -v.dot(n);
            let side = (v + n * deep).length();
            // Behind the mouth, or beside it.
            let t = (deep / (1.2 * self.blend + 0.4 * r)).max((side - 1.5 * r) / r).clamp(0.0, 1.0);
            f = f.min(t * t * (3.0 - 2.0 * t));
        }
        self.blend * f
    }

    /// The primitives that shape the solid within `r` of `p`: the others are farther than the
    /// nearest one by more than the fillet and twice the radius.
    fn near(&self, p: Vec3, r: f32) -> Solid {
        let d: Vec<f32> = self.add.iter().map(|q| q.distance(p)).collect();
        let b: Vec<f32> = self.branches.iter().map(|q| q.distance(p)).collect();
        let limit = d.iter().chain(&b).copied().fold(f32::MAX, f32::min) + self.blend + 2.0 * r;
        // What a removal shapes: its own surface, and the wall that a jacket leaves around it.
        let jacket = self.jacket.filter(|j| j.within.distance(p) <= 2.0 * r + j.blend);
        let removed = 2.0 * r + jacket.map_or(0.0, |j| j.wall + j.blend);
        Solid {
            jacket,
            add: self.add.iter().zip(&d).filter(|x| *x.1 <= limit).map(|x| *x.0).collect(),
            prisms: self.prisms.iter().filter(|q| q.distance(p) <= limit).cloned().collect(),
            pockets: self.pockets.iter().filter(|q| q.distance(p) <= removed).cloned().collect(),
            eased: self.eased.iter().filter(|q| q.0.distance(p) <= removed + q.1).copied().collect(),
            within: None,
            branches: self.branches.iter().zip(&b).filter(|x| *x.1 <= limit).map(|x| x.0.clone()).collect(),
            mouths: self.mouths.clone(),
            // A removal farther than `r` outside leaves the neighbourhood alone.
            cut: self.cut.iter().filter(|q| q.distance(p) <= removed).copied().collect(),
            hollow: self
                .hollow
                .iter()
                .filter(|q| q.distance(p) <= removed)
                .map(|q| {
                    let d: Vec<f32> = q.parts.iter().map(|q| q.distance(p)).collect();
                    let limit = d.iter().copied().fold(f32::MAX, f32::min) + 2.0 * q.blend + removed;
                    Cavity { parts: q.parts.iter().zip(&d).filter(|x| *x.1 <= limit).map(|x| *x.0).collect(), blend: q.blend, throats: q.throats.clone() }
                })
                .collect(),
            then: self.then.iter().filter(|q| q.distance(p) <= limit.max(0.0) + self.blend + 2.0 * r).copied().collect(),
            plain: self.plain.iter().filter(|q| q.distance(p) <= limit.max(0.0) + self.blend + 2.0 * r).copied().collect(),
            last: self.last.iter().filter(|q| q.distance(p) <= removed).copied().collect(),
            drill: self.drill.iter().filter(|q| q.distance(p) <= removed).copied().collect(),
            blend: self.blend,
        }
    }

    fn gradient(&self, p: Vec3, e: f32) -> Vec3 {
        // Tetrahedral differences: four evaluations.
        let k = [Vec3::new(1.0, -1.0, -1.0), Vec3::new(-1.0, -1.0, 1.0), Vec3::new(-1.0, 1.0, -1.0), Vec3::new(1.0, 1.0, 1.0)];
        k.iter().map(|&k| k * self.distance(p + k * e)).sum::<Vec3>() / (4.0 * e)
    }

    /// Meshes the zero level with cells of about `cell` metres (coarser if the grid would exceed
    /// nine million points). Triangles lying on one of the `open` discs (centre, outward unit
    /// normal, radius) are left out: that is where pipes connect.
    pub fn mesh(&self, cell: f32, open: &[(Vec3, Vec3, f32)]) -> Mesh {
        let mut out = Mesh::default();
        if self.add.is_empty() && self.prisms.is_empty() && self.branches.is_empty() {
            return out;
        }
        let (mut lo, mut hi) = (Vec3::splat(f32::MAX), Vec3::splat(f32::MIN));
        for q in self.add.iter().chain(&self.then).chain(&self.plain).chain(self.branches.iter().flat_map(|b| &b.parts)) {
            let (a, b) = q.bounds();
            lo = lo.min(a);
            hi = hi.max(b);
        }
        for q in &self.prisms {
            let (a, b) = q.bounds();
            lo = lo.min(a);
            hi = hi.max(b);
        }
        if let Some((a, b)) = self.within {
            lo = lo.max(a);
            hi = hi.min(b);
        }
        let ext = hi - lo;
        if !ext.is_finite() {
            return out;
        }
        let h = cell.max((ext.x * ext.y * ext.z / 9.0e6).cbrt()).max(1e-4);
        // Offset by an irrational fraction so flat faces do not fall on grid points.
        let lo = lo - Vec3::splat(2.37 * h) - Vec3::splat(self.blend * 0.25);
        let n = ((hi + Vec3::splat(2.0 * h + self.blend * 0.25) - lo) / h).ceil().as_uvec3() + glam::UVec3::ONE;
        let (nx, ny, nz) = (n.x as usize, n.y as usize, n.z as usize);
        let at = |x: usize, y: usize, z: usize| x + nx * (y + ny * z);
        let pos = |x: usize, y: usize, z: usize| lo + Vec3::new(x as f32, y as f32, z as f32) * h;
        // Slices of the grid one block thick, shared out between threads: each writes its own part, joined in order.
        const B: usize = 6;
        let blocks = [nx.div_ceil(B), ny.div_ceil(B)];
        // Blocks far from the surface get the distance of their centre; the others keep the primitives that shape
        // them.
        let mut f = vec![f32::MAX; nx * ny * nz];
        let near: Vec<Option<Solid>> = in_order(f.chunks_mut(nx * ny * B).enumerate(), nz.div_ceil(B), |(slice, f)| {
            let bz = slice * B;
            let mut kept = Vec::with_capacity(blocks[0] * blocks[1]);
            for by in (0..ny).step_by(B) {
                for bx in (0..nx).step_by(B) {
                    let c = lo + (Vec3::new(bx as f32, by as f32, bz as f32) + Vec3::splat((B - 1) as f32 * 0.5)) * h;
                    let reach = 1.3 * h * (B + 1) as f32 * 0.5 * 3f32.sqrt();
                    let near = self.near(c, reach);
                    let dc = near.distance(c);
                    let far = dc.abs() > reach;
                    for z in bz..(bz + B).min(nz) {
                        for y in by..(by + B).min(ny) {
                            for x in bx..(bx + B).min(nx) {
                                f[at(x, y, z - bz)] = if far { dc } else { near.distance(pos(x, y, z)) };
                            }
                        }
                    }
                    kept.push((!far).then_some(near));
                }
            }
            kept
        })
        .into_iter()
        .flatten()
        .collect();
        // The vertex of a cell, its normal, and the normals met there if the cell holds an edge of the solid.
        let place = |x: usize, y: usize, z: usize, facets: &mut Vec<Vec3>| -> Option<(Vec3, Vec3)> {
            let mut c = [0.0f32; 8];
            let mut inside = 0;
            for (k, v) in c.iter_mut().enumerate() {
                *v = f[at(x + (k & 1), y + (k >> 1 & 1), z + (k >> 2 & 1))];
                inside += (*v < 0.0) as u32;
            }
            if inside == 0 || inside == 8 {
                return None;
            }
            let cell_lo = pos(x, y, z);
            // Those of the block hold all that shape the cell, well inside its reach.
            let block = near[x / B + blocks[0] * (y / B + blocks[1] * (z / B))].as_ref().unwrap_or(self);
            let local = block.near(cell_lo + Vec3::splat(0.5 * h), 1.5 * h);
            let corner = |k: usize| cell_lo + Vec3::new((k & 1) as f32, (k >> 1 & 1) as f32, (k >> 2 & 1) as f32) * h;
            // Crossings of the edges of the cell, with the normals there.
            let mut hits = [(Vec3::ZERO, Vec3::ZERO); 12];
            let mut m = 0;
            for a in 0..8usize {
                for bit in [1usize, 2, 4] {
                    let b = a | bit;
                    if a & bit == 0 && (c[a] < 0.0) != (c[b] < 0.0) {
                        let (pa, pb) = (corner(a), corner(b));
                        let (mut t0, mut t1, mut f0, mut f1) = (0.0f32, 1.0f32, c[a], c[b]);
                        let mut t = f0 / (f0 - f1);
                        for _ in 0..3 {
                            let v = local.distance(pa.lerp(pb, t));
                            if v.abs() < 1e-3 * h {
                                break;
                            }
                            if (v < 0.0) == (f0 < 0.0) { (t0, f0) = (t, v) } else { (t1, f1) = (t, v) }
                            t = t0 + (t1 - t0) * f0 / (f0 - f1);
                        }
                        let p = pa.lerp(pb, t);
                        hits[m] = (p, local.gradient(p, 0.02 * h).normalize_or_zero());
                        m += 1;
                    }
                }
            }
            let hits = &hits[..m];
            let mean = hits.iter().map(|q| q.0).sum::<Vec3>() / m as f32;
            let edge = hits.iter().any(|a| hits.iter().any(|b| a.1.dot(b.1) < 0.8));
            // Least squares of the distances to the tangent planes, drawn a little to the
            // mean of the crossings where the planes leave a direction free.
            let w = 0.02 * m as f32;
            let (mut q, mut r) = (glam::Mat3::from_diagonal(Vec3::splat(w)), Vec3::ZERO);
            for &(p, n) in hits {
                q += glam::Mat3::from_cols(n * n.x, n * n.y, n * n.z);
                r += n * n.dot(p - mean);
            }
            let mut p = (mean + q.inverse() * r).clamp(cell_lo, cell_lo + Vec3::splat(h));
            if !edge {
                let g = local.gradient(p, 0.05 * h);
                p = (p - g * (local.distance(p) / g.length_squared().max(0.25))).clamp(cell_lo - Vec3::splat(0.2 * h), cell_lo + Vec3::splat(1.2 * h));
            }
            if edge {
                facets.extend(hits.iter().map(|q| q.1));
            }
            Some((p, local.gradient(p, 0.25 * h)))
        };
        type Slice = (Vec<(usize, Vec3, Vec3, u32)>, Vec<Vec3>);
        let slices: Vec<Slice> = in_order((0..nz - 1).step_by(B), nz.div_ceil(B), |bz| {
            let (mut vertices, mut facets) = (Vec::new(), Vec::new());
            for z in bz..(bz + B).min(nz - 1) {
                for y in 0..ny - 1 {
                    for x in 0..nx - 1 {
                        let before = facets.len();
                        if let Some((p, n)) = place(x, y, z, &mut facets) {
                            vertices.push((at(x, y, z), p, n, (facets.len() - before) as u32));
                        }
                    }
                }
            }
            (vertices, facets)
        });
        let mut vid = vec![u32::MAX; nx * ny * nz];
        // Normals met in the cells that hold an edge of the solid: `(first, count)` per vertex.
        let mut sharp: Vec<(u32, u32)> = Vec::new();
        let mut facets: Vec<Vec3> = Vec::new();
        for (vertices, met) in slices {
            let mut first = facets.len() as u32;
            for (i, p, n, count) in vertices {
                vid[i] = out.vertex(p, n);
                sharp.push((first, count));
                first += count;
            }
            facets.extend(met);
        }
        let closed = |out: &mut Mesh, q: [u32; 4]| {
            let p = q.map(|i| out.positions[i as usize]);
            let c = (p[0] + p[1] + p[2] + p[3]) * 0.25;
            let on_port = open.iter().any(|&(o, n, r)| {
                let v = c - o;
                let axial = v.dot(n);
                axial.abs() < 0.6 * h && (v - n * axial).length() < r
            });
            if on_port {
                return;
            }
            // Along an edge of the solid every face has its own normals.
            let face = (p[2] - p[0]).cross(p[3] - p[1]).normalize_or_zero();
            let q = q.map(|i| {
                let (first, count) = sharp[i as usize];
                if count == 0 {
                    return i;
                }
                let n = facets[first as usize..(first + count) as usize].iter().filter(|n| n.dot(face) > 0.6).sum::<Vec3>();
                out.vertex(out.positions[i as usize], if n == Vec3::ZERO { face } else { n })
            });
            // Split along the diagonal that bends the least.
            let bend = |a: usize, b: usize, c: usize, d: usize| (p[b] - p[a]).cross(p[c] - p[a]).normalize_or_zero().dot((p[c] - p[a]).cross(p[d] - p[a]).normalize_or_zero());
            if bend(0, 1, 2, 3) + 1e-3 >= bend(1, 2, 3, 0) {
                out.quad(q[0], q[1], q[2], q[3]);
            } else {
                out.quad(q[1], q[2], q[3], q[0]);
            }
        };
        for z in 1..nz - 1 {
            for y in 1..ny - 1 {
                for x in 1..nx - 1 {
                    let i = at(x, y, z);
                    let s = f[i] < 0.0;
                    for (axis, j) in [(0, at(x + 1, y, z)), (1, at(x, y + 1, z)), (2, at(x, y, z + 1))] {
                        if (f[j] < 0.0) == s {
                            continue;
                        }
                        // The four cells around the edge, counter-clockwise seen from its + end.
                        let q = match axis {
                            0 => [vid[at(x, y - 1, z - 1)], vid[at(x, y, z - 1)], vid[i], vid[at(x, y - 1, z)]],
                            1 => [vid[at(x - 1, y, z - 1)], vid[at(x - 1, y, z)], vid[i], vid[at(x, y, z - 1)]],
                            _ => [vid[at(x - 1, y - 1, z)], vid[at(x, y - 1, z)], vid[i], vid[at(x - 1, y, z)]],
                        };
                        if q.contains(&u32::MAX) {
                            continue;
                        }
                        closed(&mut out, if s { q } else { [q[3], q[2], q[1], q[0]] });
                    }
                }
            }
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn volume(m: &Mesh) -> f32 {
        m.indices.chunks(3).map(|t| m.positions[t[0] as usize].dot(m.positions[t[1] as usize].cross(m.positions[t[2] as usize])) / 6.0).sum()
    }

    #[test]
    fn meshes_have_the_volume_of_the_solid() {
        let pi = std::f32::consts::PI;
        let ball = Prim::Round { a: Vec3::ZERO, b: Vec3::X * 1e-6, ra: 0.05, rb: 0.05 };
        let cyl = Prim::Cone { a: Vec3::ZERO, b: Vec3::new(0.06, 0.06, 0.0), ra: 0.03, rb: 0.03 };
        let cone = Prim::Cone { a: Vec3::ZERO, b: Vec3::new(0.0, 0.0, 0.1), ra: 0.05, rb: 0.02 };
        for (p, v) in [
            (ball, 4.0 / 3.0 * pi * 0.05f32.powi(3)),
            (cyl, pi * 0.03f32.powi(2) * 0.06 * 2f32.sqrt()),
            (cone, pi * 0.1 / 3.0 * (0.05f32 * 0.05 + 0.05 * 0.02 + 0.02 * 0.02)),
        ] {
            let m = Solid { add: vec![p], ..Default::default() }.mesh(0.002, &[]);
            assert!((volume(&m) / v - 1.0).abs() < 0.02, "{p:?}: {} vs {v}", volume(&m));
            // Normals point out of the solid, like the winding.
            let ok = m.indices.chunks(3).filter(|t| {
                let [a, b, c] = [t[0], t[1], t[2]].map(|i| m.positions[i as usize]);
                (b - a).cross(c - a).dot(m.normals[t[0] as usize]) >= 0.0
            }).count();
            assert!(ok * 100 > m.triangle_count() * 97, "{ok}/{}", m.triangle_count());
        }
    }

    #[test]
    fn machined_edges_are_sharp_and_straight() {
        // A cylinder off the grid: its rim is a circle, not a staircase.
        let u = Vec3::new(0.2, 0.1, 1.0).normalize();
        let s = Solid { add: vec![Prim::Cone { a: Vec3::ZERO, b: u * 0.05, ra: 0.03, rb: 0.03 }], ..Default::default() };
        let m = s.mesh(0.002, &[]);
        let rim = |p: Vec3| Vec3::new((p - u * p.dot(u)).length() - 0.03, p.dot(u) - 0.05, 0.0).length();
        let worst = m.indices.chunks(3).flat_map(|t| [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])]).filter(|&(a, b)| {
            // Edges between two vertices of the rim cells.
            rim(m.positions[a as usize]) < 0.0004 && rim(m.positions[b as usize]) < 0.0004
        }).count();
        assert!(worst > 100, "{worst}");
        let off = m.positions.iter().map(|&p| s.distance(p).abs()).fold(0.0, f32::max);
        assert!(off < 0.0002, "{off}");
    }

    /// Two tubes that merge keep their own section at their mouths, whatever the fillet.
    #[test]
    fn merged_tubes_keep_their_section_at_the_mouths() {
        // Each tube leaves its mouth square to it, then bends into the common axis.
        let tube = |x: f32| {
            let line = [Vec3::new(x, 0.0, 0.0), Vec3::new(x, 0.0, 0.015), Vec3::new(0.3 * x, 0.0, 0.05), Vec3::Z * 0.1];
            Branch { parts: line.windows(2).map(|w| Prim::Round { a: w[0], b: w[1], ra: 0.02, rb: 0.02 }).collect(), mouth: (line[0], -Vec3::Z) }
        };
        let mouths: Vec<_> = [-0.024f32, 0.024].map(|x| (Vec3::new(x, 0.0, 0.0), -Vec3::Z, 0.02)).to_vec();
        let s = Solid { branches: vec![tube(-0.024), tube(0.024)], blend: 0.02, mouths: mouths.clone(), ..Default::default() };
        let m = s.mesh(0.002, &mouths);
        let mut n = 0;
        for p in m.positions.iter().filter(|p| p.z < 0.003) {
            let r = (p.with_z(0.0) - Vec3::X * 0.024 * p.x.signum()).length();
            assert!(p.z > -1e-4 && r < 0.0207, "{p} at {r}");
            n += usize::from(r > 0.0195);
        }
        assert!(n > 80, "{n}");
        // Further in they are one body.
        assert!(s.distance(Vec3::Z * 0.05) < 0.0);
    }

    #[test]
    fn open_ports_have_no_cap() {
        let s = Solid { add: vec![Prim::Cone { a: Vec3::ZERO, b: Vec3::Z * 0.1, ra: 0.02, rb: 0.02 }], ..Default::default() };
        let closed = s.mesh(0.002, &[]);
        let open = s.mesh(0.002, &[(Vec3::Z * 0.1, Vec3::Z, 0.019)]);
        let top = |m: &Mesh| m.indices.chunks(3).filter(|t| t.iter().all(|&i| m.positions[i as usize].z > 0.0999 && m.positions[i as usize].truncate().length() < 0.015)).count();
        assert!(top(&closed) > 50 && top(&open) == 0);
    }
}
