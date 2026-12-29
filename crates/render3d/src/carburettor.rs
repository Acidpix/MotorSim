//! A slide carburettor, as on a motorcycle: a round slide raised by its cable, the needle that hangs from it in the
//! needle jet, the main jet and the float bowl, drawn around the simulated venturi.
//!
//! The bore, its throat and the main jet have the simulated sizes; the rest has common proportions **[S]**.
//! Local frame: the throat at the origin, the air along +y, z up. The slide is drawn fully raised.

use crate::mesh::Mesh;
use crate::route::{Element, ElementKind, Layout};
use crate::scene::{Material, flags, materials};
use crate::sdf::{Prim, Solid};
use glam::{Mat4, Quat, Vec3};
use sim_core::engine::snapshot::{EngineGeometry, LinkGeom};

/// Sizes of the simulated parts, m.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Venturi {
    /// Diameters of the inlet, the throat and the outlet.
    pub d: [f32; 3],
    /// Lengths before and after the throat.
    pub length: [f32; 2],
    /// Diameter of the main jet.
    pub jet: f32,
}

/// Inner radius of the needle jet, wider than a real one for the fuel to be seen around the needle, m **[S]**.
pub const NOZZLE: f32 = 0.0018;
/// Radius of the needle, and at its tip, m **[S]**.
const NEEDLE: [f32; 2] = [0.0012, 0.0006];
/// Thickness of the casting around the bore, m **[S]**.
pub const WALL: f32 = 0.0045;

/// On an engine of one cylinder, stands the carburettor straight in front of the port, as on a motorcycle: a transverse
/// section then opens it with the cylinder. The airbox and what it breathes through follow. Other engines, and intakes of
/// another shape, keep their layout.
pub fn stand_in_line(layout: &mut Layout, g: &EngineGeometry) {
    let [k] = g.carburettors.as_slice() else { return };
    let k = *k;
    if g.cylinders.len() != 1 || !k.inlet.1 || k.outlet.1 {
        return;
    }
    // The pipes from the carburettor to the head, all joined end to end.
    let mut line = vec![k.outlet.0, k.inlet.0];
    while !layout.pipes[line[0]].as_ref().is_some_and(|p| p.head_port) {
        let after = g.links.iter().find_map(|l| {
            let [a, b] = match l {
                LinkGeom::Junction { ports } => <[_; 2]>::try_from(ports.as_slice()).ok()?,
                LinkGeom::Throttle { a, b } => [*a, *b],
                _ => return None,
            };
            (a == (line[0], true)).then_some(b).or((b == (line[0], true)).then_some(a))
        });
        match after {
            Some((next, false)) if !line.contains(&next) && layout.pipes[next].is_some() => line.insert(0, next),
            _ => return,
        }
    }
    let line = &line[1..];
    let (Some(first), Some(before)) = (line.first(), layout.pipes[k.inlet.0].as_ref().map(|p| p.path[0])) else { return };
    // The other pipe of the airbox.
    let volume = g.links.iter().find_map(|l| match l {
        LinkGeom::Volume { volume, port } if *port == (k.inlet.0, false) => Some(*volume),
        _ => None,
    });
    let others: Vec<usize> = g.links.iter().filter_map(|l| match l {
        LinkGeom::Volume { volume: v, port } if Some(*v) == volume && port.0 != k.inlet.0 => Some(port.0),
        _ => None,
    }).collect();
    let &[snorkel] = others.as_slice() else { return };
    let near = |e: &Element| e.ports.iter().map(|p| p.pos.distance(before)).fold(f32::MAX, f32::min);
    let Some(boxed) = layout.elements.iter().enumerate().filter(|e| matches!(e.1.kind, ElementKind::Vessel { .. })).min_by(|a, b| near(a.1).total_cmp(&near(b.1))).map(|e| e.0) else { return };
    let Some(port) = layout.elements[boxed].ports.iter().min_by(|a, b| a.pos.distance(before).total_cmp(&b.pos.distance(before))).copied() else { return };
    if layout.pipes[snorkel].is_none() || line.iter().any(|&i| layout.pipes[i].is_none()) {
        return;
    }
    let Some(&[from, mut end]) = layout.pipes[*first].as_ref().and_then(|p| p.path.last_chunk::<2>()) else { return };
    let way = Vec3::Y * (end.y - from.y).signum();
    for &i in line {
        let (len, Some(p)) = (g.pipes[i].length as f32, layout.pipes[i].as_mut()) else { return };
        p.s = (0..24).map(|k| k as f32 / 23.0).collect();
        p.path = p.s.iter().map(|s| end - way * len * (1.0 - s)).collect();
        p.length_error = 0.0;
        end = p.path[0];
    }
    let m = Mat4::from_translation(end) * Mat4::from_quat(Quat::from_rotation_arc(port.out.normalize(), way)) * Mat4::from_translation(-port.pos);
    let e = &mut layout.elements[boxed];
    e.frame = m * e.frame;
    for p in &mut e.ports {
        (p.pos, p.out) = (m.transform_point3(p.pos), m.transform_vector3(p.out));
    }
    let Some(p) = layout.pipes[snorkel].as_mut() else { return };
    let mouth = [p.path[0], *p.path.last().expect("path")];
    p.path.iter_mut().for_each(|q| *q = m.transform_point3(*q));
    for o in layout.mouths.iter_mut().filter(|o| mouth.iter().any(|q| q.distance(o.0) < 0.01)) {
        (o.0, o.1) = (m.transform_point3(o.0), m.transform_vector3(o.1));
    }
}

/// How a part moves with the throttle.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Motion {
    /// Not at all.
    Fixed,
    /// With the slide.
    Slide,
    /// Between the slide and the cap: spring and cable.
    Stretched,
}

/// A part of the carburettor.
#[derive(Debug, Clone)]
pub struct Part {
    /// Its shape, in the local frame, with the slide fully raised.
    pub mesh: Mesh,
    /// Its surface; [`flags::CUT`] for the parts that a section opens.
    pub material: Material,
    /// How it moves.
    pub motion: Motion,
}

/// Height of the end of the barrel over the axis, m **[S]**.
pub const BARREL: f32 = 0.066;

impl Venturi {
    /// Where a part stands for a throttle opening of 0 to 1.
    pub fn pose(&self, motion: Motion, opening: f32) -> Mat4 {
        // The idle stop leaves a slit.
        let drop = (1.0 - opening.clamp(0.0, 1.0)) * (self.d[1] - 0.002);
        match motion {
            Motion::Fixed => Mat4::IDENTITY,
            Motion::Slide => Mat4::from_translation(Vec3::Z * -drop),
            Motion::Stretched => {
                let (low, high) = (0.5 * self.d[1] + 0.0067, BARREL + 0.001);
                let k = (high - low + drop) / (high - low);
                Mat4::from_translation(Vec3::Z * high) * Mat4::from_scale(Vec3::new(1.0, 1.0, k)) * Mat4::from_translation(Vec3::Z * -high)
            }
        }
    }

    /// Height of the outlet of the needle jet, just above the floor of the throat.
    pub fn outlet(&self) -> f32 {
        0.003 - 0.5 * self.d[1]
    }

    /// Top of the bowl.
    pub fn deck(&self) -> f32 {
        -(0.5 * self.d[1] + WALL + 0.004)
    }

    /// Height of the fuel in the bowl.
    pub fn level(&self) -> f32 {
        self.deck() - 0.009
    }

    /// Height of the main jet, at the foot of the well.
    pub fn jet_height(&self) -> f32 {
        self.deck() - 0.034
    }

    /// The parts.
    pub fn parts(&self) -> Vec<Part> {
        let [ri, rt, ro] = self.d.map(|d| 0.5 * d);
        let [a, b] = [-self.length[0], self.length[1]];
        let (deck, level, jet) = (self.deck(), self.level(), self.jet_height());
        let floor = deck - 0.046;
        let (w, l, t) = (0.026, 0.034, 0.0025);
        let along = |y0: f32, y1: f32, ra: f32, rb: f32| Prim::Cone { a: Vec3::Y * y0, b: Vec3::Y * y1, ra, rb };
        let post = |y: f32, z0: f32, z1: f32, r: f32| Prim::Cone { a: Vec3::new(0.0, y, z0), b: Vec3::new(0.0, y, z1), ra: r, rb: r };
        let slab = |lo: Vec3, hi: Vec3, round: f32| Prim::Slab { inv: Mat4::from_translation(-0.5 * (lo + hi)), half: 0.5 * (hi - lo), round };
        let end = b;
        // Barrel of the slide, up to its cap.
        let (rs, top_z) = (rt + 0.0010, BARREL);
        let mut body = Solid { blend: 0.004, ..Default::default() };
        body.add = vec![
            along(a, end, ri + WALL, ro + WALL),
            along(a, a + 0.007, ri + 0.010, ri + 0.010),
            slab(Vec3::new(-w - 0.003, -l - 0.003, deck), Vec3::new(w + 0.003, l + 0.003, deck + 0.006), 0.002),
            slab(Vec3::new(-0.6 * w, -0.75 * l, deck + 0.002), Vec3::new(0.6 * w, 0.75 * l, -0.5 * rt), 0.004),
            post(0.0, 0.0, top_z, rs + 0.0035),
            // Well of the main jet, in the fuel.
            post(0.0, jet - 0.004, deck + 0.002, 0.0062),
        ];
        body.cut = vec![along(a - 0.01, 0.0, ri + (ri - rt) * 0.01 / self.length[0], rt), along(0.0, end + 0.01, rt, rt + (ro - rt) * (end + 0.01) / b), post(0.0, jet - 0.02, 0.0, 0.0031), post(0.0, 0.0, top_z + 0.02, rs)];
        let mut bowl = Solid { blend: 0.002, ..Default::default() };
        bowl.add = vec![
            slab(Vec3::new(-w, -l, floor), Vec3::new(w, l, deck - 0.0002), 0.005),
            slab(Vec3::new(-w - 0.003, -l - 0.003, deck - 0.005), Vec3::new(w + 0.003, l + 0.003, deck - 0.0002), 0.002),
            post(0.0, floor - 0.005, floor + 0.002, 0.007),
        ];
        bowl.cut = vec![slab(Vec3::new(-w + t, -l + t, floor + t), Vec3::new(w - t, l - t, deck + 0.02), 0.003), slab(Vec3::new(-0.1, -0.1, deck - 0.0002), Vec3::new(0.1, 0.1, deck + 0.05), 0.0)];
        // Floats on either side of the well.
        let float = |s: f32| slab(Vec3::new(-0.7 * w, (s * 0.011).min(s * 0.026), level - 0.007), Vec3::new(0.7 * w, (s * 0.011).max(s * 0.026), level + 0.005), 0.003);
        let floats = Solid { add: vec![float(-1.0), float(1.0)], ..Default::default() };
        let gap = 0.0002;
        let mut fuel = Solid { add: vec![slab(Vec3::new(-w + t + gap, -l + t + gap, floor + t + gap), Vec3::new(w - t - gap, l - t - gap, level + 0.01), 0.003)], ..Default::default() };
        fuel.cut = vec![slab(Vec3::new(-0.1, -0.1, level), Vec3::new(0.1, 0.1, level + 0.1), 0.0), post(0.0, jet - 0.004 - gap, level + 0.01, 0.0062 + gap)];
        for s in [-1.0f32, 1.0] {
            fuel.cut.push(slab(Vec3::new(-0.7 * w - gap, (s * 0.011).min(s * 0.026) - gap, level - 0.007 - gap), Vec3::new(0.7 * w + gap, (s * 0.011).max(s * 0.026) + gap, level + 0.02), 0.003));
        }
        // Nozzle, and the jet screwed in its foot.
        let (n, rj) = (NOZZLE, 0.5 * self.jet);
        let top = self.outlet();
        let nozzle = Mesh::lathe(&[(n, jet + 0.004), (0.0030, jet + 0.004), (0.0030, top - 0.003), (n + 0.0004, top), (n, top), (n, jet + 0.004)], 32);

        let mut brass = nozzle;
        brass.append(&Mesh::lathe(&[(rj, jet - 0.003), (0.0030, jet - 0.003), (0.0030, jet + 0.004), (n, jet + 0.004), (rj, jet + 0.001), (rj, jet - 0.003)], 32));

        let column = Mesh::lathe(&[(0.0, jet + 0.0042), (n - 0.0001, jet + 0.0042), (n - 0.0001, top - 0.0002), (0.0, top - 0.0002)], 24);
        // Screws of the bowl.
        let mut screws = Mesh::default();
        for (x, y) in [(-1.0, -1.0), (-1.0, 1.0), (1.0, -1.0), (1.0, 1.0f32)] {
            screws.append(&Mesh::cylinder(6).transformed(Mat4::from_translation(Vec3::new(x * (w - 0.002), y * (l - 0.001), deck - 0.0085)) * Mat4::from_scale(Vec3::new(0.0035, 0.0035, 0.0035))));
        }
        // Slide: a cup, cut away on the air side, flush with the roof of the bore when it is raised.
        let foot = rt + 0.0002;
        let (cup, height) = (rs - 0.0002, 0.034);
        let mut slide = Solid { add: vec![post(0.0, foot, foot + height, cup)], ..Default::default() };
        slide.cut = vec![post(0.0, foot + 0.005, foot + height + 0.01, cup - 0.0025)];
        slide.cut.push(Prim::Slab { inv: (Mat4::from_translation(Vec3::new(0.0, -cup, foot)) * Mat4::from_rotation_x(-0.22)).inverse(), half: Vec3::new(0.05, cup, 0.0035), round: 0.0 });
        // Needle, held by its clip on the floor of the slide.
        let tip = top - 0.004;
        let needle = Mesh::lathe(&[(0.0, tip), (NEEDLE[1], tip), (NEEDLE[0], tip + 0.020), (NEEDLE[0], foot + 0.0055), (0.0028, foot + 0.0055), (0.0028, foot + 0.0068), (NEEDLE[0], foot + 0.0068), (NEEDLE[0], foot + 0.010), (0.0, foot + 0.010)], 24);
        let (low, high) = (foot + 0.0065, top_z + 0.001);
        let spring = Mesh::helix(0.0105, 0.0007, 7.0, 40, 10);
        let (a0, a1) = spring.bounds();
        let k = (high - low) / (a1.z - a0.z);
        let spring = spring.transformed(Mat4::from_translation(Vec3::Z * (low - a0.z * k)) * Mat4::from_scale(Vec3::new(1.0, 1.0, k)));
        // Screwed cap, with the stop of the cable and the cable itself.
        let ro_cap = rs + 0.006;
        let cap = Mesh::lathe(&[(0.0011, top_z + 0.0012), (rs - 0.001, top_z + 0.0012), (rs - 0.001, top_z + 0.0002), (rs + 0.0037, top_z + 0.0002), (rs + 0.0037, top_z - 0.009), (ro_cap, top_z - 0.009), (ro_cap, top_z + 0.003), (ro_cap - 0.0015, top_z + 0.0045), (0.0045, top_z + 0.0045), (0.0045, top_z + 0.016), (0.0033, top_z + 0.0175), (0.0011, top_z + 0.0175), (0.0011, top_z + 0.0012)], 64);
        let mut line = vec![];
        for i in 0..=40 {
            let h = i as f32 / 40.0;
            line.push(Vec3::new(0.0, 0.030 * (h - 0.35).max(0.0).powi(2) / 0.4225 * 1.2, top_z + 0.0165 + 0.05 * h));
        }
        let sheath = Mesh::sweep(&line, |_| 0.0025, 20);
        let cable = Mesh::lathe(&[(0.0, foot + 0.0065), (0.0008, foot + 0.0065), (0.0008, top_z + 0.001), (0.0, top_z + 0.001)], 12);
        let cell = 0.0006;
        let cut = |m: Material, more: u32| Material { flags: m.flags | flags::CUT | more, ..m };
        let petrol = cut(Material::dielectric([0.85, 0.48, 0.03], 0.05), flags::LIQUID);
        use Motion::{Fixed, Slide, Stretched};
        [
            (body.mesh(cell, &[]), cut(materials::CAST_ALUMINIUM, 0), Fixed),
            (bowl.mesh(cell, &[]), cut(materials::CAST_ALUMINIUM, 0), Fixed),
            (floats.mesh(cell, &[]), cut(materials::BLACK, 0), Fixed),
            (fuel.mesh(cell, &[]), petrol, Fixed),
            (column, petrol, Fixed),
            (brass, cut(Material::metal([0.89, 0.66, 0.30], 0.25), 0), Fixed),
            (screws, materials::ZINC, Fixed),
            (slide.mesh(cell, &[]), cut(Material::metal([0.80, 0.80, 0.82], 0.22), 0), Slide),
            (needle, Material::metal([0.92, 0.76, 0.42], 0.18), Slide),
            (spring, materials::SPRING_WIRE, Stretched),
            (cap, cut(materials::BLACK, 0), Fixed),
            (cable, materials::STEEL, Stretched),
            (sheath, materials::BLACK, Fixed),
        ]
        .into_iter()
        .map(|(mesh, material, motion)| Part { mesh, material, motion })
        .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Every solid is closed (a section would show a hole), and the air way is clear but for the nozzle.
    #[test]
    fn parts_are_closed_and_leave_the_way_of_the_air() {
        let v = Venturi { d: [0.042, 0.034, 0.040], length: [0.05, 0.05], jet: 1.52e-3 };
        assert!(v.jet_height() < v.level() && v.level() < -0.017);
        for (k, Part { mesh: m, .. }) in v.parts().iter().enumerate() {
            assert!(!m.indices.is_empty() && m.positions.iter().all(|p| p.is_finite()), "part {k}");
            // Open tubes and wires apart: they are never cut.
            if [9, 12].contains(&k) {
                continue;
            }
            // Signed volume, and the same moved far away: equal only for a closed surface.
            let volume = |o: Vec3| m.indices.chunks_exact(3).map(|t| { let [a, b, c] = [0, 1, 2].map(|i| m.positions[t[i] as usize] + o); a.dot(b.cross(c)) / 6.0 }).sum::<f32>();
            let (here, far) = (volume(Vec3::ZERO), volume(Vec3::splat(0.05)));
            assert!(here > 0.0 && (here - far).abs() < 0.02 * here, "part {k}: {here} {far}");
            if ![4, 5, 8].contains(&k) {
                for p in &m.positions {
                    let bore = if p.y < 0.0 { 0.017 - 0.004 * p.y / 0.05 } else { 0.017 + 0.003 * p.y / 0.05 };
                    // The flat foot of the slide stands a little into the round bore.
                    assert!(p.x.hypot(p.z) > bore - if k == 7 { 0.0015 } else { 0.0008 }, "part {k} at {p}");
                }
            }
        }
        // Closed, the slide nearly shuts the throat and the needle still clears the main jet.
        let shut = v.pose(Motion::Slide, 0.0).transform_point3(Vec3::Z * 0.017).z;
        assert!((shut + 0.015).abs() < 1e-5);
        let needle = v.parts()[8].mesh.bounds().0.z - 0.032;
        assert!(needle > v.jet_height(), "{needle} {}", v.jet_height());
    }
}
