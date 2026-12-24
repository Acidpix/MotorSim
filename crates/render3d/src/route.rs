//! Layout of the duct graph in 3D. The simulation is one-dimensional: it knows the length and the
//! diameters of every pipe and how they connect, not their shape. The layout keeps the true lengths
//! and diameters and invents only the bends **[S]**: pipes leave the head sideways, exhaust pipes
//! then turn down and run to the rear, intake pipes rise and run to the front.

use glam::Vec3;
use sim_core::engine::snapshot::{EngineGeometry, LinkGeom};
use std::collections::{HashMap, HashSet};

/// A pipe placed in space.
#[derive(Debug, Clone, PartialEq)]
pub struct RoutedPipe {
    /// Centre line from the left end to the right end of the pipe (the simulation's cell order).
    pub path: Vec<Vec3>,
    /// Arc-length fraction of every point, 0 at the left end, 1 at the right end.
    pub s: Vec<f32>,
    /// Diameter at the left and right ends, m.
    pub d: [f32; 2],
    /// Exhaust side.
    pub exhaust: bool,
}

/// What a two-port or volume element is.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum ElementKind {
    /// Throttle body (butterfly).
    Throttle,
    /// Air filter element.
    Filter,
    /// Fixed orifice or pressure-actuated valve.
    Orifice,
    /// Turbocharger compressor or turbine.
    Turbo {
        /// Turbocharger index.
        turbo: usize,
        /// Turbine side.
        turbine: bool,
    },
    /// 0D volume (plenum, airbox, silencer chamber, collector).
    Volume {
        /// Volume index.
        volume: usize,
    },
}

/// An element placed in space: centre, axis (flow direction) and size.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Element {
    /// Kind.
    pub kind: ElementKind,
    /// Centre, m.
    pub centre: Vec3,
    /// Unit axis along the flow.
    pub axis: Vec3,
    /// Length along the axis, m.
    pub length: f32,
    /// Diameter, m.
    pub diameter: f32,
    /// Exhaust side.
    pub exhaust: bool,
}

/// Placed duct system.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Layout {
    /// One entry per pipe of the geometry (`None` if unreachable from the head).
    pub pipes: Vec<Option<RoutedPipe>>,
    /// Elements.
    pub elements: Vec<Element>,
    /// Open ends: position, outward direction, diameter.
    pub mouths: Vec<(Vec3, Vec3, f32)>,
}

/// Where the ports of each cylinder leave the head: `port(cylinder, exhaust) -> (point, outward)`.
pub type PortFn<'a> = &'a dyn Fn(usize, bool) -> (Vec3, Vec3);

type End = (usize, bool);

struct Walker {
    link_of: HashMap<End, usize>,
    layout: Layout,
    /// Pipe ends already handled.
    visited: HashSet<End>,
    /// Fixed position of a link (junction point, element inlet), and its outgoing direction.
    anchor: HashMap<usize, (Vec3, Vec3)>,
    /// Pipes ending at each link (pipe, end), to warp onto the anchor.
    arrivals: HashMap<usize, Vec<(usize, Vec3, Vec3)>>,
    /// Outgoing branch count per element, to spread siblings.
    branch: HashMap<usize, usize>,
}

/// Bend radius as a multiple of the diameter (tight mandrel bends are 1.5–3 D) **[S]**.
const BEND_D: f32 = 2.5;

impl Walker {
    fn goal(&self, exhaust: bool, depth: usize, out: Vec3) -> Vec3 {
        let lateral = Vec3::new(0.0, out.y, out.z * 0.0).normalize_or(Vec3::Y);
        if exhaust {
            if depth == 0 { (-Vec3::Z + lateral * 0.25).normalize() } else { Vec3::new(-1.0, lateral.y * 0.08, -0.12).normalize() }
        } else if depth == 0 {
            (lateral * 0.8 + Vec3::Z * 0.6).normalize()
        } else {
            Vec3::new(1.0, lateral.y * 0.08, 0.1).normalize()
        }
    }

    /// Centre line of a pipe of `length` starting at `p` heading `dir`, turning towards `goal`.
    fn trace(p: Vec3, dir: Vec3, goal: Vec3, length: f32, d: f32) -> Vec<Vec3> {
        let step = (d * 0.5).clamp(0.004, 0.03);
        let n = ((length / step).ceil() as usize).clamp(2, 2000);
        let ds = length / n as f32;
        let max_turn = ds / (BEND_D * d).max(0.02);
        let mut h = dir.normalize_or(Vec3::X);
        let mut pts = vec![p];
        let mut q = p;
        for _ in 0..n {
            let ang = h.angle_between(goal);
            if ang > 1e-4 {
                let axis = h.cross(goal);
                let axis = if axis.length_squared() > 1e-10 { axis.normalize() } else { h.any_orthonormal_vector() };
                h = glam::Quat::from_axis_angle(axis, ang.min(max_turn)) * h;
            }
            q += h * ds;
            pts.push(q);
        }
        pts
    }

    fn link_ports(l: &LinkGeom) -> Vec<End> {
        match l {
            LinkGeom::Valves { port, .. } | LinkGeom::Open { port } | LinkGeom::Closed { port } | LinkGeom::Volume { port, .. } => vec![*port],
            LinkGeom::Junction { ports } => ports.clone(),
            LinkGeom::Throttle { a, b } | LinkGeom::Filter { a, b } | LinkGeom::Orifice { a, b } | LinkGeom::Turbo { a, b, .. } => vec![*a, *b],
        }
    }
}

/// Places every pipe reachable from the cylinder head.
pub fn layout(geom: &EngineGeometry, port: PortFn) -> Layout {
    let mut w = Walker {
        link_of: HashMap::new(),
        layout: Layout { pipes: vec![None; geom.pipes.len()], ..Layout::default() },
        visited: HashSet::new(),
        anchor: HashMap::new(),
        arrivals: HashMap::new(),
        branch: HashMap::new(),
    };
    for (i, l) in geom.links.iter().enumerate() {
        for e in Walker::link_ports(l) {
            w.link_of.insert(e, i);
        }
    }
    // Volumes may be shared by several links (one per pipe end): group them.
    let mut volume_links: HashMap<usize, Vec<usize>> = HashMap::new();
    for (i, l) in geom.links.iter().enumerate() {
        if let LinkGeom::Volume { volume, .. } = l {
            volume_links.entry(*volume).or_default().push(i);
        }
    }
    let mut placed_volume: HashMap<usize, usize> = HashMap::new(); // volume -> element index
    let mut placed_turbo: HashMap<usize, (Vec3, Vec3, f32)> = HashMap::new(); // turbo -> (centre, shaft axis, size)

    // Work items: (pipe end to start from, start point, direction, depth, exhaust).
    let mut queue: Vec<(End, Vec3, Vec3, usize, bool)> = Vec::new();
    for l in &geom.links {
        if let LinkGeom::Valves { cylinder, exhaust, port: e } = l {
            let (p, out) = port(*cylinder, *exhaust);
            queue.push((*e, p, out, 0, *exhaust));
        }
    }
    let mut depth = 0;
    while !queue.is_empty() && depth < 64 {
        let level = std::mem::take(&mut queue);
        let mut touched: Vec<usize> = Vec::new();
        for (start, p, dir, dep, exhaust) in level {
            let (pipe, right) = start;
            if pipe >= geom.pipes.len() || w.layout.pipes[pipe].is_some() {
                continue;
            }
            let pg = &geom.pipes[pipe];
            let d_start = if right { pg.d_right } else { pg.d_left } as f32;
            let d_mean = 0.5 * (pg.d_left + pg.d_right) as f32;
            let goal = w.goal(exhaust, dep, dir);
            let pts = Walker::trace(p, dir, goal, (pg.length as f32).max(0.01), d_mean.max(d_start).max(0.005));
            let end_p = *pts.last().unwrap();
            let end_dir = (pts[pts.len() - 1] - pts[pts.len() - 2]).normalize_or(dir);
            // Store from the left end to the right end.
            let path: Vec<Vec3> = if right { pts.into_iter().rev().collect() } else { pts };
            let s = arc_fractions(&path);
            w.layout.pipes[pipe] = Some(RoutedPipe { path, s, d: [pg.d_left as f32, pg.d_right as f32], exhaust });
            w.visited.insert(start);
            let far: End = (pipe, !right);
            w.visited.insert(far);
            let d_far = if right { pg.d_left } else { pg.d_right } as f32;
            let Some(&li) = w.link_of.get(&far) else { continue };
            w.arrivals.entry(li).or_default().push((pipe, end_p, end_dir));
            match &geom.links[li] {
                LinkGeom::Open { .. } => w.layout.mouths.push((end_p, end_dir, d_far)),
                LinkGeom::Closed { .. } | LinkGeom::Valves { .. } => {}
                LinkGeom::Junction { .. } => touched.push(li),
                LinkGeom::Volume { volume, .. } => {
                    let vi = *volume;
                    let el = match placed_volume.get(&vi) {
                        Some(&e) => e,
                        None => {
                            let v = geom.volumes.get(vi).map(|v| v.1).unwrap_or(1e-3).max(1e-6) as f32;
                            // Canister of length 1.8 diameters with the simulated volume [S]:
                            // V = π/4 · D² · 1.8 D.
                            let dia = (4.0 * v / (std::f32::consts::PI * 1.8)).cbrt();
                            let len = 1.8 * dia;
                            w.layout.elements.push(Element {
                                kind: ElementKind::Volume { volume: vi },
                                centre: end_p + end_dir * (len * 0.5),
                                axis: end_dir,
                                length: len,
                                diameter: dia,
                                exhaust,
                            });
                            let e = w.layout.elements.len() - 1;
                            placed_volume.insert(vi, e);
                            e
                        }
                    };
                    let elm = w.layout.elements[el];
                    // Warp this arrival onto the inlet face.
                    let inlet = elm.centre - elm.axis * (elm.length * 0.5);
                    warp_end(&mut w.layout.pipes[pipe], !right, inlet);
                    // Leave by the other pipes of the volume.
                    let outlet = elm.centre + elm.axis * (elm.length * 0.5);
                    for &ol in volume_links.get(&vi).map(|v| v.as_slice()).unwrap_or(&[]) {
                        if let LinkGeom::Volume { port: e, .. } = &geom.links[ol]
                            && w.visited.insert(*e)
                        {
                            let k = w.branch.entry(el).or_insert(0);
                            let off = spread(elm.axis, *k) * (elm.diameter * 0.25);
                            *k += 1;
                            queue.push((*e, outlet + off, elm.axis, dep + 1, exhaust));
                        }
                    }
                }
                LinkGeom::Throttle { a, b } | LinkGeom::Filter { a, b } | LinkGeom::Orifice { a, b } | LinkGeom::Turbo { a, b, .. } => {
                    let other = if *a == far { *b } else { *a };
                    let (kind, len, dia) = match &geom.links[li] {
                        LinkGeom::Throttle { .. } => (ElementKind::Throttle, 1.2 * d_far, 1.35 * d_far),
                        LinkGeom::Filter { .. } => (ElementKind::Filter, 2.0 * d_far, 3.0 * d_far),
                        LinkGeom::Turbo { turbo, turbine, .. } => (ElementKind::Turbo { turbo: *turbo, turbine: *turbine }, 2.2 * d_far, 3.2 * d_far),
                        _ => (ElementKind::Orifice, 0.6 * d_far, 1.4 * d_far),
                    };
                    let mut centre = end_p + end_dir * (len * 0.5);
                    let mut axis = end_dir;
                    if let ElementKind::Turbo { turbo, turbine } = kind {
                        // Compressor and turbine share a shaft: the second one found is placed next to
                        // the first, along the shaft, and the arriving pipe bends to it.
                        match placed_turbo.get(&turbo) {
                            Some(&(c, shaft, size)) => {
                                centre = c + shaft * (size * 1.4) * if turbine { -1.0 } else { 1.0 };
                                axis = end_dir;
                                warp_end(&mut w.layout.pipes[pipe], !right, centre - axis * (len * 0.5));
                            }
                            None => {
                                let shaft = Vec3::X;
                                let c0 = centre - shaft * (dia * 1.4) * if turbine { -1.0 } else { 1.0 };
                                placed_turbo.insert(turbo, (c0, shaft, dia));
                            }
                        }
                    }
                    w.layout.elements.push(Element { kind, centre, axis, length: len, diameter: dia, exhaust });
                    if w.visited.insert(other) {
                        queue.push((other, centre + axis * (len * 0.5), axis, dep + 1, exhaust));
                    }
                }
            }
        }
        // Junctions reached during this level: meeting point = mean of the arrivals.
        touched.sort_unstable();
        touched.dedup();
        for li in touched {
            let arr = w.arrivals.get(&li).cloned().unwrap_or_default();
            let (pt, dir) = match w.anchor.get(&li) {
                Some(&a) => a,
                None => {
                    let n = arr.len().max(1) as f32;
                    let p = arr.iter().map(|a| a.1).sum::<Vec3>() / n;
                    let d = arr.iter().map(|a| a.2).sum::<Vec3>().normalize_or(Vec3::NEG_Z);
                    w.anchor.insert(li, (p, d));
                    (p, d)
                }
            };
            for &(pipe, _, _) in &arr {
                let right = w.layout.pipes[pipe].as_ref().is_some_and(|_| w.link_of.get(&(pipe, true)) == Some(&li));
                warp_end(&mut w.layout.pipes[pipe], right, pt);
            }
            let exhaust = arr.first().and_then(|a| w.layout.pipes[a.0].as_ref()).is_some_and(|p| p.exhaust);
            if let LinkGeom::Junction { ports } = &geom.links[li] {
                let mut k = 0;
                for e in ports {
                    if w.visited.insert(*e) {
                        let d = (dir + spread(dir, k) * 0.35).normalize();
                        queue.push((*e, pt, d, depth + 1, exhaust));
                        k += 1;
                    }
                }
            }
        }
        depth += 1;
    }
    w.layout
}

/// Sideways offset direction for the `k`-th sibling branch (0 = none).
fn spread(axis: Vec3, k: usize) -> Vec3 {
    if k == 0 {
        return Vec3::ZERO;
    }
    let u = axis.any_orthonormal_vector();
    let v = axis.cross(u);
    let a = k as f32 * 2.39996; // golden angle
    (u * a.cos() + v * a.sin()) * (1.0 + 0.3 * (k as f32 - 1.0))
}

/// Normalised arc length of a polyline.
pub fn arc_fractions(path: &[Vec3]) -> Vec<f32> {
    let mut s = vec![0.0f32; path.len()];
    for i in 1..path.len() {
        s[i] = s[i - 1] + path[i].distance(path[i - 1]);
    }
    let total = s.last().copied().unwrap_or(0.0).max(1e-9);
    s.iter().map(|x| x / total).collect()
}

/// Moves the end of a pipe (`right` end or left end) onto `target`, blending the displacement
/// along the whole pipe so the bend stays smooth (the length changes slightly) **[S]**.
fn warp_end(pipe: &mut Option<RoutedPipe>, right: bool, target: Vec3) {
    let Some(p) = pipe else { return };
    let n = p.path.len();
    if n < 2 {
        return;
    }
    let end = if right { n - 1 } else { 0 };
    let delta = target - p.path[end];
    for (i, q) in p.path.iter_mut().enumerate() {
        let f = if right { p.s[i] } else { 1.0 - p.s[i] };
        // Smoothstep weight: the start of the pipe does not move.
        let wgt = f * f * (3.0 - 2.0 * f);
        *q += delta * wgt;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim_core::engine::snapshot::{CylinderGeom, PipeGeom, RoofGeom};

    fn geom() -> EngineGeometry {
        let pipe = |name: &str, exhaust, length| PipeGeom { name: name.into(), exhaust, length, d_left: 0.03, d_right: 0.04, n_cells: 12, emissivity: 0.8 };
        EngineGeometry {
            bore: 0.08,
            dome_height: 0.0,
            silencers: vec![],
            stroke: 0.09,
            rod_length: 0.15,
            pin_offset: 0.0,
            deck_clearance: 0.001,
            roof: RoofGeom::Flat,
            valves: Vec::new(),
            plugs: Vec::new(),
            pipes: vec![pipe("runner", false, 0.3), pipe("snorkel", false, 0.2), pipe("header", true, 0.5), pipe("tail", true, 0.8), pipe("h2", true, 0.5)],
            volumes: vec![("box".into(), 2e-3)],
            links: vec![
                LinkGeom::Valves { cylinder: 0, exhaust: false, port: (0, true) },
                LinkGeom::Throttle { a: (1, true), b: (0, false) },
                LinkGeom::Open { port: (1, false) },
                LinkGeom::Valves { cylinder: 0, exhaust: true, port: (2, false) },
                LinkGeom::Valves { cylinder: 1, exhaust: true, port: (4, false) },
                LinkGeom::Junction { ports: vec![(2, true), (4, true), (3, false)] },
                LinkGeom::Volume { volume: 0, port: (3, true) },
            ],
            cylinders: vec![CylinderGeom { firing_angle: 0.0, bank: 0, axial: 0.0 }, CylinderGeom { firing_angle: 1.0, bank: 0, axial: 0.1 }],
            bank_angle: 0.0,
            cycle_angle: 4.0 * std::f32::consts::PI as f64,
            valve_events_deg: [0.0; 4],
        }
    }

    #[test]
    fn every_pipe_is_placed_with_its_true_length() {
        let g = geom();
        let port = |c: usize, ex: bool| (Vec3::new(c as f32 * 0.1, if ex { 0.06 } else { -0.06 }, 0.3), if ex { Vec3::Y } else { -Vec3::Y });
        let l = layout(&g, &port);
        for (i, p) in l.pipes.iter().enumerate() {
            let p = p.as_ref().unwrap_or_else(|| panic!("pipe {i} not placed"));
            let len: f32 = p.path.windows(2).map(|w| w[0].distance(w[1])).sum();
            // Warping onto junctions and elements changes the length a little.
            assert!((len / g.pipes[i].length as f32 - 1.0).abs() < 0.35, "pipe {i}: {len}");
            assert!(p.path.iter().all(|q| q.is_finite()));
        }
        // The runner's right end is at the intake port, the header's left end at the exhaust port.
        assert!(l.pipes[0].as_ref().unwrap().path.last().unwrap().distance(port(0, false).0) < 1e-5);
        assert!(l.pipes[2].as_ref().unwrap().path[0].distance(port(0, true).0) < 1e-5);
        // Both headers meet at the junction, where the tail starts.
        let j = l.pipes[2].as_ref().unwrap().path.last().copied().unwrap();
        assert!(j.distance(*l.pipes[4].as_ref().unwrap().path.last().unwrap()) < 1e-4);
        assert!(j.distance(l.pipes[3].as_ref().unwrap().path[0]) < 1e-4);
        assert_eq!(l.mouths.len(), 1);
        assert!(l.elements.iter().any(|e| e.kind == ElementKind::Throttle));
        assert!(l.elements.iter().any(|e| matches!(e.kind, ElementKind::Volume { volume: 0 })));
    }
}
