//! Timing chain of a four-stroke engine: one roller chain per bank, from the crankshaft to its camshafts, between a
//! fixed guide on the tight side and the blade of the tensioner on the slack side.
//!
//! The simulation knows the camshafts and their half speed; everything else is illustrative **[S]**, with the
//! proportions of a bush roller chain of 6.35 mm pitch. The plane of the drive and the way it turns are those of
//! [`crate::timing`], whose path of a belt around its wheels serves here too.

use crate::engine_parts::{Cam, HeadPlan};
use crate::mesh::Mesh;
use crate::scene::{Dims, bank_frame};
use crate::timing::{Belt, Role, Wheel, pitch_radius, shaft};
use crate::timing_parts::{self as tp, Sprocket, circle, moved, plate, turned};
use glam::{Mat4, Vec2, Vec3, Vec4};
use std::f32::consts::{PI, TAU};

/// Pitch of the chain of a full-size engine, m.
const PITCH: f32 = 0.00635;
/// Least and largest numbers of teeth of the crankshaft sprocket.
const CRANK_TEETH: [usize; 2] = [12, 20];
/// Radius of the rollers, half height of the plates, and tips of the teeth over the pitch line, over the pitch.
const ROLLER: f32 = 0.26;
const PLATE: f32 = 0.40;
const TIP: f32 = 0.30;
/// Faces of the inner and of the outer plates from the middle of the chain, and half length of the pins, over the pitch.
const INNER: [f32; 2] = [0.25, 0.37];
const OUTER: [f32; 2] = [0.385, 0.50];
const PIN: f32 = 0.55;
/// Share of a straight part that a blade touches, and how much it turns the chain, rad: guide, tensioner.
const TOUCH: f32 = 0.62;
const BEND: [f32; 2] = [0.09, 0.22];

/// A chain and its wheels. Its blades are the smooth wheels of its path, of a large radius.
#[derive(Debug, Clone, PartialEq)]
pub struct Loop {
    /// Bank of the head.
    pub bank: usize,
    /// Path; its first wheel is the one that drives.
    pub path: Belt,
    /// Place among the planes of the drive, from the engine.
    pub plane: usize,
    /// It goes from one camshaft to the other, which stand too close for two large sprockets.
    pub between: bool,
}

/// The timing chains.
#[derive(Debug, Clone, PartialEq)]
pub struct Chains {
    /// Every chain.
    pub loops: Vec<Loop>,
    /// Scale of the parts: the bore over 86 mm.
    pub k: f32,
    /// Largest pitch, m.
    pub pitch: f32,
}

/// Places along the crankshaft, from the front of the crankcase, m.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Layers {
    /// Front face of the back wall of the casing.
    pub plate: f32,
    /// Joint of the castings with the front wall.
    pub inside: f32,
    /// Front wall.
    pub front: f32,
    /// Front of the cover around the crankshaft.
    pub nose: f32,
}

/// Chain around `wheels(pitch)` of an even number of links close to `pitch`: the pitch takes up the difference.
fn closed(pitch: f32, wheels: impl Fn(f32) -> Option<Vec<Wheel>>) -> Option<Belt> {
    let run = |p: f32| Belt::new(wheels(p)?, p);
    let n = 2.0 * (run(pitch)?.length / pitch / 2.0).round();
    let mut p = pitch;
    for _ in 0..60 {
        p = 0.5 * (p + run(p)?.length / n);
    }
    run(p)
}

impl Chains {
    /// The chains of an engine; `None` without camshafts.
    pub fn new(d: &Dims, plan: &HeadPlan) -> Option<Chains> {
        if plan.cams.is_empty() {
            return None;
        }
        let k = (d.b / 0.086).clamp(0.35, 1.6);
        let pitch = PITCH * (d.b / 0.070).min(1.0);
        let mut loops = Vec::new();
        // The chains between camshafts are all in the plane nearest to the engine.
        let close = (0..d.tilt.len()).any(|bank| most(&shafts(d, bank, &plan.cams), pitch, k) < CRANK_TEETH[0]);
        for bank in 0..d.tilt.len() {
            let mut cams = shafts(d, bank, &plan.cams);
            if close && cams.len() > 1 {
                let small = 0.75 * pitch;
                let teeth = (2 * most(&cams, small, k)).max(12);
                let wheels = |p: f32| Some(cams.iter().map(|&(role, c)| Wheel { role, c, r: pitch_radius(teeth, p), teeth }).collect());
                loops.push(Loop { bank, path: closed(small, wheels)?, plane: 0, between: true });
                // The intake camshaft carries the large sprocket.
                cams.retain(|(role, _)| matches!(role, Role::Cam { cam, .. } if !plan.cams[*cam].exhaust));
            }
            let teeth = most(&cams, pitch, k).clamp(CRANK_TEETH[0], CRANK_TEETH[1]).min((0.26 * d.b * TAU / pitch) as usize).max(CRANK_TEETH[0]);
            let wheels = |p: f32| {
                let r = pitch_radius(teeth, p);
                let mut w = vec![Wheel { role: Role::Crank, c: Vec2::ZERO, r, teeth }];
                w.extend(cams.iter().map(|&(role, c)| Wheel { role, c, r: 2.0 * r, teeth: 2 * teeth }));
                // Blades on the two long straight parts of the bare chain.
                let bare = Belt::new(w.clone(), p)?;
                let blade = |leg: usize, role: Role, bend: f32| {
                    let (a, b) = bare.span(leg);
                    let (l, out) = (a.distance(b), (b - a).normalize().perp());
                    let r = TOUCH * l / bend;
                    Wheel { role, c: 0.5 * (a + b) + out * (r - l * bend * (0.25 - 0.125 * TOUCH)), r, teeth: 0 }
                };
                let (slack, tight) = (blade(0, Role::Tensioner, BEND[1]), blade(w.len() - 1, Role::Idler, BEND[0]));
                w.insert(1, slack);
                w.push(tight);
                Some(w)
            };
            loops.push(Loop { bank, path: closed(pitch, wheels)?, plane: usize::from(close) + bank, between: false });
        }
        let pitch = loops.iter().map(|l| l.path.pitch).fold(0.0, f32::max);
        Some(Chains { loops, k, pitch })
    }

    /// Distance between the middles of two planes.
    fn step(&self) -> f32 {
        2.0 * PIN * self.pitch + 0.0022 * self.k
    }

    /// Middle of a chain along the crankshaft, from the front of the crankcase.
    pub fn x(&self, l: &Loop) -> f32 {
        self.layers().plate + 0.0016 * self.k + PIN * self.pitch + l.plane as f32 * self.step()
    }

    /// Places along the crankshaft.
    pub fn layers(&self) -> Layers {
        let (plate, k) = (0.0032 * self.k, self.k);
        let planes = self.loops.iter().map(|l| l.plane).max().unwrap_or(0) as f32;
        // Room for the screws of the camshaft sprockets.
        let inside = plate + 0.0016 * k + 2.0 * PIN * self.pitch + planes * self.step() + 0.0100 * k;
        Layers { plate, inside, front: inside + 0.0060 * k, nose: inside + 0.0105 * k }
    }

    /// The chain that drives the camshafts of bank 0.
    fn main(&self) -> &Loop {
        self.loops.iter().find(|l| !l.between).unwrap_or(&self.loops[0])
    }

    /// Radius of the nose of the crankshaft that carries the sprockets.
    pub fn nose(&self) -> f32 {
        let p = &self.main().path;
        p.wheels[0].r - (ROLLER + 0.03) * p.pitch - 0.0028 * self.k
    }

    /// Outlines of the walls around the chains of each bank. `crank`: radius of the crankshaft.
    pub fn edges(&self, crank: f32) -> Vec<Vec<Vec2>> {
        let banks = self.loops.iter().map(|l| l.bank).max().unwrap_or(0);
        let wall = 0.0085 * self.k;
        (0..=banks).map(|bank| {
            let mut discs = vec![(Vec2::ZERO, crank + wall)];
            for l in self.loops.iter().filter(|l| l.bank == bank) {
                let p = &l.path;
                discs.extend(p.wheels.iter().filter(|w| w.teeth > 0).map(|w| (w.c, w.r + PLATE * p.pitch + wall)));
                for i in (0..p.wheels.len()).filter(|&i| p.wheels[i].teeth == 0) {
                    let b = blade_line(p, i);
                    discs.extend(b.iter().map(|&(c, out)| (c + out * self.thick(p), wall)));
                }
            }
            crate::scene::hull(discs.iter().flat_map(|&(c, r)| circle(c, r, 96)).collect())
        }).collect()
    }

    /// Back of a blade from the pitch line.
    fn thick(&self, p: &Belt) -> f32 {
        PLATE * p.pitch + 0.0062 * self.k
    }

    /// Fixed parts of the chains. `x0`: front of the crankcase; `radius`: of the cover around the crankshaft.
    pub fn fixed(&self, x0: f32, radius: f32) -> Fixed {
        let (k, l) = (self.k, self.layers());
        let mut out = Fixed::default();
        for lo in self.loops.iter().filter(|l| !l.between) {
            let p = &lo.path;
            let (x, half) = (self.x(lo), (PIN + 0.02) * p.pitch);
            for i in (0..p.wheels.len()).filter(|&i| p.wheels[i].teeth == 0) {
                let line = blade_line(p, i);
                let strip = |a: f32, b: f32| -> Vec<Vec2> {
                    // Thinner towards its ends.
                    let n = line.len() - 1;
                    let back = |j: usize| a + (b - a) * (0.45 + 0.55 * (PI * j as f32 / n as f32).sin());
                    let edge = line.iter().map(|&(c, u)| c + u * a).rev().chain(line.iter().enumerate().map(|(j, &(c, u))| c + u * back(j)));
                    edge.collect()
                };
                let face = PLATE * p.pitch + 0.0001;
                // Nylon on a cast backing.
                out.faces.append(&plate(&strip(face, face + 0.0022 * k), &[], x - half, x + half, 0.0003 * k));
                out.backs.append(&plate(&strip(face + 0.0011 * k, self.thick(p)), &[], x - 0.75 * half, x + 0.75 * half, 0.0004 * k));
                let n = line.len();
                let at = |j: usize, up: f32| line[j].0 + line[j].1 * up;
                let stud = |c: Vec2, r: f32, z1: f32| moved(&turned(&[(0.0, l.plate - 0.001 * k), (r, l.plate - 0.001 * k), (r, z1), (0.0, z1)], 0.0003 * k), c.extend(0.0));
                let screw = |c: Vec2| {
                    let mut m = stud(c, 0.0036 * k, x + 0.75 * half);
                    m.append(&moved(&crate::parts::bolt(0.0062 * k), c.extend(x + 0.75 * half)));
                    m
                };
                let middle = face + 0.0030 * k;
                if p.wheels[i].role == Role::Idler {
                    out.mounts.append(&screw(at(n / 4, middle)));
                    out.mounts.append(&screw(at(3 * n / 4, middle)));
                } else {
                    // Pivot near the crankshaft, plunger of the tensioner near the head, through the wall of the tunnel.
                    out.mounts.append(&screw(at(n / 12, face + 0.0022 * k)));
                    let j = 2 * n / 3;
                    let (c, u) = (at(j, self.thick(p) - 0.0006 * k), line[j].1);
                    let frame = Mat4::from_cols(Vec4::new(-u.y, u.x, 0.0, 0.0), Vec4::Z, Vec4::new(u.x, u.y, 0.0, 0.0), Vec4::new(c.x, c.y, x, 1.0));
                    let rod = turned(&[(0.0, 0.0), (0.0030 * k, 0.0), (0.0030 * k, 0.012 * k), (0.0, 0.012 * k)], 0.0005 * k);
                    out.mounts.append(&rod.transformed(frame));
                }
            }
        }
        // Cover around the crankshaft, with its screws.
        let (z0, z1, eye) = (l.front - 0.0006 * k, l.nose, self.nose() + 0.0025 * k);
        out.cover = turned(&[(eye, z0), (radius, z0), (radius, z1 - 0.0016 * k), (radius - 0.0016 * k, z1), (eye + 0.0060 * k, z1), (eye, z1 - 0.0016 * k)], 0.0010 * k);
        for i in 0..8 {
            let c = Vec2::from_angle(TAU * (i as f32 + 0.5) / 8.0) * (radius - 0.0072 * k);
            out.screws.append(&moved(&crate::parts::bolt(0.0070 * k), c.extend(z1)));
        }
        let world = Mat4::from_translation(Vec3::X * x0) * tp::flat();
        for m in [&mut out.faces, &mut out.backs, &mut out.mounts, &mut out.cover, &mut out.screws] {
            *m = m.transformed(world);
        }
        out
    }
}

/// Most teeth that the crankshaft sprocket can have for those of the camshafts, twice as large, to keep 1.5 mm apart.
fn most(cams: &[(Role, Vec2)], pitch: f32, k: f32) -> usize {
    let gap = cams.windows(2).map(|c| c[0].1.distance(c[1].1)).fold(f32::MAX, f32::min);
    // The plates of the chain stand out of the sprockets more than the teeth.
    (((gap - 0.0015 * k - 2.0 * PLATE * pitch) * PI / pitch / 2.0) as usize).min(CRANK_TEETH[1])
}

/// Camshafts of a bank in the plane of the drive, in the way of the chain.
fn shafts(d: &Dims, bank: usize, cams: &[Cam]) -> Vec<(Role, Vec2)> {
    let mut l: Vec<_> = cams.iter().enumerate().map(|(cam, c)| (Role::Cam { bank, cam }, shaft(d, bank, c))).collect();
    let across = Vec2::from_angle(d.tilt[bank]);
    l.sort_by(|a, b| a.1.dot(across).total_cmp(&b.1.dot(across)));
    l
}

/// Pitch line along blade `i` of a chain, a little beyond what the chain touches, with the direction of its back.
fn blade_line(p: &Belt, i: usize) -> Vec<(Vec2, Vec2)> {
    let w = p.wheels[i];
    let (from, arc) = p.arc(i);
    let a0 = (p.at(from).0 - w.c).to_angle();
    let over = 0.10;
    (0..=36).map(|j| {
        let s = (j as f32 / 36.0 * (1.0 + 2.0 * over) - over) * arc;
        let u = Vec2::from_angle(a0 + w.way() * s / w.r);
        (w.c + u * w.r, -u)
    }).collect()
}

/// Fixed parts of the chains, in the world frame.
#[derive(Debug, Clone, Default)]
pub struct Fixed {
    /// Nylon faces of the blades.
    pub faces: Mesh,
    /// Their backs.
    pub backs: Mesh,
    /// Screws of the blades and plunger of the tensioner.
    pub mounts: Mesh,
    /// Cover around the crankshaft.
    pub cover: Mesh,
    /// Its screws.
    pub screws: Mesh,
}

/// Plate of a link around its two holes, waisted between them.
fn eight(p: f32) -> Vec<Vec2> {
    let h = PLATE * p;
    let side = |x: f32| h * (1.0 - 0.16 * (PI * x / p).sin().max(0.0));
    let end = |c: f32, from: f32| (0..=10).map(move |i| Vec2::new(c, 0.0) + Vec2::from_angle(from + PI * i as f32 / 10.0) * h);
    let (mut l, n): (Vec<Vec2>, _) = (end(p, -0.5 * PI).collect(), 8);
    l.extend((1..n).map(|i| p * (1.0 - i as f32 / n as f32)).map(|x| Vec2::new(x, side(x))));
    l.extend(end(0.0, 0.5 * PI));
    l.extend((1..n).map(|i| p * i as f32 / n as f32).map(|x| Vec2::new(x, -side(x))));
    l
}

/// Inner link (its plates and rollers) then outer link (its plates and pins) of a chain of pitch `p`: from the first pin
/// along +x, the middle of the chain at z = 0.
pub fn links(p: f32) -> [Mesh; 2] {
    let both = |z: [f32; 2], more: &dyn Fn(f32) -> Mesh| {
        let mut m = plate(&eight(p), &[], z[0] * p, z[1] * p, 0.03 * p);
        m.append(&plate(&eight(p), &[], -z[1] * p, -z[0] * p, 0.03 * p));
        for x in [0.0, p] {
            m.append(&moved(&more(x), Vec3::X * x));
        }
        m
    };
    let drum = |r: f32, h: f32| Mesh::lathe_soft(&[(0.0, -h * p), (r * p, -h * p), (r * p, h * p), (0.0, h * p)], 20, 0.02 * p);
    [both(INNER, &|_| drum(ROLLER, INNER[0] - 0.01)), both(OUTER, &|_| drum(0.17, PIN))]
}

/// Place of the link that starts at path length `s`, the middle of the chain at `x`.
pub fn link_pose(path: &Belt, s: f32, x: f32) -> Mat4 {
    let (a, b) = (path.at(s).0, path.at(s + path.pitch).0);
    let t = (b - a).normalize_or(Vec2::X);
    let n = t.perp();
    Mat4::from_cols(Vec4::new(0.0, t.x, t.y, 0.0), Vec4::new(0.0, n.x, n.y, 0.0), Vec4::X, Vec4::new(x, a.x, a.y, 1.0))
}

/// Links that are coloured to time the engine, by their number from the origin of the path: outer ones, on the sprockets.
pub fn timed(l: &Loop) -> Vec<usize> {
    let p = &l.path;
    let n = p.teeth();
    p.wheels.iter().enumerate().filter(|(_, w)| w.teeth > 0).map(|(i, w)| {
        let s = p.tooth_towards(i, w.c.normalize_or(-Vec2::Y));
        let j = (s / p.pitch).round() as usize;
        (j - j % 2) % n
    }).collect()
}

/// Outline of a sprocket, a roller at angle 0.
fn teeth(w: &Wheel, p: f32) -> Vec<Vec2> {
    let seat = (ROLLER + 0.012) * p;
    (0..w.teeth).flat_map(|i| {
        let a = TAU * i as f32 / w.teeth as f32;
        // Around the roller, then the tip.
        let bed = (-4..=4).map(move |j| { let f = j as f32 * 0.30; Vec2::new(w.r - seat * f.cos(), seat * f.sin()) });
        let (r, h) = (w.r + TIP * p, 0.5 * p / w.r);
        let tip = [-0.07f32, 0.07].map(|e| Vec2::from_angle(h + e * p / w.r) * r);
        bed.chain(tip).map(move |q| Vec2::from_angle(a).rotate(q))
    }).collect()
}

/// Sprocket of a wheel, from z = 0 to its width [`width`]; `shaft`: radius of its shaft; `mark`: its timing mark.
pub fn sprocket(w: &Wheel, p: f32, shaft: f32, k: f32, mark: f32) -> Sprocket {
    let (gear, root) = (teeth(w, p), w.r - (ROLLER + 0.03) * p);
    if w.role == Role::Crank {
        tp::crank_wheel(&gear, root, None, width(p), shaft, k, mark)
    } else {
        tp::cam_wheel(&gear, root, width(p), shaft, k, Some(mark))
    }
}

/// Width of the teeth.
pub fn width(p: f32) -> f32 {
    0.44 * p
}

/// Boxes around the walls of the chains: `(world to box, corners)`.
pub fn boxes(chains: &Chains, tilt: &[f32], x0: f32, crank: f32) -> Vec<(Mat4, Vec3, Vec3)> {
    let front = chains.layers().front;
    chains.edges(crank).iter().zip(tilt).map(|(edge, &tau)| {
        let inv = bank_frame(tau, x0).inverse();
        let (lo, hi) = edge.iter().map(|p| inv.transform_point3(Vec3::new(x0, p.x, p.y))).fold((Vec3::MAX, Vec3::MIN), |(l, h), p| (l.min(p), h.max(p)));
        (inv, Vec3::new(lo.x, -front, lo.z), Vec3::new(hi.x, 0.0, hi.z))
    }).collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::casing::Casing;
    use crate::sdf::outline_distance;
    use sim_core::engine::config::{CamDrive, ValveDrive};
    use sim_core::engine::{Engine, EngineConfig};

    /// Every four-stroke engine delivered or measured, with both drives of its valves and both of its camshafts.
    fn plans() -> Vec<(String, Dims, HeadPlan)> {
        let root = format!("{}/../..", env!("CARGO_MANIFEST_DIR"));
        let list = |d: &str| std::fs::read_dir(format!("{root}/{d}")).unwrap().map(|f| f.unwrap().path()).collect::<Vec<_>>();
        let files: Vec<_> = list("presets").into_iter().chain(list("validation").into_iter().map(|p| p.join("engine.toml")).filter(|p| p.exists())).collect();
        let mut out = Vec::new();
        for f in files {
            let mut g = Engine::new(EngineConfig::load(&f).unwrap(), 300.0).unwrap().geometry();
            for (valves, cams) in [(ValveDrive::Finger, CamDrive::Chain), (ValveDrive::Bucket, CamDrive::Chain), (ValveDrive::Finger, CamDrive::Belt)] {
                (g.valve_drive, g.cam_drive) = (valves, cams);
                let mut d = Dims::new(&g);
                let plan = crate::engine_parts::fit_head(&g, &mut d);
                if !plan.cams.is_empty() {
                    let name = format!("{} {valves:?} {cams:?}", f.strip_prefix(&root).unwrap().display());
                    assert_eq!(plan.chain.is_some(), cams == CamDrive::Chain, "{name}");
                    out.push((name, d, plan));
                }
            }
        }
        assert!(out.len() > 45);
        out
    }

    #[test]
    fn every_engine_has_a_sound_drive_inside_its_castings() {
        let mut bad = String::new();
        for (name, d, plan) in plans() {
            let casing = Casing::new(&d, &plan, 0.1, crate::engine_parts::crank_end(&d)).unwrap();
            // Nothing of the drive reaches the walls.
            let paths: Vec<(&Belt, f32)> = plan.chain.iter().flat_map(|c| &c.loops).map(|l| (&l.path, PLATE * l.path.pitch)).chain(plan.drive.iter().flat_map(|t| t.belts()).map(|b| (b, crate::timing::BACK * b.pitch))).collect();
            for (p, back) in paths {
                let least = (0..1000).map(|i| p.at(p.length * i as f32 / 1000.0).0).map(|q| casing.tunnels.iter().map(|t| outline_distance(&t.inner, q)).fold(f32::MAX, f32::min)).fold(f32::MIN, f32::max);
                if least > -back - 0.002 { bad += &format!("{name}: {:.1} mm from the wall\n", -(least + back) * 1e3) }
            }
            let Some(c) = &plan.chain else { continue };
            assert_eq!(c.loops.iter().filter(|l| !l.between).count(), d.tilt.len(), "{name}");
            if c.nose() < 0.005 * c.k { bad += &format!("{name}: nose of {:.1} mm\n", c.nose() * 1e3) }
            for l in &c.loops {
                let p = &l.path;
                let n = p.length / p.pitch;
                // Whole links, an inner one after an outer one.
                if (n - n.round()).abs() > 5e-3 || p.teeth() % 2 != 0 { bad += &format!("{name}: {n} links\n") }
                if (p.pitch / (PITCH * (d.b / 0.070).min(1.0)) - if l.between { 0.75 } else { 1.0 }).abs() > 0.06 { bad += &format!("{name}: pitch of {} mm\n", p.pitch * 1e3) }
                for (i, w) in p.wheels.iter().enumerate() {
                    if w.teeth > 0 && p.held(i) < 4.5 { bad += &format!("{name}: {:?} holds {:.1} teeth\n", w.role, p.held(i)) }
                    if w.teeth == 0 && !(0.03..0.5).contains(&p.wrap(i)) { bad += &format!("{name}: {:?} turns the chain by {}\n", w.role, p.wrap(i)) }
                    // Half speed.
                    assert!(l.between || i == 0 || w.teeth == 0 || w.teeth == 2 * p.wheels[0].teeth);
                    // The rollers fall in the gaps.
                    if w.teeth > 0 {
                        let (from, arc) = p.arc(i);
                        let s = (from / p.pitch).ceil() * p.pitch;
                        if s < from + arc {
                            let gaps = ((p.at(s).0 - w.c).to_angle() - p.phase(i)) / TAU * w.teeth as f32;
                            assert!((gaps - gaps.round()).abs() < 0.03, "{name}: {:?} off by {} of a tooth", w.role, gaps - gaps.round());
                        }
                    }
                }
                // The two long parts keep apart.
                let long: Vec<_> = [0, p.wheels.len() - 1].map(|i| p.span(i)).to_vec();
                if !l.between && long[0].1.distance(long[1].0) < 2.5 * PLATE * p.pitch { bad += &format!("{name}: the chain touches itself\n") }
            }
        }
        assert!(bad.is_empty(), "{bad}");
    }
}
