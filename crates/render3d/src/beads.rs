//! The particles as lit beads that the rays of the path tracer meet: read back from the graphics card, then added to
//! the instances of a frame.

use crate::gpu::Gpu;
use crate::particles::{FlowPaths, Particles, STRETCH};
use crate::scene::{Frame, Instance, Material, MeshId};
use glam::{Mat4, Quat, Vec3};

/// Most beads of an image: beyond, they are thinned out.
const MOST: usize = 150_000;
/// Images that a bead takes to vanish.
const VANISH: f32 = 4.0;

/// A bead to draw.
#[derive(Debug, Clone, Copy, Default)]
struct Bead {
    at: Vec3,
    v: Vec3,
    /// Light, cd/m².
    colour: [f32; 3],
    r: f32,
}

/// Particles followed for the path tracer.
pub struct Beads {
    particles: Particles,
    /// Those of the last image read, by particle (radius 0: not seen).
    last: Vec<Bead>,
    /// Those that left at once, and how much of them is left.
    leaving: Vec<(Bead, f32)>,
    time: f64,
    /// Simulated time between the last two images, s.
    dt: f32,
    fresh: bool,
}

/// A number of 0 to 1 that depends on `i` alone.
fn own(i: usize) -> f32 {
    let mut h = (i as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15);
    h = (h ^ (h >> 31)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    ((h ^ (h >> 29)) >> 40) as f32 / 16_777_216.0
}

impl Beads {
    /// Particles in the ducts of `paths`.
    pub fn new(gpu: &Gpu, paths: &FlowPaths) -> Beads {
        let mut particles = Particles::new(gpu, crate::gpu::HDR_FORMAT, None, 1);
        particles.set_paths(gpu, paths);
        Beads { particles, last: Vec::new(), leaving: Vec::new(), time: f64::MIN, dt: 0.0, fresh: false }
    }

    /// Moves the particles to the instant of `frame`.
    pub fn advance(&mut self, gpu: &Gpu, frame: &Frame) {
        let mut enc = gpu.device.create_command_encoder(&wgpu::CommandEncoderDescriptor { label: Some("beads") });
        self.particles.advance(gpu, &mut enc, &frame.flow, &frame.gas, &frame.particles);
        gpu.queue.submit([enc.finish()]);
        if frame.flow.time != self.time {
            let dt = (frame.flow.time - self.time) as f32;
            self.dt = if (0.0..0.2).contains(&dt) { dt } else { 0.0 };
            self.time = frame.flow.time;
        }
        self.fresh = true;
    }

    /// Reads the beads of the last instant; returns how many are elsewhere than their speed takes them.
    pub fn read(&mut self, gpu: &Gpu, frame: &Frame) -> usize {
        if !std::mem::take(&mut self.fresh) {
            return 0;
        }
        let o = &frame.particles;
        if !o.on || !o.beads {
            self.last.clear();
            self.leaving.clear();
            return 0;
        }
        self.leaving.retain_mut(|l| {
            l.1 -= 1.0 / VANISH;
            l.1 > 0.0
        });
        let read = self.particles.read(gpu);
        if self.last.len() != read.len() {
            self.last = vec![Bead::default(); read.len()];
        }
        let revolution = if frame.flow.omega.abs() > 1.0 { std::f32::consts::TAU / frame.flow.omega.abs() } else { 0.1 };
        let life = o.life.max(0.1) * revolution;
        let mut jumps = 0;
        for (i, (p, last)) in read.iter().zip(&mut self.last).enumerate() {
            let left = (p[2][3] / life).clamp(0.0, 1.0);
            let droplet = i >= o.count as usize;
            let r = o.size_mm * 1e-3 * p[3][3].clamp(0.0, 1.0) * if droplet { 0.95 * left.sqrt() } else { (0.65 + 0.7 * own(i)) * (8.0 * left).min(1.0) };
            let light = if droplet { 0.9 } else { 0.6 } / 0.72;
            let new = Bead { at: Vec3::new(p[1][0], p[1][1], p[1][2]), v: Vec3::new(p[2][0], p[2][1], p[2][2]), colour: [p[3][0], p[3][1], p[3][2]].map(|c| c * light), r };
            let jumped = r > 0.0 && last.r > 0.0 && last.at.distance(new.at) > 0.004 + 3.0 * new.v.length().max(last.v.length()) * self.dt;
            jumps += usize::from(jumped);
            if last.r > 0.15e-3 * o.size_mm && (r <= 0.0 || jumped) {
                self.leaving.push((*last, 1.0));
            }
            *last = new;
        }
        jumps
    }

    /// Adds the beads to an image seen from `camera`. `mesh`: a sphere of radius 1 ([`crate::EngineScene::bead`]).
    /// `shutter`: simulated time during which they draw their way, s (`None`: from the length of the trails).
    /// `kept`: how much of a bead is kept, 0 to 1, for its place and its height over the section plane, m.
    pub fn add_to(&self, frame: &mut Frame, mesh: MeshId, shutter: Option<f32>, kept: impl Fn(Vec3, f32) -> f32) {
        let white = frame.gas.b[3].max(1e-6);
        let half = 0.5 * shutter.unwrap_or(STRETCH * self.dt * frame.particles.trail);
        let plane = frame.plane;
        let thin = self.last.len().div_ceil(MOST).max(1);
        let all = self.last.iter().step_by(thin).map(|b| (b, 1.0)).chain(self.leaving.iter().map(|l| (&l.0, l.1)));
        frame.instances.extend(all.filter_map(|(b, left)| {
            let ahead = plane.map_or(-1.0, |q| q.truncate().dot(b.at) + q.w);
            let r = b.r * left * kept(b.at, ahead);
            if r < 2e-5 {
                return None;
            }
            // The flow dims away from the section, for its depth to be read.
            let near = if plane.is_some() { 0.2 + 0.8 * (ahead.min(0.0) / 0.018).exp() } else { 1.0 };
            let mut m = Material::dielectric(b.colour.map(|c| (0.8 * c / white).clamp(0.0, 1.0)), 0.25);
            m.emission = b.colour.map(|c| c * near);
            let turn = Quat::from_rotation_arc(Vec3::Z, b.v.try_normalize().unwrap_or(Vec3::Z));
            let long = (half * b.v.length()).min(r);
            Some(Instance { mesh, transform: Mat4::from_scale_rotation_translation(Vec3::new(r, r, r + long), turn, b.at), material: m, clip: None, cells: None, bore: [0.0; 2] })
        }));
    }
}

/// What the section leaves of the beads, for [`Beads::add_to`]: all of them, or those of the kept half.
pub fn by_the_section(cut: bool) -> impl Fn(Vec3, f32) -> f32 {
    move |_, ahead| if cut { (1.0 - (ahead + 0.0005) / 0.003).clamp(0.0, 1.0) } else { 1.0 }
}
