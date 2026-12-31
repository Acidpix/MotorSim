//! GPU particles carried by the simulated gas flow: a compute pass moves them, a draw pass shows
//! them as short trails. Their clock is the simulated time, so they slow down, stop and flow back
//! with the simulation.

use crate::blackbody::emission_rgb;
use crate::gas::{GasFrame, MAX_CYLINDERS};
use crate::engine_parts::InjectorSite;
use crate::gpu::Gpu;
use crate::route::{Layout, arc_fractions};
use crate::scene::{Dims, Palette};
use glam::{Mat4, Vec3, Vec4};
use serde::{Deserialize, Serialize};
use sim_core::engine::sim::SprayPulse;
use sim_core::engine::snapshot::{CrankcaseSample, CylinderSample, EngineGeometry, EngineSnapshot, InjectorGeom, InjectorPlace, LinkGeom};
use sim_core::twostroke::PortKind;

/// Most particles.
pub const MAX_PARTICLES: u32 = 500_000;
const NODES: usize = 64;
/// Longest way of the gas shown between two images, m, and its longest turn, rad or cells: beyond, the eye cannot tell
/// where a particle went, and only a part of the way is shown **[S]**.
const LONGEST: f32 = 0.05;
const LONGEST_TURN: f32 = 0.5;
/// Most valves of a cylinder (the size of the shader's array).
pub const MAX_VALVES: usize = 12;
/// Depth of the pass of [`Particles::over_depth`], in which the beads hide one another.
pub const OVER_DEPTH: wgpu::TextureFormat = wgpu::TextureFormat::Depth32Float;
/// Samples of that pass: the layer is not smoothed by the past images as the traced one is.
pub const OVER_SAMPLES: u32 = 4;
/// Share of the way done in one image that a lit bead is drawn out along, for a trail of 1 **[S]**.
pub const STRETCH: f32 = 0.15;
/// Bytes of a particle.
const PARTICLE: u64 = 96;

/// Colours of the lit beads in the real look, by the temperature of the gas **[S]**, linear.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct ParticleColours {
    /// Up to about 330 K.
    pub fresh: [f32; 3],
    /// At 590 K.
    pub warm: [f32; 3],
    /// From 850 to 1300 K.
    pub hot: [f32; 3],
    /// From 2500 K.
    pub flame: [f32; 3],
    /// Fuel, vapour and droplets.
    pub fuel: [f32; 3],
}

impl Default for ParticleColours {
    fn default() -> Self {
        ParticleColours { fresh: [0.02, 0.20, 1.0], warm: [0.45, 0.06, 0.55], hot: [1.0, 0.12, 0.02], flame: [1.0, 0.62 / FLAME, 0.11 / FLAME], fuel: [1.0, 0.72, 0.04] }
    }
}

/// How much brighter than its colour the flame is.
const FLAME: f32 = 1.7;

/// Appearance of the particles.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct ParticleOptions {
    /// Shown.
    pub on: bool,
    /// Number, up to [`MAX_PARTICLES`].
    pub count: u32,
    /// Radius, mm.
    pub size_mm: f32,
    /// Life, crank revolutions.
    pub life: f32,
    /// Turbulent mixing (1: the simulated turbulence).
    pub turbulence: f32,
    /// Trail length, as a fraction of the way done in one image.
    pub trail: f32,
    /// In the cylinders.
    pub cylinders: bool,
    /// In the ducts.
    pub ducts: bool,
    /// The section plane removes them too (by default the flow stays whole).
    pub cut: bool,
    /// Droplets of the injected fuel.
    pub spray: bool,
    /// Share of the particles that are in the cylinders, when the ducts have some too.
    pub inside: f32,
    /// Most droplets, as a share of the number of particles, to which they are added.
    pub droplets: f32,
    /// Lit beads, coloured by the temperature of the gas and by the fuel, instead of faint trails: the air is seen too.
    pub beads: bool,
    /// Colours of the beads.
    pub colours: ParticleColours,
}

impl Default for ParticleOptions {
    fn default() -> Self {
        ParticleOptions { on: true, count: 100_000, size_mm: 0.45, life: 6.0, turbulence: 1.0, trail: 1.0, cylinders: true, ducts: true, cut: false, spray: true, inside: 0.35, droplets: 0.2, beads: true, colours: ParticleColours::default() }
    }
}

#[repr(C)]
#[derive(Debug, Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
struct Pipe {
    info: [f32; 4],
    size: [f32; 4],
    next: [f32; 4],
}

/// Fixed places of the flow: centre lines of the ducts and valves.
#[derive(Debug, Clone, Default)]
pub struct FlowPaths {
    pipes: Vec<Pipe>,
    /// Centre and radius, then frame normal, at `NODES` places per pipe.
    nodes: Vec<[[f32; 4]; 2]>,
    /// Geometry pipe of each entry of `pipes`.
    source: Vec<usize>,
    /// Seat centre (local frame of a cylinder) and head diameter, then axis and stem diameter (negative: exhaust).
    valves: Vec<[[f32; 4]; 2]>,
    /// Displacement of a cylinder, m³.
    displacement: f32,
    nozzle: Option<Nozzle>,
    /// Outlet of the needle jet of each carburettor: pipe, fraction of its length, place in its section; and the
    /// carburettor it is.
    jets: Vec<(usize, [f32; 4])>,
    /// Volume of the ducts, m³.
    volume: f32,
    ported: Option<PortedWays>,
}

/// Ways of the gas through the ports of a two-stroke cylinder, after the pipes in [`FlowPaths::pipes`]: intake, transfers,
/// exhaust.
#[derive(Debug, Clone, Copy)]
struct PortedWays {
    transfers: usize,
    /// Radius of the webs, half width between them, crank axis above the deck, piston crown to its hollow, m.
    shape: [f32; 4],
    /// Section of the intake passage, of the exhaust passage, m².
    sections: [f32; 2],
    /// Length of a transfer duct, m.
    length: f32,
    /// Share of the drawn free space of the crankcase that is in the transfer ducts, at mid stroke.
    share: f32,
    /// Mass that the particles of a cylinder stand for, those outside with it, kg **[S]**.
    mass: f32,
    /// Mouth of the exhaust port in the frame of the gas, radius of the bore, m.
    mouth: [f32; 4],
}

impl PortedWays {
    /// Mean over the cylinder, `high` m of gas under the deck, of the weight that the nearness of the exhaust port gives
    /// to a particle in the shader: divided by it, as much leaves as in the calculation.
    fn nearness(&self, high: f32) -> f32 {
        const N: usize = 6;
        let [x, y, z, rb] = self.mouth;
        let mut sum = 0.0;
        for i in 0..N {
            let r = rb * ((i as f32 + 0.5) / N as f32).sqrt();
            for j in 0..N {
                let (s, c) = ((j as f32 + 0.5) / N as f32 * std::f32::consts::TAU).sin_cos();
                for k in 0..N {
                    let p = Vec3::new(r * c, r * s, -high * (k as f32 + 0.5) / N as f32);
                    sum += (1.9 - 0.75 * p.distance(Vec3::new(x, y, z)) / rb).clamp(0.2, 1.9);
                }
            }
        }
        sum / (N * N * N) as f32
    }
}

/// Where the fuel comes out, and how much.
#[derive(Debug, Clone)]
struct Nozzle {
    geom: InjectorGeom,
    diesel: bool,
    /// Tip and direction of the spray in the frame of a cylinder (direct injection).
    tip: [Vec3; 2],
    /// Pipe, fraction of its length and place in its section, per cylinder (port injection).
    ports: Vec<[f32; 4]>,
}

impl Nozzle {
    /// Number of holes **[S]**: 7 for a diesel (as its flame plumes), 6 in a petrol chamber, 4 in a port.
    fn holes(&self) -> f32 {
        match self.geom.place {
            InjectorPlace::Port(_) => 4.0,
            _ if self.diesel => 7.0,
            _ => 6.0,
        }
    }

    /// Half angle of the cone of the holes about the direction of the spray, rad **[S]**.
    fn ring(&self) -> f32 {
        if self.diesel { 1.29 } else { 0.42 }
    }

    /// Diameter of a hole from the static flow, `ṁ = n C_d π d²/4 √(2ρΔp)`, with `C_d` = 0.8 **[S]**.
    fn hole(&self) -> f64 {
        let (flow, dp) = self.geom.flow;
        let g = (2.0 * self.geom.rho_liquid * dp.max(1.0)).sqrt();
        (4.0 * flow.max(1e-9) / (self.holes() as f64 * 0.8 * std::f64::consts::PI * g)).sqrt()
    }

    /// Speed of the tip of a spray before its break-up, and penetration over √t after it, in gas of density `rho`
    /// (form of Hiroyasu and Arai, SAE 900475; the coefficients could not be checked on the paper **[S]**).
    fn penetration(&self, dp: f64, rho: f64) -> [f32; 2] {
        let dp = dp.max(1e3);
        [(0.39 * (2.0 * dp / self.geom.rho_liquid).sqrt()) as f32, (2.95 * (dp / rho.max(0.05)).powf(0.25) * self.hole().sqrt()) as f32]
    }

    /// Share of a droplet that evaporates each second in gas at `t`, by the d² law: `K/d²`, `K = 8k/(ρ c_p) ln(1+B)`,
    /// `B = c_p (T − T_boil)/h_fg`. Droplets of 100 µm in a port, 15 µm in a petrol chamber, 10 µm in a diesel, and round
    /// properties of the gas and the fuels **[S]**: it only decides how long they are seen, the simulation evaporates the
    /// fuel at once.
    fn evaporation(&self, t: f64) -> f32 {
        let d = match self.geom.place {
            InjectorPlace::Port(_) => 100e-6,
            _ if self.diesel => 10e-6,
            _ => 15e-6,
        };
        let boil = if self.diesel { 490.0 } else { 370.0 };
        let b = (1100.0 * (t - boil) / 3.0e5).max(0.02);
        (8.0 * 0.05 / (self.geom.rho_liquid * 1100.0) * (1.0 + b).ln() / (d * d)) as f32
    }
}

impl FlowPaths {
    /// Pipes that end at valves, and which end (0 left, 1 right).
    #[cfg(test)]
    pub(crate) fn valve_ends(&self) -> Vec<(usize, f32)> {
        self.pipes.iter().enumerate().filter(|(_, p)| p.size[2] != 0.0).map(|(k, p)| (k, if p.size[2] > 0.0 { 1.0 } else { 0.0 })).collect()
    }

    /// Pipe, fraction of its length and place in its section (`out` of the radius towards `tip`) nearest to `tip`.
    fn place_in(&self, pipe: usize, tip: Vec3, out: f32) -> Option<[f32; 4]> {
        let k = self.source.iter().position(|&s| s == pipe)?;
        let first = self.pipes[k].info[0] as usize;
        let nodes = &self.nodes[first..first + NODES];
        let centre = |j: usize| Vec3::from_slice(&nodes[j][0]);
        let j = (0..NODES).min_by(|&a, &b| centre(a).distance(tip).total_cmp(&centre(b).distance(tip)))?;
        let ax = (centre((j + 1).min(NODES - 1)) - centre(j.saturating_sub(1))).normalize_or(Vec3::Z);
        let normal = Vec3::from_slice(&nodes[j][1]);
        let side = (tip - centre(j)).reject_from(ax).normalize_or(normal);
        Some([k as f32, j as f32 / (NODES - 1) as f32, out * side.dot(normal), out * side.dot(ax.cross(normal))])
    }

    /// Adds the needle jets of the carburettors, that open at `tips` in the throats.
    pub(crate) fn with_carburettors(mut self, g: &EngineGeometry, tips: &[Option<Vec3>]) -> FlowPaths {
        self.jets = g.carburettors.iter().zip(tips).enumerate().filter_map(|(i, (k, tip))| Some((i, self.place_in(k.outlet.0, (*tip)?, 0.8)?))).take(MAX_CYLINDERS).collect();
        self
    }

    /// Adds the injectors: their places in the world, and that of a direct one in the frame of a cylinder.
    pub(crate) fn with_injectors(mut self, g: &EngineGeometry, sites: &[Option<InjectorSite>], chamber: Option<InjectorSite>) -> FlowPaths {
        let Some(geom) = g.injector else { return self };
        let mut n = Nozzle { geom, diesel: g.diesel, tip: [Vec3::ZERO, -Vec3::Z], ports: Vec::new() };
        match geom.place {
            InjectorPlace::Chamber(_) => {
                let Some(i) = chamber else { return self };
                // A lying nozzle has its holes turned down into the chamber.
                // Those of a leaning diesel nozzle still make a cone about the cylinder axis.
                let dir = if g.diesel { -Vec3::Z } else if i.well { -i.axis } else { (-i.axis - Vec3::Z * 0.45).normalize() };
                n.tip = [i.tip, dir];
            }
            InjectorPlace::Port(_) => {
                for (c, i) in sites.iter().enumerate() {
                    let pipe = g.single_point().map(|s| s.0).or_else(|| g.links.iter().find_map(|l| match l {
                        LinkGeom::Valves { cylinder, exhaust: false, port: (p, _) } if *cylinder == c => Some(*p),
                        _ => None,
                    }));
                    let at = i.zip(pipe).and_then(|(i, p)| self.place_in(p, i.tip, 0.9));
                    let Some(at) = at else { return self };
                    n.ports.push(at);
                }
            }
        }
        self.nozzle = Some(n);
        self
    }

    /// Reads the placed ducts.
    pub fn new(g: &EngineGeometry, d: &Dims, layout: &Layout) -> FlowPaths {
        let mut f = FlowPaths { displacement: (0.25 * std::f64::consts::PI * g.bore * g.bore * g.stroke).max(1e-9) as f32, ..Default::default() };
        for v in g.valves.iter().take(MAX_VALVES) {
            let (x, y) = (v.x as f32, v.y as f32);
            let seat = Vec3::new(x, y, d.roof_at(g.roof, x, y));
            let stem = v.stem_diameter as f32 * if v.exhaust { -1.0 } else { 1.0 };
            f.valves.push([seat.extend(v.head_diameter as f32).to_array(), d.roof_axis(g.roof, x, y).extend(stem).to_array()]);
        }
        let mut cell = 0usize;
        let mut acc = 0.0f32;
        for (k, p) in layout.pipes.iter().enumerate() {
            let n = g.pipes[k].n_cells.max(1);
            if let Some(p) = p.as_ref().filter(|p| p.path.len() > 1) {
                let len = crate::route::length(&p.path).max(1e-3);
                let s = arc_fractions(&p.path);
                let first = f.nodes.len();
                let mut normal = (p.path[1] - p.path[0]).normalize_or(Vec3::Z).any_orthonormal_vector();
                for i in 0..NODES {
                    let x = i as f32 / (NODES - 1) as f32;
                    let j = s.partition_point(|&v| v < x).clamp(1, s.len() - 1);
                    let t = ((x - s[j - 1]) / (s[j] - s[j - 1]).max(1e-9)).clamp(0.0, 1.0);
                    let c = p.path[j - 1].lerp(p.path[j], t);
                    let ax = (p.path[j] - p.path[j - 1]).normalize_or(Vec3::Z);
                    normal = (normal - ax * normal.dot(ax)).normalize_or(ax.any_orthonormal_vector());
                    let r = 0.5 * (p.d[0] + (p.d[1] - p.d[0]) * x);
                    f.nodes.push([c.extend(r).to_array(), normal.extend(0.0).to_array()]);
                }
                // A port cast in a head ends at the seats of the valves.
                let (end, of) = g.links.iter().find_map(|l| match l {
                    LinkGeom::Valves { cylinder, exhaust, port: (q, right) } if *q == k && p.head_port => Some((if *right { 1.0 } else { -1.0 }, (2 * cylinder + usize::from(*exhaust)) as f32)),
                    _ => None,
                }).unwrap_or((0.0, 0.0));
                // Share by inner surface: thin pipes stay readable next to the big ones.
                acc += len * 0.5 * (p.d[0] + p.d[1]);
                f.pipes.push(Pipe { info: [first as f32, cell as f32, n as f32, acc], size: [len, 0.0, end, of], next: [-1.0; 4] });
                f.volume += std::f32::consts::PI / 12.0 * len * (p.d[0] * p.d[0] + p.d[0] * p.d[1] + p.d[1] * p.d[1]);
                f.source.push(k);
            }
            cell += n;
        }
        // Two ends that face each other: the particles go from one pipe to the other.
        for l in &g.links {
            let (a, b) = match l {
                LinkGeom::Junction { ports } if ports.len() == 2 => (ports[0], ports[1]),
                LinkGeom::Throttle { a, b } | LinkGeom::Filter { a, b } | LinkGeom::Orifice { a, b } | LinkGeom::Turbo { a, b, .. } => (*a, *b),
                _ => continue,
            };
            let at = |e: (usize, bool)| f.source.iter().position(|&k| k == e.0);
            if let (Some(i), Some(j)) = (at(a), at(b)) {
                for (i, from, j, to) in [(i, a.1, j, b.1), (j, b.1, i, a.1)] {
                    let k = 2 * usize::from(from);
                    f.pipes[i].next[k] = j as f32;
                    f.pipes[i].next[k + 1] = f32::from(to);
                }
            }
        }
        for p in &mut f.pipes {
            p.info[3] /= acc.max(1e-9);
            // The data colours follow the cells in the same buffer.
            p.size[1] = cell as f32;
        }
        f.add_ways(g, d, cell);
        f
    }

    /// Adds the ways through the ports of a two-stroke, in the frame of the gas of a cylinder (bore axis at the deck, exhaust
    /// towards +x). The normals lie across the ducts, with the half width there; the radii are the other half width.
    fn add_ways(&mut self, g: &EngineGeometry, d: &Dims, cell: usize) {
        let Some(t) = &g.two_stroke else { return };
        let ways = crate::two_stroke::ways(g, d);
        let length = |w: &crate::two_stroke::Way| crate::route::length(&w.line).max(1e-3);
        let section = |w: &crate::two_stroke::Way| { let [a, b] = w.half[w.half.len() / 2]; std::f32::consts::PI * a * b };
        let transfers = ways.len() - 2;
        let (rc, slab) = (0.98 * d.rc, 0.45 * d.pl);
        let hollow = 0.10 * d.b;
        // The free space the particles are drawn in, at mid stroke.
        let top = (d.l + d.pin_to_crown - hollow - 0.9 * rc).max(0.0);
        let space = std::f32::consts::PI * (rc * rc * std::f32::consts::FRAC_PI_2 * slab + (0.45 * d.b).powi(2) * top);
        let ducts: f32 = ways[1..=transfers].iter().map(|w| length(w) * section(w)).sum();
        self.ported = Some(PortedWays {
            transfers,
            shape: [rc, slab, -d.deck, hollow],
            sections: [section(&ways[0]), section(&ways[transfers + 1])],
            length: ways[1..=transfers].iter().map(length).sum::<f32>() / transfers.max(1) as f32,
            share: ducts / (ducts + space).max(1e-9),
            mass: 1.35 * 1.18 * (t.crankcase as f32 + 2.0 * self.displacement),
            mouth: ways[transfers + 1].line[0].extend(0.5 * d.b).to_array(),
        });
        for w in &ways {
            let first = self.nodes.len();
            let s = arc_fractions(&w.line);
            for i in 0..NODES {
                let x = i as f32 / (NODES - 1) as f32;
                let j = s.partition_point(|&v| v < x).clamp(1, s.len() - 1);
                let t = ((x - s[j - 1]) / (s[j] - s[j - 1]).max(1e-9)).clamp(0.0, 1.0);
                let half = |k: usize| w.half[j - 1][k] + (w.half[j][k] - w.half[j - 1][k]) * t;
                self.nodes.push([w.line[j - 1].lerp(w.line[j], t).extend(half(1)).to_array(), w.across.extend(half(0)).to_array()]);
            }
            self.pipes.push(Pipe { info: [first as f32, 0.0, 1.0, 1.0], size: [length(w), cell as f32, 0.0, 0.0], next: [-1.0; 4] });
        }
    }
}

/// Flow at an instant.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct FlowFrame {
    /// Simulated time, s.
    pub time: f64,
    /// Crank speed, rad/s.
    pub omega: f32,
    /// Velocity, temperature, fuel and burned fractions of every pipe cell.
    pub cells: Vec<[f32; 4]>,
    /// Way gone by the gas of every cell since the start, m: between two images it moves by the difference.
    pub ways: Vec<f64>,
    /// Pipe ends (left, right) that let no gas through: shut valves, walls.
    pub shut: Vec<[bool; 2]>,
    /// Per cylinder: speed into it through the intake and the exhaust valves (m/s, negative: out), crank speed (rad/s),
    /// upward speed of the crown (m/s).
    pub cylinders: Vec<[f32; 4]>,
    /// Per cylinder: swirl (rad/s), rate of the tumble cell (1/s), turbulence intensity (m/s), eddy viscosity (m²/s).
    pub motion: Vec<[f32; 4]>,
    /// Lifts of the valves of every cylinder, m.
    pub lifts: Vec<[f32; MAX_VALVES]>,
    /// Last openings of the injector of every cylinder, with the density (kg/m³) and temperature (K) of the gas in front
    /// of it.
    pub sprays: Vec<(Vec<SprayPulse>, f64, f64)>,
    /// Fuel that leaves the jets of each carburettor, over that of a full filling of its cylinders, 1/s.
    pub jets: Vec<f32>,
    /// Data colour of every pipe cell, in the order of `cells`; empty in the real look.
    pub colours: Vec<[f32; 4]>,
    /// Data colours of the unburned and burned zones of every cylinder.
    pub zones: Vec<[[f32; 4]; 2]>,
    /// Gas about the ports of every cylinder of a two-stroke.
    pub ported: Vec<PortedGas>,
}

/// Volumes and ports of a two-stroke cylinder at an instant.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct PortedGas {
    /// Under the piston, and what has gone through the ports since the start.
    pub crankcase: CrankcaseSample,
    /// Mass (kg), density (kg/m³), temperature (K), fuel and burned fractions of the cylinder.
    pub cylinder: [f32; 5],
    /// Temperature and fuel fraction of its fresh charge, temperature of its burned gas.
    pub parts: [f32; 3],
    /// Temperature and burned fraction in the exhaust duct at the port.
    pub outside: [f32; 2],
    /// Open area of the transfers, m².
    pub transfers: f32,
    /// Data colours: crankcase, fresh charge, burned gas.
    pub tones: [[f32; 4]; 3],
}

impl PortedGas {
    fn new(g: &EngineGeometry, s: &EngineSnapshot, k: usize, c: &CylinderSample) -> Option<PortedGas> {
        let t = g.two_stroke.as_ref()?;
        let cc = c.crankcase?;
        // Fresh charge squeezed from the crankcase to the pressure of the cylinder, and burned gas for the rest of its
        // energy **[S]**: the calculation has one temperature in the cylinder.
        let x = (1.0 - c.y_burned).clamp(0.0, 1.0);
        let fresh = (cc.t * (c.p / cc.p.max(1.0)).max(0.0).powf(0.27)).min(c.t_unburned);
        let burned = if x < 0.98 { ((c.t_unburned - x * fresh) / (1.0 - x)).clamp(c.t_unburned, 2.5 * c.t_unburned) } else { c.t_unburned };
        let outside = g.links.iter().find_map(|l| match l {
            LinkGeom::Valves { cylinder, exhaust: true, port: (p, right) } if *cylinder == k => { let v = s.pipes.get(*p)?; if *right { v.last() } else { v.first() } }
            _ => None,
        }).map_or([c.t_unburned, 1.0], |c| [c.t, c.y_burned]);
        let area: f64 = t.ports.iter().filter(|p| p.kind == PortKind::Transfer).map(|p| p.area(c.piston_from_tdc, 0.0)).sum();
        Some(PortedGas {
            crankcase: cc,
            cylinder: [c.density * c.volume, c.density, c.t_unburned, c.y_fuel, c.y_burned].map(|v| v as f32),
            parts: [fresh, (c.y_fuel / x.max(0.05)).min(cc.y_fuel.max(c.y_fuel)), burned].map(|v| v as f32),
            outside: outside.map(|v| v as f32),
            transfers: area as f32,
            tones: [[0.0; 4]; 3],
        })
    }
}

impl FlowFrame {
    /// Reads a snapshot.
    pub fn new(g: &EngineGeometry, s: &EngineSnapshot) -> FlowFrame {
        let (mut cells, mut ways) = (Vec::new(), Vec::new());
        for (k, p) in g.pipes.iter().enumerate() {
            let n = p.n_cells.max(1);
            let src = s.pipes.get(k).map(|v| v.as_slice()).unwrap_or(&[]);
            for i in 0..n {
                cells.push(match src.get((i * src.len() / n).min(src.len().saturating_sub(1))) {
                    Some(c) => [c.u as f32, c.t as f32, c.y_fuel as f32, c.y_burned as f32].map(|v| if v.is_finite() { v } else { 0.0 }),
                    None => [0.0, 300.0, 0.0, 0.0],
                });
                ways.push(src.get((i * src.len() / n).min(src.len().saturating_sub(1))).map_or(0.0, |c| c.way));
            }
        }
        let mut shut = vec![[false; 2]; g.pipes.len()];
        for l in &g.links {
            let (closed, (p, right)) = match l {
                LinkGeom::Valves { cylinder, exhaust, port } => (s.cylinders.get(*cylinder).is_some_and(|c| c.shut[usize::from(*exhaust)]), *port),
                LinkGeom::Closed { port } => (true, *port),
                _ => continue,
            };
            if let Some(e) = shut.get_mut(p) {
                e[usize::from(right)] = closed;
            }
        }
        let fin = |x: f64| if x.is_finite() { x as f32 } else { 0.0 };
        let (r, l) = (0.5 * g.stroke, g.rod_length);
        // Height of the piston at the crank angle `a` after TDC.
        let height = |a: f64| r * a.cos() + (l * l - (r * a.sin() - g.pin_offset).powi(2)).max(0.0).sqrt();
        let mut cylinders: Vec<[f32; 4]> = s
            .cylinders
            .iter()
            .map(|c| {
                let a = c.angle_atdc_deg.to_radians();
                [fin(c.valve_jets[0]), fin(c.valve_jets[1]), fin(s.omega), fin((height(a + 1e-4) - height(a - 1e-4)) / 2e-4 * s.omega)]
            })
            .collect();
        cylinders.resize(g.cylinders.len(), [0.0; 4]);
        let motion = s
            .cylinders
            .iter()
            .map(|c| {
                // A π/(B H), with the mean height H of the cell.
                let h = c.volume / (0.25 * std::f64::consts::PI * g.bore * g.bore);
                [c.swirl, if h > 0.0 { c.tumble * std::f64::consts::PI / (g.bore * h) } else { 0.0 }, c.u_prime, c.nu_t].map(fin)
            })
            .collect();
        let lifts = s.cylinders.iter().map(|c| std::array::from_fn(|v| c.valve_lifts.get(v).map_or(0.0, |&x| fin(x).max(0.0)))).collect();
        let sprays = s
            .cylinders
            .iter()
            .map(|c| {
                let (rho, t) = if matches!(g.injector.map(|i| i.place), Some(InjectorPlace::Port(_))) { (1.0, c.t_unburned) } else { (c.density, c.t_unburned) };
                (c.sprays.iter().copied().filter(|p| p.mass > 0.0).collect(), rho, t)
            })
            .collect();
        FlowFrame { time: s.time, omega: s.omega as f32, cells, ways, shut, cylinders, motion, lifts, sprays, jets: g.carburettors.iter().zip(&s.jet_flows).map(|(k, &m)| fin(m / k.full_mass.max(1e-9))).collect(), colours: Vec::new(), zones: Vec::new(), ported: s.cylinders.iter().enumerate().filter_map(|(k, c)| PortedGas::new(g, s, k, c)).collect() }
    }

    /// Gives the particles the data colours of the gas that carries them.
    pub fn colour(&mut self, g: &EngineGeometry, s: &EngineSnapshot, pal: &dyn Palette) {
        let rgba = |c: [f32; 3]| [c[0], c[1], c[2], 1.0];
        self.colours.clear();
        for (k, p) in g.pipes.iter().enumerate() {
            let n = p.n_cells.max(1);
            let src = s.pipes.get(k).map(|v| v.as_slice()).unwrap_or(&[]);
            for i in 0..n {
                self.colours.push(src.get((i * src.len() / n).min(src.len().saturating_sub(1))).map_or([0.0; 4], |c| rgba(pal.gas(c.p, c.t, c.y_burned, c.y_fuel))));
            }
        }
        self.zones = s
            .cylinders
            .iter()
            .map(|c| {
                if c.burning {
                    [rgba(pal.gas(c.p, c.t_unburned, 0.0, c.y_fuel)), rgba(pal.gas(c.p, c.t_burned, 1.0, 0.0))]
                } else {
                    [rgba(pal.gas(c.p, c.t_unburned, c.y_burned, c.y_fuel)); 2]
                }
            })
            .collect();
        for (t, c) in self.ported.iter_mut().zip(&s.cylinders) {
            let cc = t.crankcase;
            let [fresh, fuel, burned] = t.parts.map(f64::from);
            t.tones = [pal.gas(cc.p, cc.t, cc.y_burned, cc.y_fuel), pal.gas(c.p, fresh, 0.0, fuel), pal.gas(c.p, burned, 1.0, 0.0)].map(rgba);
        }
    }
}

#[repr(C)]
#[derive(Debug, Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
struct PortedUniform {
    flow: [f32; 4],
    mass: [f32; 4],
    speed: [f32; 4],
    gas: [f32; 4],
    inside: [f32; 4],
    beyond: [f32; 4],
    tone: [[f32; 4]; 3],
}

impl PortedUniform {
    /// `gone`: mass that went through the ports between the two images, kg, in the time `real`, s.
    fn new(w: &PortedWays, t: &PortedGas, gone: [f64; 3], real: f32) -> PortedUniform {
        let cc = &t.crankcase;
        let flow = gone.map(|m| if real > 0.0 { m as f32 / real } else { 0.0 });
        let [mass, density, _, _, burned] = t.cylinder;
        let (under, density) = (((cc.density * cc.volume) as f32).max(1e-9), density.max(0.02));
        let rho = (cc.density as f32).max(0.02);
        let fresh = (1.0 - burned).clamp(0.0, 1.0);
        PortedUniform {
            flow: [flow[0], flow[1], flow[2], w.share],
            mass: [under, mass.max(1e-9), (w.mass - under - mass).max(0.1 * w.mass), fresh],
            // In the transfers, so that as much goes through the drawn duct as the crankcase loses.
            speed: [flow[0] / (rho * w.sections[0]), flow[1] / (under * w.share.max(1e-3)) * w.length, flow[2] / (density * w.sections[1]), (flow[1].abs() / (rho * t.transfers.max(1e-5))).min(400.0)],
            gas: [cc.t as f32, cc.y_fuel as f32, cc.y_burned as f32, (1.0 - cc.leaving[1] as f32).clamp(0.0, 1.0)],
            inside: [t.parts[0], t.parts[1], t.parts[2], t.outside[1]],
            beyond: [t.outside[0], w.nearness(mass / density / (std::f32::consts::PI * w.mouth[3] * w.mouth[3])), 0.0, 0.0],
            tone: t.tones,
        }
    }
}

#[repr(C)]
#[derive(Debug, Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
struct FlowUniform {
    a: [f32; 4],
    b: [f32; 4],
    c: [f32; 4],
    d: [f32; 4],
    cyl: [[f32; 4]; MAX_CYLINDERS],
    body: [[f32; 4]; 72],
    tone: [[[f32; 4]; 2]; MAX_CYLINDERS],
    motion: [[f32; 4]; MAX_CYLINDERS],
    valve: [[[f32; 4]; 2]; MAX_VALVES],
    lift: [[f32; MAX_VALVES]; MAX_CYLINDERS],
    e: [f32; 4],
    nozzle: [[f32; 4]; 2],
    port: [[f32; 4]; MAX_CYLINDERS],
    spray: [[[f32; 4]; 4]; MAX_CYLINDERS],
    f: [f32; 4],
    colours: [[f32; 4]; 5],
    shape: [f32; 4],
    ported: [PortedUniform; MAX_CYLINDERS],
}

#[repr(C)]
#[derive(Debug, Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
struct ViewUniform {
    view_proj: [[f32; 4]; 4],
    camera: [f32; 4],
    plane: [f32; 4],
    opts: [f32; 4],
    fwd: [f32; 4],
}

/// Part of the time `real` between two images that is shown, s: all of it in slow motion. At full speed the gas runs
/// through a whole pipe between two images; the particles then go the right way, but more slowly than the gas.
fn shown_time(real: f32, cells: &[[f32; 4]], motion: &[[f32; 4]]) -> f32 {
    let u = cells.iter().map(|c| c[0].abs()).chain(motion.iter().map(|m| m[2])).fold(0.0, f32::max);
    let turn = motion.iter().map(|m| m[0].abs().max(m[1].abs())).fold(0.0, f32::max);
    real.min(LONGEST / u.max(1e-6)).min(LONGEST_TURN / turn.max(1e-6))
}

/// The particle system.
pub struct Particles {
    step: wgpu::ComputePipeline,
    step_layout: wgpu::BindGroupLayout,
    draw: wgpu::RenderPipeline,
    draw_beads: wgpu::RenderPipeline,
    beads: bool,
    draw_layout: wgpu::BindGroupLayout,
    flow: wgpu::Buffer,
    view: wgpu::Buffer,
    gas: wgpu::Buffer,
    parts: Option<(wgpu::Buffer, u32)>,
    nodes: Option<wgpu::Buffer>,
    pipes: Option<wgpu::Buffer>,
    cells: Option<(wgpu::Buffer, usize)>,
    paths: FlowPaths,
    body: [[f32; 4]; 72],
    time: Option<f64>,
    /// Ways of the gas at that instant, and what had gone through the ports of a two-stroke.
    ways: Vec<f64>,
    passed: Vec<[f64; 3]>,
    /// Simulated time between the last two images of different instants, s: the shapes keep it in a pause.
    shutter: f32,
    count: u32,
    /// With the droplets.
    total: u32,
    steps: u32,
}

impl Particles {
    /// Builds the pipelines for a colour target `format` with depth `depth` and `samples` samples.
    pub fn new(gpu: &Gpu, format: wgpu::TextureFormat, depth: Option<wgpu::TextureFormat>, samples: u32) -> Particles {
        Particles::build(gpu, format, depth, samples, false)
    }

    /// For an image whose depth is in a texture (distance along the view axis) instead of a depth
    /// buffer; see [`Particles::view_over`]. The pass has a depth buffer of its own ([`OVER_DEPTH`]).
    pub fn over_depth(gpu: &Gpu, format: wgpu::TextureFormat) -> Particles {
        Particles::build(gpu, format, Some(OVER_DEPTH), OVER_SAMPLES, true)
    }

    fn build(gpu: &Gpu, format: wgpu::TextureFormat, depth: Option<wgpu::TextureFormat>, samples: u32, over: bool) -> Particles {
        let d = &gpu.device;
        let module = |label: &str, src: &str| d.create_shader_module(wgpu::ShaderModuleDescriptor { label: Some(label), source: wgpu::ShaderSource::Wgsl(src.into()) });
        let step_m = module("particle step", concat!(include_str!("shaders/gas.wgsl"), include_str!("shaders/particles.wgsl"), include_str!("shaders/particles_step.wgsl"), include_str!("shaders/particles_ported.wgsl")));
        let draw_m = module("particle draw", if over { concat!(include_str!("shaders/particles.wgsl"), include_str!("shaders/particles_draw.wgsl"), include_str!("shaders/particles_over.wgsl")) } else { concat!(include_str!("shaders/particles.wgsl"), include_str!("shaders/particles_draw.wgsl")) });
        let entry = |binding: u32, visibility: wgpu::ShaderStages, ty: wgpu::BufferBindingType| wgpu::BindGroupLayoutEntry { binding, visibility, ty: wgpu::BindingType::Buffer { ty, has_dynamic_offset: false, min_binding_size: None }, count: None };
        let (uni, ro, rw) = (wgpu::BufferBindingType::Uniform, wgpu::BufferBindingType::Storage { read_only: true }, wgpu::BufferBindingType::Storage { read_only: false });
        let c = wgpu::ShaderStages::COMPUTE;
        let vf = wgpu::ShaderStages::VERTEX_FRAGMENT;
        let step_layout = d.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor { label: Some("particle step"), entries: &[entry(0, c, uni), entry(1, c, rw), entry(2, c, ro), entry(3, c, ro), entry(4, c, ro), entry(5, c, uni)] });
        let mut draw_entries = vec![entry(0, vf, uni), entry(1, wgpu::ShaderStages::VERTEX, ro), entry(2, vf, uni)];
        if over {
            draw_entries.push(wgpu::BindGroupLayoutEntry { binding: 3, visibility: wgpu::ShaderStages::FRAGMENT, ty: wgpu::BindingType::Texture { sample_type: wgpu::TextureSampleType::Float { filterable: false }, view_dimension: wgpu::TextureViewDimension::D2, multisampled: false }, count: None });
        }
        let draw_layout = d.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor { label: Some("particle draw"), entries: &draw_entries });
        let layout = |l: &wgpu::BindGroupLayout| d.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor { label: Some("particles"), bind_group_layouts: &[Some(l)], immediate_size: 0 });
        let step = d.create_compute_pipeline(&wgpu::ComputePipelineDescriptor { label: Some("particle step"), layout: Some(&layout(&step_layout)), module: &step_m, entry_point: Some("step"), compilation_options: Default::default(), cache: None });
        let pipeline = |bead: bool| d.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("particle draw"),
            layout: Some(&layout(&draw_layout)),
            vertex: wgpu::VertexState { module: &draw_m, entry_point: Some(if bead { "vs_bead" } else { "vs" }), buffers: &[], compilation_options: Default::default() },
            fragment: Some(wgpu::FragmentState {
                module: &draw_m,
                entry_point: Some(match (bead, over) { (false, false) => "fs", (false, true) => "fs_over", (true, false) => "fs_bead", (true, true) => "fs_bead_over" }),
                targets: &[Some(wgpu::ColorTargetState { format, blend: (!bead).then_some(wgpu::BlendState::PREMULTIPLIED_ALPHA_BLENDING), write_mask: wgpu::ColorWrites::ALL })],
                compilation_options: Default::default(),
            }),
            primitive: wgpu::PrimitiveState::default(),
            depth_stencil: depth.map(|format| wgpu::DepthStencilState { format, depth_write_enabled: Some(bead), depth_compare: Some(wgpu::CompareFunction::Less), stencil: Default::default(), bias: Default::default() }),
            multisample: wgpu::MultisampleState { count: samples, alpha_to_coverage_enabled: bead && !over && samples > 1, ..Default::default() },
            multiview_mask: None,
            cache: None,
        });
        let buffer = |label: &str, size: usize| d.create_buffer(&wgpu::BufferDescriptor { label: Some(label), size: size as u64, usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST, mapped_at_creation: false });
        let body = std::array::from_fn(|i| { let e = emission_rgb(500.0 + 50.0 * i as f64, 1.0); [e[0], e[1], e[2], 0.0] });
        Particles {
            step,
            step_layout,
            draw: pipeline(false),
            draw_beads: pipeline(true),
            beads: false,
            draw_layout,
            flow: buffer("particle flow", std::mem::size_of::<FlowUniform>()),
            view: buffer("particle view", std::mem::size_of::<ViewUniform>()),
            gas: buffer("particle gases", std::mem::size_of::<GasFrame>()),
            parts: None,
            nodes: None,
            pipes: None,
            cells: None,
            paths: FlowPaths::default(),
            body,
            time: None,
            ways: Vec::new(),
            passed: Vec::new(),
            shutter: 0.0,
            count: 0,
            total: 0,
            steps: 0,
        }
    }

    /// Sets the ducts (after a rebuild); the particles start afresh.
    pub fn set_paths(&mut self, gpu: &Gpu, paths: &FlowPaths) {
        use wgpu::util::DeviceExt;
        let buf = |label: &str, bytes: &[u8]| gpu.device.create_buffer_init(&wgpu::util::BufferInitDescriptor { label: Some(label), contents: if bytes.is_empty() { &[0; 64] } else { bytes }, usage: wgpu::BufferUsages::STORAGE });
        self.nodes = Some(buf("particle nodes", bytemuck::cast_slice(&paths.nodes)));
        self.pipes = Some(buf("particle pipes", bytemuck::cast_slice(&paths.pipes)));
        self.paths = paths.clone();
        self.time = None;
    }

    /// Moves the particles to the instant of `flow`.
    pub fn advance(&mut self, gpu: &Gpu, enc: &mut wgpu::CommandEncoder, flow: &FlowFrame, gas: &GasFrame, o: &ParticleOptions) {
        self.beads = o.beads;
        let old = [self.count, self.total];
        self.count = if o.on && (o.cylinders || o.ducts) { o.count.min(MAX_PARTICLES) } else { 0 };
        let (Some(nodes), Some(pipes)) = (&self.nodes, &self.pipes) else {
            (self.count, self.total) = (0, 0);
            return;
        };
        let nozzle = self.paths.nozzle.as_ref().filter(|n| o.spray && gas.cylinders() > 0 && (o.ducts || n.ports.is_empty()));
        let jets: &[(usize, [f32; 4])] = if o.spray && o.ducts { &self.paths.jets } else { &[] };
        self.total = self.count + if nozzle.is_some() || !jets.is_empty() { (self.count as f32 * o.droplets.clamp(0.0, 1.0)) as u32 } else { 0 };
        if self.count == 0 {
            self.time = None;
            return;
        }
        if self.parts.as_ref().is_none_or(|p| p.1 < self.total) {
            let b = gpu.device.create_buffer(&wgpu::BufferDescriptor { label: Some("particles"), size: self.total as u64 * PARTICLE, usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_SRC | wgpu::BufferUsages::COPY_DST, mapped_at_creation: false });
            // Those that are there stay where they are.
            if let Some((was, _)) = &self.parts && old[0] > 0 {
                enc.copy_buffer_to_buffer(was, 0, &b, 0, old[0].min(self.count) as u64 * PARTICLE);
            }
            self.parts = Some((b, self.total));
        }
        if old != [self.count, self.total] && let Some((b, _)) = &self.parts {
            // New ones, or a droplet where there was a particle: born at this step.
            enc.clear_buffer(b, old[0].min(self.count) as u64 * PARTICLE, None);
        }
        // Going back in time or jumping ahead starts afresh.
        let dt = self.time.map(|t| flow.time - t).filter(|dt| (0.0..0.2).contains(dt));
        self.steps = if dt.is_some() { self.steps.wrapping_add(1).clamp(1, 1 << 22) } else { 0 };
        let real = dt.unwrap_or(0.0) as f32;
        self.time = Some(flow.time);
        // The flow of every cell, then its data colour, then the speeds at the two ends of every pipe.
        let mut data = flow.cells.clone();
        // The gas may go to and fro many times between two images: it moves by what is left of it.
        if real > 0.0 && self.ways.len() == flow.ways.len() {
            for (c, (now, was)) in data.iter_mut().zip(flow.ways.iter().zip(&self.ways)) {
                c[0] = ((now - was) / real as f64) as f32;
            }
        }
        if real > 0.0 || self.ways.len() != flow.ways.len() || self.steps == 0 {
            self.ways.clone_from(&flow.ways);
        }
        let mut dt = shown_time(real, &data, &flow.motion);
        let mut ported = [<PortedUniform as bytemuck::Zeroable>::zeroed(); MAX_CYLINDERS];
        if let Some(w) = &self.paths.ported {
            for (i, (to, t)) in ported.iter_mut().zip(&flow.ported).enumerate() {
                let was = self.passed.get(i).copied().unwrap_or(t.crankcase.passed);
                *to = PortedUniform::new(w, t, std::array::from_fn(|k| t.crankcase.passed[k] - was[k]), real);
                dt = dt.min(LONGEST / to.speed[..3].iter().fold(1e-6, |m, u| u.abs().max(m)));
            }
        }
        if real > 0.0 || self.passed.len() != flow.ported.len() || self.steps == 0 {
            self.passed = flow.ported.iter().map(|t| t.crankcase.passed).collect();
        }
        if dt > 0.0 {
            self.shutter = dt;
        }
        let ends: Vec<[f32; 4]> = self.paths.pipes.iter().zip(&self.paths.source).map(|(p, &k)| {
            let (first, n) = (p.info[1] as usize, p.info[2] as usize);
            let shut = flow.shut.get(k).copied().unwrap_or_default();
            let at = |right: bool| if shut[usize::from(right)] { 0.0 } else { data.get(first + if right { n - 1 } else { 0 }).map_or(0.0, |c| c[0]) };
            [at(false), at(true), f32::from(shut[0]), f32::from(shut[1])]
        }).collect();
        data.extend_from_slice(&flow.colours);
        data.resize(2 * flow.cells.len().max(1), [0.0; 4]);
        data.extend_from_slice(&ends);
        let bytes: &[u8] = bytemuck::cast_slice(&data);
        if self.cells.as_ref().is_none_or(|c| c.1 < bytes.len()) {
            let cap = bytes.len().next_power_of_two();
            self.cells = Some((gpu.device.create_buffer(&wgpu::BufferDescriptor { label: Some("particle cells"), size: cap as u64, usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_DST, mapped_at_creation: false }), cap));
        }
        let cells = &self.cells.as_ref().unwrap().0;
        gpu.queue.write_buffer(cells, 0, bytes);
        gpu.queue.write_buffer(&self.gas, 0, bytemuck::bytes_of(gas));
        let share = match (o.cylinders && gas.cylinders() > 0, o.ducts && !self.paths.source.is_empty()) {
            (true, true) => o.inside.clamp(0.0, 1.0),
            (true, false) => 2.0,
            _ => 0.0,
        };
        // A revolution, or a tenth of a second for a stopped engine (the droplets go away then too).
        let rev = if flow.omega.abs() > 1.0 { std::f32::consts::TAU / flow.omega.abs() } else { 0.1 };
        let mut cyl = [[0.0; 4]; MAX_CYLINDERS];
        for (a, b) in cyl.iter_mut().zip(&flow.cylinders) {
            *a = *b;
        }
        let mut tone = [[[0.0; 4]; 2]; MAX_CYLINDERS];
        for (a, b) in tone.iter_mut().zip(&flow.zones) {
            *a = *b;
        }
        let mut motion = [[0.0; 4]; MAX_CYLINDERS];
        motion.iter_mut().zip(&flow.motion).for_each(|(a, b)| *a = *b);
        let mut valve = [[[0.0; 4]; 2]; MAX_VALVES];
        valve.iter_mut().zip(&self.paths.valves).for_each(|(a, b)| *a = *b);
        let mut lift = [[0.0; MAX_VALVES]; MAX_CYLINDERS];
        lift.iter_mut().zip(&flow.lifts).for_each(|(a, b)| *a = *b);
        let mut spray = [[[0.0f32; 4]; 4]; MAX_CYLINDERS];
        let mut port = [[0.0; 4]; MAX_CYLINDERS];
        let (mut e, mut at) = ([self.total as f32, 1.0, 0.0, 1.0], [[0.0; 4]; 2]);
        if let Some(n) = nozzle {
            // The longest-lived droplets last four revolutions, less if the particles live less.
            e = [self.total as f32, n.holes(), n.ring(), o.life.clamp(0.1, 6.0) * rev];
            at = [n.tip[0].extend(if n.ports.is_empty() { 1.0 } else { 2.0 }).to_array(), n.tip[1].extend(0.0).to_array()];
            port.iter_mut().zip(&n.ports).for_each(|(a, b)| *a = *b);
            for (to, (pulses, rho, t)) in spray.iter_mut().zip(&flow.sprays) {
                // The two openings nearest to this step, the last one last.
                for (j, p) in pulses.iter().rev().take(2).enumerate() {
                    let [v, k] = n.penetration(p.dp, *rho);
                    let flow_rate = p.mass / (p.end - p.start).max(1e-7) / n.geom.full_mass.max(1e-9);
                    to[2 - 2 * j] = [(flow.time - p.start) as f32, (flow.time - p.end) as f32, v, k];
                    to[3 - 2 * j] = [flow_rate as f32, n.evaporation(*t), 0.0, 0.0];
                }
            }
        }
        if !jets.is_empty() {
            e = [self.total as f32, jets.len() as f32, 0.0, o.life.clamp(0.1, 6.0) * rev];
            at[0][3] = 3.0;
            for (n, &(k, place)) in jets.iter().enumerate() {
                port[n] = place;
                spray[n][1][0] = flow.jets.get(k).copied().unwrap_or(0.0);
            }
        }
        at[1][3] = self.paths.volume;
        let u = FlowUniform {
            a: [dt, self.steps as f32, self.count as f32, if o.ducts { self.paths.source.len() as f32 } else { 0.0 }],
            b: [share, o.turbulence.max(0.0), flow.omega.abs() / (std::f32::consts::TAU * o.life.max(0.1)), o.size_mm.clamp(0.05, 5.0) * 1e-3],
            c: [self.paths.valves.len() as f32, gas.a[1], self.paths.displacement, 0.5 * gas.b[2]],
            d: [self.shutter * o.trail.max(0.0) * if o.beads { STRETCH } else { 1.0 }, 0.03 * o.trail.max(0.0), gas.b[3], if gas.c[2] > 0.5 && o.beads { 2.0 } else { gas.c[2] }],
            cyl,
            body: self.body,
            tone,
            motion,
            valve,
            lift,
            e,
            nozzle: at,
            port,
            spray,
            f: [real, f32::from(self.paths.ported.is_some() && !flow.ported.is_empty()), self.paths.source.len() as f32, self.paths.ported.map_or(0.0, |w| w.transfers as f32)],
            colours: [o.colours.fresh, o.colours.warm, o.colours.hot, o.colours.flame.map(|c| FLAME * c), o.colours.fuel].map(|c| [c[0], c[1], c[2], 0.0]),
            shape: self.paths.ported.map_or([0.0; 4], |w| w.shape),
            ported,
        };
        gpu.queue.write_buffer(&self.flow, 0, bytemuck::bytes_of(&u));
        let bind = gpu.device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("particle step"),
            layout: &self.step_layout,
            entries: &[&self.flow, &self.parts.as_ref().unwrap().0, nodes, pipes, cells, &self.gas].into_iter().enumerate().map(|(i, b)| wgpu::BindGroupEntry { binding: i as u32, resource: b.as_entire_binding() }).collect::<Vec<_>>(),
        });
        // Paused: positions still follow a moved piston or a changed option.
        let mut pass = enc.begin_compute_pass(&wgpu::ComputePassDescriptor { label: Some("particle step"), timestamp_writes: None });
        pass.set_pipeline(&self.step);
        pass.set_bind_group(0, &bind, &[]);
        pass.dispatch_workgroups(self.total.div_ceil(64), 1, 1);
    }

    /// Prepares the drawing for a camera; `None` when there is nothing to draw. `plane`: the section, and whether it
    /// removes the particles.
    pub fn view(&self, gpu: &Gpu, view_proj: Mat4, camera: Vec3, plane: Option<(Vec4, bool)>, height: f32) -> Option<wgpu::BindGroup> {
        self.bind_view(gpu, view_proj, camera, plane, height, 1.0, Vec3::X, None)
    }

    /// Same for [`Particles::over_depth`]: `depth` holds distances along `fwd`; the colours are
    /// multiplied by `exposure`.
    #[allow(clippy::too_many_arguments)]
    pub fn view_over(&self, gpu: &Gpu, view_proj: Mat4, camera: Vec3, plane: Option<(Vec4, bool)>, height: f32, exposure: f32, fwd: Vec3, depth: &wgpu::TextureView) -> Option<wgpu::BindGroup> {
        self.bind_view(gpu, view_proj, camera, plane, height, exposure, fwd, Some(depth))
    }

    #[allow(clippy::too_many_arguments)]
    fn bind_view(&self, gpu: &Gpu, view_proj: Mat4, camera: Vec3, plane: Option<(Vec4, bool)>, height: f32, exposure: f32, fwd: Vec3, depth: Option<&wgpu::TextureView>) -> Option<wgpu::BindGroup> {
        let parts = &self.parts.as_ref().filter(|_| self.count > 0)?.0;
        let v = ViewUniform { view_proj: view_proj.to_cols_array_2d(), camera: camera.extend(1.0).to_array(), plane: plane.map_or(Vec4::ZERO, |p| p.0).to_array(), opts: [plane.map_or(0.0, |p| if p.1 { 1.0 } else { 2.0 }), exposure, height, 0.0], fwd: fwd.extend(0.0).to_array() };
        gpu.queue.write_buffer(&self.view, 0, bytemuck::bytes_of(&v));
        let mut entries: Vec<wgpu::BindGroupEntry> = [&self.flow, parts, &self.view].into_iter().enumerate().map(|(i, b)| wgpu::BindGroupEntry { binding: i as u32, resource: b.as_entire_binding() }).collect();
        entries.extend(depth.map(|d| wgpu::BindGroupEntry { binding: 3, resource: wgpu::BindingResource::TextureView(d) }));
        Some(gpu.device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("particle draw"),
            layout: &self.draw_layout,
            entries: &entries,
        }))
    }

    /// Draws them in a pass of the target given to [`Particles::new`].
    pub fn draw(&self, pass: &mut wgpu::RenderPass, bind: &wgpu::BindGroup) {
        pass.set_pipeline(if self.beads { &self.draw_beads } else { &self.draw });
        pass.set_bind_group(0, bind, &[]);
        pass.draw(0..6, 0..self.total);
    }

    /// Reads the particles back, the fuel droplets after the [`ParticleOptions::count`] first: place in the duct or
    /// cylinder, world position and temperature, velocity and life left, colour and opacity, and what
    /// `particles.wgsl` keeps in `aux` and `eddy`.
    pub fn read(&self, gpu: &Gpu) -> Vec<[[f32; 4]; 6]> {
        let Some((b, _)) = &self.parts else { return Vec::new() };
        let size = self.total as u64 * PARTICLE;
        let out = gpu.device.create_buffer(&wgpu::BufferDescriptor { label: Some("particle readback"), size, usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ, mapped_at_creation: false });
        let mut enc = gpu.device.create_command_encoder(&Default::default());
        enc.copy_buffer_to_buffer(b, 0, &out, 0, size);
        gpu.queue.submit([enc.finish()]);
        out.slice(..).map_async(wgpu::MapMode::Read, |r| r.expect("map"));
        gpu.device.poll(wgpu::PollType::wait_indefinitely()).expect("poll");
        bytemuck::cast_slice(&out.slice(..).get_mapped_range().expect("mapped")).to_vec()
    }
}
