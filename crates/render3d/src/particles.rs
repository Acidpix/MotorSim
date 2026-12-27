//! GPU particles carried by the simulated gas flow: a compute pass moves them, a draw pass shows
//! them as short trails. Their clock is the simulated time, so they slow down, stop and flow back
//! with the simulation.

use crate::blackbody::emission_rgb;
use crate::gas::{GasFrame, MAX_CYLINDERS};
use crate::gpu::Gpu;
use crate::route::{Layout, arc_fractions};
use crate::scene::{Dims, Palette};
use glam::{Mat4, Vec3, Vec4};
use serde::{Deserialize, Serialize};
use sim_core::engine::snapshot::{EngineGeometry, EngineSnapshot, LinkGeom};

/// Most particles.
pub const MAX_PARTICLES: u32 = 500_000;
const NODES: usize = 32;
/// Most valves of a cylinder (the size of the shader's array).
pub const MAX_VALVES: usize = 12;
/// Bytes of a particle.
const PARTICLE: u64 = 80;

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
}

impl Default for ParticleOptions {
    fn default() -> Self {
        ParticleOptions { on: true, count: 100_000, size_mm: 0.45, life: 6.0, turbulence: 1.0, trail: 1.0, cylinders: true, ducts: true, cut: false }
    }
}

#[repr(C)]
#[derive(Debug, Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
struct Pipe {
    info: [f32; 4],
    size: [f32; 4],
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
}

impl FlowPaths {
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
                f.pipes.push(Pipe { info: [first as f32, cell as f32, n as f32, acc], size: [len, 0.0, end, of] });
                f.source.push(k);
            }
            cell += n;
        }
        for p in &mut f.pipes {
            p.info[3] /= acc.max(1e-9);
            // The data colours follow the cells in the same buffer.
            p.size[1] = cell as f32;
        }
        f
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
    /// Per cylinder: speed into it through the intake and the exhaust valves (m/s, negative: out), crank speed (rad/s),
    /// upward speed of the crown (m/s).
    pub cylinders: Vec<[f32; 4]>,
    /// Per cylinder: swirl (rad/s), rate of the tumble cell (1/s), turbulence intensity (m/s), eddy viscosity (m²/s).
    pub motion: Vec<[f32; 4]>,
    /// Lifts of the valves of every cylinder, m.
    pub lifts: Vec<[f32; MAX_VALVES]>,
    /// Data colour of every pipe cell, in the order of `cells`; empty in the real look.
    pub colours: Vec<[f32; 4]>,
    /// Data colours of the unburned and burned zones of every cylinder.
    pub zones: Vec<[[f32; 4]; 2]>,
}

impl FlowFrame {
    /// Reads a snapshot.
    pub fn new(g: &EngineGeometry, s: &EngineSnapshot) -> FlowFrame {
        let mut cells = Vec::new();
        for (k, p) in g.pipes.iter().enumerate() {
            let n = p.n_cells.max(1);
            let src = s.pipes.get(k).map(|v| v.as_slice()).unwrap_or(&[]);
            for i in 0..n {
                cells.push(match src.get((i * src.len() / n).min(src.len().saturating_sub(1))) {
                    Some(c) => [c.u as f32, c.t as f32, c.y_fuel as f32, c.y_burned as f32].map(|v| if v.is_finite() { v } else { 0.0 }),
                    None => [0.0, 300.0, 0.0, 0.0],
                });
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
        if g.valves.is_empty() {
            // Piston ports: the speed in the ducts next to the cylinder.
            for l in &g.links {
                if let LinkGeom::Valves { cylinder, exhaust, port: (p, right) } = l
                    && let (Some(c), Some(v)) = (cylinders.get_mut(*cylinder), s.pipes.get(*p))
                    && let Some(cell) = if *right { v.last() } else { v.first() }
                {
                    c[usize::from(*exhaust)] = fin(if *right { cell.u } else { -cell.u });
                }
            }
        }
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
        FlowFrame { time: s.time, omega: s.omega as f32, cells, cylinders, motion, lifts, colours: Vec::new(), zones: Vec::new() }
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

/// The particle system.
pub struct Particles {
    step: wgpu::ComputePipeline,
    step_layout: wgpu::BindGroupLayout,
    draw: wgpu::RenderPipeline,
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
    count: u32,
    steps: u32,
}

impl Particles {
    /// Builds the pipelines for a colour target `format` with depth `depth` and `samples` samples.
    pub fn new(gpu: &Gpu, format: wgpu::TextureFormat, depth: Option<wgpu::TextureFormat>, samples: u32) -> Particles {
        Particles::build(gpu, format, depth, samples, false)
    }

    /// For an image whose depth is in a texture (distance along the view axis) instead of a depth
    /// buffer; see [`Particles::view_over`].
    pub fn over_depth(gpu: &Gpu, format: wgpu::TextureFormat) -> Particles {
        Particles::build(gpu, format, None, 1, true)
    }

    fn build(gpu: &Gpu, format: wgpu::TextureFormat, depth: Option<wgpu::TextureFormat>, samples: u32, over: bool) -> Particles {
        let d = &gpu.device;
        let module = |label: &str, src: &str| d.create_shader_module(wgpu::ShaderModuleDescriptor { label: Some(label), source: wgpu::ShaderSource::Wgsl(src.into()) });
        let step_m = module("particle step", concat!(include_str!("shaders/gas.wgsl"), include_str!("shaders/particles.wgsl"), include_str!("shaders/particles_step.wgsl")));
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
        let draw = d.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("particle draw"),
            layout: Some(&layout(&draw_layout)),
            vertex: wgpu::VertexState { module: &draw_m, entry_point: Some("vs"), buffers: &[], compilation_options: Default::default() },
            fragment: Some(wgpu::FragmentState {
                module: &draw_m,
                entry_point: Some(if over { "fs_over" } else { "fs" }),
                targets: &[Some(wgpu::ColorTargetState { format, blend: Some(wgpu::BlendState::PREMULTIPLIED_ALPHA_BLENDING), write_mask: wgpu::ColorWrites::ALL })],
                compilation_options: Default::default(),
            }),
            primitive: wgpu::PrimitiveState::default(),
            depth_stencil: depth.map(|format| wgpu::DepthStencilState { format, depth_write_enabled: Some(false), depth_compare: Some(wgpu::CompareFunction::Less), stencil: Default::default(), bias: Default::default() }),
            multisample: wgpu::MultisampleState { count: samples, ..Default::default() },
            multiview_mask: None,
            cache: None,
        });
        let buffer = |label: &str, size: usize| d.create_buffer(&wgpu::BufferDescriptor { label: Some(label), size: size as u64, usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST, mapped_at_creation: false });
        let body = std::array::from_fn(|i| { let e = emission_rgb(500.0 + 50.0 * i as f64, 1.0); [e[0], e[1], e[2], 0.0] });
        Particles {
            step,
            step_layout,
            draw,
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
            count: 0,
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
        self.count = if o.on && (o.cylinders || o.ducts) { o.count.min(MAX_PARTICLES) } else { 0 };
        let (Some(nodes), Some(pipes)) = (&self.nodes, &self.pipes) else {
            self.count = 0;
            return;
        };
        if self.count == 0 {
            self.time = None;
            return;
        }
        if self.parts.as_ref().is_none_or(|p| p.1 < self.count) {
            let b = gpu.device.create_buffer(&wgpu::BufferDescriptor { label: Some("particles"), size: self.count as u64 * PARTICLE, usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_SRC, mapped_at_creation: false });
            self.parts = Some((b, self.count));
            self.time = None;
        }
        // Going back in time or jumping ahead starts afresh.
        let dt = self.time.map(|t| flow.time - t).filter(|dt| (0.0..0.2).contains(dt));
        self.steps = if dt.is_some() { self.steps.wrapping_add(1).clamp(1, 1 << 22) } else { 0 };
        let dt = dt.unwrap_or(0.0) as f32;
        self.time = Some(flow.time);
        // The flow of every cell, then its data colour.
        let mut data = flow.cells.clone();
        data.extend_from_slice(&flow.colours);
        data.resize(2 * flow.cells.len().max(1), [0.0; 4]);
        let bytes: &[u8] = bytemuck::cast_slice(&data);
        if self.cells.as_ref().is_none_or(|c| c.1 < bytes.len()) {
            let cap = bytes.len().next_power_of_two();
            self.cells = Some((gpu.device.create_buffer(&wgpu::BufferDescriptor { label: Some("particle cells"), size: cap as u64, usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_DST, mapped_at_creation: false }), cap));
        }
        let cells = &self.cells.as_ref().unwrap().0;
        gpu.queue.write_buffer(cells, 0, bytes);
        gpu.queue.write_buffer(&self.gas, 0, bytemuck::bytes_of(gas));
        let share = match (o.cylinders && gas.cylinders() > 0, o.ducts && !self.paths.pipes.is_empty()) {
            (true, true) => 0.35,
            (true, false) => 2.0,
            _ => 0.0,
        };
        // A revolution, or a tenth of a second for a stopped engine.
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
        let u = FlowUniform {
            a: [dt, self.steps as f32, self.count as f32, if o.ducts { self.paths.pipes.len() as f32 } else { 0.0 }],
            b: [share, o.turbulence.max(0.0), o.life.max(0.1) * rev, o.size_mm.clamp(0.05, 5.0) * 1e-3],
            c: [self.paths.valves.len() as f32, gas.a[1], self.paths.displacement, 0.5 * gas.b[2]],
            d: [dt * o.trail.max(0.0), 0.03 * o.trail.max(0.0), gas.b[3], gas.c[2]],
            cyl,
            body: self.body,
            tone,
            motion,
            valve,
            lift,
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
        pass.dispatch_workgroups(self.count.div_ceil(64), 1, 1);
    }

    /// Prepares the drawing for a camera; `None` when there is nothing to draw.
    pub fn view(&self, gpu: &Gpu, view_proj: Mat4, camera: Vec3, plane: Option<Vec4>, height: f32) -> Option<wgpu::BindGroup> {
        self.bind_view(gpu, view_proj, camera, plane, height, 1.0, Vec3::X, None)
    }

    /// Same for [`Particles::over_depth`]: `depth` holds distances along `fwd`; the colours are
    /// multiplied by `exposure`.
    #[allow(clippy::too_many_arguments)]
    pub fn view_over(&self, gpu: &Gpu, view_proj: Mat4, camera: Vec3, plane: Option<Vec4>, height: f32, exposure: f32, fwd: Vec3, depth: &wgpu::TextureView) -> Option<wgpu::BindGroup> {
        self.bind_view(gpu, view_proj, camera, plane, height, exposure, fwd, Some(depth))
    }

    #[allow(clippy::too_many_arguments)]
    fn bind_view(&self, gpu: &Gpu, view_proj: Mat4, camera: Vec3, plane: Option<Vec4>, height: f32, exposure: f32, fwd: Vec3, depth: Option<&wgpu::TextureView>) -> Option<wgpu::BindGroup> {
        let parts = &self.parts.as_ref().filter(|_| self.count > 0)?.0;
        let v = ViewUniform { view_proj: view_proj.to_cols_array_2d(), camera: camera.extend(1.0).to_array(), plane: plane.unwrap_or(Vec4::ZERO).to_array(), opts: [f32::from(plane.is_some()), exposure, height, 0.0], fwd: fwd.extend(0.0).to_array() };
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
        pass.set_pipeline(&self.draw);
        pass.set_bind_group(0, bind, &[]);
        pass.draw(0..6, 0..self.count);
    }

    /// Places in the ducts or cylinders and world positions with temperatures (tests).
    #[cfg(test)]
    pub(crate) fn read(&self, gpu: &Gpu) -> Vec<[[f32; 4]; 5]> {
        let Some((b, _)) = &self.parts else { return Vec::new() };
        let size = self.count as u64 * PARTICLE;
        let out = gpu.device.create_buffer(&wgpu::BufferDescriptor { label: Some("particle readback"), size, usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ, mapped_at_creation: false });
        let mut enc = gpu.device.create_command_encoder(&Default::default());
        enc.copy_buffer_to_buffer(b, 0, &out, 0, size);
        gpu.queue.submit([enc.finish()]);
        out.slice(..).map_async(wgpu::MapMode::Read, |r| r.expect("map"));
        gpu.device.poll(wgpu::PollType::wait_indefinitely()).expect("poll");
        bytemuck::cast_slice(&out.slice(..).get_mapped_range().expect("mapped")).to_vec()
    }
}
