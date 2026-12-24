//! GPU path tracer (architecture §34.5): progressive accumulation, two-level BVH, environment
//! importance sampling, thin-lens depth of field, motion blur over several poses of the scene.

use crate::bvh::{self, Aabb, Node};
use crate::camera::Camera;
use crate::env::{EnvMap, exposure_scale};
use crate::gpu::{Gpu, Output, Tonemap};
use crate::mesh::Mesh;
use crate::raster::RenderSettings;
use crate::scene::{Frame, Instance, flags};
use bytemuck::Zeroable;
use glam::{Mat4, Vec3};

const F_CUT: u32 = 1;
const F_TWO_SIDED: u32 = 2;
const F_GLASS: u32 = 4;
const F_PASS: u32 = 8;
const F_GAS: u32 = 16;

/// Most motion-blur poses per image.
pub const MAX_SLICES: usize = 16;

#[repr(C)]
#[derive(Debug, Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
struct PtInstance {
    w: [[f32; 4]; 3],
    base: [f32; 4],
    emission: [f32; 4],
    mat: [f32; 4],
    clip_a: [f32; 4],
    clip_b: [f32; 4],
    clip_c: [f32; 4],
    root: u32,
    flags: u32,
    /// First pipe cell and cell count (0: uniform surface).
    cells: [u32; 2],
}

#[repr(C)]
#[derive(Debug, Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
struct Params {
    cam_pos: [f32; 4],
    cam_right: [f32; 4],
    cam_up: [f32; 4],
    cam_fwd: [f32; 4],
    lens: [f32; 4],
    plane: [f32; 4],
    info: [u32; 4],
    opts: [u32; 4],
    envp: [f32; 4],
    slices: [[u32; 4]; MAX_SLICES],
    background: [[f32; 4]; 2],
}

/// Path-tracing options.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TraceSettings {
    /// Exposure and environment, as for the raster view.
    pub render: RenderSettings,
    /// Longest path, in bounces.
    pub max_bounces: u32,
}

impl Default for TraceSettings {
    fn default() -> Self {
        TraceSettings { render: RenderSettings::default(), max_bounces: 6 }
    }
}

struct Targets {
    size: [u32; 2],
    accum: wgpu::Buffer,
    radiance: wgpu::TextureView,
    output: Output,
}

/// The path tracer.
pub struct PathTracer {
    pipeline: wgpu::ComputePipeline,
    layout: wgpu::BindGroupLayout,
    params: wgpu::Buffer,
    gas: wgpu::Buffer,
    tonemap: Tonemap,
    geo: Option<wgpu::Buffer>,
    tris: Option<wgpu::Buffer>,
    blas: Option<wgpu::Buffer>,
    /// Root node and object-space bounds of every mesh.
    meshes: Vec<(u32, Aabb)>,
    tlas: Option<(wgpu::Buffer, usize)>,
    insts: Option<(wgpu::Buffer, usize)>,
    cells: Option<(wgpu::Buffer, usize)>,
    slices: [[u32; 4]; MAX_SLICES],
    n_slices: u32,
    plane: Option<[f32; 4]>,
    env: Option<(wgpu::Texture, wgpu::TextureView, wgpu::Buffer, [u32; 2], f32)>,
    targets: Option<Targets>,
    samples: u32,
}

/// Instance data of the path tracer for a scene instance, or `None` if it is not drawn (raster-only
/// translucent data such as the gas in the cylinders).
fn pt_instance(i: &Instance, root: u32, cell_offset: u32) -> Option<PtInstance> {
    let m = &i.material;
    let mut f = 0;
    let (mut base, mut metallic, mut rough, mut ior) = (m.base, m.metallic, m.roughness, m.ior);
    if m.flags & flags::CUT != 0 {
        f |= F_CUT;
    }
    if m.flags & flags::TWO_SIDED != 0 {
        f |= F_TWO_SIDED;
    }
    if m.flags & flags::GAS != 0 {
        f |= F_GAS;
    }
    if m.flags & flags::GHOST != 0 {
        // X-ray housings become clear glass (n = 1.5, crown glass).
        f |= F_GLASS;
        ior = 1.5;
        base = [0.96, 0.98, 1.0];
        metallic = 0.0;
        rough = 0.0;
    } else if m.ior > 0.0 {
        f |= F_GLASS;
    } else if m.alpha < 0.999 {
        if m.emission.iter().all(|&e| e <= 0.0) {
            return None;
        }
        f |= F_PASS;
    }
    let inv = i.transform.inverse();
    let c = inv.to_cols_array_2d();
    let row = |k: usize| [c[0][k], c[1][k], c[2][k], c[3][k]];
    let (ca, cb, cc) = match i.clip {
        Some(c) => ([c.origin.x, c.origin.y, c.origin.z, c.radius], [c.axis.x, c.axis.y, c.axis.z, c.z[0]], [c.z[1], 1.0, 0.0, 0.0]),
        None => ([i.bore[0], i.bore[1], 0.0, 0.0], [0.0; 4], [0.0; 4]),
    };
    Some(PtInstance {
        w: [row(0), row(1), row(2)],
        base: [base[0], base[1], base[2], m.alpha],
        emission: [m.emission[0], m.emission[1], m.emission[2], 0.0],
        mat: [metallic, rough, 0.0, ior],
        clip_a: ca,
        clip_b: cb,
        clip_c: cc,
        root,
        flags: f,
        cells: i.cells.map(|(a, n)| [a + cell_offset, n]).unwrap_or([0; 2]),
    })
}

fn world_box(b: &Aabb, t: Mat4) -> Aabb {
    let mut out = Aabb::EMPTY;
    for k in 0..8 {
        let p = Vec3::new(if k & 1 == 0 { b.min.x } else { b.max.x }, if k & 2 == 0 { b.min.y } else { b.max.y }, if k & 4 == 0 { b.min.z } else { b.max.z });
        out = out.grow(t.transform_point3(p));
    }
    out
}

/// Triangles and bottom-level hierarchies of a set of meshes, ready for upload.
#[derive(Debug, Clone, Default)]
pub struct MeshData {
    geo: Vec<[f32; 4]>,
    tris: Vec<[u32; 4]>,
    nodes: Vec<Node>,
    /// Root node and object-space bounds of every mesh.
    meshes: Vec<(u32, Aabb)>,
}

impl MeshData {
    /// Builds the hierarchies.
    pub fn new(meshes: &[Mesh]) -> MeshData {
        let mut geo: Vec<[f32; 4]> = Vec::new();
        let mut tris: Vec<[u32; 4]> = Vec::new();
        let mut nodes: Vec<Node> = Vec::new();
        let mut roots = Vec::new();
        for m in meshes {
            let base = (geo.len() / 2) as u32;
            for (i, (p, n)) in m.positions.iter().zip(&m.normals).enumerate() {
                geo.push([p.x, p.y, p.z, m.coords.get(i).copied().unwrap_or(0.0)]);
                geo.push([n.x, n.y, n.z, 0.0]);
            }
            let boxes: Vec<Aabb> = m
                .indices
                .chunks(3)
                .map(|t| {
                    let [a, b, c] = [t[0], t[1], t[2]].map(|i| m.positions[i as usize]);
                    Aabb { min: a.min(b).min(c), max: a.max(b).max(c) }
                })
                .collect();
            let (local, order) = bvh::build(&boxes, 4);
            let (node_off, tri_off) = (nodes.len() as u32, tris.len() as u32);
            for &t in &order {
                let k = t as usize * 3;
                tris.push([m.indices[k] + base, m.indices[k + 1] + base, m.indices[k + 2] + base, 0]);
            }
            nodes.extend(local.iter().map(|n| Node { a: if n.count == 0 { n.a + node_off } else { n.a + tri_off }, ..*n }));
            let (lo, hi) = m.bounds();
            roots.push((node_off, Aabb { min: lo, max: hi }));
        }
        if geo.is_empty() {
            geo.push([0.0; 4]);
        }
        if tris.is_empty() {
            tris.push([0; 4]);
        }
        if nodes.is_empty() {
            nodes.push(Node { min: [1.0; 3], a: 0, max: [-1.0; 3], count: 0 });
        }
        MeshData { geo, tris, nodes, meshes: roots }
    }
}

impl PathTracer {
    /// Builds the pipeline.
    pub fn new(gpu: &Gpu) -> PathTracer {
        let d = &gpu.device;
        let shader = d.create_shader_module(wgpu::ShaderModuleDescriptor { label: Some("pathtrace"), source: wgpu::ShaderSource::Wgsl(concat!(include_str!("shaders/gas.wgsl"), include_str!("shaders/pathtrace.wgsl")).into()) });
        let storage = |binding: u32, read_only: bool| wgpu::BindGroupLayoutEntry {
            binding,
            visibility: wgpu::ShaderStages::COMPUTE,
            ty: wgpu::BindingType::Buffer { ty: wgpu::BufferBindingType::Storage { read_only }, has_dynamic_offset: false, min_binding_size: None },
            count: None,
        };
        let layout = d.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("pathtrace"),
            entries: &[
                wgpu::BindGroupLayoutEntry {
                    binding: 0,
                    visibility: wgpu::ShaderStages::COMPUTE,
                    ty: wgpu::BindingType::Buffer { ty: wgpu::BufferBindingType::Uniform, has_dynamic_offset: false, min_binding_size: None },
                    count: None,
                },
                storage(1, true),
                storage(2, true),
                storage(3, true),
                storage(4, true),
                storage(5, true),
                storage(6, true),
                storage(7, false),
                wgpu::BindGroupLayoutEntry {
                    binding: 8,
                    visibility: wgpu::ShaderStages::COMPUTE,
                    ty: wgpu::BindingType::Texture { sample_type: wgpu::TextureSampleType::Float { filterable: false }, view_dimension: wgpu::TextureViewDimension::D2, multisampled: false },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 9,
                    visibility: wgpu::ShaderStages::COMPUTE,
                    ty: wgpu::BindingType::StorageTexture { access: wgpu::StorageTextureAccess::WriteOnly, format: wgpu::TextureFormat::Rgba16Float, view_dimension: wgpu::TextureViewDimension::D2 },
                    count: None,
                },
                storage(10, true),
                wgpu::BindGroupLayoutEntry {
                    binding: 11,
                    visibility: wgpu::ShaderStages::COMPUTE,
                    ty: wgpu::BindingType::Buffer { ty: wgpu::BufferBindingType::Uniform, has_dynamic_offset: false, min_binding_size: None },
                    count: None,
                },
            ],
        });
        let pl = d.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor { label: Some("pathtrace"), bind_group_layouts: &[Some(&layout)], immediate_size: 0 });
        let pipeline = d.create_compute_pipeline(&wgpu::ComputePipelineDescriptor {
            label: Some("pathtrace"),
            layout: Some(&pl),
            module: &shader,
            entry_point: Some("main"),
            compilation_options: Default::default(),
            cache: None,
        });
        let params = d.create_buffer(&wgpu::BufferDescriptor { label: Some("pathtrace params"), size: std::mem::size_of::<Params>() as u64, usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST, mapped_at_creation: false });
        PathTracer {
            pipeline,
            layout,
            params,
            gas: d.create_buffer(&wgpu::BufferDescriptor { label: Some("pt gases"), size: std::mem::size_of::<crate::gas::GasFrame>() as u64, usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST, mapped_at_creation: false }),
            tonemap: Tonemap::new(gpu),
            geo: None,
            tris: None,
            blas: None,
            meshes: Vec::new(),
            tlas: None,
            insts: None,
            cells: None,
            slices: [[0; 4]; MAX_SLICES],
            n_slices: 0,
            plane: None,
            env: None,
            targets: None,
            samples: 0,
        }
    }

    /// Builds the bottom-level hierarchies of the meshes and uploads them.
    pub fn set_meshes(&mut self, gpu: &Gpu, meshes: &[Mesh]) {
        self.set_mesh_data(gpu, &MeshData::new(meshes));
    }

    /// Uploads hierarchies built beforehand (away from the interface thread).
    pub fn set_mesh_data(&mut self, gpu: &Gpu, data: &MeshData) {
        use wgpu::util::DeviceExt;
        let buf = |label: &str, bytes: &[u8]| gpu.device.create_buffer_init(&wgpu::util::BufferInitDescriptor { label: Some(label), contents: bytes, usage: wgpu::BufferUsages::STORAGE });
        self.geo = Some(buf("pt geometry", bytemuck::cast_slice(&data.geo)));
        self.tris = Some(buf("pt triangles", bytemuck::cast_slice(&data.tris)));
        self.blas = Some(buf("pt blas", bytemuck::cast_slice(&data.nodes)));
        self.meshes = data.meshes.clone();
        self.samples = 0;
    }

    /// Uploads the environment (resampled to at most 2048 × 1024) and its sampling tables.
    pub fn set_environment(&mut self, gpu: &Gpu, env: &EnvMap) {
        use wgpu::util::DeviceExt;
        let mut map = env.clone();
        while map.width > 2048 {
            map = halve(&map);
        }
        let (marg, cond, mean) = map.importance();
        let mut cdf = marg;
        cdf.extend_from_slice(&cond);
        let texels: Vec<[f32; 4]> = map.texels.iter().map(|c| [c[0], c[1], c[2], 1.0]).collect();
        let texture = gpu.device.create_texture_with_data(
            &gpu.queue,
            &wgpu::TextureDescriptor {
                label: Some("pt environment"),
                size: wgpu::Extent3d { width: map.width, height: map.height, depth_or_array_layers: 1 },
                mip_level_count: 1,
                sample_count: 1,
                dimension: wgpu::TextureDimension::D2,
                format: wgpu::TextureFormat::Rgba32Float,
                usage: wgpu::TextureUsages::TEXTURE_BINDING,
                view_formats: &[],
            },
            wgpu::util::TextureDataOrder::LayerMajor,
            bytemuck::cast_slice(&texels),
        );
        let view = texture.create_view(&wgpu::TextureViewDescriptor::default());
        let cdf_buf = gpu.device.create_buffer_init(&wgpu::util::BufferInitDescriptor { label: Some("pt env cdf"), contents: bytemuck::cast_slice(&cdf), usage: wgpu::BufferUsages::STORAGE });
        self.env = Some((texture, view, cdf_buf, [map.width, map.height], mean));
        self.samples = 0;
    }

    /// Sets the scene: one frame per motion-blur pose (all with the same instances in the same
    /// order, at successive instants of the shutter interval). Restarts the accumulation.
    pub fn set_frames(&mut self, gpu: &Gpu, frames: &[Frame]) {
        let frames = &frames[..frames.len().min(MAX_SLICES)];
        let mut all_nodes: Vec<Node> = Vec::new();
        let mut all_insts: Vec<PtInstance> = Vec::new();
        let mut cells: Vec<crate::scene::CellSurface> = Vec::new();
        for (k, f) in frames.iter().enumerate() {
            let mut items: Vec<(PtInstance, Aabb)> = Vec::new();
            for i in &f.instances {
                let Some(&(root, ref mb)) = self.meshes.get(i.mesh as usize) else { continue };
                if let Some(p) = pt_instance(i, root, cells.len() as u32) {
                    items.push((p, world_box(mb, i.transform)));
                }
            }
            let boxes: Vec<Aabb> = items.iter().map(|x| x.1).collect();
            let (local, order) = bvh::build(&boxes, 1);
            let (node_off, inst_off) = (all_nodes.len() as u32, all_insts.len() as u32);
            all_insts.extend(order.iter().map(|&o| items[o as usize].0));
            all_nodes.extend(local.iter().map(|n| Node { a: if n.count == 0 { n.a + node_off } else { n.a + inst_off }, ..*n }));
            self.slices[k] = [node_off, 0, 0, 0];
            cells.extend_from_slice(&f.cells);
        }
        if all_insts.is_empty() {
            all_insts.push(PtInstance::zeroed());
        }
        self.n_slices = frames.len().max(1) as u32;
        if frames.is_empty() {
            all_nodes.push(Node { min: [1.0; 3], a: 0, max: [-1.0; 3], count: 0 });
        }
        self.plane = frames.first().and_then(|f| f.plane).map(|p| p.to_array());
        let upload = |slot: &mut Option<(wgpu::Buffer, usize)>, label: &str, bytes: &[u8]| {
            match slot {
                Some((b, cap)) if *cap >= bytes.len() => gpu.queue.write_buffer(b, 0, bytes),
                _ => {
                    let cap = bytes.len().next_power_of_two().max(256);
                    let b = gpu.device.create_buffer(&wgpu::BufferDescriptor { label: Some(label), size: cap as u64, usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_DST, mapped_at_creation: false });
                    gpu.queue.write_buffer(&b, 0, bytes);
                    *slot = Some((b, cap));
                }
            }
        };
        crate::gpu::upload_cells(gpu, &mut self.cells, &cells);
        // The gases do not blur: those of the middle of the shutter interval.
        gpu.queue.write_buffer(&self.gas, 0, bytemuck::bytes_of(&frames.get(frames.len() / 2).map(|f| f.gas).unwrap_or_default()));
        upload(&mut self.tlas, "pt tlas", bytemuck::cast_slice(&all_nodes));
        upload(&mut self.insts, "pt instances", bytemuck::cast_slice(&all_insts));
        self.samples = 0;
    }

    /// Restarts the accumulation (after a camera or setting change).
    pub fn reset(&mut self) {
        self.samples = 0;
    }

    /// Samples per pixel accumulated so far.
    pub fn samples(&self) -> u32 {
        self.samples
    }

    fn targets(&mut self, gpu: &Gpu, size: [u32; 2]) {
        if self.targets.as_ref().is_some_and(|t| t.size == size) {
            return;
        }
        let accum = gpu.device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("pt accumulation"),
            size: (size[0] as u64 * size[1] as u64 * 16).max(16),
            usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_SRC,
            mapped_at_creation: false,
        });
        let radiance = gpu
            .device
            .create_texture(&wgpu::TextureDescriptor {
                label: Some("pt radiance"),
                size: wgpu::Extent3d { width: size[0], height: size[1], depth_or_array_layers: 1 },
                mip_level_count: 1,
                sample_count: 1,
                dimension: wgpu::TextureDimension::D2,
                format: wgpu::TextureFormat::Rgba16Float,
                usage: wgpu::TextureUsages::STORAGE_BINDING | wgpu::TextureUsages::TEXTURE_BINDING,
                view_formats: &[],
            })
            .create_view(&wgpu::TextureViewDescriptor::default());
        self.targets = Some(Targets { size, accum, radiance, output: Output::new(gpu, size) });
        self.samples = 0;
    }

    /// The last tone-mapped image.
    pub fn output(&self) -> Option<&Output> {
        self.targets.as_ref().map(|t| &t.output)
    }

    /// Adds `spp` samples per pixel at `size` and tone-maps the running mean.
    pub fn render(&mut self, gpu: &Gpu, size: [u32; 2], camera: &Camera, settings: &TraceSettings, spp: u32) -> &Output {
        let size = [size[0].clamp(1, 8192), size[1].clamp(1, 8192)];
        self.targets(gpu, size);
        if self.env.is_none() {
            self.set_environment(gpu, &EnvMap::preset(crate::env::EnvPreset::Studio, 512));
        }
        let (Some(geo), Some(tris), Some(blas), Some((tlas, _)), Some((insts, _)), Some((cells, _)), Some((_, env_view, cdf, env_size, mean))) =
            (&self.geo, &self.tris, &self.blas, &self.tlas, &self.insts, &self.cells, &self.env)
        else {
            return &self.targets.as_ref().unwrap().output;
        };
        let t = self.targets.as_ref().unwrap();
        let fwd = (camera.target - camera.position).normalize_or(Vec3::X);
        let right = fwd.cross(Vec3::Z).normalize_or(Vec3::Y);
        let up = right.cross(fwd);
        let bind = gpu.device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("pathtrace"),
            layout: &self.layout,
            entries: &[
                wgpu::BindGroupEntry { binding: 0, resource: self.params.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 1, resource: geo.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 2, resource: tris.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 3, resource: blas.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 4, resource: tlas.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 5, resource: insts.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 6, resource: cdf.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 7, resource: t.accum.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 8, resource: wgpu::BindingResource::TextureView(env_view) },
                wgpu::BindGroupEntry { binding: 9, resource: wgpu::BindingResource::TextureView(&t.radiance) },
                wgpu::BindGroupEntry { binding: 10, resource: cells.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 11, resource: self.gas.as_entire_binding() },
            ],
        });
        for _ in 0..spp.max(1) {
            let p = Params {
                cam_pos: camera.position.extend(1.0).to_array(),
                cam_right: right.extend(0.0).to_array(),
                cam_up: up.extend(0.0).to_array(),
                cam_fwd: fwd.extend(0.0).to_array(),
                lens: [camera.aperture_radius(), camera.focus_distance(), (0.5 * camera.vfov()).tan(), size[0] as f32 / size[1] as f32],
                plane: self.plane.unwrap_or([0.0; 4]),
                info: [size[0], size[1], self.samples, self.n_slices.max(1)],
                opts: [settings.max_bounces.clamp(1, 64), self.plane.is_some() as u32, env_size[0], env_size[1]],
                envp: [settings.render.env_intensity, settings.render.env_yaw, *mean, 0.0],
                slices: self.slices,
                background: settings.render.background.uniform(settings.render.ev100, settings.render.background_blur),
            };
            gpu.queue.write_buffer(&self.params, 0, bytemuck::bytes_of(&p));
            let mut enc = gpu.device.create_command_encoder(&wgpu::CommandEncoderDescriptor { label: Some("pathtrace") });
            {
                let mut pass = enc.begin_compute_pass(&wgpu::ComputePassDescriptor { label: Some("pathtrace"), timestamp_writes: None });
                pass.set_pipeline(&self.pipeline);
                pass.set_bind_group(0, &bind, &[]);
                pass.dispatch_workgroups(size[0].div_ceil(8), size[1].div_ceil(8), 1);
            }
            gpu.queue.submit([enc.finish()]);
            self.samples += 1;
        }
        let mut enc = gpu.device.create_command_encoder(&wgpu::CommandEncoderDescriptor { label: Some("pathtrace tonemap") });
        self.tonemap.run(gpu, &mut enc, &t.radiance, &t.output, exposure_scale(settings.render.ev100), 1.0);
        gpu.queue.submit([enc.finish()]);
        &self.targets.as_ref().unwrap().output
    }

    /// Mean radiance of every pixel (cd/m² units), for tests and exports.
    pub fn read_radiance(&self, gpu: &Gpu) -> Result<Vec<[f32; 3]>, String> {
        let t = self.targets.as_ref().ok_or("nothing rendered")?;
        let size = t.accum.size();
        let buf = gpu.device.create_buffer(&wgpu::BufferDescriptor { label: Some("pt readback"), size, usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ, mapped_at_creation: false });
        let mut enc = gpu.device.create_command_encoder(&wgpu::CommandEncoderDescriptor { label: Some("pt readback") });
        enc.copy_buffer_to_buffer(&t.accum, 0, &buf, 0, size);
        gpu.queue.submit([enc.finish()]);
        let slice = buf.slice(..);
        let (tx, rx) = std::sync::mpsc::channel();
        slice.map_async(wgpu::MapMode::Read, move |r| {
            let _ = tx.send(r);
        });
        gpu.device.poll(wgpu::PollType::wait_indefinitely()).map_err(|e| e.to_string())?;
        rx.recv().map_err(|e| e.to_string())?.map_err(|e| e.to_string())?;
        let data = slice.get_mapped_range().map_err(|e| e.to_string())?;
        let v: &[[f32; 4]] = bytemuck::cast_slice(&data);
        let out = v.iter().map(|a| if a[3] > 0.0 { [a[0] / a[3], a[1] / a[3], a[2] / a[3]] } else { [0.0; 3] }).collect();
        drop(data);
        buf.unmap();
        Ok(out)
    }
}

/// Halves an environment map (2 × 2 box filter).
fn halve(m: &EnvMap) -> EnvMap {
    let (w, h) = ((m.width / 2).max(1), (m.height / 2).max(1));
    let mut texels = Vec::with_capacity((w * h) as usize);
    for j in 0..h {
        for i in 0..w {
            let mut s = [0.0f32; 3];
            for (di, dj) in [(0, 0), (1, 0), (0, 1), (1, 1)] {
                let c = m.texels[(((2 * j + dj).min(m.height - 1)) * m.width + (2 * i + di).min(m.width - 1)) as usize];
                for k in 0..3 {
                    s[k] += 0.25 * c[k];
                }
            }
            texels.push(s);
        }
    }
    EnvMap { width: w, height: h, texels }
}

