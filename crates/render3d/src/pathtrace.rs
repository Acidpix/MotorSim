//! GPU path tracer (architecture §34.5): progressive accumulation, two-level BVH, environment
//! importance sampling, thin-lens depth of field, motion blur over several poses of the scene.

use sim_core::t;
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
const F_FILM: u32 = 32;
const F_LIQUID: u32 = 64;
const F_ARC: u32 = 128;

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
    background: [[f32; 4]; 3],
    lights: [crate::lights::AreaLight; crate::lights::MAX_LIGHTS],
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
    placed: Vec<(crate::scene::MeshId, Mat4)>,
    /// Traversal by the RT cores.
    hw: bool,
    /// Hardware structures: one per mesh (`None` when empty), one per pose.
    hw_blas: Vec<Option<wgpu::Blas>>,
    hw_tlas: Vec<(wgpu::Tlas, u32)>,
    pipeline: wgpu::ComputePipeline,
    layout: wgpu::BindGroupLayout,
    params: wgpu::Buffer,
    gas: wgpu::Buffer,
    tonemap: Tonemap,
    geo: Option<wgpu::Buffer>,
    tris: Option<wgpu::Buffer>,
    blas: Option<wgpu::Buffer>,
    /// Of every mesh.
    meshes: Vec<MeshEntry>,
    tlas: Option<(wgpu::Buffer, usize)>,
    insts: Option<(wgpu::Buffer, usize)>,
    cells: Option<(wgpu::Buffer, usize)>,
    slices: [[u32; 4]; MAX_SLICES],
    n_slices: u32,
    plane: Option<[f32; 4]>,
    env: Option<(wgpu::Texture, wgpu::TextureView, wgpu::Buffer, [u32; 2], f32)>,
    backdrop: crate::gpu::EnvTexture,
    targets: Option<Targets>,
    samples: u32,
}

/// Instance data of the path tracer for a scene instance, or `None` if it is not drawn (raster-only
/// translucent data such as the gas in the cylinders).
fn pt_instance(i: &Instance, root: u32, cell_offset: u32, tint: [f32; 3]) -> Option<PtInstance> {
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
    if m.flags & flags::LIQUID != 0 {
        f |= F_LIQUID;
    }
    if m.flags & flags::FILM != 0 {
        f |= F_FILM;
    } else if m.flags & flags::GHOST != 0 {
        // Clear parts become glass.
        f |= F_GLASS;
        ior = m.ior.max(1.0001);
        base = tint;
        metallic = 0.0;
        rough = 0.0;
    } else if m.ior > 0.0 {
        f |= F_GLASS;
    } else if m.alpha < 0.999 {
        if m.emission.iter().all(|&e| e <= 0.0) {
            return None;
        }
        f |= F_PASS;
        if m.flags & flags::ARC != 0 {
            f |= F_ARC;
        }
    }
    if f & F_GLASS == 0 {
        f |= m.flags & flags::FINISH;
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
    meshes: Vec<MeshEntry>,
}

/// Place of a mesh in the shared buffers.
#[derive(Debug, Clone, Copy)]
struct MeshEntry {
    /// Root node.
    root: u32,
    /// Object-space bounds.
    bounds: Aabb,
    /// First triangle and triangle count.
    tris: [u32; 2],
}

impl MeshData {
    /// Builds the hierarchies. `software`: also those of the software traversal.
    pub fn new(meshes: &[Mesh], software: bool) -> MeshData {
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
            let boxes: Vec<Aabb> = if !software { Vec::new() } else { m
                .indices
                .chunks(3)
                .map(|t| {
                    let [a, b, c] = [t[0], t[1], t[2]].map(|i| m.positions[i as usize]);
                    Aabb { min: a.min(b).min(c), max: a.max(b).max(c) }
                })
                .collect() };
            let (local, order) = if software { bvh::build(&boxes, 4) } else { (Vec::new(), (0..m.triangle_count() as u32).collect()) };
            let (node_off, tri_off) = (nodes.len() as u32, tris.len() as u32);
            for &t in &order {
                let k = t as usize * 3;
                tris.push([m.indices[k] + base, m.indices[k + 1] + base, m.indices[k + 2] + base, 0]);
            }
            nodes.extend(local.iter().map(|n| Node { a: if n.count == 0 { n.a + node_off } else { n.a + tri_off }, ..*n }));
            let (lo, hi) = m.bounds();
            roots.push(MeshEntry { root: node_off, bounds: Aabb { min: lo, max: hi }, tris: [tri_off, order.len() as u32] });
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
    /// Builds the pipeline, on the RT cores when the device has them.
    pub fn new(gpu: &Gpu) -> PathTracer {
        PathTracer::with_backend(gpu, gpu.ray_query)
    }

    /// Same with a choice of the traversal: hardware (needs [`Gpu::ray_query`]) or software.
    pub fn with_backend(gpu: &Gpu, hardware: bool) -> PathTracer {
        let hw = hardware && gpu.ray_query;
        let d = &gpu.device;
        let shader = d.create_shader_module(wgpu::ShaderModuleDescriptor { label: Some("pathtrace"), source: wgpu::ShaderSource::Wgsl(if hw { concat!("enable wgpu_ray_query;\n", include_str!("shaders/gas.wgsl"), include_str!("shaders/surface.wgsl"), include_str!("shaders/backdrop.wgsl"), include_str!("shaders/lights.wgsl"), include_str!("shaders/pathtrace.wgsl"), include_str!("shaders/trace_hw.wgsl")) } else { concat!(include_str!("shaders/gas.wgsl"), include_str!("shaders/surface.wgsl"), include_str!("shaders/backdrop.wgsl"), include_str!("shaders/lights.wgsl"), include_str!("shaders/pathtrace.wgsl"), include_str!("shaders/trace_sw.wgsl")) }.into()) });
        let storage = |binding: u32, read_only: bool| wgpu::BindGroupLayoutEntry {
            binding,
            visibility: wgpu::ShaderStages::COMPUTE,
            ty: wgpu::BindingType::Buffer { ty: wgpu::BufferBindingType::Storage { read_only }, has_dynamic_offset: false, min_binding_size: None },
            count: None,
        };
        let mut entries = vec![
                wgpu::BindGroupLayoutEntry {
                    binding: 0,
                    visibility: wgpu::ShaderStages::COMPUTE,
                    ty: wgpu::BindingType::Buffer { ty: wgpu::BufferBindingType::Uniform, has_dynamic_offset: false, min_binding_size: None },
                    count: None,
                },
                storage(1, true),
                storage(2, true),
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
                    binding: 13,
                    visibility: wgpu::ShaderStages::COMPUTE,
                    ty: wgpu::BindingType::Texture { sample_type: wgpu::TextureSampleType::Float { filterable: true }, view_dimension: wgpu::TextureViewDimension::D2, multisampled: false },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry { binding: 14, visibility: wgpu::ShaderStages::COMPUTE, ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering), count: None },
                wgpu::BindGroupLayoutEntry {
                    binding: 11,
                    visibility: wgpu::ShaderStages::COMPUTE,
                    ty: wgpu::BindingType::Buffer { ty: wgpu::BufferBindingType::Uniform, has_dynamic_offset: false, min_binding_size: None },
                    count: None,
                },
            ];
        if hw {
            entries.push(wgpu::BindGroupLayoutEntry { binding: 12, visibility: wgpu::ShaderStages::COMPUTE, ty: wgpu::BindingType::AccelerationStructure { vertex_return: false }, count: None });
        } else {
            entries.extend([storage(3, true), storage(4, true)]);
        }
        let layout = d.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor { label: Some("pathtrace"), entries: &entries });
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
            placed: Vec::new(),
            hw,
            hw_blas: Vec::new(),
            hw_tlas: Vec::new(),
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
            backdrop: crate::gpu::EnvTexture::black(gpu),
            targets: None,
            samples: 0,
        }
    }

    /// Builds the bottom-level hierarchies of the meshes and uploads them.
    pub fn set_meshes(&mut self, gpu: &Gpu, meshes: &[Mesh]) {
        self.set_mesh_data(gpu, &MeshData::new(meshes, !self.hw));
    }

    /// Uploads hierarchies built beforehand (away from the interface thread).
    pub fn set_mesh_data(&mut self, gpu: &Gpu, data: &MeshData) {
        use wgpu::util::DeviceExt;
        let buf = |label: &str, bytes: &[u8]| gpu.device.create_buffer_init(&wgpu::util::BufferInitDescriptor { label: Some(label), contents: bytes, usage: wgpu::BufferUsages::STORAGE | if self.hw { wgpu::BufferUsages::BLAS_INPUT } else { wgpu::BufferUsages::empty() } });
        self.geo = Some(buf("pt geometry", bytemuck::cast_slice(&data.geo)));
        self.tris = Some(buf("pt triangles", bytemuck::cast_slice(&data.tris)));
        self.blas = Some(buf("pt blas", bytemuck::cast_slice(&data.nodes)));
        self.meshes = data.meshes.clone();
        self.samples = 0;
        if self.hw {
            self.build_hw_meshes(gpu, data);
        }
    }

    /// Bottom-level structures of the RT cores, over the shared vertex buffer.
    fn build_hw_meshes(&mut self, gpu: &Gpu, data: &MeshData) {
        use wgpu::util::DeviceExt;
        let index: Vec<u32> = data.tris.iter().flat_map(|t| [t[0], t[1], t[2]]).collect();
        let index = gpu.device.create_buffer_init(&wgpu::util::BufferInitDescriptor { label: Some("pt indices"), contents: bytemuck::cast_slice(&index), usage: wgpu::BufferUsages::BLAS_INPUT });
        let vertices = self.geo.as_ref().unwrap();
        let sizes: Vec<_> = data
            .meshes
            .iter()
            .map(|m| wgpu::BlasTriangleGeometrySizeDescriptor {
                vertex_format: wgpu::VertexFormat::Float32x3,
                vertex_count: (data.geo.len() / 2) as u32,
                index_format: Some(wgpu::IndexFormat::Uint32),
                index_count: Some(3 * m.tris[1]),
                flags: wgpu::AccelerationStructureGeometryFlags::OPAQUE,
            })
            .collect();
        self.hw_blas = sizes
            .iter()
            .map(|s| {
                (s.index_count != Some(0)).then(|| {
                    gpu.device.create_blas(
                        &wgpu::CreateBlasDescriptor { label: Some("pt blas"), flags: wgpu::AccelerationStructureFlags::PREFER_FAST_TRACE, update_mode: wgpu::AccelerationStructureUpdateMode::Build },
                        wgpu::BlasGeometrySizeDescriptors::Triangles { descriptors: vec![s.clone()] },
                    )
                })
            })
            .collect();
        let entries: Vec<_> = self
            .hw_blas
            .iter()
            .zip(&sizes)
            .zip(&data.meshes)
            .filter_map(|((b, size), m)| {
                b.as_ref().map(|blas| wgpu::BlasBuildEntry {
                    blas,
                    geometry: wgpu::BlasGeometries::TriangleGeometries(vec![wgpu::BlasTriangleGeometry {
                        size,
                        vertex_buffer: vertices,
                        first_vertex: 0,
                        vertex_stride: 32,
                        index_buffer: Some(&index),
                        first_index: Some(3 * m.tris[0]),
                        transform_buffer: None,
                        transform_buffer_offset: None,
                    }]),
                })
            })
            .collect();
        let mut enc = gpu.device.create_command_encoder(&wgpu::CommandEncoderDescriptor { label: Some("pt blas") });
        enc.build_acceleration_structures(entries.iter(), std::iter::empty());
        let built = gpu.queue.submit([enc.finish()]);
        if cfg!(target_vendor = "apple") {
            // The structure of a pose names those of the meshes by identifier: Metal does not see
            // that it depends on them, and would build it from unfinished ones.
            let _ = gpu.device.poll(wgpu::PollType::Wait { submission_index: Some(built), timeout: None });
        }
        self.hw_tlas.clear();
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

    /// Sets the decor or picture shown by [`crate::Background::Decor`] and
    /// [`crate::Background::Picture`].
    pub fn set_backdrop(&mut self, backdrop: crate::gpu::EnvTexture) {
        self.backdrop = backdrop;
        self.samples = 0;
    }

    /// Sets the scene: one frame per motion-blur pose (all with the same instances in the same
    /// order, at successive instants of the shutter interval). Restarts the accumulation.
    pub fn set_frames(&mut self, gpu: &Gpu, frames: &[Frame]) {
        let frames = &frames[..frames.len().min(MAX_SLICES)];
        let mut all_nodes: Vec<Node> = Vec::new();
        let mut all_insts: Vec<PtInstance> = Vec::new();
        let mut cells: Vec<crate::scene::CellSurface> = Vec::new();
        let mut placed = Vec::new();
        let mut hw_poses: Vec<Vec<wgpu::TlasInstance>> = Vec::new();
        for (k, f) in frames.iter().enumerate() {
            let mut items: Vec<(PtInstance, Aabb)> = Vec::new();
            let mut hw: Vec<wgpu::TlasInstance> = Vec::new();
            for i in &f.instances {
                let Some(m) = self.meshes.get(i.mesh as usize).copied() else { continue };
                if let Some(p) = pt_instance(i, if self.hw { m.tris[0] } else { m.root }, cells.len() as u32, f.glass) {
                    if self.hw {
                        let Some(blas) = self.hw_blas.get(i.mesh as usize).and_then(|b| b.as_ref()) else { continue };
                        let t = i.transform.transpose().to_cols_array();
                        let mask = if p.flags & F_PASS != 0 { 4 } else if p.flags & F_CUT != 0 { 2 } else { 1 };
                        hw.push(wgpu::TlasInstance::new(blas, std::array::from_fn(|k| t[k]), (all_insts.len() + items.len()) as u32, mask));
                    }
                    if k == 0 {
                        // The poses of a spring or of the oil are one object that moves.
                        placed.push((f.pose_sets.iter().find(|s| s.contains(&i.mesh)).map_or(i.mesh, |s| s.start), i.transform));
                    }
                    items.push((p, world_box(&m.bounds, i.transform)));
                }
            }
            if self.hw {
                all_insts.extend(items.iter().map(|x| x.0));
                hw_poses.push(hw);
                cells.extend_from_slice(&f.cells);
                continue;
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
        self.placed = placed;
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
        if self.hw {
            if hw_poses.is_empty() {
                hw_poses.push(Vec::new());
            }
            let mut enc = gpu.device.create_command_encoder(&wgpu::CommandEncoderDescriptor { label: Some("pt tlas") });
            for (k, pose) in hw_poses.into_iter().enumerate() {
                if self.hw_tlas.get(k).is_none_or(|t| t.1 < pose.len() as u32) {
                    let cap = (pose.len() as u32).next_power_of_two().max(16);
                    let t = gpu.device.create_tlas(&wgpu::CreateTlasDescriptor { label: Some("pt tlas"), max_instances: cap, flags: wgpu::AccelerationStructureFlags::PREFER_FAST_TRACE, update_mode: wgpu::AccelerationStructureUpdateMode::Build });
                    if k < self.hw_tlas.len() { self.hw_tlas[k] = (t, cap) } else { self.hw_tlas.push((t, cap)) }
                }
                let (tlas, cap) = &mut self.hw_tlas[k];
                if let Some(slots) = tlas.get_mut_slice(0..*cap as usize) {
                    for (s, i) in slots.iter_mut().zip(pose.into_iter().map(Some).chain(std::iter::repeat_with(|| None))) {
                        *s = i;
                    }
                }
                enc.build_acceleration_structures(std::iter::empty(), [&*tlas]);
            }
            gpu.queue.submit([enc.finish()]);
        }
        self.samples = 0;
    }

    /// Restarts the accumulation (after a camera or setting change).
    pub fn reset(&mut self) {
        self.samples = 0;
    }

    /// Pipeline of the real-time entry and the layout of its second group (hardware rays only).
    pub(crate) fn realtime_pipeline(&self, gpu: &Gpu) -> (wgpu::ComputePipeline, wgpu::BindGroupLayout) {
        let d = &gpu.device;
        let src = concat!("enable wgpu_ray_query;\n", include_str!("shaders/gas.wgsl"), include_str!("shaders/surface.wgsl"), include_str!("shaders/backdrop.wgsl"), include_str!("shaders/lights.wgsl"), include_str!("shaders/pathtrace.wgsl"), include_str!("shaders/trace_hw.wgsl"), include_str!("shaders/realtime.wgsl"));
        let shader = d.create_shader_module(wgpu::ShaderModuleDescriptor { label: Some("realtime"), source: wgpu::ShaderSource::Wgsl(src.into()) });
        let buffer = |binding, ty| wgpu::BindGroupLayoutEntry { binding, visibility: wgpu::ShaderStages::COMPUTE, ty: wgpu::BindingType::Buffer { ty, has_dynamic_offset: false, min_binding_size: None }, count: None };
        let mut entries = vec![buffer(0, wgpu::BufferBindingType::Uniform), buffer(1, wgpu::BufferBindingType::Storage { read_only: true })];
        use wgpu::TextureFormat::{R32Float, Rg32Float, Rgba16Float};
        for (k, format) in [Rgba16Float, Rgba16Float, Rgba16Float, R32Float, Rg32Float, R32Float].into_iter().enumerate() {
            entries.push(wgpu::BindGroupLayoutEntry { binding: 2 + k as u32, visibility: wgpu::ShaderStages::COMPUTE, ty: wgpu::BindingType::StorageTexture { access: wgpu::StorageTextureAccess::WriteOnly, format, view_dimension: wgpu::TextureViewDimension::D2 }, count: None });
        }
        let layout = d.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor { label: Some("realtime"), entries: &entries });
        let pl = d.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor { label: Some("realtime"), bind_group_layouts: &[Some(&self.layout), Some(&layout)], immediate_size: 0 });
        let pipeline = d.create_compute_pipeline(&wgpu::ComputePipelineDescriptor { label: Some("realtime"), layout: Some(&pl), module: &shader, entry_point: Some("realtime"), compilation_options: Default::default(), cache: None });
        (pipeline, layout)
    }

    /// Mesh and pose of every traced instance of the first frame, in the order of the shader.
    pub(crate) fn placed(&self) -> &[(crate::scene::MeshId, Mat4)] {
        &self.placed
    }

    /// Rays are traced by the RT cores.
    pub fn hardware(&self) -> bool {
        self.hw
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

    /// Bindings of the first group, one set per pose; `None` before a scene and an environment are
    /// set.
    pub(crate) fn binds(&self, gpu: &Gpu, accum: &wgpu::Buffer, radiance: &wgpu::TextureView) -> Option<Vec<wgpu::BindGroup>> {
        let (Some(geo), Some(tris), Some(blas), Some((tlas, _)), Some((insts, _)), Some((cells, _)), Some((_, env_view, cdf, _, _))) =
            (&self.geo, &self.tris, &self.blas, &self.tlas, &self.insts, &self.cells, &self.env)
        else {
            return None;
        };
        // One set of bindings per pose: a hardware sample sees one pose, in turn.
        let poses = if self.hw { (self.n_slices.max(1) as usize).min(self.hw_tlas.len()) } else { 1 };
        let binds = (0..poses)
            .map(|k| {
                let buffers = [(0, &self.params), (1, geo), (2, tris), (5, insts), (6, cdf), (7, accum), (10, cells), (11, &self.gas)];
                let mut e: Vec<wgpu::BindGroupEntry> = buffers.into_iter().map(|(binding, b)| wgpu::BindGroupEntry { binding, resource: b.as_entire_binding() }).collect();
                e.push(wgpu::BindGroupEntry { binding: 8, resource: wgpu::BindingResource::TextureView(env_view) });
                e.push(wgpu::BindGroupEntry { binding: 9, resource: wgpu::BindingResource::TextureView(radiance) });
                e.push(wgpu::BindGroupEntry { binding: 13, resource: wgpu::BindingResource::TextureView(&self.backdrop.view) });
                e.push(wgpu::BindGroupEntry { binding: 14, resource: wgpu::BindingResource::Sampler(&self.backdrop.sampler) });
                if self.hw {
                    e.push(wgpu::BindGroupEntry { binding: 12, resource: self.hw_tlas[k].0.as_binding() });
                } else {
                    e.push(wgpu::BindGroupEntry { binding: 3, resource: blas.as_entire_binding() });
                    e.push(wgpu::BindGroupEntry { binding: 4, resource: tlas.as_entire_binding() });
                }
                gpu.device.create_bind_group(&wgpu::BindGroupDescriptor { label: Some("pathtrace"), layout: &self.layout, entries: &e })
            })
            .collect();
        Some(binds)
    }

    /// Camera, environment and options of sample `sample`.
    pub(crate) fn write_params(&self, gpu: &Gpu, size: [u32; 2], camera: &Camera, settings: &TraceSettings, sample: u32) {
        let (right, up, fwd) = crate::realtime::camera_axes(camera);
        let (env_size, mean) = self.env.as_ref().map_or(([1, 1], &1.0), |e| (e.3, &e.4));
            let p = Params {
                cam_pos: camera.position.extend(1.0).to_array(),
                cam_right: right.extend(0.0).to_array(),
                cam_up: up.extend(0.0).to_array(),
                cam_fwd: fwd.extend(0.0).to_array(),
                lens: [camera.aperture_radius(), camera.focus_distance(), (0.5 * camera.vfov()).tan(), size[0] as f32 / size[1] as f32],
                plane: self.plane.unwrap_or([0.0; 4]),
                info: [size[0], size[1], sample, self.n_slices.max(1)],
                opts: [settings.max_bounces.clamp(1, 64), self.plane.is_some() as u32, env_size[0], env_size[1]],
                envp: [settings.render.env_intensity, settings.render.env_yaw, *mean, settings.render.lights.count() as f32],
                slices: self.slices,
                background: settings.render.background_uniform(size, camera.vfov(), self.backdrop.size()),
                lights: settings.render.lights.list,
            };
            gpu.queue.write_buffer(&self.params, 0, bytemuck::bytes_of(&p));
    }

    /// Adds `spp` samples per pixel at `size` and tone-maps the running mean.
    pub fn render(&mut self, gpu: &Gpu, size: [u32; 2], camera: &Camera, settings: &TraceSettings, spp: u32) -> &Output {
        let size = [size[0].clamp(1, 8192), size[1].clamp(1, 8192)];
        self.targets(gpu, size);
        if self.env.is_none() {
            self.set_environment(gpu, &EnvMap::preset(crate::env::EnvPreset::Studio, 512));
        }
        let t = self.targets.as_ref().unwrap();
        let Some(binds) = self.binds(gpu, &t.accum, &t.radiance) else {
            return &self.targets.as_ref().unwrap().output;
        };
        for _ in 0..spp.max(1) {
            self.write_params(gpu, size, camera, settings, self.samples);
            let mut enc = gpu.device.create_command_encoder(&wgpu::CommandEncoderDescriptor { label: Some("pathtrace") });
            {
                let mut pass = enc.begin_compute_pass(&wgpu::ComputePassDescriptor { label: Some("pathtrace"), timestamp_writes: None });
                pass.set_pipeline(&self.pipeline);
                pass.set_bind_group(0, &binds[self.samples as usize % binds.len()], &[]);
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
        let t = self.targets.as_ref().ok_or(t!("nothing rendered"))?;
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

