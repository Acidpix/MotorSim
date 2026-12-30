//! Real-time raster view: MSAA ×4 into a linear radiance target, then tone mapping.

use crate::camera::Camera;
use crate::env::exposure_scale;
use crate::gpu::{EnvTexture, Gpu, HDR_FORMAT, Output, Tonemap};
use crate::mesh::Mesh;
use crate::particles::{FlowPaths, Particles};
use crate::scene::{Frame, Instance, flags};
use glam::Mat3;

/// What the camera sees behind the engine. Lighting and reflections always come from the
/// environment.
#[derive(Debug, Clone, Copy, PartialEq, Default, serde::Serialize, serde::Deserialize)]
pub enum Background {
    /// The environment that lights the engine.
    #[default]
    Environment,
    /// Pure black.
    Black,
    /// One colour, linear sRGB, 1 being the display white.
    Colour([f32; 3]),
    /// Vertical gradient, bottom and top of the image.
    Gradient([f32; 3], [f32; 3]),
    /// Another environment (`set_backdrop` of the renderers), which does not light the engine.
    Decor,
    /// A picture fixed to the screen (`set_backdrop` of the renderers).
    Picture,
}

/// How a picture fills the view.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub enum Fit {
    /// Whole view covered, the picture cropped.
    #[default]
    Cover,
    /// Whole picture shown, black around it.
    Contain,
    /// Stretched to the view.
    Stretch,
}

/// Per-frame settings shared with the path tracer.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RenderSettings {
    /// Exposure value at ISO 100.
    pub ev100: f32,
    /// Environment multiplier.
    pub env_intensity: f32,
    /// Environment rotation about z, rad.
    pub env_yaw: f32,
    /// Background.
    pub background: Background,
    /// Blur of the environment, decor or picture seen behind the engine, 0 (sharp) to 1.
    pub background_blur: f32,
    /// Rotation of a decor about z, rad.
    pub decor_yaw: f32,
    /// Multiplier of a decor or picture.
    pub backdrop_gain: f32,
    /// Framing of a picture.
    pub fit: Fit,
    /// Lights placed around the engine, besides the environment.
    pub lights: crate::lights::Lights,
}

impl Default for RenderSettings {
    fn default() -> Self {
        RenderSettings { ev100: 9.0, env_intensity: 1.0, env_yaw: 0.0, background: Background::Environment, background_blur: 0.0, decor_yaw: 0.0, backdrop_gain: 1.0, fit: Fit::Cover, lights: Default::default() }
    }
}

impl RenderSettings {
    /// Shader form of the background (see `backdrop.wgsl`), for an image of `size` pixels, a vertical
    /// field of view `vfov` (rad) and a backdrop of `texture` texels.
    pub(crate) fn background_uniform(&self, size: [u32; 2], vfov: f32, texture: [u32; 2]) -> [[f32; 4]; 3] {
        // The backdrop does not depend on the exposure of the engine.
        let k = 1.0 / exposure_scale(self.ev100);
        let ([w, h], [tw, th]) = (size.map(|x| x as f32), texture.map(|x| x as f32));
        let colour = |c: [f32; 3]| crate::env::exposed_value(c).map(|x| x * k);
        let gain = self.backdrop_gain * k;
        let (a, b, mode, c) = match self.background {
            Background::Environment => ([0.0; 3], [0.0; 3], 0.0, [0.0; 4]),
            Background::Black => ([0.0; 3], [0.0; 3], 1.0, [0.0; 4]),
            Background::Colour(c) => (colour(c), colour(c), 1.0, [0.0; 4]),
            Background::Gradient(a, b) => (colour(a), colour(b), 1.0, [0.0; 4]),
            Background::Decor => ([0.0; 3], [0.0; 3], 2.0, [self.decor_yaw, 0.0, gain, (vfov / h * tw / std::f32::consts::TAU).max(1.0).log2()]),
            Background::Picture => {
                // Aspect of the view over that of the picture.
                let q = (w / h) / (tw / th);
                let (x, y) = match self.fit {
                    Fit::Stretch => (1.0, 1.0),
                    Fit::Cover => (q.min(1.0), (1.0 / q).min(1.0)),
                    Fit::Contain => (q.max(1.0), (1.0 / q).max(1.0)),
                };
                ([0.0; 3], [0.0; 3], 3.0, [0.5 * x, 0.5 * y, gain, (tw * x / w).max(th * y / h).max(1.0).log2()])
            }
        };
        [[a[0], a[1], a[2], mode], [b[0], b[1], b[2], self.background_blur.clamp(0.0, 1.0)], c]
    }
}

const MSAA: u32 = 4;
const DEPTH: wgpu::TextureFormat = wgpu::TextureFormat::Depth24PlusStencil8;

/// Per-instance vertex data (13 vec4 attributes).
#[repr(C)]
#[derive(Debug, Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
pub(crate) struct GpuInstance {
    model: [[f32; 4]; 4],
    normal: [[f32; 4]; 3],
    base: [f32; 4],
    emission: [f32; 4],
    mat: [f32; 4],
    clip_a: [f32; 4],
    clip_b: [f32; 4],
    clip_c: [f32; 4],
}

impl GpuInstance {
    pub(crate) fn new(i: &Instance) -> Self {
        let n = Mat3::from_mat4(i.transform).inverse().transpose();
        let m = &i.material;
        let (ca, cb, cc) = match i.clip {
            Some(c) => ([c.origin.x, c.origin.y, c.origin.z, c.radius], [c.axis.x, c.axis.y, c.axis.z, c.z[0]], [c.z[1], 1.0, 0.0, 0.0]),
            None => ([0.0; 4], [0.0; 4], [0.0; 4]),
        };
        let mut cc = cc;
        if let Some((first, n)) = i.cells {
            cc[2] = first as f32;
            cc[3] = n as f32;
        }
        // Without a clip its slot carries the bore radii of a duct wall.
        let ca = if i.clip.is_none() { [i.bore[0], i.bore[1], i.cells.map_or(0.0, |c| c.1 as f32), 0.0] } else { ca };
        GpuInstance {
            model: i.transform.to_cols_array_2d(),
            normal: [n.x_axis.extend(0.0).to_array(), n.y_axis.extend(0.0).to_array(), n.z_axis.extend(0.0).to_array()],
            base: [m.base[0], m.base[1], m.base[2], m.alpha],
            emission: [m.emission[0], m.emission[1], m.emission[2], 0.0],
            mat: [m.metallic, m.roughness, m.flags as f32, m.ior],
            clip_a: ca,
            clip_b: cb,
            clip_c: cc,
        }
    }
}

#[repr(C)]
#[derive(Debug, Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
struct Globals {
    view_proj: [[f32; 4]; 4],
    inv_view_proj: [[f32; 4]; 4],
    camera: [f32; 4],
    plane: [f32; 4],
    params: [f32; 4],
    viewport: [f32; 4],
    background: [[f32; 4]; 3],
    lights: [crate::lights::AreaLight; crate::lights::MAX_LIGHTS],
}

#[repr(C)]
#[derive(Debug, Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
struct Vertex {
    pos: [f32; 3],
    nrm: [f32; 3],
    coord: f32,
}

struct Targets {
    size: [u32; 2],
    color: wgpu::TextureView,
    depth: wgpu::TextureView,
    resolve: wgpu::TextureView,
    output: Output,
}

/// The raster renderer.
pub struct RasterRenderer {
    opaque: wgpu::RenderPipeline,
    /// Solids of the section: marks in the stencil where their nearest surface is a back face.
    section: wgpu::RenderPipeline,
    /// Moves the depth of those pixels to the section plane.
    cap: wgpu::RenderPipeline,
    transparent: wgpu::RenderPipeline,
    background: wgpu::RenderPipeline,
    /// Gas in the cylinders, one box each.
    gas: wgpu::RenderPipeline,
    gas_buf: wgpu::Buffer,
    layout: wgpu::BindGroupLayout,
    tonemap: Tonemap,
    globals: wgpu::Buffer,
    vertices: Option<wgpu::Buffer>,
    indices: Option<wgpu::Buffer>,
    /// First index, index count of each mesh.
    ranges: Vec<(u32, u32)>,
    /// Lighter versions of each mesh, finest first: size of the cells, range in the index buffer.
    lighter: Vec<Vec<(f32, (u32, u32))>>,
    /// Bounding sphere of each mesh.
    spheres: Vec<(glam::Vec3, f32)>,
    /// Triangles drawn in the last image.
    drawn: usize,
    instances: Option<wgpu::Buffer>,
    instance_cap: usize,
    cells: Option<(wgpu::Buffer, usize)>,
    particles: Particles,
    env: Option<EnvTexture>,
    backdrop: EnvTexture,
    targets: Option<Targets>,
}

impl RasterRenderer {
    /// Builds the pipelines.
    pub fn new(gpu: &Gpu) -> RasterRenderer {
        let d = &gpu.device;
        let shader = d.create_shader_module(wgpu::ShaderModuleDescriptor { label: Some("raster"), source: wgpu::ShaderSource::Wgsl(concat!(include_str!("shaders/gas.wgsl"), include_str!("shaders/surface.wgsl"), include_str!("shaders/backdrop.wgsl"), include_str!("shaders/lights.wgsl"), include_str!("shaders/raster.wgsl")).into()) });
        let layout = d.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("raster globals"),
            entries: &[
                wgpu::BindGroupLayoutEntry {
                    binding: 0,
                    visibility: wgpu::ShaderStages::VERTEX_FRAGMENT,
                    ty: wgpu::BindingType::Buffer { ty: wgpu::BufferBindingType::Uniform, has_dynamic_offset: false, min_binding_size: None },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 1,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Texture { sample_type: wgpu::TextureSampleType::Float { filterable: true }, view_dimension: wgpu::TextureViewDimension::D2, multisampled: false },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry { binding: 2, visibility: wgpu::ShaderStages::FRAGMENT, ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering), count: None },
                wgpu::BindGroupLayoutEntry {
                    binding: 3,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Buffer { ty: wgpu::BufferBindingType::Storage { read_only: true }, has_dynamic_offset: false, min_binding_size: None },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 4,
                    visibility: wgpu::ShaderStages::VERTEX_FRAGMENT,
                    ty: wgpu::BindingType::Buffer { ty: wgpu::BufferBindingType::Uniform, has_dynamic_offset: false, min_binding_size: None },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 13,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Texture { sample_type: wgpu::TextureSampleType::Float { filterable: true }, view_dimension: wgpu::TextureViewDimension::D2, multisampled: false },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry { binding: 14, visibility: wgpu::ShaderStages::FRAGMENT, ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering), count: None },
            ],
        });
        let pl = d.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor { label: Some("raster"), bind_group_layouts: &[Some(&layout)], immediate_size: 0 });
        let vertex_attrs = wgpu::vertex_attr_array![0 => Float32x3, 1 => Float32x3, 15 => Float32];
        let instance_attrs = wgpu::vertex_attr_array![
            2 => Float32x4, 3 => Float32x4, 4 => Float32x4, 5 => Float32x4,
            6 => Float32x4, 7 => Float32x4, 8 => Float32x4,
            9 => Float32x4, 10 => Float32x4, 11 => Float32x4,
            12 => Float32x4, 13 => Float32x4, 14 => Float32x4
        ];
        let buffers = [
            wgpu::VertexBufferLayout { array_stride: std::mem::size_of::<Vertex>() as u64, step_mode: wgpu::VertexStepMode::Vertex, attributes: &vertex_attrs },
            wgpu::VertexBufferLayout { array_stride: std::mem::size_of::<GpuInstance>() as u64, step_mode: wgpu::VertexStepMode::Instance, attributes: &instance_attrs },
        ];
        let buffers = buffers.map(Some);
        let mark = |op| wgpu::StencilFaceState { compare: wgpu::CompareFunction::Always, fail_op: wgpu::StencilOperation::Keep, depth_fail_op: wgpu::StencilOperation::Keep, pass_op: op };
        let make = |label: &str, blend: Option<wgpu::BlendState>, depth_write: bool, stencil: wgpu::StencilState| {
            d.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                label: Some(label),
                layout: Some(&pl),
                vertex: wgpu::VertexState { module: &shader, entry_point: Some("vs_main"), buffers: &buffers, compilation_options: Default::default() },
                fragment: Some(wgpu::FragmentState {
                    module: &shader,
                    entry_point: Some("fs_main"),
                    targets: &[Some(wgpu::ColorTargetState { format: HDR_FORMAT, blend, write_mask: wgpu::ColorWrites::ALL })],
                    compilation_options: Default::default(),
                }),
                // No culling: back faces carry the cut faces and the inside of open pipes.
                primitive: wgpu::PrimitiveState { cull_mode: None, ..Default::default() },
                depth_stencil: Some(wgpu::DepthStencilState { format: DEPTH, depth_write_enabled: Some(depth_write), depth_compare: Some(wgpu::CompareFunction::Less), stencil: stencil.clone(), bias: Default::default() }),
                multisample: wgpu::MultisampleState { count: MSAA, ..Default::default() },
                multiview_mask: None,
                cache: None,
            })
        };
        let opaque = make("raster opaque", None, true, Default::default());
        // Front faces clear the mark, back faces set it; the nearest one has the last word.
        let section = make("raster section", None, true, wgpu::StencilState { front: mark(wgpu::StencilOperation::Zero), back: mark(wgpu::StencilOperation::Replace), read_mask: 0xff, write_mask: 0xff });
        let transparent = make("raster transparent", Some(wgpu::BlendState::ALPHA_BLENDING), false, Default::default());
        let background = d.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("raster background"),
            layout: Some(&pl),
            vertex: wgpu::VertexState { module: &shader, entry_point: Some("vs_background"), buffers: &[], compilation_options: Default::default() },
            fragment: Some(wgpu::FragmentState {
                module: &shader,
                entry_point: Some("fs_background"),
                targets: &[Some(wgpu::ColorTargetState { format: HDR_FORMAT, blend: None, write_mask: wgpu::ColorWrites::ALL })],
                compilation_options: Default::default(),
            }),
            primitive: wgpu::PrimitiveState::default(),
            depth_stencil: Some(wgpu::DepthStencilState { format: DEPTH, depth_write_enabled: Some(false), depth_compare: Some(wgpu::CompareFunction::Always), stencil: Default::default(), bias: Default::default() }),
            multisample: wgpu::MultisampleState { count: MSAA, ..Default::default() },
            multiview_mask: None,
            cache: None,
        });
        let marked = wgpu::StencilFaceState { compare: wgpu::CompareFunction::Equal, ..mark(wgpu::StencilOperation::Keep) };
        let cap = d.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("raster cap depth"),
            layout: Some(&pl),
            vertex: wgpu::VertexState { module: &shader, entry_point: Some("vs_background"), buffers: &[], compilation_options: Default::default() },
            fragment: Some(wgpu::FragmentState {
                module: &shader,
                entry_point: Some("fs_cap"),
                targets: &[Some(wgpu::ColorTargetState { format: HDR_FORMAT, blend: None, write_mask: wgpu::ColorWrites::empty() })],
                compilation_options: Default::default(),
            }),
            primitive: wgpu::PrimitiveState::default(),
            depth_stencil: Some(wgpu::DepthStencilState { format: DEPTH, depth_write_enabled: Some(true), depth_compare: Some(wgpu::CompareFunction::Always), stencil: wgpu::StencilState { front: marked, back: marked, read_mask: 0xff, write_mask: 0 }, bias: Default::default() }),
            multisample: wgpu::MultisampleState { count: MSAA, ..Default::default() },
            multiview_mask: None,
            cache: None,
        });
        // Drawn by the far sides of the boxes, so that it also works from inside; the shader puts the
        // depth at the entry of the gas.
        let gas = d.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("raster gas"),
            layout: Some(&pl),
            vertex: wgpu::VertexState { module: &shader, entry_point: Some("vs_gas"), buffers: &[], compilation_options: Default::default() },
            fragment: Some(wgpu::FragmentState {
                module: &shader,
                entry_point: Some("fs_gas"),
                targets: &[Some(wgpu::ColorTargetState { format: HDR_FORMAT, blend: Some(wgpu::BlendState::PREMULTIPLIED_ALPHA_BLENDING), write_mask: wgpu::ColorWrites::ALL })],
                compilation_options: Default::default(),
            }),
            primitive: wgpu::PrimitiveState { cull_mode: Some(wgpu::Face::Front), ..Default::default() },
            depth_stencil: Some(wgpu::DepthStencilState { format: DEPTH, depth_write_enabled: Some(false), depth_compare: Some(wgpu::CompareFunction::Less), stencil: Default::default(), bias: Default::default() }),
            multisample: wgpu::MultisampleState { count: MSAA, ..Default::default() },
            multiview_mask: None,
            cache: None,
        });
        let gas_buf = d.create_buffer(&wgpu::BufferDescriptor { label: Some("gases"), size: std::mem::size_of::<crate::gas::GasFrame>() as u64, usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST, mapped_at_creation: false });
        let globals = d.create_buffer(&wgpu::BufferDescriptor { label: Some("raster globals"), size: std::mem::size_of::<Globals>() as u64, usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST, mapped_at_creation: false });
        RasterRenderer {
            opaque,
            section,
            cap,
            transparent,
            background,
            gas,
            gas_buf,
            layout,
            tonemap: Tonemap::new(gpu),
            globals,
            vertices: None,
            indices: None,
            ranges: Vec::new(),
            lighter: Vec::new(),
            spheres: Vec::new(),
            drawn: 0,
            instances: None,
            instance_cap: 0,
            cells: None,
            particles: Particles::new(gpu, HDR_FORMAT, Some(DEPTH), MSAA),
            env: None,
            backdrop: EnvTexture::black(gpu),
            targets: None,
        }
    }

    /// Uploads the meshes of a scene (call again after a rebuild).
    pub fn set_meshes(&mut self, gpu: &Gpu, meshes: &[Mesh]) {
        self.set_detailed(gpu, meshes, &[]);
    }

    /// Uploads the meshes of an engine with their lighter versions, drawn where the difference is under a pixel.
    pub fn set_scene(&mut self, gpu: &Gpu, scene: &crate::EngineScene) {
        self.set_detailed(gpu, &scene.meshes, &scene.lighter);
    }

    /// Triangles drawn in the last image.
    pub fn triangles_drawn(&self) -> usize {
        self.drawn
    }

    fn set_detailed(&mut self, gpu: &Gpu, meshes: &[Mesh], lighter: &[Vec<crate::lod::Lighter>]) {
        let mut verts: Vec<Vertex> = Vec::new();
        let mut idx: Vec<u32> = Vec::new();
        let mut add = |m: &Mesh| -> (u32, u32) {
            // Indices into the whole vertex buffer, not a base vertex given to the draw call: the
            // virtual Metal device of GitHub's Macs ignores it.
            let base = verts.len() as u32;
            let range = (idx.len() as u32, m.indices.len() as u32);
            verts.extend(m.positions.iter().zip(&m.normals).enumerate().map(|(i, (p, n))| Vertex { pos: p.to_array(), nrm: n.to_array(), coord: m.coords.get(i).copied().unwrap_or(0.0) }));
            idx.extend(m.indices.iter().map(|i| i + base));
            range
        };
        self.ranges = meshes.iter().map(&mut add).collect();
        self.lighter = (0..meshes.len()).map(|i| lighter.get(i).into_iter().flatten().map(|l| (l.cell, add(&l.mesh))).collect()).collect();
        self.spheres = meshes.iter().map(|m| { let (lo, hi) = m.bounds(); ((lo + hi) * 0.5, 0.5 * (hi - lo).length()) }).collect();
        if verts.is_empty() {
            verts.push(Vertex { pos: [0.0; 3], nrm: [0.0, 0.0, 1.0], coord: 0.0 });
            idx.extend_from_slice(&[0, 0, 0]);
        }
        use wgpu::util::DeviceExt;
        self.vertices = Some(gpu.device.create_buffer_init(&wgpu::util::BufferInitDescriptor { label: Some("raster vertices"), contents: bytemuck::cast_slice(&verts), usage: wgpu::BufferUsages::VERTEX }));
        self.indices = Some(gpu.device.create_buffer_init(&wgpu::util::BufferInitDescriptor { label: Some("raster indices"), contents: bytemuck::cast_slice(&idx), usage: wgpu::BufferUsages::INDEX }));
    }

    /// Sets the ducts the particles run through (after a rebuild).
    pub fn set_flow_paths(&mut self, gpu: &Gpu, paths: &FlowPaths) {
        self.particles.set_paths(gpu, paths);
    }

    /// Sets the environment lighting.
    pub fn set_environment(&mut self, env: EnvTexture) {
        self.env = Some(env);
    }

    /// Sets the decor or picture shown by [`Background::Decor`] and [`Background::Picture`].
    pub fn set_backdrop(&mut self, backdrop: EnvTexture) {
        self.backdrop = backdrop;
    }

    /// Mean luminance of the environment, cd/m² (0 before one is set).
    pub fn environment_luminance(&self) -> f32 {
        self.env.as_ref().map(|e| e.mean_luminance).unwrap_or(0.0)
    }

    fn targets(&mut self, gpu: &Gpu, size: [u32; 2]) {
        if self.targets.as_ref().is_some_and(|t| t.size == size) {
            return;
        }
        let tex = |label: &str, format: wgpu::TextureFormat, samples: u32, usage: wgpu::TextureUsages| {
            gpu.device
                .create_texture(&wgpu::TextureDescriptor {
                    label: Some(label),
                    size: wgpu::Extent3d { width: size[0], height: size[1], depth_or_array_layers: 1 },
                    mip_level_count: 1,
                    sample_count: samples,
                    dimension: wgpu::TextureDimension::D2,
                    format,
                    usage,
                    view_formats: &[],
                })
                .create_view(&wgpu::TextureViewDescriptor::default())
        };
        self.targets = Some(Targets {
            size,
            color: tex("raster msaa", HDR_FORMAT, MSAA, wgpu::TextureUsages::RENDER_ATTACHMENT),
            depth: tex("raster depth", DEPTH, MSAA, wgpu::TextureUsages::RENDER_ATTACHMENT),
            resolve: tex("raster resolve", HDR_FORMAT, 1, wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING),
            output: Output::new(gpu, size),
        });
    }

    /// The last rendered image.
    pub fn output(&self) -> Option<&Output> {
        self.targets.as_ref().map(|t| &t.output)
    }

    /// Renders `frame` seen by `camera` into an image of `size` pixels.
    pub fn render(&mut self, gpu: &Gpu, size: [u32; 2], camera: &Camera, frame: &Frame, settings: &RenderSettings) -> &Output {
        let size = [size[0].clamp(1, 8192), size[1].clamp(1, 8192)];
        self.targets(gpu, size);
        if self.env.is_none() {
            self.env = Some(EnvTexture::new(gpu, &crate::env::EnvMap::preset(crate::env::EnvPreset::Studio, 512)));
        }
        let aspect = size[0] as f32 / size[1] as f32;
        let vp = camera.projection(aspect) * camera.view();
        let env = self.env.as_ref().unwrap();
        let g = Globals {
            view_proj: vp.to_cols_array_2d(),
            inv_view_proj: vp.inverse().to_cols_array_2d(),
            camera: camera.position.extend(1.0).to_array(),
            plane: frame.plane.map(|p| p.to_array()).unwrap_or([0.0; 4]),
            params: [if frame.plane.is_some() { 1.0 } else { 0.0 }, settings.env_intensity, settings.env_yaw, (env.mips.saturating_sub(1)) as f32],
            viewport: [size[0] as f32, size[1] as f32, frame.rim, settings.lights.count() as f32],
            background: settings.background_uniform(size, camera.vfov(), self.backdrop.size()),
            lights: settings.lights.list,
        };
        gpu.queue.write_buffer(&self.globals, 0, bytemuck::bytes_of(&g));

        // Opaque first, then transparent back to front.
        let mut order: Vec<usize> = (0..frame.instances.len()).filter(|&i| (frame.instances[i].mesh as usize) < self.ranges.len()).collect();
        let is_transparent = |i: &Instance| i.material.alpha < 0.999 || i.material.flags & flags::GHOST != 0;
        let is_cut = |i: &Instance| frame.plane.is_some() && i.material.flags & flags::CUT != 0;
        order.sort_by(|&a, &b| {
            let (ia, ib) = (&frame.instances[a], &frame.instances[b]);
            match (is_transparent(ia), is_transparent(ib)) {
                (false, true) => std::cmp::Ordering::Less,
                (true, false) => std::cmp::Ordering::Greater,
                // Solids of the section before what stands inside them.
                (false, false) => is_cut(ib).cmp(&is_cut(ia)),
                (true, true) => {
                    let da = camera.position.distance_squared(ia.transform.w_axis.truncate());
                    let db = camera.position.distance_squared(ib.transform.w_axis.truncate());
                    db.total_cmp(&da)
                }
            }
        });
        let data: Vec<GpuInstance> = order.iter().map(|&i| GpuInstance::new(&frame.instances[i])).collect();
        if data.len() > self.instance_cap || self.instances.is_none() {
            self.instance_cap = data.len().next_power_of_two().max(64);
            self.instances = Some(gpu.device.create_buffer(&wgpu::BufferDescriptor {
                label: Some("raster instances"),
                size: (self.instance_cap * std::mem::size_of::<GpuInstance>()) as u64,
                usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
                mapped_at_creation: false,
            }));
        }
        let inst_buf = self.instances.as_ref().unwrap();
        if !data.is_empty() {
            gpu.queue.write_buffer(inst_buf, 0, bytemuck::cast_slice(&data));
        }
        crate::gpu::upload_cells(gpu, &mut self.cells, &frame.cells);
        gpu.queue.write_buffer(&self.gas_buf, 0, bytemuck::bytes_of(&frame.gas));
        let bind = gpu.device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("raster globals"),
            layout: &self.layout,
            entries: &[
                wgpu::BindGroupEntry { binding: 0, resource: self.globals.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 1, resource: wgpu::BindingResource::TextureView(&env.view) },
                wgpu::BindGroupEntry { binding: 2, resource: wgpu::BindingResource::Sampler(&env.sampler) },
                wgpu::BindGroupEntry { binding: 3, resource: self.cells.as_ref().unwrap().0.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 4, resource: self.gas_buf.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 13, resource: wgpu::BindingResource::TextureView(&self.backdrop.view) },
                wgpu::BindGroupEntry { binding: 14, resource: wgpu::BindingResource::Sampler(&self.backdrop.sampler) },
            ],
        });
        // Pixels per unit of slope at the middle of the image.
        let per_radian = 0.5 * size[1] as f32 / (0.5 * camera.vfov()).tan();
        let mut drawn = 0;
        let t = self.targets.as_ref().unwrap();
        let mut enc = gpu.device.create_command_encoder(&wgpu::CommandEncoderDescriptor { label: Some("raster") });
        self.particles.advance(gpu, &mut enc, &frame.flow, &frame.gas, &frame.particles);
        let particles = self.particles.view(gpu, vp, camera.position, frame.plane.map(|p| (p, frame.particles.cut)), size[1] as f32);
        {
            let mut pass = enc.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("raster"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment { view: &t.color, depth_slice: None, resolve_target: Some(&t.resolve), ops: wgpu::Operations { load: wgpu::LoadOp::Clear(wgpu::Color::BLACK), store: wgpu::StoreOp::Discard } })],
                depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment { view: &t.depth, depth_ops: Some(wgpu::Operations { load: wgpu::LoadOp::Clear(1.0), store: wgpu::StoreOp::Discard }), stencil_ops: Some(wgpu::Operations { load: wgpu::LoadOp::Clear(0), store: wgpu::StoreOp::Discard }) }),
                timestamp_writes: None,
                occlusion_query_set: None,
                multiview_mask: None,
            });
            pass.set_bind_group(0, &bind, &[]);
            pass.set_pipeline(&self.background);
            pass.draw(0..3, 0..1);
            if let (Some(vb), Some(ib)) = (&self.vertices, &self.indices) {
                pass.set_vertex_buffer(0, vb.slice(..));
                pass.set_vertex_buffer(1, inst_buf.slice(..));
                pass.set_index_buffer(ib.slice(..), wgpu::IndexFormat::Uint32);
                let mut transparent = false;
                let mut section = order.first().is_some_and(|&i| is_cut(&frame.instances[i]) && !is_transparent(&frame.instances[i]));
                pass.set_stencil_reference(1);
                pass.set_pipeline(if section { &self.section } else { &self.opaque });
                for (k, &i) in order.iter().enumerate() {
                    let inst = &frame.instances[i];
                    if section && (!is_cut(inst) || is_transparent(inst)) {
                        section = false;
                        pass.set_pipeline(&self.cap);
                        pass.draw(0..3, 0..1);
                        pass.set_pipeline(&self.opaque);
                    }
                    if !transparent && is_transparent(inst) {
                        transparent = true;
                        pass.set_pipeline(&self.transparent);
                    }
                    let mesh = inst.mesh as usize;
                    let (mut first, mut count) = self.ranges[mesh];
                    let lighter = &self.lighter[mesh];
                    if !lighter.is_empty() {
                        // Pixels per metre of the mesh at its nearest point.
                        let (c, r) = self.spheres[mesh];
                        let size = [inst.transform.x_axis, inst.transform.y_axis, inst.transform.z_axis].map(|a| a.truncate().length()).into_iter().fold(0.0, f32::max);
                        let near = inst.transform.transform_point3(c).distance(camera.position) - r * size;
                        let k = if near > 0.0 { crate::lod::choose(lighter.iter().map(|l| l.0), size * per_radian / near) } else { 0 };
                        if k > 0 {
                            (first, count) = lighter[k - 1].1;
                        }
                    }
                    drawn += count as usize / 3;
                    if count > 0 {
                        pass.draw_indexed(first..first + count, 0, k as u32..k as u32 + 1);
                    }
                }
                if frame.gas.cylinders() > 0 {
                    pass.set_pipeline(&self.gas);
                    pass.draw(0..36, 0..frame.gas.cylinders());
                }
                if let Some(b) = &particles {
                    self.particles.draw(&mut pass, b);
                }
            }
        }
        self.tonemap.run(gpu, &mut enc, &t.resolve, &t.output, exposure_scale(settings.ev100), 1.0);
        self.drawn = drawn;
        gpu.queue.submit([enc.finish()]);
        &self.targets.as_ref().unwrap().output
    }
}
