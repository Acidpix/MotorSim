//! Live x-ray blueprint of an engine: solid parts shaded, clear housings, outlines and creases as lines, in
//! orthographic projection. The picture holds ink densities (white, premultiplied by its opacity), which the
//! interface tints with its own colours.

use crate::gpu::Gpu;
use crate::mesh::Mesh;
use crate::scene::{Instance, flags};
use bytemuck::{Pod, Zeroable};
use glam::{Mat3, Mat4, Vec3};

const SURFACE: wgpu::TextureFormat = wgpu::TextureFormat::Rgba16Float;
const DEPTH: wgpu::TextureFormat = wgpu::TextureFormat::Depth32Float;
const PICTURE: wgpu::TextureFormat = wgpu::TextureFormat::Rgba8Unorm;

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct Vertex {
    p: [f32; 3],
    n: [i8; 4],
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct Uniforms {
    clip: [[f32; 4]; 4],
    right: [f32; 4],
    up: [f32; 4],
    back: [f32; 4],
    samples: [u32; 4],
}

/// Orthographic view of a scene.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Ortho {
    /// World to view: x right, y up, z towards the viewer.
    pub rotation: Mat3,
    /// Point of the view plane at the centre of the picture, m.
    pub centre: [f32; 2],
    /// Pixels per metre.
    pub scale: f32,
    /// Nearest and farthest `z` in view, m.
    pub depth: [f32; 2],
    /// Difference of depth between neighbours that draws a line, m.
    pub step: f32,
}

/// Meshes of an engine on the GPU.
#[derive(Debug)]
pub struct XrayModel {
    vertices: wgpu::Buffer,
    indices: wgpu::Buffer,
    /// First index, number of indices and first vertex of every mesh.
    ranges: Vec<(u32, u32, i32)>,
    /// Bytes on the GPU.
    pub bytes: u64,
}

fn filled(gpu: &Gpu, label: &str, usage: wgpu::BufferUsages, data: &[u8]) -> wgpu::Buffer {
    let b = gpu.device.create_buffer(&wgpu::BufferDescriptor { label: Some(label), size: (data.len().max(4) as u64).next_multiple_of(4), usage, mapped_at_creation: true });
    if let Ok(mut m) = b.get_mapped_range_mut(..) {
        m.slice(..data.len()).copy_from_slice(data);
    }
    b.unmap();
    b
}

impl XrayModel {
    /// Uploads the meshes.
    pub fn new(gpu: &Gpu, meshes: &[Mesh]) -> XrayModel {
        let (mut v, mut i, mut ranges) = (Vec::<Vertex>::new(), Vec::<u32>::new(), Vec::new());
        for m in meshes {
            ranges.push((i.len() as u32, m.indices.len() as u32, v.len() as i32));
            let byte = |x: f32| (x.clamp(-1.0, 1.0) * 127.0).round() as i8;
            v.extend(m.positions.iter().zip(&m.normals).map(|(p, n)| Vertex { p: p.to_array(), n: [byte(n.x), byte(n.y), byte(n.z), 0] }));
            i.extend_from_slice(&m.indices);
        }
        let (v, i): (&[u8], &[u8]) = (bytemuck::cast_slice(&v), bytemuck::cast_slice(&i));
        XrayModel { vertices: filled(gpu, "xray vertices", wgpu::BufferUsages::VERTEX, v), indices: filled(gpu, "xray indices", wgpu::BufferUsages::INDEX, i), ranges, bytes: (v.len() + i.len()) as u64 }
    }
}

/// Picture of a live view, with the textures it is made from.
#[derive(Debug)]
pub struct XrayTarget {
    /// Size, px.
    pub size: [u32; 2],
    /// Picture for the interface.
    pub view: wgpu::TextureView,
    texture: wgpu::Texture,
    samples: u32,
    /// Surfaces and depths of the solid parts, then of the clear ones.
    layers: [[wgpu::TextureView; 2]; 2],
    group: wgpu::BindGroup,
    uniforms: wgpu::Buffer,
    globals: wgpu::BindGroup,
    instances: Option<wgpu::Buffer>,
}

/// Pipelines of the live view.
#[derive(Debug)]
pub struct Xray {
    parts: wgpu::RenderPipeline,
    ink: wgpu::RenderPipeline,
    globals: wgpu::BindGroupLayout,
    layout: wgpu::BindGroupLayout,
}

impl Xray {
    /// Builds the pipelines.
    pub fn new(gpu: &Gpu) -> Xray {
        let d = &gpu.device;
        let shader = d.create_shader_module(wgpu::ShaderModuleDescriptor { label: Some("xray"), source: wgpu::ShaderSource::Wgsl(include_str!("shaders/xray.wgsl").into()) });
        let uniform = wgpu::BindGroupLayoutEntry {
            binding: 0,
            visibility: wgpu::ShaderStages::VERTEX_FRAGMENT,
            ty: wgpu::BindingType::Buffer { ty: wgpu::BufferBindingType::Uniform, has_dynamic_offset: false, min_binding_size: None },
            count: None,
        };
        let texture = |binding, sample_type| wgpu::BindGroupLayoutEntry {
            binding,
            visibility: wgpu::ShaderStages::FRAGMENT,
            ty: wgpu::BindingType::Texture { sample_type, view_dimension: wgpu::TextureViewDimension::D2, multisampled: false },
            count: None,
        };
        let (float, depth) = (wgpu::TextureSampleType::Float { filterable: false }, wgpu::TextureSampleType::Depth);
        let globals = d.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor { label: Some("xray view"), entries: &[uniform] });
        let layout = d.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor { label: Some("xray ink"), entries: &[uniform, texture(1, float), texture(2, depth), texture(3, float), texture(4, depth)] });
        let vertex = wgpu::vertex_attr_array![0 => Float32x3, 1 => Snorm8x4];
        let instance = wgpu::vertex_attr_array![2 => Float32x4, 3 => Float32x4, 4 => Float32x4, 5 => Float32x4];
        let buffers = [
            Some(wgpu::VertexBufferLayout { array_stride: size_of::<Vertex>() as u64, step_mode: wgpu::VertexStepMode::Vertex, attributes: &vertex }),
            Some(wgpu::VertexBufferLayout { array_stride: size_of::<Mat4>() as u64, step_mode: wgpu::VertexStepMode::Instance, attributes: &instance }),
        ];
        let make = |label: &str, layout: &wgpu::BindGroupLayout, entry: [&str; 2], buffers: &[Option<wgpu::VertexBufferLayout>], format, depth: bool| {
            let pl = d.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor { label: Some(label), bind_group_layouts: &[Some(layout)], immediate_size: 0 });
            d.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                label: Some(label),
                layout: Some(&pl),
                vertex: wgpu::VertexState { module: &shader, entry_point: Some(entry[0]), buffers, compilation_options: Default::default() },
                fragment: Some(wgpu::FragmentState {
                    module: &shader,
                    entry_point: Some(entry[1]),
                    targets: &[Some(wgpu::ColorTargetState { format, blend: None, write_mask: wgpu::ColorWrites::ALL })],
                    compilation_options: Default::default(),
                }),
                primitive: wgpu::PrimitiveState { cull_mode: None, ..Default::default() },
                depth_stencil: depth.then(|| wgpu::DepthStencilState { format: DEPTH, depth_write_enabled: Some(true), depth_compare: Some(wgpu::CompareFunction::Less), stencil: Default::default(), bias: Default::default() }),
                multisample: Default::default(),
                multiview_mask: None,
                cache: None,
            })
        };
        Xray { parts: make("xray parts", &globals, ["vs_part", "fs_part"], &buffers, SURFACE, true), ink: make("xray ink", &layout, ["vs_screen", "fs_ink"], &[], PICTURE, false), globals, layout }
    }

    /// Textures for pictures of `size` pixels, each of `samples` × `samples`.
    pub fn target(&self, gpu: &Gpu, size: [u32; 2], samples: u32) -> XrayTarget {
        let size = size.map(|v| v.max(1));
        let texture = |label, [width, height]: [u32; 2], format, usage| {
            gpu.device.create_texture(&wgpu::TextureDescriptor {
                label: Some(label),
                size: wgpu::Extent3d { width, height, depth_or_array_layers: 1 },
                mip_level_count: 1,
                sample_count: 1,
                dimension: wgpu::TextureDimension::D2,
                format,
                usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING | usage,
                view_formats: &[],
            })
        };
        let view = |t: &wgpu::Texture| t.create_view(&Default::default());
        let layers = [(); 2].map(|_| [SURFACE, DEPTH].map(|f| view(&texture("xray layer", size.map(|v| v * samples), f, wgpu::TextureUsages::empty()))));
        let picture = texture("xray picture", size, PICTURE, wgpu::TextureUsages::COPY_SRC);
        let uniforms = gpu.device.create_buffer(&wgpu::BufferDescriptor { label: Some("xray view"), size: size_of::<Uniforms>() as u64, usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST, mapped_at_creation: false });
        let globals = gpu.device.create_bind_group(&wgpu::BindGroupDescriptor { label: Some("xray view"), layout: &self.globals, entries: &[wgpu::BindGroupEntry { binding: 0, resource: uniforms.as_entire_binding() }] });
        let bound = |binding, v| wgpu::BindGroupEntry { binding, resource: wgpu::BindingResource::TextureView(v) };
        let group = gpu.device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("xray ink"),
            layout: &self.layout,
            entries: &[wgpu::BindGroupEntry { binding: 0, resource: uniforms.as_entire_binding() }, bound(1, &layers[0][0]), bound(2, &layers[0][1]), bound(3, &layers[1][0]), bound(4, &layers[1][1])],
        });
        XrayTarget { size, view: view(&picture), texture: picture, samples, layers, group, uniforms, globals, instances: None }
    }

    /// Draws `instances` of the meshes of `model`.
    pub fn render(&self, gpu: &Gpu, model: &XrayModel, instances: &[Instance], ortho: &Ortho, out: &mut XrayTarget) {
        let (far, near) = (ortho.depth[0], ortho.depth[1]);
        let range = (near - far).max(1e-6);
        let r = ortho.rotation.transpose();
        // Clip space: ±1 across the picture, depth 0 at the nearest point.
        let half = [0.5 * out.size[0] as f32, 0.5 * out.size[1] as f32];
        let to_clip = Mat4::from_translation(Vec3::new(-ortho.centre[0] * ortho.scale / half[0], -ortho.centre[1] * ortho.scale / half[1], near / range)) * Mat4::from_scale(Vec3::new(ortho.scale / half[0], ortho.scale / half[1], -1.0 / range));
        let u = Uniforms {
            clip: (to_clip * Mat4::from_mat3(ortho.rotation)).to_cols_array_2d(),
            right: r.x_axis.extend(0.0).to_array(),
            up: r.y_axis.extend(0.0).to_array(),
            back: r.z_axis.extend(ortho.step / range).to_array(),
            samples: [out.samples, 0, 0, 0],
        };
        gpu.queue.write_buffer(&out.uniforms, 0, bytemuck::bytes_of(&u));
        // Solid parts first; an object keeps its number, by which outlines are found.
        let clear = |i: &&Instance| i.material.flags & flags::GHOST != 0;
        let mut drawn: Vec<&Instance> = instances.iter().filter(|i| i.clip.is_none()).collect();
        drawn.sort_by_key(clear);
        let n_solid = drawn.iter().filter(|i| !clear(i)).count();
        let poses: Vec<[[f32; 4]; 4]> = drawn.iter().map(|i| i.transform.to_cols_array_2d()).collect();
        let bytes: &[u8] = bytemuck::cast_slice(&poses);
        if out.instances.as_ref().is_none_or(|b| b.size() < bytes.len() as u64) {
            out.instances = Some(gpu.device.create_buffer(&wgpu::BufferDescriptor { label: Some("xray poses"), size: (bytes.len() as u64).max(64).next_power_of_two(), usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST, mapped_at_creation: false }));
        }
        let Some(buffer) = &out.instances else { return };
        gpu.queue.write_buffer(buffer, 0, bytes);
        let mut enc = gpu.device.create_command_encoder(&wgpu::CommandEncoderDescriptor { label: Some("xray") });
        for (layer, range) in out.layers.iter().zip([0..n_solid, n_solid..drawn.len()]) {
            let mut pass = enc.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("xray layer"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment { view: &layer[0], depth_slice: None, resolve_target: None, ops: wgpu::Operations { load: wgpu::LoadOp::Clear(wgpu::Color::TRANSPARENT), store: wgpu::StoreOp::Store } })],
                depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment { view: &layer[1], depth_ops: Some(wgpu::Operations { load: wgpu::LoadOp::Clear(1.0), store: wgpu::StoreOp::Store }), stencil_ops: None }),
                timestamp_writes: None,
                occlusion_query_set: None,
                multiview_mask: None,
            });
            pass.set_pipeline(&self.parts);
            pass.set_bind_group(0, &out.globals, &[]);
            pass.set_vertex_buffer(0, model.vertices.slice(..));
            pass.set_vertex_buffer(1, buffer.slice(..));
            pass.set_index_buffer(model.indices.slice(..), wgpu::IndexFormat::Uint32);
            for k in range {
                let Some(&(first, count, base)) = model.ranges.get(drawn[k].mesh as usize) else { continue };
                pass.draw_indexed(first..first + count, base, k as u32..k as u32 + 1);
            }
        }
        {
            let mut pass = enc.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("xray ink"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment { view: &out.view, depth_slice: None, resolve_target: None, ops: wgpu::Operations { load: wgpu::LoadOp::Clear(wgpu::Color::TRANSPARENT), store: wgpu::StoreOp::Store } })],
                depth_stencil_attachment: None,
                timestamp_writes: None,
                occlusion_query_set: None,
                multiview_mask: None,
            });
            pass.set_pipeline(&self.ink);
            pass.set_bind_group(0, &out.group, &[]);
            pass.draw(0..3, 0..1);
        }
        gpu.queue.submit([enc.finish()]);
    }
}

impl XrayTarget {
    /// Ink density of every pixel, read back (tests).
    pub fn read(&self, gpu: &Gpu) -> Result<Vec<u8>, String> {
        let rgba = crate::gpu::read_texture(gpu, &self.texture, self.size)?;
        Ok(rgba.chunks_exact(4).map(|p| p[3]).collect())
    }
}
