//! Real-time path tracing: one or two samples per pixel at a reduced resolution, reconstructed by
//! the system's denoiser (see [`crate::reconstruct`]). Every image is a new pose of the scene; what the
//! accumulating [`PathTracer`] does by adding samples, the reconstruction does by following the
//! surfaces from image to image.

use sim_core::t;
use crate::camera::Camera;
use crate::env::{EnvMap, exposure_scale};
use crate::gpu::{Gpu, HDR_FORMAT, Output, Tonemap};
use crate::particles::{FlowPaths, Particles};
use crate::pathtrace::{MeshData, PathTracer, TraceSettings};
use crate::reconstruct::{self, Inputs, Reconstruction, ReconstructionQuality};
use crate::scene::{Frame, MeshId};
use glam::{Mat4, Vec3};
use std::collections::HashMap;
use std::sync::atomic::Ordering;

/// Options of the real-time renderer.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RealtimeSettings {
    /// Exposure, environment, bounces.
    pub trace: TraceSettings,
    /// Traced resolution.
    pub quality: ReconstructionQuality,
    /// Samples per traced pixel.
    pub samples: u32,
}

#[repr(C)]
#[derive(Debug, Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
struct RtUniform {
    pos: [f32; 4],
    right: [f32; 4],
    up: [f32; 4],
    fwd: [f32; 4],
    a: [f32; 4],
    b: [f32; 4],
}

struct Images {
    traced: [u32; 2],
    size: [u32; 2],
    color: wgpu::TextureView,
    diffuse: wgpu::TextureView,
    specular: wgpu::TextureView,
    normal: wgpu::TextureView,
    depth: wgpu::TextureView,
    motion: wgpu::TextureView,
    #[cfg_attr(not(test), expect(dead_code, reason = "read back by the tests"))]
    motion_tex: wgpu::Texture,
    depth_tex: wgpu::Texture,
    hit: wgpu::TextureView,
    /// Its samples.
    overlay_samples: wgpu::TextureView,
    overlay: wgpu::TextureView,
    overlay_depth: wgpu::TextureView,
    result: wgpu::TextureView,
    output: Output,
    unused: wgpu::Buffer,
}

/// GPU time of the parts of an image, ms.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Times {
    /// Rays.
    pub trace: f32,
    /// Reconstruction (and tone mapping on Apple cards).
    pub reconstruct: f32,
}

/// Rolling timestamp queries: 0 start of the rays, 1 their end, 2 end of the reconstruction. Apple
/// cards only write them at the edges of a pass: 1 is then the end of the rays, 2 the end of the
/// tone mapping, 3 the end of the particles.
struct Clock {
    /// Can write anywhere between passes.
    inside: bool,
    /// The particles were drawn in the measured image.
    drawn: bool,
    set: wgpu::QuerySet,
    resolve: wgpu::Buffer,
    read: wgpu::Buffer,
    period: f32,
    /// 0 free, 1 image being drawn, 2 image finished, 3 waiting for the map, 4 mapped.
    state: std::sync::Arc<std::sync::atomic::AtomicU8>,
}

impl Clock {
    fn resolve(&self, enc: &mut wgpu::CommandEncoder, n: u32) {
        enc.resolve_query_set(&self.set, 0..n, &self.resolve, 0);
        enc.copy_buffer_to_buffer(&self.resolve, 0, &self.read, 0, 8 * n as u64);
    }

    /// Asks for the times, once the commands that copy them are submitted.
    fn map(&self) {
        self.state.store(3, Ordering::Release);
        let s = self.state.clone();
        self.read.slice(..).map_async(wgpu::MapMode::Read, move |r| s.store(if r.is_ok() { 4 } else { 0 }, Ordering::Release));
    }
}

/// The real-time path tracer.
pub struct Realtime {
    tracer: PathTracer,
    pipeline: wgpu::ComputePipeline,
    layout: wgpu::BindGroupLayout,
    uniform: wgpu::Buffer,
    motion: Option<(wgpu::Buffer, usize)>,
    tonemap: Tonemap,
    particles: Particles,
    reconstruction: Reconstruction,
    images: Option<Images>,
    previous: Option<Camera>,
    poses: HashMap<(MeshId, u32), Mat4>,
    index: u32,
    reset: bool,
    clock: Option<Clock>,
    times: Times,
}

/// Right, up and forward of a camera, as the path tracer takes them.
pub(crate) fn camera_axes(c: &Camera) -> (Vec3, Vec3, Vec3) {
    let fwd = (c.target - c.position).normalize_or(Vec3::X);
    let right = fwd.cross(Vec3::Z).normalize_or(Vec3::Y);
    (right, right.cross(fwd), fwd)
}

impl Realtime {
    /// Builds the renderer; an error (in French, for display) says why it is not available.
    pub fn new(gpu: &Gpu) -> Result<Realtime, String> {
        if !gpu.ray_query {
            return Err(t!("Graphics card without hardware ray tracing").into());
        }
        let reconstruction = Reconstruction::new(gpu)?;
        let tracer = PathTracer::new(gpu);
        let (pipeline, layout) = tracer.realtime_pipeline(gpu);
        let uniform = gpu.device.create_buffer(&wgpu::BufferDescriptor { label: Some("realtime"), size: std::mem::size_of::<RtUniform>() as u64, usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST, mapped_at_creation: false });
        let clock = gpu.device.features().contains(wgpu::Features::TIMESTAMP_QUERY).then(|| {
            let buffer = |usage| gpu.device.create_buffer(&wgpu::BufferDescriptor { label: Some("realtime clock"), size: 32, usage, mapped_at_creation: false });
            Clock {
                inside: gpu.device.features().contains(wgpu::Features::TIMESTAMP_QUERY_INSIDE_ENCODERS),
                drawn: false,
                set: gpu.device.create_query_set(&wgpu::QuerySetDescriptor { label: Some("realtime clock"), ty: wgpu::QueryType::Timestamp, count: 4 }),
                resolve: buffer(wgpu::BufferUsages::QUERY_RESOLVE | wgpu::BufferUsages::COPY_SRC),
                read: buffer(wgpu::BufferUsages::MAP_READ | wgpu::BufferUsages::COPY_DST),
                period: gpu.queue.get_timestamp_period(),
                state: Default::default(),
            }
        });
        Ok(Realtime {
            tracer,
            pipeline,
            layout,
            uniform,
            motion: None,
            tonemap: Tonemap::new(gpu),
            particles: Particles::over_depth(gpu, HDR_FORMAT),
            reconstruction,
            images: None,
            previous: None,
            poses: HashMap::new(),
            index: 0,
            reset: true,
            clock,
            times: Times::default(),
        })
    }

    /// Sets the scene's meshes and ducts (after a rebuild).
    pub fn set_scene(&mut self, gpu: &Gpu, data: &MeshData, paths: &FlowPaths) {
        self.tracer.set_mesh_data(gpu, data);
        self.particles.set_paths(gpu, paths);
        self.poses.clear();
        self.reset = true;
    }

    /// Sets the environment.
    pub fn set_environment(&mut self, gpu: &Gpu, env: &EnvMap) {
        self.tracer.set_environment(gpu, env);
        self.reset = true;
    }

    /// Sets the decor or picture (see [`PathTracer::set_backdrop`]).
    pub fn set_backdrop(&mut self, backdrop: crate::gpu::EnvTexture) {
        self.tracer.set_backdrop(backdrop);
        self.reset = true;
    }

    /// Forgets the past images (after a jump of the camera or of the section).
    pub fn reset(&mut self) {
        self.reset = true;
    }

    /// GPU time of the last measured image.
    pub fn times(&self) -> Times {
        self.times
    }

    /// Resolution traced for the last image.
    pub fn traced_size(&self) -> [u32; 2] {
        self.images.as_ref().map_or([0; 2], |i| i.traced)
    }

    /// The last image.
    pub fn output(&self) -> Option<&Output> {
        self.images.as_ref().map(|i| &i.output)
    }

    fn images(&mut self, gpu: &Gpu, traced: [u32; 2], size: [u32; 2]) {
        if self.images.as_ref().is_some_and(|i| i.traced == traced && i.size == size) {
            return;
        }
        let tex = |label: &str, size: [u32; 2], format: wgpu::TextureFormat, extra: wgpu::TextureUsages| {
            gpu.device.create_texture(&wgpu::TextureDescriptor {
                label: Some(label),
                size: wgpu::Extent3d { width: size[0], height: size[1], depth_or_array_layers: 1 },
                mip_level_count: 1,
                sample_count: 1,
                dimension: wgpu::TextureDimension::D2,
                format,
                usage: wgpu::TextureUsages::STORAGE_BINDING | wgpu::TextureUsages::TEXTURE_BINDING | extra,
                view_formats: &[],
            })
        };
        let view = |t: &wgpu::Texture| t.create_view(&wgpu::TextureViewDescriptor::default());
        let none = wgpu::TextureUsages::empty();
        let src = wgpu::TextureUsages::COPY_SRC;
        let depth_tex = tex("rt depth", traced, wgpu::TextureFormat::R32Float, src);
        let motion_tex = tex("rt motion", traced, wgpu::TextureFormat::Rg32Float, src);
        self.images = Some(Images {
            traced,
            size,
            color: view(&tex("rt color", traced, HDR_FORMAT, none)),
            diffuse: view(&tex("rt diffuse", traced, HDR_FORMAT, none)),
            specular: view(&tex("rt specular", traced, HDR_FORMAT, none)),
            normal: view(&tex("rt normal", traced, HDR_FORMAT, none)),
            depth: view(&depth_tex),
            motion: view(&motion_tex),
            hit: view(&tex("rt hit", traced, wgpu::TextureFormat::R32Float, none)),
            overlay_samples: view(&gpu.device.create_texture(&wgpu::TextureDescriptor {
                label: Some("rt overlay samples"),
                size: wgpu::Extent3d { width: traced[0], height: traced[1], depth_or_array_layers: 1 },
                mip_level_count: 1,
                sample_count: crate::particles::OVER_SAMPLES,
                dimension: wgpu::TextureDimension::D2,
                format: HDR_FORMAT,
                usage: wgpu::TextureUsages::RENDER_ATTACHMENT,
                view_formats: &[],
            })),
            overlay: view(&tex("rt overlay", traced, HDR_FORMAT, wgpu::TextureUsages::RENDER_ATTACHMENT)),
            overlay_depth: view(&gpu.device.create_texture(&wgpu::TextureDescriptor {
                label: Some("rt overlay depth"),
                size: wgpu::Extent3d { width: traced[0], height: traced[1], depth_or_array_layers: 1 },
                mip_level_count: 1,
                sample_count: crate::particles::OVER_SAMPLES,
                dimension: wgpu::TextureDimension::D2,
                format: crate::particles::OVER_DEPTH,
                usage: wgpu::TextureUsages::RENDER_ATTACHMENT,
                view_formats: &[],
            })),
            result: view(&tex("rt result", size, HDR_FORMAT, wgpu::TextureUsages::RENDER_ATTACHMENT)),
            output: Output::new(gpu, size),
            unused: gpu.device.create_buffer(&wgpu::BufferDescriptor { label: Some("rt unused"), size: 16, usage: wgpu::BufferUsages::STORAGE, mapped_at_creation: false }),
            motion_tex,
            depth_tex,
        });
        self.reset = true;
    }

    /// An image of this size can be drawn without waiting. Otherwise what it needs is being made on
    /// another thread: show something else and ask again.
    pub fn ready(&mut self, size: [u32; 2], quality: ReconstructionQuality) -> bool {
        self.reconstruction.ready(image_size(size), quality)
    }

    /// Renders the next image.
    pub fn render(&mut self, gpu: &Gpu, size: [u32; 2], camera: &Camera, frame: &Frame, set: &RealtimeSettings) -> Result<&Output, String> {
        let size = image_size(size);
        let (traced, lost) = self.reconstruction.prepare(gpu, size, set.quality)?;
        self.reset |= lost;
        self.images(gpu, traced, size);
        self.read_clock(gpu);
        // Pinhole: depth of field belongs to the accumulating renderer.
        let camera = Camera { f_number: 0.0, ..*camera };
        self.tracer.set_frames(gpu, std::slice::from_ref(frame));
        // Where every instance was in the previous image: the n-th use of each mesh.
        let mut seen: HashMap<MeshId, u32> = HashMap::new();
        let mut poses = HashMap::with_capacity(self.poses.len());
        let mut rows: Vec<[[f32; 4]; 3]> = Vec::with_capacity(self.tracer.placed().len());
        for &(mesh, now) in self.tracer.placed() {
            let n = seen.entry(mesh).or_insert(0);
            let key = (mesh, *n);
            *n += 1;
            let was = self.poses.get(&key).copied().unwrap_or(now);
            let m = (was * now.inverse()).transpose().to_cols_array_2d();
            rows.push([m[0], m[1], m[2]]);
            poses.insert(key, now);
        }
        self.poses = poses;
        if rows.is_empty() {
            rows.push([[0.0; 4]; 3]);
        }
        let bytes: &[u8] = bytemuck::cast_slice(&rows);
        if self.motion.as_ref().is_none_or(|m| m.1 < bytes.len()) {
            let cap = bytes.len().next_power_of_two();
            self.motion = Some((gpu.device.create_buffer(&wgpu::BufferDescriptor { label: Some("rt instance motion"), size: cap as u64, usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_DST, mapped_at_creation: false }), cap));
        }
        let motion = &self.motion.as_ref().unwrap().0;
        gpu.queue.write_buffer(motion, 0, bytes);

        let old = self.previous.filter(|_| !self.reset).unwrap_or(camera);
        let (right, up, fwd) = camera_axes(&old);
        let jitter = reconstruct::jitter(self.index, traced, size);
        let exposure = exposure_scale(set.trace.render.ev100);
        let aspect = traced[0] as f32 / traced[1] as f32;
        let u = RtUniform {
            pos: old.position.extend(1.0).to_array(),
            right: right.extend(0.0).to_array(),
            up: up.extend(0.0).to_array(),
            fwd: fwd.extend(0.0).to_array(),
            a: [jitter[0], jitter[1], set.samples.clamp(1, 16) as f32, exposure],
            b: [(0.5 * old.vfov()).tan(), aspect, 24.0, 0.0],
        };
        gpu.queue.write_buffer(&self.uniform, 0, bytemuck::bytes_of(&u));
        let im = self.images.as_ref().unwrap();
        let binds = self.tracer.binds(gpu, &im.unused, &im.color).ok_or(t!("empty scene"))?;
        self.tracer.write_params(gpu, traced, &camera, &set.trace, self.index);
        let views = [&im.diffuse, &im.specular, &im.normal, &im.depth, &im.motion, &im.hit];
        let mut entries = vec![wgpu::BindGroupEntry { binding: 0, resource: self.uniform.as_entire_binding() }, wgpu::BindGroupEntry { binding: 1, resource: motion.as_entire_binding() }];
        entries.extend(views.iter().enumerate().map(|(k, v)| wgpu::BindGroupEntry { binding: 2 + k as u32, resource: wgpu::BindingResource::TextureView(v) }));
        let guides = gpu.device.create_bind_group(&wgpu::BindGroupDescriptor { label: Some("realtime"), layout: &self.layout, entries: &entries });

        let mut enc = gpu.device.create_command_encoder(&wgpu::CommandEncoderDescriptor { label: Some("realtime") });
        let stamp = |enc: &mut wgpu::CommandEncoder, k: u32| if let Some(c) = self.clock.as_ref().filter(|c| c.inside) { enc.write_timestamp(&c.set, k) };
        // At the edges of the passes, one image is measured at a time: Metal does not see that a
        // reading of the times depends on the passes that write them.
        let edges = self.clock.as_ref().filter(|c| !c.inside && c.state.load(Ordering::Acquire) == 0).map(|c| &c.set);
        let measured = edges.is_some();
        stamp(&mut enc, 0);
        {
            let mut pass = enc.begin_compute_pass(&wgpu::ComputePassDescriptor { label: Some("realtime"), timestamp_writes: edges.map(|query_set| wgpu::ComputePassTimestampWrites { query_set, beginning_of_pass_write_index: Some(0), end_of_pass_write_index: Some(1) }) });
            pass.set_pipeline(&self.pipeline);
            pass.set_bind_group(0, &binds[0], &[]);
            pass.set_bind_group(1, &guides, &[]);
            pass.dispatch_workgroups(traced[0].div_ceil(8), traced[1].div_ceil(8), 1);
        }
        // Particles over the traced depth. Their layer is laid over the image without the past ones: moved by the
        // jitter of the rays, it would tremble. It has its own samples instead.
        self.particles.advance(gpu, &mut enc, &frame.flow, &frame.gas, &frame.particles);
        let (projection, view) = (camera.projection(aspect), camera.view());
        let bind = self.particles.view_over(gpu, projection * view, camera.position, frame.plane.map(|p| (p, frame.particles.cut)), traced[1] as f32, exposure, fwd_of(&camera), &im.depth);
        if let Some(b) = &bind {
            let mut pass = enc.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("realtime particles"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment { view: &im.overlay_samples, depth_slice: None, resolve_target: Some(&im.overlay), ops: wgpu::Operations { load: wgpu::LoadOp::Clear(wgpu::Color::TRANSPARENT), store: wgpu::StoreOp::Discard } })],
                depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment { view: &im.overlay_depth, depth_ops: Some(wgpu::Operations { load: wgpu::LoadOp::Clear(1.0), store: wgpu::StoreOp::Discard }), stencil_ops: None }),
                timestamp_writes: edges.map(|query_set| wgpu::RenderPassTimestampWrites { query_set, beginning_of_pass_write_index: None, end_of_pass_write_index: Some(3) }),
                occlusion_query_set: None,
                multiview_mask: None,
            });
            self.particles.draw(&mut pass, b);
        }
        stamp(&mut enc, 1);
        let cmd = self.reconstruction.encode(
            gpu,
            &mut enc,
            &Inputs {
                color: &im.color,
                diffuse: &im.diffuse,
                specular: &im.specular,
                normal: &im.normal,
                depth: &im.depth,
                motion: &im.motion,
                hit: &im.hit,
                overlay: bind.is_some().then_some(&im.overlay),
                output: &im.result,
                reset: self.reset,
                jitter: [-jitter[0], -jitter[1]],
                view,
                projection,
            },
        )?;
        let mut end = gpu.device.create_command_encoder(&wgpu::CommandEncoderDescriptor { label: Some("realtime tonemap") });
        if let Some(c) = self.clock.as_ref().filter(|c| c.inside) {
            end.write_timestamp(&c.set, 2);
        }
        let edge = edges.map(|query_set| wgpu::RenderPassTimestampWrites { query_set, beginning_of_pass_write_index: None, end_of_pass_write_index: Some(2) });
        self.tonemap.run_timed(gpu, &mut end, &im.result, &im.output, 1.0, 1.0, edge);
        let mut asked = false;
        if let Some(c) = &mut self.clock {
            if measured {
                c.drawn = bind.is_some();
            } else if c.inside && c.state.load(Ordering::Acquire) == 0 {
                c.resolve(&mut end, 3);
                asked = true;
            }
        }
        gpu.queue.submit([enc.finish(), cmd, end.finish()]);
        if let Some(c) = &self.clock {
            if asked {
                c.map();
            } else if measured {
                c.state.store(1, Ordering::Release);
                let s = c.state.clone();
                gpu.queue.on_submitted_work_done(move || s.store(2, Ordering::Release));
            }
        }
        self.previous = Some(camera);
        self.index = self.index.wrapping_add(1);
        self.reset = false;
        Ok(&self.images.as_ref().unwrap().output)
    }

    fn read_clock(&mut self, gpu: &Gpu) {
        let Some(c) = &self.clock else { return };
        let _ = gpu.device.poll(wgpu::PollType::Poll);
        if c.state.load(Ordering::Acquire) == 2 {
            let mut enc = gpu.device.create_command_encoder(&wgpu::CommandEncoderDescriptor { label: Some("realtime clock") });
            // The fourth only exists if a pass wrote it.
            c.resolve(&mut enc, if c.drawn { 4 } else { 3 });
            gpu.queue.submit([enc.finish()]);
            c.map();
        } else if c.state.load(Ordering::Acquire) == 4 {
            if let Ok(d) = c.read.slice(..).get_mapped_range() {
                let t: &[u64] = bytemuck::cast_slice(&d);
                let ms = |a: u64, b: u64| b.saturating_sub(a) as f32 * c.period * 1e-6;
                let traced = if !c.inside && c.drawn { t[3] } else { t[1] };
                self.times = Times { trace: ms(t[0], traced), reconstruct: ms(traced, t[2]) };
            }
            c.read.unmap();
            c.state.store(0, Ordering::Release);
        }
    }

    /// Distance of the first opaque surface along the axis of the camera, m, for each traced pixel of the last image, row
    /// by row; 1000 where there is none.
    pub fn read_depth(&self, gpu: &Gpu) -> Option<Vec<f32>> {
        let im = self.images.as_ref()?;
        Some(read_floats(gpu, &im.depth_tex, im.traced, 4))
    }

    /// Motion vectors (pixels) and depths of the last image, row by row (tests).
    #[cfg(test)]
    pub(crate) fn read_guides(&self, gpu: &Gpu) -> (Vec<[f32; 2]>, Vec<f32>) {
        let im = self.images.as_ref().unwrap();
        (read_floats(gpu, &im.motion_tex, im.traced, 8).chunks(2).map(|c| [c[0], c[1]]).collect(), read_floats(gpu, &im.depth_tex, im.traced, 4))
    }
}

/// Reads back a texture of `texel` bytes of floats per pixel, row by row.
fn read_floats(gpu: &Gpu, t: &wgpu::Texture, [w, h]: [u32; 2], texel: u32) -> Vec<f32> {
    let row = (w * texel).div_ceil(256) * 256;
    let b = gpu.device.create_buffer(&wgpu::BufferDescriptor { label: None, size: (row * h) as u64, usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ, mapped_at_creation: false });
    let mut enc = gpu.device.create_command_encoder(&Default::default());
    enc.copy_texture_to_buffer(t.as_image_copy(), wgpu::TexelCopyBufferInfo { buffer: &b, layout: wgpu::TexelCopyBufferLayout { offset: 0, bytes_per_row: Some(row), rows_per_image: Some(h) } }, t.size());
    gpu.queue.submit([enc.finish()]);
    b.slice(..).map_async(wgpu::MapMode::Read, |r| r.expect("map"));
    gpu.device.poll(wgpu::PollType::wait_indefinitely()).expect("poll");
    let d = b.slice(..).get_mapped_range().expect("mapped");
    (0..h).flat_map(|y| bytemuck::cast_slice::<u8, f32>(&d[(y * row) as usize..(y * row + w * texel) as usize]).to_vec()).collect()
}

fn image_size(size: [u32; 2]) -> [u32; 2] {
    size.map(|n| n.clamp(64, 8192))
}

fn fwd_of(c: &Camera) -> Vec3 {
    camera_axes(c).2
}
