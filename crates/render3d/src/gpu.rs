//! GPU resources shared by the raster view and the path tracer: device handles, the environment
//! texture, the tone-mapping pass and the offscreen output.

use crate::env::EnvMap;
use crate::reconstruct::{Able, Missing};

/// Device and queue (cheap clones of wgpu handles) and what they can do.
#[derive(Debug, Clone)]
pub struct Gpu {
    /// Device.
    pub device: wgpu::Device,
    /// Queue.
    pub queue: wgpu::Queue,
    /// Adapter description, for display.
    pub name: String,
    /// Hardware ray queries are available and enabled.
    pub ray_query: bool,
    /// Adapter, when known (DLSS needs it).
    pub adapter: Option<wgpu::Adapter>,
    /// What the system's reconstruction can do on this device, or why there is none.
    pub reconstruction: Result<Able, Missing>,
}

/// Instance, adapter and device made together, for an application that shares them.
pub struct GpuSetup {
    /// Instance.
    pub instance: wgpu::Instance,
    /// Adapter.
    pub adapter: wgpu::Adapter,
    /// Device and queue.
    pub gpu: Gpu,
}

/// What DLSS can do wherever it runs: down to a third of the resolution.
const DLSS: Able = Able { max_scale: 3.0 };

#[cfg(all(windows, target_arch = "x86_64"))]
fn dlss_instance(desc: &wgpu::InstanceDescriptor) -> Result<wgpu::Instance, Missing> {
    if std::env::var_os("PISTONFORGE_NO_DLSS").is_some() {
        Err(Missing::Disabled)
    } else if desc.backends == wgpu::Backends::VULKAN {
        crate::dlss::instance(desc)
    } else {
        Err(Missing::Card)
    }
}
#[cfg(all(windows, target_arch = "x86_64"))]
use crate::dlss::device as dlss_device;

#[cfg(not(all(windows, target_arch = "x86_64")))]
fn dlss_instance(_: &wgpu::InstanceDescriptor) -> Result<wgpu::Instance, Missing> {
    Err(Missing::System)
}
#[cfg(not(all(windows, target_arch = "x86_64")))]
fn dlss_device(_: &wgpu::Adapter, _: &wgpu::DeviceDescriptor) -> Result<(wgpu::Device, wgpu::Queue), Missing> {
    Err(Missing::System)
}

#[cfg(all(target_os = "macos", target_arch = "aarch64"))]
use crate::metalfx::able as metalfx;
#[cfg(not(all(target_os = "macos", target_arch = "aarch64")))]
fn metalfx(_: &wgpu::Device) -> Result<Able, Missing> {
    Err(Missing::Chip)
}

impl GpuSetup {
    /// Vulkan device with hardware ray tracing where the machine has one, otherwise the usual
    /// device of the platform. `PISTONFORGE_NO_RT` leaves ray tracing out, `WGPU_BACKEND` chooses the
    /// backend. The handles work with any window of the process.
    pub fn new() -> Result<GpuSetup, String> {
        let forced = std::env::var_os("WGPU_BACKEND").is_some();
        let vulkan = || GpuSetup::with(wgpu::Backends::VULKAN);
        if !forced && let Ok(s) = vulkan() && s.gpu.ray_query {
            return Ok(s);
        }
        let any = wgpu::InstanceDescriptor::new_without_display_handle_from_env().backends;
        GpuSetup::with(any)
    }

    fn with(backends: wgpu::Backends) -> Result<GpuSetup, String> {
        let desc = wgpu::InstanceDescriptor { backends, ..wgpu::InstanceDescriptor::new_without_display_handle_from_env() };
        // DLSS wants extensions of its own; whatever it lacks, the usual device serves.
        let (instance, mut dlss) = match dlss_instance(&desc) {
            Ok(i) => (i, Ok(DLSS)),
            Err(m) => (wgpu::Instance::new(desc), Err(m)),
        };
        let adapter = pollster::block_on(instance.request_adapter(&wgpu::RequestAdapterOptions { power_preference: wgpu::PowerPreference::HighPerformance, ..Default::default() })).map_err(|e| e.to_string())?;
        let info = adapter.get_info();
        let wanted = wgpu::Features::EXPERIMENTAL_RAY_QUERY;
        let ray_query = adapter.features().contains(wanted) && std::env::var_os("PISTONFORGE_NO_RT").is_none();
        // The path tracer binds more buffers than the portable minimum.
        let limits = adapter.limits();
        // SAFETY: the ray-query feature is only used through wgpu's validated API; "experimental"
        // stands for possible bugs in it, accepted here with the software tracer as a fallback.
        let experimental = if ray_query { unsafe { wgpu::ExperimentalFeatures::enabled() } } else { wgpu::ExperimentalFeatures::disabled() };
        let clocks = wgpu::Features::TIMESTAMP_QUERY | wgpu::Features::TIMESTAMP_QUERY_INSIDE_ENCODERS;
        let descriptor = wgpu::DeviceDescriptor {
            label: Some("PistonForge"),
            required_features: (if ray_query { wanted } else { wgpu::Features::empty() }) | (adapter.features() & clocks),
            required_limits: limits,
            experimental_features: experimental,
            memory_hints: wgpu::MemoryHints::Performance,
            trace: wgpu::Trace::Off,
        };
        let extended = dlss.and_then(|_| if ray_query { dlss_device(&adapter, &descriptor) } else { Err(Missing::Card) });
        let (device, queue) = match extended {
            Ok(d) => d,
            Err(m) => {
                dlss = Err(m);
                pollster::block_on(adapter.request_device(&descriptor)).map_err(|e| e.to_string())?
            }
        };
        let reconstruction = if cfg!(target_os = "macos") { metalfx(&device) } else { dlss };
        let gpu = Gpu { device, queue, name: format!("{} ({:?})", info.name, info.backend), ray_query, adapter: Some(adapter.clone()), reconstruction };
        Ok(GpuSetup { instance, adapter, gpu })
    }
}

impl Gpu {
    /// Handles made elsewhere (the application's own device).
    pub fn shared(device: wgpu::Device, queue: wgpu::Queue, name: String) -> Gpu {
        let ray_query = device.features().contains(wgpu::Features::EXPERIMENTAL_RAY_QUERY);
        let reconstruction = if cfg!(target_os = "macos") { metalfx(&device) } else { Err(Missing::Card) };
        Gpu { device, queue, name, ray_query, adapter: None, reconstruction }
    }

    /// Creates a headless device on the best adapter (tests, offline rendering without a window).
    pub fn headless() -> Result<Gpu, String> {
        GpuSetup::new().map(|s| s.gpu)
    }

    /// The GPU of a drawing test. None on the CI runners: their GPU is a software one, and the drawing tests take
    /// more than the time allowed there. They run locally.
    pub fn test_gpu() -> Result<Gpu, String> {
        if std::env::var_os("CI").is_some() {
            return Err("CI: the software GPU of the runners is too slow for the drawing tests".into());
        }
        Self::headless()
    }
}

/// Uploads the pipe-cell surfaces of a frame into `slot`, growing it when needed.
pub(crate) fn upload_cells(gpu: &Gpu, slot: &mut Option<(wgpu::Buffer, usize)>, cells: &[crate::scene::CellSurface]) {
    let bytes: &[u8] = bytemuck::cast_slice(cells);
    if slot.as_ref().is_none_or(|(_, cap)| *cap < bytes.len()) {
        let cap = bytes.len().next_power_of_two().max(256);
        let b = gpu.device.create_buffer(&wgpu::BufferDescriptor { label: Some("pipe cells"), size: cap as u64, usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_DST, mapped_at_creation: false });
        *slot = Some((b, cap));
    }
    if !bytes.is_empty() {
        gpu.queue.write_buffer(&slot.as_ref().unwrap().0, 0, bytes);
    }
}

/// Format of the final image: 8-bit sRGB, like egui's own textures.
pub const OUTPUT_FORMAT: wgpu::TextureFormat = wgpu::TextureFormat::Rgba8UnormSrgb;
/// Format of the linear radiance targets.
pub const HDR_FORMAT: wgpu::TextureFormat = wgpu::TextureFormat::Rgba16Float;

/// Environment map or backdrop on the GPU: mipmapped texture. Copies share it.
#[derive(Debug, Clone)]
pub struct EnvTexture {
    /// Texture.
    pub texture: wgpu::Texture,
    /// View over all mips.
    pub view: wgpu::TextureView,
    /// Trilinear sampler, repeating in azimuth.
    pub sampler: wgpu::Sampler,
    /// Number of mip levels.
    pub mips: u32,
    /// Mean luminance, cd/m².
    pub mean_luminance: f32,
}

impl EnvTexture {
    /// One black texel, in place of a backdrop.
    pub fn black(gpu: &Gpu) -> EnvTexture {
        EnvTexture::new(gpu, &EnvMap { width: 1, height: 1, texels: vec![[0.0; 3]] })
    }

    /// Size in texels.
    pub fn size(&self) -> [u32; 2] {
        [self.texture.width(), self.texture.height()]
    }

    /// Uploads `env` with its mip chain.
    pub fn new(gpu: &Gpu, env: &EnvMap) -> EnvTexture {
        let mips = env.mips();
        let texture = gpu.device.create_texture(&wgpu::TextureDescriptor {
            label: Some("environment"),
            size: wgpu::Extent3d { width: env.width, height: env.height, depth_or_array_layers: 1 },
            mip_level_count: mips.len() as u32,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: HDR_FORMAT,
            usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
            view_formats: &[],
        });
        for (level, (w, h, data)) in mips.iter().enumerate() {
            gpu.queue.write_texture(
                wgpu::TexelCopyTextureInfo { texture: &texture, mip_level: level as u32, origin: wgpu::Origin3d::ZERO, aspect: wgpu::TextureAspect::All },
                bytemuck::cast_slice(data),
                wgpu::TexelCopyBufferLayout { offset: 0, bytes_per_row: Some(w * 8), rows_per_image: Some(*h) },
                wgpu::Extent3d { width: *w, height: *h, depth_or_array_layers: 1 },
            );
        }
        let view = texture.create_view(&wgpu::TextureViewDescriptor::default());
        let sampler = gpu.device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("environment"),
            address_mode_u: wgpu::AddressMode::Repeat,
            address_mode_v: wgpu::AddressMode::ClampToEdge,
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            mipmap_filter: wgpu::MipmapFilterMode::Linear,
            ..Default::default()
        });
        EnvTexture { texture, view, sampler, mips: mips.len() as u32, mean_luminance: env.mean_luminance() }
    }
}

/// Final 8-bit image with the tone-mapping pass that fills it from a linear radiance texture.
#[derive(Debug)]
pub struct Output {
    /// Size in pixels.
    pub size: [u32; 2],
    /// Display image (sampled by the UI, copied for export).
    pub texture: wgpu::Texture,
    /// Its sRGB view (render target).
    pub view: wgpu::TextureView,
    /// The same bytes seen as plain `Rgba8Unorm`, for UIs that sample their textures in gamma
    /// space (egui 0.32): sampling through the sRGB view would decode the gamma twice.
    pub ui_view: wgpu::TextureView,
}

/// Tone-mapping pipeline.
#[derive(Debug)]
pub struct Tonemap {
    pipeline: wgpu::RenderPipeline,
    layout: wgpu::BindGroupLayout,
    uniform: wgpu::Buffer,
}

impl Tonemap {
    /// Builds the pipeline.
    pub fn new(gpu: &Gpu) -> Tonemap {
        let d = &gpu.device;
        let shader = d.create_shader_module(wgpu::ShaderModuleDescriptor { label: Some("tonemap"), source: wgpu::ShaderSource::Wgsl(include_str!("shaders/tonemap.wgsl").into()) });
        let layout = d.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("tonemap"),
            entries: &[
                wgpu::BindGroupLayoutEntry {
                    binding: 0,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Texture { sample_type: wgpu::TextureSampleType::Float { filterable: false }, view_dimension: wgpu::TextureViewDimension::D2, multisampled: false },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 1,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Buffer { ty: wgpu::BufferBindingType::Uniform, has_dynamic_offset: false, min_binding_size: None },
                    count: None,
                },
            ],
        });
        let pl = d.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor { label: Some("tonemap"), bind_group_layouts: &[Some(&layout)], immediate_size: 0 });
        let pipeline = d.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("tonemap"),
            layout: Some(&pl),
            vertex: wgpu::VertexState { module: &shader, entry_point: Some("vs_main"), buffers: &[], compilation_options: Default::default() },
            fragment: Some(wgpu::FragmentState {
                module: &shader,
                entry_point: Some("fs_main"),
                targets: &[Some(wgpu::ColorTargetState { format: OUTPUT_FORMAT, blend: None, write_mask: wgpu::ColorWrites::ALL })],
                compilation_options: Default::default(),
            }),
            primitive: wgpu::PrimitiveState::default(),
            depth_stencil: None,
            multisample: wgpu::MultisampleState::default(),
            multiview_mask: None,
            cache: None,
        });
        let uniform = d.create_buffer(&wgpu::BufferDescriptor { label: Some("tonemap"), size: 16, usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST, mapped_at_creation: false });
        Tonemap { pipeline, layout, uniform }
    }

    /// Tone-maps `input` (linear, divided by `samples`) into `out` with the exposure `scale`.
    pub fn run(&self, gpu: &Gpu, enc: &mut wgpu::CommandEncoder, input: &wgpu::TextureView, out: &Output, scale: f32, samples: f32) {
        self.run_timed(gpu, enc, input, out, scale, samples, None);
    }

    /// The same, with the times of the pass written where asked.
    #[expect(clippy::too_many_arguments, reason = "those of `run` and the clock")]
    pub(crate) fn run_timed(&self, gpu: &Gpu, enc: &mut wgpu::CommandEncoder, input: &wgpu::TextureView, out: &Output, scale: f32, samples: f32, timestamp_writes: Option<wgpu::RenderPassTimestampWrites>) {
        gpu.queue.write_buffer(&self.uniform, 0, bytemuck::cast_slice(&[scale, 1.0 / samples.max(1.0), 0.0, 0.0]));
        let bg = gpu.device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("tonemap"),
            layout: &self.layout,
            entries: &[wgpu::BindGroupEntry { binding: 0, resource: wgpu::BindingResource::TextureView(input) }, wgpu::BindGroupEntry { binding: 1, resource: self.uniform.as_entire_binding() }],
        });
        let mut pass = enc.begin_render_pass(&wgpu::RenderPassDescriptor {
            label: Some("tonemap"),
            color_attachments: &[Some(wgpu::RenderPassColorAttachment { view: &out.view, depth_slice: None, resolve_target: None, ops: wgpu::Operations { load: wgpu::LoadOp::Clear(wgpu::Color::BLACK), store: wgpu::StoreOp::Store } })],
            depth_stencil_attachment: None,
            timestamp_writes,
            occlusion_query_set: None,
                multiview_mask: None,
        });
        pass.set_pipeline(&self.pipeline);
        pass.set_bind_group(0, &bg, &[]);
        pass.draw(0..3, 0..1);
    }
}

impl Output {
    /// Creates the display image.
    pub fn new(gpu: &Gpu, size: [u32; 2]) -> Output {
        let texture = gpu.device.create_texture(&wgpu::TextureDescriptor {
            label: Some("render3d output"),
            size: wgpu::Extent3d { width: size[0].max(1), height: size[1].max(1), depth_or_array_layers: 1 },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: OUTPUT_FORMAT,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_SRC,
            view_formats: &[wgpu::TextureFormat::Rgba8Unorm],
        });
        let view = texture.create_view(&wgpu::TextureViewDescriptor::default());
        let ui_view = texture.create_view(&wgpu::TextureViewDescriptor { format: Some(wgpu::TextureFormat::Rgba8Unorm), ..Default::default() });
        Output { size, texture, view, ui_view }
    }

    /// Writes the image as an 8-bit sRGB PNG.
    pub fn save_png(&self, gpu: &Gpu, path: &std::path::Path) -> Result<(), String> {
        let px = self.read(gpu)?;
        image::save_buffer(path, &px, self.size[0].max(1), self.size[1].max(1), image::ExtendedColorType::Rgba8).map_err(|e| format!("{}: {e}", path.display()))
    }

    /// Copies the image back to the CPU as tightly packed RGBA8 (sRGB) rows.
    pub fn read(&self, gpu: &Gpu) -> Result<Vec<u8>, String> {
        read_texture(gpu, &self.texture, self.size)
    }
}

/// Copies a texture of four bytes per pixel back to the CPU, as tightly packed rows.
pub(crate) fn read_texture(gpu: &Gpu, texture: &wgpu::Texture, size: [u32; 2]) -> Result<Vec<u8>, String> {
    let [w, h] = [size[0].max(1), size[1].max(1)];
    let row = (w * 4).div_ceil(wgpu::COPY_BYTES_PER_ROW_ALIGNMENT) * wgpu::COPY_BYTES_PER_ROW_ALIGNMENT;
    let buf = gpu.device.create_buffer(&wgpu::BufferDescriptor { label: Some("readback"), size: (row * h) as u64, usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ, mapped_at_creation: false });
    let mut enc = gpu.device.create_command_encoder(&wgpu::CommandEncoderDescriptor { label: Some("readback") });
    enc.copy_texture_to_buffer(
        wgpu::TexelCopyTextureInfo { texture, mip_level: 0, origin: wgpu::Origin3d::ZERO, aspect: wgpu::TextureAspect::All },
        wgpu::TexelCopyBufferInfo { buffer: &buf, layout: wgpu::TexelCopyBufferLayout { offset: 0, bytes_per_row: Some(row), rows_per_image: Some(h) } },
        wgpu::Extent3d { width: w, height: h, depth_or_array_layers: 1 },
    );
    gpu.queue.submit([enc.finish()]);
    let slice = buf.slice(..);
    let (tx, rx) = std::sync::mpsc::channel();
    slice.map_async(wgpu::MapMode::Read, move |r| {
        let _ = tx.send(r);
    });
    gpu.device.poll(wgpu::PollType::wait_indefinitely()).map_err(|e| e.to_string())?;
    rx.recv().map_err(|e| e.to_string())?.map_err(|e| e.to_string())?;
    let data = slice.get_mapped_range().map_err(|e| e.to_string())?;
    let mut out = Vec::with_capacity((w * h * 4) as usize);
    for y in 0..h {
        let start = (y * row) as usize;
        out.extend_from_slice(&data[start..start + (w * 4) as usize]);
    }
    drop(data);
    buf.unmap();
    Ok(out)
}
