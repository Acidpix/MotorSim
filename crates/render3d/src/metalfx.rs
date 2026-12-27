//! Apple MetalFX: denoises and upscales the real-time path tracer on Apple silicon, from macOS 26 on.
//! The program also runs on systems without it: the framework is opened at run time and its classes
//! are looked up by name, never linked. Only the calls used here are declared.

use crate::gpu::{Gpu, HDR_FORMAT};
use crate::reconstruct::{Able, Inputs, Missing, ReconstructionQuality};
use glam::{Mat4, Vec4};
use objc2::rc::Retained;
use objc2::runtime::{AnyClass, AnyObject, ProtocolObject};
use objc2::{Message, msg_send};
use objc2_metal::{MTLDevice, MTLPixelFormat, MTLTexture};
use sim_core::{t, tf};
use std::ffi::{c_char, c_int, c_void};
use wgpu::hal::api::Metal;

unsafe extern "C" {
    fn dlopen(path: *const c_char, mode: c_int) -> *mut c_void;
}

/// Class that describes and makes the denoiser, if this macOS has it.
fn descriptor() -> Option<&'static AnyClass> {
    const LAZY: c_int = 1;
    // SAFETY: opening a framework of the system has no precondition; it is never closed.
    let opened = unsafe { dlopen(c"/System/Library/Frameworks/MetalFX.framework/MetalFX".as_ptr(), LAZY) };
    if opened.is_null() { None } else { AnyClass::get(c"MTLFXTemporalDenoisedScalerDescriptor") }
}

/// A Metal image, kept.
type Texture = Retained<ProtocolObject<dyn MTLTexture>>;

fn raw_device(device: &wgpu::Device) -> Option<Retained<ProtocolObject<dyn MTLDevice>>> {
    // SAFETY: the handle is retained and only used for queries and creations.
    unsafe { device.as_hal::<Metal>() }.map(|d| d.raw_device().clone())
}

/// What MetalFX can do on this device, or why it cannot denoise.
pub fn able(device: &wgpu::Device) -> Result<Able, Missing> {
    if std::env::var_os("PISTONFORGE_NO_METALFX").is_some() {
        return Err(Missing::DisabledMetalFx);
    }
    let class = descriptor().ok_or(Missing::OldMacOs)?;
    let raw = raw_device(device).ok_or(Missing::Chip)?;
    // SAFETY: class methods of the descriptor, with the types of its header.
    unsafe {
        let supported: bool = msg_send![class, supportsDevice: &*raw];
        if !supported {
            return Err(Missing::Chip);
        }
        Ok(Able { max_scale: msg_send![class, supportedInputContentMaxScaleForDevice: &*raw] })
    }
}

/// The denoiser, on its way from the thread that made it.
struct Scaler(Retained<AnyObject>);
// SAFETY: the object is not tied to the thread that made it, and has one owner at a time.
unsafe impl Send for Scaler {}

/// Makes a denoiser. The system compiles its programs then: from a tenth of a second to several
/// seconds for a size it has not seen yet.
fn make(device: &wgpu::Device, class: &AnyClass, traced: [u32; 2], size: [u32; 2]) -> Option<Scaler> {
    let raw = raw_device(device)?;
    // SAFETY: setters of the descriptor, with the types of its header.
    unsafe {
        let d: Retained<AnyObject> = msg_send![class, new];
        let _: () = msg_send![&*d, setColorTextureFormat: MTLPixelFormat::RGBA16Float];
        let _: () = msg_send![&*d, setOutputTextureFormat: MTLPixelFormat::RGBA16Float];
        let _: () = msg_send![&*d, setDiffuseAlbedoTextureFormat: MTLPixelFormat::RGBA16Float];
        let _: () = msg_send![&*d, setSpecularAlbedoTextureFormat: MTLPixelFormat::RGBA16Float];
        let _: () = msg_send![&*d, setNormalTextureFormat: MTLPixelFormat::RGBA16Float];
        let _: () = msg_send![&*d, setTransparencyOverlayTextureFormat: MTLPixelFormat::RGBA16Float];
        let _: () = msg_send![&*d, setTransparencyOverlayTextureEnabled: true];
        let _: () = msg_send![&*d, setDepthTextureFormat: MTLPixelFormat::R32Float];
        let _: () = msg_send![&*d, setRoughnessTextureFormat: MTLPixelFormat::R32Float];
        let _: () = msg_send![&*d, setSpecularHitDistanceTextureFormat: MTLPixelFormat::R32Float];
        let _: () = msg_send![&*d, setSpecularHitDistanceTextureEnabled: true];
        let _: () = msg_send![&*d, setMotionTextureFormat: MTLPixelFormat::RG32Float];
        let _: () = msg_send![&*d, setInputWidth: traced[0] as usize];
        let _: () = msg_send![&*d, setInputHeight: traced[1] as usize];
        let _: () = msg_send![&*d, setOutputWidth: size[0] as usize];
        let _: () = msg_send![&*d, setOutputHeight: size[1] as usize];
        let _: () = msg_send![&*d, setRequiresSynchronousInitialization: true];
        let made: Option<Retained<AnyObject>> = msg_send![&*d, newTemporalDenoisedScalerWithDevice: &*raw];
        made.map(Scaler)
    }
}

/// Rounded up, so as never to exceed the largest scale.
fn traced_size(size: [u32; 2], quality: ReconstructionQuality) -> [u32; 2] {
    size.map(|n| ((n as f32 / quality.scale() - 1e-3).ceil() as u32).clamp(1, n))
}

/// Denoiser being made on another thread.
struct Pending {
    traced: [u32; 2],
    size: [u32; 2],
    made: std::thread::JoinHandle<Option<Scaler>>,
}

struct Context {
    scaler: Retained<AnyObject>,
    traced: [u32; 2],
    size: [u32; 2],
    quality: ReconstructionQuality,
    rough: wgpu::TextureView,
    depth: wgpu::TextureView,
    /// Stands for the particles when there are none.
    blank: wgpu::TextureView,
    /// The images were given what the scaler asks for.
    checked: bool,
}

/// MetalFX temporal denoising on one device.
pub struct Reconstruction {
    device: wgpu::Device,
    class: &'static AnyClass,
    able: Able,
    pipeline: wgpu::ComputePipeline,
    uniform: wgpu::Buffer,
    context: Option<Context>,
    pending: Option<Pending>,
}

// SAFETY: the scaler is not tied to a thread, and every use takes `&mut self`.
unsafe impl Send for Reconstruction {}
// SAFETY: nothing of MetalFX is reachable through a shared reference.
unsafe impl Sync for Reconstruction {}

impl Reconstruction {
    /// Pipeline of the guides; the scaler comes with the first image.
    pub fn new(gpu: &Gpu) -> Result<Reconstruction, String> {
        let able = gpu.reconstruction.map_err(|m| m.label().to_string())?;
        let class = descriptor().ok_or(Missing::OldMacOs.label())?;
        let shader = gpu.device.create_shader_module(wgpu::ShaderModuleDescriptor { label: Some("metalfx guides"), source: wgpu::ShaderSource::Wgsl(include_str!("shaders/metalfx_guides.wgsl").into()) });
        let pipeline = gpu.device.create_compute_pipeline(&wgpu::ComputePipelineDescriptor { label: Some("metalfx guides"), layout: None, module: &shader, entry_point: Some("guides"), compilation_options: Default::default(), cache: None });
        let uniform = gpu.device.create_buffer(&wgpu::BufferDescriptor { label: Some("metalfx guides"), size: 16, usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST, mapped_at_creation: false });
        Ok(Reconstruction { device: gpu.device.clone(), class, able, pipeline, uniform, context: None, pending: None })
    }

    /// Frees the scaler, once the card no longer uses it: command buffers do not keep it.
    fn release(&mut self) {
        if let Some(c) = self.context.take() {
            let _ = self.device.poll(wgpu::PollType::wait_indefinitely());
            drop(c);
        }
    }

    /// `prepare` would answer at once. Otherwise what it needs is being made on another thread.
    pub fn ready(&mut self, size: [u32; 2], quality: ReconstructionQuality) -> bool {
        let quality = quality.within(self.able);
        if self.context.as_ref().is_some_and(|c| c.size == size && c.quality == quality) {
            return true;
        }
        if let Some(p) = &self.pending {
            if !p.made.is_finished() {
                return false;
            }
            if p.size == size && p.traced == traced_size(size, quality) {
                return true;
            }
        }
        let (device, class, traced) = (self.device.clone(), self.class, traced_size(size, quality));
        self.pending = Some(Pending { traced, size, made: std::thread::spawn(move || make(&device, class, traced, size)) });
        false
    }

    /// Resolution to trace for an image of `size`; `true` if the history was lost.
    pub fn prepare(&mut self, gpu: &Gpu, size: [u32; 2], quality: ReconstructionQuality) -> Result<([u32; 2], bool), String> {
        let quality = quality.within(self.able);
        if let Some(c) = &self.context
            && c.size == size
            && c.quality == quality
        {
            return Ok((c.traced, false));
        }
        self.release();
        let traced = traced_size(size, quality);
        let made = match self.pending.take() {
            Some(p) if p.traced == traced && p.size == size => p.made.join().ok().flatten(),
            // One for another size may still be in the making: it ends by itself.
            _ => make(&self.device, self.class, traced, size),
        };
        let scaler = made.map(|m| m.0);
        let scaler = scaler.ok_or_else(|| tf!("MetalFX: no denoiser for {} × {}", size[0], size[1]))?;
        let tex = |label: &str, format: wgpu::TextureFormat, usage: wgpu::TextureUsages| {
            let t = gpu.device.create_texture(&wgpu::TextureDescriptor {
                label: Some(label),
                size: wgpu::Extent3d { width: traced[0], height: traced[1], depth_or_array_layers: 1 },
                mip_level_count: 1,
                sample_count: 1,
                dimension: wgpu::TextureDimension::D2,
                format,
                usage: wgpu::TextureUsages::TEXTURE_BINDING | usage,
                view_formats: &[],
            });
            t.create_view(&wgpu::TextureViewDescriptor::default())
        };
        let (made, target) = (wgpu::TextureUsages::STORAGE_BINDING, wgpu::TextureUsages::RENDER_ATTACHMENT);
        self.context = Some(Context {
            scaler,
            traced,
            size,
            quality,
            rough: tex("metalfx roughness", wgpu::TextureFormat::R32Float, made),
            depth: tex("metalfx depth", wgpu::TextureFormat::R32Float, made),
            blank: tex("metalfx no particles", HDR_FORMAT, target),
            checked: false,
        });
        Ok((traced, true))
    }

    /// Records the reconstruction. The returned commands go right after those of `enc`.
    pub fn encode(&mut self, gpu: &Gpu, enc: &mut wgpu::CommandEncoder, i: &Inputs) -> Result<wgpu::CommandBuffer, String> {
        let Some(c) = &mut self.context else { return Err(t!("MetalFX: not prepared").into()) };
        if !c.checked {
            // wgpu clears an image before its first use, unless it wrote it: not after MetalFX did.
            for view in [&c.blank, i.output] {
                enc.begin_render_pass(&wgpu::RenderPassDescriptor {
                    label: Some("metalfx clear"),
                    color_attachments: &[Some(wgpu::RenderPassColorAttachment { view, depth_slice: None, resolve_target: None, ops: wgpu::Operations { load: wgpu::LoadOp::Clear(wgpu::Color::TRANSPARENT), store: wgpu::StoreOp::Store } })],
                    ..Default::default()
                });
            }
        }
        // Depth from 1 at the near plane to 0 at the far one.
        let projection = Mat4::from_cols(Vec4::X, Vec4::Y, Vec4::NEG_Z, Vec4::new(0.0, 0.0, 1.0, 1.0)) * i.projection;
        gpu.queue.write_buffer(&self.uniform, 0, bytemuck::cast_slice(&[projection.w_axis.z, -projection.z_axis.z, 0.0, 0.0]));
        let views = [i.normal, i.depth, &c.rough, &c.depth];
        let mut entries: Vec<_> = views.iter().enumerate().map(|(k, v)| wgpu::BindGroupEntry { binding: k as u32, resource: wgpu::BindingResource::TextureView(v) }).collect();
        entries.push(wgpu::BindGroupEntry { binding: 4, resource: self.uniform.as_entire_binding() });
        let bind = gpu.device.create_bind_group(&wgpu::BindGroupDescriptor { label: Some("metalfx guides"), layout: &self.pipeline.get_bind_group_layout(0), entries: &entries });
        {
            let mut pass = enc.begin_compute_pass(&wgpu::ComputePassDescriptor { label: Some("metalfx guides"), timestamp_writes: None });
            pass.set_pipeline(&self.pipeline);
            pass.set_bind_group(0, &bind, &[]);
            pass.dispatch_workgroups(c.traced[0].div_ceil(8), c.traced[1].div_ceil(8), 1);
        }
        let overlay = i.overlay.unwrap_or(&c.blank);
        let read = [i.color, i.diffuse, i.specular, i.normal, &c.depth, i.motion, i.hit, &c.rough, overlay];
        let state = |v: &wgpu::TextureView, state| wgpu::TextureTransition { texture: v.texture().clone(), selector: None, state };
        let moves: Vec<_> = read.iter().map(|v| state(v, wgpu::TextureUses::RESOURCE)).chain([state(i.output, wgpu::TextureUses::STORAGE_READ_WRITE)]).collect();
        enc.transition_resources(std::iter::empty(), moves.iter().map(|m| wgpu::TextureTransition { texture: &m.texture, selector: None, state: m.state }));

        let mut own = self.device.create_command_encoder(&wgpu::CommandEncoderDescriptor { label: Some("metalfx") });
        let s = &*c.scaler;
        // SAFETY: the setters have the types of the header; the images have the formats and sizes
        // of the descriptor, and wgpu keeps them until the commands are done. The scaler is only
        // released once the device is idle.
        unsafe {
            let mut images = Vec::with_capacity(10);
            for v in read.into_iter().chain([i.output]) {
                images.push(image(v).ok_or(Missing::Chip.label())?);
            }
            let [color, diffuse, specular, normal, depth, motion, hit, rough, overlay, output] = &images[..] else { unreachable!() };
            if !c.checked {
                c.checked = true;
                let asked: [(&str, usize, &Texture); 10] = [
                    ("color", msg_send![s, colorTextureUsage], color),
                    ("diffuse", msg_send![s, diffuseAlbedoTextureUsage], diffuse),
                    ("specular", msg_send![s, specularAlbedoTextureUsage], specular),
                    ("normal", msg_send![s, normalTextureUsage], normal),
                    ("depth", msg_send![s, depthTextureUsage], depth),
                    ("motion", msg_send![s, motionTextureUsage], motion),
                    ("hit", msg_send![s, specularHitDistanceTextureUsage], hit),
                    ("roughness", msg_send![s, roughnessTextureUsage], rough),
                    ("overlay", msg_send![s, transparencyOverlayTextureUsage], overlay),
                    ("output", msg_send![s, outputTextureUsage], output),
                ];
                for (name, asked, t) in asked {
                    if t.usage().0 & asked != asked {
                        let e = format!("{name}, {asked:#x}");
                        return Err(tf!("MetalFX: unsuitable image ({e})"));
                    }
                }
            }
            let _: () = msg_send![s, setColorTexture: &**color];
            let _: () = msg_send![s, setDiffuseAlbedoTexture: &**diffuse];
            let _: () = msg_send![s, setSpecularAlbedoTexture: &**specular];
            let _: () = msg_send![s, setNormalTexture: &**normal];
            let _: () = msg_send![s, setDepthTexture: &**depth];
            let _: () = msg_send![s, setMotionTexture: &**motion];
            let _: () = msg_send![s, setSpecularHitDistanceTexture: &**hit];
            let _: () = msg_send![s, setRoughnessTexture: &**rough];
            let _: () = msg_send![s, setTransparencyOverlayTexture: &**overlay];
            let _: () = msg_send![s, setOutputTexture: &**output];
            let _: () = msg_send![s, setDepthReversed: true];
            // The camera matrices are left out: they change nothing measurable here (§34.19).
            // The motion is in pixels, towards the previous image; the colour already exposed.
            let _: () = msg_send![s, setMotionVectorScaleX: 1.0f32];
            let _: () = msg_send![s, setMotionVectorScaleY: 1.0f32];
            let _: () = msg_send![s, setPreExposure: 1.0f32];
            let _: () = msg_send![s, setJitterOffsetX: i.jitter[0]];
            let _: () = msg_send![s, setJitterOffsetY: i.jitter[1]];
            let _: () = msg_send![s, setShouldResetHistory: i.reset];
            own.as_hal_mut::<Metal, _, _>(|e| {
                let buffer = e.and_then(|e| e.raw_command_buffer()).ok_or(Missing::Chip.label())?;
                let _: () = msg_send![s, encodeToCommandBuffer: buffer];
                Ok::<_, &str>(())
            })?;
        }
        Ok(own.finish())
    }
}

impl Drop for Reconstruction {
    fn drop(&mut self) {
        self.release();
    }
}

/// The Metal texture of a view of a whole image.
fn image(v: &wgpu::TextureView) -> Option<Texture> {
    // SAFETY: the handle is only read, and retained.
    unsafe { v.texture().as_hal::<Metal>() }.map(|t| t.raw_handle().retain())
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The particles come premultiplied and are laid over the image as they are.
    #[test]
    fn the_overlay_is_premultiplied() {
        let Some(gpu) = crate::gpu_tests::device() else { return };
        let mut r = match Reconstruction::new(&gpu) {
            Ok(r) => r,
            Err(e) => {
                eprintln!("{e}, test skipped");
                return;
            }
        };
        let size = [256u32, 256];
        let (traced, lost) = r.prepare(&gpu, size, ReconstructionQuality::Performance).unwrap();
        assert!(lost && traced == [128, 128]);
        let mut enc = gpu.device.create_command_encoder(&Default::default());
        let mut plain = |size: [u32; 2], format: wgpu::TextureFormat, c: [f64; 4]| {
            let t = gpu.device.create_texture(&wgpu::TextureDescriptor {
                label: None,
                size: wgpu::Extent3d { width: size[0], height: size[1], depth_or_array_layers: 1 },
                mip_level_count: 1,
                sample_count: 1,
                dimension: wgpu::TextureDimension::D2,
                format,
                usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::STORAGE_BINDING | wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::COPY_SRC,
                view_formats: &[],
            });
            let view = t.create_view(&Default::default());
            let load = wgpu::LoadOp::Clear(wgpu::Color { r: c[0], g: c[1], b: c[2], a: c[3] });
            enc.begin_render_pass(&wgpu::RenderPassDescriptor { color_attachments: &[Some(wgpu::RenderPassColorAttachment { view: &view, depth_slice: None, resolve_target: None, ops: wgpu::Operations { load, store: wgpu::StoreOp::Store } })], ..Default::default() });
            view
        };
        use wgpu::TextureFormat::{R32Float, Rg32Float};
        let color = plain(traced, HDR_FORMAT, [0.2, 0.2, 0.2, 1.0]);
        let diffuse = plain(traced, HDR_FORMAT, [0.5, 0.5, 0.5, 1.0]);
        let specular = plain(traced, HDR_FORMAT, [0.04, 0.04, 0.04, 1.0]);
        let normal = plain(traced, HDR_FORMAT, [0.0, 0.0, 1.0, 0.8]);
        let depth = plain(traced, R32Float, [2.0, 0.0, 0.0, 0.0]);
        let motion = plain(traced, Rg32Float, [0.0; 4]);
        let hit = plain(traced, R32Float, [1.0, 0.0, 0.0, 0.0]);
        let overlay = plain(traced, HDR_FORMAT, [0.3, 0.0, 0.0, 0.5]);
        let output = plain(size, HDR_FORMAT, [0.0; 4]);
        gpu.queue.submit([enc.finish()]);
        for k in 0..8 {
            let mut enc = gpu.device.create_command_encoder(&Default::default());
            let i = Inputs { color: &color, diffuse: &diffuse, specular: &specular, normal: &normal, depth: &depth, motion: &motion, hit: &hit, overlay: Some(&overlay), output: &output, reset: k == 0, jitter: [0.0; 2], view: Mat4::IDENTITY, projection: Mat4::perspective_rh(0.5, 1.0, 0.01, 100.0) };
            let cmd = r.encode(&gpu, &mut enc, &i).unwrap();
            gpu.queue.submit([enc.finish(), cmd]);
        }
        let b = gpu.device.create_buffer(&wgpu::BufferDescriptor { label: None, size: 2048 * 256, usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ, mapped_at_creation: false });
        let mut enc = gpu.device.create_command_encoder(&Default::default());
        enc.copy_texture_to_buffer(output.texture().as_image_copy(), wgpu::TexelCopyBufferInfo { buffer: &b, layout: wgpu::TexelCopyBufferLayout { offset: 0, bytes_per_row: Some(2048), rows_per_image: Some(256) } }, output.texture().size());
        gpu.queue.submit([enc.finish()]);
        b.slice(..).map_async(wgpu::MapMode::Read, |r| r.expect("map"));
        gpu.device.poll(wgpu::PollType::wait_indefinitely()).expect("poll");
        let d = b.slice(..).get_mapped_range().expect("mapped");
        let at = 128 * 2048 + 128 * 8;
        let px: Vec<f32> = bytemuck::cast_slice::<u8, half::f16>(&d[at..at + 8]).iter().map(|v| v.to_f32()).collect();
        println!("{px:?}");
        // Over: 0.3 + 0.2 · (1 − 0.5), and 0.2 · (1 − 0.5).
        assert!((px[0] - 0.4).abs() < 0.02 && (px[1] - 0.1).abs() < 0.01, "{px:?}");
    }
}
