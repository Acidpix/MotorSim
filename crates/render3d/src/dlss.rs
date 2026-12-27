//! NVIDIA DLSS Ray Reconstruction: denoises and upscales the real-time path tracer. It belongs to
//! the graphics driver, which is asked for it when the program starts (see `ngx`); this program
//! contains nothing of NVIDIA.

use crate::gpu::Gpu;
use crate::ngx::{self, Core, Failure, Handle, Image, Params};
use crate::reconstruct::{Inputs, Missing, ReconstructionQuality};
use ash::vk;
use sim_core::{t, tf};
use std::ptr;
use wgpu::hal::api::Vulkan;

fn said(e: Failure) -> String {
    tf!("DLSS: {e}")
}

/// Instance with the Vulkan extensions DLSS asks for.
pub fn instance(desc: &wgpu::InstanceDescriptor) -> Result<wgpu::Instance, Missing> {
    let core = ngx::core().ok_or(Missing::Driver)?;
    let wanted = core.instance_extensions();
    let hal = wgpu::hal::InstanceDescriptor {
        name: "wgpu",
        flags: desc.flags,
        memory_budget_thresholds: desc.memory_budget_thresholds,
        backend_options: desc.backend_options.clone(),
        telemetry: None,
        display: None,
    };
    let mut found = false;
    // SAFETY: the callback only adds extensions this Vulkan offers.
    let raw = unsafe {
        wgpu::hal::vulkan::Instance::init_with_callback(
            &hal,
            Some(Box::new(|args| {
                let have = args.entry.enumerate_instance_extension_properties(None).unwrap_or_default();
                found = wanted.iter().all(|w| have.iter().any(|h| h.extension_name_as_c_str() == Ok(w)));
                if found {
                    add(args.extensions, &wanted);
                }
            })),
        )
    }
    .map_err(|_| Missing::Card)?;
    if !found {
        return Err(Missing::OldDriver);
    }
    // SAFETY: made just above for this backend.
    Ok(unsafe { wgpu::Instance::from_hal::<Vulkan>(raw) })
}

fn add(to: &mut Vec<&'static std::ffi::CStr>, wanted: &[&'static std::ffi::CStr]) {
    for w in wanted {
        if !to.contains(w) {
            to.push(w);
        }
    }
}

/// Device with the Vulkan extensions DLSS asks for, or the reason it cannot run here.
pub fn device(adapter: &wgpu::Adapter, desc: &wgpu::DeviceDescriptor) -> Result<(wgpu::Device, wgpu::Queue), Missing> {
    let core = ngx::core().ok_or(Missing::Driver)?;
    // SAFETY: the handles come from the live adapter, and the callback only adds extensions it
    // offers.
    unsafe {
        let raw = adapter.as_hal::<Vulkan>().ok_or(Missing::Card)?;
        let (vk_instance, card) = (raw.shared_instance().raw_instance().handle(), raw.raw_physical_device());
        match core.missing(vk_instance, card).map_err(|_| Missing::Card)? {
            0 => {}
            m if m & 4 != 0 => return Err(Missing::Card),
            m if m & 2 != 0 => return Err(Missing::OldDriver),
            m if m & 1 != 0 => return Err(Missing::Library),
            _ => return Err(Missing::System),
        }
        let wanted = core.device_extensions(vk_instance, card).map_err(|_| Missing::Library)?;
        if !wanted.iter().all(|w| raw.physical_device_capabilities().supports_extension(w)) {
            return Err(Missing::OldDriver);
        }
        let open = raw
            .open_with_callback(desc.required_features, &desc.required_limits, &desc.memory_hints, Some(Box::new(|args| add(args.extensions, &wanted))))
            .map_err(|_| Missing::Card)?;
        adapter.create_device_from_hal::<Vulkan>(open, desc).map_err(|_| Missing::Card)
    }
}

struct Context {
    feature: Handle,
    traced: [u32; 2],
    size: [u32; 2],
    quality: ReconstructionQuality,
}

/// DLSS Ray Reconstruction on one device.
pub struct Reconstruction {
    core: &'static Core,
    params: Params,
    device: wgpu::Device,
    context: Option<Context>,
}

// SAFETY: the driver's objects are not tied to a thread, and every use takes `&mut self`.
unsafe impl Send for Reconstruction {}
// SAFETY: nothing of the driver is reachable through a shared reference.
unsafe impl Sync for Reconstruction {}

impl Reconstruction {
    /// Starts NGX on the device.
    pub fn new(gpu: &Gpu) -> Result<Reconstruction, String> {
        gpu.reconstruction.map_err(|m| m.label().to_string())?;
        let core = ngx::core().ok_or(Missing::Driver.label())?;
        // SAFETY: `gpu.reconstruction` says the device is a Vulkan one with the wanted extensions; it is
        // kept until NGX is stopped.
        let params = unsafe {
            let d = gpu.device.as_hal::<Vulkan>().ok_or(Missing::Card.label())?;
            let shared = d.shared_instance();
            let i = shared.raw_instance();
            core.start(i.handle(), d.raw_physical_device(), d.raw_device().handle(), shared.entry().static_fn().get_instance_proc_addr, i.fp_v1_0().get_device_proc_addr)
        }
        .map_err(said)?;
        Ok(Reconstruction { core, params, device: gpu.device.clone(), context: None })
    }

    /// Frees the feature, once the card no longer uses it.
    fn release(&mut self) {
        if let Some(c) = self.context.take() {
            // SAFETY: the device is idle, and the feature leaves with the context.
            unsafe {
                if let Some(d) = self.device.as_hal::<Vulkan>() {
                    let _ = d.raw_device().device_wait_idle();
                }
                self.core.release(c.feature);
            }
        }
    }

    /// `prepare` never makes the interface wait.
    pub fn ready(&mut self, _: [u32; 2], _: ReconstructionQuality) -> bool {
        true
    }

    /// Resolution to trace for an image of `size`; `true` if the history was lost.
    pub fn prepare(&mut self, gpu: &Gpu, size: [u32; 2], quality: ReconstructionQuality) -> Result<([u32; 2], bool), String> {
        if let Some(c) = &self.context
            && c.size == size
            && c.quality == quality
        {
            return Ok((c.traced, false));
        }
        self.release();
        let mode = match quality {
            ReconstructionQuality::Performance => 0,
            ReconstructionQuality::Balanced => 1,
            ReconstructionQuality::Quality => 2,
            ReconstructionQuality::UltraPerformance => 3,
            ReconstructionQuality::Native => 5,
        };
        // High dynamic range, motion vectors at the traced resolution.
        const FLAGS: i32 = 1 | 2;
        let p = self.params;
        let mut enc = gpu.device.create_command_encoder(&wgpu::CommandEncoderDescriptor { label: Some("dlss creation") });
        // SAFETY: the parameters live as long as `self`; the commands are submitted below.
        let (feature, traced) = unsafe {
            let best = ngx::traced_size(p, size, mode).map_err(said)?;
            let traced = if quality == ReconstructionQuality::Native { size } else { best };
            ngx::set_u32(p, c"CreationNodeMask", 1);
            ngx::set_u32(p, c"VisibilityNodeMask", 1);
            ngx::set_u32(p, c"Width", traced[0]);
            ngx::set_u32(p, c"Height", traced[1]);
            ngx::set_u32(p, c"OutWidth", size[0]);
            ngx::set_u32(p, c"OutHeight", size[1]);
            ngx::set_i32(p, c"PerfQualityValue", mode);
            ngx::set_i32(p, c"DLSS.Feature.Create.Flags", FLAGS);
            ngx::set_i32(p, c"DLSS.Enable.Output.Subrects", 0);
            ngx::set_i32(p, c"DLSS.Denoise.Mode", 1);
            // Roughness in the alpha of the normals; distances along the view axis.
            ngx::set_u32(p, c"DLSS.Roughness.Mode", 1);
            ngx::set_u32(p, c"DLSS.Use.HW.Depth", 0);
            let device = gpu.device.as_hal::<Vulkan>().ok_or(Missing::Card.label())?.raw_device().handle();
            let feature = enc.as_hal_mut::<Vulkan, _, _>(|e| e.map_or(Err(Failure(0xbad0_0002)), |e| self.core.create(device, e.raw_handle(), p))).map_err(said)?;
            (feature, traced)
        };
        gpu.queue.submit([enc.finish()]);
        self.context = Some(Context { feature, traced, size, quality });
        Ok((traced, true))
    }

    /// Records the reconstruction. The returned commands go right after those of `enc`.
    pub fn encode(&mut self, gpu: &Gpu, enc: &mut wgpu::CommandEncoder, i: &Inputs) -> Result<wgpu::CommandBuffer, String> {
        let (Some(c), Some(adapter)) = (&self.context, &gpu.adapter) else { return Err(t!("DLSS: not prepared").into()) };
        let read = [Some(i.color), Some(i.diffuse), Some(i.specular), Some(i.normal), Some(i.depth), Some(i.motion), Some(i.hit), i.overlay];
        let state = |v: &wgpu::TextureView, state| wgpu::TextureTransition { texture: v.texture().clone(), selector: None, state };
        let moves: Vec<_> = read.iter().flatten().map(|v| state(v, wgpu::TextureUses::RESOURCE)).chain([state(i.output, wgpu::TextureUses::STORAGE_READ_WRITE)]).collect();
        enc.transition_resources(std::iter::empty(), moves.iter().map(|m| wgpu::TextureTransition { texture: &m.texture, selector: None, state: m.state }));

        let mut own = self.device.create_command_encoder(&wgpu::CommandEncoderDescriptor { label: Some("dlss") });
        let p = self.params;
        // Row-major matrices for row vectors have the memory layout of glam's.
        let (view, projection) = (i.view.to_cols_array(), i.projection.to_cols_array());
        // SAFETY: the images and matrices the parameters point to outlive the call that reads
        // them, and wgpu keeps the textures alive until the commands are done.
        unsafe {
            let image = |v: &wgpu::TextureView| image(v, adapter).ok_or_else(|| Missing::Card.label().to_string());
            let images = [
                (c"Color", Some(image(i.color)?)),
                (c"Output", Some(image(i.output)?)),
                (c"Depth", Some(image(i.depth)?)),
                (c"MotionVectors", Some(image(i.motion)?)),
                (c"DLSS.Input.DiffuseAlbedo", Some(image(i.diffuse)?)),
                (c"DLSS.Input.SpecularAlbedo", Some(image(i.specular)?)),
                (c"GBuffer.Normals", Some(image(i.normal)?)),
                (c"DLSSD.SpecularHitDistance", Some(image(i.hit)?)),
                (c"DLSS.TransparencyLayer", i.overlay.map(image).transpose()?),
            ];
            for (key, im) in &images {
                ngx::set_pointer(p, key, im.as_ref().map_or(ptr::null(), |im| ptr::from_ref(im).cast()));
            }
            ngx::set_pointer(p, c"WorldToViewMatrix", view.as_ptr().cast());
            ngx::set_pointer(p, c"ViewToClipMatrix", projection.as_ptr().cast());
            ngx::set_f32(p, c"Jitter.Offset.X", i.jitter[0]);
            ngx::set_f32(p, c"Jitter.Offset.Y", i.jitter[1]);
            ngx::set_f32(p, c"MV.Scale.X", 1.0);
            ngx::set_f32(p, c"MV.Scale.Y", 1.0);
            ngx::set_i32(p, c"Reset", i32::from(i.reset));
            ngx::set_u32(p, c"DLSS.Render.Subrect.Dimensions.Width", c.traced[0]);
            ngx::set_u32(p, c"DLSS.Render.Subrect.Dimensions.Height", c.traced[1]);
            // The colour is already exposed.
            ngx::set_f32(p, c"DLSS.Pre.Exposure", 1.0);
            ngx::set_f32(p, c"DLSS.Exposure.Scale", 1.0);
            own.as_hal_mut::<Vulkan, _, _>(|e| e.map_or(Err(Failure(0xbad0_0002)), |e| self.core.evaluate(e.raw_handle(), c.feature, p))).map_err(said)?;
        }
        Ok(own.finish())
    }
}

impl Drop for Reconstruction {
    fn drop(&mut self) {
        self.release();
        // SAFETY: the feature is gone and the device idle.
        unsafe {
            if let Some(d) = self.device.as_hal::<Vulkan>() {
                let _ = d.raw_device().device_wait_idle();
                self.core.stop(self.params, d.raw_device().handle());
            }
        }
    }
}

/// # Safety
/// The result must not outlive the texture.
unsafe fn image(v: &wgpu::TextureView, adapter: &wgpu::Adapter) -> Option<Image> {
    let t = v.texture();
    // SAFETY: the handles are only read.
    unsafe {
        Some(Image {
            view: v.as_hal::<Vulkan>()?.raw_handle(),
            image: t.as_hal::<Vulkan>()?.raw_handle(),
            range: vk::ImageSubresourceRange {
                aspect_mask: if t.format().has_color_aspect() { vk::ImageAspectFlags::COLOR } else { vk::ImageAspectFlags::DEPTH },
                base_mip_level: 0,
                level_count: vk::REMAINING_MIP_LEVELS,
                base_array_layer: 0,
                layer_count: vk::REMAINING_ARRAY_LAYERS,
            },
            format: adapter.as_hal::<Vulkan>()?.texture_format_as_raw(t.format()),
            width: t.width(),
            height: t.height(),
            kind: 0,
            writable: t.usage().contains(wgpu::TextureUsages::STORAGE_BINDING),
        })
    }
}
