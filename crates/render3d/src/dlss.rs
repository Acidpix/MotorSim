//! NVIDIA DLSS Ray Reconstruction behind the `dlss` feature: denoises and upscales the real-time
//! path tracer. Nothing of the NVIDIA SDK is in this repository; see the README.
//!
//! This software contains source code provided by NVIDIA Corporation only when built with that
//! feature, under the NVIDIA RTX SDKs License.

use sim_core::t;

/// Share of the display resolution that is traced.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default, serde::Serialize, serde::Deserialize)]
pub enum DlssQuality {
    /// Full resolution, denoised only.
    Native,
    /// Two thirds in each direction.
    Quality,
    /// 58 %.
    #[default]
    Balanced,
    /// Half.
    Performance,
    /// One third.
    UltraPerformance,
}

impl DlssQuality {
    /// All, from the finest.
    pub const ALL: [DlssQuality; 5] = [DlssQuality::Native, DlssQuality::Quality, DlssQuality::Balanced, DlssQuality::Performance, DlssQuality::UltraPerformance];

    /// French label.
    pub fn label(self) -> &'static str {
        match self {
            DlssQuality::Native => "Native (DLAA)",
            DlssQuality::Quality => t!("Qualité", "Quality"),
            DlssQuality::Balanced => t!("Équilibré", "Balanced"),
            DlssQuality::Performance => "Performance",
            DlssQuality::UltraPerformance => "Ultra performance",
        }
    }
}

/// Images given to the reconstruction, at the traced resolution.
pub struct Inputs<'a> {
    /// Noisy radiance, exposed.
    pub color: &'a wgpu::TextureView,
    /// Diffuse albedo.
    pub diffuse: &'a wgpu::TextureView,
    /// Mean specular reflectance.
    pub specular: &'a wgpu::TextureView,
    /// World normal and roughness.
    pub normal: &'a wgpu::TextureView,
    /// Distance along the view axis, m.
    pub depth: &'a wgpu::TextureView,
    /// Motion to the previous image, pixels.
    pub motion: &'a wgpu::TextureView,
    /// Distance of the mirrored scene, m.
    pub hit: &'a wgpu::TextureView,
    /// Particles, premultiplied, not to be denoised.
    pub overlay: Option<&'a wgpu::TextureView>,
    /// Result, at the display resolution.
    pub output: &'a wgpu::TextureView,
    /// Forget the past images.
    pub reset: bool,
    /// Sub-pixel offset of the rays, pixels.
    pub jitter: [f32; 2],
    /// World to view.
    pub view: glam::Mat4,
    /// View to clip.
    pub projection: glam::Mat4,
}

#[cfg(feature = "dlss")]
mod imp {
    use super::{DlssQuality, Inputs};
    use sim_core::{t, tf};
    use crate::gpu::Gpu;
    use dlss_wgpu::ray_reconstruction::{
        DlssRayReconstruction, DlssRayReconstructionDepthMode, DlssRayReconstructionRenderParameters, DlssRayReconstructionRoughnessMode, DlssRayReconstructionSpecularGuide,
        DlssRayReconstructionTransparencyOverlay,
    };
    use dlss_wgpu::{DlssFeatureFlags, DlssPerfQualityMode, DlssSdk};
    use std::sync::{Arc, Mutex};

    // System libraries of the NVIDIA static library that dlss_wgpu 6.0.1 does not ask for.
    #[cfg(windows)]
    #[link(name = "advapi32")]
    #[link(name = "user32")]
    unsafe extern "system" {}

    /// Identifies the application to the driver.
    pub const PROJECT: uuid::Uuid = uuid::uuid!("5b0c7a0e-6d0f-4f6b-9a55-3f1b2d6a9c41");

    pub struct Reconstruction {
        sdk: Arc<Mutex<DlssSdk>>,
        context: Option<(DlssRayReconstruction, [u32; 2], DlssQuality)>,
    }

    impl Reconstruction {
        pub fn new(gpu: &Gpu) -> Result<Reconstruction, String> {
            if !gpu.dlss {
                return Err(t!("DLSS Ray Reconstruction indisponible sur cette carte", "DLSS Ray Reconstruction unavailable on this card").into());
            }
            Ok(Reconstruction { sdk: DlssSdk::new(PROJECT, gpu.device.clone()).map_err(|e| tf!("DLSS : {e}", "DLSS: {e}"))?, context: None })
        }

        /// Resolution to trace for an image of `size`; `true` if the history was lost.
        pub fn prepare(&mut self, gpu: &Gpu, size: [u32; 2], quality: DlssQuality) -> Result<([u32; 2], bool), String> {
            if let Some((c, s, q)) = &self.context
                && *s == size
                && *q == quality
            {
                return Ok((c.render_resolution(), false));
            }
            // The former context waits for the device when dropped.
            self.context = None;
            let mode = match quality {
                DlssQuality::Native => DlssPerfQualityMode::Dlaa,
                DlssQuality::Quality => DlssPerfQualityMode::Quality,
                DlssQuality::Balanced => DlssPerfQualityMode::Balanced,
                DlssQuality::Performance => DlssPerfQualityMode::Performance,
                DlssQuality::UltraPerformance => DlssPerfQualityMode::UltraPerformance,
            };
            let c = DlssRayReconstruction::new(
                size,
                mode,
                DlssFeatureFlags::HighDynamicRange | DlssFeatureFlags::LowResolutionMotionVectors,
                DlssRayReconstructionRoughnessMode::Packed,
                DlssRayReconstructionDepthMode::Linear,
                Arc::clone(&self.sdk),
                &gpu.device,
                &gpu.queue,
            )
            .map_err(|e| tf!("DLSS : {e}", "DLSS: {e}"))?;
            let r = c.render_resolution();
            self.context = Some((c, size, quality));
            Ok((r, true))
        }

        pub fn jitter(&self, frame: u32) -> [f32; 2] {
            self.context.as_ref().map_or([0.0; 2], |(c, _, _)| c.suggested_jitter(frame, c.render_resolution()))
        }

        pub fn encode(&mut self, gpu: &Gpu, enc: &mut wgpu::CommandEncoder, i: &Inputs) -> Result<wgpu::CommandBuffer, String> {
            let (Some((c, _, _)), Some(adapter)) = (&mut self.context, &gpu.adapter) else { return Err(t!("DLSS : non préparé", "DLSS: not prepared").into()) };
            c.render(
                DlssRayReconstructionRenderParameters {
                    diffuse_albedo: i.diffuse,
                    specular_albedo: i.specular,
                    normals: i.normal,
                    roughness: None,
                    color: i.color,
                    depth: i.depth,
                    motion_vectors: i.motion,
                    // Row-major matrices for row vectors have the memory layout of glam's.
                    specular_guide: DlssRayReconstructionSpecularGuide::SpecularHitDistance { texture_view: i.hit, world_to_view_rows_array: i.view.to_cols_array(), view_to_clip_rows_array: i.projection.to_cols_array() },
                    transparency_overlay: i.overlay.map(DlssRayReconstructionTransparencyOverlay::Premultiplied),
                    color_before_transparency: None,
                    screen_space_subsurface_scattering_guide: None,
                    depth_of_field_guide: None,
                    responsivity_mask: None,
                    alpha: None,
                    dlss_output_alpha: None,
                    dlss_output: i.output,
                    reset: i.reset,
                    jitter_offset: i.jitter,
                    partial_texture_size: None,
                    motion_vector_scale: None,
                },
                enc,
                adapter,
            )
            .map_err(|e| tf!("DLSS : {e}", "DLSS: {e}"))
        }
    }
}

#[cfg(not(feature = "dlss"))]
mod imp {
    use super::{DlssQuality, Inputs};
    use sim_core::t;
    use crate::gpu::Gpu;

    /// Stand-in of a build without the NVIDIA SDK: never available.
    pub enum Reconstruction {}

    impl Reconstruction {
        pub fn new(_: &Gpu) -> Result<Reconstruction, String> {
            Err(t!("Compilé sans DLSS", "Built without DLSS").into())
        }
        pub fn prepare(&mut self, _: &Gpu, _: [u32; 2], _: DlssQuality) -> Result<([u32; 2], bool), String> {
            match *self {}
        }
        pub fn jitter(&self, _: u32) -> [f32; 2] {
            match *self {}
        }
        pub fn encode(&mut self, _: &Gpu, _: &mut wgpu::CommandEncoder, _: &Inputs) -> Result<wgpu::CommandBuffer, String> {
            match *self {}
        }
    }
}

pub use imp::*;

/// This build contains the DLSS integration.
pub const COMPILED: bool = cfg!(feature = "dlss");
