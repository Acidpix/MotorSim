//! Reconstruction of the real-time path tracer: denoises and upscales in one pass, with the past
//! images. The system provides it: NVIDIA DLSS Ray Reconstruction on Windows (see `dlss`),
//! MetalFX on Apple silicon (`metalfx`). This module holds what they share.

use sim_core::t;

/// Who reconstructs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Method {
    /// NVIDIA DLSS Ray Reconstruction.
    Dlss,
    /// Apple MetalFX.
    MetalFx,
}

/// The one of this system, available or not.
pub const METHOD: Method = if cfg!(target_os = "macos") { Method::MetalFx } else { Method::Dlss };

/// What the reconstruction can do on this device.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Able {
    /// Largest number of display pixels per traced pixel, in each direction.
    pub max_scale: f32,
}

/// Share of the display resolution that is traced.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default, serde::Serialize, serde::Deserialize)]
pub enum ReconstructionQuality {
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

impl ReconstructionQuality {
    /// All, from the finest.
    pub const ALL: [ReconstructionQuality; 5] = [ReconstructionQuality::Native, ReconstructionQuality::Quality, ReconstructionQuality::Balanced, ReconstructionQuality::Performance, ReconstructionQuality::UltraPerformance];

    /// Label in the current language.
    pub fn label(self) -> &'static str {
        match self {
            ReconstructionQuality::Native => match METHOD {
                Method::Dlss => t!("Native (DLAA)"),
                Method::MetalFx => t!("Native"),
            },
            ReconstructionQuality::Quality => t!("Quality"),
            ReconstructionQuality::Balanced => t!("Balanced"),
            ReconstructionQuality::Performance => t!("Performance"),
            ReconstructionQuality::UltraPerformance => t!("Ultra performance"),
        }
    }

    /// Display pixels per traced pixel, in each direction.
    pub fn scale(self) -> f32 {
        match self {
            ReconstructionQuality::Native => 1.0,
            ReconstructionQuality::Quality => 1.5,
            ReconstructionQuality::Balanced => 1.0 / 0.58,
            ReconstructionQuality::Performance => 2.0,
            ReconstructionQuality::UltraPerformance => 3.0,
        }
    }

    /// This one, or the next finer one the device can do.
    pub fn within(self, able: Able) -> ReconstructionQuality {
        ReconstructionQuality::ALL.into_iter().rev().find(|q| q.scale() <= self.scale() && q.scale() <= able.max_scale + 1e-3).unwrap_or(ReconstructionQuality::Native)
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

/// Why the reconstruction is not available.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Missing {
    /// Only the NVIDIA driver for Windows is supported.
    System,
    /// No NVIDIA driver, or one without NGX.
    Driver,
    /// The driver neither contains DLSS Ray Reconstruction nor finds it next to the program.
    Library,
    /// The driver is too old for it.
    OldDriver,
    /// The card cannot run it, or traces no rays.
    Card,
    /// Left out on purpose (`PISTONFORGE_NO_DLSS`).
    Disabled,
    /// MetalFX denoises from macOS 26 on.
    OldMacOs,
    /// MetalFX does not denoise on this chip.
    Chip,
    /// Left out on purpose (`PISTONFORGE_NO_METALFX`).
    DisabledMetalFx,
}

impl Missing {
    /// Sentence for the interface.
    pub fn label(self) -> &'static str {
        match self {
            Missing::System => t!("DLSS is only supported on Windows"),
            Missing::Driver => t!("no NVIDIA driver with NGX"),
            Missing::Library => t!("DLSS Ray Reconstruction not found: install NVIDIA driver 620 or newer"),
            Missing::OldDriver => t!("NVIDIA driver too old: install version 620 or newer"),
            Missing::Card => t!("DLSS Ray Reconstruction needs a GeForce RTX card"),
            Missing::Disabled => t!("DLSS disabled by PISTONFORGE_NO_DLSS"),
            Missing::OldMacOs => t!("MetalFX denoising needs macOS 26 or newer"),
            Missing::Chip => t!("MetalFX does not denoise on this chip"),
            Missing::DisabledMetalFx => t!("MetalFX disabled by PISTONFORGE_NO_METALFX"),
        }
    }
}

/// Low-discrepancy number in 0…1.
fn halton(mut i: u32, base: u32) -> f32 {
    let (mut f, mut r) = (1.0, 0.0);
    while i > 0 {
        f /= base as f32;
        r += f * (i % base) as f32;
        i /= base;
    }
    r
}

/// Sub-pixel offset of image number `frame`, pixels: a Halton sequence, longer when less is traced.
pub(crate) fn jitter(frame: u32, traced: [u32; 2], size: [u32; 2]) -> [f32; 2] {
    let ratio = size[0] as f32 / traced[0] as f32;
    let i = frame % ((8.0 * ratio * ratio) as u32).max(32);
    [halton(i, 2) - 0.5, halton(i, 3) - 0.5]
}

#[cfg(not(any(all(windows, target_arch = "x86_64"), all(target_os = "macos", target_arch = "aarch64"))))]
mod none {
    use super::{Inputs, Missing, ReconstructionQuality};
    use crate::gpu::Gpu;

    /// Never available on this system.
    pub enum Reconstruction {}

    impl Reconstruction {
        pub fn new(gpu: &Gpu) -> Result<Reconstruction, String> {
            Err(gpu.reconstruction.err().unwrap_or(Missing::System).label().into())
        }
        pub fn ready(&mut self, _: [u32; 2], _: ReconstructionQuality) -> bool {
            match *self {}
        }
        pub fn prepare(&mut self, _: &Gpu, _: [u32; 2], _: ReconstructionQuality) -> Result<([u32; 2], bool), String> {
            match *self {}
        }
        pub fn encode(&mut self, _: &Gpu, _: &mut wgpu::CommandEncoder, _: &Inputs) -> Result<wgpu::CommandBuffer, String> {
            match *self {}
        }
    }
}

#[cfg(all(windows, target_arch = "x86_64"))]
pub(crate) use crate::dlss::Reconstruction;
#[cfg(all(target_os = "macos", target_arch = "aarch64"))]
pub(crate) use crate::metalfx::Reconstruction;
#[cfg(not(any(all(windows, target_arch = "x86_64"), all(target_os = "macos", target_arch = "aarch64"))))]
pub(crate) use none::Reconstruction;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_quality_out_of_reach_gives_way_to_the_next_finer_one() {
        use ReconstructionQuality::*;
        assert_eq!(UltraPerformance.within(Able { max_scale: 3.0 }), UltraPerformance);
        assert_eq!(UltraPerformance.within(Able { max_scale: 2.0 }), Performance);
        assert_eq!(Quality.within(Able { max_scale: 2.0 }), Quality);
        assert_eq!(Quality.within(Able { max_scale: 1.0 }), Native);
    }
}
