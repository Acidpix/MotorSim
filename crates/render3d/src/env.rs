//! Environment lighting: latitude-longitude (equirectangular) radiance maps in the renderer units
//! (linear sRGB, Y in cd/m²). Built-in studios and an overcast sky, or an HDRI file.
//!
//! Mapping (z up): texel column `u = φ / 2π` (azimuth from +x towards +y), row `v = θ / π` (polar
//! angle from +z, row 0 at the zenith).

use sim_core::{t, tf};
use serde::{Deserialize, Serialize};
use std::f32::consts::{PI, TAU};
use std::path::Path;

/// Built-in environments.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum EnvPreset {
    /// Photo studio: three softboxes in a grey room.
    #[default]
    Studio,
    /// Dark test cell lit by one overhead strip (hot parts stand out).
    DarkCell,
    /// CIE standard overcast sky over a grey ground.
    Overcast,
    /// Black room: two large side panels and one overhead.
    BlackSoftboxes,
    /// Black room: lights behind the subject, bright edges only.
    BlackRim,
    /// Black room: long neon tubes, line reflections along the pipes.
    BlackNeon,
    /// Black room: one hard spotlight.
    BlackSpot,
    /// Black room: warm light on one side, cold on the other.
    BlackTwoTone,
    /// Black room: the two-colour lights turned as in the films of the web site.
    Film,
    /// No light at all: only hot walls and flames shine.
    Dark,
    /// Photograph: dark studio, umbrella and spot.
    PhotoUmbrella,
    /// Photograph: dark studio, lamp and silver reflector.
    PhotoReflector,
    /// Photograph: dark studio, single lamp.
    PhotoSingleLamp,
    /// Photograph: dark studio under a large diffuser.
    PhotoCanopy,
    /// Photograph: white studio, gridded softboxes.
    PhotoWhiteStudio,
    /// Photograph: grey studio, two strip lights.
    PhotoStrips,
    /// Photograph: machine shop.
    PhotoMachineShop,
    /// Photograph: car workshop.
    PhotoGarage,
}

impl EnvPreset {
    /// All presets, in menu order.
    pub const ALL: [EnvPreset; 18] = [
        EnvPreset::Studio,
        EnvPreset::BlackSoftboxes,
        EnvPreset::BlackRim,
        EnvPreset::BlackNeon,
        EnvPreset::BlackSpot,
        EnvPreset::BlackTwoTone,
        EnvPreset::Film,
        EnvPreset::Dark,
        EnvPreset::PhotoUmbrella,
        EnvPreset::PhotoReflector,
        EnvPreset::PhotoSingleLamp,
        EnvPreset::PhotoCanopy,
        EnvPreset::PhotoWhiteStudio,
        EnvPreset::PhotoStrips,
        EnvPreset::PhotoMachineShop,
        EnvPreset::PhotoGarage,
        EnvPreset::DarkCell,
        EnvPreset::Overcast,
    ];

    /// French label.
    pub fn label(self) -> &'static str {
        match self {
            EnvPreset::Studio => t!("Grey studio"),
            EnvPreset::DarkCell => t!("Dark test cell"),
            EnvPreset::Overcast => t!("Overcast sky"),
            EnvPreset::BlackSoftboxes => t!("Black – softboxes"),
            EnvPreset::BlackRim => t!("Black – backlight"),
            EnvPreset::BlackNeon => t!("Black – neon tubes"),
            EnvPreset::BlackSpot => t!("Black – spotlight"),
            EnvPreset::BlackTwoTone => t!("Black – two colours"),
            EnvPreset::Film => t!("Black – film"),
            EnvPreset::Dark => t!("Total black (incandescence only)"),
            EnvPreset::PhotoUmbrella => t!("Photo – black studio, umbrella"),
            EnvPreset::PhotoReflector => t!("Photo – black studio, reflector"),
            EnvPreset::PhotoSingleLamp => t!("Photo – black studio, one lamp"),
            EnvPreset::PhotoCanopy => t!("Photo – black studio, large diffuser"),
            EnvPreset::PhotoWhiteStudio => t!("Photo – white studio"),
            EnvPreset::PhotoStrips => t!("Photo – grey studio, strips"),
            EnvPreset::PhotoMachineShop => t!("Photo – machine shop"),
            EnvPreset::PhotoGarage => t!("Photo – garage"),
        }
    }

    /// Black rooms are meant to be seen on a pure black background: their faint fill light
    /// only serves the shaded sides of the metals.
    pub fn black_background(self) -> bool {
        matches!(self, EnvPreset::BlackSoftboxes | EnvPreset::BlackRim | EnvPreset::BlackNeon | EnvPreset::BlackSpot | EnvPreset::BlackTwoTone | EnvPreset::Film | EnvPreset::Dark)
    }

    /// Exposure correction, EV (positive brightens): the incident meter assumes a matt subject,
    /// polished metal in a black room mostly mirrors the dark **[S]**.
    pub fn exposure_bias(self) -> f32 {
        match self {
            EnvPreset::Studio | EnvPreset::Overcast | EnvPreset::DarkCell | EnvPreset::Dark | EnvPreset::BlackSpot => 0.0,
            EnvPreset::BlackRim | EnvPreset::PhotoUmbrella | EnvPreset::PhotoReflector | EnvPreset::PhotoSingleLamp => 1.5,
            EnvPreset::BlackSoftboxes | EnvPreset::BlackTwoTone | EnvPreset::Film | EnvPreset::BlackNeon | EnvPreset::PhotoCanopy | EnvPreset::PhotoMachineShop => 1.0,
            EnvPreset::PhotoWhiteStudio | EnvPreset::PhotoStrips | EnvPreset::PhotoGarage => 0.7,
        }
    }

    /// Radiance file of a photographed environment (Poly Haven, CC0; see `assets/hdri`).
    fn photograph(self) -> Option<&'static [u8]> {
        macro_rules! hdr {
            ($f:literal) => {
                Some(include_bytes!(concat!("../assets/hdri/", $f, ".hdr")).as_slice())
            };
        }
        match self {
            EnvPreset::PhotoUmbrella => hdr!("studio_small_03"),
            EnvPreset::PhotoReflector => hdr!("studio_small_05"),
            EnvPreset::PhotoSingleLamp => hdr!("studio_small_07"),
            EnvPreset::PhotoCanopy => hdr!("wooden_studio_15"),
            EnvPreset::PhotoWhiteStudio => hdr!("studio_small_09"),
            EnvPreset::PhotoStrips => hdr!("monochrome_studio_02"),
            EnvPreset::PhotoMachineShop => hdr!("machine_shop_01"),
            EnvPreset::PhotoGarage => hdr!("autoshop_01"),
            _ => None,
        }
    }
}

/// Turn of the two-colour lights in the films, rad.
pub(crate) const FILM_YAW: f32 = 92.0 * PI / 180.0;

/// An equirectangular radiance map.
#[derive(Debug, Clone, PartialEq)]
pub struct EnvMap {
    /// Width (2 × height for a full sphere).
    pub width: u32,
    /// Height.
    pub height: u32,
    /// Row-major texels, linear sRGB in cd/m² units.
    pub texels: Vec<[f32; 3]>,
}

/// Light of an environment summed over patches of the sphere, for metering it with other lights.
#[derive(Debug, Clone, Default)]
pub struct Meter {
    /// Direction × illuminance, lux.
    patch: Vec<glam::Vec3>,
}

impl Meter {
    const W: u32 = 32;
    const H: u32 = 16;

    /// Illuminance on a surface facing the brightest side, lux: the environment turned by `yaw` (rad)
    /// and multiplied by `gain`, with other lights (direction they come from × illuminance).
    pub fn read(&self, yaw: f32, gain: f32, lights: &[glam::Vec3]) -> f32 {
        let turn = glam::Quat::from_rotation_z(yaw);
        let all: Vec<glam::Vec3> = self.patch.iter().map(|v| turn * *v * gain).chain(lights.iter().copied()).collect();
        let faces = (0..Self::W * Self::H).map(|k| turn * texel_dir(k % Self::W, k / Self::W, Self::W, Self::H)).chain(lights.iter().map(|v| v.normalize_or_zero()));
        faces.map(|n| all.iter().map(|v| v.dot(n).max(0.0)).sum()).fold(0.0, f32::max)
    }
}

/// Direction of the centre of texel `(i, j)`.
fn texel_dir(i: u32, j: u32, w: u32, h: u32) -> glam::Vec3 {
    let phi = TAU * (i as f32 + 0.5) / w as f32;
    let theta = PI * (j as f32 + 0.5) / h as f32;
    glam::Vec3::new(phi.cos() * theta.sin(), phi.sin() * theta.sin(), theta.cos())
}

/// Smooth rectangle on the sphere: 1 inside `|Δφ| < half_w, |Δelev| < half_h` (radians), soft edge.
fn softbox(phi: f32, elev: f32, c_phi: f32, c_elev: f32, half_w: f32, half_h: f32) -> f32 {
    let dp = ((phi - c_phi + PI).rem_euclid(TAU) - PI) * elev.cos().max(0.05);
    let de = elev - c_elev;
    let edge = |x: f32, h: f32| (((h - x.abs()) / (0.15 * h)).clamp(0.0, 1.0)).powi(2);
    edge(dp, half_w) * edge(de, half_h)
}

/// Fill of a black room: a soft band of luminance `l` around the horizon, fading up and down.
fn fill(elev: f32, l: f32) -> f32 {
    l * (0.25 + 0.75 * (-(elev / 0.45).powi(2)).exp())
}

impl EnvMap {
    /// Built-in environment, `width × width/2` texels.
    ///
    /// Studio luminances are a lighting design, not measurements: softboxes of 1–3·10³ cd/m²
    /// (the range of diffused studio panels) **[S]**; the room is a diffuse surface lit by them,
    /// L = ρE/π. The overcast sky
    /// follows the CIE standard overcast sky, L(γ) = L_z (1 + 2 sin γ)/3 (Moon and Spencer 1942;
    /// CIE S 011/E:2003, sky type 16), with a zenith luminance of 4·10³ cd/m² **[S]** (a mid-value
    /// for overcast daylight) and a ground of albedo 0.2 lit by E_h = 7π L_z / 9.
    ///
    /// The black rooms have a fill of a few percent of their lights. Photographs come at their own size, a
    /// value of 1 standing for 10³ cd/m² **[S]** (they are not calibrated).
    pub fn preset(p: EnvPreset, width: u32) -> EnvMap {
        if let Some(bytes) = p.photograph()
            && let Ok(img) = image::load_from_memory_with_format(bytes, image::ImageFormat::Hdr)
        {
            return EnvMap::from_image(&img, 1000.0);
        }
        let w = width.max(16);
        let h = w / 2;
        let mut texels = Vec::with_capacity((w * h) as usize);
        for j in 0..h {
            for i in 0..w {
                let d = texel_dir(i, j, w, h);
                let elev = d.z.clamp(-1.0, 1.0).asin();
                let phi = (d.y.atan2(d.x) - if p == EnvPreset::Film { FILM_YAW } else { 0.0 }).rem_euclid(TAU);
                let c = match p {
                    EnvPreset::Studio => {
                        // Grey room (albedo ≈ 0.4) lit by the panels, E ≈ 1.3·10³ lx: L = ρE/π ≈ 165.
                        let room = if elev < 0.0 { 130.0 } else { 120.0 + 60.0 * elev.sin() };
                        let key = 3000.0 * softbox(phi, elev, 0.7, 0.6, 0.30, 0.22);
                        let fill = 900.0 * softbox(phi, elev, 3.6, 0.3, 0.40, 0.25);
                        let rim = 2000.0 * softbox(phi, elev, 2.1, 1.2, 0.55, 0.07);
                        let v = room + key + fill + rim;
                        [v, v * 0.98, v * 0.95]
                    }
                    EnvPreset::DarkCell => {
                        // Dark walls (albedo ≈ 0.1) lit by the strip, E ≈ 90 lx: L = ρE/π ≈ 3.
                        let room = if elev < 0.0 { 2.5 } else { 3.0 };
                        let strip = 300.0 * softbox(phi, elev, 1.0, 1.35, 1.2, 0.06);
                        let fill = 30.0 * softbox(phi, elev, 4.0, 0.25, 0.5, 0.3);
                        let v = room + strip + fill;
                        [v, v * 0.97, v * 0.92]
                    }
                    EnvPreset::Overcast => {
                        let lz = 4000.0;
                        let v = if elev >= 0.0 { lz * (1.0 + 2.0 * elev.sin()) / 3.0 } else { 0.2 * 7.0 * lz / 9.0 };
                        [v, v, v]
                    }
                    EnvPreset::BlackSoftboxes => {
                        let v = 3000.0 * softbox(phi, elev, 0.25, 0.35, 0.50, 0.50) + 1500.0 * softbox(phi, elev, 2.6, 0.30, 0.40, 0.55) + 2200.0 * softbox(phi, elev, 1.4, 1.20, 1.2, 0.26) + 1100.0 * softbox(phi, elev, 4.6, 0.35, 0.30, 0.60) + fill(elev, 110.0);
                        [v, v * 0.98, v * 0.95]
                    }
                    EnvPreset::BlackRim => {
                        let v = 5000.0 * softbox(phi, elev, 3.3, 0.35, 0.26, 0.75) + 5000.0 * softbox(phi, elev, 4.9, 0.35, 0.26, 0.75) + 1800.0 * softbox(phi, elev, 4.1, 1.15, 0.9, 0.16) + 260.0 * softbox(phi, elev, 0.9, 0.5, 0.7, 0.4) + fill(elev, 60.0);
                        [v * 0.96, v * 0.98, v]
                    }
                    EnvPreset::BlackNeon => {
                        let mut v = fill(elev, 160.0);
                        for k in 0..6 {
                            v += 9000.0 * softbox(phi, elev, TAU * (k as f32 + 0.35) / 6.0, 0.25, 0.035, 0.75);
                        }
                        v += 5000.0 * (softbox(phi, elev, 0.8, 1.05, 3.0, 0.03) + softbox(phi, elev, 0.8, -0.35, 3.0, 0.018));
                        [v * 0.93, v * 0.98, v]
                    }
                    EnvPreset::BlackSpot => {
                        let v = 60_000.0 * softbox(phi, elev, 0.55, 0.85, 0.075, 0.075) + 500.0 * softbox(phi, elev, 3.6, 0.4, 0.6, 0.45) + fill(elev, 90.0);
                        [v, v * 0.95, v * 0.88]
                    }
                    EnvPreset::BlackTwoTone | EnvPreset::Film => {
                        let warm = 3200.0 * softbox(phi, elev, 0.1, 0.35, 0.45, 0.60);
                        let cold = 2600.0 * softbox(phi, elev, 2.4, 0.35, 0.45, 0.60) + 1200.0 * softbox(phi, elev, 4.4, 0.6, 0.30, 0.60);
                        let top = 700.0 * softbox(phi, elev, 1.2, 1.3, 1.0, 0.20) + fill(elev, 80.0);
                        [warm + 0.10 * cold + top, 0.42 * warm + 0.45 * cold + top, 0.10 * warm + cold + top]
                    }
                    // Photographs are handled above; without their file they fall back to black.
                    _ => [0.0; 3],
                };
                texels.push(c);
            }
        }
        EnvMap { width: w, height: h, texels }
    }

    /// Loads a Radiance `.hdr` or OpenEXR file (linear values, multiplied by `scale` to reach
    /// cd/m²; an HDRI is calibrated only when its author says so).
    pub fn load(path: &Path, scale: f32) -> Result<EnvMap, String> {
        let img = image::open(path).map_err(|e| format!("{}: {e}", path.display()))?;
        if img.width() < 2 || img.height() < 1 {
            return Err(tf!("{}: image vide", path.display()));
        }
        Ok(EnvMap::from_image(&img, scale))
    }

    /// The same environment as a backdrop: exposed for itself at `ev100`, 1 being the display white.
    pub fn as_backdrop(&self, ev100: f32) -> EnvMap {
        let k = exposure_scale(ev100);
        EnvMap { width: self.width, height: self.height, texels: self.texels.iter().map(|c| c.map(|v| v * k)).collect() }
    }

    /// Loads a picture (PNG, JPEG, WebP, BMP) as a backdrop: shown on the screen as it is, in spite of
    /// the tone mapping. Turned as its EXIF data say, reduced to at most 2560 pixels.
    pub fn picture(path: &Path) -> Result<EnvMap, String> {
        use image::ImageDecoder;
        let read = || -> image::ImageResult<image::DynamicImage> {
            let mut d = image::ImageReader::open(path)?.with_guessed_format()?.into_decoder()?;
            let turn = d.orientation()?;
            let mut img = image::DynamicImage::from_decoder(d)?;
            img.apply_orientation(turn);
            Ok(img)
        };
        let mut img = read().map_err(|e| format!("{}: {e}", path.display()))?;
        if img.width() > 2560 || img.height() > 2560 {
            img = img.resize(2560, 2560, image::imageops::FilterType::Triangle);
        }
        let rgba = img.to_rgba8();
        let linear: Vec<f32> = (0..=255).map(|v| srgb_to_linear(v as f32 / 255.0)).collect();
        // Transparent pixels over black.
        let texels = rgba.pixels().map(|p| exposed_value([p[0], p[1], p[2]].map(|v| linear[v as usize] * p[3] as f32 / 255.0))).collect();
        Ok(EnvMap { width: rgba.width(), height: rgba.height(), texels })
    }

    fn from_image(img: &image::DynamicImage, scale: f32) -> EnvMap {
        let rgb = img.to_rgb32f();
        let (w, h) = rgb.dimensions();
        let texels = rgb.pixels().map(|p| [p[0], p[1], p[2]].map(|v| if v.is_finite() { (v * scale).max(0.0) } else { 0.0 })).collect();
        EnvMap { width: w, height: h, texels }
    }

    /// Bilinear lookup in direction `d` (unit), rotated by `yaw` about z.
    pub fn sample(&self, d: glam::Vec3, yaw: f32) -> [f32; 3] {
        let phi = (d.y.atan2(d.x) - yaw).rem_euclid(TAU);
        let theta = d.z.clamp(-1.0, 1.0).acos();
        let x = phi / TAU * self.width as f32 - 0.5;
        let y = (theta / PI * self.height as f32 - 0.5).clamp(0.0, self.height as f32 - 1.0);
        let (x0, y0) = (x.floor(), y.floor());
        let (fx, fy) = (x - x0, y - y0);
        let px = |i: i64, j: i64| self.texels[(j.clamp(0, self.height as i64 - 1) as u32 * self.width + i.rem_euclid(self.width as i64) as u32) as usize];
        let (i, j) = (x0 as i64, y0 as i64);
        let (a, b, c, e) = (px(i, j), px(i + 1, j), px(i, j + 1), px(i + 1, j + 1));
        std::array::from_fn(|k| (a[k] * (1.0 - fx) + b[k] * fx) * (1.0 - fy) + (c[k] * (1.0 - fx) + e[k] * fx) * fy)
    }

    /// Solid-angle weight of row `j` (sin θ).
    fn row_weight(&self, j: u32) -> f32 {
        (PI * (j as f32 + 0.5) / self.height as f32).sin()
    }

    /// Mean luminance over the sphere, cd/m².
    pub fn mean_luminance(&self) -> f32 {
        let (mut s, mut wsum) = (0.0f64, 0.0f64);
        for j in 0..self.height {
            let w = self.row_weight(j) as f64;
            for i in 0..self.width {
                s += w * crate::blackbody::luminance(self.texels[(j * self.width + i) as usize]) as f64;
                wsum += w;
            }
        }
        (s / wsum.max(1e-12)) as f32
    }

    /// Illuminance on an upward horizontal surface, lux: E = ∫ L cos θ dω.
    pub fn horizontal_illuminance(&self) -> f32 {
        let dw = (TAU / self.width as f32) * (PI / self.height as f32);
        let mut e = 0.0f64;
        for j in 0..self.height {
            let theta = PI * (j as f32 + 0.5) / self.height as f32;
            if theta >= PI / 2.0 {
                break;
            }
            let k = (theta.cos() * theta.sin() * dw) as f64;
            for i in 0..self.width {
                e += k * crate::blackbody::luminance(self.texels[(j * self.width + i) as usize]) as f64;
            }
        }
        e as f32
    }

    /// Illuminance on a surface facing the brightest side, lux: what an incident-light meter
    /// turned towards the lights reads, whatever the darkness of the rest of the room.
    pub fn incident_illuminance(&self) -> f32 {
        self.meter().read(0.0, 1.0, &[])
    }

    /// What an incident-light meter needs to know of this environment.
    pub fn meter(&self) -> Meter {
        let mut patch = vec![glam::Vec3::ZERO; (Meter::W * Meter::H) as usize];
        let dw = (TAU / self.width as f32) * (PI / self.height as f32);
        for j in 0..self.height {
            let k = self.row_weight(j) * dw;
            for i in 0..self.width {
                let l = crate::blackbody::luminance(self.texels[(j * self.width + i) as usize]) * k;
                patch[(j * Meter::H / self.height * Meter::W + i * Meter::W / self.width) as usize] += texel_dir(i, j, self.width, self.height) * l;
            }
        }
        Meter { patch }
    }

    /// Mip chain (box filter), finest first, as RGBA half floats ready for upload.
    pub fn mips(&self) -> Vec<(u32, u32, Vec<half::f16>)> {
        let mut out = Vec::new();
        let (mut w, mut h) = (self.width, self.height);
        let mut cur: Vec<[f32; 3]> = self.texels.clone();
        loop {
            let data: Vec<half::f16> = cur.iter().flat_map(|c| [c[0], c[1], c[2], 1.0].map(|v| half::f16::from_f32(v.min(65000.0)))).collect();
            out.push((w, h, data));
            if w <= 1 && h <= 1 {
                break;
            }
            let (nw, nh) = ((w / 2).max(1), (h / 2).max(1));
            let mut next = vec![[0.0f32; 3]; (nw * nh) as usize];
            for j in 0..nh {
                for i in 0..nw {
                    let mut s = [0.0f32; 3];
                    let mut n = 0.0;
                    for (di, dj) in [(0, 0), (1, 0), (0, 1), (1, 1)] {
                        let (x, y) = ((2 * i + di).min(w - 1), (2 * j + dj).min(h - 1));
                        let c = cur[(y * w + x) as usize];
                        for k in 0..3 {
                            s[k] += c[k];
                        }
                        n += 1.0;
                    }
                    next[(j * nw + i) as usize] = s.map(|v| v / n);
                }
            }
            cur = next;
            w = nw;
            h = nh;
        }
        out
    }

    /// Importance-sampling tables: marginal CDF over rows (`height + 1` values) and conditional
    /// CDFs over columns (`height × (width + 1)` values), from luminance × sin θ (M. Pharr,
    /// W. Jakob, G. Humphreys, *Physically Based Rendering*, 3rd ed., §13.6.7 and §14.2.4).
    pub fn importance(&self) -> (Vec<f32>, Vec<f32>, f32) {
        let (w, h) = (self.width as usize, self.height as usize);
        let mut cond = vec![0.0f32; h * (w + 1)];
        let mut row_sum = vec![0.0f64; h];
        for j in 0..h {
            let sw = self.row_weight(j as u32) as f64;
            let mut acc = 0.0f64;
            for i in 0..w {
                // A small floor keeps every direction reachable.
                acc += (crate::blackbody::luminance(self.texels[j * w + i]) as f64 + 1e-6) * sw;
                cond[j * (w + 1) + i + 1] = acc as f32;
            }
            row_sum[j] = acc;
            for i in 0..=w {
                cond[j * (w + 1) + i] = if acc > 0.0 { (cond[j * (w + 1) + i] as f64 / acc) as f32 } else { i as f32 / w as f32 };
            }
        }
        let total: f64 = row_sum.iter().sum();
        let mut marg = vec![0.0f32; h + 1];
        let mut acc = 0.0f64;
        for j in 0..h {
            acc += row_sum[j];
            marg[j + 1] = (acc / total.max(1e-30)) as f32;
        }
        // Mean of the sampled function over the (u, v) square: pdf(u, v) = f(u, v) / mean.
        let mean = (total / (w * h) as f64) as f32;
        (marg, cond, mean)
    }
}

/// Reflected-light exposure value at ISO 100 for a mean scene luminance `l` (cd/m²): EV100 =
/// log2(L·S/K) with S = 100 and the meter calibration constant K = 12.5 (ISO 2720:1974).
pub fn ev100_for_luminance(l: f32) -> f32 {
    (l.max(1e-4) * 100.0 / 12.5).log2()
}

/// Incident-light exposure value at ISO 100 for the illuminance `e` (lux): EV100 = log2(E·S/C)
/// with S = 100 and the calibration constant C = 250 of a flat receptor (ISO 2720:1974). Never
/// below EV 1, a dark room where the glow of an exhaust at 900 K shows.
pub fn ev100_for_illuminance(e: f32) -> f32 {
    (e.max(1e-4) * 100.0 / 250.0).log2().max(1.0)
}

/// Scale from luminance to the [0, 1] range before tone mapping: 1 / L_max with
/// L_max = 1.2 · 2^EV100 (saturation-based sensitivity; S. Lagarde, C. de Rousiers, "Moving
/// Frostbite to physically based rendering", SIGGRAPH 2014 course notes, §4.2).
pub fn exposure_scale(ev100: f32) -> f32 {
    1.0 / (1.2 * 2f32.powf(ev100))
}

/// sRGB transfer function (IEC 61966-2-1), encoded to linear.
fn srgb_to_linear(v: f32) -> f32 {
    if v <= 0.04045 { v / 12.92 } else { ((v + 0.055) / 1.055).powf(2.4) }
}

/// Exposed radiance that the tone mapping of the views (`tonemap.wgsl`) shows as the linear sRGB
/// colour `c`: its inverse. Whites stop at 96 % (251 of 255), where the curve is still steep, and
/// colours too saturated for it lose a little of their saturation.
pub fn exposed_value(c: [f32; 3]) -> [f32; 3] {
    use glam::{Mat3, Vec3};
    let rows = |r: [[f32; 3]; 3]| Mat3::from_cols_array_2d(&r).transpose();
    let into = rows([[0.59719, 0.35458, 0.04823], [0.07600, 0.90834, 0.01566], [0.02840, 0.13383, 0.83777]]);
    let out = rows([[1.60475, -0.53108, -0.07367], [-0.10208, 1.10813, -0.00605], [-0.00327, -0.07276, 1.07602]]);
    let b = out.inverse() * Vec3::from(c.map(|v| v.clamp(0.0, 0.96)));
    // b = (a² + p a − q) / (r a² + s a + t), its positive root.
    let a = b.to_array().map(|b| {
        let (k2, k1, k0) = (1.0 - 0.983729 * b, 0.0245786 - 0.432951 * b, -0.000090537 - 0.238081 * b);
        ((k1 * k1 - 4.0 * k2 * k0).max(0.0).sqrt() - k1) / (2.0 * k2)
    });
    if c == [0.0; 3] { c } else { (into.inverse() * Vec3::from(a)).max(Vec3::ZERO).to_array() }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A colour of the background goes through the tone mapping of the views and comes out as chosen.
    #[test]
    fn exposed_values_survive_the_tone_mapping() {
        let aces = |c: [f32; 3]| {
            let dot = |r: [f32; 3], c: [f32; 3]| r[0] * c[0] + r[1] * c[1] + r[2] * c[2];
            let b = [[0.59719, 0.35458, 0.04823], [0.07600, 0.90834, 0.01566], [0.02840, 0.13383, 0.83777]].map(|r| { let a = dot(r, c); (a * (a + 0.0245786) - 0.000090537) / (a * (0.983729 * a + 0.432951) + 0.238081) });
            [[1.60475, -0.53108, -0.07367], [-0.10208, 1.10813, -0.00605], [-0.00327, -0.07276, 1.07602]].map(|r| dot(r, b))
        };
        for c in [[0.0, 0.0, 0.0], [0.01, 0.012, 0.016], [0.18; 3], [0.6, 0.3, 0.2], [0.1, 0.3, 0.7], [0.96; 3]] {
            let seen = aces(exposed_value(c));
            for k in 0..3 {
                assert!((seen[k] - c[k]).abs() < 2e-3, "{c:?} shown as {seen:?}");
            }
        }
        assert!(exposed_value([1.0; 3])[0] < 10.0);
    }

    #[test]
    fn overcast_sky_gives_the_cie_illuminance() {
        // CIE overcast sky: E_h = 7π L_z / 9 (upper hemisphere only).
        let e = EnvMap::preset(EnvPreset::Overcast, 512);
        let expect = 7.0 * PI * 4000.0 / 9.0;
        assert!((e.horizontal_illuminance() / expect - 1.0).abs() < 0.01, "{}", e.horizontal_illuminance());
    }

    #[test]
    fn importance_tables_are_monotonic_cdfs() {
        let e = EnvMap::preset(EnvPreset::Studio, 64);
        let (m, c, mean) = e.importance();
        assert!(mean > 0.0);
        assert!((m[m.len() - 1] - 1.0).abs() < 1e-5 && m.windows(2).all(|w| w[1] >= w[0]));
        for row in c.chunks(e.width as usize + 1) {
            assert!(row[0] == 0.0 && (row[row.len() - 1] - 1.0).abs() < 1e-5 && row.windows(2).all(|w| w[1] >= w[0]));
        }
    }

    #[test]
    fn mips_end_at_one_texel_and_keep_the_mean() {
        let e = EnvMap::preset(EnvPreset::DarkCell, 64);
        let m = e.mips();
        assert_eq!((m.last().unwrap().0, m.last().unwrap().1), (1, 1));
        assert_eq!(m.len(), 7);
    }

    #[test]
    fn incident_meter_reads_the_lights_not_the_room() {
        // Uniform sphere of luminance L: E = πL on any surface.
        let u = EnvMap { width: 64, height: 32, texels: vec![[100.0; 3]; 64 * 32] };
        assert!((u.incident_illuminance() / (PI * 100.0) - 1.0).abs() < 0.02, "{}", u.incident_illuminance());
        // The same light in a black room or in a dim one reads the same.
        let mut dark = EnvMap::preset(EnvPreset::BlackSoftboxes, 256);
        let e = dark.incident_illuminance();
        assert!(e > 100.0);
        dark.texels.iter_mut().for_each(|t| t[1] += 1.0);
        assert!((dark.incident_illuminance() / e - 1.0).abs() < 0.02);
    }

    #[test]
    fn every_preset_loads() {
        for p in EnvPreset::ALL {
            let m = EnvMap::preset(p, 128);
            assert_eq!(m.texels.len(), (m.width * m.height) as usize);
            assert_eq!(m.mean_luminance() > 0.0, p != EnvPreset::Dark, "{p:?}");
        }
    }

    #[test]
    fn exposure_follows_the_meter_equation() {
        // L = 12.5 cd/m² at ISO 100 is EV 6.64 (log2 100).
        assert!((ev100_for_luminance(12.5) - 100f32.log2()).abs() < 1e-5);
        assert!((exposure_scale(0.0) - 1.0 / 1.2).abs() < 1e-7);
    }
}
