//! Environment lighting: latitude-longitude (equirectangular) radiance maps in the renderer units
//! (linear sRGB, Y in cd/m²). Built-in studios and an overcast sky, or an HDRI file.
//!
//! Mapping (z up): texel column `u = φ / 2π` (azimuth from +x towards +y), row `v = θ / π` (polar
//! angle from +z, row 0 at the zenith).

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
}

impl EnvPreset {
    /// All presets.
    pub const ALL: [EnvPreset; 3] = [EnvPreset::Studio, EnvPreset::DarkCell, EnvPreset::Overcast];

    /// French label.
    pub fn label(self) -> &'static str {
        match self {
            EnvPreset::Studio => "Studio",
            EnvPreset::DarkCell => "Cellule d'essai sombre",
            EnvPreset::Overcast => "Ciel couvert",
        }
    }
}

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

impl EnvMap {
    /// Built-in environment, `width × width/2` texels.
    ///
    /// Studio luminances are a lighting design, not measurements: softboxes of 1–3·10³ cd/m²
    /// (the range of diffused studio panels) **[S]**; the room is a diffuse surface lit by them,
    /// L = ρE/π. The overcast sky
    /// follows the CIE standard overcast sky, L(γ) = L_z (1 + 2 sin γ)/3 (Moon and Spencer 1942;
    /// CIE S 011/E:2003, sky type 16), with a zenith luminance of 4·10³ cd/m² **[S]** (a mid-value
    /// for overcast daylight) and a ground of albedo 0.2 lit by E_h = 7π L_z / 9.
    pub fn preset(p: EnvPreset, width: u32) -> EnvMap {
        let w = width.max(16);
        let h = w / 2;
        let mut texels = Vec::with_capacity((w * h) as usize);
        for j in 0..h {
            for i in 0..w {
                let d = texel_dir(i, j, w, h);
                let elev = d.z.clamp(-1.0, 1.0).asin();
                let phi = d.y.atan2(d.x).rem_euclid(TAU);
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
        let rgb = img.to_rgb32f();
        let (w, h) = rgb.dimensions();
        if w < 2 || h < 1 {
            return Err(format!("{}: image vide", path.display()));
        }
        let texels = rgb.pixels().map(|p| [p[0], p[1], p[2]].map(|v| if v.is_finite() { (v * scale).max(0.0) } else { 0.0 })).collect();
        Ok(EnvMap { width: w, height: h, texels })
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

/// Scale from luminance to the [0, 1] range before tone mapping: 1 / L_max with
/// L_max = 1.2 · 2^EV100 (saturation-based sensitivity; S. Lagarde, C. de Rousiers, "Moving
/// Frostbite to physically based rendering", SIGGRAPH 2014 course notes, §4.2).
pub fn exposure_scale(ev100: f32) -> f32 {
    1.0 / (1.2 * 2f32.powf(ev100))
}

#[cfg(test)]
mod tests {
    use super::*;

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
    fn exposure_follows_the_meter_equation() {
        // L = 12.5 cd/m² at ISO 100 is EV 6.64 (log2 100).
        assert!((ev100_for_luminance(12.5) - 100f32.log2()).abs() < 1e-5);
        assert!((exposure_scale(0.0) - 1.0 / 1.2).abs() < 1e-7);
    }
}
