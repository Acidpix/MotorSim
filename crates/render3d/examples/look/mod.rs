//! Finish of the films: what a lens and a film stock do to a clean picture. Works in linear light.
//!
//! Colours that part towards the edges, a warm halo in the emulsion around the highlights, a wide bloom, the curve and
//! the tints of a print, darker corners and grain. For the eye only.

use image::imageops::FilterType;
use image::{Rgb, RgbImage};

/// Strength of each part.
#[derive(Debug, Clone, Copy)]
pub struct Look {
    /// Shift between green and red (or blue) at the left and right edges, over the half width.
    pub fringe: f32,
    /// Halo in the emulsion.
    pub halation: f32,
    /// Bloom of the lens.
    pub bloom: f32,
    /// Slope of the curve about the middle grey.
    pub contrast: f32,
    /// Cold shadows, warm highlights.
    pub tints: f32,
    pub saturation: f32,
    /// Light lost in the corners.
    pub vignette: f32,
    /// Standard deviation of the grain in the middle tones, 8-bit steps.
    pub grain: f32,
}

type Plane = Vec<[f32; 3]>;

fn linear(c: u8) -> f32 {
    let c = f32::from(c) / 255.0;
    if c <= 0.04045 { c / 12.92 } else { ((c + 0.055) / 1.055).powf(2.4) }
}

fn encoded(c: f32) -> f32 {
    255.0 * if c <= 0.0031308 { 12.92 * c.max(0.0) } else { 1.055 * c.powf(1.0 / 2.4) - 0.055 }
}

fn luminance(c: [f32; 3]) -> f32 {
    0.2126 * c[0] + 0.7152 * c[1] + 0.0722 * c[2]
}

fn smooth(a: f32, b: f32, x: f32) -> f32 {
    let t = ((x - a) / (b - a)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

/// Gaussian blur, by three box blurs in each direction.
fn blur(p: &mut Plane, w: usize, h: usize, sigma: f32) {
    let r = ((sigma * sigma * 4.0 + 1.0).sqrt() * 0.5).round().max(1.0) as usize;
    let mut line = Vec::new();
    let mut pass = |p: &mut Plane, start: usize, step: usize, n: usize| {
        line.clear();
        line.extend((0..n).map(|i| p[start + i * step]));
        let at = |i: isize| line[i.clamp(0, n as isize - 1) as usize];
        let mut sum = [0.0f32; 3];
        for i in -(r as isize)..=r as isize {
            let v = at(i);
            (0..3).for_each(|k| sum[k] += v[k]);
        }
        let scale = 1.0 / (2 * r + 1) as f32;
        for i in 0..n {
            p[start + i * step] = sum.map(|v| v * scale);
            let (a, b) = (at(i as isize + r as isize + 1), at(i as isize - r as isize));
            (0..3).for_each(|k| sum[k] += a[k] - b[k]);
        }
    };
    for _ in 0..3 {
        (0..h).for_each(|y| pass(p, y * w, 1, w));
        (0..w).for_each(|x| pass(p, x, w, h));
    }
}

/// Normal deviates, always the same for a `seed`.
fn deviates(seed: u32, n: usize) -> Vec<f32> {
    let mut s = u64::from(seed).wrapping_mul(0x9E37_79B9_7F4A_7C15) ^ 0xD1B5_4A32_D192_ED03;
    let mut next = || {
        s ^= s << 13;
        s ^= s >> 7;
        s ^= s << 17;
        (s >> 40) as f32 / (1u64 << 24) as f32
    };
    // Sum of uniform numbers: close enough to a normal law, without tails.
    (0..n).map(|_| (next() + next() + next() + next() - 2.0) * 1.732).collect()
}

impl Look {
    /// The finished picture of `size`. `seed`: another grain for each image.
    pub fn apply(&self, picture: &RgbImage, size: [u32; 2], seed: u32) -> RgbImage {
        let small = if picture.dimensions() == (size[0], size[1]) { picture.clone() } else { image::imageops::resize(picture, size[0], size[1], FilterType::Lanczos3) };
        let (w, h) = (size[0] as usize, size[1] as usize);
        let table: Vec<f32> = (0..=255u8).map(linear).collect();
        let source: Plane = small.pixels().map(|p| p.0.map(|c| table[c as usize])).collect();
        let (cx, cy) = (0.5 * (w as f32 - 1.0), 0.5 * (h as f32 - 1.0));
        // Each channel gathers a band of the spectrum, for soft fringes and not three ghosts.
        const BANDS: [[f32; 4]; 3] = [[0.4, 0.75, 1.1, 1.5], [-0.35, -0.1, 0.1, 0.35], [-1.5, -1.1, -0.75, -0.4]];
        let mut out: Plane = Vec::with_capacity(w * h);
        for y in 0..h {
            for x in 0..w {
                let (dx, dy) = (x as f32 - cx, y as f32 - cy);
                out.push(std::array::from_fn(|k| {
                    BANDS[k].iter().map(|b| {
                        let s = 1.0 - self.fringe * b;
                        let (u, v) = ((cx + dx * s).clamp(0.0, w as f32 - 1.001), (cy + dy * s).clamp(0.0, h as f32 - 1.001));
                        let (i, j) = (u as usize, v as usize);
                        let (fx, fy) = (u - i as f32, v - j as f32);
                        let at = |i: usize, j: usize| source[j * w + i][k];
                        (at(i, j) * (1.0 - fx) + at(i + 1, j) * fx) * (1.0 - fy) + (at(i, j + 1) * (1.0 - fx) + at(i + 1, j + 1) * fx) * fy
                    }).sum::<f32>() * 0.25
                }));
            }
        }
        // Light that comes back from the base of the film: red, then orange, around what is bright.
        let mut halo: Plane = out.iter().map(|&c| { let l = smooth(0.25, 1.0, luminance(c).max(0.6 * c[0].max(c[1]))); c.map(|v| v * l) }).collect();
        blur(&mut halo, w, h, 0.0045 * w as f32);
        let mut wide = out.clone();
        blur(&mut wide, w, h, 0.022 * w as f32);
        let grain = |salt: u32| {
            let mut g: Plane = deviates(seed.wrapping_mul(7).wrapping_add(salt), 3 * w * h).chunks_exact(3).map(|c| [c[0], c[1], c[2]]).collect();
            // Clumps a little larger than a pixel.
            let raw = g.clone();
            for y in 0..h {
                for x in 0..w {
                    let at = |x: usize, y: usize| raw[y.min(h - 1) * w + x.min(w - 1)];
                    let (a, b, c, d) = (at(x, y), at(x + 1, y), at(x, y + 1), at(x + 1, y + 1));
                    g[y * w + x] = std::array::from_fn(|k| 1.2 * (0.62 * a[k] + 0.38 * b[k] + 0.38 * c[k] + 0.23 * d[k]));
                }
            }
            g
        };
        let grain = grain(1);
        let corner = cx.hypot(cy);
        let mut done = RgbImage::new(size[0], size[1]);
        for (i, p) in done.pixels_mut().enumerate() {
            let (dx, dy) = ((i % w) as f32 - cx, (i / w) as f32 - cy);
            let mut c = out[i];
            for k in 0..3 {
                c[k] = c[k] * (1.0 - self.bloom) + self.bloom * wide[i][k] + self.halation * [1.0, 0.36, 0.10][k] * halo[i][k];
            }
            let dark = 1.0 - self.vignette * (dx.hypot(dy) / corner).powf(2.4);
            // Curve on the luminance: the hues stay. A shoulder keeps the highlights from clipping.
            let l = (luminance(c) * dark).max(1e-6);
            let bent = 0.18 * (l / 0.18).powf(self.contrast);
            let bent = if bent > 0.5 { 0.5 + 0.5 * (1.0 - (-(bent - 0.5) / 0.5).exp()) } else { bent };
            c = c.map(|v| v * dark * bent / l);
            // The dyes: less colour in the brightest, cold shadows and warm highlights.
            let s = self.saturation * (1.0 - 0.30 * smooth(0.35, 1.0, bent));
            let warm = self.tints * (2.0 * smooth(0.0, 0.45, bent) - 1.0);
            c = std::array::from_fn(|k| (bent + (c[k] - bent) * s) * (1.0 + warm * [0.09, 0.01, -0.11][k]));
            // Grain: strongest in the middle tones, one part common to the three layers.
            let e = c.map(|v| encoded(v).min(255.0));
            let tone = (0.2126 * e[0] + 0.7152 * e[1] + 0.0722 * e[2]) / 255.0;
            let strength = self.grain * (0.30 + 2.8 * (tone * (1.0 - tone)).max(0.0));
            let g = grain[i];
            let common = 0.577 * (g[0] + g[1] + g[2]);
            *p = Rgb(std::array::from_fn(|k| (e[k] + strength * (0.85 * common + 0.45 * g[k])).round().clamp(0.0, 255.0) as u8));
        }
        done
    }
}
