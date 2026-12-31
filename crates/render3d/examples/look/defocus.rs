//! Blur of what is out of the plane of focus, added to a finished render from its depths: the path tracer that the
//! denoiser follows has a pinhole.
//!
//! Every pixel gathers the light of the discs of its neighbours. Those of the parts in front of it make a layer laid
//! over the rest by the share they cover, and a disc never goes over what is in front of it: sharp parts keep their
//! outline. What a part hides is not in the picture, so the blur must stay small.

use image::{Rgb, RgbImage};

/// Largest radius, pixels.
const MOST: f32 = 14.0;

/// `radius`: that of the disc of each pixel, px; `depth`: its distance, m.
pub fn defocus(picture: &RgbImage, depth: &[f32], radius: &[f32]) -> RgbImage {
    let (w, h) = (picture.width() as i32, picture.height() as i32);
    let table: Vec<f32> = (0..256).map(|c| (c as f32 / 255.0).powf(2.2)).collect();
    let light: Vec<[f32; 3]> = picture.pixels().map(|p| p.0.map(|c| table[c as usize])).collect();
    let radius: Vec<f32> = radius.iter().map(|r| r.clamp(0.0, MOST)).collect();
    // The pixels of an outline hold some of the part in front: they go with it.
    let nearest: Vec<usize> = (0..w * h)
        .map(|p| {
            let (x, y) = (p % w, p / w);
            let around = (y - 1).max(0)..=(y + 1).min(h - 1);
            around.flat_map(|j| ((x - 1).max(0)..=(x + 1).min(w - 1)).map(move |i| (j * w + i) as usize)).min_by(|&a, &b| depth[a].total_cmp(&depth[b])).expect("a pixel")
        })
        .collect();
    let radius: Vec<f32> = nearest.iter().map(|&q| radius[q]).collect();
    let depth: Vec<f32> = nearest.iter().map(|&q| depth[q]).collect();
    // Largest disc near each block: most of the picture has little to gather.
    const B: i32 = 16;
    let (bw, bh) = ((w + B - 1) / B, (h + B - 1) / B);
    let mut block = vec![0.0f32; (bw * bh) as usize];
    for y in 0..h {
        for x in 0..w {
            let b = &mut block[(y / B * bw + x / B) as usize];
            *b = b.max(radius[(y * w + x) as usize]);
        }
    }
    let around = |x: i32, y: i32| {
        let mut m = 0.0f32;
        for j in (y / B - 1).max(0)..=(y / B + 1).min(bh - 1) {
            for i in (x / B - 1).max(0)..=(x / B + 1).min(bw - 1) {
                m = m.max(block[(j * bw + i) as usize]);
            }
        }
        m
    };
    let mut out = RgbImage::new(w as u32, h as u32);
    for y in 0..h {
        for x in 0..w {
            let here = (y * w + x) as usize;
            let reach = around(x, y);
            if reach < 0.4 {
                out.put_pixel(x as u32, y as u32, *picture.get_pixel(x as u32, y as u32));
                continue;
            }
            let n = reach.ceil() as i32;
            // Light and coverage of what is in front of the pixel, then of its own part and of what is behind.
            let mut layers = [([0.0f32; 3], 0.0f32); 2];
            for j in (y - n).max(0)..=(y + n).min(h - 1) {
                for i in (x - n).max(0)..=(x + n).min(w - 1) {
                    let q = (j * w + i) as usize;
                    let behind = depth[q] > depth[here] + 0.002;
                    let r = if behind { radius[here] } else { radius[q] }.max(0.5);
                    let d = (((i - x).pow(2) + (j - y).pow(2)) as f32).sqrt();
                    let k = (r + 0.5 - d).clamp(0.0, 1.0) / (std::f32::consts::PI * (r * r + 1.0 / 12.0));
                    if k > 0.0 {
                        let (sum, total) = &mut layers[usize::from(depth[q] >= depth[here] - 0.002)];
                        (0..3).for_each(|c| sum[c] += k * light[q][c]);
                        *total += k;
                    }
                }
            }
            let [(front, cover), (rest, total)] = layers;
            let share = cover.min(1.0);
            let mix = |c: usize| share * front[c] / cover.max(1e-9) + (1.0 - share) * rest[c] / total.max(1e-9);
            out.put_pixel(x as u32, y as u32, Rgb([0, 1, 2].map(|c| (255.0 * mix(c).powf(1.0 / 2.2)).round() as u8)));
        }
    }
    out
}
