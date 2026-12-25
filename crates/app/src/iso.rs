//! Isometric drawings of the engines for the library (architecture §33.9): the 3D model of the simulation, seen
//! in true isometric projection, as an x-ray blueprint. Housings are clear, with their outline; the parts inside
//! are shaded. Drawn once per engine on the CPU, away from the interface; the result holds ink densities only, so
//! the colours stay those of the theme.

use std::hash::{DefaultHasher, Hash, Hasher};
use std::path::Path;

use render3d::glam::{Mat3, Mat4, Vec3};
use render3d::scene::{EngineScene, SceneOptions, Section, flags};
use render3d::{Look, Palette, Visible};
use sim_core::engine::{Engine, EngineConfig};

/// Sizes of a drawing, px, each with its samples per pixel side. Every size has lines of its own, about a pixel
/// wide: a large drawing shrunk would lose them.
pub const SIZES: [([usize; 2], usize); 4] = [([120, 75], 4), ([240, 150], 3), ([480, 300], 3), ([960, 600], 2)];

/// Ink density of every pixel (0 paper, 255 full), row by row, for each of [`SIZES`].
pub struct Drawing(pub [Vec<u8>; SIZES.len()]);

/// Version of the drawings kept on disk: to raise when they change.
const VERSION: u32 = 1;

impl Drawing {
    /// All sizes one below the other in a grey image.
    fn save(&self, path: &Path) -> Option<()> {
        let w = SIZES[SIZES.len() - 1].0[0];
        let mut sheet = Vec::new();
        for (ink, (size, _)) in self.0.iter().zip(SIZES) {
            for row in ink.chunks_exact(size[0]) {
                sheet.extend_from_slice(row);
                sheet.resize(sheet.len() + w - size[0], 0);
            }
        }
        image::save_buffer(path, &sheet, w as u32, (sheet.len() / w) as u32, image::ExtendedColorType::L8).ok()
    }

    fn load(path: &Path) -> Option<Drawing> {
        let sheet = image::open(path).ok()?.into_luma8();
        let w = SIZES[SIZES.len() - 1].0[0];
        let rows: usize = SIZES.iter().map(|s| s.0[1]).sum();
        if sheet.dimensions() != (w as u32, rows as u32) {
            return None;
        }
        let mut lines = sheet.as_raw().chunks_exact(w);
        Some(Drawing(SIZES.map(|(size, _)| lines.by_ref().take(size[1]).flat_map(|l| &l[..size[0]]).copied().collect())))
    }
}

/// Drawing of the preset file `path`, whose engine is `cfg`: the one kept on disk if the file has not changed.
pub fn cached(path: &Path, cfg: &EngineConfig) -> Option<Drawing> {
    match crate::layout::config_dir() {
        Some(dir) => cached_in(&dir.join("library"), path, cfg),
        None => draw(cfg).ok(),
    }
}

fn cached_in(dir: &Path, path: &Path, cfg: &EngineConfig) -> Option<Drawing> {
    let hash = |v: &dyn Fn(&mut DefaultHasher)| {
        let mut h = DefaultHasher::new();
        v(&mut h);
        h.finish()
    };
    let preset = format!("{:016x}-", hash(&|h| path.hash(h)));
    let content = std::fs::read(path).ok()?;
    let file = dir.join(format!("{preset}{:016x}.png", hash(&|h| (VERSION, env!("CARGO_PKG_VERSION"), &content).hash(h))));
    if let Some(d) = Drawing::load(&file) {
        return Some(d);
    }
    let d = draw(cfg).ok()?;
    let _ = std::fs::create_dir_all(dir);
    // One drawing per preset: those of its earlier contents go.
    for old in std::fs::read_dir(dir).into_iter().flatten().flatten().filter(|f| f.file_name().to_string_lossy().starts_with(&preset)) {
        let _ = std::fs::remove_file(old.path());
    }
    // Without a cache the engine is drawn again next time.
    let _ = d.save(&file);
    Some(d)
}

/// Lets the simulation and the sound go before this thread (Windows; elsewhere the few threads are enough).
pub fn lower_priority() {
    #[cfg(windows)]
    {
        #[link(name = "kernel32")]
        unsafe extern "system" {
            fn GetCurrentThread() -> isize;
            fn SetThreadPriority(thread: isize, priority: i32) -> i32;
        }
        const THREAD_PRIORITY_LOWEST: i32 = -2;
        // SAFETY: the pseudo-handle of the current thread is always valid; a failure changes nothing.
        unsafe { SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_LOWEST) };
    }
}

/// The data colours are not used here.
struct NoData;

impl Palette for NoData {
    fn gas(&self, _: f64, _: f64, _: f64, _: f64) -> [f32; 3] {
        [0.5; 3]
    }
    fn wall(&self, _: f64) -> [f32; 3] {
        [0.5; 3]
    }
}

/// What is nearest at every sample.
struct Layer {
    /// Distance along the view, m (larger is nearer).
    depth: Vec<f32>,
    normal: Vec<Vec3>,
    /// Object, 0 for none.
    id: Vec<u32>,
}

impl Layer {
    fn new(n: usize) -> Self {
        Layer { depth: vec![f32::MIN; n], normal: vec![Vec3::ZERO; n], id: vec![0; n] }
    }

    /// Fills a triangle given in samples (x right, y down, z towards the viewer).
    fn triangle(&mut self, w: usize, h: usize, p: [Vec3; 3], n: [Vec3; 3], id: u32) {
        let [a, b, c] = p;
        let area = (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
        if area.abs() < 1e-9 {
            return;
        }
        let range = |lo: f32, hi: f32, n: usize| ((lo - 0.5).ceil().max(0.0) as usize, ((hi - 0.5).floor() + 1.0).clamp(0.0, n as f32) as usize);
        let (y0, y1) = range(a.y.min(b.y).min(c.y), a.y.max(b.y).max(c.y), h);
        let (x0, x1) = range(a.x.min(b.x).min(c.x), a.x.max(b.x).max(c.x), w);
        for y in y0..y1 {
            for x in x0..x1 {
                let (px, py) = (x as f32 + 0.5, y as f32 + 0.5);
                let wb = ((px - a.x) * (c.y - a.y) - (py - a.y) * (c.x - a.x)) / area;
                let wc = ((b.x - a.x) * (py - a.y) - (b.y - a.y) * (px - a.x)) / area;
                let wa = 1.0 - wb - wc;
                if wa < 0.0 || wb < 0.0 || wc < 0.0 {
                    continue;
                }
                let (z, i) = (wa * a.z + wb * b.z + wc * c.z, y * w + x);
                if z > self.depth[i] {
                    self.depth[i] = z;
                    self.normal[i] = n[0] * wa + n[1] * wb + n[2] * wc;
                    self.id[i] = id;
                }
            }
        }
    }

    /// Whether an outline or a crease passes between two samples; `step`: depth of a jump, m.
    fn edge(&self, i: usize, j: usize, step: f32) -> bool {
        if self.id[i] != self.id[j] {
            return true;
        }
        self.id[i] != 0 && ((self.depth[i] - self.depth[j]).abs() > step || self.normal[i].dot(self.normal[j]) < 0.72)
    }
}

/// Draws the engine of `cfg`.
pub fn draw(cfg: &EngineConfig) -> Result<Drawing, String> {
    let mut cfg = cfg.clone();
    cfg.thermal_start = sim_core::engine::ThermalStart::Cold;
    cfg.threads = 1;
    // The engine alone: its pipes would make it tiny, and take most of the time.
    cfg.ducts = None;
    let engine = Engine::new(cfg, 0.0).map_err(|e| e.to_string())?;
    let scene = EngineScene::with_detail(&engine.geometry(), render3d::parts::Detail(0.5));
    let options = SceneOptions {
        section: Section::XRay,
        look: Look::Realistic,
        gas: false,
        flame: false,
        glow: false,
        visible: Visible { ducts: false, turbo: false, details: false, oil: false, ..Visible::default() },
        ..SceneOptions::default()
    };
    let frame = scene.frame(&engine.snapshot(), &options, &NoData);
    // Isometric axes: the crankshaft runs to the lower left, the height stays vertical.
    let dir = Vec3::new(1.0, 1.0, 1.0).normalize();
    let right = Vec3::Z.cross(dir).normalize();
    let up = dir.cross(right);
    let view = Mat3::from_cols(right, up, dir).transpose();
    let objects: Vec<_> = frame.instances.iter().filter(|i| i.clip.is_none()).map(|i| (&scene.meshes[i.mesh as usize], Mat4::from_mat3(view) * i.transform, i.material.flags & flags::GHOST != 0)).collect();
    let (mut lo, mut hi) = (Vec3::MAX, Vec3::MIN);
    for (m, t, _) in &objects {
        for p in &m.positions {
            let q = t.transform_point3(*p);
            (lo, hi) = (lo.min(q), hi.max(q));
        }
    }
    if lo.x >= hi.x || !lo.is_finite() || !hi.is_finite() {
        return Err("empty scene".into());
    }
    // Once in view axes, then rasterised at every size.
    let posed: Vec<Object> = objects
        .iter()
        .map(|(m, t, ghost)| {
            let nt = Mat3::from_mat4(*t).inverse().transpose();
            let p = m.positions.iter().map(|&p| t.transform_point3(p)).collect();
            // Facing the viewer, whichever side is seen.
            let n = m.normals.iter().map(|&n| nt.mul_vec3(n).normalize_or_zero()).map(|n| if n.z < 0.0 { -n } else { n }).collect();
            (p, n, &m.indices[..], *ghost)
        })
        .collect();
    Ok(Drawing(SIZES.map(|(size, ss)| raster(&posed, lo, hi, size, ss))))
}

/// Positions and normals in view axes, triangles, and whether the object is clear.
type Object<'a> = (Vec<Vec3>, Vec<Vec3>, &'a [u32], bool);

/// One size of the drawing.
fn raster(objects: &[Object], lo: Vec3, hi: Vec3, size: [usize; 2], ss: usize) -> Vec<u8> {
    let (w, h) = (size[0] * ss, size[1] * ss);
    let margin = 3.0 * ss as f32;
    let k = ((w as f32 - margin) / (hi.x - lo.x)).min((h as f32 - margin) / (hi.y - lo.y));
    let mid = 0.5 * (lo + hi);
    let place = |p: Vec3| Vec3::new(0.5 * w as f32 + (p.x - mid.x) * k, 0.5 * h as f32 - (p.y - mid.y) * k, p.z);
    let (mut solid, mut clear) = (Layer::new(w * h), Layer::new(w * h));
    for (id, (p, n, indices, ghost)) in objects.iter().enumerate() {
        let layer = if *ghost { &mut clear } else { &mut solid };
        for t in indices.chunks_exact(3) {
            let v = [t[0] as usize, t[1] as usize, t[2] as usize];
            layer.triangle(w, h, v.map(|i| place(p[i])), v.map(|i| n[i]), id as u32 + 1);
        }
    }
    // Light from the upper left, over the shoulder.
    let light = Vec3::new(-0.45, 0.75, 0.5).normalize();
    let step = 0.012 * (hi.y - lo.y);
    let mut sum = vec![0f32; size[0] * size[1]];
    for y in 0..h {
        for x in 0..w {
            let i = y * w + x;
            // An outline is found on its two sides: lines of two samples, whatever the size.
            let edge = |l: &Layer| (x + 1 < w && l.edge(i, i + 1, step)) || (y + 1 < h && l.edge(i, i + w, step)) || (x > 0 && l.edge(i, i - 1, step)) || (y > 0 && l.edge(i, i - w, step));
            let mut ink = 0.0f32;
            if solid.id[i] != 0 {
                ink = 0.16 + 0.42 * solid.normal[i].normalize_or_zero().dot(light).max(0.0);
            }
            if edge(&solid) {
                ink = ink.max(0.8);
            }
            if clear.id[i] != 0 {
                let veil = 0.07 + 0.10 * clear.normal[i].normalize_or_zero().dot(light).max(0.0);
                ink += (1.0 - ink) * veil;
            }
            if edge(&clear) {
                ink = 1.0;
            }
            sum[y / ss * size[0] + x / ss] += ink;
        }
    }
    sum.into_iter().map(|v| (v / (ss * ss) as f32 * 255.0).round() as u8).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Every kind of engine gives a drawing that fills its frame, at every size, unlike the others.
    #[test]
    fn engines_fill_their_frame_and_differ() {
        let names = ["single_cylinder_2t_125_gp", "single_cylinder_4t_diesel", "inline2_4t_si", "v2_4t_si", "flat2_4t_si"];
        let draw = |f: &str| draw(&crate::host::load_config(&crate::host::presets_dir().join(format!("{f}.toml")).to_string_lossy()).unwrap()).unwrap();
        let all: Vec<Drawing> = std::thread::scope(|s| names.map(|f| s.spawn(move || draw(f))).into_iter().map(|t| t.join().unwrap()).collect());
        for (name, d) in names.iter().zip(&all) {
            for (ink, ([w, h], _)) in d.0.iter().zip(SIZES) {
                assert_eq!(ink.len(), w * h);
                let at = |x: usize, y: usize| ink[y * w + x] > 20;
                let (rows, cols) = ((0..h).filter(|&y| (0..w).any(|x| at(x, y))).count(), (0..w).filter(|&x| (0..h).any(|y| at(x, y))).count());
                assert!(rows as f32 > 0.92 * h as f32 || cols as f32 > 0.92 * w as f32, "{name} {w}: {cols} x {rows}");
                assert!(ink.iter().any(|&a| a > 200), "{name} {w}: no outline");
            }
        }
        for i in 0..all.len() {
            for j in 0..i {
                let far = all[i].0[1].iter().zip(&all[j].0[1]).filter(|(a, b)| a.abs_diff(**b) > 40).count();
                assert!(far > all[i].0[1].len() / 20, "{} and {} look alike", names[i], names[j]);
            }
        }
    }

    #[test]
    fn drawings_are_kept_until_the_preset_changes() {
        let dir = std::env::temp_dir().join(format!("motorsim_iso_test_{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let (preset, cache) = (dir.join("engine.toml"), dir.join("cache"));
        std::fs::copy(crate::host::presets_dir().join("single_cylinder_2t_125_gp.toml"), &preset).unwrap();
        let cfg = crate::host::load_config(&preset.to_string_lossy()).unwrap();
        let files = || std::fs::read_dir(&cache).unwrap().map(|f| f.unwrap().path()).collect::<Vec<_>>();
        let first = cached_in(&cache, &preset, &cfg).unwrap();
        let kept = files();
        assert_eq!(kept.len(), 1);
        assert!(Drawing::load(&kept[0]).unwrap().0 == first.0, "read back as drawn");
        std::fs::write(&preset, format!("{}\n", std::fs::read_to_string(&preset).unwrap())).unwrap();
        cached_in(&cache, &preset, &cfg).unwrap();
        let now = files();
        std::fs::remove_dir_all(&dir).unwrap();
        assert!(now.len() == 1 && now != kept, "{now:?}");
    }
}
