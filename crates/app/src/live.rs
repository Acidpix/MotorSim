//! Engines of the library in motion (architecture §33.5): the selected one and the one under the pointer turn on
//! themselves while their crankshafts run, drawn by the graphics card at every frame. The picture starts from the still drawing of
//! [`crate::iso`] and comes back to it.

use std::collections::{HashMap, VecDeque};
use std::path::{Path, PathBuf};
use std::sync::mpsc::{Receiver, Sender, channel};
use std::sync::{Arc, Condvar, Mutex};

use eframe::egui::{self, TextureId};
use eframe::egui_wgpu::RenderState;
use render3d::Gpu;
use render3d::glam::{Mat3, Vec3};
use render3d::xray::{Ortho, Xray, XrayModel, XrayTarget};
use sim_core::engine::EngineConfig;

use crate::iso::{self, Posed};

/// Turn of the engine, rad/s.
const TURN: f32 = 0.9;
/// Speed of the crankshaft, deg/s (about 45 rpm: slow enough to follow a piston).
const CRANK: f32 = 270.0;
/// Time to get going, and to come back, s.
const START: f32 = 0.45;
/// Memory kept for the models on the graphics card.
const BUDGET: u64 = 400 << 20;

/// An engine ready to be drawn.
struct Model {
    posed: Posed,
    gpu: XrayModel,
    /// Order of the last use.
    used: u64,
}

/// Engines to prepare, the next one first, and whether it is waited for.
type Queue = Arc<(Mutex<VecDeque<(PathBuf, EngineConfig, bool)>>, Condvar)>;

/// An engine moving in one place of the interface.
struct Show {
    /// 0 at rest, 1 at full speed.
    amount: f32,
    yaw: f32,
    crank: f32,
    target: XrayTarget,
    texture: TextureId,
    frame: u64,
}

/// Where an engine is shown: its file, and whether in the preview.
type Place = (PathBuf, bool);

/// Live drawings of the library.
pub struct Live {
    egui: RenderState,
    gpu: Gpu,
    xray: Xray,
    queue: Queue,
    ready: Receiver<(PathBuf, Option<(Posed, XrayModel)>)>,
    /// Prepared engines, none for those that cannot be.
    models: HashMap<PathBuf, Option<Model>>,
    shows: HashMap<Place, Show>,
    uses: u64,
}

fn prepare(gpu: &Gpu, cfg: &EngineConfig) -> Option<(Posed, XrayModel)> {
    let mut posed = Posed::new(cfg).ok()?;
    // Only the graphics card needs the meshes from now on.
    let model = XrayModel::new(gpu, &std::mem::take(&mut posed.scene.meshes));
    Some((posed, model))
}

fn worker(gpu: Gpu, queue: Queue, tx: Sender<(PathBuf, Option<(Posed, XrayModel)>)>, ctx: egui::Context) {
    let (list, wake) = &*queue;
    loop {
        let next = {
            let Ok(mut list) = list.lock() else { return };
            loop {
                if let Some(n) = list.pop_front() {
                    break n;
                }
                list = match wake.wait(list) {
                    Ok(l) => l,
                    Err(_) => return,
                };
            }
        };
        let (id, cfg, wanted) = next;
        iso::set_priority(!wanted);
        let made = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| prepare(&gpu, &cfg))).ok().flatten();
        if tx.send((id, made)).is_err() {
            return;
        }
        ctx.request_repaint();
    }
}

impl Live {
    pub fn new(egui: RenderState, gpu: Gpu, ctx: &egui::Context) -> Live {
        let queue: Queue = Default::default();
        let (tx, ready) = channel();
        let (g, q, c) = (gpu.clone(), queue.clone(), ctx.clone());
        std::thread::spawn(move || worker(g, q, tx, c));
        Live { xray: Xray::new(&gpu), egui, gpu, queue, ready, models: HashMap::new(), shows: HashMap::new(), uses: 0 }
    }

    /// Prepares an engine ahead of time, or at once if `wanted`.
    pub fn prepare(&mut self, id: &Path, cfg: &EngineConfig, wanted: bool) {
        if self.models.contains_key(id) {
            return;
        }
        let Ok(mut list) = self.queue.0.lock() else { return };
        match list.iter().position(|q| q.0 == id) {
            Some(0) if list[0].2 || !wanted => return,
            Some(k) if wanted => drop(list.remove(k)),
            Some(_) => return,
            None => {}
        }
        if wanted {
            list.push_front((id.into(), cfg.clone(), true));
        } else {
            list.push_back((id.into(), cfg.clone(), false));
        }
        self.queue.1.notify_one();
    }

    /// Forgets an engine whose file has changed.
    pub fn forget(&mut self, id: &Path) {
        self.models.remove(id);
    }

    /// Takes the engines that got ready and drops what is no longer in use. Once per frame.
    pub fn poll(&mut self, frame: u64) {
        while let Ok((id, made)) = self.ready.try_recv() {
            self.uses += 1;
            let used = self.uses;
            self.models.insert(id, made.map(|(posed, gpu)| Model { posed, gpu, used }));
        }
        let bytes = |m: &HashMap<PathBuf, Option<Model>>| m.values().flatten().map(|m| m.gpu.bytes).sum::<u64>();
        while bytes(&self.models) > BUDGET {
            let oldest = self.models.iter().filter_map(|(k, m)| Some((m.as_ref()?.used, k))).min().map(|(_, k)| k.clone());
            let Some(k) = oldest else { break };
            self.models.remove(&k);
            // No use preparing the rest ahead: it would push out what is there.
            if let Ok(mut list) = self.queue.0.lock() {
                list.retain(|q| q.2);
            }
        }
        // Scrolled away, or another page.
        let egui = &self.egui;
        self.shows.retain(|_, s| {
            let keep = s.frame + 2 >= frame;
            if !keep {
                egui.renderer.write().free_texture(&s.texture);
            }
            keep
        });
    }

    /// Picture of an engine for a frame of `px` pixels, while it moves; `None` when the still drawing serves.
    pub fn show(&mut self, ctx: &egui::Context, id: &Path, cfg: &EngineConfig, preview: bool, hovered: bool, px: [u32; 2]) -> Option<TextureId> {
        let place = (id.to_path_buf(), preview);
        if !hovered && !self.shows.contains_key(&place) {
            return None;
        }
        if hovered {
            self.prepare(id, cfg, true);
        }
        let Some(Some(model)) = self.models.get_mut(id) else { return None };
        self.uses += 1;
        model.used = self.uses;
        // Lines about as thick as those of the still drawing.
        let samples = if px[0] <= 700 { 3 } else { 2 };
        let show = match self.shows.entry(place.clone()) {
            std::collections::hash_map::Entry::Occupied(e) => e.into_mut(),
            std::collections::hash_map::Entry::Vacant(e) => {
                let target = self.xray.target(&self.gpu, px, samples);
                let texture = self.egui.renderer.write().register_native_texture(&self.gpu.device, &target.view, eframe::wgpu::FilterMode::Linear);
                e.insert(Show { amount: 0.0, yaw: 0.0, crank: 0.0, target, texture, frame: 0 })
            }
        };
        if show.target.size != px {
            show.target = self.xray.target(&self.gpu, px, samples);
            self.egui.renderer.write().update_egui_texture_from_wgpu_texture(&self.gpu.device, &show.target.view, eframe::wgpu::FilterMode::Linear, show.texture);
        }
        show.frame = ctx.cumulative_frame_nr();
        let dt = ctx.input(|i| i.stable_dt).min(0.05);
        advance(show, hovered, dt);
        if !hovered && show.amount == 0.0 {
            // At rest: the still drawing takes over, the texture goes at the next frame but one.
            return None;
        }
        let instances = model.posed.at(show.crank);
        self.xray.render(&self.gpu, &model.gpu, &instances, &model.posed.view(show.yaw, smooth(show.amount), px), &mut show.target);
        ctx.request_repaint();
        Some(show.texture)
    }
}

/// Smooth step.
fn smooth(x: f32) -> f32 {
    x * x * (3.0 - 2.0 * x)
}

/// Moves an engine on by `dt` seconds: up to speed while active, otherwise back to its first position.
fn advance(show: &mut Show, hovered: bool, dt: f32) {
    (show.amount, show.yaw, show.crank) = step(show.amount, show.yaw, show.crank, hovered, dt);
}

fn step(amount: f32, yaw: f32, crank: f32, hovered: bool, dt: f32) -> (f32, f32, f32) {
    use std::f32::consts::{PI, TAU};
    if hovered {
        let amount = (amount + dt / START).min(1.0);
        let speed = smooth(amount);
        return (amount, yaw + TURN * speed * dt, crank + CRANK * speed * dt);
    }
    // By the shortest way; the crankshaft is back after a turn (the valves have the other one to close).
    let yaw = (yaw + PI).rem_euclid(TAU) - PI;
    let crank = (crank + 360.0).rem_euclid(720.0) - 360.0;
    let left = (amount - dt / START).max(0.0);
    // In step with the amount, so that everything is in place when it reaches 0.
    let k = if amount > 0.0 { left / amount } else { 0.0 };
    (left, yaw * k, crank * k)
}

/// View of an engine turned by `yaw`: the frame of the still drawing at `amount` 0, one that holds the whole
/// turn at 1.
pub fn view(axis: Vec3, still: [Vec3; 2], turning: [Vec3; 2], yaw: f32, amount: f32, px: [u32; 2]) -> Ortho {
    let iso = iso::isometric();
    let rotation = iso * Mat3::from_rotation_z(yaw);
    let fit = |[lo, hi]: [Vec3; 2]| {
        let k = ((px[0] as f32 - 3.0) / (hi.x - lo.x)).min((px[1] as f32 - 3.0) / (hi.y - lo.y));
        (0.5 * (lo + hi), k)
    };
    let ((m0, k0), (m1, k1)) = (fit(still), fit(turning));
    let mid = m0.lerp(m1, amount);
    // The engine turns about its own vertical axis, not that of the world.
    let shift = iso * axis - rotation * axis;
    let reach = (still[1] - still[0]).max(turning[1] - turning[0]).length();
    let z = (rotation * axis).z;
    Ortho { rotation, centre: [mid.x - shift.x, mid.y - shift.y], scale: k0 * (k1 / k0).powf(amount), depth: [z - reach, z + reach], step: 0.012 * (still[1].y - still[0].y) }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn an_engine_gets_going_and_comes_back_to_its_place() {
        let mut s = (0.0, 0.0, 0.0);
        for _ in 0..200 {
            s = step(s.0, s.1, s.2, true, 0.016);
        }
        assert!(s.0 == 1.0 && s.1 > 2.0 && s.2 > 600.0, "{s:?}");
        for _ in 0..40 {
            s = step(s.0, s.1, s.2, false, 0.016);
        }
        assert_eq!(s, (0.0, 0.0, 0.0));
    }

    /// The first live picture is the still drawing, so that nothing jumps; a turned one is another picture that
    /// stays inside its frame.
    #[test]
    fn the_live_picture_starts_from_the_still_drawing() {
        // The GPU of the CI runners is a software one, and this render does not finish there in time. Run locally.
        if std::env::var_os("CI").is_some() {
            return;
        }
        let Ok(gpu) = Gpu::headless() else { return };
        let xray = Xray::new(&gpu);
        for name in ["v2_4t_si", "single_cylinder_2t_125_gp"] {
            let cfg = crate::host::load_config(&crate::host::presets_dir().join(format!("{name}.toml")).to_string_lossy()).unwrap();
            let still = iso::draw(&cfg).unwrap();
            let (mut posed, model) = prepare(&gpu, &cfg).unwrap();
            let k = 2;
            let (size, samples) = iso::SIZES[k];
            let px = size.map(|v| v as u32);
            let mut target = xray.target(&gpu, px, samples as u32);
            let mut picture = |crank: f32, yaw: f32, amount: f32| {
                let instances = posed.at(crank);
                xray.render(&gpu, &model, &instances, &posed.view(yaw, amount, px), &mut target);
                target.read(&gpu).unwrap()
            };
            let live = picture(0.0, 0.0, 0.0);
            let off = |a: &[u8], b: &[u8]| a.iter().zip(b).map(|(a, b)| a.abs_diff(*b) as f64).sum::<f64>() / a.len() as f64;
            let inked = still.0[k].iter().map(|a| *a as f64).sum::<f64>() / live.len() as f64;
            let gap = off(&live, &still.0[k]);
            assert!(gap < 0.08 * inked, "{name}: {gap:.2} for a mean ink of {inked:.1}");
            for yaw in [0.8, 2.0, 4.0] {
                let turned = picture(90.0, yaw, 1.0);
                assert!(off(&turned, &live) > 0.2 * inked, "{name}: nothing moved");
                let [w, h] = size;
                let border = (0..h).flat_map(|y| (0..w).map(move |x| (x, y))).filter(|&(x, y)| x == 0 || y == 0 || x == w - 1 || y == h - 1);
                assert!(border.into_iter().all(|(x, y)| turned[y * w + x] < 60), "{name}: cut at {yaw}");
            }
        }
    }
}
