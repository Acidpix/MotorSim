//! 3D view of the engine in the UI: egui integration of `render3d` (architecture §34).

use eframe::egui::{self, Color32, Sense};
use eframe::egui_wgpu;
use render3d::camera::Orbit;
use render3d::env::{EnvMap, EnvPreset, ev100_for_luminance};
use render3d::gpu::{EnvTexture, Gpu};
use render3d::scene::{EngineScene, Palette, SceneOptions, Section};
use render3d::{RasterRenderer, RenderSettings};
use sim_core::engine::snapshot::{EngineGeometry, EngineSnapshot};
use std::sync::Arc;

use crate::view2d::{ColorBy, colors};

/// Saved display choices of the 3D view.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct View3dPrefs {
    /// Housing display.
    pub section: Section,
    /// Built-in environment (when no HDRI is loaded).
    pub env: EnvPreset,
    /// HDRI file, if any.
    pub hdri: Option<String>,
    /// HDRI value of 1 in cd/m².
    pub hdri_scale: f32,
    /// Environment rotation, degrees.
    pub env_yaw_deg: f32,
    /// Exposure metered on the environment.
    pub auto_exposure: bool,
    /// Exposure compensation, EV (positive brightens).
    pub ev_comp: f32,
    /// Manual EV100.
    pub ev_manual: f32,
    /// Black-body emission of hot walls.
    pub glow: bool,
    /// Gas coloured by its state.
    pub gas: bool,
    /// Flame fronts.
    pub flame: bool,
    /// Lens focal length, mm.
    pub focal_mm: f32,
}

impl Default for View3dPrefs {
    fn default() -> Self {
        View3dPrefs {
            section: Section::Longitudinal,
            env: EnvPreset::Studio,
            hdri: None,
            hdri_scale: 1000.0,
            env_yaw_deg: 0.0,
            auto_exposure: true,
            ev_comp: 2.0,
            ev_manual: 9.0,
            glow: true,
            gas: true,
            flame: true,
            focal_mm: 50.0,
        }
    }
}

impl View3dPrefs {
    /// EV100 for an environment of mean luminance `env_mean`.
    pub fn ev100(&self, env_mean: f32) -> f32 {
        if self.auto_exposure { ev100_for_luminance(env_mean) - self.ev_comp } else { self.ev_manual }
    }
}

/// The data palette of the 2D views, in linear RGB.
pub struct AppPalette(pub ColorBy);

fn linear(c: Color32) -> [f32; 3] {
    let r = egui::Rgba::from(c);
    [r.r(), r.g(), r.b()]
}

impl Palette for AppPalette {
    fn gas(&self, p: f64, t: f64, y_burned: f64, y_fuel: f64) -> [f32; 3] {
        linear(colors::gas_color(self.0, p, t, y_burned, y_fuel, None))
    }
    fn wall(&self, t: f64) -> [f32; 3] {
        linear(colors::wall_color(t))
    }
}

/// GPU state of the 3D view.
pub struct View3d {
    gpu: Gpu,
    egui: Arc<egui::mutex::RwLock<egui_wgpu::Renderer>>,
    raster: RasterRenderer,
    texture: Option<(egui::TextureId, [u32; 2])>,
    scene: Option<EngineScene>,
    /// Interactive camera.
    pub orbit: Orbit,
    framed: bool,
    env_key: Option<(EnvPreset, Option<String>, u32)>,
    /// Last environment loading error.
    pub env_error: Option<String>,
    env_mean: f32,
}

impl View3d {
    /// Creates the view on eframe's device.
    pub fn new(rs: &egui_wgpu::RenderState) -> View3d {
        let gpu = Gpu { device: rs.device.clone(), queue: rs.queue.clone() };
        let raster = RasterRenderer::new(&gpu);
        View3d { gpu, egui: rs.renderer.clone(), raster, texture: None, scene: None, orbit: Orbit::default(), framed: false, env_key: None, env_error: None, env_mean: 100.0 }
    }

    /// Asks for the camera to frame the engine again.
    pub fn reframe(&mut self) {
        self.framed = false;
    }

    /// Mean luminance of the environment, cd/m².
    pub fn env_mean(&self) -> f32 {
        self.env_mean
    }

    fn sync_environment(&mut self, prefs: &View3dPrefs) {
        let key = (prefs.env, prefs.hdri.clone(), prefs.hdri_scale.to_bits());
        if self.env_key.as_ref() == Some(&key) {
            return;
        }
        let map = match &prefs.hdri {
            Some(path) => match EnvMap::load(std::path::Path::new(path), prefs.hdri_scale) {
                Ok(m) => {
                    self.env_error = None;
                    m
                }
                Err(e) => {
                    self.env_error = Some(e);
                    EnvMap::preset(prefs.env, 1024)
                }
            },
            None => {
                self.env_error = None;
                EnvMap::preset(prefs.env, 1024)
            }
        };
        self.env_mean = map.mean_luminance();
        self.raster.set_environment(EnvTexture::new(&self.gpu, &map));
        self.env_key = Some(key);
    }

    fn sync_scene(&mut self, geom: &EngineGeometry) {
        if self.scene.as_ref().is_some_and(|s| &s.geometry == geom) {
            return;
        }
        let scene = EngineScene::new(geom);
        self.raster.set_meshes(&self.gpu, &scene.meshes);
        self.scene = Some(scene);
        self.framed = false;
    }

    /// Draws the view in the whole available rectangle and handles the mouse (drag: orbit, right or
    /// middle drag: pan, wheel: zoom, double click: frame the engine).
    pub fn show(&mut self, ui: &mut egui::Ui, prefs: &View3dPrefs, geom: &EngineGeometry, snap: &EngineSnapshot, color_by: ColorBy, wall_colors: bool) {
        let rect = ui.available_rect_before_wrap();
        let resp = ui.allocate_rect(rect, Sense::click_and_drag());
        self.sync_scene(geom);
        self.sync_environment(prefs);
        let Some(scene) = &self.scene else { return };
        if !self.framed {
            // Frame the engine with some room around it for the ports and the first bends.
            let (lo, hi) = scene.core_bounds();
            let c = (lo + hi) * 0.5;
            self.orbit.focal_mm = prefs.focal_mm;
            self.orbit.frame(c + (lo - c) * 1.35, c + (hi - c) * 1.35);
            self.framed = true;
        }
        self.orbit.focal_mm = prefs.focal_mm;
        if resp.dragged_by(egui::PointerButton::Primary) {
            let d = resp.drag_delta();
            self.orbit.rotate(d.x, d.y);
        }
        if resp.dragged_by(egui::PointerButton::Secondary) || resp.dragged_by(egui::PointerButton::Middle) {
            let d = resp.drag_delta();
            self.orbit.pan(d.x, d.y, rect.height());
        }
        if resp.hovered() {
            let scroll = ui.input(|i| i.smooth_scroll_delta.y);
            if scroll != 0.0 {
                self.orbit.zoom(scroll / 50.0);
            }
        }
        if resp.double_clicked() {
            self.framed = false;
        }
        let cam = self.orbit.camera();
        let ev = prefs.ev100(self.env_mean);
        let opts = SceneOptions {
            section: prefs.section,
            camera: cam.position,
            gas: prefs.gas,
            wall_colors,
            glow: prefs.glow,
            flame: prefs.flame,
            reference_luminance: 0.6 * 1.2 * 2f32.powf(ev),
        };
        let frame = scene.frame(snap, &opts, &AppPalette(color_by));
        let ppp = ui.ctx().pixels_per_point();
        let size = [(rect.width() * ppp).round().max(1.0) as u32, (rect.height() * ppp).round().max(1.0) as u32];
        let settings = RenderSettings { ev100: ev, env_intensity: 1.0, env_yaw: prefs.env_yaw_deg.to_radians() };
        let out = self.raster.render(&self.gpu, size, &cam, &frame, &settings);
        let tid = match self.texture {
            Some((id, s)) if s == out.size => id,
            Some((id, _)) => {
                self.egui.write().update_egui_texture_from_wgpu_texture(&self.gpu.device, &out.ui_view, eframe::wgpu::FilterMode::Linear, id);
                self.texture = Some((id, out.size));
                id
            }
            None => {
                let id = self.egui.write().register_native_texture(&self.gpu.device, &out.ui_view, eframe::wgpu::FilterMode::Linear);
                self.texture = Some((id, out.size));
                id
            }
        };
        ui.painter().image(tid, rect, egui::Rect::from_min_max(egui::pos2(0.0, 0.0), egui::pos2(1.0, 1.0)), Color32::WHITE);
    }
}

impl Drop for View3d {
    fn drop(&mut self) {
        if let Some((id, _)) = self.texture.take() {
            self.egui.write().free_texture(&id);
        }
    }
}
