//! 3D view of the engine in the UI: egui integration of `render3d` (architecture §34).

use eframe::egui::{self, Color32, Sense};
use eframe::egui_wgpu;
use render3d::camera::{Camera, Orbit};
use render3d::env::{EnvMap, EnvPreset, ev100_for_luminance};
use render3d::gpu::{EnvTexture, Gpu, Output};
use render3d::scene::{EngineScene, Palette, SceneOptions, Section};
use render3d::{PathTracer, RasterRenderer, RenderSettings, TraceSettings};
use sim_core::engine::snapshot::{EngineGeometry, EngineSnapshot};
use std::hash::{Hash, Hasher};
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
    /// Bare metals: no data colour at all (gas, walls, flame), only the incandescence of hot walls.
    pub metal: bool,
    /// Lens focal length, mm.
    pub focal_mm: f32,
    /// Photorealistic rendering (path tracing) instead of the real-time view.
    pub path_traced: bool,
    /// Samples per pixel after which the path tracer stops refining.
    pub max_spp: u32,
    /// Longest light path, bounces.
    pub bounces: u32,
    /// Aperture f-number for the depth of field (0: everything sharp).
    pub f_number: f32,
    /// Keep the pose of the moment the freeze was turned on (the image refines while the engine runs).
    pub freeze: bool,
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
            metal: false,
            focal_mm: 50.0,
            path_traced: false,
            max_spp: 1024,
            bounces: 6,
            f_number: 0.0,
            freeze: false,
        }
    }
}

impl View3dPrefs {
    /// EV100 for an environment of mean luminance `env_mean`.
    pub fn ev100(&self, env_mean: f32) -> f32 {
        if self.auto_exposure { ev100_for_luminance(env_mean) - self.ev_comp } else { self.ev_manual }
    }

    /// Lighting settings of the renderers.
    pub fn render_settings(&self, env_mean: f32) -> RenderSettings {
        RenderSettings { ev100: self.ev100(env_mean), env_intensity: 1.0, env_yaw: self.env_yaw_deg.to_radians() }
    }

    /// Scene options for a camera at `camera`.
    pub fn scene_options(&self, camera: render3d::glam::Vec3, env_mean: f32, wall_colors: bool) -> SceneOptions {
        SceneOptions {
            section: self.section,
            camera,
            gas: self.gas && !self.metal,
            wall_colors: wall_colors && !self.metal,
            glow: self.glow,
            flame: self.flame && !self.metal,
            reference_luminance: 0.6 * 1.2 * 2f32.powf(self.ev100(env_mean)),
        }
    }

    /// Loads the environment map of these settings (the built-in one on error, with the message).
    pub fn environment(&self) -> (EnvMap, Option<String>) {
        match &self.hdri {
            Some(path) => match EnvMap::load(std::path::Path::new(path), self.hdri_scale) {
                Ok(m) => (m, None),
                Err(e) => (EnvMap::preset(self.env, 1024), Some(e)),
            },
            None => (EnvMap::preset(self.env, 1024), None),
        }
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

/// Path-tracing state of the view.
struct Traced {
    tracer: PathTracer,
    scene_gen: u64,
    env_gen: u64,
    key: u64,
}

/// GPU state of the 3D view.
pub struct View3d {
    gpu: Gpu,
    egui: Arc<egui::mutex::RwLock<egui_wgpu::Renderer>>,
    raster: RasterRenderer,
    texture: Option<(egui::TextureId, [u32; 2], bool)>,
    scene: Option<EngineScene>,
    scene_gen: u64,
    /// Interactive camera.
    pub orbit: Orbit,
    framed: bool,
    env_key: Option<(EnvPreset, Option<String>, u32)>,
    env_map: Option<EnvMap>,
    env_gen: u64,
    /// Last environment loading error.
    pub env_error: Option<String>,
    env_mean: f32,
    traced: Option<Traced>,
    frozen: Option<EngineSnapshot>,
    /// Samples accumulated by the path tracer and its target, when it is in use.
    pub progress: Option<(u32, u32)>,
    /// Last export message.
    pub export_msg: Option<String>,
    /// Camera imposed for the next image (shot preview) instead of the orbit.
    pub override_camera: Option<Camera>,
}

impl View3d {
    /// Creates the view on eframe's device.
    pub fn new(rs: &egui_wgpu::RenderState) -> View3d {
        let gpu = Gpu { device: rs.device.clone(), queue: rs.queue.clone() };
        let raster = RasterRenderer::new(&gpu);
        View3d {
            gpu,
            egui: rs.renderer.clone(),
            raster,
            texture: None,
            scene: None,
            scene_gen: 0,
            orbit: Orbit::default(),
            framed: false,
            env_key: None,
            env_map: None,
            env_gen: 0,
            env_error: None,
            env_mean: 100.0,
            traced: None,
            frozen: None,
            progress: None,
            export_msg: None,
            override_camera: None,
        }
    }

    /// Device handles.
    pub fn gpu(&self) -> &Gpu {
        &self.gpu
    }

    /// Current environment map.
    pub fn environment(&self) -> Option<&EnvMap> {
        self.env_map.as_ref()
    }

    /// The camera of the interactive orbit.
    pub fn orbit_camera(&self, prefs: &View3dPrefs) -> Camera {
        Camera { f_number: prefs.f_number, ..self.orbit.camera() }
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
        let (map, err) = prefs.environment();
        self.env_error = err;
        self.env_mean = map.mean_luminance();
        self.raster.set_environment(EnvTexture::new(&self.gpu, &map));
        self.env_map = Some(map);
        self.env_gen += 1;
        self.env_key = Some(key);
    }

    fn sync_scene(&mut self, geom: &EngineGeometry) {
        if self.scene.as_ref().is_some_and(|s| &s.geometry == geom) {
            return;
        }
        let scene = EngineScene::new(geom);
        self.raster.set_meshes(&self.gpu, &scene.meshes);
        self.scene = Some(scene);
        self.scene_gen += 1;
        self.framed = false;
        self.frozen = None;
    }

    /// Saves the image on screen as a PNG.
    pub fn export_png(&mut self, path: &std::path::Path, prefs: &View3dPrefs) {
        let out = if prefs.path_traced { self.traced.as_ref().and_then(|t| t.tracer.output()) } else { self.raster.output() };
        self.export_msg = Some(match out.map(|o| o.save_png(&self.gpu, path)) {
            Some(Ok(())) => format!("Image enregistrée : {}", path.display()),
            Some(Err(e)) => e,
            None => "Rien à enregistrer.".into(),
        });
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
        let cam = self.override_camera.take().unwrap_or(Camera { f_number: prefs.f_number, ..self.orbit.camera() });
        let opts = prefs.scene_options(cam.position, self.env_mean, wall_colors);
        let palette = AppPalette(color_by);
        let settings = prefs.render_settings(self.env_mean);
        let ppp = ui.ctx().pixels_per_point();
        let size = [(rect.width() * ppp).round().max(1.0) as u32, (rect.height() * ppp).round().max(1.0) as u32];

        if !prefs.freeze {
            self.frozen = None;
        } else if self.frozen.is_none() {
            self.frozen = Some(snap.clone());
        }
        let snap = self.frozen.as_ref().unwrap_or(snap);

        let out: &Output = if prefs.path_traced {
            let t = self.traced.get_or_insert_with(|| Traced { tracer: PathTracer::new(&self.gpu), scene_gen: 0, env_gen: 0, key: 0 });
            if t.scene_gen != self.scene_gen {
                t.tracer.set_meshes(&self.gpu, &scene.meshes);
                t.scene_gen = self.scene_gen;
                t.key = 0;
            }
            if t.env_gen != self.env_gen
                && let Some(map) = &self.env_map
            {
                t.tracer.set_environment(&self.gpu, map);
                t.env_gen = self.env_gen;
                t.key = 0;
            }
            let mut h = std::collections::hash_map::DefaultHasher::new();
            for v in [cam.position.x, cam.position.y, cam.position.z, cam.target.x, cam.target.y, cam.target.z, cam.focal_mm, cam.f_number, settings.ev100, settings.env_yaw] {
                v.to_bits().hash(&mut h);
            }
            (snap.time.to_bits(), snap.theta.to_bits(), size, prefs.bounces, prefs.section, prefs.glow, prefs.flame, wall_colors, color_by as u8).hash(&mut h);
            let key = h.finish() | 1;
            let changed = key != t.key;
            if changed {
                let frame = scene.frame(snap, &opts, &palette);
                t.tracer.set_frames(&self.gpu, &[frame]);
                t.key = key;
            }
            let target = prefs.max_spp.max(1);
            let trace = TraceSettings { render: settings, max_bounces: prefs.bounces };
            self.progress = Some((t.tracer.samples(), target));
            if t.tracer.samples() < target || t.tracer.output().is_none_or(|o| o.size != size) {
                ui.ctx().request_repaint();
                t.tracer.render(&self.gpu, size, &cam, &trace, if changed { 1 } else { 2.min(target.saturating_sub(t.tracer.samples()).max(1)) })
            } else {
                t.tracer.output().unwrap()
            }
        } else {
            self.progress = None;
            let frame = scene.frame(snap, &opts, &palette);
            self.raster.render(&self.gpu, size, &cam, &frame, &settings)
        };
        let traced = prefs.path_traced;
        let tid = match self.texture {
            Some((id, s, t)) if s == out.size && t == traced => id,
            Some((id, _, _)) => {
                self.egui.write().update_egui_texture_from_wgpu_texture(&self.gpu.device, &out.ui_view, eframe::wgpu::FilterMode::Linear, id);
                self.texture = Some((id, out.size, traced));
                id
            }
            None => {
                let id = self.egui.write().register_native_texture(&self.gpu.device, &out.ui_view, eframe::wgpu::FilterMode::Linear);
                self.texture = Some((id, out.size, traced));
                id
            }
        };
        ui.painter().image(tid, rect, egui::Rect::from_min_max(egui::pos2(0.0, 0.0), egui::pos2(1.0, 1.0)), Color32::WHITE);
        if let Some((n, target)) = self.progress {
            let hint = if !prefs.freeze && n < 4 { "  ·  figer l'instant pour affiner" } else { "" };
            ui.painter().text(
                rect.left_bottom() + egui::vec2(10.0, -8.0),
                egui::Align2::LEFT_BOTTOM,
                format!("Rendu photoréaliste : {n} / {target} éch./pixel{hint}"),
                egui::FontId::proportional(12.0),
                Color32::from_gray(225),
            );
        }
    }
}

impl Drop for View3d {
    fn drop(&mut self) {
        if let Some((id, _, _)) = self.texture.take() {
            self.egui.write().free_texture(&id);
        }
    }
}
