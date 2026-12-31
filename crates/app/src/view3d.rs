//! 3D view of the engine in the UI: egui integration of `render3d` (architecture §34).

use sim_core::{t, tf};
use eframe::egui::{self, Color32, Sense};
use eframe::egui_wgpu;
use render3d::beads::{Beads, by_the_section};
use render3d::camera::{Camera, Orbit};
use render3d::env::{EnvMap, EnvPreset, Meter, ev100_for_illuminance};
use render3d::lights::{Light, Lights, Stage};
use render3d::gpu::{EnvTexture, Gpu, Output};
use render3d::scene::{EngineScene, Palette, SceneOptions, Section};
use render3d::parts::Detail;
use render3d::reconstruct::{METHOD, Method};
use render3d::{Background, ReconstructionQuality, Fit, Realtime, RealtimeSettings, GasOptions, Look, ParticleOptions, SectionCut, MeshData, PathTracer, RasterRenderer, RenderSettings, TraceSettings, Visible};
use sim_core::engine::snapshot::{EngineGeometry, EngineSnapshot};
use std::hash::{Hash, Hasher};
use std::sync::Arc;

use crate::view2d::{ColorBy, colors};

/// How the 3D view is drawn.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default, serde::Serialize, serde::Deserialize)]
pub enum Renderer {
    /// Rasterised.
    #[default]
    Fast,
    /// Path traced at every image, reconstructed by the system (DLSS, MetalFX).
    Realtime,
    /// Path traced, refined as long as nothing moves: the reference.
    Photo,
}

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
    /// Exposure compensation on top of the metered value, EV (positive brightens).
    pub ev_bias: f32,
    /// Manual EV100.
    pub ev_manual: f32,
    /// Black-body emission of hot walls.
    pub glow: bool,
    /// Gas coloured by its state.
    pub gas: bool,
    /// Flame fronts.
    pub flame: bool,
    /// Former switch of the bare-metal look, read from older files (see [`View3dPrefs::migrate`]).
    #[serde(skip_serializing)]
    pub metal: bool,
    /// Colours: what a camera would see, or data.
    pub look: Look,
    /// Section plane.
    pub cut: SectionCut,
    /// Handle of the section plane drawn in the view.
    pub cut_handle: bool,
    /// Gases.
    pub medium: GasOptions,
    /// Particles.
    pub particles: ParticleOptions,
    /// Lens focal length, mm.
    pub focal_mm: f32,
    /// Former switch of the path tracer, read from older files (see [`View3dPrefs::migrate`]).
    #[serde(skip_serializing)]
    pub path_traced: bool,
    /// Renderer.
    pub renderer: Renderer,
    /// Traced resolution of the real-time path tracer.
    pub dlss: ReconstructionQuality,
    /// Its samples per traced pixel.
    pub rt_samples: u32,
    /// Its longest light path, bounces.
    pub rt_bounces: u32,
    /// Samples per pixel after which the path tracer stops refining.
    pub max_spp: u32,
    /// Longest light path, bounces.
    pub bounces: u32,
    /// Aperture f-number for the depth of field (0: everything sharp).
    pub f_number: f32,
    /// Keep the pose of the moment the freeze was turned on (the image refines while the engine runs).
    pub freeze: bool,
    /// What the camera sees behind the engine.
    pub background: Background,
    /// Blur of a visible environment, 0..1.
    pub background_blur: f32,
    /// Environment seen behind the engine with [`Background::Decor`].
    pub decor: EnvPreset,
    /// HDRI file of the decor, instead of the built-in one.
    pub decor_hdri: Option<String>,
    /// Rotation of the decor, degrees.
    pub decor_yaw_deg: f32,
    /// Its blur.
    pub decor_blur: f32,
    /// Picture file seen behind the engine with [`Background::Picture`].
    pub picture: Option<String>,
    /// Its framing.
    pub picture_fit: Fit,
    /// Its blur.
    pub picture_blur: f32,
    /// Brightness of the decor or picture.
    pub backdrop_gain: f32,
    /// Last picture files.
    pub recent_pictures: Vec<String>,
    /// Multiplier of the environment light.
    pub env_intensity: f32,
    /// A dim room: the environment light divided by [`DIM`], the automatic exposure follows.
    pub dim: bool,
    /// Fineness of the duct meshes (1: normal).
    pub detail: f32,
    /// Opacity of the data colours in clear ducts and cylinders.
    pub colour_opacity: f32,
    /// Surface states.
    pub surfaces: render3d::surfaces::Surfaces,
    /// Families of parts shown.
    pub visible: Visible,
    /// Trace rays on the RT cores when the card has them (otherwise the software traversal).
    pub rt_cores: bool,
    /// Last HDRI files opened, newest first.
    pub recent_hdri: Vec<String>,
    /// Lights placed around the engine, besides the environment.
    pub lights: Vec<Light>,
    /// Their handles drawn in the view.
    pub light_handles: bool,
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
            ev_bias: 0.0,
            ev_manual: 9.0,
            glow: true,
            gas: true,
            flame: true,
            metal: false,
            look: Look::Real,
            cut: SectionCut::default(),
            cut_handle: true,
            medium: GasOptions::default(),
            particles: ParticleOptions::default(),
            focal_mm: 50.0,
            path_traced: false,
            renderer: Renderer::Fast,
            dlss: ReconstructionQuality::Balanced,
            rt_samples: 1,
            rt_bounces: 4,
            max_spp: 1024,
            bounces: 6,
            f_number: 0.0,
            freeze: false,
            background: Background::Environment,
            background_blur: 0.25,
            decor: EnvPreset::PhotoMachineShop,
            decor_hdri: None,
            decor_yaw_deg: 0.0,
            decor_blur: 0.03,
            picture: None,
            picture_fit: Fit::Cover,
            picture_blur: 0.0,
            backdrop_gain: 1.0,
            recent_pictures: Vec::new(),
            env_intensity: 1.0,
            dim: false,
            detail: 1.0,
            colour_opacity: 0.35,
            surfaces: Default::default(),
            visible: Visible::default(),
            rt_cores: true,
            recent_hdri: Vec::new(),
            lights: Vec::new(),
            light_handles: true,
        }
    }
}

/// Environment light left in the dim room: a few lux instead of a few hundred, so that metal
/// from about 800 K shows its glow.
const DIM: f32 = 0.01;

impl View3dPrefs {
    /// Multiplier of the environment light, dim room included.
    fn light(&self) -> f32 {
        if self.dim { self.env_intensity * DIM } else { self.env_intensity }
    }

    /// Multiplier of the lights placed around the engine.
    fn lights_gain(&self) -> f32 {
        if self.dim { DIM } else { 1.0 }
    }

    /// Illuminance of the brightest-lit face of the engine, lux: environment metered by `meter`, and lights.
    pub fn lux(&self, meter: &Meter) -> f32 {
        let lights: Vec<_> = self.lights.iter().filter(|l| l.on).map(|l| l.at_centre() * self.lights_gain()).collect();
        meter.read(self.env_yaw_deg.to_radians(), self.light(), &lights)
    }

    /// EV100 for an illuminance `lux` (see [`View3dPrefs::lux`]).
    pub fn ev100(&self, lux: f32) -> f32 {
        if !self.auto_exposure {
            return self.ev_manual;
        }
        let preset = if self.hdri.is_none() { self.env.exposure_bias() } else { 0.0 };
        ev100_for_illuminance(lux) - preset - self.ev_bias
    }

    /// Converts the settings of older files.
    pub fn migrate(&mut self) {
        if std::mem::take(&mut self.metal) {
            self.look = Look::Real;
        }
        if std::mem::take(&mut self.path_traced) {
            self.renderer = Renderer::Photo;
        }
    }

    /// Chooses the built-in environment that lights the engine. A black room is seen over pure black; a
    /// background chosen apart from the lights stays.
    pub fn choose_environment(&mut self, e: EnvPreset) {
        let was_black = self.background == Background::Black;
        self.env = e;
        self.hdri = None;
        if e.black_background() && self.background == Background::Environment {
            self.background = Background::Black;
        } else if was_black && !e.black_background() {
            self.background = Background::Environment;
        }
    }

    /// The look of the films of the web site: lit beads on black between a warm and a cold panel, seen in a section
    /// across the engine, with dark castings. Lit by its environment; [`View3dPrefs::magic`] has real lights.
    pub fn film_look(&mut self) {
        let d = View3dPrefs::default();
        self.choose_environment(EnvPreset::Film);
        (self.look, self.section, self.background) = (Look::Real, Section::Transverse, Background::Black);
        (self.env_yaw_deg, self.env_intensity, self.dim, self.auto_exposure, self.ev_bias) = (0.0, 1.0, false, true, -0.45);
        self.cut = SectionCut { hatch: false, ..d.cut };
        self.particles = ParticleOptions { on: true, beads: true, cut: true, spray: true, cylinders: true, ducts: true, ..self.particles };
        self.surfaces = d.surfaces;
        for s in [&mut self.surfaces.castings, &mut self.surfaces.iron] {
            s.colour = s.colour.map(|c| 0.3 * c);
        }
    }

    /// The Magic button: the look of the films, its environment replaced by lights that can be changed.
    pub fn magic(&mut self) {
        self.film_look();
        self.env = EnvPreset::Dark;
        self.lights = render3d::lights::film();
        // Fixed, so that changing one light does not change how the others look. The film's exposure, for
        // the light these give.
        self.auto_exposure = false;
        self.ev_manual = ev100_for_illuminance(self.lux(&Meter::default())) - EnvPreset::Film.exposure_bias() - self.ev_bias;
    }

    /// Takes back from `old` everything [`View3dPrefs::magic`] changes, and nothing else.
    pub fn undo_magic(&mut self, old: &View3dPrefs) {
        let o = old.clone();
        (self.env, self.hdri, self.background, self.look, self.section, self.cut) = (o.env, o.hdri, o.background, o.look, o.section, o.cut);
        (self.env_yaw_deg, self.env_intensity, self.dim, self.auto_exposure, self.ev_bias, self.ev_manual) = (o.env_yaw_deg, o.env_intensity, o.dim, o.auto_exposure, o.ev_bias, o.ev_manual);
        (self.particles, self.surfaces, self.lights) = (o.particles, o.surfaces, o.lights);
    }

    /// Opens an HDRI file and remembers it.
    pub fn choose_hdri(&mut self, path: String) {
        remember(&mut self.recent_hdri, &path);
        self.hdri = Some(path);
    }

    /// Opens an HDRI file as the decor.
    pub fn choose_decor_hdri(&mut self, path: String) {
        remember(&mut self.recent_hdri, &path);
        self.decor_hdri = Some(path);
    }

    /// Opens a picture file as the background.
    pub fn choose_picture(&mut self, path: String) {
        remember(&mut self.recent_pictures, &path);
        self.picture = Some(path);
    }

    /// What the backdrop is made of: loaded again when it changes.
    fn backdrop_key(&self) -> Option<String> {
        match self.background {
            Background::Decor => Some(format!("{:?} {:?}", self.decor, self.decor_hdri)),
            Background::Picture => self.picture.as_ref().map(|p| format!("picture {p}")),
            _ => None,
        }
    }

    /// Loads the decor or picture behind the engine, `None` when there is none.
    pub fn backdrop(&self) -> Result<Option<EnvMap>, String> {
        let exposed = |m: EnvMap, bias: f32| m.as_backdrop(ev100_for_illuminance(m.incident_illuminance()) - bias);
        match (self.background, &self.decor_hdri, &self.picture) {
            // An HDRI is exposed for itself: its scale does not matter.
            (Background::Decor, Some(f), _) => EnvMap::load(std::path::Path::new(f), 1000.0).map(|m| Some(exposed(m, 0.0))),
            (Background::Decor, None, _) => Ok(Some(exposed(EnvMap::preset(self.decor, 1024), self.decor.exposure_bias()))),
            (Background::Picture, _, Some(f)) => EnvMap::picture(std::path::Path::new(f)).map(Some),
            _ => Ok(None),
        }
    }

    /// Lighting settings of the renderers.
    pub fn render_settings(&self, lux: f32, stage: Stage) -> RenderSettings {
        RenderSettings { lights: Lights::new(&self.lights, stage, self.lights_gain()), ev100: self.ev100(lux), env_intensity: self.light(), env_yaw: self.env_yaw_deg.to_radians(), background: self.background, background_blur: match self.background { Background::Picture => self.picture_blur, Background::Decor => self.decor_blur, _ => self.background_blur }, decor_yaw: self.decor_yaw_deg.to_radians(), backdrop_gain: self.backdrop_gain, fit: self.picture_fit }
    }

    /// Scene options for a camera at `camera`.
    pub fn scene_options(&self, camera: render3d::glam::Vec3, lux: f32, wall_colors: bool) -> SceneOptions {
        SceneOptions {
            section: self.section,
            camera,
            cut: self.cut,
            look: self.look,
            medium: self.medium,
            particles: self.particles,
            gas: self.gas,
            wall_colors,
            glow: self.glow,
            flame: self.flame,
            spark_persistence: 0.0,
            colour_opacity: self.colour_opacity,
            surfaces: self.surfaces,
            visible: self.visible,
            reference_luminance: 0.6 * 1.2 * 2f32.powf(self.ev100(lux)),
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

/// What the built-in or loaded environment depends on.
type EnvKey = (EnvPreset, Option<String>, u32);

fn env_key(prefs: &View3dPrefs) -> EnvKey {
    (prefs.env, prefs.hdri.clone(), prefs.hdri_scale.to_bits())
}

/// Puts `path` first in a list of the last files.
fn remember(list: &mut Vec<String>, path: &str) {
    list.retain(|p| p != path);
    list.insert(0, path.to_string());
    list.truncate(6);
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

/// What draws the view. Photorealistic images are made in the rendering workspace only (`photo`):
/// there a frozen real-time view is refined by accumulation, elsewhere the choice shows as real time.
pub fn effective_renderer(chosen: Renderer, freeze: bool, photo: bool) -> Renderer {
    match chosen {
        Renderer::Photo if !photo => Renderer::Realtime,
        Renderer::Realtime if freeze && photo => Renderer::Photo,
        r => r,
    }
}

/// Path-tracing state of the view.
struct Traced {
    tracer: PathTracer,
    /// The particles its rays meet.
    beads: Option<Beads>,
    scene_gen: u64,
    env_gen: u64,
    backdrop_gen: u64,
    key: u64,
}

/// A scene with its path-tracing hierarchies.
struct Built {
    scene: EngineScene,
    detail: f32,
    /// With the hierarchies of the software traversal.
    software: bool,
    data: MeshData,
}

/// Real-time path tracer of the view.
struct Live {
    /// The renderer, or why there is none.
    renderer: Result<Box<Realtime>, String>,
    scene_gen: u64,
    env_gen: u64,
    backdrop_gen: u64,
    /// Section, look…: what makes the past images useless when it changes.
    key: u64,
}

/// Section plane that follows the camera: it changes side only once the camera is well past the
/// plane, and slides out of the engine and back in from the other side instead of jumping.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Follow {
    section: Section,
    /// The side of the normal is removed.
    normal: bool,
    /// Progress of a change of side, 0..1.
    turning: Option<f32>,
}

/// Camera elevation over the plane at which the followed side changes (sine): the plane is seen
/// from behind by about 10°.
const FOLLOW_MARGIN: f32 = 0.17;
/// Length of the change, s.
const FOLLOW_TIME: f32 = 0.7;

impl Follow {
    /// Advances by `dt` seconds for a camera seen from the plane under the sine `s` of its angle.
    /// Returns the side to remove and the shift of the plane towards that side, as a fraction of
    /// the way out of the engine.
    fn step(&mut self, s: f32, dt: f32) -> (bool, f32) {
        let behind = if self.normal { s < -FOLLOW_MARGIN } else { s > FOLLOW_MARGIN };
        if self.turning.is_none() && behind {
            self.turning = Some(0.0);
        }
        let Some(t) = self.turning else { return (self.normal, 0.0) };
        let n = t + dt.min(0.1) / FOLLOW_TIME;
        if t < 0.5 && n >= 0.5 {
            self.normal = !self.normal;
        }
        self.turning = (n < 1.0).then_some(n);
        let x = if n < 0.5 { 2.0 * n } else { (2.0 - 2.0 * n).max(0.0) };
        (self.normal, x * x * (3.0 - 2.0 * x))
    }
}

/// Where the rendering workspace looks from.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Eye {
    /// Through the camera of the film.
    #[default]
    Camera,
    /// From outside, the camera of the film in sight.
    Free,
}

/// Lens of the free view, mm.
const FREE_LENS: f32 = 35.0;

/// Environment and backdrop computed ahead on another thread.
type Lighting = ((EnvMap, Option<String>), Result<Option<EnvMap>, String>);

/// GPU state of the 3D view.
pub struct View3d {
    gpu: Gpu,
    egui: Arc<egui::mutex::RwLock<egui_wgpu::Renderer>>,
    raster: RasterRenderer,
    texture: Option<(egui::TextureId, [u32; 2], Renderer)>,
    scene: Option<Built>,
    /// Scene being built on another thread.
    building: Option<std::sync::mpsc::Receiver<Built>>,
    /// Lighting being computed for [`View3d::preload`].
    lighting: Option<std::sync::mpsc::Receiver<Lighting>>,
    scene_gen: u64,
    /// Interactive camera.
    pub orbit: Orbit,
    framed: bool,
    env_key: Option<EnvKey>,
    env_map: Option<EnvMap>,
    env_gen: u64,
    backdrop_gen: u64,
    /// Last environment loading error.
    pub env_error: Option<String>,
    backdrop: EnvTexture,
    backdrop_key: Option<String>,
    /// Why the decor or picture behind the engine cannot be shown.
    pub backdrop_error: Option<String>,
    /// Light of the environment, and the illuminance it gives with the lights.
    meter: Meter,
    lux: f32,
    /// What `lux` was computed for.
    lux_key: Option<(u64, [f32; 3], Vec<Light>)>,
    /// Handles of the lights.
    pub lights: crate::lights::Handles,
    traced: Option<Traced>,
    live: Option<Live>,
    /// State of the real-time path tracer, for display: traced size, GPU times, or the reason why
    /// it is not there.
    pub live_info: Option<Result<([u32; 2], render3d::realtime::Times), String>>,
    frozen: Option<EngineSnapshot>,
    /// Samples accumulated by the path tracer and its target, when it is in use.
    pub progress: Option<(u32, u32)>,
    /// Last export message.
    pub export_msg: Option<String>,
    /// Simulated time per real time, 0 when paused: how long a spark stays in the eye.
    pub speed: f64,
    /// Camera imposed for the next image (shot preview) instead of the orbit.
    pub override_camera: Option<Camera>,
    /// Section plane imposed for the next image (shot preview).
    pub override_cut: Option<render3d::cinema::CutKey>,
    /// Offset of the section plane set by dragging its handle, for the caller to store.
    pub dragged_cut: Option<f32>,
    /// The handle is being dragged.
    dragging_cut: bool,
    follow: Option<Follow>,
    /// Where the rendering workspace looks from (see [`View3d::look_from`]).
    eye: Eye,
    /// Film camera while the view is free; its lens is that of the settings.
    film: Camera,
    /// The free view, while looking through the camera.
    free: Option<Orbit>,
    /// The last image was a free view.
    outside: bool,
    /// Handles of the film camera.
    pub rig: crate::camera_rig::Rig,
    /// The mouse is over the view, and over nothing on it.
    hovered: bool,
    /// Cylinder followed by the last image.
    focus: usize,
    /// The image on screen belongs to a renderer that is gone.
    texture_stale: bool,
}

impl View3d {
    /// Creates the view on eframe's device.
    pub fn new(rs: &egui_wgpu::RenderState, gpu: Option<Gpu>) -> View3d {
        let info = rs.adapter.get_info();
        let gpu = gpu.unwrap_or_else(|| Gpu::shared(rs.device.clone(), rs.queue.clone(), format!("{} ({:?})", info.name, info.backend)));
        let backdrop = EnvTexture::black(&gpu);
        let raster = RasterRenderer::new(&gpu);
        View3d {
            gpu,
            egui: rs.renderer.clone(),
            raster,
            texture: None,
            scene: None,
            building: None,
            lighting: None,
            scene_gen: 0,
            orbit: Orbit::default(),
            framed: false,
            env_key: None,
            env_map: None,
            env_gen: 0,
            backdrop_gen: 0,
            env_error: None,
            backdrop,
            backdrop_key: None,
            backdrop_error: None,
            meter: Meter::default(),
            lux: 1000.0,
            lux_key: None,
            lights: Default::default(),
            traced: None,
            live: None,
            live_info: None,
            frozen: None,
            progress: None,
            export_msg: None,
            override_camera: None,
            speed: 1.0,
            override_cut: None,
            dragged_cut: None,
            dragging_cut: false,
            follow: None,
            eye: Eye::Camera,
            film: Camera::default(),
            free: None,
            outside: false,
            rig: Default::default(),
            hovered: false,
            focus: 0,
            texture_stale: false,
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
        Camera { f_number: if self.outside { 0.0 } else { prefs.f_number }, ..self.orbit.camera() }
    }

    /// Where the rendering workspace looks from.
    pub fn eye(&self) -> Eye {
        self.eye
    }

    /// The camera of the film, whether the view looks through it or not.
    pub fn film_camera(&self, prefs: &View3dPrefs) -> Camera {
        let c = if self.eye == Eye::Free { self.film } else { self.orbit.camera() };
        Camera { focal_mm: prefs.focal_mm, f_number: prefs.f_number, ..c }
    }

    /// Places the camera of the film, and its lens in the settings.
    pub fn set_film_camera(&mut self, cam: Camera, prefs: &mut View3dPrefs) {
        (prefs.focal_mm, prefs.f_number) = (cam.focal_mm, cam.f_number);
        match self.eye {
            Eye::Camera => self.orbit = Orbit::from_camera(&cam),
            Eye::Free => self.film = cam,
        }
    }

    /// Looks through the camera of the film, or from outside. Neither moves the camera.
    pub fn look_from(&mut self, eye: Eye, prefs: &View3dPrefs) {
        if eye == self.eye {
            return;
        }
        let film = self.film_camera(prefs);
        match eye {
            Eye::Free => {
                self.film = film;
                self.orbit = self.free.take().unwrap_or_else(|| outside(&film, self.stage().map_or(film.target, |s| s.centre)));
            }
            Eye::Camera => {
                self.free = Some(self.orbit);
                self.orbit = Orbit::from_camera(&film);
            }
        }
        self.eye = eye;
    }

    /// Draws the film camera over a free view and moves it with the mouse. After [`View3d::show`].
    pub fn show_rig(&mut self, ui: &egui::Ui, rect: egui::Rect, prefs: &mut View3dPrefs, shot: &render3d::cinema::Shot, playing: bool) {
        if self.eye != Eye::Free || self.scene.is_none() {
            self.rig.release();
            return;
        }
        let mut c = self.film_camera(prefs);
        let old = c;
        let view = self.orbit_camera(prefs);
        self.rig.show(ui, rect, view, &mut c, shot, self.hovered && !playing && !self.lights.busy() && !self.dragging_cut);
        if c != old {
            self.set_film_camera(c, prefs);
        }
    }

    /// Side of a section plane the camera is on.
    pub fn facing_side(&self, section: Section, cut: &render3d::scene::SectionCut) -> render3d::scene::CutSide {
        use render3d::scene::CutSide;
        let Some(b) = &self.scene else { return CutSide::Normal };
        let (n, p) = b.scene.section_reference(section, cut, self.focus);
        if (self.orbit.camera().position - p - n * cut.offset).dot(n) >= 0.0 { CutSide::Normal } else { CutSide::Opposite }
    }

    /// The side now kept by `cut`.
    pub fn opposite_side(&self, cut: &render3d::scene::SectionCut) -> render3d::scene::CutSide {
        use render3d::scene::CutSide;
        match cut.removed {
            CutSide::Normal => CutSide::Opposite,
            CutSide::Opposite => CutSide::Normal,
            CutSide::Camera => if self.follow.is_some_and(|f| f.normal) { CutSide::Opposite } else { CutSide::Normal },
        }
    }

    /// Asks for the camera to frame the engine again.
    pub fn reframe(&mut self) {
        self.framed = false;
    }

    /// Incident illuminance of the last image, lux: environment and lights.
    pub fn lux(&self) -> f32 {
        self.lux
    }

    /// Where the lights are arranged.
    pub fn stage(&self) -> Option<Stage> {
        self.scene.as_ref().map(|b| Stage::new(b.scene.core_bounds()))
    }

    /// Moves the camera back, in its direction, until the engine and every light are in the image.
    pub fn frame_lights(&mut self, lights: &[Light]) {
        let Some(stage) = self.stage() else { return };
        // Around the engine: it stays in the middle.
        let reach = lights.iter().map(|l| l.position.length() + 0.5 * l.size[0].max(l.size[1])).fold(1.0, f32::max) * stage.radius / 3f32.sqrt();
        let r = render3d::glam::Vec3::splat(reach);
        self.orbit.frame(stage.centre - r, stage.centre + r);
    }

    /// Loads the decor or picture behind the engine when it changes.
    fn sync_backdrop(&mut self, prefs: &View3dPrefs) {
        let key = prefs.backdrop_key();
        if self.backdrop_key == key {
            return;
        }
        self.apply_backdrop(key, prefs.backdrop());
    }

    fn apply_backdrop(&mut self, key: Option<String>, loaded: Result<Option<EnvMap>, String>) {
        let (map, err) = match loaded {
            Ok(m) => (m, None),
            Err(e) => (None, Some(e)),
        };
        self.backdrop_error = err;
        self.backdrop = map.map_or_else(|| EnvTexture::black(&self.gpu), |m| EnvTexture::new(&self.gpu, &m));
        self.raster.set_backdrop(self.backdrop.clone());
        self.backdrop_gen += 1;
        self.backdrop_key = key;
    }

    fn sync_environment(&mut self, prefs: &View3dPrefs) {
        self.sync_backdrop(prefs);
        let key = env_key(prefs);
        if self.env_key.as_ref() == Some(&key) {
            return;
        }
        self.apply_environment(key, prefs.environment());
    }

    fn apply_environment(&mut self, key: EnvKey, (map, err): (EnvMap, Option<String>)) {
        self.env_error = err;
        self.meter = map.meter();
        self.lux_key = None;
        self.raster.set_environment(EnvTexture::new(&self.gpu, &map));
        self.env_map = Some(map);
        self.env_gen += 1;
        self.env_key = Some(key);
    }

    /// Starts building the scene of `geom` on another thread when it is not the current one, and
    /// takes a finished one. The previous engine stays on screen meanwhile.
    fn sync_scene(&mut self, ctx: &egui::Context, geom: &EngineGeometry, detail: f32, software: bool) {
        if let Some(rx) = &self.building {
            match rx.try_recv() {
                Ok(mut b) => {
                    self.raster.set_scene(&self.gpu, &b.scene);
                    // The card has them now, and the path tracers have their own (`Built::data`).
                    (b.scene.meshes, b.scene.lighter) = Default::default();
                    self.raster.set_flow_paths(&self.gpu, &b.scene.flow_paths());
                    // New cam settings alone keep the camera and the frozen instant.
                    let same_engine = self.scene.as_ref().is_some_and(|s| s.scene.built_for().same_but_cams(b.scene.built_for()));
                    self.scene = Some(b);
                    self.scene_gen += 1;
                    self.building = None;
                    if !same_engine {
                        self.framed = false;
                        self.frozen = None;
                    }
                }
                Err(std::sync::mpsc::TryRecvError::Disconnected) => self.building = None,
                Err(std::sync::mpsc::TryRecvError::Empty) => {}
            }
        }
        let current = self.scene.as_ref().is_some_and(|s| s.scene.built_for() == geom && s.detail == detail && (s.software || !software));
        // One build at a time; if the engine changed again meanwhile, the next one follows.
        if !current && self.building.is_none() {
            let (tx, rx) = std::sync::mpsc::channel();
            let (g, ctx) = (geom.clone(), ctx.clone());
            let spawned = std::thread::Builder::new().name("scene 3D".into()).spawn(move || {
                let scene = EngineScene::with_detail(&g, Detail(detail));
                let data = MeshData::new(&scene.meshes, software);
                let _ = tx.send(Built { scene, detail, software, data });
                ctx.request_repaint();
            });
            if spawned.is_ok() {
                self.building = Some(rx);
            }
        }
    }

    /// Makes ready, without drawing, what [`View3d::show`] needs for `geom`: lighting and scene on
    /// other threads, then the path tracers if the view uses one. Call at each image until it
    /// returns 1; returns the share of the work done.
    pub fn preload(&mut self, ctx: &egui::Context, prefs: &View3dPrefs, geom: &EngineGeometry) -> f32 {
        let hardware = self.gpu.ray_query && prefs.rt_cores;
        self.sync_scene(ctx, geom, prefs.detail, !hardware);
        if self.env_key.as_ref() != Some(&env_key(prefs)) {
            match &self.lighting {
                None => {
                    let (tx, rx) = std::sync::mpsc::channel();
                    let (p, ctx) = (prefs.clone(), ctx.clone());
                    let spawned = std::thread::Builder::new().name("lighting 3D".into()).spawn(move || {
                        let _ = tx.send((p.environment(), p.backdrop()));
                        ctx.request_repaint();
                    });
                    match spawned {
                        Ok(_) => self.lighting = Some(rx),
                        Err(_) => self.sync_environment(prefs),
                    }
                }
                Some(rx) => match rx.try_recv() {
                    Ok((env, backdrop)) => {
                        self.apply_backdrop(prefs.backdrop_key(), backdrop);
                        self.apply_environment(env_key(prefs), env);
                        self.lighting = None;
                    }
                    Err(std::sync::mpsc::TryRecvError::Disconnected) => self.lighting = None,
                    Err(std::sync::mpsc::TryRecvError::Empty) => {}
                },
            }
        }
        let lit = self.env_key.is_some();
        let built = self.scene.as_ref().is_some_and(|s| s.scene.built_for() == geom);
        if !(lit && built) {
            return 0.45 * f32::from(u8::from(lit)) + 0.45 * f32::from(u8::from(built));
        }
        // One renderer per image: each compiles its shaders.
        if prefs.renderer != Renderer::Fast && self.live.is_none() {
            self.live = Some(Live { renderer: Realtime::new(&self.gpu).map(Box::new), scene_gen: 0, env_gen: 0, backdrop_gen: 0, key: 0 });
            return 0.93;
        }
        if prefs.renderer == Renderer::Photo && self.traced.is_none() && let Some(b) = &self.scene {
            self.traced = Some(Traced { beads: None, tracer: PathTracer::with_backend(&self.gpu, hardware || !b.software), scene_gen: 0, env_gen: 0, backdrop_gen: 0, key: 0 });
            return 0.96;
        }
        1.0
    }

    /// Saves the image on screen as a PNG.
    pub fn export_png(&mut self, path: &std::path::Path, prefs: &View3dPrefs) {
        let out = match self.texture.map_or(prefs.renderer, |t| t.2) {
            Renderer::Photo => self.traced.as_ref().and_then(|t| t.tracer.output()),
            Renderer::Realtime => self.live.as_ref().and_then(|l| l.renderer.as_ref().ok()).and_then(|r| r.output()),
            Renderer::Fast => self.raster.output(),
        };
        self.export_msg = Some(match out.map(|o| o.save_png(&self.gpu, path)) {
            Some(Ok(())) => tf!("Image saved: {}", path.display()),
            Some(Err(e)) => e,
            None => t!("Nothing to save.").into(),
        });
    }

    /// Draws the view in the whole available rectangle and handles the mouse (drag: orbit, right or
    /// middle drag: pan, wheel: zoom, double click: frame the engine).
    #[allow(clippy::too_many_arguments)]
    pub fn show(&mut self, ui: &mut egui::Ui, prefs: &View3dPrefs, geom: &EngineGeometry, snap: &EngineSnapshot, color_by: ColorBy, wall_colors: bool, photo: bool) {
        let rect = ui.available_rect_before_wrap();
        let resp = ui.allocate_rect(rect, Sense::click_and_drag());
        self.hovered = resp.hovered();
        self.outside = photo && self.eye == Eye::Free;
        if !photo {
            self.rig.release();
        }
        let lens = if self.outside { FREE_LENS } else { prefs.focal_mm };
        let hardware = self.gpu.ray_query && prefs.rt_cores;
        self.sync_scene(ui.ctx(), geom, prefs.detail, !hardware);
        self.sync_environment(prefs);
        let Some(built) = &self.scene else {
            ui.painter().text(rect.center(), egui::Align2::CENTER_CENTER, t!("Building the 3D model…"), crate::theme::font(14.0), crate::theme::data::VIEW_WAITING);
            return;
        };
        let scene = &built.scene;
        let stage = Stage::new(scene.core_bounds());
        let key = (self.env_gen, [prefs.env_yaw_deg, prefs.light(), prefs.lights_gain()], prefs.lights.clone());
        if self.lux_key.as_ref() != Some(&key) {
            self.lux = prefs.lux(&self.meter);
            self.lux_key = Some(key);
        }
        if !self.framed {
            // Frame the engine with some room around it for the ports and the first bends.
            let (lo, hi) = scene.core_bounds();
            let c = (lo + hi) * 0.5;
            self.orbit.focal_mm = lens;
            self.orbit.frame(c + (lo - c) * 1.35, c + (hi - c) * 1.35);
            if self.outside {
                // The camera in sight too, from the same direction.
                let wide = outside(&self.film, c);
                if wide.distance > self.orbit.distance {
                    (self.orbit.target, self.orbit.distance) = (wide.target, wide.distance);
                }
            }
            self.framed = true;
        }
        self.orbit.focal_mm = lens;
        if resp.dragged_by(egui::PointerButton::Primary) && !self.dragging_cut && !self.lights.busy() && !self.rig.busy() {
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
        if resp.double_clicked() && self.dragged_cut.is_none() && self.lights.edited.is_none() {
            self.framed = false;
        }
        let preview = self.override_camera.is_some();
        let cam = self.override_camera.take().unwrap_or(self.orbit_camera(prefs));
        let mut opts = prefs.scene_options(cam.position, self.lux, wall_colors);
        opts.spark_persistence = render3d::spark::PERSISTENCE * self.speed;
        if let Some(c) = self.override_cut.take() {
            c.apply(&mut opts.cut);
        }
        self.focus = snap.focus;
        if prefs.section.is_cut() && opts.cut.removed == render3d::scene::CutSide::Camera {
            let (n, p) = scene.section_reference(opts.section, &opts.cut, snap.focus);
            let p = p + n * opts.cut.offset;
            let s = (cam.position - p).normalize_or_zero().dot(n);
            let f = self.follow.get_or_insert(Follow { section: opts.section, normal: s >= 0.0, turning: None });
            if f.section != opts.section {
                *f = Follow { section: opts.section, normal: s >= 0.0, turning: None };
            }
            let (normal, out) = f.step(s, ui.input(|i| i.stable_dt));
            if f.turning.is_some() {
                ui.ctx().request_repaint();
            }
            // Way out of the engine on the removed side.
            let (lo, hi) = scene.core_bounds();
            let (c, h) = ((lo + hi) * 0.5, (hi - lo) * 0.5);
            let side = if normal { 1.0 } else { -1.0 };
            let way = (side * (c - p).dot(n) + h.dot(n.abs())).max(0.0) + 0.02;
            opts.cut.offset += side * way * out;
            opts.cut.removed = if normal { render3d::scene::CutSide::Normal } else { render3d::scene::CutSide::Opposite };
        } else {
            self.follow = None;
        }
        // The handles first: they take the drag from the camera.
        // Lights are arranged in the rendering workspace: elsewhere they only light.
        let marks = if photo && prefs.light_handles && !preview && !prefs.lights.is_empty() {
            self.lights.show(ui, rect, cam, stage, &prefs.lights, self.hovered && !self.dragging_cut && !self.rig.busy())
        } else {
            self.lights.release();
            Vec::new()
        };
        let handle = (prefs.cut_handle && !self.lights.busy() && prefs.section.is_cut()).then(|| cut_handle(ui, rect, scene, &opts, &cam, snap.focus, &mut self.dragging_cut, &mut self.dragged_cut)).flatten();
        let palette = AppPalette(color_by);
        let settings = prefs.render_settings(self.lux, stage);
        let ppp = ui.ctx().pixels_per_point();
        let size = [(rect.width() * ppp).round().max(1.0) as u32, (rect.height() * ppp).round().max(1.0) as u32];

        if !prefs.freeze {
            self.frozen = None;
        } else if self.frozen.is_none() {
            self.frozen = Some(snap.clone());
        }
        let snap = self.frozen.as_ref().unwrap_or(snap);

        // Without a reconstruction the real-time renderer gives way to the fast one.
        let chosen = effective_renderer(prefs.renderer, prefs.freeze, photo);
        let mut renderer = chosen;
        if renderer == Renderer::Realtime {
            let l = self.live.get_or_insert_with(|| Live { renderer: Realtime::new(&self.gpu).map(Box::new), scene_gen: 0, env_gen: 0, backdrop_gen: 0, key: 0 });
            match &mut l.renderer {
                Ok(r) => {
                    if l.scene_gen != self.scene_gen {
                        r.set_scene(&self.gpu, &built.data, &scene.flow_paths());
                        l.scene_gen = self.scene_gen;
                    }
                    if l.env_gen != self.env_gen
                        && let Some(map) = &self.env_map
                    {
                        r.set_environment(&self.gpu, map);
                        l.env_gen = self.env_gen;
                    }
                    if l.backdrop_gen != self.backdrop_gen {
                        r.set_backdrop(self.backdrop.clone());
                        l.backdrop_gen = self.backdrop_gen;
                    }
                    let mut h = std::collections::hash_map::DefaultHasher::new();
                    (prefs.section, prefs.look, prefs.visible, settings.lights.count(), format!("{:?}{:?}{:?}{:?}{:?}", opts.cut.removed, prefs.cut.clear_ducts, (prefs.background, prefs.picture_fit), prefs.surfaces, prefs.colour_opacity)).hash(&mut h);
                    let key = h.finish();
                    if key != l.key {
                        r.reset();
                        l.key = key;
                    }
                    if r.ready(size, prefs.dlss) {
                        let frame = scene.frame(snap, &opts, &palette);
                        let set = RealtimeSettings { trace: TraceSettings { render: settings, max_bounces: prefs.rt_bounces }, quality: prefs.dlss, samples: prefs.rt_samples };
                        let failed = r.render(&self.gpu, size, &cam, &frame, &set).err();
                        self.live_info = Some(Ok((r.traced_size(), r.times())));
                        if let Some(e) = failed {
                            l.renderer = Err(e);
                        }
                    } else {
                        // New size or quality: the fast view fills in, without freezing the interface.
                        renderer = Renderer::Fast;
                        ui.ctx().request_repaint();
                    }
                }
                Err(e) => {
                    self.live_info = Some(Err(e.clone()));
                    renderer = Renderer::Fast;
                }
            }
        }
        let live = self.live.as_ref().and_then(|l| l.renderer.as_ref().ok()).and_then(|r| r.output());
        let out: &Output = if renderer == Renderer::Realtime && let Some(o) = live {
            self.progress = None;
            o
        } else if renderer == Renderer::Photo {
            // Another traversal: start again, once its hierarchies are there.
            if self.traced.as_ref().is_some_and(|t| t.tracer.hardware() != hardware) && (hardware || built.software) {
                self.traced = None;
                self.texture_stale = true;
            }
            let t = self.traced.get_or_insert_with(|| Traced { beads: None, tracer: PathTracer::with_backend(&self.gpu, hardware || !built.software), scene_gen: 0, env_gen: 0, backdrop_gen: 0, key: 0 });
            if t.scene_gen != self.scene_gen {
                t.tracer.set_mesh_data(&self.gpu, &built.data);
                t.beads = None;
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
            if t.backdrop_gen != self.backdrop_gen {
                t.tracer.set_backdrop(self.backdrop.clone());
                t.backdrop_gen = self.backdrop_gen;
                t.key = 0;
            }
            let mut h = std::collections::hash_map::DefaultHasher::new();
            for v in [cam.position.x, cam.position.y, cam.position.z, cam.target.x, cam.target.y, cam.target.z, cam.focal_mm, cam.f_number, settings.ev100, settings.env_yaw] {
                v.to_bits().hash(&mut h);
            }
            (snap.time.to_bits(), snap.theta.to_bits(), size, prefs.bounces, prefs.section, prefs.glow, prefs.flame, wall_colors, color_by as u8).hash(&mut h);
            (prefs.visible, prefs.gas, prefs.look, format!("{:?}{:?}{:?}{:?}{:?}", opts.cut, prefs.medium, prefs.surfaces, prefs.colour_opacity, prefs.particles)).hash(&mut h);
            format!("{settings:?}").hash(&mut h);
            let key = h.finish() | 1;
            let changed = key != t.key;
            if changed {
                let mut frame = scene.frame(snap, &opts, &palette);
                let beads = t.beads.get_or_insert_with(|| Beads::new(&self.gpu, &scene.flow_paths()));
                beads.advance(&self.gpu, &frame);
                beads.read(&self.gpu, &frame);
                let cut = frame.particles.cut;
                beads.add_to(&mut frame, scene.bead(), None, by_the_section(cut));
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
        let traced = renderer;
        let tid = match self.texture {
            Some((id, s, t)) if s == out.size && t == traced && !self.texture_stale => id,
            Some((id, _, _)) => {
                self.egui.write().update_egui_texture_from_wgpu_texture(&self.gpu.device, &out.ui_view, eframe::wgpu::FilterMode::Linear, id);
                self.texture = Some((id, out.size, traced));
                self.texture_stale = false;
                id
            }
            None => {
                let id = self.egui.write().register_native_texture(&self.gpu.device, &out.ui_view, eframe::wgpu::FilterMode::Linear);
                self.texture = Some((id, out.size, traced));
                id
            }
        };
        ui.painter().image(tid, rect, egui::Rect::from_min_max(egui::pos2(0.0, 0.0), egui::pos2(1.0, 1.0)), crate::theme::data::UNTINTED);
        ui.painter().with_clip_rect(rect).extend(marks);
        if let Some((p, q, hot)) = handle {
            let c = if hot { crate::theme::data::HANDLE } else { crate::theme::data::HANDLE_IDLE };
            let painter = ui.painter().with_clip_rect(rect);
            painter.arrow(p, q - p, egui::Stroke::new(2.0_f32, c));
            painter.arrow(p, p - q, egui::Stroke::new(2.0_f32, c));
            painter.circle(p, 7.0, c, egui::Stroke::new(1.5_f32, crate::theme::data::SHADE));
        }
        if let (Renderer::Realtime, Some(Err(e))) = (chosen, &self.live_info) {
            ui.painter().text(rect.left_bottom() + egui::vec2(10.0, -8.0), egui::Align2::LEFT_BOTTOM, if METHOD == Method::MetalFx { tf!("Real time unavailable: {e}. Fast view shown.") } else { tf!("RTX real time unavailable: {e}. Fast view shown.") }, crate::theme::font(12.0), crate::theme::data::CHART_WRITING);
        }
        if let Some((n, target)) = self.progress {
            let hint = if !prefs.freeze && n < 4 { t!("  ·  freeze the moment to refine") } else { "" };
            ui.painter().text(
                rect.left_bottom() + egui::vec2(10.0, -8.0),
                egui::Align2::LEFT_BOTTOM,
                tf!("Photorealistic rendering: {n} / {target} samples/pixel{hint}"),
                crate::theme::font(12.0),
                crate::theme::data::CHART_WRITING,
            );
        }
    }
}

/// A view of the camera `film` and of the engine around `centre`: from the side, above, further away.
fn outside(film: &Camera, centre: render3d::glam::Vec3) -> Orbit {
    let near = Orbit::from_camera(&Camera { target: centre, ..*film });
    Orbit { target: centre.lerp(film.position, 0.35), yaw: near.yaw + 0.8, pitch: (near.pitch + 0.25).clamp(-1.2, 1.2), distance: 2.3 * near.distance, focal_mm: FREE_LENS }
}

/// Handle of the section plane: a dot on the plane with an arrow along its normal. Dragging it moves
/// the plane, a double click puts it back. Returns the screen points and whether it is hovered.
#[allow(clippy::too_many_arguments)]
fn cut_handle(ui: &egui::Ui, rect: egui::Rect, scene: &EngineScene, opts: &SceneOptions, cam: &Camera, focus: usize, dragging: &mut bool, moved: &mut Option<f32>) -> Option<(egui::Pos2, egui::Pos2, bool)> {
    let vp = cam.projection(rect.width() / rect.height().max(1.0)) * cam.view();
    let screen = |p: render3d::glam::Vec3| {
        let c = vp * p.extend(1.0);
        (c.w > 1e-4).then(|| egui::pos2(rect.min.x + (c.x / c.w * 0.5 + 0.5) * rect.width(), rect.min.y + (0.5 - c.y / c.w * 0.5) * rect.height()))
    };
    let (n, o) = scene.section_reference(opts.section, &opts.cut, focus);
    // Beside the engine, where nothing hides it.
    let (lo, hi) = scene.core_bounds();
    let lift = if n.z.abs() > 0.9 { render3d::glam::Vec3::X * (0.5 * (hi.x - lo.x) + 0.04) } else { render3d::glam::Vec3::Z * (hi.z - o.z + 0.04) };
    let at = o + lift + n * opts.cut.offset;
    let len = 0.05f32;
    let (p, q) = (screen(at)?, screen(at + n * len)?);
    let axis = q - p;
    let (pos, down, released, double) = ui.input(|i| (i.pointer.interact_pos(), i.pointer.primary_down(), i.pointer.any_released(), i.pointer.button_double_clicked(egui::PointerButton::Primary)));
    let hover = pos.is_some_and(|x| rect.contains(x) && x.distance(p) < 14.0);
    if hover && ui.input(|i| i.pointer.primary_pressed()) {
        *dragging = true;
    }
    if released || !down {
        *dragging = false;
    }
    if hover && double {
        *moved = Some(0.0);
    } else if *dragging && axis.length_sq() > 4.0 {
        let d = ui.input(|i| i.pointer.delta());
        let step = len * (d.x * axis.x + d.y * axis.y) / axis.length_sq();
        if step != 0.0 {
            *moved = Some((opts.cut.offset + step).clamp(-1.0, 1.0));
        }
    }
    Some((p, q, hover || *dragging))
}

impl Drop for View3d {
    fn drop(&mut self) {
        if let Some((id, _, _)) = self.texture.take() {
            self.egui.write().free_texture(&id);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_followed_plane_waits_then_slides_across_without_a_jump() {
        let mut f = Follow { section: Section::Longitudinal, normal: true, turning: None };
        // Around the plane nothing moves, whichever side the camera is on.
        for s in [0.3, 0.05, -0.05, -0.15, 0.1] {
            assert_eq!(f.step(s, 0.016), (true, 0.0));
        }
        // Well behind: out on one side, back in from the other.
        let mut last = 0.0;
        let mut turned = false;
        for _ in 0..60 {
            let (normal, out) = f.step(-0.5, 0.016);
            assert!((out - last).abs() < 0.12, "jump from {last} to {out}");
            if normal != !turned {
                turned = true;
                assert!(out > 0.85, "side changed inside the engine: {out}");
            }
            last = out;
        }
        assert!(turned && last == 0.0 && f.turning.is_none() && !f.normal);
    }

    #[test]
    fn preferences_round_trip_and_read_older_files() {
        let mut p = View3dPrefs { detail: 1.6, ..Default::default() };
        p.choose_environment(EnvPreset::BlackNeon);
        assert_eq!(p.background, Background::Black);
        p.choose_environment(EnvPreset::Studio);
        assert_eq!(p.background, Background::Environment);
        // A background chosen apart from the lights stays when they change.
        for b in [Background::Gradient([0.1; 3], [0.0; 3]), Background::Decor, Background::Picture] {
            p.background = b;
            p.choose_environment(EnvPreset::BlackNeon);
            p.choose_environment(EnvPreset::Studio);
            assert_eq!(p.background, b);
        }
        p.background = Background::Decor;
        assert!(p.backdrop().unwrap().is_some());
        p.background = Background::Picture;
        assert!(p.backdrop().unwrap().is_none());
        p.choose_picture("/nowhere/a.jpg".into());
        assert!(p.backdrop().is_err());
        p.background = Background::Environment;
        p.choose_environment(EnvPreset::BlackNeon);
        p.choose_hdri("a.hdr".into());
        p.choose_hdri("b.hdr".into());
        p.choose_hdri("a.hdr".into());
        assert_eq!(p.recent_hdri, ["a.hdr", "b.hdr"]);
        let back: View3dPrefs = serde_json::from_str(&serde_json::to_string(&p).unwrap()).unwrap();
        assert_eq!(back, p);
        // A file of the previous version: known fields kept, new ones at their defaults.
        let old: View3dPrefs = serde_json::from_str(r#"{"section":"XRay","env":"DarkCell","ev_comp":2.0,"focal_mm":85.0,"gas":false}"#).unwrap();
        assert_eq!((old.section, old.env, old.focal_mm, old.gas), (Section::XRay, EnvPreset::DarkCell, 85.0, false));
        assert_eq!((old.ev_bias, old.detail, old.visible), (0.0, 1.0, Visible::default()));
        // The former bare-metal switch becomes the real look.
        let mut metal: View3dPrefs = serde_json::from_str(r#"{"metal":true}"#).unwrap();
        metal.migrate();
        assert_eq!((metal.look, metal.metal), (Look::Real, false));
        let mut traced: View3dPrefs = serde_json::from_str(r#"{"path_traced":true}"#).unwrap();
        traced.migrate();
        assert_eq!((traced.renderer, traced.path_traced), (Renderer::Photo, false));
        // The former names of the looks.
        for (name, look) in [("Realistic", Look::Real), ("BlackBody", Look::Real), ("Data", Look::Data)] {
            let p: View3dPrefs = serde_json::from_str(&format!(r#"{{"look":"{name}"}}"#)).unwrap();
            assert_eq!(p.look, look, "{name}");
        }
    }

    /// The first free view shows the camera and the engine, wherever the camera is.
    #[test]
    fn the_free_view_shows_the_camera() {
        use render3d::glam::Vec3;
        let centre = Vec3::new(0.1, 0.0, 0.2);
        for (yaw, pitch, distance) in [(0.0, 0.3, 1.0), (2.0, -0.6, 0.5), (4.0, 1.2, 3.0)] {
            let film = Orbit { target: centre + Vec3::splat(0.03), yaw, pitch, distance, focal_mm: 85.0 }.camera();
            let view = outside(&film, centre).camera();
            let vp = view.projection(1.7) * view.view();
            for p in [film.position, centre] {
                let c = vp * p.extend(1.0);
                assert!(c.w > 0.0 && (c.x / c.w).abs() < 0.8 && (c.y / c.w).abs() < 0.8, "{yaw}: {c}");
            }
        }
    }

    #[test]
    fn the_magic_button_is_undone_at_once() {
        let mut p = View3dPrefs { ev_bias: 1.5, env_yaw_deg: 40.0, section: Section::XRay, lights: vec![Light::default()], ..Default::default() };
        p.choose_hdri("a.hdr".into());
        p.surfaces.iron.roughness = 0.9;
        let before = p.clone();
        p.magic();
        assert!(p.lights.len() > 3 && p.env == EnvPreset::Dark && p.hdri.is_none() && !p.auto_exposure);
        // Settings of their own stay.
        p.focal_mm = 85.0;
        p.lights.clear();
        p.undo_magic(&before);
        assert_eq!(p, View3dPrefs { focal_mm: 85.0, ..before });
    }

    #[test]
    fn photorealistic_images_only_in_the_rendering_workspace() {
        for chosen in [Renderer::Fast, Renderer::Realtime, Renderer::Photo] {
            for freeze in [false, true] {
                assert_ne!(effective_renderer(chosen, freeze, false), Renderer::Photo, "{chosen:?} {freeze}");
            }
        }
        assert_eq!(effective_renderer(Renderer::Realtime, true, true), Renderer::Photo);
        assert_eq!(effective_renderer(Renderer::Photo, false, true), Renderer::Photo);
    }

    #[test]
    fn a_dim_room_lets_the_exposure_follow() {
        let day = View3dPrefs::default();
        let dim = View3dPrefs { dim: true, ..day.clone() };
        // A hundred times less light: 6.64 stops, from the environment and from the lights.
        let meter = EnvMap::preset(EnvPreset::Studio, 64).meter();
        for lights in [Vec::new(), vec![Light { power: 1e5, ..Light::default() }]] {
            let (day, dim) = (View3dPrefs { lights: lights.clone(), ..day.clone() }, View3dPrefs { lights, ..dim.clone() });
            assert!((day.ev100(day.lux(&meter)) - dim.ev100(dim.lux(&meter)) - 100f32.log2()).abs() < 1e-3);
        }
        let stage = Stage { centre: Default::default(), radius: 1.0 };
        assert!((dim.render_settings(500.0, stage).env_intensity - day.env_intensity * DIM).abs() < 1e-6);
    }
}
