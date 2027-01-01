//! PistonForge desktop application (milestone 4, interface redesign of §25.1): workspaces of cards
//! (engine views, instruments, plots, settings, bench, sound), keyboard and gamepad control.

use sim_core::{t, tf};
use std::collections::VecDeque;
use std::time::Instant;

use eframe::egui;
use sim_audio::engine_model::EngineTelemetry;
use sim_core::engine::EngineConfig;
use sim_core::lang::{self, Lang};

mod autosave;
mod bench;
mod calibration;
mod blueprint;
mod camera_rig;
mod cinema;
mod duct_edit;
mod duct_graph;
mod duct_wizard;
mod dyno_pane;
mod ecu_pane;
mod history;
mod host;
mod input;
mod iso;
mod layout;
mod levels;
mod library;
mod lights;
mod live;
mod load_pane;
mod panels;
mod panes;
mod perf;
mod plots;
mod render3d_settings;
mod settings;
mod spectrum;
mod splash;
mod tabs;
mod theme;
mod timeline;
mod ui_kit;
mod view2d;
mod view3d;
mod view_toolbar;

use bench::{Bench, BenchPoint, ConvergenceJob};
use host::Host;
use layout::Workspace;
use ui_kit::fig;
use panes::{HistorySample, ViewKind};
use spectrum::Spectrum;
use view2d::ViewOptions;

/// Sound settings of the output (all non-physical), kept between sessions.
#[derive(Debug, Clone, Copy, serde::Serialize, serde::Deserialize)]
#[serde(default)]
struct SoundPrefs {
    /// Level the loudest full-load point of an engine is brought to, LUFS.
    level_lufs: f32,
    /// Strength of the compressor, %.
    compression: f32,
    /// Gain after the compressor, dB.
    gain_db: f32,
}

impl Default for SoundPrefs {
    fn default() -> Self {
        Self {
            level_lufs: sim_audio::loudness::TARGET_LUFS as f32,
            compression: (100.0 * sim_audio::loudness::COMPRESSION).round() as f32,
            gain_db: 0.0,
        }
    }
}

impl SoundPrefs {
    /// Linear gain after the compressor.
    fn gain(self) -> f32 {
        10f32.powf(self.gain_db / 20.0)
    }
}

/// Small user preferences kept between sessions.
#[derive(Debug, Default, Clone, serde::Serialize, serde::Deserialize)]
struct Prefs {
    /// Preset of the home workspace.
    #[serde(default)]
    home: layout::HomePreset,
    /// Favourite preset files.
    favorites: Vec<String>,
    /// Tachometer of the instruments drawn as a needle dial instead of digits.
    #[serde(default)]
    analog_tach: bool,
    /// 3D view display choices.
    #[serde(default)]
    view3d: view3d::View3dPrefs,
    /// Display of the preset library.
    #[serde(default)]
    library: library::LibraryPrefs,
    #[serde(default)]
    sound: SoundPrefs,
    /// Camera shot of the cinematic mode.
    #[serde(default)]
    shot: render3d::cinema::Shot,
    /// Interface colours.
    #[serde(default)]
    colors: theme::Colors,
    /// Art direction the colours were chosen under ([`ART_DIRECTION`]); 0 in older files.
    #[serde(default)]
    theme_version: u32,
    /// Each card in its own frame with a gap around it, instead of the joined grid.
    #[serde(default)]
    detached_cards: bool,
    /// Interface language. Files written before the choice existed belong to French users.
    #[serde(default = "Language::french")]
    language: Language,
    /// Changes of an engine of the user are written to its file by themselves.
    #[serde(default)]
    auto_save: AutoSave,
}

/// Whether engines are saved automatically: they are, until the user says otherwise.
#[derive(Debug, Clone, Copy, serde::Serialize, serde::Deserialize)]
struct AutoSave(bool);

impl Default for AutoSave {
    fn default() -> Self {
        AutoSave(true)
    }
}

/// Version of the art direction. A preference file from an older one takes its colours once; the choice made
/// afterwards is kept.
const ART_DIRECTION: u32 = 2;

/// Interface language as stored: its ISO 639-1 code. A new user starts with the system's.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Language(Lang);

impl Language {
    fn french() -> Self {
        Language(Lang::Fr)
    }
}

impl Default for Language {
    fn default() -> Self {
        Language(system_language())
    }
}

impl serde::Serialize for Language {
    fn serialize<S: serde::Serializer>(&self, s: S) -> Result<S::Ok, S::Error> {
        s.serialize_str(self.0.code())
    }
}

impl<'de> serde::Deserialize<'de> for Language {
    fn deserialize<D: serde::Deserializer<'de>>(d: D) -> Result<Self, D::Error> {
        Ok(Language(Lang::from_code(&String::deserialize(d)?)))
    }
}

/// Language of the system's interface.
fn system_language() -> Lang {
    #[cfg(windows)]
    {
        #[link(name = "kernel32")]
        unsafe extern "system" {
            fn GetUserDefaultUILanguage() -> u16;
        }
        // SAFETY: no argument and no precondition.
        Lang::from_windows(unsafe { GetUserDefaultUILanguage() })
    }
    #[cfg(target_os = "macos")]
    {
        // An application started from the Finder has no `LANG`: ask for the user's preferred languages,
        // printed as `( "fr-FR", "en-US" )`.
        let out = std::process::Command::new("/usr/bin/defaults").args(["read", "-g", "AppleLanguages"]).output();
        let list = out.map(|o| String::from_utf8_lossy(&o.stdout).into_owned()).unwrap_or_default();
        Lang::from_code(list.trim_start_matches(|c: char| !c.is_ascii_alphabetic()))
    }
    #[cfg(not(any(windows, target_os = "macos")))]
    {
        let v = ["LC_ALL", "LC_MESSAGES", "LANG"].iter().find_map(|k| std::env::var(k).ok().filter(|v| !v.is_empty()));
        Lang::from_code(&v.unwrap_or_default())
    }
}

impl Prefs {
    fn path() -> Option<std::path::PathBuf> {
        layout::config_dir().map(|d| d.join("prefs.json"))
    }

    fn load() -> Self {
        Self::path()
            .and_then(|p| std::fs::read_to_string(p).ok())
            .and_then(|s| serde_json::from_str::<Self>(&s).ok())
            .map(|mut p| {
                p.view3d.migrate();
                p
            })
            .unwrap_or_default()
            .adopt_art_direction()
    }

    /// Gives the colours of the current art direction to preferences made under an older one. Since the first
    /// one, only its default colours are replaced: a set chosen by the user stays.
    fn adopt_art_direction(mut self) -> Self {
        if self.theme_version < ART_DIRECTION {
            if self.theme_version == 0 || self.colors == theme::FORMER_DEFAULT {
                self.colors = theme::Colors::default();
            }
            self.theme_version = ART_DIRECTION;
        }
        self
    }

    /// Writes that change to the file, once: the former file, whose colours may be hand-made, is kept beside it
    /// as `prefs.backup.json`.
    fn keep_former_colors() {
        let Some(path) = Self::path() else { return };
        let Ok(former) = std::fs::read_to_string(&path) else { return };
        if serde_json::from_str::<Self>(&former).is_ok_and(|p| p.theme_version < ART_DIRECTION) {
            let backup = path.with_file_name("prefs.backup.json");
            if (backup.exists() || std::fs::write(&backup, former).is_ok())
                && let Err(e) = Self::load().save()
            {
                eprintln!("{e}");
            }
        }
    }

    fn save(&self) -> Result<(), String> {
        // Tests leave the preferences of the user alone.
        if cfg!(test) {
            return Ok(());
        }
        let p = Self::path().ok_or(t!("no configuration folder"))?;
        if let Some(d) = p.parent() {
            std::fs::create_dir_all(d).map_err(|e| e.to_string())?;
        }
        std::fs::write(
            p,
            serde_json::to_string_pretty(self).map_err(|e| e.to_string())?,
        )
        .map_err(|e| e.to_string())
    }
}

/// Time between two images of the interface: the pace of the telemetry.
const IMAGE_TIME: std::time::Duration = std::time::Duration::from_nanos(1_000_000_000 / 60);

/// When the image after the one drawn at `now`, due at `due`, is due: counted from `due`, not from `now`, or the time it
/// takes to draw would lower the pace. An image drawn before its time (mouse, animations) does not push the next one
/// away, and a late one is not caught up.
fn next_due(due: Instant, now: Instant) -> Instant {
    (due + IMAGE_TIME).clamp(now, now + IMAGE_TIME)
}

/// Seconds of real-time history kept for the scrolling plot.
const HISTORY_SECONDS: f64 = 60.0;

struct App {
    cfg: EngineConfig,
    host: Option<Host>,
    use_audio: bool,
    banner: Option<String>,
    telemetry: Option<EngineTelemetry>,
    view: ViewOptions,
    view_kind: ViewKind,
    workspace: Workspace,
    /// Tab first shown by the cards (`PISTONFORGE_SHOT_TAB`, screenshots).
    shot_tab: usize,
    /// Page of the software settings.
    pref_page: settings::PrefPage,
    /// Boost above ambient of each turbocharger, Pa, smoothed for the display.
    boost: Vec<f64>,
    /// Interface colours changed and not saved yet.
    colors_dirty: bool,
    input: input::InputState,
    /// Control unit workspace.
    ecu_ui: ecu_pane::EcuUi,
    calibration: Option<calibration::Calibration>,
    calibration_options: sim_core::ecu::calibrate::Options,
    /// The simulation is stopped for a calculation; whether it ran before.
    cut: Option<bool>,
    /// Last message about map files (and whether it went well).
    ecu_msg: Option<(bool, String)>,
    settings_filter: Option<&'static str>,
    settings_search: String,
    /// Sub-tab of the ducts settings.
    duct_tab: settings::DuctTab,
    /// Exhaust pipe chosen for a new silencer.
    silencer_site: Option<String>,
    history: VecDeque<HistorySample>,
    prefs: Prefs,
    library: library::Library,
    /// Where the changes of the running engine are written, if it is one of the user's.
    autosave: Option<autosave::Watched>,
    /// Interface context, for the threads that ask for a repaint.
    ctx: Option<egui::Context>,
    last_frame: Instant,
    /// When the next image is due (see [`IMAGE_TIME`]).
    next_image: Instant,
    /// CPU time of one interface frame, ms (smoothed).
    frame_ms: f64,
    muted_all: bool,
    themed: bool,
    /// Width of the control strip on one row, as last drawn.
    strip_width: f32,
    /// Start-up screen, until it has faded away.
    splash: Option<splash::Splash>,
    /// Series shown in the real-time plot.
    rt_series: [bool; 6],
    /// Last parameter hovered or edited in the settings, and when (blueprint highlight).
    param_touch: Option<(String, Instant)>,
    /// Start of the session (blueprint animation clock).
    started: Instant,
    // Time control.
    slow_on: bool,
    slow_exp: f64,
    // Driver.
    throttle: f64,
    load: load_pane::LoadState,
    dyno: dyno_pane::Dyno,
    starter_held: bool,
    auto_start: Option<Instant>,
    // Settings.
    /// Changes of the engine that can be undone.
    history_cfg: history::History,
    settings_error: Option<String>,
    /// What the user should know about the last change of the ducts.
    duct_note: Option<&'static str>,
    duct_view: duct_graph::View,
    /// Connections of the ducts last found within reach of the solver.
    tried_ducts: Vec<sim_core::engine::ducts::DuctLink>,
    duct_wizard: Option<duct_wizard::Wizard>,
    rebuild_pending: bool,
    // Bench.
    bench: Option<Bench>,
    bench_points: Vec<BenchPoint>,
    bench_rpm: (f64, f64, f64),
    bench_best_advance: bool,
    bench_precision: bool,
    bench_msg: Option<String>,
    conv_rpm: f64,
    conv: Option<ConvergenceJob>,
    // Sound.
    gains: Vec<f32>,
    mutes: Vec<bool>,
    solos: Vec<bool>,
    listener: host::Listener,
    /// Fixed gain per engine; off, the calibrated level.
    equalised: bool,
    level: levels::Levels,
    spectrum: Spectrum,
    monitor_buf: Vec<f32>,
    // 3D.
    /// eframe's wgpu device (None in headless tests).
    gpu: Option<eframe::egui_wgpu::RenderState>,
    /// The same device with what is known of it (ray tracing, DLSS).
    render_gpu: Option<render3d::Gpu>,
    view3d: Option<view3d::View3d>,
    /// Pictures of the built-in environments (settings page).
    env_thumbs: Vec<(render3d::EnvPreset, eframe::egui::TextureHandle)>,
    /// Shot preview: film time and the instant it was at, while playing.
    cinema_t: f32,
    cinema_play: Option<(Instant, f32)>,
    cinema_task: Option<cinema::RenderTask>,
    cinema_msg: Option<String>,
    /// Keyframe whose place is being edited.
    cinema_key: Option<usize>,
    /// Shot before the last ready-made move.
    cinema_undo: Option<render3d::cinema::Shot>,
    /// Settings of the 3D view before the Magic button.
    magic_undo: Option<Box<view3d::View3dPrefs>>,
    /// A light or a keyframe was moved: saved once the mouse is released.
    prefs_dragged: bool,
    timeline: timeline::Timeline,
    /// Performance measure in progress.
    perf: Option<perf::Perf>,
}

impl App {
    fn new(cfg: EngineConfig, use_audio: bool) -> Self {
        let load = load_pane::LoadState::new(&cfg);
        let bench_rpm = bench::default_range(&cfg);
        let tried_ducts = cfg.ducts.as_ref().map_or(Vec::new(), |d| d.links.clone());
        let mut app = App {
            throttle: cfg.throttle,
            cfg,
            host: None,
            use_audio,
            banner: None,
            telemetry: None,
            view: ViewOptions::default(),
            view_kind: ViewKind::Cross,
            workspace: Workspace::Home,
            shot_tab: std::env::var("PISTONFORGE_SHOT_TAB").ok().and_then(|v| v.parse().ok()).unwrap_or(0),
            pref_page: settings::PrefPage::default(),
            boost: Vec::new(),
            colors_dirty: false,
            input: input::InputState::new(),
            ecu_ui: ecu_pane::EcuUi::default(),
            calibration: None,
            calibration_options: sim_core::ecu::calibrate::Options { ve: true, advance: false, knock_margin: 2f64.to_radians(), lambda: true },
            cut: None,
            ecu_msg: None,
            settings_filter: None,
            settings_search: String::new(),
            duct_tab: settings::DuctTab::default(),
            silencer_site: None,
            history: VecDeque::new(),
            prefs: {
                let mut prefs = Prefs::load();
                library::adopt_former_favourites(&mut prefs.favorites, library::user_dir().as_deref());
                prefs
            },
            library: library::Library::new(),
            autosave: None,
            ctx: None,
            last_frame: Instant::now(),
            next_image: Instant::now(),
            frame_ms: 0.0,
            muted_all: std::env::args().any(|a| a == "--mute"), // `--mute`: start silent (tests, screenshots)
            themed: false,
            strip_width: 0.0,
            splash: None,
            rt_series: [true; 6],
            param_touch: None,
            started: Instant::now(),
            slow_on: false,
            slow_exp: -3.0,
            load,
            dyno: dyno_pane::Dyno::default(),
            starter_held: false,
            auto_start: None,
            history_cfg: history::History::default(),
            settings_error: None,
            duct_note: None,
            duct_view: duct_graph::View::default(),
            tried_ducts,
            duct_wizard: None,
            rebuild_pending: false,
            bench: None,
            bench_points: Vec::new(),
            bench_rpm,
            bench_best_advance: false,
            bench_precision: false,
            bench_msg: None,
            conv_rpm: 4000.0,
            conv: None,
            gains: Vec::new(),
            mutes: Vec::new(),
            solos: Vec::new(),
            listener: host::Listener::Rider,
            equalised: true,
            level: Default::default(),
            spectrum: Spectrum::new(),
            monitor_buf: Vec::with_capacity(16_384),
            gpu: None,
            render_gpu: None,
            view3d: None,
            env_thumbs: Vec::new(),
            cinema_t: 0.0,
            cinema_play: None,
            cinema_task: None,
            cinema_msg: None,
            cinema_key: None,
            cinema_undo: None,
            magic_undo: None,
            prefs_dragged: false,
            timeline: Default::default(),
            perf: None,
        };
        app.start_host();
        app
    }

    /// Sends the gain of the engine at the listening point to the output.
    fn apply_level(&self) {
        if let Some(h) = &self.host {
            let sound = self.prefs.sound;
            // The engine's gain is measured for the default level.
            let chosen = 10f32.powf((sound.level_lufs - sim_audio::loudness::TARGET_LUFS as f32) / 20.0);
            h.runtime.set_level_gain(self.level.gain(self.listener) * chosen);
            h.runtime.set_compression(sound.compression / 100.0, sound.level_lufs);
        }
    }

    /// (Re)starts the runtime from the current configuration copy.
    fn start_host(&mut self) {
        self.host = None; // shuts the previous runtime down
        self.telemetry = None;
        match Host::start(&self.cfg, self.use_audio, self.listener) {
            Ok(h) => {
                self.banner = h.audio_error.clone();
                let n = h.track_names.len();
                self.gains = vec![1.0; n];
                self.mutes = vec![false; n];
                self.solos = vec![false; n];
                h.runtime.set_master_gain(if self.muted_all { 0.0 } else { self.prefs.sound.gain() });
                h.runtime.set_equalised(self.equalised);
                self.host = Some(h);
                self.apply_level();
            }
            Err(e) => self.banner = Some(tf!("The engine cannot start: {e}")),
        }
        // A saved engine opens even when its circuit makes no sense: say what to correct.
        if let Some(e) = self.cfg.ducts.as_ref().and_then(|d| d.check_circuit(self.cfg.cylinders.len()).err()) {
            self.banner.get_or_insert_with(|| e.to_string());
        }
        self.throttle = self.cfg.throttle;
        self.load.restart();
        self.send_load();
        self.starter_held = false;
        self.auto_start = None;
        self.slow_on = false;
    }

    /// Rebuilds the engine (cold) from the configuration copy and swaps it into the runtime.
    fn rebuild(&mut self) {
        // What the control unit has learned goes on in the new engine.
        self.sync_learned();
        // Ducts wired anew are tried first: some networks are beyond the solver.
        if let Some(d) = self.cfg.ducts.as_ref().filter(|d| d.links != self.tried_ducts) {
            if let Err(e) = sim_core::engine::conversion::try_ducts(&self.cfg) {
                self.settings_error = Some(e);
                return;
            }
            self.tried_ducts = d.links.clone();
        }
        let model = match host::build_model(&self.cfg) {
            Ok(m) => m,
            Err(e) => {
                self.settings_error = Some(e);
                return;
            }
        };
        // The renderer is rebuilt with the model: it depends on the internal rate (a renderer
        // left at the old rate plays the engine too slow or too fast) and on the source layout.
        let renderer = match host::renderer(&model, &self.cfg, self.listener) {
            Ok(r) => r,
            Err(e) => {
                self.settings_error = Some(e);
                return;
            }
        };
        let same_tracks = self.host.as_ref().is_some_and(|h| sim_audio::model::FrameRenderer::track_names(&renderer) == h.track_names);
        match &mut self.host {
            Some(h) if same_tracks => {
                let (geometry, layout, dt) = (model.geometry(), sim_audio::model::SimModel::layout(&model), sim_audio::model::SimModel::dt(&model));
                if let Err(e) = h.runtime.reset_with(model, Box::new(renderer)) {
                    self.settings_error = Some(e.to_string());
                    return;
                }
                h.geometry = geometry;
                h.layout = layout;
                h.dt = dt;
                self.settings_error = None;
                self.rebuild_pending = false;
                self.throttle = self.cfg.throttle;
                self.load.restart();
                self.send_load();
                self.starter_held = false;
                self.auto_start = None;
            }
            // Other tracks (mouths or turbos added or removed): new runtime and mixer.
            _ => {
                self.rebuild_pending = false;
                self.settings_error = None;
                self.start_host();
            }
        }
    }

    fn open_preset(&mut self) {
        let dialog = rfd::FileDialog::new()
            .add_filter(t!("PistonForge engine"), &[library::EXTENSION, "toml"]);
        if let Some(path) = dialog.pick_file() {
            self.open_preset_path(&path.to_string_lossy());
        }
    }

    /// Loads a preset file and restarts the engine.
    fn open_preset_path(&mut self, path: &str) {
        // Before reading: the file asked for may be the one of the running engine.
        self.autosave_now();
        match host::load_config(path) {
            Ok(cfg) => {
                self.cfg = cfg;
                // Vehicle and torques of the size of this engine; the kind of load stays.
                let mode = self.load.mode;
                self.load = load_pane::LoadState::new(&self.cfg);
                self.load.mode = mode;
                self.settings_error = None;
                self.rebuild_pending = false;
                self.history.clear();
                self.history_cfg = history::History::default();
                self.duct_note = None;
                self.duct_view = duct_graph::View::default();
                self.tried_ducts = self.cfg.ducts.as_ref().map_or(Vec::new(), |d| d.links.clone());
                self.duct_wizard = None;
                self.ecu_ui.forget();
                (self.calibration, self.ecu_msg) = (None, None);
                self.bench_points.clear();
                self.bench = None;
                self.forget_dyno();
                self.bench_rpm = bench::default_range(&self.cfg);
                self.library.opened(path, self.ctx.as_ref());
                self.watch_engine(path);
                self.level.find(std::path::Path::new(path), true, self.use_audio);
                self.start_host();
            }
            Err(e) => {
                self.library.failed(e.clone());
                self.settings_error = Some(e);
            }
        }
    }

    /// Keyboard and gamepad (architecture §25.1).
    fn handle_input(&mut self, ctx: &egui::Context) {
        let now = Instant::now();
        let dt = now.duration_since(self.last_frame).as_secs_f64().min(0.1);
        self.last_frame = now;
        self.history_keys(ctx);
        let cmds = self.input.update(ctx, dt, self.throttle);
        if let Some(t) = cmds.throttle {
            self.throttle = t;
            self.cfg.throttle = t;
            self.send(sim_audio::model::ModelCommand::Throttle(t));
        }
        if let Some(st) = cmds.starter {
            self.send(sim_audio::model::ModelCommand::Starter(st));
        }
        for a in cmds.pressed {
            self.do_action(a);
        }
    }

    /// One-shot actions of the keyboard and gamepad.
    fn do_action(&mut self, a: input::Action) {
        use input::Action;
        use sim_audio::runtime::{ModeKind, SpeedMode, StepAmount};
        if let Action::GearUp | Action::GearDown = a {
            return self.shift(a == Action::GearUp);
        }
        // Time stands still during a calculation.
        if self.is_computing() && matches!(a, Action::Pause | Action::Slow | Action::StepDegree | Action::StepCycle | Action::CycleStart) {
            return;
        }
        let Some(h) = &mut self.host else { return };
        match a {
            Action::Ignition => {
                let on = self
                    .telemetry
                    .as_ref()
                    .map(|t| t.snapshot.ignition)
                    .unwrap_or(true);
                let _ = h
                    .runtime
                    .send(sim_audio::model::ModelCommand::Ignition(!on));
            }
            Action::Pause => {
                let paused = h.runtime.stats().mode == ModeKind::Pause;
                let _ = h.runtime.set_mode(if paused {
                    SpeedMode::RealTime
                } else {
                    SpeedMode::Pause
                });
            }
            Action::Slow => {
                self.slow_on = !self.slow_on;
                let k = 10f64.powf(self.slow_exp).clamp(1e-5, 0.999);
                let _ = h.runtime.set_mode(if self.slow_on {
                    SpeedMode::SlowMotion { k }
                } else {
                    SpeedMode::RealTime
                });
            }
            Action::StepDegree => {
                let _ = h.runtime.step(StepAmount::CrankDegrees(1.0));
            }
            Action::StepCycle => {
                let _ = h.runtime.step(StepAmount::Cycles(1));
            }
            Action::CycleStart => {
                let _ = h.runtime.rewind_to_cycle_start(0);
            }
            Action::MuteAll => {
                self.muted_all = !self.muted_all;
                h.runtime
                    .set_master_gain(if self.muted_all { 0.0 } else { self.prefs.sound.gain() });
            }
            _ => {}
        }
    }

    /// Appends the current state to the scrolling history.
    fn sample_history(&mut self) {
        let Some(t) = &self.telemetry else { return };
        let s = &t.snapshot;
        self.ecu_ui.sample(s.time, s.omega, s.ecu.as_ref());
        if self.history.back().is_some_and(|h| s.time <= h.t) {
            if self.history.back().is_some_and(|h| s.time < h.t - 1.0) {
                self.history.clear(); // rewound or rebuilt
            } else {
                return;
            }
        }
        let last = s.last_cycle.as_ref();
        self.history.push_back(HistorySample {
            t: s.time,
            rpm: s.omega * 60.0 / std::f64::consts::TAU,
            power: last.map(|r| r.power / 1e3).unwrap_or(0.0),
            torque: last.map(|r| r.torque).unwrap_or(0.0),
            coolant: s.coolant.unwrap_or(s.head) - 273.15,
            oil: s.oil - 273.15,
            road_speed: s.load.vehicle.map(|v| v.0 * 3.6),
        });
        while self
            .history
            .front()
            .is_some_and(|h| s.time - h.t > HISTORY_SECONDS)
        {
            self.history.pop_front();
        }
    }

    /// Drains telemetry (keeps the newest) and feeds the analysers.
    fn poll(&mut self) {
        if let Some(h) = &mut self.host {
            if let Some(t) = h.runtime.try_telemetry() {
                self.telemetry = Some(t);
            }
        }
        self.update_boost();
        self.tick_load();
        self.tick_dyno();
        self.feed_spectrum();
        self.poll_calibration();
        if let Some(b) = &mut self.bench {
            self.bench_points = b.poll().to_vec();
        }
        self.cut_simulation();
    }

    /// A bench sweep, a calibration or a convergence study is under way.
    fn is_computing(&self) -> bool {
        self.calibration.as_ref().is_some_and(calibration::Calibration::is_running) || self.bench.as_ref().is_some_and(Bench::is_running) || self.conv.as_ref().is_some_and(ConvergenceJob::is_running)
    }

    /// Nothing else that needs the processor may start now.
    fn is_occupied(&self) -> bool {
        self.is_computing() || self.dyno.is_busy()
    }

    /// Keeps the simulation stopped during a calculation, whoever started it again (a rebuilt engine runs at once),
    /// and gives it back as it was.
    fn cut_simulation(&mut self) {
        use sim_audio::runtime::{ModeKind, SpeedMode};
        let computing = self.is_computing();
        let slow = SpeedMode::SlowMotion { k: 10f64.powf(self.slow_exp).clamp(1e-5, 0.999) };
        let Some(h) = &mut self.host else { return };
        let running = !matches!(h.runtime.stats().mode, ModeKind::Pause | ModeKind::Step);
        if computing {
            self.cut.get_or_insert(running);
            if running {
                let _ = h.runtime.set_mode(SpeedMode::Pause);
            }
        } else if self.cut.take() == Some(true) {
            let _ = h.runtime.set_mode(if self.slow_on { slow } else { SpeedMode::RealTime });
        }
    }

    /// Boost of each turbocharger: gas pressure in the pipe cell at the compressor outlet, above
    /// ambient. Low-pass at 0.15 s for a readable number (display only).
    fn update_boost(&mut self) {
        use sim_core::engine::snapshot::LinkGeom;
        let (Some(h), Some(t)) = (&self.host, &self.telemetry) else { return };
        let snap = &t.snapshot;
        self.boost.resize(snap.turbos.len(), f64::NAN);
        let dt = self.last_frame.elapsed().as_secs_f64().clamp(0.0, 0.2);
        for l in &h.geometry.links {
            let LinkGeom::Turbo { turbo, turbine: false, b, .. } = l else { continue };
            let cells = snap.pipes.get(b.0);
            let cell = cells.and_then(|c| if b.1 { c.last() } else { c.first() });
            if let (Some(v), Some(c)) = (self.boost.get_mut(*turbo), cell) {
                let p = c.p - self.cfg.ambient_pressure;
                *v = if v.is_finite() { *v + (p - *v) * (1.0 - (-dt / 0.15).exp()) } else { p };
            }
        }
    }

    /// Feeds the spectrum analyser with the output mix.
    fn feed_spectrum(&mut self) {
        self.monitor_buf.clear();
        if let Some(h) = &mut self.host {
            h.runtime.try_monitor(&mut self.monitor_buf);
        }
        self.spectrum.push(&self.monitor_buf);
    }

    fn draw(&mut self, root: &mut egui::Ui) {
        let ctx = &root.ctx().clone();
        if !self.themed {
            // Fonts take effect at the next frame: draw nothing with them before.
            theme::apply(ctx, &self.prefs.colors);
            self.themed = true;
            ctx.request_repaint();
            return;
        }
        self.ctx.get_or_insert_with(|| ctx.clone());
        self.dev_shot(ctx);
        let frame_start = Instant::now();
        self.poll();
        let loaded = self.preload(ctx);
        // The keys do not drive an engine still hidden by the start-up screen.
        if self.splash.as_ref().is_none_or(splash::Splash::leaving) {
            self.handle_input(ctx);
        }
        self.tick_auto_start();
        self.sample_history();
        egui::Panel::top("nav")
            .exact_size(52.0)
            .frame(
                egui::Frame::new()
                    .fill(theme::card())
                    .inner_margin(egui::Margin::symmetric(theme::MARGIN as i8, 0)),
            )
            .show(root, |ui| self.nav_bar(ui));
        // One rule above the whole bottom bar, none inside it.
        egui::Panel::bottom("status")
            .exact_size(28.0)
            .show_separator_line(false)
            .frame(
                egui::Frame::new()
                    .fill(theme::card())
                    .inner_margin(egui::Margin::symmetric(16, 3)),
            )
            .show(root, |ui| self.status_bar(ui));
        // A window too narrow for the whole strip gets it on two rows, rather than cut.
        let two_rows = self.strip_width > ctx.content_rect().width() - 2.0 * theme::MARGIN;
        egui::Panel::bottom("controls")
            .exact_size(if two_rows { 94.0 } else { 54.0 })
            .frame(
                egui::Frame::new()
                    .fill(theme::card())
                    .inner_margin(egui::Margin::symmetric(16, 7)),
            )
            .show(root, |ui| {
                egui::ScrollArea::horizontal().id_salt("control_strip").show(ui, |ui| self.control_strip(ui, two_rows));
            });
        egui::CentralPanel::default()
            .frame(egui::Frame::new().fill(theme::bg()))
            .show(root, |ui| {
                if let Some(b) = &self.banner {
                    ui.colored_label(theme::bad(), b);
                }
                if let Some(e) = self.telemetry.as_ref().and_then(|t| t.error.as_ref()) {
                    ui.colored_label(theme::bad(), tf!("Simulation stopped: {e}"));
                }
                self.cards(ui);
            });
        self.library_dialogs(ctx);
        self.duct_wizard_window(ctx);
        let (now, held) = ctx.input(|i| (i.time, i.pointer.any_down()));
        self.tick_autosave(now, held);
        if self.splash.as_mut().is_some_and(|s| s.show(ctx, loaded)) {
            self.splash = None;
        }
        let ms = frame_start.elapsed().as_secs_f64() * 1e3;
        self.frame_ms += 0.1 * (ms - self.frame_ms);
        // Telemetry arrives at about 60 Hz: drawing faster (high-refresh screens) only takes CPU
        // from the simulation. Input and animations still repaint at once (egui does it), and the
        // path tracer asks for its own repaints while it refines.
        if perf::free_running() {
            ctx.request_repaint();
        } else {
            let now = Instant::now();
            self.next_image = next_due(self.next_image, now);
            // No pause at all would ask for two images.
            ctx.request_repaint_after((self.next_image - now).max(std::time::Duration::from_millis(1)));
        }
        if let Some(p) = &mut self.perf {
            if loaded >= 1.0 {
                p.mark("3D ready");
            }
            let live = self.view3d.as_ref().and_then(|v| v.live_info.clone()).and_then(Result::ok);
            if p.image(ms, self.splash.is_some(), self.host.as_ref().map(|h| h.runtime.stats()), live) {
                self.perf = None;
                ctx.send_viewport_cmd(egui::ViewportCommand::Close);
            }
        }
    }

    /// Builds the 3D model behind the start-up screen. Returns the share of the work done.
    fn preload(&mut self, ctx: &egui::Context) -> f32 {
        if self.splash.is_none() {
            return 1.0;
        }
        let (Some(rs), Some(h)) = (&self.gpu, &self.host) else { return 1.0 };
        let view = self.view3d.get_or_insert_with(|| view3d::View3d::new(rs, self.render_gpu.clone()));
        view.preload(ctx, &self.prefs.view3d, &h.geometry)
    }

    /// Development screenshots for interface checks: `PISTONFORGE_SHOT=<file.png>` saves the window
    /// after `PISTONFORGE_SHOT_FRAMES` frames (default 150) and quits. `PISTONFORGE_SHOT_WS` selects the
    /// workspace by its label, `PISTONFORGE_SHOT_HOME` the preset of the home one, `PISTONFORGE_SHOT_GROUP` the settings category, `PISTONFORGE_SHOT_TAB=n` the
    /// tab shown by the cards (0 first), `PISTONFORGE_SHOT_VIEW=<3d|cross|head|wheel|ducts|all>`
    /// the engine view, `PISTONFORGE_SHOT_SET=id=value;…` parameters (SI) applied with a rebuild,
    /// `PISTONFORGE_SHOT_LIB=n` the display of the library (0 to 3), `PISTONFORGE_SHOT_HOVER=v2_4t_si.toml`
    /// the engine under the pointer there, `PISTONFORGE_SHOT_SIZE=1000x700` the window size.
    /// `PISTONFORGE_SHOT_PICK=<pipe>[:left|right]` opens the panel of an element of the ducts.
    /// `PISTONFORGE_SHOT_SPLASH` keeps the start-up screen, left out of the screenshots otherwise.
    fn dev_shot(&mut self, ctx: &egui::Context) {
        // The measuring mode is set up by the same variables, without a picture.
        let path = std::env::var("PISTONFORGE_SHOT").ok();
        if path.is_none() && self.perf.is_none() {
            return;
        }
        let frame = ctx.cumulative_frame_nr();
        if frame == 2 {
            if let Ok(ws) = std::env::var("PISTONFORGE_SHOT_WS") {
                if let Some(w) = Workspace::ALL.iter().find(|w| w.label() == ws) {
                    self.workspace = *w;
                }
            }
            if let Ok(h) = std::env::var("PISTONFORGE_SHOT_HOME") {
                // Not `show_home`: a screenshot leaves the preferences as they are.
                if let Some(&p) = layout::HomePreset::ALL.iter().find(|p| p.label() == h) {
                    self.prefs.home = p;
                }
            }
            if let Ok(g) = std::env::var("PISTONFORGE_SHOT_PAGE") {
                if let Some(p) = settings::PrefPage::ALL.iter().find(|p| p.label() == g) {
                    self.pref_page = *p;
                }
            }
            if let Some(t) = std::env::var("PISTONFORGE_SHOT_THEME").ok().and_then(|n| theme::THEMES.iter().find(|t| t.0.contains(&n.as_str()))) {
                theme::set_colors(ctx, &t.1);
            }
            // `PISTONFORGE_SHOT_WIZARD=n` opens the wizard of duct plans at step n (0 to 3).
            if let Some(step) = std::env::var("PISTONFORGE_SHOT_WIZARD").ok().and_then(|v| v.parse().ok()) {
                self.open_duct_wizard();
                if let Some(w) = &mut self.duct_wizard {
                    w.go(&self.cfg, step);
                }
            }
            if let Ok(g) = std::env::var("PISTONFORGE_SHOT_GROUP") {
                let groups = settings::config_groups(&sim_core::params::registry(&self.cfg));
                self.settings_filter = groups.into_iter().find(|x| *x == g);
            }
            if let Some(v) = std::env::var("PISTONFORGE_SHOT_LIB").ok().and_then(|v| v.parse::<usize>().ok()).and_then(|i| library::View::ALL.get(i).copied()) {
                self.prefs.library.view = v;
            }
            self.library.shot_hover = std::env::var("PISTONFORGE_SHOT_HOVER").ok();
            if let Some((w, h)) = std::env::var("PISTONFORGE_SHOT_SIZE").ok().and_then(|v| v.split_once('x').and_then(|(w, h)| Some((w.parse().ok()?, h.parse().ok()?)))) {
                ctx.send_viewport_cmd(egui::ViewportCommand::InnerSize(egui::vec2(w, h)));
            }
            if let Ok(v) = std::env::var("PISTONFORGE_SHOT_VIEW") {
                let views = [("3d", ViewKind::Scene3d), ("cross", ViewKind::Cross), ("head", ViewKind::Head), ("wheel", ViewKind::Wheel), ("ducts", ViewKind::Ducts), ("all", ViewKind::All)];
                if let Some(&(_, kind)) = views.iter().find(|x| x.0 == v) {
                    self.view_kind = kind;
                }
            }
            if let Ok(name) = std::env::var("PISTONFORGE_SHOT_PICK") {
                self.duct_view.shot(&name);
            }
            if std::env::var_os("PISTONFORGE_SHOT_SILENCERS").is_some() {
                self.duct_tab = settings::DuctTab::Silencers;
            }
            // `id=value;id=value` in SI, then a rebuild.
            if let Ok(set) = std::env::var("PISTONFORGE_SHOT_SET") {
                for kv in set.split(';').filter(|x| !x.is_empty()) {
                    if let Some((id, v)) = kv.split_once('=') {
                        if let Ok(v) = v.trim().parse::<f64>() {
                            self.apply_param(id.trim(), v);
                        }
                    }
                }
                self.rebuild();
            }
        }
        // Engine running at `PISTONFORGE_SHOT_RUN` rpm, wide open; bare metals with `PISTONFORGE_SHOT_METAL`;
        // a short bench with `PISTONFORGE_SHOT_BENCH`.
        if frame == 4 {
            if let Some(rpm) = std::env::var("PISTONFORGE_SHOT_RUN").ok().and_then(|v| v.parse::<f64>().ok()) {
                use sim_audio::model::ModelCommand;
                self.throttle = 1.0;
                self.send(ModelCommand::Throttle(1.0));
                self.send(ModelCommand::Ignition(true));
                self.send(ModelCommand::HoldSpeed(Some(rpm * std::f64::consts::TAU / 60.0)));
            }
            // `PISTONFORGE_SHOT_LOAD=<Frein|Véhicule>`: that load, engine started wide open; `Banc`: automatic dyno sequence.
            if let Ok(l) = std::env::var("PISTONFORGE_SHOT_LOAD") {
                use sim_audio::model::ModelCommand;
                self.load.mode = if l == "Véhicule" { load_pane::LoadMode::Vehicle } else { load_pane::LoadMode::Dyno };
                if l == "Banc" {
                    self.load.control = load_pane::DynoControl::Sequence;
                    self.start_dyno();
                } else {
                    self.load.control = load_pane::DynoControl::Torque;
                    self.throttle = 1.0;
                    self.send(ModelCommand::Throttle(1.0));
                    self.send(ModelCommand::HoldSpeed(Some(300.0)));
                    self.send_load();
                }
            }
            // `PISTONFORGE_SHOT_MAGIC`: as after the Magic button, its first light selected.
            if std::env::var_os("PISTONFORGE_SHOT_MAGIC").is_some() {
                self.magic_undo = Some(Box::new(self.prefs.view3d.clone()));
                self.prefs.view3d.magic();
                if let Some(v) = &mut self.view3d {
                    v.lights.selected = Some(0);
                    v.frame_lights(&self.prefs.view3d.lights);
                }
            }
            if std::env::var_os("PISTONFORGE_SHOT_METAL").is_some() {
                self.prefs.view3d.look = render3d::Look::Real;
            }
            if std::env::var_os("PISTONFORGE_SHOT_BENCH").is_some() {
                self.bench = Some(Bench::start(self.cfg.clone(), vec![2000.0, 3500.0, 5000.0, 6500.0], false));
            }
        }
        let frames = std::env::var("PISTONFORGE_SHOT_FRAMES").ok().and_then(|f| f.parse().ok()).unwrap_or(150u64);
        // `PISTONFORGE_SHOT_FREE`: the rendering workspace seen from outside its camera.
        if frame + 25 == frames && std::env::var_os("PISTONFORGE_SHOT_FREE").is_some()
            && let Some(v) = &mut self.view3d
        {
            v.look_from(view3d::Eye::Free, &self.prefs.view3d);
        }
        if frame == frames && let Some(path) = path {
            let ctx2 = ctx.clone();
            ctx.send_viewport_cmd(egui::ViewportCommand::Screenshot(egui::ScreenshotCallback::new(move |img| {
                let [w, h] = img.resolution();
                let bytes: Vec<u8> = img.pixels().iter().flat_map(|c| c.to_array()).collect();
                let _ = image::save_buffer(&path, &bytes, w as u32, h as u32, image::ExtendedColorType::Rgba8);
                ctx2.send_viewport_cmd(egui::ViewportCommand::Close);
            })));
        }
    }

    fn nav_bar(&mut self, ui: &mut egui::Ui) {
        use egui_phosphor::regular as ic;
        let full = ui.max_rect();
        ui.horizontal_centered(|ui| {
            let (mark, _) = ui.allocate_exact_size(egui::vec2(34.0, 21.0), egui::Sense::hover());
            ui_kit::logo(ui.painter(), mark.left_center(), mark.height(), theme::text());
            ui.add_space(4.0);
            ui.label(theme::kicker("PistonForge", 13.0, theme::text()));
            ui.label(egui::RichText::new(concat!("v", env!("CARGO_PKG_VERSION"))).size(theme::SMALL).color(theme::muted()));
            ui.add_space(32.0);
            ui.spacing_mut().item_spacing.x = 0.0;
            // Workspace tabs as the links of the web site: words alone, grey, light when chosen.
            // The tabs share the room left of the sound button and the menu: less padding in a narrow window, then
            // icons alone.
            let room = full.max.x - ui.cursor().min.x - 140.0;
            let galleys = |ui: &egui::Ui, names: bool| Workspace::ALL.map(|w| ui.painter().layout_no_wrap(if names || self.workspace == w { w.label().to_string() } else { w.icon().to_string() }, theme::font(14.0), egui::Color32::PLACEHOLDER));
            let pad = |g: &[std::sync::Arc<egui::Galley>]| (room - g.iter().map(|g| g.size().x).sum::<f32>()) / g.len() as f32;
            let mut tabs = galleys(ui, true);
            if pad(&tabs) < 14.0 {
                tabs = galleys(ui, false);
            }
            let pad = pad(&tabs).clamp(10.0, 30.0);
            for (w, galley) in Workspace::ALL.into_iter().zip(tabs) {
                let sel = self.workspace == w;
                let width = galley.size().x + pad;
                let (r, resp) = ui.allocate_exact_size(egui::vec2(width, full.height()), egui::Sense::click());
                let col = if sel || resp.hovered() { theme::text() } else { theme::muted() };
                ui.painter().galley(r.center() - galley.size() / 2.0, galley, col);
                if resp.on_hover_text(w.label()).on_hover_cursor(egui::CursorIcon::PointingHand).clicked() {
                    self.workspace = w;
                }
            }
            ui.spacing_mut().item_spacing.x = 8.0;
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                ui.menu_button(egui::RichText::new(tf!("{}  Menu", ic::LIST)).size(14.0), |ui| {
                    if ui.button(tf!("{}  Open a preset…", ic::FOLDER_OPEN)).clicked() {
                        ui.close();
                        self.open_preset();
                    }
                    if ui.button(tf!("{}  Save the engine as…", ic::FLOPPY_DISK)).clicked() {
                        ui.close();
                        self.ask_save();
                    }
                    if ui.button(tf!("{}  Reset the engine (cold start)", ic::ARROWS_CLOCKWISE)).clicked() {
                        ui.close();
                        self.rebuild();
                    }
                    ui.separator();
                    if ui.button(tf!("{}  Quit", ic::SIGN_OUT)).clicked() {
                        ui.ctx().send_viewport_cmd(egui::ViewportCommand::Close);
                    }
                });
                let mute_icon = if self.muted_all { ic::SPEAKER_SLASH } else { ic::SPEAKER_HIGH };
                if crate::ui_kit::icon_button(ui, mute_icon, t!("Mute / unmute"), self.muted_all).clicked() {
                    self.do_action(input::Action::MuteAll);
                }
                if self.rebuild_pending && ui.button(egui::RichText::new(tf!("{}  Apply the settings", ic::ARROWS_CLOCKWISE)).color(theme::warn())).clicked() {
                    self.rebuild();
                }
            });
        });
    }

    fn status_bar(&mut self, ui: &mut egui::Ui) {
        let stats = self.host.as_ref().map(|h| h.runtime.stats());
        let err = self.telemetry.as_ref().and_then(|t| t.error.as_ref()).is_some();
        // Grey words set apart by space; a colour only where something asks for attention.
        let grey = |t: String| egui::RichText::new(t).size(theme::SMALL).color(theme::muted());
        ui.horizontal_centered(|ui| {
            ui.spacing_mut().item_spacing.x = 22.0;
            let (col, txt) = match (&stats, err) {
                (_, true) => (theme::bad(), t!("Simulation stopped")),
                _ if self.is_computing() => (theme::warn(), t!("Stopped during the calculation")),
                (Some(s), _) => match s.mode {
                    sim_audio::runtime::ModeKind::Pause => (theme::warn(), t!("Paused")),
                    sim_audio::runtime::ModeKind::Maximum => (theme::accent(), t!("Maximum speed")),
                    sim_audio::runtime::ModeKind::SlowMotion => (theme::accent(), t!("Slow motion")),
                    _ => (theme::good(), t!("Simulation running")),
                },
                (None, _) => (theme::muted(), t!("No engine")),
            };
            let (r, _) = ui.allocate_exact_size(egui::vec2(6.0, 6.0), egui::Sense::hover());
            ui.painter().circle_filled(r.center(), 3.0, col);
            ui.add_space(-14.0);
            ui.label(grey(txt.to_string()));
            // Right-hand items first; the engine name takes what is left, truncated.
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                if let Some(s) = &stats {
                    let t = s.sim_time;
                    ui.label(grey(tf!("Time: {:02}:{:02}:{:04.1}", (t / 3600.0) as u64, ((t / 60.0) as u64) % 60, t % 60.0)));
                    ui.label(grey(tf!("× {} real time", fig(s.rtf_achieved, 5, 2))));
                    // Load of the simulation thread: near 100 % in real time, it barely keeps up and
                    // the sound breaks up.
                    let busy = s.mode == sim_audio::runtime::ModeKind::RealTime && s.sim_load > 0.97;
                    let load = grey(tf!("Load {} %", fig(100.0 * s.sim_load, 3, 0)));
                    ui.label(if busy { load.color(theme::warn()) } else { load })
                        .on_hover_text(tf!("{}\n\nOne image of the interface: {:.1} ms of computation (graphics card not included).",
                            if busy {
                                t!("The simulation no longer keeps up with real time: the sound breaks up. Lower the internal rate, enlarge the duct cells or adjust the computing threads (Simulation settings), or close other programs.")
                            } else {
                                t!("Share of the time the simulation thread computes (the rest of the time it waits for the sound card).")
                            },
                            self.frame_ms
                        ));
                }
                ui.label(grey(format!("{:.0} hPa", self.cfg.ambient_pressure / 100.0)));
                if let Some(c) = self.telemetry.as_ref().and_then(|t| t.snapshot.coolant) {
                    ui.label(grey(tf!("Coolant: {} °C", fig(c - 273.15, 3, 0))));
                }
                ui.label(grey(tf!("Air: {} °C", fig(self.cfg.ambient_temperature - 273.15, 3, 0))));
                if let Some(p) = &self.input.pad_name {
                    ui.label(grey(p.clone()));
                }
                ui.with_layout(egui::Layout::left_to_right(egui::Align::Center), |ui| {
                    ui.add(egui::Label::new(grey(library::display_name(&self.cfg.name))).truncate());
                });
            });
        });
    }
}

impl eframe::App for App {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        if self.level.poll() {
            self.apply_level();
        }
        self.draw(ui);
    }

    fn clear_color(&self, visuals: &egui::Visuals) -> [f32; 4] {
        // Black from the first image, before the theme is applied.
        if self.splash.is_some() { [0.0, 0.0, 0.0, 1.0] } else { visuals.window_fill().to_normalized_gamma_f32() }
    }

    fn on_exit(&mut self) {
        self.autosave_now();
        if let Some(h) = &mut self.host {
            h.runtime.shutdown();
        }
    }
}

/// Icon of the window and of the task bar: the favicon of the web site.
fn window_icon() -> egui::IconData {
    match image::load_from_memory_with_format(include_bytes!("../assets/logo/icon.png"), image::ImageFormat::Png) {
        Ok(i) => {
            let i = i.into_rgba8();
            egui::IconData { width: i.width(), height: i.height(), rgba: i.into_raw() }
        }
        Err(_) => egui::IconData::default(),
    }
}

fn main() -> eframe::Result<()> {
    let mut perf = perf::Perf::from_env();
    layout::adopt_former_config();
    // Screenshots leave the preferences of the user as they are.
    if std::env::var_os("PISTONFORGE_SHOT").is_none() {
        Prefs::keep_former_colors();
    }
    lang::set(Prefs::load().language.0);
    // Optional arguments: a preset file, and `--mute` to start silent.
    let preset = std::env::args()
        .skip(1)
        .find(|a| !a.starts_with("--"))
        .unwrap_or_else(host::default_preset);
    let cfg = host::load_config(&preset).unwrap_or_else(|e| {
        eprintln!("{e}");
        std::process::exit(1)
    });
    let mut options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default().with_inner_size([1500.0, 900.0]).with_icon(window_icon()),
        // wgpu (Direct3D 12 / Vulkan / Metal): the default OpenGL backend left the window blank on
        // some Windows drivers.
        renderer: eframe::Renderer::Wgpu,
        ..Default::default()
    };
    if perf::free_running() {
        options.wgpu_options.surface.present_mode = eframe::wgpu::PresentMode::AutoNoVsync;
    }
    // One device for the interface and the 3D view, made here to have hardware ray tracing on it.
    let mut render_gpu = None;
    match render3d::gpu::GpuSetup::new() {
        Ok(s) => {
            render_gpu = Some(s.gpu.clone());
            options.wgpu_options.wgpu_setup = eframe::egui_wgpu::WgpuSetup::Existing(eframe::egui_wgpu::WgpuSetupExisting {
                instance: s.instance,
                adapter: s.adapter,
                device: s.gpu.device,
                queue: s.gpu.queue,
            });
        }
        // eframe then tries by itself and reports what is wrong.
        Err(e) => eprintln!("{e}"),
    }
    eframe::run_native(
        "PistonForge",
        options,
        Box::new(|cc| {
            let mut app = App::new(cfg, true);
            if let Some(p) = &mut perf {
                p.mark("engine ready");
            }
            app.perf = perf;
            app.library.opened(&preset, None);
            app.level.find(std::path::Path::new(&preset), true, true);
            app.apply_level();
            theme::apply(&cc.egui_ctx, &app.prefs.colors);
            app.gpu = cc.wgpu_render_state.clone();
            app.render_gpu = render_gpu;
            let shot = std::env::var_os("PISTONFORGE_SHOT").is_some() && std::env::var_os("PISTONFORGE_SHOT_SPLASH").is_none();
            app.splash = (!shot).then(splash::Splash::new);
            Ok(Box::new(app))
        }),
    )
}

#[cfg(test)]
pub(crate) mod tests {
    /// A frame without a painter. egui asks to clear the textures that are not uploaded (debug builds panic on
    /// dropping them).
    pub(crate) fn run_ui(ctx: &egui::Context, input: egui::RawInput, ui: impl FnMut(&mut egui::Ui)) -> egui::FullOutput {
        let mut out = ctx.run_ui(input, ui);
        out.textures_delta.clear();
        out
    }

    use super::*;

    #[test]
    fn images_drawn_early_never_put_the_next_one_off() {
        let start = Instant::now();
        let ms = |t: u64| start + std::time::Duration::from_millis(t);
        // A minute at 144 images/s, as during the start-up film or while the mouse moves.
        let due = (0..8640).fold(start, |due, k| next_due(due, ms(k * 7)));
        assert!(due <= ms(8639 * 7) + IMAGE_TIME);
        // On time: 60 images/s whatever the drawing took. After a stop: at once, without catching up.
        assert_eq!(next_due(start, ms(5)), start + IMAGE_TIME);
        assert_eq!(next_due(start, ms(500)), ms(500));
    }

    /// Cam settings reach the drawn geometry without « Apply », undo included.
    #[test]
    fn cam_settings_reshape_the_views_at_once() {
        let cfg = host::load_config(&host::default_preset()).expect("preset");
        let mut app = App::new(cfg, false);
        let drawn = |app: &App| app.host.as_ref().unwrap().geometry.clone();
        let before = drawn(&app);
        let lift = app.cfg.intake_law.max_lift.si();
        app.apply_param("valves.intake_max_lift", lift - 2e-3);
        let after = drawn(&app);
        assert!(!app.rebuild_pending);
        assert_ne!(after.lift_curves, before.lift_curves);
        assert!(after.same_but_cams(&before));
        assert_eq!(after, host::build_model(&app.cfg).unwrap().geometry());
        app.step_history(false);
        assert_eq!(drawn(&app), before);
    }

    #[test]
    fn headless_smoke() {
        let cfg = host::load_config(&host::default_preset()).expect("preset");
        let mut app = App::new(cfg, false);
        assert!(app.host.is_some(), "{:?}", app.banner);
        let ctx = egui::Context::default();
        for w in Workspace::ALL {
            app.workspace = w;
            for _ in 0..2 {
                let _ = run_ui(&ctx, egui::RawInput::default(), |ui| app.draw(ui));
                std::thread::sleep(std::time::Duration::from_millis(30));
            }
        }
        // Every pane draws without panicking.
        for p in layout::Pane::ALL {
            let _ = run_ui(&ctx, egui::RawInput::default(), |ui| {
                egui::CentralPanel::default().show(ui, |ui| app.pane(ui, p));
            });
        }
        // Every page of the software settings.
        app.workspace = Workspace::Preferences;
        for page in settings::PrefPage::ALL {
            app.pref_page = page;
            let _ = run_ui(&ctx, egui::RawInput::default(), |ui| app.draw(ui));
        }
        // A hot change and a rebuild go through without error.
        app.apply_param("controls.throttle", 0.3);
        assert!(app.settings_error.is_none(), "{:?}", app.settings_error);
        app.apply_param("geometry.bore", 0.085);
        app.rebuild();
        assert!(app.settings_error.is_none(), "{:?}", app.settings_error);
        // Changing the internal rate rebuilds the renderer at the new rate (it used to stay at the
        // old one: the engine then played an octave off).
        for mult in [2.0, 0.5, 1.0] {
            app.apply_param("simulation.rate_multiplier", mult);
            app.rebuild();
            assert!(app.settings_error.is_none(), "{:?}", app.settings_error);
            let h = app.host.as_ref().unwrap();
            assert!((h.dt * mult * 48.0e3 - 1.0).abs() < 1e-9, "model dt {} for x{mult}", h.dt);
            let fs = h.runtime.renderer_rate_hz().expect("rate");
            assert!((fs * h.dt - 1.0).abs() < 1e-9, "renderer {fs} Hz, model dt {}", h.dt);
        }
    }
    /// Changing the preset of the home workspace only changes what is shown: the same engine goes on running,
    /// with its settings.
    #[test]
    fn a_home_preset_keeps_the_engine_and_its_settings() {
        let mut app = App::new(host::load_config(&host::default_preset()).expect("preset"), false);
        app.apply_param("controls.throttle", 0.3);
        app.load.hold_rpm = 2345.0;
        let ctx = egui::Context::default();
        let run = |app: &mut App| {
            for _ in 0..10 {
                let _ = run_ui(&ctx, egui::RawInput::default(), |ui| app.draw(ui));
                std::thread::sleep(std::time::Duration::from_millis(30));
            }
            app.host.as_ref().expect("engine").runtime.stats().sim_time
        };
        let mut before = run(&mut app);
        let cfg = format!("{:?}", app.cfg);
        for preset in [layout::HomePreset::Simulation, layout::HomePreset::Visualisation] {
            // Not `show_home`, which saves the preferences of the user running the tests.
            app.prefs.home = preset;
            let after = run(&mut app);
            assert!(after > before, "the engine started again: {before} then {after}");
            before = after;
            assert_eq!(format!("{:?}", app.cfg), cfg);
            assert_eq!((app.throttle, app.load.hold_rpm), (0.3, 2345.0));
        }
    }

    /// CPU cost of one interface frame (layout + tessellation, no GPU) for each workspace and each
    /// pane on the four-cylinder preset, with the simulation running in real time. Measurement,
    /// not a check: `cargo test --release -p app ui_frame_cost -- --ignored --nocapture`.
    /// A number typed in the map lands in the selected cells and nowhere else: the keys do not drive the engine.
    #[test]
    fn typing_in_a_map_changes_it_and_not_the_engine() {
        let cfg = host::load_config(concat!(env!("CARGO_MANIFEST_DIR"), "/../../presets/inline4_4t_si.toml")).unwrap();
        let mut app = App::new(cfg, false);
        app.workspace = Workspace::Ecu;
        let ctx = egui::Context::default();
        let size = egui::vec2(1500.0, 900.0);
        let mut time = 0.0;
        let mut frame = |app: &mut App, events: Vec<egui::Event>| {
            time += 0.05;
            let input = egui::RawInput { screen_rect: Some(egui::Rect::from_min_size(egui::Pos2::ZERO, size)), time: Some(time), events, ..Default::default() };
            let _ = run_ui(&ctx, input, |ui| app.draw(ui));
        };
        let at = |x: f32, y: f32| egui::pos2(x, y);
        let press = |p, pressed| egui::Event::PointerButton { pos: p, button: egui::PointerButton::Primary, pressed, modifiers: Default::default() };
        let key = |key, pressed| egui::Event::Key { key, physical_key: None, pressed, repeat: false, modifiers: Default::default() };
        for _ in 0..3 {
            frame(&mut app, vec![]);
        }
        // Drag over a block of cells.
        let (a, b) = (at(500.0, 250.0), at(700.0, 330.0));
        frame(&mut app, vec![egui::Event::PointerMoved(a), press(a, true)]);
        frame(&mut app, vec![egui::Event::PointerMoved(b)]);
        frame(&mut app, vec![press(b, false)]);
        let (before, throttle, contact) = (app.cfg.ecu.clone(), app.throttle, app.input.capture);
        for k in ["7", "3"] {
            frame(&mut app, vec![egui::Event::Text(k.into())]);
        }
        assert_eq!(app.cfg.ecu, before, "nothing before Enter");
        frame(&mut app, vec![key(egui::Key::Enter, true)]);
        frame(&mut app, vec![key(egui::Key::Enter, false)]);
        let n = app.cfg.ecu.ve.values().iter().filter(|v| (**v - 0.73).abs() < 1e-9).count();
        assert!(n >= 4 && n < before.ve.values().len() / 2, "{n} cells changed");
        assert_eq!(app.cfg.ecu.lambda, before.lambda);
        // Engine keys do nothing while the map has the keyboard.
        for k in [egui::Key::ArrowUp, egui::Key::Space, egui::Key::ArrowDown] {
            frame(&mut app, vec![key(k, true)]);
            frame(&mut app, vec![key(k, false)]);
        }
        assert_eq!((app.throttle, app.input.capture), (throttle, contact));
        // Ctrl+Z.
        let z = egui::Event::Key { key: egui::Key::Z, physical_key: None, pressed: true, repeat: false, modifiers: egui::Modifiers::COMMAND };
        frame(&mut app, vec![z]);
        assert_eq!(app.cfg.ecu, before);
        // A click elsewhere takes what is typed, in the cells it was typed in.
        for k in ["5", "0"] {
            frame(&mut app, vec![egui::Event::Text(k.into())]);
        }
        assert_eq!(app.cfg.ecu, before);
        let elsewhere = at(600.0, 290.0);
        frame(&mut app, vec![egui::Event::PointerMoved(elsewhere), press(elsewhere, true)]);
        frame(&mut app, vec![press(elsewhere, false)]);
        // The arrows above left one cell selected.
        assert_eq!(app.cfg.ecu.ve.values().iter().filter(|v| (**v - 0.50).abs() < 1e-9).count(), 1);
    }

    /// A headless interface: frames of one pane, clicks on a text and keys.
    struct Typist {
        ctx: egui::Context,
        app: App,
        pane: layout::Pane,
        time: f64,
    }

    impl Typist {
        fn new(pane: layout::Pane) -> Typist {
            let cfg = host::load_config(concat!(env!("CARGO_MANIFEST_DIR"), "/../../presets/inline4_4t_si.toml")).unwrap();
            let mut t = Typist { ctx: egui::Context::default(), app: App::new(cfg, false), pane, time: 0.0 };
            t.app.settings_filter = Some("Géométrie");
            for _ in 0..3 {
                t.frame(vec![]);
            }
            t
        }

        fn frame(&mut self, events: Vec<egui::Event>) -> Vec<(String, egui::Pos2)> {
            self.time += 0.05;
            let input = egui::RawInput { screen_rect: Some(egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(900.0, 900.0))), time: Some(self.time), events, ..Default::default() };
            let (app, pane) = (&mut self.app, self.pane);
            let mut out = run_ui(&self.ctx, input, |ui| {
                egui::CentralPanel::default().show(ui, |ui| app.pane(ui, pane));
            });
            fn placed(s: &egui::Shape, out: &mut Vec<(String, egui::Pos2)>) {
                match s {
                    egui::Shape::Vec(v) => v.iter().for_each(|s| placed(s, out)),
                    egui::Shape::Text(t) => out.push((t.galley.text().to_string(), t.visual_bounding_rect().center())),
                    _ => {}
                }
            }
            let mut texts = Vec::new();
            out.shapes.iter().for_each(|s| placed(&s.shape, &mut texts));
            out.textures_delta.clear();
            texts
        }

        fn click_at(&mut self, p: egui::Pos2) {
            let press = |pressed| egui::Event::PointerButton { pos: p, button: egui::PointerButton::Primary, pressed, modifiers: Default::default() };
            self.frame(vec![egui::Event::PointerMoved(p)]);
            self.frame(vec![press(true)]);
            self.frame(vec![press(false)]);
            self.frame(vec![]);
        }

        /// Clicks on the text that starts with `start`.
        fn click(&mut self, start: &str) {
            let texts = self.frame(vec![]);
            let p = texts.iter().find(|t| t.0.starts_with(start)).unwrap_or_else(|| panic!("no '{start}' in {texts:?}")).1;
            self.click_at(p);
        }

        /// One character per frame, as on a keyboard.
        fn type_text(&mut self, s: &str) {
            for c in s.chars() {
                self.frame(vec![egui::Event::Text(c.into())]);
            }
        }

        fn key(&mut self, key: egui::Key) {
            for pressed in [true, false] {
                self.frame(vec![egui::Event::Key { key, physical_key: None, pressed, repeat: false, modifiers: Default::default() }]);
            }
            self.frame(vec![]);
        }
    }

    /// A number is typed in one go: nothing changes before Enter, Tab or a click elsewhere, Escape gives it
    /// up, and the bounds apply to the whole number only.
    #[test]
    fn a_number_field_takes_its_value_when_the_typing_ends() {
        let _alone = LANGUAGE.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
        let mut t = Typist::new(layout::Pane::Convergence);
        t.app.conv_rpm = 3000.0;
        for (end, typed, want) in [
            (Some(egui::Key::Enter), "12500", 12500.0),
            (Some(egui::Key::Tab), "4200", 4200.0),
            (None, "6100", 6100.0),
            (Some(egui::Key::Escape), "900", 6100.0),
            (Some(egui::Key::Enter), "99000", 20000.0),
            (Some(egui::Key::Enter), "12", 500.0),
            (Some(egui::Key::Enter), "1234,5", 1234.5),
        ] {
            let before = t.app.conv_rpm;
            t.click(&format!("{before:.0}"));
            t.type_text(typed);
            assert_eq!(t.app.conv_rpm, before, "{typed}: taken while typing");
            match end {
                Some(k) => t.key(k),
                None => t.click_at(egui::pos2(880.0, 880.0)),
            }
            assert_eq!(t.app.conv_rpm, want, "{typed} then {end:?}");
        }
    }

    /// The same in the settings, where the first digit of a bore is not a bore the engine can have.
    #[test]
    fn a_setting_takes_a_number_typed_in_one_go() {
        let _alone = LANGUAGE.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
        let mut t = Typist::new(layout::Pane::ConfigMenu);
        let bore = |t: &Typist| 1e3 * t.app.cfg.kin.bore.si();
        let before = bore(&t);
        t.click(&format!("{before:.0}"));
        t.type_text("90");
        assert_eq!(bore(&t), before, "taken while typing");
        assert!(t.app.settings_error.is_none(), "{:?}", t.app.settings_error);
        t.key(egui::Key::Enter);
        assert!((bore(&t) - 90.0).abs() < 1e-9, "bore {} ({:?})", bore(&t), t.app.settings_error);
        // A refused value shows a message above: the field reached with Tab keeps the keyboard.
        t.click("90");
        t.type_text("20");
        t.key(egui::Key::Tab);
        assert!(t.app.settings_error.is_some(), "a bore of 20 mm does not fit this head");
        assert!(t.ctx.egui_wants_keyboard_input(), "the next field lost the keyboard");
    }

    /// Held by the tests that change the language or depend on it: it is one for the process.
    pub(crate) static LANGUAGE: std::sync::Mutex<()> = std::sync::Mutex::new(());

    /// Texts drawn by a shape.
    fn texts(s: &egui::Shape, out: &mut Vec<String>) {
        match s {
            egui::Shape::Vec(v) => v.iter().for_each(|s| texts(s, out)),
            egui::Shape::Text(t) => out.push(t.galley.text().to_string()),
            _ => {}
        }
    }

    /// Looks French: an accented letter, a space before a colon, or a word that is not English.
    fn french(s: &str) -> bool {
        let s = s.to_lowercase().replace("et al.", "");
        let accent = s.chars().any(|c| "éèêëàâçùûôîïœ«»".contains(c));
        let words = ["le", "la", "les", "des", "du", "et", "de", "une", "sur", "avec", "tr", "pmh", "pmb", "moteur", "régime", "vitesse", "papillon", "allumage", "carburant", "course", "soupape", "soupapes", "conduits", "banc", "huile", "culasse", "eau", "temps", "ouvrir", "annuler", "oui", "adm", "ech", "cylindre", "cylindres", "aucun", "bougie", "rapport", "couple", "puissance"];
        accent || s.replace(" : 1", "").contains(" : ") || s.split(|c: char| !c.is_alphabetic()).any(|w| words.contains(&w))
    }

    /// Every page in English, on engines of every kind: no French is left on screen, nor in the
    /// parameters and their tooltips.
    #[test]
    fn english_interface_has_no_french_left() {
        let _alone = LANGUAGE.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
        lang::set(Lang::En);
        let mut left: Vec<String> = Vec::new();
        for f in std::fs::read_dir(concat!(env!("CARGO_MANIFEST_DIR"), "/../../presets")).unwrap() {
            let cfg = host::load_config(&f.unwrap().path().to_string_lossy()).unwrap();
            for s in sim_core::params::registry(&cfg) {
                left.extend([s.label, s.tooltip, s.unit.to_string(), sim_core::params::group_label(s.group).to_string()]);
            }
            let groups = settings::config_groups(&sim_core::params::registry(&cfg));
            let mut app = App::new(cfg, false);
            let ctx = egui::Context::default();
            let mut show = |app: &mut App| {
                for _ in 0..2 {
                    let input = egui::RawInput { screen_rect: Some(egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(2600.0, 3000.0))), ..Default::default() };
                    let out = run_ui(&ctx, input, |ui| app.draw(ui));
                    out.shapes.iter().for_each(|s| texts(&s.shape, &mut left));
                }
            };
            app.library.load();
            for w in Workspace::ALL {
                app.workspace = w;
                show(&mut app);
            }
            app.workspace = Workspace::Library;
            for v in library::View::ALL {
                app.prefs.library.view = v;
                show(&mut app);
            }
            app.workspace = Workspace::Config;
            for g in groups {
                app.settings_filter = Some(g);
                show(&mut app);
            }
            app.workspace = Workspace::Preferences;
            for p in settings::PrefPage::ALL {
                app.pref_page = p;
                show(&mut app);
            }
            app.workspace = Workspace::Home;
            app.prefs.home = layout::HomePreset::Simulation;
            show(&mut app);
            app.prefs.home = layout::HomePreset::Visualisation;
            for k in [ViewKind::Scene3d, ViewKind::Cross, ViewKind::Head, ViewKind::Wheel, ViewKind::Ducts, ViewKind::All] {
                app.view_kind = k;
                show(&mut app);
            }
        }
        lang::set(Lang::Fr);
        left.retain(|s| french(s) && !Lang::ALL.iter().any(|l| l.name() == s) && s != "Langue / Language");
        left.sort();
        left.dedup();
        assert!(left.is_empty(), "French texts in the English interface:\n{}", left.join("\n"));
    }

    /// Preferences made before the art direction of the web site take its colours once.
    #[test]
    fn older_colours_are_replaced_once() {
        let mut old = Prefs { colors: theme::THEMES[2].1, ..Default::default() };
        old = serde_json::from_str::<Prefs>(&serde_json::to_string(&old).unwrap()).unwrap().adopt_art_direction();
        assert_eq!((old.colors, old.theme_version), (theme::Colors::default(), ART_DIRECTION));
        // Under the first art direction, its default colours are replaced and a chosen set stays.
        for (colors, expected) in [(theme::FORMER_DEFAULT, theme::Colors::default()), (theme::THEMES[2].1, theme::THEMES[2].1)] {
            let p = Prefs { colors, theme_version: 1, ..Default::default() };
            assert_eq!(p.adopt_art_direction().colors, expected);
        }
        // A set chosen afterwards stays.
        old.colors = theme::THEMES[2].1;
        assert_eq!(old.adopt_art_direction().colors, theme::THEMES[2].1);
    }

    #[test]
    fn the_language_is_saved_and_older_files_stay_french() {
        let p = Prefs { language: Language(Lang::En), ..Default::default() };
        let back: Prefs = serde_json::from_str(&serde_json::to_string(&p).unwrap()).unwrap();
        assert_eq!(back.language.0, Lang::En);
        let old: Prefs = serde_json::from_str(r#"{"favorites":[]}"#).unwrap();
        assert_eq!(old.language.0, Lang::Fr);
    }

    #[test]
    #[ignore]
    fn ui_frame_cost() {
        let preset = concat!(env!("CARGO_MANIFEST_DIR"), "/../../presets/inline4_4t_si.toml");
        let cfg = host::load_config(preset).expect("preset");
        let mut app = App::new(cfg, false);
        let ctx = egui::Context::default();
        let input = || egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(1500.0, 900.0))),
            ..Default::default()
        };
        let frame = |app: &mut App| {
            let t = Instant::now();
            let out = run_ui(&ctx, input(), |ui| app.draw(ui));
            let _ = ctx.tessellate(out.shapes, out.pixels_per_point);
            t.elapsed().as_secs_f64() * 1e3
        };
        let measure = |app: &mut App| {
            for _ in 0..5 {
                frame(app);
            }
            let v: Vec<f64> = (0..30).map(|_| { std::thread::sleep(std::time::Duration::from_millis(5)); frame(app) }).collect();
            (v.iter().sum::<f64>() / v.len() as f64, v.iter().cloned().fold(0.0, f64::max))
        };
        std::thread::sleep(std::time::Duration::from_millis(500));
        for w in Workspace::ALL {
            app.workspace = w;
            let (mean, max) = measure(&mut app);
            println!("workspace {:<16} {mean:6.2} ms mean, {max:6.2} ms max", format!("{w:?}"));
        }
        for p in layout::Pane::ALL {
            let v: Vec<f64> = (0..30)
                .map(|_| {
                    let t = Instant::now();
                    let out = run_ui(&ctx, input(), |ui| {
                        egui::CentralPanel::default().show(ui, |ui| app.pane(ui, p));
                    });
                    let _ = ctx.tessellate(out.shapes, out.pixels_per_point);
                    t.elapsed().as_secs_f64() * 1e3
                })
                .collect();
            println!("pane {:<20} {:6.2} ms mean", format!("{p:?}"), v.iter().sum::<f64>() / v.len() as f64);
        }
        let s = app.host.as_ref().unwrap().runtime.stats();
        println!("simulation: x{:.2} real time, {} underruns", s.rtf_achieved, s.underruns);
    }
}
