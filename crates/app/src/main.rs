//! MotorSim desktop application (milestone 4, interface redesign of §25.1): workspaces of dockable
//! panes (engine views, instruments, plots, settings, bench, sound), keyboard and gamepad control.

use std::collections::VecDeque;
use std::time::Instant;

use eframe::egui;
use sim_audio::engine_model::EngineTelemetry;
use sim_core::engine::EngineConfig;

mod bench;
mod dock;
mod host;
mod input;
mod panels;
mod panes;
mod plots;
mod settings;
mod spectrum;
mod tabs;
mod theme;
mod ui_kit;
mod view2d;

use bench::{Bench, BenchPoint, ConvergenceJob};
use dock::{Pane, Workspace, Workspaces};
use host::Host;
use panes::{HistorySample, ViewKind};
use spectrum::Spectrum;
use view2d::ViewOptions;

/// Small user preferences kept between sessions.
#[derive(Debug, Default, Clone, serde::Serialize, serde::Deserialize)]
struct Prefs {
    /// Favourite preset files.
    favorites: Vec<String>,
}

impl Prefs {
    fn path() -> Option<std::path::PathBuf> {
        dock::config_dir().map(|d| d.join("prefs.json"))
    }

    fn load() -> Self {
        Self::path()
            .and_then(|p| std::fs::read_to_string(p).ok())
            .and_then(|s| serde_json::from_str(&s).ok())
            .unwrap_or_default()
    }

    fn save(&self) -> Result<(), String> {
        let p = Self::path().ok_or("no configuration folder")?;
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
    workspaces: Workspaces,
    input: input::InputState,
    settings_filter: Option<&'static str>,
    settings_search: String,
    history: VecDeque<HistorySample>,
    prefs: Prefs,
    last_frame: Instant,
    muted_all: bool,
    themed: bool,
    // Time control.
    slow_on: bool,
    slow_exp: f64,
    // Driver.
    throttle: f64,
    hold_on: bool,
    hold_rpm: f64,
    starter_held: bool,
    auto_start: Option<Instant>,
    // Settings.
    settings_error: Option<String>,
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
    master: f32,
    listener: host::Listener,
    auto_level: bool,
    spectrum: Spectrum,
    monitor_buf: Vec<f32>,
}

impl App {
    fn new(cfg: EngineConfig, use_audio: bool) -> Self {
        let mut app = App {
            throttle: cfg.throttle,
            cfg,
            host: None,
            use_audio,
            banner: None,
            telemetry: None,
            view: ViewOptions::default(),
            view_kind: ViewKind::Cross,
            workspaces: Workspaces::load(),
            input: input::InputState::new(),
            settings_filter: None,
            settings_search: String::new(),
            history: VecDeque::new(),
            prefs: Prefs::load(),
            last_frame: Instant::now(),
            muted_all: std::env::args().any(|a| a == "--mute"), // `--mute`: start silent (tests, screenshots)
            themed: false,
            slow_on: false,
            slow_exp: -3.0,
            hold_on: false,
            hold_rpm: 2000.0,
            starter_held: false,
            auto_start: None,
            settings_error: None,
            rebuild_pending: false,
            bench: None,
            bench_points: Vec::new(),
            bench_rpm: (1500.0, 6500.0, 500.0),
            bench_best_advance: false,
            bench_precision: false,
            bench_msg: None,
            conv_rpm: 4000.0,
            conv: None,
            gains: Vec::new(),
            mutes: Vec::new(),
            solos: Vec::new(),
            master: 1.0,
            listener: host::Listener::Rider,
            auto_level: true,
            spectrum: Spectrum::new(),
            monitor_buf: Vec::with_capacity(16_384),
        };
        app.start_host();
        app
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
                h.runtime.set_master_gain(if self.muted_all { 0.0 } else { self.master });
                h.runtime.set_auto_level(self.auto_level);
                self.host = Some(h);
            }
            Err(e) => self.banner = Some(format!("Moteur impossible à démarrer : {e}")),
        }
        self.throttle = self.cfg.throttle;
        self.hold_on = false;
        self.starter_held = false;
        self.auto_start = None;
        self.slow_on = false;
    }

    /// Rebuilds the engine (cold) from the configuration copy and swaps it into the runtime.
    fn rebuild(&mut self) {
        let model = match host::build_model(&self.cfg) {
            Ok(m) => m,
            Err(e) => {
                self.settings_error = Some(e);
                return;
            }
        };
        match &mut self.host {
            Some(h) => {
                h.geometry = model.geometry();
                let _ = h.runtime.reset(model);
                self.settings_error = None;
                self.rebuild_pending = false;
                self.throttle = self.cfg.throttle;
                self.hold_on = false;
                self.starter_held = false;
                self.auto_start = None;
            }
            None => self.start_host(),
        }
    }

    fn open_preset(&mut self) {
        let dialog = rfd::FileDialog::new()
            .add_filter("Préréglage TOML", &["toml"])
            .set_directory(concat!(env!("CARGO_MANIFEST_DIR"), "/../../presets"));
        if let Some(path) = dialog.pick_file() {
            self.open_preset_path(&path.to_string_lossy());
        }
    }

    /// Loads a preset file and restarts the engine.
    fn open_preset_path(&mut self, path: &str) {
        match host::load_config(path) {
            Ok(cfg) => {
                self.cfg = cfg;
                self.settings_error = None;
                self.rebuild_pending = false;
                self.history.clear();
                self.bench_points.clear();
                self.bench = None;
                self.start_host();
            }
            Err(e) => self.settings_error = Some(e),
        }
    }

    /// Brings a pane to the front: in the current workspace if it is there, otherwise in the first
    /// workspace that has it (the configuration workspace for the settings).
    fn focus_pane(&mut self, pane: Pane) {
        let cur = Workspaces::index(self.workspaces.current);
        let order: Vec<usize> = std::iter::once(cur)
            .chain((0..Workspace::ALL.len()).filter(|i| *i != cur))
            .collect();
        for i in order {
            if let Some((surface, node, tab)) = self.workspaces.layouts[i].find_tab(&pane) {
                self.workspaces.current = Workspace::ALL[i];
                self.workspaces.layouts[i].set_active_tab((surface, node, tab));
                return;
            }
        }
        self.workspaces.layouts[cur].push_to_first_leaf(pane);
    }

    /// Keyboard and gamepad (architecture §25.1).
    fn handle_input(&mut self, ctx: &egui::Context) {
        let now = Instant::now();
        let dt = now.duration_since(self.last_frame).as_secs_f64().min(0.1);
        self.last_frame = now;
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
                    .set_master_gain(if self.muted_all { 0.0 } else { self.master });
            }
            _ => {}
        }
    }

    /// Appends the current state to the scrolling history.
    fn sample_history(&mut self) {
        let Some(t) = &self.telemetry else { return };
        let s = &t.snapshot;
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
        self.feed_spectrum();
        if let Some(b) = &mut self.bench {
            self.bench_points = b.poll().to_vec();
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

    fn draw(&mut self, ctx: &egui::Context) {
        if !self.themed {
            theme::apply(ctx);
            self.themed = true;
        }
        self.poll();
        self.handle_input(ctx);
        self.sample_history();
        egui::TopBottomPanel::top("nav")
            .exact_height(44.0)
            .frame(
                egui::Frame::new()
                    .fill(theme::CARD)
                    .inner_margin(egui::Margin::symmetric(10, 6)),
            )
            .show(ctx, |ui| self.nav_bar(ui));
        egui::TopBottomPanel::bottom("status")
            .exact_height(28.0)
            .frame(
                egui::Frame::new()
                    .fill(theme::CARD)
                    .inner_margin(egui::Margin::symmetric(10, 4)),
            )
            .show(ctx, |ui| self.status_bar(ui));
        egui::CentralPanel::default()
            .frame(
                egui::Frame::new()
                    .fill(theme::BG)
                    .inner_margin(egui::Margin::same(6)),
            )
            .show(ctx, |ui| {
                if let Some(b) = &self.banner {
                    ui.colored_label(theme::BAD, b);
                }
                if let Some(e) = self.telemetry.as_ref().and_then(|t| t.error.as_ref()) {
                    ui.colored_label(theme::BAD, format!("Simulation arrêtée : {e}"));
                }
                self.dock(ui);
            });
        ctx.request_repaint();
    }

    fn nav_bar(&mut self, ui: &mut egui::Ui) {
        ui.horizontal_centered(|ui| {
            ui.label(
                egui::RichText::new("⚙ MotorSim")
                    .size(19.0)
                    .strong()
                    .color(theme::TEXT),
            );
            ui.add_space(18.0);
            for w in Workspace::ALL {
                let sel = self.workspaces.current == w;
                let text = egui::RichText::new(w.label()).size(14.5).color(if sel {
                    theme::ACCENT
                } else {
                    theme::MUTED
                });
                let resp = ui.add(
                    egui::Button::new(text)
                        .frame(false)
                        .min_size(egui::vec2(110.0, 32.0)),
                );
                if sel {
                    let r = resp.rect;
                    ui.painter().rect_filled(
                        egui::Rect::from_min_max(
                            egui::pos2(r.min.x + 6.0, r.max.y + 2.0),
                            egui::pos2(r.max.x - 6.0, r.max.y + 5.0),
                        ),
                        1.0,
                        theme::ACCENT,
                    );
                }
                if resp.clicked() {
                    self.workspaces.current = w;
                }
            }
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                ui.menu_button("☰ Menu", |ui| {
                    if ui.button("Ouvrir un préréglage…").clicked() {
                        ui.close();
                        self.open_preset();
                    }
                    if ui
                        .button("Réinitialiser le moteur (démarrage à froid)")
                        .clicked()
                    {
                        ui.close();
                        self.rebuild();
                    }
                    ui.separator();
                    if ui.button("Enregistrer la disposition").clicked() {
                        ui.close();
                        self.banner = self
                            .workspaces
                            .save()
                            .err()
                            .map(|e| format!("Disposition non enregistrée : {e}"));
                    }
                    if ui.button("Disposition par défaut (cet onglet)").clicked() {
                        ui.close();
                        self.workspaces.reset_current();
                    }
                    ui.separator();
                    if ui.button("Quitter").clicked() {
                        ui.ctx().send_viewport_cmd(egui::ViewportCommand::Close);
                    }
                });
                if self.rebuild_pending
                    && ui
                        .button(egui::RichText::new("⟳ Appliquer les réglages").color(theme::WARN))
                        .clicked()
                {
                    self.rebuild();
                }
            });
        });
    }

    fn status_bar(&mut self, ui: &mut egui::Ui) {
        let stats = self.host.as_ref().map(|h| h.runtime.stats());
        let err = self
            .telemetry
            .as_ref()
            .and_then(|t| t.error.as_ref())
            .is_some();
        ui.horizontal_centered(|ui| {
            let (col, txt) = match (&stats, err) {
                (_, true) => (theme::BAD, "Simulation arrêtée".to_string()),
                (Some(s), _) => match s.mode {
                    sim_audio::runtime::ModeKind::Pause => (theme::WARN, "En pause".to_string()),
                    sim_audio::runtime::ModeKind::Maximum => {
                        (theme::ACCENT, "Vitesse maximale".to_string())
                    }
                    sim_audio::runtime::ModeKind::SlowMotion => {
                        (theme::ACCENT, "Ralenti".to_string())
                    }
                    _ => (theme::GOOD, "Simulation en cours".to_string()),
                },
                (None, _) => (theme::MUTED, "Pas de moteur".to_string()),
            };
            let (r, _) = ui.allocate_exact_size(egui::vec2(10.0, 10.0), egui::Sense::hover());
            ui.painter().rect_filled(r, 2.0, col);
            ui.label(txt);
            ui.separator();
            ui.label(&self.cfg.name);
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                if let Some(s) = &stats {
                    let t = s.sim_time;
                    ui.label(format!(
                        "Temps simulé : {:02}:{:02}:{:05.2}",
                        (t / 3600.0) as u64,
                        ((t / 60.0) as u64) % 60,
                        t % 60.0
                    ));
                    ui.separator();
                    ui.label(format!("× {:.2} temps réel", s.rtf_achieved));
                    ui.separator();
                }
                ui.label(format!("{:.0} hPa", self.cfg.ambient_pressure / 100.0));
                ui.separator();
                ui.label(format!(
                    "Air : {:.0} °C",
                    self.cfg.ambient_temperature - 273.15
                ));
                if let Some(c) = self.telemetry.as_ref().and_then(|t| t.snapshot.coolant) {
                    ui.separator();
                    ui.label(format!("Liquide : {:.0} °C", c - 273.15));
                }
                if let Some(p) = &self.input.pad_name {
                    ui.separator();
                    ui.label(format!("🎮 {p}"));
                }
            });
        });
    }
}

impl eframe::App for App {
    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        self.draw(ctx);
    }

    fn on_exit(&mut self, _gl: Option<&eframe::glow::Context>) {
        let _ = self.workspaces.save();
        if let Some(h) = &mut self.host {
            h.runtime.shutdown();
        }
    }
}

fn main() -> eframe::Result<()> {
    // Optional arguments: a preset file, and `--mute` to start silent.
    let preset = std::env::args()
        .skip(1)
        .find(|a| !a.starts_with("--"))
        .unwrap_or_else(|| host::DEFAULT_PRESET.to_string());
    let cfg = host::load_config(&preset).unwrap_or_else(|e| {
        eprintln!("{e}");
        std::process::exit(1)
    });
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default().with_inner_size([1500.0, 900.0]),
        // wgpu (Direct3D 12 / Vulkan / Metal): the default OpenGL backend left the window blank on
        // some Windows drivers.
        renderer: eframe::Renderer::Wgpu,
        ..Default::default()
    };
    eframe::run_native(
        "MotorSim",
        options,
        Box::new(|_cc| Ok(Box::new(App::new(cfg, true)))),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn headless_smoke() {
        let cfg = host::load_config(host::DEFAULT_PRESET).expect("preset");
        let mut app = App::new(cfg, false);
        assert!(app.host.is_some(), "{:?}", app.banner);
        let ctx = egui::Context::default();
        app.workspaces = Workspaces::default();
        for w in Workspace::ALL {
            app.workspaces.current = w;
            for _ in 0..2 {
                let _ = ctx.run(egui::RawInput::default(), |ctx| app.draw(ctx));
                std::thread::sleep(std::time::Duration::from_millis(30));
            }
        }
        // Every pane draws without panicking.
        for p in Pane::ALL {
            app.workspaces.layouts[0] = egui_dock::DockState::new(vec![p]);
            app.workspaces.current = Workspace::Home;
            let _ = ctx.run(egui::RawInput::default(), |ctx| app.draw(ctx));
        }
        // Layouts survive serialisation.
        let text = ron::to_string(&Workspaces::default()).unwrap();
        let back: Workspaces = ron::from_str(&text).unwrap();
        assert_eq!(back.layouts.len(), Workspace::ALL.len());
        // A hot change and a rebuild go through without error.
        app.apply_param("controls.throttle", 0.3);
        assert!(app.settings_error.is_none(), "{:?}", app.settings_error);
        app.apply_param("geometry.bore", 0.085);
        app.rebuild();
        assert!(app.settings_error.is_none(), "{:?}", app.settings_error);
    }
}
