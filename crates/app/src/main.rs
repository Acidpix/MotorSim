//! MotorSim desktop application (milestone 4): engine views, plots, settings, time control, bench.

use std::time::Instant;

use eframe::egui;
use sim_audio::engine_model::EngineTelemetry;
use sim_core::engine::EngineConfig;

mod bench;
mod host;
mod panels;
mod plots;
mod settings;
mod spectrum;
mod tabs;
mod view2d;

use bench::{Bench, BenchPoint, ConvergenceJob};
use host::Host;
use spectrum::Spectrum;
use view2d::ViewOptions;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Tab {
    Engine,
    Cycle,
    Bench,
    Sound,
}

struct App {
    cfg: EngineConfig,
    host: Option<Host>,
    use_audio: bool,
    banner: Option<String>,
    telemetry: Option<EngineTelemetry>,
    tab: Tab,
    view: ViewOptions,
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
            tab: Tab::Engine,
            view: ViewOptions::default(),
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
                h.runtime.set_master_gain(self.master);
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
        let dialog = rfd::FileDialog::new().add_filter("Préréglage TOML", &["toml"]).set_directory(concat!(env!("CARGO_MANIFEST_DIR"), "/../../presets"));
        if let Some(path) = dialog.pick_file() {
            match host::load_config(&path.to_string_lossy()) {
                Ok(cfg) => {
                    self.cfg = cfg;
                    self.settings_error = None;
                    self.rebuild_pending = false;
                    self.start_host();
                }
                Err(e) => self.settings_error = Some(e),
            }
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
        self.poll();
        egui::TopBottomPanel::top("menu").show(ctx, |ui| self.menu_bar(ui));
        egui::TopBottomPanel::top("time").show(ctx, |ui| self.time_bar(ui));
        egui::TopBottomPanel::bottom("driver").show(ctx, |ui| self.driver_bar(ui));
        egui::SidePanel::right("gauges").default_width(250.0).show(ctx, |ui| {
            egui::ScrollArea::vertical().show(ui, |ui| self.gauges(ui));
        });
        egui::SidePanel::left("settings").default_width(300.0).show(ctx, |ui| {
            egui::ScrollArea::vertical().show(ui, |ui| self.settings_panel(ui));
        });
        egui::CentralPanel::default().show(ctx, |ui| self.central(ui));
        ctx.request_repaint();
    }

    fn menu_bar(&mut self, ui: &mut egui::Ui) {
        ui.horizontal(|ui| {
            ui.menu_button("Fichier", |ui| {
                if ui.button("Ouvrir un préréglage…").clicked() {
                    ui.close();
                    self.open_preset();
                }
                if ui.button("Réinitialiser le moteur (démarrage à froid)").clicked() {
                    ui.close();
                    self.rebuild();
                }
                if ui.button("Quitter").clicked() {
                    ui.ctx().send_viewport_cmd(egui::ViewportCommand::Close);
                }
            });
            ui.heading("MotorSim");
        });
        if let Some(b) = &self.banner {
            ui.colored_label(egui::Color32::LIGHT_RED, b);
        }
        if let Some(e) = self.telemetry.as_ref().and_then(|t| t.error.as_ref()) {
            ui.colored_label(egui::Color32::RED, format!("Simulation arrêtée : {e}"));
        }
    }
}

impl eframe::App for App {
    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        self.draw(ctx);
    }

    fn on_exit(&mut self, _gl: Option<&eframe::glow::Context>) {
        if let Some(h) = &mut self.host {
            h.runtime.shutdown();
        }
    }
}

fn main() -> eframe::Result<()> {
    // Optional first argument: preset file.
    let preset = std::env::args().nth(1).unwrap_or_else(|| host::DEFAULT_PRESET.to_string());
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
    eframe::run_native("MotorSim", options, Box::new(|_cc| Ok(Box::new(App::new(cfg, true)))))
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
        for tab in [Tab::Engine, Tab::Cycle, Tab::Bench, Tab::Sound] {
            app.tab = tab;
            for _ in 0..2 {
                let _ = ctx.run(egui::RawInput::default(), |ctx| app.draw(ctx));
                std::thread::sleep(std::time::Duration::from_millis(30));
            }
        }
        // A hot change and a rebuild go through without error.
        app.apply_param("controls.throttle", 0.3);
        assert!(app.settings_error.is_none(), "{:?}", app.settings_error);
        app.apply_param("geometry.bore", 0.085);
        app.rebuild();
        assert!(app.settings_error.is_none(), "{:?}", app.settings_error);
    }
}
