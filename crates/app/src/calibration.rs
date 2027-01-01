//! Automatic calibration of the control unit maps on background threads, and map files (architecture §36.3).

use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::{Arc, mpsc};
use std::time::Instant;

use eframe::egui::{self, RichText};
use egui_phosphor::regular as ic;
use sim_audio::model::ModelCommand;
use sim_core::ecu::calibrate::{Node, Options, column, finish};
use sim_core::ecu::{EcuConfig, LoadAxis, Map2, NoConversion, convert_to_injection, has_ignition, has_injection};
use sim_core::engine::EngineConfig;
use sim_core::{t, tf};

use crate::App;
use crate::theme::{bad, good, muted};
use crate::ui_kit::row_with;

type Column = (usize, Result<Vec<Node>, String>);

/// Calibration in progress or finished.
pub struct Calibration {
    rx: mpsc::Receiver<Column>,
    cancel: Arc<AtomicBool>,
    points: Arc<AtomicUsize>,
    started: Instant,
    /// Speeds to do, done, and nodes that were not reached or are limited by knock.
    total: usize,
    done: usize,
    missed: usize,
    knock: usize,
    error: Option<String>,
    /// Time it took, s, once finished.
    took: Option<f64>,
    /// Axes the results are for.
    axes: Map2,
    /// Finished columns, and the speed below which the advance is the cranking one, rad/s.
    columns: Vec<Vec<Node>>,
    start_speed: f64,
    alive: Vec<Arc<()>>,
}

impl Calibration {
    /// Starts on a copy of the engine. One thread per speed at a time.
    pub fn start(cfg: &EngineConfig, opt: Options) -> Calibration {
        let (tx, rx) = mpsc::channel();
        let (cancel, points, next) = (Arc::new(AtomicBool::new(false)), Arc::new(AtomicUsize::new(0)), Arc::new(AtomicUsize::new(0)));
        let total = cfg.ecu.ve.speeds().len();
        let mut alive = Vec::new();
        for _ in 0..crate::bench::workers(total) {
            let (cfg, tx, cancel, points, next) = (cfg.clone(), tx.clone(), cancel.clone(), points.clone(), next.clone());
            let token = Arc::new(());
            alive.push(token.clone());
            let _ = std::thread::Builder::new().name("pistonforge-calibration".into()).spawn(move || {
                let _token = token;
                // The highest speeds are the quickest: the slow ones first, so that all threads end together.
                loop {
                    let k = next.fetch_add(1, Ordering::Relaxed);
                    if k >= total || cancel.load(Ordering::Relaxed) {
                        break;
                    }
                    let r = match column(&cfg, k, &opt, &cancel, || { points.fetch_add(1, Ordering::Relaxed); }) {
                        Ok(Some(v)) => Ok(v),
                        Ok(None) => break,
                        Err(e) => Err(e.to_string()),
                    };
                    if tx.send((k, r)).is_err() {
                        break;
                    }
                }
            });
        }
        Calibration { rx, cancel, points, started: Instant::now(), total, done: 0, missed: 0, knock: 0, error: None, took: None, axes: cfg.ecu.ve.clone(), columns: vec![Vec::new(); total], start_speed: cfg.advance_start_speed, alive }
    }

    /// Still computing.
    pub fn is_running(&self) -> bool {
        self.took.is_none() && self.alive.iter().any(|a| Arc::strong_count(a) > 1)
    }

    /// Stops as soon as the points in progress are finished.
    pub fn cancel(&self) {
        self.cancel.store(true, Ordering::Relaxed);
    }

    /// Writes the finished columns in `e`; `true` if something came.
    pub fn poll(&mut self, e: &mut EcuConfig) -> bool {
        let mut came = false;
        while let Ok((k, r)) = self.rx.try_recv() {
            self.done += 1;
            if self.done == self.total {
                self.took = Some(self.started.elapsed().as_secs_f64());
            }
            match r {
                Err(m) => self.error = Some(m),
                // Other axes meanwhile: these results no longer have a place.
                Ok(_) if !self.axes.same_axes(&e.ve) => self.cancel(),
                Ok(nodes) => {
                    came = true;
                    for (j, n) in nodes.iter().enumerate() {
                        let i = e.ve.index(j, k);
                        if let Some(v) = n.ve {
                            e.ve.values_mut()[i] = v;
                        }
                        if let Some(v) = n.advance {
                            e.advance.values_mut()[i] = v;
                        }
                        if let Some(v) = n.lambda {
                            e.lambda.values_mut()[i] = v;
                        }
                        self.missed += usize::from(!n.reached);
                        self.knock += usize::from(n.knock);
                    }
                    self.columns[k] = nodes;
                }
            }
            if self.took.is_some() && self.axes.same_axes(&e.ve) {
                finish(self.start_speed, e, &self.columns);
                came = true;
            }
        }
        came
    }
}

impl Drop for Calibration {
    fn drop(&mut self) {
        self.cancel();
    }
}

/// First line of a map file: the engine it was made for.
const FOR: &str = "# PistonForge maps for: ";
/// The same in files written under the former name of the application.
const FOR_FORMER: &str = "# MotorSim maps for: ";

fn map_file(cfg: &EngineConfig) -> String {
    format!("{FOR}{}\n{}", cfg.name, cfg.ecu.to_toml())
}

/// Reads a map file for `cfg`: the settings, and the name of its engine when it is another one.
fn read_maps(text: &str, cfg: &EngineConfig) -> Result<(EcuConfig, Option<String>), String> {
    let t = sim_core::preset::Table::parse(text).map_err(|e| e.to_string())?;
    if !t.has("ecu.speed_rpm") {
        return Err(t!("this file holds no maps").into());
    }
    let mut e = EcuConfig::from_table(&t, cfg).map_err(|e| e.to_string())?;
    e.enabled = cfg.ecu.enabled;
    let other = text.lines().find_map(|l| l.strip_prefix(FOR).or_else(|| l.strip_prefix(FOR_FORMER))).map(str::trim).filter(|n| *n != cfg.name).map(str::to_string);
    Ok((e, other))
}

/// A map as CSV: speeds (rpm) on the first line, loads (kPa or %) in the first column.
fn to_csv(m: &Map2, axis: LoadAxis, k: f64) -> String {
    let (name, l) = if axis == LoadAxis::Pressure { ("kPa\\rpm", 1e-3) } else { ("%\\rpm", 100.0) };
    let rpm = 60.0 / std::f64::consts::TAU;
    let mut s = std::iter::once(name.to_string()).chain(m.speeds().iter().map(|v| format!("{:.0}", v * rpm))).collect::<Vec<_>>().join(",") + "\n";
    for (row, load) in m.values().chunks(m.speeds().len()).zip(m.loads()) {
        s += &(std::iter::once(format!("{:.1}", load * l)).chain(row.iter().map(|v| format!("{:.3}", v * k))).collect::<Vec<_>>().join(",") + "\n");
    }
    s
}

/// Reads a CSV written by [`to_csv`] or a spreadsheet (`,` or `;`, decimal point or comma with `;`).
fn from_csv(text: &str, axis: LoadAxis, k: f64) -> Result<Map2, String> {
    let sep = if text.lines().next().is_some_and(|l| l.contains(';')) { ';' } else { ',' };
    let number = |s: &str| s.trim().replace(',', ".").parse::<f64>().map_err(|_| tf!("unreadable number: “{}”", s.trim()));
    let mut lines = text.lines().filter(|l| !l.trim().is_empty()).map(|l| l.split(sep).collect::<Vec<_>>());
    let head = lines.next().ok_or_else(|| t!("empty file").to_string())?;
    let speeds = head[1..].iter().map(|s| number(s).map(|v| v * std::f64::consts::TAU / 60.0)).collect::<Result<Vec<_>, _>>()?;
    let (mut loads, mut values) = (Vec::new(), Vec::new());
    for l in lines {
        loads.push(number(l[0])? * if axis == LoadAxis::Pressure { 1e3 } else { 1e-2 });
        for s in &l[1..] {
            values.push(number(s)? / k);
        }
    }
    Map2::new(speeds, loads, values)
}

impl App {
    /// Takes the results of a calibration in progress.
    pub(crate) fn poll_calibration(&mut self) {
        let Some(c) = &mut self.calibration else { return };
        if c.poll(&mut self.cfg.ecu) {
            self.send(ModelCommand::Ecu(Box::new(self.cfg.ecu.clone())));
        }
    }

    /// Calibration, conversion and files.
    pub(crate) fn pane_ecu_tools(&mut self, ui: &mut egui::Ui) {
        if !has_ignition(&self.cfg) {
            ui.label(RichText::new(t!("No effect on this engine.")).color(muted()));
            return;
        }
        let inject = has_injection(&self.cfg);
        let running = self.calibration.as_ref().is_some_and(Calibration::is_running);
        let busy = !running && self.is_occupied();
        ui.add_enabled_ui(!running, |ui| {
            let o = &mut self.calibration_options;
            if inject {
                row_with(ui, Some(ic::WIND), t!("Volumetric efficiency"), |ui| {
                    ui.checkbox(&mut o.ve, "");
                })
                .on_hover_text(t!("Measured at every speed and load"));
            }
            if inject {
                row_with(ui, Some(ic::GAUGE), t!("Target λ"), |ui| {
                    ui.checkbox(&mut o.lambda, "");
                })
                .on_hover_text(t!("Mixture of best torque without knock, searched at every point. Rich mixtures cool the charge and avoid knock."));
            }
            row_with(ui, Some(ic::LIGHTNING), t!("Advance"), |ui| {
                ui.checkbox(&mut o.advance, "");
            })
            .on_hover_text(t!("Best torque without knock, searched at every point: much longer"));
            if o.advance {
                let mut deg = o.knock_margin.to_degrees();
                row_with(ui, Some(ic::SHIELD), t!("Knock margin"), |ui| {
                    if ui.add(crate::ui_kit::num_field(&mut deg).range(0.0..=10.0).speed(0.05).suffix("°").fixed_decimals(1)).changed() {
                        o.knock_margin = deg.to_radians();
                    }
                })
                .on_hover_text(t!("Advance taken off where knock is the limit"));
            }
        });
        ui.add_space(4.0);
        if running {
            let c = self.calibration.as_ref().unwrap();
            let f = c.done as f32 / c.total as f32;
            let spent = c.started.elapsed().as_secs_f64();
            ui.add(egui::ProgressBar::new(f).text(tf!("{} / {} speeds, {} points", c.done, c.total, c.points.load(Ordering::Relaxed))));
            ui.horizontal(|ui| {
                if ui.button(t!("Stop (cancel)")).clicked() {
                    c.cancel();
                }
                ui.label(RichText::new(tf!("{:.0} s elapsed", spent)).color(muted()));
            });
            ui.small(RichText::new(t!("The simulation is stopped during the calculation.")).color(muted()));
            ui.ctx().request_repaint_after(std::time::Duration::from_millis(250));
        } else {
            let o = Options { ve: self.calibration_options.ve && inject, lambda: self.calibration_options.lambda && inject, ..self.calibration_options };
            if ui
                .add_enabled((o.ve || o.advance || o.lambda) && !busy, egui::Button::new(format!("{}  {}", ic::MAGIC_WAND, t!("Calibrate on the bench"))))
                .on_hover_text(t!("Runs a copy of the engine, warm, at every speed and load of the maps, and fills the cells. The simulation is stopped meanwhile. Order of magnitude on 6 cores, advance included: 2 min for a four-cylinder, 10 min with a turbocharger."))
                .on_disabled_hover_text(t!("Another calculation or a dyno sequence is under way."))
                .clicked()
            {
                // One step of undo for the whole calibration.
                self.ecu_ui.remember(&self.cfg.ecu);
                self.calibration = Some(Calibration::start(&self.cfg, o));
            }
            if let Some(c) = &self.calibration {
                match c.took {
                    Some(s) => {
                        ui.colored_label(good(), tf!("Calibration finished in {:.0} s.", s));
                    }
                    None => {
                        ui.label(RichText::new(t!("Calibration stopped: the finished columns are kept.")).color(muted()));
                    }
                }
                let cells = c.axes.values().len();
                ui.small(RichText::new(tf!("{} cells of {cells} out of reach (nearest value), {} limited by knock.", c.missed, c.knock)).color(muted()));
            }
        }
        if let Some(e) = self.calibration.as_ref().and_then(|c| c.error.as_ref()) {
            ui.colored_label(bad(), e);
        }
        if !inject {
            let mut trial = self.cfg.clone();
            let r = convert_to_injection(&mut trial);
            let why = match r {
                Ok(()) | Err(NoConversion::Injected | NoConversion::NotSpark) => None,
                Err(NoConversion::Carburettor) => Some(t!("This engine has a carburettor: its jets make the mixture.")),
                Err(NoConversion::NoDucts) => Some(t!("This engine has no intake ducts to inject into.")),
            };
            ui.add_space(4.0);
            if ui.add_enabled(r.is_ok() && !running && !busy, egui::Button::new(format!("{}  {}", ic::DROP, t!("Fit injectors")))).on_hover_text(t!("Replaces the premixed charge by one injector per cylinder, sized for this engine, and rebuilds it. Open the preset again to go back.")).clicked() {
                let before = std::mem::replace(&mut self.cfg, trial);
                self.history_cfg.record(before, &self.cfg, "injectors");
                self.rebuild();
            }
            if let Some(w) = why {
                ui.small(RichText::new(w).color(muted()));
            }
        }
        ui.add_space(6.0);
        ui.horizontal_wrapped(|ui| {
            let file = || rfd::FileDialog::new().add_filter(t!("PistonForge maps"), &["toml"]);
            if ui.button(format!("{}  {}", ic::FLOPPY_DISK, t!("Save…"))).on_hover_text(t!("All the maps and settings of the control unit")).clicked()
                && let Some(p) = file().set_file_name(t!("maps.toml")).save_file()
            {
                self.sync_learned();
                self.ecu_msg = Some(match std::fs::write(&p, map_file(&self.cfg)) {
                    Ok(()) => (true, tf!("Saved: {}", p.display())),
                    Err(e) => (false, e.to_string()),
                });
            }
            if ui.button(format!("{}  {}", ic::FOLDER_OPEN, t!("Open…"))).clicked()
                && let Some(p) = file().pick_file()
            {
                match std::fs::read_to_string(&p).map_err(|e| e.to_string()).and_then(|s| read_maps(&s, &self.cfg)) {
                    Ok((e, other)) => {
                        let learned = e.learned.clone();
                        self.edit_ecu(e);
                        self.send(ModelCommand::EcuLearned(learned));
                        self.ecu_msg = Some(match other {
                            Some(n) => (false, tf!("Beware: maps made for “{n}”.")),
                            None => (true, t!("Maps loaded.").into()),
                        });
                    }
                    Err(e) => self.ecu_msg = Some((false, e)),
                }
            }
            let (which, k) = self.ecu_ui.shown();
            if ui.button(t!("Export CSV")).on_hover_text(t!("The map on screen, for a spreadsheet")).clicked()
                && let Some(p) = rfd::FileDialog::new().add_filter("CSV", &["csv"]).set_file_name(t!("map.csv")).save_file()
            {
                self.sync_learned();
                self.ecu_msg = Some(match std::fs::write(&p, to_csv(which.of(&self.cfg.ecu), self.cfg.ecu.load_axis, k)) {
                    Ok(()) => (true, tf!("Exported: {}", p.display())),
                    Err(e) => (false, e.to_string()),
                });
            }
            if ui.button(t!("Import CSV")).on_hover_text(t!("Into the map on screen, brought to its axes")).clicked()
                && let Some(p) = rfd::FileDialog::new().add_filter("CSV", &["csv"]).pick_file()
            {
                let read = std::fs::read_to_string(&p).map_err(|e| e.to_string()).and_then(|s| from_csv(&s, self.cfg.ecu.load_axis, k));
                self.ecu_msg = Some(match read {
                    Ok(m) => {
                        let mut e = self.cfg.ecu.clone();
                        *which.of_mut(&mut e) = m.resampled(e.ve.speeds(), e.ve.loads());
                        match e.check() {
                            Ok(()) => {
                                self.edit_ecu(e);
                                (true, t!("Map imported.").into())
                            }
                            Err(m) => (false, m),
                        }
                    }
                    Err(m) => (false, m),
                });
            }
        });
        if let Some((ok, m)) = &self.ecu_msg {
            ui.colored_label(if *ok { muted() } else { bad() }, m);
        }
    }

    /// Copies what the running engine has learned into the configuration.
    pub(crate) fn sync_learned(&mut self) {
        if let Some(s) = self.telemetry.as_ref().and_then(|t| t.snapshot.ecu.as_ref()) {
            self.cfg.ecu.learned = s.learned.resampled(self.cfg.ecu.ve.speeds(), self.cfg.ecu.ve.loads());
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cfg(name: &str) -> EngineConfig {
        crate::host::load_config(&format!("{}/../../presets/{name}.toml", env!("CARGO_MANIFEST_DIR"))).unwrap()
    }

    #[test]
    fn map_files_and_csv_round_trip() {
        let mut c = cfg("inline4_4t_si");
        c.ecu.ve.values_mut()[7] = 0.913;
        let (e, other) = read_maps(&map_file(&c), &c).unwrap();
        assert!(other.is_none() && (e.ve.values()[7] - 0.913).abs() < 1e-3);
        assert_eq!(read_maps(&map_file(&c), &cfg("v8_4t_si")).unwrap().1.as_deref(), Some(c.name.as_str()));
        assert!(read_maps("name = \"x\"\n", &c).is_err());
        let close = |a: &Map2| a.values().iter().zip(c.ecu.ve.values()).all(|(a, b)| (a - b).abs() < 1e-4) && a.loads().len() == c.ecu.ve.loads().len();
        let csv = to_csv(&c.ecu.ve, LoadAxis::Pressure, 100.0);
        assert!(close(&from_csv(&csv, LoadAxis::Pressure, 100.0).unwrap()));
        // As a French spreadsheet writes it.
        assert!(close(&from_csv(&csv.replace(',', ";").replace('.', ","), LoadAxis::Pressure, 100.0).unwrap()));
        assert!(from_csv("a,1,2\n1,x,3\n", LoadAxis::Pressure, 1.0).is_err());
    }

    /// A small calibration through the job of the interface: with the maps it leaves, the engine keeps the target λ
    /// without any correction, between the measured points too.
    /// Target λ of best torque: at full load of a four with injectors, rich of stoichiometry.
    #[test]
    #[cfg_attr(debug_assertions, ignore)]
    fn best_torque_lambda_is_rich_at_full_load() {
        let rpm = std::f64::consts::TAU / 60.0;
        let mut c = cfg("inline4_4t_si");
        c.cyclic_variability = 0.0;
        let _ = convert_to_injection(&mut c);
        let (s, loads) = ([3000.0 * rpm], [40e3, 60e3, 80e3, 100e3]);
        for m in [&mut c.ecu.ve, &mut c.ecu.lambda, &mut c.ecu.advance, &mut c.ecu.learned] {
            *m = m.resampled(&s, &loads);
        }
        let mut job = Calibration::start(&c, Options { ve: false, advance: false, knock_margin: 0.0, lambda: true });
        while job.is_running() {
            job.poll(&mut c.ecu);
            std::thread::sleep(std::time::Duration::from_millis(20));
        }
        job.poll(&mut c.ecu);
        assert!(job.error.is_none(), "{:?}", job.error);
        let full = c.ecu.lambda.at(s[0], 100e3);
        println!("full load: target λ {full:.3}");
        assert!((0.8..0.98).contains(&full), "{full}");
    }

    #[test]
    #[cfg_attr(debug_assertions, ignore)]
    fn calibrated_maps_hold_lambda_with_the_loop_off() {
        let rpm = std::f64::consts::TAU / 60.0;
        // A plenum and the pressure axis; no plenum and the throttle axis.
        for (name, axis, loads) in [("inline4_4t_si", LoadAxis::Pressure, [40e3, 60e3, 80e3, 100e3]), ("single_cylinder_4t_si_ducts", LoadAxis::Throttle, [0.1, 0.2, 0.4, 1.0])] {
            let mut c = cfg(name);
            c.cyclic_variability = 0.0;
            let _ = convert_to_injection(&mut c);
            assert!(has_injection(&c) && c.ecu.load_axis == axis, "{name}");
            let s = [2500.0 * rpm, 2750.0 * rpm, 3000.0 * rpm];
            for m in [&mut c.ecu.ve, &mut c.ecu.lambda, &mut c.ecu.advance, &mut c.ecu.learned] {
                *m = m.resampled(&s, &loads);
            }
            c.ecu.lambda.values_mut().fill(1.0);
            let mut job = Calibration::start(&c, Options { ve: true, advance: false, knock_margin: 0.0, lambda: false });
            while job.is_running() {
                job.poll(&mut c.ecu);
                std::thread::sleep(std::time::Duration::from_millis(20));
            }
            job.poll(&mut c.ecu);
            assert!(job.error.is_none() && job.done == 3, "{:?} {}", job.error, job.done);
            c.ecu.enabled = true;
            c.ecu.closed_loop = false;
            // On measured speeds, then between two of them: the surface is linear there, the engine is not.
            for (speed, throttle, limit) in [(3000.0, 1.0, 0.02), (3000.0, 0.15, 0.03), (2750.0, 0.3, 0.05), (2875.0, 0.2, 0.05)] {
                c.throttle = throttle;
                let mut e = sim_core::engine::Engine::new(c.clone(), speed * rpm).unwrap();
                e.warm_up(2).unwrap();
                e.run_cycles(20).unwrap();
                let r = e.last_cycle.as_ref().unwrap();
                let lambda = r.air_mass / r.fuel_mass / e.gas.afr_st;
                println!("{name}, {speed} rpm, throttle {throttle}, {:.0} kPa: λ {lambda:.4}", e.ecu.pressure / 1e3);
                assert!((lambda - 1.0).abs() < limit, "{name}, {speed} rpm, throttle {throttle}: {lambda}");
            }
        }
    }
}
