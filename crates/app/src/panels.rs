//! Time-control bar, driver controls and gauges (architecture §8.2, §9).

use std::f64::consts::TAU;
use std::time::{Duration, Instant};

use eframe::egui::{self, Color32, RichText};
use sim_audio::model::ModelCommand;
use sim_audio::runtime::{ModeKind, SpeedMode, StepAmount};

use crate::App;

const RPM: f64 = 60.0 / TAU;
const K_ABS: f64 = 273.15;

fn fmt_or(v: f64, prec: usize, unit: &str) -> String {
    if v.is_finite() { format!("{v:.prec$} {unit}") } else { format!("— {unit}") }
}

impl App {
    fn slow_k(&self) -> f64 {
        10f64.powf(self.slow_exp).clamp(1e-5, 0.999)
    }

    fn set_mode(&mut self, mode: SpeedMode) {
        if let Some(h) = &mut self.host {
            let _ = h.runtime.set_mode(mode);
        }
    }

    pub(crate) fn time_bar(&mut self, ui: &mut egui::Ui) {
        let stats = self.host.as_ref().map(|h| h.runtime.stats());
        ui.horizontal_wrapped(|ui| {
            let mode = stats.as_ref().map(|s| s.mode);
            if ui.selectable_label(mode == Some(ModeKind::RealTime) && !self.slow_on, "Temps réel").clicked() {
                self.slow_on = false;
                self.set_mode(SpeedMode::RealTime);
            }
            if ui.selectable_label(mode == Some(ModeKind::Pause), "Pause").clicked() {
                self.set_mode(SpeedMode::Pause);
            }
            if ui.selectable_label(mode == Some(ModeKind::Maximum), "Maximum").clicked() {
                self.slow_on = false;
                self.set_mode(SpeedMode::Maximum);
            }
            ui.separator();
            let mut changed = ui.checkbox(&mut self.slow_on, "Ralenti").changed();
            changed |= ui
                .add(egui::Slider::new(&mut self.slow_exp, -5.0..=-0.001).custom_formatter(|x, _| format!("k = {:.1e}", 10f64.powf(x))).custom_parser(|s| s.trim_start_matches("k =").trim().parse::<f64>().ok().map(|k| k.max(1e-5).log10())))
                .on_hover_text("Facteur de ralenti k (échelle logarithmique) : la simulation tourne à k × temps réel, le son est coupé.")
                .changed();
            if changed && self.slow_on {
                let k = self.slow_k();
                self.set_mode(SpeedMode::SlowMotion { k });
            } else if changed && !self.slow_on {
                self.set_mode(SpeedMode::RealTime);
            }
            ui.separator();
            let mut step = None;
            if ui.button("1 pas").clicked() {
                step = Some(StepAmount::Steps(1));
            }
            if ui.button("1°").clicked() {
                step = Some(StepAmount::CrankDegrees(1.0));
            }
            if ui.button("10°").clicked() {
                step = Some(StepAmount::CrankDegrees(10.0));
            }
            if ui.button("1 cycle").clicked() {
                step = Some(StepAmount::Cycles(1));
            }
            if let (Some(s), Some(h)) = (step, &mut self.host) {
                let _ = h.runtime.step(s);
            }
            ui.separator();
            let mut back = None;
            if ui.button("Début du cycle").clicked() {
                back = Some(0);
            }
            if ui.button("Cycle précédent").clicked() {
                back = Some(1);
            }
            if let (Some(n), Some(h)) = (back, &mut self.host) {
                let _ = h.runtime.rewind_to_cycle_start(n);
            }
        });
        if let Some(s) = stats {
            ui.label(format!(
                "Facteur temps réel : {} atteint / {} demandé   |   temps simulé {:.3} s   |   sous-alimentations audio : {}",
                fmt_or(s.rtf_achieved, 3, "×"),
                if s.rtf_requested.is_finite() { format!("{:.3e} ×", s.rtf_requested) } else { "max".into() },
                s.sim_time,
                s.underruns
            ));
        }
    }

    pub(crate) fn driver_bar(&mut self, ui: &mut egui::Ui) {
        let snap = self.telemetry.as_ref().map(|t| &t.snapshot);
        let rpm = snap.map(|s| s.omega * RPM).unwrap_or(0.0);
        let ignition = snap.map(|s| s.ignition).unwrap_or(true);
        ui.horizontal_wrapped(|ui| {
            ui.label(RichText::new(format!("{rpm:5.0} tr/min")).size(24.0).strong());
            ui.separator();
            ui.label("Papillon");
            ui.spacing_mut().slider_width = 360.0;
            let mut pct = self.throttle * 100.0;
            if ui.add(egui::Slider::new(&mut pct, 0.0..=100.0).suffix(" %")).changed() {
                self.throttle = pct / 100.0;
                self.cfg.throttle = self.throttle;
                self.send(ModelCommand::Throttle(self.throttle));
            }
            ui.separator();
            let starter = ui.add(egui::Button::new(RichText::new("Démarreur (maintenir)").size(16.0)).min_size(egui::vec2(170.0, 32.0)));
            let held = starter.is_pointer_button_down_on();
            if held != self.starter_held {
                self.starter_held = held;
                if self.auto_start.is_none() {
                    self.send(ModelCommand::Starter(held));
                }
            }
            if ui.button("Démarrer").on_hover_text("Lance le démarreur jusqu'à 1000 tr/min ou 5 s.").clicked() {
                self.auto_start = Some(Instant::now());
                self.send(ModelCommand::Starter(true));
            }
            if let Some(t0) = self.auto_start {
                if rpm > 1000.0 || t0.elapsed() > Duration::from_secs(5) {
                    self.auto_start = None;
                    self.send(ModelCommand::Starter(self.starter_held));
                }
            }
            let mut ign = ignition;
            if ui.checkbox(&mut ign, "Allumage").changed() {
                self.send(ModelCommand::Ignition(ign));
            }
            ui.separator();
            let mut changed = ui.checkbox(&mut self.hold_on, "Tenir le régime").on_hover_text("Mode banc : régime imposé. Décoché : vilebrequin libre.").changed();
            changed |= ui.add(egui::DragValue::new(&mut self.hold_rpm).range(100.0..=20000.0).speed(10.0).suffix(" tr/min")).changed();
            if changed {
                let cmd = if self.hold_on { Some(self.hold_rpm / RPM) } else { None };
                self.send(ModelCommand::HoldSpeed(cmd));
            }
        });
    }

    pub(crate) fn send(&mut self, cmd: ModelCommand) {
        if let Some(h) = &mut self.host {
            let _ = h.runtime.send(cmd);
        }
    }

    pub(crate) fn gauges(&mut self, ui: &mut egui::Ui) {
        ui.heading("Instruments");
        let Some(t) = &self.telemetry else {
            ui.label("En attente de la simulation…");
            return;
        };
        let s = &t.snapshot;
        let wall = |key: &str| s.walls.iter().find(|(n, _)| n.contains(key)).map(|(_, t)| t - K_ABS);
        let temp = |ui: &mut egui::Ui, label: &str, v: Option<f64>| {
            ui.label(label);
            ui.label(v.map_or("—".to_string(), |c| format!("{c:.0} °C")));
            ui.end_row();
        };
        egui::Grid::new("gauge_grid").num_columns(2).show(ui, |ui| {
            ui.label("Régime");
            ui.label(format!("{:.0} tr/min", s.omega * RPM));
            ui.end_row();
            ui.label("Pression cylindre");
            ui.label(format!("{:.2} bar", s.p / 1e5));
            ui.end_row();
            match s.coolant {
                Some(c) => temp(ui, "Liquide de refroidissement", Some(c - K_ABS)),
                None => temp(ui, "Culasse (refroidie par air)", Some(s.head - K_ABS)),
            }
            temp(ui, "Huile", Some(s.oil - K_ABS));
            temp(ui, "Soupape d'échappement", wall("valve"));
            temp(ui, "Piston", wall("piston"));
            temp(ui, "Culasse", wall("head"));
            temp(ui, "Chemise", wall("liner"));
            temp(ui, "Conduit d'échappement", wall("exhaust_port"));
            if let Some(th) = s.thermostat {
                ui.label("Thermostat");
                ui.label(format!("{:.0} %{}", th * 100.0, if s.fan { " · ventilateur" } else { "" }));
                ui.end_row();
            }
            ui.label("Batterie");
            ui.label(format!("{:.1} V", s.battery_voltage));
            ui.end_row();
            ui.label("Démarreur");
            ui.label(if s.starter { "engagé" } else { "repos" });
            ui.end_row();
            ui.label("Allumage");
            ui.label(if s.ignition { "actif" } else { "coupé" });
            ui.end_row();
            ui.label("Avance utilisée");
            ui.label(format!("{:.1}° avant PMH", s.advance_deg));
            ui.end_row();
            for (k, (w, pr, m, pw)) in s.turbos.iter().enumerate() {
                ui.label(format!("Turbo {}", k + 1));
                ui.label(format!("{:.0} tr/min · Π {:.2} · {:.0} g/s · {:.1}/{:.1} kW", w * RPM, pr, m * 1e3, pw[0] / 1e3, pw[1] / 1e3));
                ui.end_row();
            }
            for (name, open) in &s.valves {
                ui.label(format!("Vanne {name}"));
                ui.label(format!("{:.0} % ouverte", open * 100.0));
                ui.end_row();
            }
            ui.label("Cycles");
            ui.label(s.cycles.to_string());
            ui.end_row();
        });
        ui.separator();
        ui.heading("Dernier cycle");
        match &s.last_cycle {
            None => {
                ui.label("Aucun cycle terminé.");
            }
            Some(c) => {
                ui.label("Bilan énergétique du carburant");
                let names = ["Travail effectif", "Frottement", "Parois", "Échappement"];
                let colors = [Color32::from_rgb(80, 170, 90), Color32::from_rgb(200, 160, 60), Color32::from_rgb(200, 90, 70), Color32::from_rgb(120, 120, 200)];
                for ((n, f), col) in names.iter().zip(c.energy_split).zip(colors) {
                    let f = if f.is_finite() { f.clamp(0.0, 1.0) } else { 0.0 };
                    ui.add(egui::ProgressBar::new(f as f32).fill(col).text(format!("{n} {:.1} %", f * 100.0)));
                }
                ui.add_space(4.0);
                egui::Grid::new("cycle_grid").num_columns(2).show(ui, |ui| {
                    let mut row = |l: &str, v: String| {
                        ui.label(l);
                        ui.label(v);
                        ui.end_row();
                    };
                    row("PMI", fmt_or(c.imep / 1e5, 2, "bar"));
                    row("PME", fmt_or(c.bmep / 1e5, 2, "bar"));
                    row("Couple", fmt_or(c.torque, 1, "N·m"));
                    row("Puissance", fmt_or(c.power / 1e3, 2, "kW"));
                    row("Rend. volumétrique", fmt_or(c.volumetric_efficiency * 100.0, 1, "%"));
                    row("CSE", fmt_or(c.bsfc, 0, "g/kWh"));
                    row("Pression max", fmt_or(c.p_max / 1e5, 1, "bar"));
                    row("Cliquetis", c.knock_angle.map_or("non".into(), |a| format!("oui ({a:.0}° APMH)")));
                    let afr = sim_core::thermo::mixture::GasModel::new(sim_core::thermo::mixture::FuelSpec::isooctane()).afr_st;
                    if c.air_mass > 0.0 {
                        row("Richesse admise", format!("{:.3}", c.fuel_mass / c.air_mass * afr));
                    }
                    row("Ratés", format!("{} / {}", c.misfires, c.cylinders.len()));
                    row(
                        "Brûlé dans les conduits",
                        format!("adm. {:.2} mg, éch. {:.2} mg", c.duct_fuel_burned[0] * 1e6, c.duct_fuel_burned[1] * 1e6),
                    );
                });
            }
        }
    }
}
