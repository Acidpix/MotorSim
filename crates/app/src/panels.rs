//! Time-control bar, driver controls and gauges (architecture §8.2, §9).

use std::f64::consts::TAU;

use eframe::egui::{self, Color32};
use sim_audio::model::ModelCommand;
use sim_audio::runtime::{ModeKind, SpeedMode, StepAmount};

use crate::App;

const RPM: f64 = 60.0 / TAU;
const K_ABS: f64 = 273.15;
/// Starter and slow-motion buttons: colours used by no other control.
const STARTER: Color32 = Color32::from_rgb(245, 140, 50);
const SLOW: Color32 = Color32::from_rgb(175, 125, 250);

fn fmt_or(v: f64, prec: usize, unit: &str) -> String {
    if v.is_finite() { format!("{v:.prec$} {unit}") } else { format!("— {unit}") }
}

/// Reads back a number padded by [`crate::ui_kit::fig`].
fn parse_padded(s: &str) -> Option<f64> {
    s.replace('\u{2007}', "").trim().trim_end_matches("tr/min").trim_end_matches('%').trim().replace(',', ".").parse().ok()
}

/// Rounded to two significant digits.
fn two_digits(v: f64) -> f64 {
    let p = 10f64.powf(v.max(1e-9).log10().floor() - 1.0);
    (v / p).round() * p
}

/// Whole number with a thin space every three digits; one decimal under 10.
fn thousands(v: f64) -> String {
    if v < 9.95 {
        return format!("{v:.1}").replace('.', ",");
    }
    let d = format!("{v:.0}");
    let mut out = String::new();
    for (i, c) in d.chars().enumerate() {
        if i > 0 && (d.len() - i) % 3 == 0 {
            out.push('\u{202f}');
        }
        out.push(c);
    }
    out
}

/// A duration in words, `s` seconds.
fn duration(s: f64) -> String {
    match s {
        s if s < 90.0 => format!("{s:.0} secondes"),
        s if s < 5400.0 => format!("{:.0} minutes", s / 60.0),
        s => format!("{:.0} heures", s / 3600.0),
    }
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

    /// Control strip shown under every workspace: driver controls (start, pause, stop, throttle,
    /// starter, ignition, speed hold) and time control (slow motion, steps, rewind).
    pub(crate) fn control_strip(&mut self, ui: &mut egui::Ui) {
        use crate::load_pane::LoadMode;
        use crate::theme::{accent, muted, strong};
        use crate::ui_kit::{color_button, fig};
        use egui_phosphor::regular as ic;
        let snap = self.telemetry.as_ref().map(|t| &t.snapshot);
        let rpm = snap.map(|s| s.omega * RPM).unwrap_or(0.0);
        let ignition = snap.map(|s| s.ignition).unwrap_or(true);
        let cranking = snap.is_some_and(|s| s.starter);
        let stats = self.host.as_ref().map(|h| h.runtime.stats());
        let mode = stats.as_ref().map(|s| s.mode);
        let paused = mode == Some(ModeKind::Pause);
        let sep = |ui: &mut egui::Ui| {
            ui.add_space(1.0);
            ui.separator();
            ui.add_space(1.0);
        };
        let small = |ui: &mut egui::Ui, t: &str| {
            ui.label(egui::RichText::new(t).size(12.0).color(muted()));
        };
        ui.horizontal_centered(|ui| {
            ui.spacing_mut().item_spacing.x = 5.0;
            ui.spacing_mut().button_padding.x = 7.0;
            // Driver.
            let (go, halt) = (crate::theme::good(), crate::theme::bad());
            let running = ignition && rpm > 300.0 && !paused;
            if color_button(ui, ic::PLAY, "Marche", "Lance le moteur tout seul : contact, démarreur jusqu'à 1000 tr/min, reprise du temps réel", go, running).clicked() {
                self.slow_on = false;
                self.set_mode(SpeedMode::RealTime);
                self.send(ModelCommand::Ignition(true));
                if rpm < 500.0 {
                    self.auto_start = Some(std::time::Instant::now());
                    self.send(ModelCommand::Starter(true));
                }
            }
            if color_button(ui, ic::PAUSE, "Pause", "Fige la simulation, ou la reprend", accent(), paused).clicked() {
                self.do_action(crate::input::Action::Pause);
            }
            if color_button(ui, ic::STOP, "Arrêt", "Coupe le contact : le moteur s'arrête", halt, !ignition).clicked() {
                self.send(ModelCommand::Ignition(false));
            }
            sep(ui);
            // Starter motor: held like a key, lit while it cranks.
                        let held = color_button(ui, ic::KEY, "Démarreur", "Maintenir : le démarreur électrique entraîne le moteur, comme la clé tournée à fond. Relâcher dès qu'il tourne seul.", STARTER, cranking).is_pointer_button_down_on();
            if held != self.starter_held {
                self.starter_held = held;
                if self.auto_start.is_none() {
                    self.send(ModelCommand::Starter(held));
                }
            }
            if color_button(ui, ic::LIGHTNING, "Contact", "Allumage et injection : marche ou arrêt", go, ignition).clicked() {
                self.send(ModelCommand::Ignition(!ignition));
            }
            sep(ui);
            ui.label(egui::RichText::new(fig(rpm, 5, 0)).font(strong(16.0)));
            small(ui, "tr/min");
            sep(ui);
            small(ui, "Papillon");
            let mut thr = self.throttle * 100.0;
            ui.spacing_mut().slider_width = 50.0;
            if ui.add(egui::Slider::new(&mut thr, 0.0..=100.0).suffix(" %").fixed_decimals(0).custom_formatter(|v, _| fig(v, 3, 0)).custom_parser(parse_padded)).changed() {
                self.throttle = thr / 100.0;
                self.cfg.throttle = self.throttle;
                self.send(ModelCommand::Throttle(self.throttle));
            }
            let mut on = self.load.mode == LoadMode::Hold;
            let mut hold_changed = ui.checkbox(&mut on, "Régime").on_hover_text("Coché : le banc tient ce régime. Voir la carte « Charge du moteur » pour un frein ou un véhicule.").changed();
            if hold_changed {
                self.load.mode = if on { LoadMode::Hold } else { LoadMode::Free };
            }
            let target = egui::DragValue::new(&mut self.load.hold_rpm).range(100.0..=20000.0).speed(10.0).suffix(" tr/min");
            hold_changed |= ui.add(target.custom_formatter(|v, _| fig(v, 5, 0)).custom_parser(parse_padded)).changed() && on;
            if hold_changed {
                self.send_load();
            }
            sep(ui);
            // Time: real time unless slowed down.
            let mut changed = false;
            if color_button(ui, ic::HOURGLASS_MEDIUM, "Ralenti", "Ralentit la simulation pour voir les détails (son coupé)", SLOW, self.slow_on).clicked() {
                self.slow_on = !self.slow_on;
                changed = true;
            }
            ui.spacing_mut().slider_width = 60.0;
            // The slider shows how many times slower than reality.
            let mut div = 1.0 / self.slow_k();
            let slider = egui::Slider::new(&mut div, 2.0..=1e5).logarithmic(true).show_value(false);
            if ui.add(slider).on_hover_text("De 2 fois à 100 000 fois plus lent que la réalité").changed() {
                self.slow_exp = -two_digits(div).log10();
                changed |= self.slow_on;
            }
            let div = two_digits(1.0 / self.slow_k());
            ui.label(egui::RichText::new(format!("{} × plus lent", thousands(div))).color(if self.slow_on { SLOW } else { muted() }))
                .on_hover_text(format!("Une seconde du moteur dure {} à l'écran.", duration(div)));
            if changed {
                let mode = if self.slow_on { SpeedMode::SlowMotion { k: self.slow_k() } } else { SpeedMode::RealTime };
                self.set_mode(mode);
            }
            sep(ui);
            let mut step = None;
            for (label, tip, amount) in [
                ("1 pas", "Avance d'un pas de calcul", StepAmount::Steps(1)),
                ("1°", "Avance d'un degré vilebrequin", StepAmount::CrankDegrees(1.0)),
                ("10°", "Avance de dix degrés vilebrequin", StepAmount::CrankDegrees(10.0)),
                ("1 cycle", "Avance d'un cycle complet", StepAmount::Cycles(1)),
            ] {
                if ui.small_button(label).on_hover_text(tip).clicked() {
                    step = Some(amount);
                }
            }
            if let (Some(s), Some(h)) = (step, &mut self.host) {
                let _ = h.runtime.step(s);
            }
            let mut back = None;
            if ui.small_button(ic::SKIP_BACK).on_hover_text("Retour au début du cycle").clicked() {
                back = Some(0);
            }
            if ui.small_button(ic::REWIND).on_hover_text("Retour au cycle précédent").clicked() {
                back = Some(1);
            }
            if let (Some(n), Some(h)) = (back, &mut self.host) {
                let _ = h.runtime.rewind_to_cycle_start(n);
            }
            if let Some(s) = &stats {
                if s.underruns > 0 {
                    ui.label(egui::RichText::new(format!("{} {}", ic::WARNING, s.underruns)).size(12.0).color(crate::theme::warn()))
                        .on_hover_text("Coupures du son : la simulation n'a pas fourni les échantillons à temps.");
                }
            }
        });
    }

    pub(crate) fn send(&mut self, cmd: ModelCommand) {
        if let Some(h) = &mut self.host {
            let _ = h.runtime.send(cmd);
        }
    }

    pub(crate) fn gauges(&mut self, ui: &mut egui::Ui) {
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn slow_motion_wording() {
        assert_eq!(thousands(two_digits(99_870.0)), "100\u{202f}000");
        assert_eq!(thousands(two_digits(1234.0)), "1\u{202f}200");
        assert_eq!(thousands(2.0), "2,0");
        assert_eq!(duration(1000.0), "17 minutes");
    }
}
