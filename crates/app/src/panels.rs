//! Time-control bar, driver controls and gauges (architecture §8.2, §9).

use sim_core::{t, tf};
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
    s.replace('\u{2007}', "").trim().trim_end_matches(t!("tr/min", "rpm")).trim_end_matches('%').trim().replace(',', ".").parse().ok()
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
        s if s < 90.0 => tf!("{s:.0} secondes", "{s:.0} seconds"),
        s if s < 5400.0 => tf!("{:.0} minutes", "{:.0} minutes", s / 60.0),
        s => tf!("{:.0} heures", "{:.0} hours", s / 3600.0),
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
            if color_button(ui, ic::PLAY, t!("Marche", "Start"), t!("Lance le moteur tout seul : contact, démarreur jusqu'à 1000 tr/min, reprise du temps réel", "Starts the engine on its own: ignition, starter up to 1000 rpm, back to real time"), go, running).clicked() {
                self.slow_on = false;
                self.set_mode(SpeedMode::RealTime);
                self.send(ModelCommand::Ignition(true));
                if rpm < 500.0 {
                    self.auto_start = Some(std::time::Instant::now());
                    self.send(ModelCommand::Starter(true));
                }
            }
            if color_button(ui, ic::PAUSE, "Pause", t!("Fige la simulation, ou la reprend", "Freezes the simulation, or resumes it"), accent(), paused).clicked() {
                self.do_action(crate::input::Action::Pause);
            }
            if color_button(ui, ic::STOP, t!("Arrêt", "Stop"), t!("Coupe le contact : le moteur s'arrête", "Switches the ignition off: the engine stops"), halt, !ignition).clicked() {
                self.send(ModelCommand::Ignition(false));
            }
            sep(ui);
            // Starter motor: held like a key, lit while it cranks.
                        let held = color_button(ui, ic::KEY, t!("Démarreur", "Starter"), t!("Maintenir : le démarreur électrique entraîne le moteur, comme la clé tournée à fond. Relâcher dès qu'il tourne seul.", "Hold: the electric starter turns the engine, like the key turned all the way. Release as soon as it runs on its own."), STARTER, cranking).is_pointer_button_down_on();
            if held != self.starter_held {
                self.starter_held = held;
                if self.auto_start.is_none() {
                    self.send(ModelCommand::Starter(held));
                }
            }
            if color_button(ui, ic::LIGHTNING, t!("Contact", "Ignition"), t!("Allumage et injection : marche ou arrêt", "Spark and injection: on or off"), go, ignition).clicked() {
                self.send(ModelCommand::Ignition(!ignition));
            }
            sep(ui);
            ui.label(egui::RichText::new(fig(rpm, 5, 0)).font(strong(16.0)));
            small(ui, t!("tr/min", "rpm"));
            sep(ui);
            small(ui, t!("Papillon", "Throttle"));
            let mut thr = self.throttle * 100.0;
            ui.spacing_mut().slider_width = 50.0;
            if ui.add(egui::Slider::new(&mut thr, 0.0..=100.0).suffix(" %").fixed_decimals(0).custom_formatter(|v, _| fig(v, 3, 0)).custom_parser(parse_padded)).changed() {
                self.throttle = thr / 100.0;
                self.cfg.throttle = self.throttle;
                self.send(ModelCommand::Throttle(self.throttle));
            }
            let mut on = self.load.mode == LoadMode::Hold;
            let mut hold_changed = ui.checkbox(&mut on, t!("Régime", "Speed")).on_hover_text(t!("Coché : le banc tient ce régime. Voir la carte « Charge du moteur » pour un frein ou un véhicule.", "Ticked: the dyno holds this speed. See the “Engine load” card for a brake or a vehicle.")).changed();
            if hold_changed {
                self.load.mode = if on { LoadMode::Hold } else { LoadMode::Free };
            }
            let target = egui::DragValue::new(&mut self.load.hold_rpm).range(100.0..=20000.0).speed(10.0).suffix(t!(" tr/min", " rpm"));
            hold_changed |= ui.add(target.custom_formatter(|v, _| fig(v, 5, 0)).custom_parser(parse_padded)).changed() && on;
            if hold_changed {
                self.send_load();
            }
            sep(ui);
            // Time: real time unless slowed down.
            let mut changed = false;
            if color_button(ui, ic::HOURGLASS_MEDIUM, t!("Ralenti", "Slow motion"), t!("Ralentit la simulation pour voir les détails (son coupé)", "Slows the simulation down to see the details (sound off)"), SLOW, self.slow_on).clicked() {
                self.slow_on = !self.slow_on;
                changed = true;
            }
            ui.spacing_mut().slider_width = 60.0;
            // The slider shows how many times slower than reality.
            let mut div = 1.0 / self.slow_k();
            let slider = egui::Slider::new(&mut div, 2.0..=1e5).logarithmic(true).show_value(false);
            if ui.add(slider).on_hover_text(t!("De 2 fois à 100 000 fois plus lent que la réalité", "From 2 times to 100,000 times slower than reality")).changed() {
                self.slow_exp = -two_digits(div).log10();
                changed |= self.slow_on;
            }
            let div = two_digits(1.0 / self.slow_k());
            ui.label(egui::RichText::new(tf!("{} × plus lent", "{} × slower", thousands(div))).color(if self.slow_on { SLOW } else { muted() }))
                .on_hover_text(tf!("Une seconde du moteur dure {} à l'écran.", "One second of the engine lasts {} on screen.", duration(div)));
            if changed {
                let mode = if self.slow_on { SpeedMode::SlowMotion { k: self.slow_k() } } else { SpeedMode::RealTime };
                self.set_mode(mode);
            }
            sep(ui);
            let mut step = None;
            for (label, tip, amount) in [
                (t!("1 pas", "1 step"), t!("Avance d'un pas de calcul", "Advances by one computation step"), StepAmount::Steps(1)),
                ("1°", t!("Avance d'un degré vilebrequin", "Advances by one crank degree"), StepAmount::CrankDegrees(1.0)),
                ("10°", t!("Avance de dix degrés vilebrequin", "Advances by ten crank degrees"), StepAmount::CrankDegrees(10.0)),
                ("1 cycle", t!("Avance d'un cycle complet", "Advances by a full cycle"), StepAmount::Cycles(1)),
            ] {
                if ui.small_button(label).on_hover_text(tip).clicked() {
                    step = Some(amount);
                }
            }
            if let (Some(s), Some(h)) = (step, &mut self.host) {
                let _ = h.runtime.step(s);
            }
            let mut back = None;
            if ui.small_button(ic::SKIP_BACK).on_hover_text(t!("Retour au début du cycle", "Back to the start of the cycle")).clicked() {
                back = Some(0);
            }
            if ui.small_button(ic::REWIND).on_hover_text(t!("Retour au cycle précédent", "Back to the previous cycle")).clicked() {
                back = Some(1);
            }
            if let (Some(n), Some(h)) = (back, &mut self.host) {
                let _ = h.runtime.rewind_to_cycle_start(n);
            }
            if let Some(s) = &stats {
                if s.underruns > 0 {
                    ui.label(egui::RichText::new(format!("{} {}", ic::WARNING, s.underruns)).size(12.0).color(crate::theme::warn()))
                        .on_hover_text(t!("Coupures du son : la simulation n'a pas fourni les échantillons à temps.", "Sound dropouts: the simulation did not deliver the samples in time."));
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
            ui.label(t!("En attente de la simulation…", "Waiting for the simulation…"));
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
            ui.label(t!("Régime", "Speed"));
            ui.label(tf!("{:.0} tr/min", "{:.0} rpm", s.omega * RPM));
            ui.end_row();
            ui.label(t!("Pression cylindre", "Cylinder pressure"));
            ui.label(format!("{:.2} bar", s.p / 1e5));
            ui.end_row();
            match s.coolant {
                Some(c) => temp(ui, t!("Liquide de refroidissement", "Coolant"), Some(c - K_ABS)),
                None => temp(ui, t!("Culasse (refroidie par air)", "Cylinder head (air-cooled)"), Some(s.head - K_ABS)),
            }
            temp(ui, t!("Huile", "Oil"), Some(s.oil - K_ABS));
            temp(ui, t!("Soupape d'échappement", "Exhaust valve"), wall("valve"));
            temp(ui, "Piston", wall("piston"));
            temp(ui, t!("Culasse", "Cylinder head"), wall("head"));
            temp(ui, t!("Chemise", "Liner"), wall("liner"));
            temp(ui, t!("Conduit d'échappement", "Exhaust port"), wall("exhaust_port"));
            if let Some(th) = s.thermostat {
                ui.label("Thermostat");
                ui.label(format!("{:.0} %{}", th * 100.0, if s.fan { t!(" · ventilateur", " · fan") } else { "" }));
                ui.end_row();
            }
            ui.label(t!("Batterie", "Battery"));
            ui.label(format!("{:.1} V", s.battery_voltage));
            ui.end_row();
            ui.label(t!("Démarreur", "Starter"));
            ui.label(if s.starter { t!("engagé", "engaged") } else { t!("repos", "idle") });
            ui.end_row();
            ui.label(t!("Allumage", "Ignition"));
            ui.label(if s.ignition { t!("actif", "on") } else { t!("coupé", "off") });
            ui.end_row();
            ui.label(t!("Avance utilisée", "Advance used"));
            ui.label(tf!("{:.1}° avant PMH", "{:.1}° before TDC", s.advance_deg));
            ui.end_row();
            for (k, (w, pr, m, pw)) in s.turbos.iter().enumerate() {
                ui.label(tf!("Turbo {}", "Turbo {}", k + 1));
                ui.label(tf!("{:.0} tr/min · Π {:.2} · {:.0} g/s · {:.1}/{:.1} kW", "{:.0} rpm · Π {:.2} · {:.0} g/s · {:.1}/{:.1} kW", w * RPM, pr, m * 1e3, pw[0] / 1e3, pw[1] / 1e3));
                ui.end_row();
            }
            for (name, open) in &s.valves {
                ui.label(tf!("Vanne {name}", "Valve {name}"));
                ui.label(tf!("{:.0} % ouverte", "{:.0} % open", open * 100.0));
                ui.end_row();
            }
            ui.label("Cycles");
            ui.label(s.cycles.to_string());
            ui.end_row();
        });
        ui.separator();
        ui.heading(t!("Dernier cycle", "Last cycle"));
        match &s.last_cycle {
            None => {
                ui.label(t!("Aucun cycle terminé.", "No completed cycle."));
            }
            Some(c) => {
                ui.label(t!("Bilan énergétique du carburant", "Fuel energy balance"));
                let names = [t!("Travail effectif", "Brake work"), t!("Frottement", "Friction"), t!("Parois", "Walls"), t!("Échappement", "Exhaust")];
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
                    row(t!("PMI", "IMEP"), fmt_or(c.imep / 1e5, 2, "bar"));
                    row(t!("PME", "BMEP"), fmt_or(c.bmep / 1e5, 2, "bar"));
                    row(t!("Couple", "Torque"), fmt_or(c.torque, 1, "N·m"));
                    row(t!("Puissance", "Power"), fmt_or(c.power / 1e3, 2, "kW"));
                    row(t!("Rend. volumétrique", "Vol. efficiency"), fmt_or(c.volumetric_efficiency * 100.0, 1, "%"));
                    row(t!("CSE", "BSFC"), fmt_or(c.bsfc, 0, "g/kWh"));
                    row(t!("Imbrûlés et CO (échappement)", "Unburned and CO (exhaust)"), fmt_or(c.chemical_loss * 100.0, 1, "%"));
                    row(t!("Pression max", "Max pressure"), fmt_or(c.p_max / 1e5, 1, "bar"));
                    row(t!("Cliquetis", "Knock"), c.knock_angle.map_or(t!("non", "no").into(), |a| tf!("oui ({a:.0}° APMH)", "yes ({a:.0}° ATDC)")));
                    let afr = sim_core::thermo::mixture::GasModel::new(self.cfg.fuel.clone()).afr_st;
                    if c.air_mass > 0.0 {
                        row(t!("Richesse admise", "Trapped equiv. ratio"), format!("{:.3}", c.fuel_mass / c.air_mass * afr));
                    }
                    row(t!("Ratés", "Misfires"), format!("{} / {}", c.misfires, c.cylinders.len()));
                    row(
                        t!("Brûlé dans les conduits", "Burned in the ducts"),
                        tf!("adm. {:.2} mg, éch. {:.2} mg", "int. {:.2} mg, exh. {:.2} mg", c.duct_fuel_burned[0] * 1e6, c.duct_fuel_burned[1] * 1e6),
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
