//! Time-control bar, driver controls and gauges (architecture §8.2, §9).

use sim_core::{t, tf};
use std::f64::consts::TAU;

use eframe::egui;
use sim_audio::model::ModelCommand;
use sim_audio::runtime::{ModeKind, SpeedMode, StepAmount};

use crate::App;
use crate::ui_kit::{horsepower, kw_and_ps};

const RPM: f64 = 60.0 / TAU;
const K_ABS: f64 = 273.15;
/// Space between two groups of the control strip.
const GROUP_GAP: f32 = 18.0;

fn fmt_or(v: f64, prec: usize, unit: &str) -> String {
    if v.is_finite() { format!("{v:.prec$} {unit}") } else { format!("— {unit}") }
}

/// Reads back a number padded by [`crate::ui_kit::fig`].
fn parse_padded(s: &str) -> Option<f64> {
    s.replace('\u{2007}', "").trim().trim_end_matches(t!("rpm")).trim_end_matches('%').trim().replace(',', ".").parse().ok()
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
        s if s < 90.0 => tf!("{s:.0} seconds"),
        s if s < 5400.0 => tf!("{:.0} minutes", s / 60.0),
        s => tf!("{:.0} hours", s / 3600.0),
    }
}

impl App {
    fn slow_k(&self) -> f64 {
        10f64.powf(self.slow_exp).clamp(1e-5, 0.999)
    }

    /// Simulated time per real time, 0 when paused.
    pub(crate) fn time_speed(&self) -> f64 {
        let Some(stats) = self.host.as_ref().map(|h| h.runtime.stats()) else { return 0.0 };
        match stats.mode {
            ModeKind::RealTime => 1.0,
            ModeKind::SlowMotion => self.slow_k(),
            ModeKind::Pause | ModeKind::Step => 0.0,
            ModeKind::Maximum => stats.rtf_achieved.max(1.0),
        }
    }

    fn set_mode(&mut self, mode: SpeedMode) {
        if let Some(h) = &mut self.host {
            let _ = h.runtime.set_mode(mode);
        }
    }

    /// Control strip shown under every workspace: driver controls (start, pause, throttle,
    /// starter, ignition, speed hold) and time control (slow motion, steps, rewind). Drawn as the web site:
    /// hairline pills, groups set apart by space alone.
    pub(crate) fn control_strip(&mut self, ui: &mut egui::Ui, two_rows: bool) {
        let row = |app: &mut App, ui: &mut egui::Ui, both: bool| {
            ui.horizontal(|ui| {
                ui.spacing_mut().item_spacing.x = 6.0;
                // A rail lit up to its handle.
                ui.visuals_mut().slider_trailing_fill = true;
                ui.set_min_height(38.0);
                if app.is_computing() {
                    ui.disable();
                }
                let start = ui.cursor().min.x;
                app.driver_controls(ui);
                let driver = ui.min_rect().max.x - start;
                if both {
                    ui.add_space(GROUP_GAP);
                    app.time_controls(ui);
                }
                (driver, ui.min_rect().max.x - start)
            })
            .inner
        };
        if two_rows {
            ui.vertical(|ui| {
                let (driver, _) = row(self, ui, false);
                let time = ui
                    .horizontal(|ui| {
                        ui.spacing_mut().item_spacing.x = 6.0;
                        ui.visuals_mut().slider_trailing_fill = true;
                        ui.set_min_height(38.0);
                        if self.is_computing() {
                            ui.disable();
                        }
                        let start = ui.cursor().min.x;
                        self.time_controls(ui);
                        ui.min_rect().max.x - start
                    })
                    .inner;
                self.strip_width = driver + GROUP_GAP + time;
            });
        } else {
            ui.horizontal_centered(|ui| self.strip_width = row(self, ui, true).1);
        }
    }

    /// Starting, pausing, starter, ignition, speed, throttle and speed hold.
    fn driver_controls(&mut self, ui: &mut egui::Ui) {
        use crate::load_pane::{DynoControl, LoadMode};
        use crate::theme::{self, muted, text};
        use crate::ui_kit::{Sign, fig, round_button, text_button, underlined};
        let snap = self.telemetry.as_ref().map(|t| &t.snapshot);
        let rpm = snap.map(|s| s.omega * RPM).unwrap_or(0.0);
        let ignition = snap.map(|s| s.ignition).unwrap_or(true);
        let cranking = snap.is_some_and(|s| s.starter);
        let stats = self.host.as_ref().map(|h| h.runtime.stats());
        let mode = stats.as_ref().map(|s| s.mode);
        let paused = mode == Some(ModeKind::Pause);
        let group = |ui: &mut egui::Ui| ui.add_space(GROUP_GAP);
        let small = |ui: &mut egui::Ui, t: &str| {
            ui.label(theme::kicker(t, 9.5, muted()));
        };
        // Driver.
        let running = ignition && rpm > 300.0 && !paused;
        if round_button(ui, Sign::Play, t!("Start engine"), t!("Starts the engine on its own: ignition, starter up to 1000 rpm, back to real time"), running).clicked() {
            self.slow_on = false;
            self.set_mode(SpeedMode::RealTime);
            self.send(ModelCommand::Ignition(true));
            if rpm < 500.0 {
                self.auto_start = Some(std::time::Instant::now());
                self.send(ModelCommand::Starter(true));
            }
        }
        if round_button(ui, Sign::Pause, t!("Pause"), t!("Freezes the simulation, or resumes it"), paused).clicked() {
            self.do_action(crate::input::Action::Pause);
        }
        group(ui);
        // Starter motor: held like a key, lit while it cranks.
        let held = text_button(ui, t!("Starter"), t!("Hold: the electric starter turns the engine, like the key turned all the way. Release as soon as it runs on its own."), cranking).is_pointer_button_down_on();
        if held != self.starter_held {
            self.starter_held = held;
            if self.auto_start.is_none() {
                self.send(ModelCommand::Starter(held));
            }
        }
        if text_button(ui, t!("Ignition key"), t!("Spark and injection: on or off"), ignition).clicked() {
            self.send(ModelCommand::Ignition(!ignition));
        }
        group(ui);
        ui.label(egui::RichText::new(fig(rpm, 5, 0)).font(theme::light(27.0)).color(text()));
        small(ui, t!("rpm"));
        group(ui);
        small(ui, t!("Throttle"));
        let mut thr = self.throttle * 100.0;
        ui.spacing_mut().slider_width = 70.0;
        let slid = ui.add(crate::ui_kit::slider(&mut thr, 0.0..=100.0).show_value(false)).changed();
        let typed = underlined(ui, |ui| ui.add(crate::ui_kit::num_field(&mut thr).range(0.0..=100.0).suffix(" %").custom_formatter(|v, _| fig(v, 3, 0)).custom_parser(parse_padded))).changed();
        if slid || typed {
            self.throttle = thr / 100.0;
            self.cfg.throttle = self.throttle;
            self.send(ModelCommand::Throttle(self.throttle));
        }
        group(ui);
        let mut on = self.load.mode == LoadMode::Dyno && self.load.control == DynoControl::Speed;
        let mut hold_changed = text_button(ui, t!("Speed"), t!("Ticked: the dyno holds this speed. See the “Engine load” card (Home, Simulation) for a brake or a vehicle."), on).clicked();
        if hold_changed {
            on = !on;
            (self.load.mode, self.load.control) = (if on { LoadMode::Dyno } else { LoadMode::Free }, DynoControl::Speed);
        }
        let target = crate::ui_kit::num_field(&mut self.load.hold_rpm).range(100.0..=20000.0).speed(10.0).suffix(t!(" rpm"));
        hold_changed |= underlined(ui, |ui| ui.add(target.custom_formatter(|v, _| fig(v, 5, 0)).custom_parser(parse_padded))).changed() && on;
        if hold_changed {
            self.send_load();
        }
    }

    /// Slow motion, steps and rewind.
    fn time_controls(&mut self, ui: &mut egui::Ui) {
        use crate::theme::{self, muted, text};
        use crate::ui_kit::{segment, text_button};
        use egui_phosphor::regular as ic;
        let stats = self.host.as_ref().map(|h| h.runtime.stats());
        let group = |ui: &mut egui::Ui| ui.add_space(GROUP_GAP);
        // Time: real time unless slowed down.
        let mut changed = false;
        if text_button(ui, t!("Slow motion"), t!("Slows the simulation down to see the details (sound off)"), self.slow_on).clicked() {
            self.slow_on = !self.slow_on;
            changed = true;
        }
        ui.spacing_mut().slider_width = 70.0;
        // The slider shows how many times slower than reality.
        let mut div = 1.0 / self.slow_k();
        let slider = crate::ui_kit::slider(&mut div, 2.0..=1e5).logarithmic(true).show_value(false);
        if ui.add(slider).on_hover_text(t!("From 2 times to 100,000 times slower than reality")).changed() {
            self.slow_exp = -two_digits(div).log10();
            changed |= self.slow_on;
        }
        let div = two_digits(1.0 / self.slow_k());
        ui.label(egui::RichText::new(tf!("{} × slower", thousands(div))).size(12.5).color(if self.slow_on { text() } else { muted() }))
            .on_hover_text(tf!("One second of the engine lasts {} on screen.", duration(div)));
        if changed {
            let mode = if self.slow_on { SpeedMode::SlowMotion { k: self.slow_k() } } else { SpeedMode::RealTime };
            self.set_mode(mode);
        }
        group(ui);
        let (mut step, mut back) = (None, None);
        segment(ui, |ui| {
            for (label, tip, amount) in [
                (t!("1 step"), t!("Advances by one computation step"), StepAmount::Steps(1)),
                ("1°", t!("Advances by one crank degree"), StepAmount::CrankDegrees(1.0)),
                ("10°", t!("Advances by ten crank degrees"), StepAmount::CrankDegrees(10.0)),
                (t!("1 cycle"), t!("Advances by a full cycle"), StepAmount::Cycles(1)),
            ] {
                if ui.button(label).on_hover_text(tip).clicked() {
                    step = Some(amount);
                }
            }
            if ui.button(ic::SKIP_BACK).on_hover_text(t!("Back to the start of the cycle")).clicked() {
                back = Some(0);
            }
            if ui.button(ic::REWIND).on_hover_text(t!("Back to the previous cycle")).clicked() {
                back = Some(1);
            }
        });
        if let (Some(s), Some(h)) = (step, &mut self.host) {
            let _ = h.runtime.step(s);
        }
        if let (Some(n), Some(h)) = (back, &mut self.host) {
            let _ = h.runtime.rewind_to_cycle_start(n);
        }
        if let Some(s) = &stats {
            if s.underruns > 0 {
                group(ui);
                ui.label(egui::RichText::new(format!("{} {}", ic::WARNING, s.underruns)).size(12.0).color(theme::warn()))
                    .on_hover_text(t!("Sound dropouts: the simulation did not deliver the samples in time."));
            }
        }
    }

    pub(crate) fn send(&mut self, cmd: ModelCommand) {
        if let Some(h) = &mut self.host {
            let _ = h.runtime.send(cmd);
        }
    }

    pub(crate) fn gauges(&mut self, ui: &mut egui::Ui) {
        let Some(t) = &self.telemetry else {
            ui.label(t!("Waiting for the simulation…"));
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
            ui.label(t!("Speed"));
            ui.label(tf!("{:.0} rpm", s.omega * RPM));
            ui.end_row();
            ui.label(t!("Cylinder pressure"));
            ui.label(format!("{:.2} bar", s.p / 1e5));
            ui.end_row();
            match s.coolant {
                Some(c) => temp(ui, t!("Coolant"), Some(c - K_ABS)),
                None => temp(ui, t!("Cylinder head (air-cooled)"), Some(s.head - K_ABS)),
            }
            temp(ui, t!("Oil"), Some(s.oil - K_ABS));
            // The wall nodes of the valves are in the order of the valves of the head.
            let exhaust = self.host.as_ref().and_then(|h| {
                let t = s.walls.iter().filter(|(n, _)| *n == "valve").zip(&h.geometry.valves).filter(|(_, v)| v.exhaust).map(|((_, t), _)| *t);
                t.reduce(f64::max)
            });
            temp(ui, t!("Exhaust valve"), exhaust.map(|t| t - K_ABS));
            temp(ui, t!("Piston"), wall("piston"));
            temp(ui, t!("Cylinder head"), wall("head"));
            temp(ui, t!("Liner"), wall("liner"));
            temp(ui, t!("Exhaust port"), wall("exhaust_port"));
            if let Some(th) = s.thermostat {
                ui.label(t!("Thermostat"));
                ui.label(format!("{:.0} %{}", th * 100.0, if s.fan { t!(" · fan") } else { "" }));
                ui.end_row();
            }
            ui.label(t!("Battery"));
            ui.label(format!("{:.1} V", s.battery_voltage));
            ui.end_row();
            ui.label(t!("Starter"));
            ui.label(if s.starter { t!("engaged") } else { t!("idle") });
            ui.end_row();
            ui.label(t!("Ignition"));
            ui.label(if s.ignition { t!("on") } else { t!("off") });
            ui.end_row();
            ui.label(t!("Advance used"));
            ui.label(tf!("{:.1}° before TDC", s.advance_deg));
            ui.end_row();
            for (k, (w, pr, m, pw)) in s.turbos.iter().enumerate() {
                ui.label(tf!("Turbo {}", k + 1));
                let (p0, p1) = (pw[0] / 1e3, pw[1] / 1e3);
                ui.label(tf!("{:.0} rpm · Π {:.2} · {:.0} g/s · {:.1}/{:.1} kW ({:.1}/{:.1} {})", w * RPM, pr, m * 1e3, p0, p1, horsepower(p0), horsepower(p1), t!("PS")));
                ui.end_row();
            }
            for (name, open) in &s.valves {
                ui.label(tf!("Valve {name}"));
                ui.label(tf!("{:.0} % open", open * 100.0));
                ui.end_row();
            }
            ui.label(t!("Cycles"));
            ui.label(s.cycles.to_string());
            ui.end_row();
        });
        ui.separator();
        ui.heading(t!("Last cycle"));
        match &s.last_cycle {
            None => {
                ui.label(t!("No completed cycle."));
            }
            Some(c) => {
                ui.label(t!("Fuel energy balance"));
                let names = [t!("Brake work"), t!("Friction"), t!("Walls"), t!("Exhaust")];
                let colors = crate::theme::data::ENERGY;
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
                    row(t!("IMEP"), fmt_or(c.imep / 1e5, 2, "bar"));
                    row(t!("BMEP"), fmt_or(c.bmep / 1e5, 2, "bar"));
                    row(t!("Torque"), fmt_or(c.torque, 1, "N·m"));
                    row(t!("Power"), kw_and_ps(c.power / 1e3, 2));
                    row(t!("Vol. efficiency"), fmt_or(c.volumetric_efficiency * 100.0, 1, "%"));
                    row(t!("BSFC"), fmt_or(c.bsfc, 0, "g/kWh"));
                    row(t!("Unburned and CO (exhaust)"), fmt_or(c.chemical_loss * 100.0, 1, "%"));
                    row(t!("Max pressure"), fmt_or(c.p_max / 1e5, 1, "bar"));
                    row(t!("Knock"), c.knock_angle.map_or(t!("no").into(), |a| tf!("yes ({a:.0}° ATDC)")));
                    let afr = sim_core::thermo::mixture::GasModel::new(self.cfg.fuel.clone()).afr_st;
                    if c.air_mass > 0.0 {
                        row(t!("Trapped equiv. ratio"), format!("{:.3}", c.fuel_mass / c.air_mass * afr));
                    }
                    row(t!("Misfires"), format!("{} / {}", c.misfires, c.cylinders.len()));
                    row(
                        t!("Burned in the ducts"),
                        tf!("int. {:.2} mg, exh. {:.2} mg", c.duct_fuel_burned[0] * 1e6, c.duct_fuel_burned[1] * 1e6),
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
