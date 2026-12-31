//! Load on the crankshaft: free, power dyno (automatic sequence, held speed or torque) or a vehicle rolling behind
//! the engine.

use sim_core::lang::{Lang, pick};
use sim_core::{t, tf, tl};
use std::f64::consts::{PI, TAU};

use eframe::egui::{self, RichText};
use egui_phosphor::regular as ic;
use sim_audio::model::ModelCommand;
use sim_core::engine::EngineConfig;
use sim_core::load::{Drive, Load, MAX_GEARS, Vehicle};

use crate::App;
use crate::theme::{bad, good, muted, strong, warn};
use crate::ui_kit::{fig, horsepower, instrument, row, row_with, text_button};

const RPM: f64 = 60.0 / TAU;

/// What the engine drives.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LoadMode {
    /// Nothing.
    Free,
    /// The brake of a power dyno.
    Dyno,
    /// A vehicle on the road.
    Vehicle,
}

/// What the power dyno regulates.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DynoControl {
    /// Automatic full-load curve (`dyno_pane`).
    Sequence,
    /// Held speed.
    Speed,
    /// Constant brake torque.
    Torque,
}

/// A ready-made vehicle. Typical orders of magnitude of its class, illustrative, not a real model.
struct Class {
    /// In every language.
    name: [&'static str; Lang::COUNT],
    mass: f64,
    wheel_radius: f64,
    /// Overall ratios (gear × final drive).
    ratios: &'static [f64],
    crr: f64,
    cd_area: f64,
    /// Driven axle at the wheels, N·m/rad and N·m·s/rad. Car: two drive shafts of about
    /// 10 kN·m/rad each (Ford Falcon, UTS thesis 10453/7130); the others and the damping are
    /// orders of magnitude.
    axle: (f64, f64),
}

const CLASSES: [Class; 5] = [
    Class { name: tl!("125 cc racing motorcycle"), mass: 155.0, wheel_radius: 0.29, ratios: &[14.0, 11.2, 9.2, 7.8, 6.8, 6.0], crr: 0.015, cd_area: 0.28, axle: (4_000.0, 20.0) },
    Class { name: tl!("Road motorcycle"), mass: 260.0, wheel_radius: 0.31, ratios: &[12.5, 8.4, 6.4, 5.4, 4.7], crr: 0.015, cd_area: 0.5, axle: (6_000.0, 40.0) },
    Class { name: tl!("Saloon car"), mass: 1400.0, wheel_radius: 0.31, ratios: &[14.6, 8.3, 5.6, 4.2, 3.3], crr: 0.012, cd_area: 0.65, axle: (20_000.0, 100.0) },
    Class { name: tl!("Sports car"), mass: 1600.0, wheel_radius: 0.34, ratios: &[10.5, 7.0, 5.0, 3.8, 3.0, 2.5], crr: 0.012, cd_area: 0.68, axle: (25_000.0, 120.0) },
    Class { name: tl!("Loaded van"), mass: 3500.0, wheel_radius: 0.35, ratios: &[17.0, 9.5, 6.2, 4.4, 3.4], crr: 0.012, cd_area: 1.6, axle: (25_000.0, 150.0) },
];

/// Settings of the load.
#[derive(Debug, Clone)]
pub struct LoadState {
    /// What the engine drives.
    pub mode: LoadMode,
    /// What the dyno regulates.
    pub control: DynoControl,
    /// Brake torque, N·m.
    pub brake_torque: f64,
    /// Held speed, rpm.
    pub hold_rpm: f64,
    class: usize,
    mass: f64,
    cd_area: f64,
    crr: f64,
    /// Slope, %.
    slope: f64,
    /// Selected gear, 0 = neutral.
    pub gear: usize,
    /// Gears changed by the program.
    pub auto: bool,
    pedal: bool,
    /// Load torque smoothed for display, N·m.
    torque: f64,
}

/// Displacement of the whole engine, m³.
fn displacement(cfg: &EngineConfig) -> f64 {
    cfg.kin.displacement() * cfg.cylinders.len().max(1) as f64
}

/// Torque of a strong engine of this size: brake mean pressure of 20 bar (four-stroke, supercharged)
/// or 12 bar (two-stroke). Sizes the clutch and the sliders.
fn strong_torque(cfg: &EngineConfig) -> f64 {
    let two = cfg.revolutions_per_cycle() < 1.5;
    if two { 12e5 * displacement(cfg) / (2.0 * PI) } else { 20e5 * displacement(cfg) / (4.0 * PI) }
}

/// Rev limit, or a common one for an engine without limiter, rad/s.
fn top_speed(cfg: &EngineConfig) -> f64 {
    if cfg.rev_limit.is_finite() { cfg.rev_limit } else { 5000.0 / RPM }
}

impl LoadState {
    /// No load; vehicle and brake torque suited to the size of the engine.
    pub fn new(cfg: &EngineConfig) -> Self {
        let litres = displacement(cfg) * 1e3;
        let class = if litres < 0.2 { 0 } else if litres < 1.2 { 1 } else if litres < 3.5 { 2 } else { 3 };
        let c = &CLASSES[class];
        LoadState {
            mode: LoadMode::Free,
            control: DynoControl::Sequence,
            brake_torque: (0.2 * strong_torque(cfg)).round(),
            hold_rpm: 2000.0,
            class,
            mass: c.mass,
            cd_area: c.cd_area,
            crr: c.crr,
            slope: 0.0,
            gear: 0,
            auto: true,
            pedal: false,
            torque: 0.0,
        }
    }

    fn set_class(&mut self, k: usize) {
        let c = &CLASSES[k];
        (self.class, self.mass, self.cd_area, self.crr) = (k, c.mass, c.cd_area, c.crr);
        self.gear = self.gear.min(c.ratios.len());
    }

    /// The engine restarts from rest: the vehicle stays, in neutral, and the sequence of the dyno with its curves.
    pub fn restart(&mut self) {
        if self.mode == LoadMode::Dyno && self.control != DynoControl::Sequence {
            self.mode = LoadMode::Free;
        }
        self.gear = 0;
        self.torque = 0.0;
    }

    fn drive(&self, cfg: &EngineConfig) -> Drive {
        let c = &CLASSES[self.class];
        let mut ratios = [0.0; MAX_GEARS];
        ratios[..c.ratios.len()].copy_from_slice(c.ratios);
        let vehicle = Vehicle {
            mass: self.mass,
            wheel_radius: c.wheel_radius,
            ratios,
            crr: self.crr,
            cd_area: self.cd_area,
            grade: (self.slope / 100.0).atan(),
            // Dry air, ideal gas.
            air_density: cfg.ambient_pressure / (287.05 * cfg.ambient_temperature),
            stiffness: c.axle.0,
            damping: c.axle.1,
        };
        let top = top_speed(cfg);
        let mut d = Drive::new(vehicle, 1.4 * strong_torque(cfg), (0.2 * top, 0.4 * top));
        d.gear = self.gear;
        d.brake = f64::from(u8::from(self.pedal));
        d
    }

    /// Command that puts this load on the engine.
    pub fn command(&self, cfg: &EngineConfig) -> ModelCommand {
        match self.mode {
            LoadMode::Free => ModelCommand::Load(Load::Free),
            LoadMode::Dyno => match self.control {
                // The sequence brings its own brake.
                DynoControl::Sequence => ModelCommand::Load(Load::Free),
                DynoControl::Speed => ModelCommand::HoldSpeed(Some(self.hold_rpm / RPM)),
                DynoControl::Torque => ModelCommand::Load(Load::Brake { torque: self.brake_torque }),
            },
            LoadMode::Vehicle => ModelCommand::Load(Load::Vehicle(self.drive(cfg))),
        }
    }

    /// Gear the automatic gearbox wants. `omega` engine speed, `sync` speed without clutch slip,
    /// `top` rev limit, rad/s. Wide open it changes near the limiter, off the throttle early.
    fn auto_gear(&self, omega: f64, sync: Option<f64>, throttle: f64, top: f64) -> usize {
        let ratios = CLASSES[self.class].ratios;
        let Some(sync) = sync else { return if omega > 500.0 / RPM { 1 } else { 0 } };
        let up = (0.38 + 0.52 * throttle.clamp(0.0, 1.0)) * top;
        let down = 0.45 * up;
        // The telemetry may still show the previous gear just after a change.
        if self.gear == 0 {
            1
        } else if sync > up && (omega / sync - 1.0).abs() < 0.05 && self.gear < ratios.len() {
            self.gear + 1
        } else if sync < down && self.gear > 1 && sync * ratios[self.gear - 2] / ratios[self.gear - 1] < 0.85 * up {
            self.gear - 1
        } else {
            self.gear
        }
    }
}

impl App {
    /// Puts the chosen load on the engine; an automatic dyno sequence gives way to it.
    pub(crate) fn send_load(&mut self) {
        self.give_up_warming();
        let cmd = self.load.command(&self.cfg);
        self.send(cmd);
    }

    /// One gear up or down by hand.
    pub(crate) fn shift(&mut self, up: bool) {
        if self.load.mode != LoadMode::Vehicle {
            return;
        }
        let n = CLASSES[self.load.class].ratios.len();
        self.load.gear = if up { (self.load.gear + 1).min(n) } else { self.load.gear.saturating_sub(1) };
        self.load.auto = false;
        self.send_load();
    }

    /// Automatic gearbox and displayed torque, once per interface frame.
    pub(crate) fn tick_load(&mut self) {
        let Some(t) = &self.telemetry else { return };
        let (s, dt) = (&t.snapshot, self.last_frame.elapsed().as_secs_f64().clamp(0.0, 0.2));
        self.load.torque += (s.load.torque - self.load.torque) * (1.0 - (-dt / 0.2).exp());
        let Some((v, sync)) = s.load.vehicle.filter(|_| self.load.mode == LoadMode::Vehicle && self.load.auto) else { return };
        // Telemetry older than the last change shows another ratio: wait for the new one.
        let c = &CLASSES[self.load.class];
        let shown = self.load.gear.checked_sub(1).map(|g| v / c.wheel_radius * c.ratios[g]);
        let fresh = match (shown, sync) {
            (None, None) => true,
            (Some(a), Some(b)) => (a - b).abs() <= 1e-3 * a.abs().max(1.0),
            _ => false,
        };
        let g = self.load.auto_gear(s.omega, sync, self.throttle, top_speed(&self.cfg));
        if fresh && g != self.load.gear {
            self.load.gear = g;
            self.send_load();
        }
    }

    pub(crate) fn pane_load(&mut self, ui: &mut egui::Ui) {
        let mut changed = false;
        ui.horizontal_wrapped(|ui| {
            ui.spacing_mut().item_spacing.x = 4.0;
            for (m, label, tip) in [
                (LoadMode::Free, t!("Free"), t!("Nothing is connected to the crankshaft")),
                (LoadMode::Dyno, t!("Dyno"), t!("A brake measures the engine: automatic power curve, held speed or held torque")),
                (LoadMode::Vehicle, t!("Vehicle"), t!("The engine drives a vehicle: mass, rolling, air, slope, clutch and gearbox")),
            ] {
                if text_button(ui, label, tip, self.load.mode == m).clicked() && self.load.mode != m {
                    self.load.mode = m;
                    self.load.gear = 0;
                    changed = true;
                }
            }
        });
        ui.add_space(6.0);
        if self.load.mode == LoadMode::Dyno {
            ui.horizontal_wrapped(|ui| {
                ui.spacing_mut().item_spacing.x = 2.0;
                ui.spacing_mut().button_padding.x = 8.0;
                for (c, label, tip) in [
                    (DynoControl::Sequence, t!("Power curve"), t!("Automatic sequence: torque and power over the whole speed range")),
                    (DynoControl::Speed, t!("Held speed"), t!("Held speed: the dyno absorbs all the torque, or motors the engine if it gives too little")),
                    (DynoControl::Torque, t!("Held torque"), t!("Constant resisting torque: the speed settles where the engine gives that torque")),
                ] {
                    if ui.selectable_label(self.load.control == c, label).on_hover_text(tip).clicked() && self.load.control != c {
                        self.load.control = c;
                        changed = true;
                    }
                }
            });
            ui.add_space(6.0);
            if self.load.control == DynoControl::Sequence {
                if changed {
                    self.send_load();
                }
                return self.dyno_sequence(ui);
            }
        }
        let Some(t) = &self.telemetry else {
            ui.label(t!("Waiting for the simulation…"));
            return;
        };
        let omega = t.snapshot.omega;
        let vehicle = t.snapshot.load.vehicle;
        let last = t.snapshot.last_cycle.as_ref().map(|c| (c.torque, c.power / 1e3));
        let half = ((ui.available_width() - 12.0) / 2.0).max(70.0);
        // Power in kW, with its metric horsepower in the unit line.
        let ps = |kw: f64| if kw.is_finite() { format!("kW · {:.0} {}", horsepower(kw), t!("PS")) } else { format!("kW · — {}", t!("PS")) };
        let two = |ui: &mut egui::Ui, a: (&str, &str, String, String), b: (&str, &str, String, String)| {
            ui.horizontal(|ui| {
                instrument(ui, a.1, &a.2, &a.3, None, half);
                instrument(ui, b.1, &b.2, &b.3, None, half);
            });
        };
        let wide = |ui: &mut egui::Ui| ui.spacing_mut().slider_width = (ui.available_width() - 100.0).max(60.0);
        let torque = self.load.torque;
        let l = &mut self.load;
        match l.mode {
            LoadMode::Free => {
                ui.label(RichText::new(t!("No resistance: the engine only fights its own friction.")).color(muted()));
            }
            LoadMode::Dyno if l.control == DynoControl::Torque => {
                wide(ui);
                let max = (1.2 * strong_torque(&self.cfg)).ceil();
                changed |= ui.add(crate::ui_kit::slider(&mut l.brake_torque, 0.0..=max).fixed_decimals(0).suffix(" N·m")).on_hover_text(t!("Resisting torque at the crankshaft")).changed();
                ui.add_space(4.0);
                let absorbed = torque * omega / 1e3;
                two(ui, (ic::SPEEDOMETER, t!("Absorbed torque"), fig(torque, 4, 0), "N·m".into()), (ic::LIGHTNING, t!("Absorbed power"), fig(absorbed, 5, 1), ps(absorbed)));
                ui.small(RichText::new(t!("If the engine gives less than this torque, it slows down and stalls.")).color(muted()));
            }
            LoadMode::Dyno => {
                wide(ui);
                let max = (1.1 * top_speed(&self.cfg) * RPM / 500.0).ceil() * 500.0;
                let max = max.max(l.hold_rpm);
                changed |= ui.add(crate::ui_kit::slider(&mut l.hold_rpm, 100.0..=max).fixed_decimals(0).suffix(t!(" rpm"))).on_hover_text(t!("Speed held by the dyno")).changed();
                ui.add_space(4.0);
                let f = |v: Option<f64>, w, p| fig(v.unwrap_or(f64::NAN), w, p);
                let measured = last.map_or(f64::NAN, |l| l.1);
                two(ui, (ic::SPEEDOMETER, t!("Measured torque"), f(last.map(|l| l.0), 5, 1), "N·m".into()), (ic::LIGHTNING, t!("Measured power"), f(last.map(|l| l.1), 5, 1), ps(measured)));
                let throttle = self.throttle * 100.0;
                if last.is_some_and(|l| l.0 < 0.0) {
                    ui.label(RichText::new(tf!("Engine braking: the dyno motors the engine (throttle at {throttle:.0} %).")).color(warn()));
                } else {
                    ui.small(RichText::new(tf!("Averages of the last cycle, throttle at {throttle:.0} %.")).color(muted()));
                }
            }
            LoadMode::Vehicle => {
                let v = vehicle.map_or(0.0, |v| v.0);
                let gear = if l.gear == 0 { "N".to_string() } else { l.gear.to_string() };
                two(ui, (ic::SPEEDOMETER, t!("Road speed"), fig(v * 3.6, 3, 0), "km/h".into()), (ic::GEAR, t!("Gear"), gear, if l.auto { t!("auto") } else { t!("manual") }.into()));
                ui.horizontal_wrapped(|ui| {
                    ui.spacing_mut().item_spacing.x = 3.0;
                    ui.spacing_mut().button_padding.x = 7.0;
                    for g in 0..=CLASSES[l.class].ratios.len() {
                        let name = if g == 0 { "N".to_string() } else { g.to_string() };
                        if ui.selectable_label(l.gear == g, RichText::new(name).font(strong(14.5))).clicked() {
                            l.gear = g;
                            l.auto = false;
                            changed = true;
                        }
                    }
                    ui.checkbox(&mut l.auto, t!("Auto")).on_hover_text(t!("Gears shifted automatically from the engine speed and the throttle"));
                    let held = ui.button(t!("Apply brakes")).on_hover_text(t!("Wheel brakes, as long as the button is held")).is_pointer_button_down_on();
                    changed |= held != l.pedal;
                    l.pedal = held;
                });
                ui.add_space(2.0);
                row_with(ui, Some(ic::TRIANGLE), t!("Slope"), |ui| {
                    ui.spacing_mut().slider_width = (ui.available_width() - 62.0).max(40.0);
                    changed |= ui.add(crate::ui_kit::slider(&mut l.slope, -15.0..=30.0).fixed_decimals(0).suffix(" %")).changed();
                });
                row_with(ui, Some(ic::CAR_PROFILE), t!("Vehicle"), |ui| {
                    egui::ComboBox::from_id_salt("vehicle_class").width(ui.available_width() - 8.0).selected_text(pick(CLASSES[l.class].name)).show_ui(ui, |ui| {
                        for (k, c) in CLASSES.iter().enumerate() {
                            if ui.selectable_label(l.class == k, pick(c.name)).clicked() {
                                l.set_class(k);
                                changed = true;
                            }
                        }
                    });
                })
                .on_hover_text(t!("Orders of magnitude for each category, not a real model."));
                let mut field = |ui: &mut egui::Ui, icon, key, v: &mut f64, range, speed, prec, unit: &str| {
                    row_with(ui, Some(icon), key, |ui| changed |= ui.add(crate::ui_kit::num_field(v).range(range).speed(speed).fixed_decimals(prec).suffix(unit)).changed());
                };
                field(ui, ic::BARBELL, t!("Mass"), &mut l.mass, 50.0..=40_000.0, 5.0, 0, " kg");
                field(ui, ic::WIND, t!("Drag Cd·A"), &mut l.cd_area, 0.05..=12.0, 0.005, 2, " m²");
                field(ui, ic::TIRE, t!("Rolling"), &mut l.crr, 0.002..=0.1, 0.0002, 3, "");
                let force = l.drive(&self.cfg).vehicle.resistance(v);
                row(ui, Some(ic::ARROW_FAT_LINE_LEFT), t!("Resistance"), &format!("{} N", fig(force, 5, 0)), None).on_hover_text(t!("Force to overcome at this speed: rolling, slope and air"));
                row(ui, Some(ic::ENGINE), t!("Torque"), &format!("{} N·m", fig(torque, 5, 0)), None).on_hover_text(t!("Torque the vehicle takes from the crankshaft"));
                let (state, col) = match vehicle.and_then(|v| v.1) {
                    None => (t!("neutral"), muted()),
                    Some(sync) if (omega - sync).abs() < 0.03 * omega.max(50.0) => (t!("closed"), good()),
                    Some(_) if omega < 0.2 * top_speed(&self.cfg) => (t!("open (engine speed too low)"), bad()),
                    Some(_) => (t!("slipping"), warn()),
                };
                row_with(ui, Some(ic::CIRCLE_HALF), t!("Clutch"), |ui| {
                    ui.colored_label(col, state);
                });
            }
        }
        if changed {
            self.send_load();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim_audio::engine_model::EngineModel;
    use sim_audio::model::{AcousticFrame, SimModel};

    /// The inline-4 drives the saloon from rest, changes gear by itself and stays running.
    #[test]
    fn automatic_gearbox_drives_away() {
        let cfg = crate::host::load_config(concat!(env!("CARGO_MANIFEST_DIR"), "/../../presets/inline4_4t_si.toml")).unwrap();
        let mut l = LoadState::new(&cfg);
        assert_eq!(CLASSES[l.class].name[0], "Berline");
        l.mode = LoadMode::Vehicle;
        l.set_class(1); // light vehicle: gears change within a short simulated time
        let mut m = EngineModel::new(cfg.clone()).unwrap();
        m.command(&ModelCommand::HoldSpeed(Some(2500.0 / RPM)));
        m.command(&ModelCommand::Throttle(1.0));
        let mut f = AcousticFrame::default();
        let mut run = |m: &mut EngineModel, time: f64| (0..(time / m.dt()) as usize).for_each(|_| m.step(&mut f));
        run(&mut m, 0.3);
        m.command(&l.command(&cfg));
        let mut top_gear = 0;
        for _ in 0..200 {
            run(&mut m, 0.0167);
            let t = m.telemetry();
            assert!(t.error.is_none(), "{:?}", t.error);
            let (_, sync) = t.snapshot.load.vehicle.unwrap();
            let g = l.auto_gear(t.snapshot.omega, sync, 1.0, cfg.rev_limit);
            assert!(g >= top_gear, "hunting: {top_gear} to {g}");
            if g != l.gear {
                l.gear = g;
                top_gear = g;
                m.command(&l.command(&cfg));
            }
        }
        let s = m.telemetry().snapshot;
        println!("{:.0} km/h, gear {}, {:.0} rpm", s.load.vehicle.unwrap().0 * 3.6, l.gear, s.omega * RPM);
        assert!(l.gear >= 2 && s.load.vehicle.unwrap().0 > 8.0 && s.omega * RPM > 2000.0);
    }

    /// Every vehicle and mode gives finite torques on every preset.
    #[test]
    fn loads_suit_every_preset() {
        for f in std::fs::read_dir(concat!(env!("CARGO_MANIFEST_DIR"), "/../../presets")).unwrap() {
            let cfg = crate::host::load_config(&f.unwrap().path().to_string_lossy()).unwrap();
            let mut l = LoadState::new(&cfg);
            for (k, class) in CLASSES.iter().enumerate() {
                l.set_class(k);
                l.gear = 1;
                let d = l.drive(&cfg);
                assert_eq!(d.vehicle.gears(), class.ratios.len());
                assert!(d.clutch_capacity > 5.0 && Load::Vehicle(d).torque_peek(300.0).is_finite());
            }
        }
    }
}
