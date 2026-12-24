//! Content of the dockable panes (architecture §25.1). Every value shown is a simulation result or a
//! configuration value, never manufacturer data.

use std::f64::consts::TAU;

use eframe::egui::{self, Color32, RichText};
use egui_plot::{AxisHints, HPlacement, Legend, Line, Plot, PlotPoints};
use sim_core::engine::config::CombustionKind;
use sim_core::fuel::FuelSystemKind;

use crate::dock::Pane;
use crate::input::Action;
use crate::theme::{ACCENT, ACCENT2, GOOD, MUTED, TEXT, WARN};
use crate::ui_kit::{big_value, dial, kv, section};
use crate::view2d::{self, ColorBy};
use crate::{App, plots};

const RPM: f64 = 60.0 / TAU;
const K_ABS: f64 = 273.15;

/// Which drawing the engine view shows.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ViewKind {
    /// Cross-section.
    Cross,
    /// Head seen from above.
    Head,
    /// Timing wheel.
    Wheel,
    /// Ducts with their waves.
    Ducts,
    /// Everything (former engine tab).
    All,
}

/// One sample of the scrolling real-time data.
#[derive(Debug, Clone, Copy)]
pub struct HistorySample {
    /// Simulated time, s.
    pub t: f64,
    /// Engine speed, rpm.
    pub rpm: f64,
    /// Brake power of the last cycle, kW.
    pub power: f64,
    /// Brake torque of the last cycle, N·m.
    pub torque: f64,
    /// Coolant (or head) temperature, °C.
    pub coolant: f64,
    /// Oil temperature, °C.
    pub oil: f64,
}

impl App {
    /// Dispatches a pane.
    pub(crate) fn pane(&mut self, ui: &mut egui::Ui, pane: Pane) {
        match pane {
            Pane::EngineSheet => self.pane_engine_sheet(ui),
            Pane::ConfigMenu => self.pane_config_menu(ui),
            Pane::Settings => self.settings_panel(ui),
            Pane::View => self.pane_view(ui),
            Pane::Instruments => self.pane_instruments(ui),
            Pane::Dials => self.pane_dials(ui),
            Pane::Conditions => self.pane_conditions(ui),
            Pane::SimControl => self.driver_bar(ui),
            Pane::TimeControl => self.time_bar(ui),
            Pane::Performance => self.pane_performance(ui),
            Pane::Curves => self.pane_curves(ui),
            Pane::Bsfc => self.pane_bsfc(ui),
            Pane::RealTime => self.pane_realtime(ui),
            Pane::Cylinders => match &self.telemetry {
                Some(t) if t.snapshot.cylinders.len() > 1 => {
                    crate::tabs::cylinder_strip(ui, &t.snapshot)
                }
                Some(_) => {
                    ui.label("Moteur monocylindre.");
                }
                None => wait(ui),
            },
            Pane::PV | Pane::PTheta | Pane::Flows => self.pane_cycle_plot(ui, pane),
            Pane::Bench => self.tab_bench(ui),
            Pane::Convergence => self.pane_convergence(ui),
            Pane::Thermal => self.gauges(ui),
            Pane::Mixer => self.pane_mixer(ui),
            Pane::Spectrum => self.spectrum.ui(ui),
            Pane::Library => self.pane_library(ui),
            Pane::Controls => self.pane_controls(ui),
        }
    }

    fn pane_engine_sheet(&mut self, ui: &mut egui::Ui) {
        let c = &self.cfg;
        ui.label(RichText::new(&c.name).size(16.0).strong());
        ui.add_space(4.0);
        let n = c.cylinders.len();
        let arr = match c.arrangement {
            sim_core::engine::config::Arrangement::Inline => format!("{n} en ligne"),
            sim_core::engine::config::Arrangement::V { bank_angle } => {
                format!("V{n} ({:.0}°)", bank_angle.to_degrees())
            }
            sim_core::engine::config::Arrangement::Flat => format!("{n} à plat"),
        };
        egui::Grid::new("sheet")
            .num_columns(2)
            .striped(true)
            .spacing([18.0, 5.0])
            .show(ui, |ui| {
                kv(
                    ui,
                    "Cycle",
                    if c.two_stroke.is_some() {
                        "deux temps"
                    } else {
                        "quatre temps"
                    },
                );
                kv(ui, "Architecture", arr);
                kv(
                    ui,
                    "Cylindrée",
                    format!("{:.0} cm³", c.kin.displacement() * n as f64 * 1e6),
                );
                kv(
                    ui,
                    "Alésage × course",
                    format!(
                        "{:.1} × {:.1} mm",
                        c.kin.bore.si() * 1e3,
                        c.kin.stroke.si() * 1e3
                    ),
                );
                kv(
                    ui,
                    "Rapport volumétrique",
                    format!("{:.1} : 1", c.kin.compression_ratio),
                );
                let dist = if c.two_stroke.is_some() {
                    "lumières".to_string()
                } else {
                    format!(
                        "{} adm. + {} éch. par cylindre",
                        c.layout.intake_valves().count(),
                        c.layout.exhaust_valves().count()
                    )
                };
                kv(ui, "Distribution", dist);
                kv(
                    ui,
                    "Combustion",
                    match c.combustion {
                        CombustionKind::Flame => {
                            format!("allumage commandé, {} bougie(s)", c.layout.plugs.len())
                        }
                        CombustionKind::Wiebe => "allumage commandé (Wiebe)".into(),
                        CombustionKind::Motoring => "entraîné (sans combustion)".into(),
                        CombustionKind::Diesel => "diesel (allumage par compression)".into(),
                    },
                );
                kv(
                    ui,
                    "Alimentation",
                    match &c.fuel_system.kind {
                        FuelSystemKind::Premixed => "mélange préparé",
                        FuelSystemKind::PortInjection => "injection indirecte",
                        FuelSystemKind::DirectInjection => "injection directe",
                        FuelSystemKind::Carburettor(_) => "carburateur",
                    },
                );
                kv(ui, "Carburant", c.fuel.name);
                let turbos = c.ducts.as_ref().map(|d| d.turbos.len()).unwrap_or(0);
                kv(
                    ui,
                    "Suralimentation",
                    if turbos > 0 {
                        format!("{turbos} turbocompresseur(s)")
                    } else {
                        "atmosphérique".into()
                    },
                );
                kv(
                    ui,
                    "Refroidissement",
                    if matches!(
                        c.cooling.cooling,
                        sim_core::thermal::engine_walls::Cooling::Air(_)
                    ) {
                        "air"
                    } else {
                        "liquide"
                    },
                );
                if c.rev_limit.is_finite() {
                    kv(ui, "Limiteur", format!("{:.0} tr/min", c.rev_limit * RPM));
                }
            });
        if let Some(r) = self
            .telemetry
            .as_ref()
            .and_then(|t| t.snapshot.last_cycle.as_ref())
        {
            ui.add_space(6.0);
            section(ui, "Dernier cycle (simulation)");
            egui::Grid::new("sheet_cycle")
                .num_columns(2)
                .spacing([18.0, 4.0])
                .show(ui, |ui| {
                    kv(ui, "PME", format!("{:.2} bar", r.bmep / 1e5));
                    kv(ui, "Puissance", format!("{:.1} kW", r.power / 1e3));
                    kv(ui, "Couple", format!("{:.1} N·m", r.torque));
                    kv(
                        ui,
                        "Rendement effectif",
                        format!("{:.1} %", r.brake_efficiency * 100.0),
                    );
                });
        }
    }

    fn pane_config_menu(&mut self, ui: &mut egui::Ui) {
        let specs = sim_core::params::registry(&self.cfg);
        let mut groups: Vec<&'static str> = Vec::new();
        for s in &specs {
            if !groups.contains(&s.group) {
                groups.push(s.group);
            }
        }
        if ui
            .selectable_label(self.settings_filter.is_none(), "Tous les réglages")
            .clicked()
        {
            self.settings_filter = None;
        }
        for g in groups {
            let n = specs.iter().filter(|s| s.group == g).count();
            let sel = self.settings_filter == Some(g);
            let text = RichText::new(format!("{g}  ({n})")).color(if sel { ACCENT } else { TEXT });
            let resp = ui.add(
                egui::Button::selectable(sel, text)
                    .min_size(egui::vec2(ui.available_width(), 26.0))
                    .right_text("›"),
            );
            if resp.clicked() {
                self.settings_filter = Some(g);
                self.focus_pane(Pane::Settings);
            }
        }
    }

    fn pane_view(&mut self, ui: &mut egui::Ui) {
        ui.horizontal_wrapped(|ui| {
            for (k, name) in [
                (ViewKind::Cross, "Coupe"),
                (ViewKind::Head, "Culasse"),
                (ViewKind::Wheel, "Distribution"),
                (ViewKind::Ducts, "Conduits"),
                (ViewKind::All, "Tout"),
            ] {
                ui.selectable_value(&mut self.view_kind, k, name);
            }
            ui.separator();
            ui.label(RichText::new("Gaz :").color(MUTED));
            ui.selectable_value(&mut self.view.color_by, ColorBy::Temperature, "T");
            ui.selectable_value(&mut self.view.color_by, ColorBy::Pressure, "p");
            ui.selectable_value(&mut self.view.color_by, ColorBy::Composition, "composition");
            ui.checkbox(&mut self.view.wall_temperatures, "parois");
        });
        if self.view_kind == ViewKind::All {
            egui::ScrollArea::vertical().show(ui, |ui| self.tab_engine(ui));
            return;
        }
        let (Some(h), Some(t)) = (&self.host, &self.telemetry) else {
            return wait(ui);
        };
        let (geom, snap, opts) = (&h.geometry, &t.snapshot, &self.view);
        match self.view_kind {
            ViewKind::Cross => view2d::cross_section(ui, geom, snap, opts),
            ViewKind::Head => view2d::head_top(ui, geom, snap),
            ViewKind::Wheel => view2d::timing_wheel(ui, geom, snap),
            ViewKind::Ducts => view2d::ducts(ui, geom, snap, opts),
            ViewKind::All => {}
        }
    }

    fn pane_instruments(&mut self, ui: &mut egui::Ui) {
        let Some(t) = &self.telemetry else {
            return wait(ui);
        };
        let s = &t.snapshot;
        let last = s.last_cycle.as_ref();
        let rpm = s.omega * RPM;
        let max_rpm = if self.cfg.rev_limit.is_finite() {
            self.cfg.rev_limit * RPM
        } else {
            8000.0
        };
        let n = 6.0 + if s.turbos.is_empty() { 0.0 } else { 1.0 };
        let w = (ui.available_width() / n as f32 - 8.0).clamp(80.0, 170.0);
        let fmt = |v: Option<f64>, p: usize| {
            v.filter(|x| x.is_finite())
                .map(|x| format!("{x:.p$}"))
                .unwrap_or_else(|| "—".into())
        };
        ui.horizontal(|ui| {
            big_value(
                ui,
                "Régime",
                &format!("{rpm:.0}"),
                "tr/min",
                Some((rpm / max_rpm) as f32),
                w,
            );
            ui.separator();
            big_value(
                ui,
                "Puissance",
                &fmt(last.map(|r| r.power / 1e3), 1),
                "kW (cycle)",
                None,
                w,
            );
            ui.separator();
            big_value(
                ui,
                "Couple",
                &fmt(last.map(|r| r.torque), 1),
                "N·m (cycle)",
                None,
                w,
            );
            ui.separator();
            let tc = s.coolant.map(|c| c - K_ABS).unwrap_or(s.head - K_ABS);
            big_value(
                ui,
                if s.coolant.is_some() {
                    "Liquide"
                } else {
                    "Culasse"
                },
                &format!("{tc:.0}"),
                "°C",
                Some((tc / 120.0) as f32),
                w,
            );
            ui.separator();
            let to = s.oil - K_ABS;
            big_value(
                ui,
                "Huile",
                &format!("{to:.0}"),
                "°C",
                Some((to / 150.0) as f32),
                w,
            );
            ui.separator();
            // Fuel flow from the last cycle: fuel per cycle × cycles per second, in litres per hour.
            let lph = last.map(|r| {
                r.fuel_mass * (r.rpm / 60.0 / self.cfg.revolutions_per_cycle())
                    / self.cfg.fuel.rho_liquid
                    * 3.6e6
            });
            big_value(ui, "Consommation", &fmt(lph, 1), "L/h (cycle)", None, w);
            if let Some((w_t, pr, _, _)) = s.turbos.first() {
                ui.separator();
                big_value(
                    ui,
                    "Turbo",
                    &format!("{:.0}", w_t * RPM / 1000.0),
                    &format!("×1000 tr/min · Π {pr:.2}"),
                    None,
                    w,
                );
            }
        });
    }

    fn pane_dials(&mut self, ui: &mut egui::Ui) {
        let Some(t) = &self.telemetry else {
            return wait(ui);
        };
        let s = &t.snapshot;
        let rpm = s.omega * RPM;
        let lim = if self.cfg.rev_limit.is_finite() {
            self.cfg.rev_limit * RPM
        } else {
            8000.0
        };
        let max = (lim * 1.1 / 1000.0).ceil() * 1000.0;
        let n = 2 + usize::from(!s.volumes.is_empty()) + usize::from(!s.turbos.is_empty());
        // Largest dial size that fits every dial in the pane (one or two rows).
        let (w, h) = (ui.available_width(), ui.available_height());
        let fit = |cols: usize| {
            let rows = n.div_ceil(cols) as f32;
            (w / cols as f32 - 8.0).min(h / rows / 1.1 - 8.0)
        };
        let size = (1..=n).map(fit).fold(0.0_f32, f32::max).clamp(110.0, 300.0);
        ui.horizontal_wrapped(|ui| {
            dial(
                ui,
                size,
                rpm,
                0.0,
                max,
                Some(lim),
                "tr/min × 1000",
                &format!("{rpm:.0}"),
                1000.0,
            );
            // Manifold / boost pressure: the largest volume pressure (plenum, intercooler), else the
            // cylinder pressure is not meaningful here.
            let p_man = s.volumes.iter().map(|v| v.0).fold(f64::NAN, f64::max);
            if p_man.is_finite() {
                dial(
                    ui,
                    size,
                    p_man / 1e5,
                    0.0,
                    3.0,
                    Some(2.6),
                    "pression collecteur (bar abs)",
                    &format!("{:.2} bar", p_man / 1e5),
                    1.0,
                );
            }
            let tc = s.coolant.map(|c| c - K_ABS).unwrap_or(s.head - K_ABS);
            dial(
                ui,
                size,
                tc,
                0.0,
                140.0,
                Some(110.0),
                if s.coolant.is_some() {
                    "liquide (°C)"
                } else {
                    "culasse (°C)"
                },
                &format!("{tc:.0} °C"),
                1.0,
            );
            if let Some((w_t, _, _, _)) = s.turbos.first() {
                dial(
                    ui,
                    size,
                    w_t * RPM,
                    0.0,
                    250_000.0,
                    Some(220_000.0),
                    "turbo tr/min × 1000",
                    &format!("{:.0}k", w_t * RPM / 1000.0),
                    1000.0,
                );
            }
        });
    }

    fn pane_conditions(&mut self, ui: &mut egui::Ui) {
        let mut change = None;
        egui::Grid::new("cond")
            .num_columns(2)
            .spacing([18.0, 6.0])
            .show(ui, |ui| {
                ui.label(RichText::new("Température de l'air").color(MUTED));
                let mut t = self.cfg.ambient_temperature - K_ABS;
                if ui
                    .add(
                        egui::DragValue::new(&mut t)
                            .range(-40.0..=50.0)
                            .speed(0.5)
                            .suffix(" °C"),
                    )
                    .changed()
                {
                    change = Some(t + K_ABS);
                }
                ui.end_row();
                kv(
                    ui,
                    "Pression atmosphérique",
                    format!("{:.0} hPa", self.cfg.ambient_pressure / 100.0),
                );
                kv(
                    ui,
                    "Démarrage thermique",
                    if self.cfg.thermal_start == sim_core::engine::config::ThermalStart::Warm {
                        "à chaud (régime établi)"
                    } else {
                        "à froid"
                    },
                );
                kv(
                    ui,
                    "Fréquence interne",
                    format!("{:.0} kHz", self.cfg.rate_multiplier * 48.0),
                );
            });
        ui.small(RichText::new("L'humidité n'est pas modélisée.").color(MUTED));
        ui.add_space(6.0);
        crate::ui_kit::level_row(
            ui,
            "Papillon",
            &format!("{:.0} %", self.throttle * 100.0),
            self.throttle as f32,
        );
        if let Some(t) = &self.telemetry {
            let s = &t.snapshot;
            if let Some(c) = s.coolant {
                crate::ui_kit::level_row(
                    ui,
                    "Liquide",
                    &format!("{:.0} °C", c - K_ABS),
                    ((c - K_ABS) / 120.0).clamp(0.0, 1.0) as f32,
                );
            }
            crate::ui_kit::level_row(
                ui,
                "Huile",
                &format!("{:.0} °C", s.oil - K_ABS),
                ((s.oil - K_ABS) / 150.0).clamp(0.0, 1.0) as f32,
            );
        }
        if let Some(v) = change {
            self.apply_param("thermal.ambient_temperature", v);
        }
    }

    fn pane_performance(&mut self, ui: &mut egui::Ui) {
        let pts = &self.bench_points;
        if pts.is_empty() {
            ui.label("Lancez un balayage au banc (onglet Analyse) pour obtenir les performances simulées.");
            return;
        }
        let best = |f: &dyn Fn(&crate::bench::BenchPoint) -> f64| {
            pts.iter()
                .max_by(|a, b| f(a).total_cmp(&f(b)))
                .map(|p| (f(p), p.rpm))
        };
        let disp = self.cfg.kin.displacement() * self.cfg.cylinders.len() as f64 * 1e3; // L
        egui::Grid::new("perf")
            .num_columns(3)
            .spacing([16.0, 6.0])
            .show(ui, |ui| {
                if let Some((p, r)) = best(&|p| p.result.power) {
                    ui.label(RichText::new("Puissance max").color(MUTED));
                    ui.label(RichText::new(format!("{:.1} kW", p / 1e3)).strong());
                    ui.label(format!("@ {r:.0} tr/min"));
                    ui.end_row();
                    ui.label(RichText::new("Puissance spécifique").color(MUTED));
                    ui.label(format!("{:.1} kW/L", p / 1e3 / disp));
                    ui.label("");
                    ui.end_row();
                }
                if let Some((t, r)) = best(&|p| p.result.torque) {
                    ui.label(RichText::new("Couple max").color(MUTED));
                    ui.label(RichText::new(format!("{t:.1} N·m")).strong());
                    ui.label(format!("@ {r:.0} tr/min"));
                    ui.end_row();
                }
                if let Some((e, r)) = best(&|p| p.result.brake_efficiency) {
                    ui.label(RichText::new("Rendement effectif max").color(MUTED));
                    ui.label(format!("{:.1} %", e * 100.0));
                    ui.label(format!("@ {r:.0} tr/min"));
                    ui.end_row();
                }
                if let Some((b, r)) = best(&|p| -p.result.bsfc) {
                    ui.label(RichText::new("CSE mini").color(MUTED));
                    ui.label(format!("{:.0} g/kWh", -b));
                    ui.label(format!("@ {r:.0} tr/min"));
                    ui.end_row();
                }
            });
    }

    fn pane_curves(&mut self, ui: &mut egui::Ui) {
        let pts = &self.bench_points;
        if pts.is_empty() {
            ui.label("Pas encore de point de banc.");
            return;
        }
        let power: Vec<[f64; 2]> = pts.iter().map(|p| [p.rpm, p.result.power / 1e3]).collect();
        let pmax = power.iter().map(|p| p[1]).fold(1.0, f64::max);
        let tmax = pts.iter().map(|p| p.result.torque).fold(1.0, f64::max);
        // Torque drawn scaled onto the power axis; the right axis shows its own values.
        let k = pmax / tmax;
        let torque: Vec<[f64; 2]> = pts.iter().map(|p| [p.rpm, p.result.torque * k]).collect();
        Plot::new("curves")
            .legend(Legend::default())
            .x_axis_label("Régime (tr/min)")
            .custom_y_axes(vec![
                AxisHints::new_y().label("Puissance (kW)"),
                AxisHints::new_y()
                    .label("Couple (N·m)")
                    .placement(HPlacement::Right)
                    .formatter(move |m, _| format!("{:.0}", m.value / k)),
            ])
            .show(ui, |pl| {
                pl.line(
                    Line::new("Puissance (kW)", PlotPoints::from(power))
                        .color(ACCENT)
                        .width(2.0_f32),
                );
                pl.line(
                    Line::new("Couple (N·m)", PlotPoints::from(torque))
                        .color(ACCENT2)
                        .width(2.0_f32),
                );
            });
    }

    fn pane_bsfc(&mut self, ui: &mut egui::Ui) {
        let pts: Vec<[f64; 2]> = self
            .bench_points
            .iter()
            .filter(|p| p.result.bsfc.is_finite())
            .map(|p| [p.rpm, p.result.bsfc])
            .collect();
        if pts.is_empty() {
            ui.label("Pas encore de point de banc.");
            return;
        }
        Plot::new("bsfc")
            .x_axis_label("Régime (tr/min)")
            .y_axis_label("g/kWh")
            .show(ui, |pl| {
                pl.line(
                    Line::new("CSE", PlotPoints::from(pts))
                        .color(GOOD)
                        .width(2.0_f32),
                );
            });
    }

    fn pane_realtime(&mut self, ui: &mut egui::Ui) {
        if self.history.is_empty() {
            return wait(ui);
        }
        let t_end = self.history.back().map(|h| h.t).unwrap_or(0.0);
        let col = |f: fn(&HistorySample) -> f64| -> Vec<[f64; 2]> {
            self.history.iter().map(|h| [h.t - t_end, f(h)]).collect()
        };
        Plot::new("realtime")
            .legend(
                Legend::default()
                    .position(egui_plot::Corner::LeftTop)
                    .background_alpha(0.6),
            )
            .x_axis_label("temps (s)")
            .show(ui, |pl| {
                pl.line(
                    Line::new(
                        "Régime (×100 tr/min)",
                        PlotPoints::from(col(|h| h.rpm / 100.0)),
                    )
                    .color(ACCENT),
                );
                pl.line(
                    Line::new("Puissance (kW)", PlotPoints::from(col(|h| h.power))).color(ACCENT2),
                );
                pl.line(
                    Line::new("Couple (N·m)", PlotPoints::from(col(|h| h.torque)))
                        .color(Color32::from_rgb(190, 120, 255)),
                );
                pl.line(
                    Line::new("Liquide (°C)", PlotPoints::from(col(|h| h.coolant))).color(WARN),
                );
                pl.line(Line::new("Huile (°C)", PlotPoints::from(col(|h| h.oil))).color(GOOD));
            });
    }

    fn pane_cycle_plot(&mut self, ui: &mut egui::Ui, pane: Pane) {
        let Some(t) = &self.telemetry else {
            return wait(ui);
        };
        let trace: &[_] = &t.trace;
        let snap = &t.snapshot;
        match pane {
            Pane::PV => plots::pv(
                ui,
                trace,
                Some((
                    self.cfg.kin.volume(snap.angle_atdc_deg.to_radians()),
                    snap.p,
                )),
            ),
            Pane::PTheta => plots::p_theta(ui, trace, Some(snap.angle_atdc_deg)),
            _ => plots::flows(ui, trace),
        }
    }

    fn pane_convergence(&mut self, ui: &mut egui::Ui) {
        if let Some(job) = &mut self.conv {
            job.poll();
        }
        let running = self
            .conv
            .as_ref()
            .is_some_and(crate::bench::ConvergenceJob::is_running);
        ui.horizontal(|ui| {
            ui.label("Régime");
            ui.add(egui::DragValue::new(&mut self.conv_rpm).range(500.0..=20000.0).speed(50.0).suffix(" tr/min"));
            if running {
                ui.spinner();
                if ui.button("Annuler").clicked() {
                    if let Some(j) = &self.conv {
                        j.cancel();
                    }
                }
            } else if ui.button("Lancer").on_hover_text("Trois niveaux de résolution, ordre observé, extrapolation de Richardson et indice GCI.").clicked() {
                self.conv = Some(crate::bench::ConvergenceJob::start(self.cfg.clone(), self.conv_rpm));
            }
        });
        match self.conv.as_ref().and_then(|j| j.result.as_ref()) {
            Some(Ok(s)) => crate::bench::convergence_table(ui, s),
            Some(Err(e)) => {
                ui.colored_label(Color32::RED, e);
            }
            None => {}
        }
    }

    fn pane_mixer(&mut self, ui: &mut egui::Ui) {
        self.tab_sound_tracks(ui);
    }

    fn pane_library(&mut self, ui: &mut egui::Ui) {
        if ui.button("Ouvrir un fichier…").clicked() {
            self.open_preset();
        }
        ui.add_space(4.0);
        let dir = concat!(env!("CARGO_MANIFEST_DIR"), "/../../presets");
        let mut entries: Vec<(String, String)> = std::fs::read_dir(dir)
            .map(|rd| {
                rd.filter_map(|e| e.ok())
                    .map(|e| e.path())
                    .filter(|p| p.extension().is_some_and(|x| x == "toml"))
                    .map(|p| {
                        let name = std::fs::read_to_string(&p)
                            .ok()
                            .and_then(|s| {
                                s.lines().find(|l| l.starts_with("name =")).map(|l| {
                                    l.trim_start_matches("name =")
                                        .trim()
                                        .trim_matches('"')
                                        .to_string()
                                })
                            })
                            .unwrap_or_default();
                        (p.to_string_lossy().to_string(), name)
                    })
                    .collect()
            })
            .unwrap_or_default();
        // Favourites first.
        entries.sort_by_key(|(p, n)| (!self.prefs.favorites.contains(p), n.clone()));
        let mut open = None;
        let mut toggle = None;
        egui::Grid::new("library")
            .num_columns(3)
            .striped(true)
            .spacing([10.0, 6.0])
            .show(ui, |ui| {
                for (path, name) in &entries {
                    let fav = self.prefs.favorites.contains(path);
                    if ui
                        .button(if fav { "★" } else { "☆" })
                        .on_hover_text("Favori")
                        .clicked()
                    {
                        toggle = Some(path.clone());
                    }
                    let file = std::path::Path::new(path)
                        .file_name()
                        .map(|f| f.to_string_lossy().to_string())
                        .unwrap_or_default();
                    ui.vertical(|ui| {
                        ui.label(RichText::new(name).strong());
                        ui.label(RichText::new(file).color(MUTED).size(11.5));
                    });
                    if ui.button("Ouvrir").clicked() {
                        open = Some(path.clone());
                    }
                    ui.end_row();
                }
            });
        if let Some(p) = toggle {
            if let Some(i) = self.prefs.favorites.iter().position(|x| *x == p) {
                self.prefs.favorites.remove(i);
            } else {
                self.prefs.favorites.push(p);
            }
            let _ = self.prefs.save();
        }
        if let Some(p) = open {
            self.open_preset_path(&p);
        }
    }

    fn pane_controls(&mut self, ui: &mut egui::Ui) {
        let pad = self.input.pad_name.clone();
        ui.label(match &pad {
            Some(n) => RichText::new(format!("Manette : {n}")).color(GOOD),
            None => RichText::new("Aucune manette détectée").color(MUTED),
        });
        ui.add_space(4.0);
        let capture = self.input.capture;
        egui::Grid::new("bindings")
            .num_columns(3)
            .striped(true)
            .spacing([12.0, 5.0])
            .show(ui, |ui| {
                ui.label(RichText::new("Action").strong());
                ui.label(RichText::new("Clavier").strong());
                ui.label(RichText::new("Manette").strong());
                ui.end_row();
                for a in Action::ALL {
                    ui.label(a.label());
                    let key = self
                        .input
                        .bindings
                        .keys
                        .get(&a)
                        .cloned()
                        .unwrap_or_else(|| "—".into());
                    let waiting = capture == Some((a, false));
                    if ui
                        .button(if waiting {
                            "appuyez sur une touche…".into()
                        } else {
                            key
                        })
                        .clicked()
                    {
                        self.input.capture = Some((a, false));
                    }
                    let btn = self
                        .input
                        .bindings
                        .pad
                        .get(&a)
                        .cloned()
                        .unwrap_or_else(|| "—".into());
                    let waiting = capture == Some((a, true));
                    if ui
                        .button(if waiting {
                            "appuyez sur un bouton…".into()
                        } else {
                            btn
                        })
                        .clicked()
                    {
                        self.input.capture = Some((a, true));
                    }
                    ui.end_row();
                }
            });
        ui.add_space(6.0);
        section(ui, "Papillon");
        let b = &mut self.input.bindings;
        ui.add(
            egui::Slider::new(&mut b.rise_per_s, 0.1..=10.0)
                .logarithmic(true)
                .text("ouverture (/s)"),
        );
        ui.add(
            egui::Slider::new(&mut b.fall_per_s, 0.1..=10.0)
                .logarithmic(true)
                .text("fermeture (/s)"),
        );
        ui.checkbox(
            &mut b.auto_return,
            "retour automatique quand aucune touche n'est appuyée",
        );
        section(ui, "Gâchette de la manette");
        egui::ComboBox::from_label("axe")
            .selected_text(b.pad_axis.clone())
            .show_ui(ui, |ui| {
                for ax in ["RightZ", "LeftZ", "RightStickY", "LeftStickY"] {
                    ui.selectable_value(&mut b.pad_axis, ax.to_string(), ax);
                }
            });
        ui.add(egui::Slider::new(&mut b.dead_zone, 0.0..=0.4).text("zone morte"));
        ui.add(egui::Slider::new(&mut b.curve, 0.3..=4.0).text("courbe (exposant)"));
        ui.horizontal(|ui| {
            if ui.button("Enregistrer le profil").clicked() {
                self.banner = self
                    .input
                    .bindings
                    .save()
                    .err()
                    .map(|e| format!("Profil non enregistré : {e}"));
            }
            if ui.button("Valeurs par défaut").clicked() {
                self.input.bindings = crate::input::Bindings::default();
            }
        });
        let _ = PAD_HINT;
    }
}

/// Hint for the gamepad buttons accepted by the binding screen.
const PAD_HINT: &[&str] = &crate::input::PAD_BUTTONS;

fn wait(ui: &mut egui::Ui) {
    ui.label(RichText::new("En attente de la simulation…").color(ACCENT));
}
