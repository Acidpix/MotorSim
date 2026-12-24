//! Content of the panes (architecture §25.1). Every value shown is a simulation result or a
//! configuration value, never manufacturer data.

use std::f64::consts::TAU;

use eframe::egui::{self, Color32, RichText};
use egui_plot::{AxisHints, HPlacement, Line, Plot, PlotPoints};
use sim_core::engine::config::CombustionKind;
use sim_core::fuel::FuelSystemKind;

use crate::layout::Pane;
use crate::input::Action;
use egui_phosphor::regular as ic;

use crate::theme::{accent, accent2, bg, good, line, muted, soft, strong, text, warn};
use crate::ui_kit::{dial, fig, icon_button, instrument, legend_chip, row, row_with, section, text_button};
use crate::view2d::{self, ColorBy};
use render3d::env::EnvPreset;
use render3d::scene::Section;
use crate::{App, plots};

const RPM: f64 = 60.0 / TAU;
const K_ABS: f64 = 273.15;

/// Width reserved for the values of a vertical plot axis, so that the plot does not move with them.
const Y_AXIS_W: f32 = 34.0;

/// Which drawing the engine view shows.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ViewKind {
    /// 3D view.
    Scene3d,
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

/// A series of the real-time plot: name, colour, value of a sample.
type Series = (&'static str, Color32, fn(&HistorySample) -> f64);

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
            Pane::ConfigMenu => self.settings_vertical(ui),
            Pane::View => self.pane_view(ui),
            Pane::Instruments => self.pane_instruments(ui),
            Pane::Dials => self.pane_dials(ui),
            Pane::Conditions => self.pane_conditions(ui),
            Pane::BenchSummary => self.pane_bench_summary(ui),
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
            Pane::Blueprint => self.pane_blueprint(ui),
            Pane::Render3d => self.pane_render3d(ui),
            Pane::Cinema => self.pane_cinema(ui),
            Pane::HeadTop | Pane::Timing | Pane::DuctsWaves => {
                let (Some(h), Some(t)) = (&self.host, &self.telemetry) else {
                    return wait(ui);
                };
                let (geom, snap) = (&h.geometry, &t.snapshot);
                let mut focus = None;
                match pane {
                    Pane::HeadTop => { ui.vertical_centered(|ui| view2d::head_top(ui, geom, snap)); },
                    Pane::Timing => { ui.vertical_centered(|ui| view2d::timing_wheel(ui, geom, snap)); },
                    _ => focus = view2d::ducts(ui, geom, snap, &self.view),
                }
                self.set_focus(focus);
            }
            Pane::Preferences => self.pane_preferences(ui),
        }
    }

    /// Blueprint of the selected settings category, highlighting the zone of the last parameter
    /// hovered or edited (full strength while touched, then fading over 1.5 s). Spark plugs dragged
    /// on the ignition sheet are moved here.
    fn pane_blueprint(&mut self, ui: &mut egui::Ui) {
        let specs = sim_core::params::registry(&self.cfg);
        let groups = crate::settings::config_groups(&specs);
        let hl = self.highlight();
        let touched_group = hl.as_ref().and_then(|(id, _)| specs.iter().find(|s| s.id == *id).map(|s| s.group)).filter(|g| groups.contains(g));
        // While searching, follow the group of the touched parameter; otherwise the selected tab.
        let group = if !self.settings_search.is_empty() {
            touched_group.or(self.settings_filter)
        } else {
            self.settings_filter.or(touched_group)
        }
        .or_else(|| groups.first().copied())
        .unwrap_or("Géométrie");
        // Ducts: the whole network of small engines, otherwise the path of one cylinder.
        let n = self.cfg.cylinders.len();
        let cylinder = match self.duct_tab {
            crate::settings::DuctTab::Cylinder(c) if n > 1 && c < n => Some(c),
            _ if n > 4 => Some(0),
            _ => None,
        };
        let action = crate::blueprint::sheet(ui, &self.cfg, group, hl.as_ref().map(|(id, s)| crate::blueprint::Highlight { id, strength: *s }), self.started.elapsed().as_secs_f64(), cylinder);
        match action {
            Some(crate::blueprint::SheetAction::Touch(id)) => self.param_touch = Some((id, std::time::Instant::now())),
            Some(crate::blueprint::SheetAction::Set { values, base }) => {
                self.param_touch = values.first().map(|v| (v.0.clone(), std::time::Instant::now()));
                let values = values.into_iter().flat_map(|(id, v)| self.same_on_all_cylinders(id).into_iter().map(move |i| (i, v))).collect();
                self.apply_params(values, base.map(|b| (*b).clone()));
            }
            None => {}
        }
    }

    /// Shows a cylinder in detail in every view (no effect without a choice).
    pub(crate) fn set_focus(&mut self, cylinder: Option<usize>) {
        if let Some(c) = cylinder {
            self.send(sim_audio::model::ModelCommand::Param(sim_audio::engine_model::FOCUS_CYLINDER.into(), c as f64));
        }
    }

    /// Software settings: side menu on the left, the selected page on the right.
    fn pane_preferences(&mut self, ui: &mut egui::Ui) {
        use crate::settings::PrefPage;
        let full = ui.available_rect_before_wrap();
        let menu_w = 190.0_f32.min(full.width() * 0.4);
        let menu = egui::Rect::from_min_max(full.min, egui::pos2(full.min.x + menu_w, full.max.y));
        let page = egui::Rect::from_min_max(egui::pos2(menu.max.x + 22.0, full.min.y), full.max);
        ui.painter().line_segment([egui::pos2(menu.max.x + 10.0, full.min.y), egui::pos2(menu.max.x + 10.0, full.max.y)], egui::Stroke::new(1.0_f32, line()));
        ui.scope_builder(egui::UiBuilder::new().max_rect(menu), |ui| {
            ui.spacing_mut().item_spacing.y = 4.0;
            for p in PrefPage::ALL {
                if crate::ui_kit::menu_entry(ui, p.icon(), p.label(), self.pref_page == p).clicked() {
                    self.pref_page = p;
                }
            }
        });
        ui.scope_builder(egui::UiBuilder::new().max_rect(page), |ui| {
            egui::ScrollArea::vertical().id_salt(("pref_page", self.pref_page.label())).auto_shrink([false, false]).show(ui, |ui| {
                // Readable line length on wide screens.
                ui.set_max_width(ui.available_width().min(820.0));
                match self.pref_page {
                    PrefPage::Simulation => self.pane_sim_settings(ui),
                    PrefPage::Render3d => self.pane_render3d(ui),
                    PrefPage::General => self.pref_general(ui),
                    PrefPage::Controls => self.pane_controls(ui),
                    PrefPage::Colors => self.pref_colors(ui),
                }
            });
        });
    }

    /// General preferences: instruments display and sound.
    fn pref_general(&mut self, ui: &mut egui::Ui) {
        section(ui, "Affichage");
        let mut analog = self.prefs.analog_tach;
        row_with(ui, Some(ic::GAUGE), "Compte-tours à aiguille", |ui| {
            if ui.checkbox(&mut analog, "").on_hover_text("Instruments : compte-tours à aiguille au lieu des chiffres").changed() {
                self.prefs.analog_tach = analog;
                let _ = self.prefs.save();
            }
        });
        ui.add_space(8.0);
        section(ui, "Son");
        let mut muted = self.muted_all;
        row_with(ui, Some(ic::SPEAKER_SLASH), "Couper le son", |ui| {
            if ui.checkbox(&mut muted, "").changed() {
                self.do_action(Action::MuteAll);
            }
        });
    }

    /// Interface colours: ready-made sets and one picker per colour, applied at once.
    fn pref_colors(&mut self, ui: &mut egui::Ui) {
        use crate::theme::{Colors, Slot, THEMES};
        let before = self.prefs.colors;
        let mut c = before;
        section(ui, "Thèmes");
        ui.horizontal_wrapped(|ui| {
            for (name, set) in THEMES {
                if crate::ui_kit::theme_swatch(ui, name, &set, c == set).clicked() {
                    c = set;
                }
            }
        });
        ui.add_space(10.0);
        section(ui, "Couleurs");
        // Defaults of the per-colour reset: the closest ready-made set (most colours in common).
        let base: Colors = THEMES.iter().map(|t| t.1).max_by_key(|t| t.0.iter().zip(&c.0).filter(|(a, b)| a == b).count()).unwrap_or_default();
        for slot in Slot::ALL {
            let i = slot as usize;
            row_with(ui, None, slot.label(), |ui| {
                ui.color_edit_button_srgb(&mut c.0[i]);
                let hex = format!("#{:02X}{:02X}{:02X}", c.0[i][0], c.0[i][1], c.0[i][2]);
                ui.label(RichText::new(hex).font(egui::FontId::monospace(12.0)).color(muted()));
                if c.0[i] != base.0[i] && ui.small_button(ic::ARROW_COUNTER_CLOCKWISE).on_hover_text("Reprendre la couleur du thème").clicked() {
                    c.0[i] = base.0[i];
                }
            });
        }
        ui.add_space(8.0);
        if ui.button(format!("{}  Tout remettre par défaut", ic::ARROW_COUNTER_CLOCKWISE)).clicked() {
            c = Colors::default();
        }
        ui.small(RichText::new("Les échelles de température, de pression et de composition gardent leurs couleurs : elles représentent des valeurs.").color(muted()));
        if c != before {
            self.prefs.colors = c;
            crate::theme::set_colors(ui.ctx(), &c);
            self.colors_dirty = true;
        }
        // Saved once the drag in the picker is over, not at every frame of it.
        if self.colors_dirty && !ui.input(|i| i.pointer.any_down()) {
            self.colors_dirty = false;
            let _ = self.prefs.save();
        }
    }

    fn pane_engine_sheet(&mut self, ui: &mut egui::Ui) {
        let c = &self.cfg;
        let n = c.cylinders.len();
        let arr = match c.arrangement {
            sim_core::engine::config::Arrangement::Inline => format!("{n} en ligne"),
            sim_core::engine::config::Arrangement::V { bank_angle } => format!("V{n} ({:.0}°)", bank_angle.to_degrees()),
            sim_core::engine::config::Arrangement::Flat => format!("{n} à plat"),
        };
        // Header: engine pictogram and name.
        ui.horizontal(|ui| {
            ui.label(RichText::new(ic::ENGINE).size(38.0).color(soft()));
            ui.add_space(6.0);
            ui.vertical(|ui| {
                ui.add_space(4.0);
                ui.add(egui::Label::new(RichText::new(&c.name).font(strong(15.5)).color(text())).wrap());
            });
        });
        ui.add_space(4.0);
        let disp = c.kin.displacement() * n as f64 * 1e6;
        row(ui, None, "Cycle", if c.two_stroke.is_some() { "deux temps" } else { "quatre temps" }, None);
        row(ui, None, "Architecture", &arr, None);
        row(ui, None, "Cylindrée", &format!("{disp:.0} cm³"), None);
        row(ui, None, "Alésage", &format!("{:.1} mm", c.kin.bore.si() * 1e3), None);
        row(ui, None, "Course", &format!("{:.1} mm", c.kin.stroke.si() * 1e3), None);
        row(ui, None, "Rapport volumétrique", &format!("{:.1} : 1", c.kin.compression_ratio), None);
        let dist = if c.two_stroke.is_some() {
            "lumières".to_string()
        } else {
            format!("{} adm. + {} éch. / cyl.", c.layout.intake_valves().count(), c.layout.exhaust_valves().count())
        };
        row(ui, None, "Distribution", &dist, None);
        let comb = match c.combustion {
            CombustionKind::Flame => format!("allumage commandé, {} bougie(s)", c.layout.plugs.len()),
            CombustionKind::Wiebe => "allumage commandé (Wiebe)".into(),
            CombustionKind::Motoring => "entraîné".into(),
            CombustionKind::Diesel => "diesel".into(),
        };
        row(ui, None, "Combustion", &comb, None);
        let feed = match &c.fuel_system.kind {
            FuelSystemKind::Premixed => "mélange préparé",
            FuelSystemKind::PortInjection => "injection indirecte",
            FuelSystemKind::DirectInjection => "injection directe",
            FuelSystemKind::Carburettor(_) => "carburateur",
        };
        row(ui, None, "Alimentation", feed, None);
        row(ui, None, "Carburant", c.fuel.name, None);
        let turbos = c.ducts.as_ref().map(|d| d.turbos.len()).unwrap_or(0);
        row(ui, None, "Suralimentation", &if turbos > 0 { format!("{turbos} turbo(s)") } else { "atmosphérique".into() }, None);
        let air = matches!(c.cooling.cooling, sim_core::thermal::engine_walls::Cooling::Air(_));
        row(ui, None, "Refroidissement", if air { "air" } else { "liquide" }, None);
        if c.rev_limit.is_finite() {
            row(ui, None, "Régime max", &format!("{:.0} tr/min", c.rev_limit * RPM), None);
        }
    }

    /// Ends the automatic start once the engine runs (1000 rpm) or after 5 s; called every frame.
    pub(crate) fn tick_auto_start(&mut self) {
        let Some(t0) = self.auto_start else { return };
        let rpm = self.telemetry.as_ref().map(|t| t.snapshot.omega * RPM).unwrap_or(0.0);
        if rpm > 1000.0 || t0.elapsed() > std::time::Duration::from_secs(5) {
            self.auto_start = None;
            self.send(sim_audio::model::ModelCommand::Starter(self.starter_held));
        }
    }

    fn pane_view(&mut self, ui: &mut egui::Ui) {
        let full = ui.available_rect_before_wrap();
        // Toolbar at the bottom centre, information block at the top left (reference mock-up).
        let bar_h = 44.0;
        let view_rect = egui::Rect::from_min_max(full.min, egui::pos2(full.max.x, full.max.y - bar_h));
        let bar_rect = egui::Rect::from_min_max(egui::pos2(full.min.x, full.max.y - bar_h), full.max);
        let mut focus = None;
        ui.scope_builder(egui::UiBuilder::new().max_rect(view_rect), |ui| {
            if self.view_kind == ViewKind::All {
                egui::ScrollArea::vertical().show(ui, |ui| self.tab_engine(ui));
                return;
            }
            let (Some(h), Some(t)) = (&self.host, &self.telemetry) else {
                return wait(ui);
            };
            let (geom, snap, opts) = (&h.geometry, &t.snapshot, &self.view);
            match self.view_kind {
                ViewKind::Scene3d => match (&mut self.view3d, &self.gpu) {
                    (Some(v), _) => {
                        // Shot preview: the camera follows the keys while playing.
                        if let Some((at, t0)) = self.cinema_play {
                            let t = t0 + at.elapsed().as_secs_f32();
                            let end = self.prefs.shot.duration();
                            self.cinema_t = t.min(end);
                            v.override_camera = self.prefs.shot.camera_at(self.cinema_t);
                            if t >= end {
                                self.cinema_play = None;
                            }
                            ui.ctx().request_repaint();
                        }
                        v.show(ui, &self.prefs.view3d, geom, snap, opts.color_by, opts.wall_temperatures)
                    }
                    (None, Some(rs)) => {
                        let mut v = crate::view3d::View3d::new(rs);
                        v.show(ui, &self.prefs.view3d, geom, snap, opts.color_by, opts.wall_temperatures);
                        self.view3d = Some(v);
                    }
                    (None, None) => {
                        ui.centered_and_justified(|ui| ui.colored_label(muted(), "Vue 3D indisponible : pas de rendu wgpu."));
                    }
                },
                ViewKind::Cross => view2d::cross_section(ui, geom, snap, opts),
                ViewKind::Head => view2d::head_top(ui, geom, snap),
                ViewKind::Wheel => view2d::timing_wheel(ui, geom, snap),
                ViewKind::Ducts => focus = view2d::ducts(ui, geom, snap, opts),
                ViewKind::All => {}
            }
        });
        self.set_focus(focus);
        if self.view_kind == ViewKind::Scene3d {
            crate::layout::round_corners(ui.painter(), view_rect, 8.0);
        }
        if !matches!(self.view_kind, ViewKind::All | ViewKind::Ducts) {
            let c = &self.cfg;
            let n = c.cylinders.len();
            let valves = if c.two_stroke.is_some() { 0 } else { c.layout.valves.len() * n };
            let info = format!(
                "Cylindres      {n}\nSoupapes       {valves}\nCylindrée      {:.2} L",
                c.kin.displacement() * n as f64 * 1e3
            );
            ui.painter().text(egui::pos2(view_rect.max.x - 120.0, view_rect.min.y + 10.0), egui::Align2::LEFT_TOP, info, egui::FontId::proportional(12.5), Color32::from_rgb(165, 172, 188));
        }
        if self.view_kind == ViewKind::Scene3d {
            // 3D options: a compact tool row in the top-left corner of the view.
            let row_rect = egui::Rect::from_min_size(view_rect.min + egui::vec2(8.0, 8.0), egui::vec2(8.0 * 40.0 + 40.0, 40.0));
            ui.scope_builder(egui::UiBuilder::new().max_rect(row_rect).layout(egui::Layout::left_to_right(egui::Align::Center)), |ui| {
                egui::Frame::new().fill(crate::theme::raised().gamma_multiply(0.7)).corner_radius(crate::theme::CARD_RADIUS).inner_margin(egui::Margin::symmetric(4, 2)).show(ui, |ui| {
                    ui.spacing_mut().item_spacing.x = 2.0;
                    let p = &mut self.prefs.view3d;
                    let before = p.clone();
                    for (sec, icon, tip) in [
                        (Section::Closed, ic::CUBE, "Moteur fermé"),
                        (Section::Longitudinal, ic::SCISSORS, "Coupe longitudinale (la moitié tournée vers la caméra est retirée)"),
                        (Section::Transverse, ic::SQUARE_HALF, "Coupe transversale par le cylindre suivi"),
                        (Section::XRay, ic::CUBE_TRANSPARENT, "Carters transparents (rayons X ; verre en rendu photoréaliste)"),
                    ] {
                        if icon_button(ui, icon, tip, p.section == sec).clicked() {
                            p.section = sec;
                        }
                    }
                    ui.separator();
                    if icon_button(ui, ic::SUN, "Incandescence des parois chaudes (corps noir à la température simulée)", p.glow).clicked() {
                        p.glow = !p.glow;
                    }
                    if icon_button(ui, ic::FLAME, "Fronts de flamme", p.flame).clicked() {
                        p.flame = !p.flame;
                    }
                    ui.separator();
                    if icon_button(ui, ic::SPARKLE, "Rendu photoréaliste (path tracing, s'affine image après image)", p.path_traced).clicked() {
                        p.path_traced = !p.path_traced;
                    }
                    if icon_button(ui, ic::SNOWFLAKE, "Figer l'instant : la pose ne bouge plus et le rendu photoréaliste s'affine pendant que le moteur tourne", p.freeze).clicked() {
                        p.freeze = !p.freeze;
                    }
                    if *p != before {
                        let _ = self.prefs.save();
                    }
                });
            });
        }
        ui.scope_builder(egui::UiBuilder::new().max_rect(bar_rect), |ui| {
            ui.horizontal_centered(|ui| {
                let tools = [
                    (ViewKind::Cross, "2D", "Vue 2D : coupe du cylindre"),
                    (ViewKind::Scene3d, "3D", "Vue 3D (glisser : tourner, clic droit : déplacer, molette : zoom, double clic : recadrer)"),
                    (ViewKind::Head, ic::CIRCLES_FOUR, "Culasse vue de dessus (soupapes, bougies, fronts de flamme)"),
                    (ViewKind::Wheel, ic::CLOCK_CLOCKWISE, "Diagramme de distribution"),
                    (ViewKind::Ducts, ic::PIPE, "Conduits et ondes de pression"),
                    (ViewKind::All, ic::SQUARES_FOUR, "Toutes les vues"),
                ];
                let in_3d = self.view_kind == ViewKind::Scene3d;
                let metal = in_3d && self.prefs.view3d.metal;
                let mut leave_metal = false;
                let w = tools.len() as f32 * 40.0 + 4.0 * 40.0 + if in_3d { 105.0 } else { 30.0 };
                ui.add_space(((ui.available_width() - w) / 2.0).max(0.0));
                egui::Frame::new().fill(crate::theme::raised().gamma_multiply(0.6)).corner_radius(crate::theme::CARD_RADIUS).inner_margin(egui::Margin::symmetric(4, 2)).show(ui, |ui| {
                    ui.spacing_mut().item_spacing.x = 2.0;
                    for (k, icon, tip) in tools {
                        if icon_button(ui, icon, tip, self.view_kind == k).clicked() {
                            self.view_kind = k;
                        }
                    }
                    ui.separator();
                    for (cb, icon, tip) in [
                        (ColorBy::Temperature, ic::THERMOMETER, "Gaz colorés par la température"),
                        (ColorBy::Pressure, ic::GAUGE, "Gaz colorés par la pression"),
                        (ColorBy::Composition, ic::FLASK, "Gaz colorés par la composition"),
                    ] {
                        if icon_button(ui, icon, tip, !metal && self.view.color_by == cb).clicked() {
                            self.view.color_by = cb;
                            leave_metal = true;
                            if in_3d && !self.prefs.view3d.gas {
                                // A colour asked for in 3D shows, even if the gas was switched off.
                                self.prefs.view3d.gas = true;
                                let _ = self.prefs.save();
                            }
                        }
                    }
                    if icon_button(ui, ic::FIRE, "Parois colorées par leur température", !metal && self.view.wall_temperatures).clicked() {
                        self.view.wall_temperatures = metal || !self.view.wall_temperatures;
                        leave_metal = true;
                    }
                    if in_3d {
                        ui.separator();
                        if text_button(ui, "Métal", "Aucune couleur de données : métaux nus (tubes, pistons, culasse). Les parois chaudes rougeoient à leur température simulée.", metal).clicked() {
                            self.prefs.view3d.metal = !metal;
                            let _ = self.prefs.save();
                        }
                    }
                });
                if leave_metal && metal {
                    self.prefs.view3d.metal = false;
                    let _ = self.prefs.save();
                }
            });
        });
    }

    /// Lighting, exposure and display of the 3D view.
    fn pane_render3d(&mut self, ui: &mut egui::Ui) {
        let before = self.prefs.view3d.clone();
        let env_mean = self.view3d.as_ref().map(|v| v.env_mean());
        let env_error = self.view3d.as_ref().and_then(|v| v.env_error.clone());
        let mut reframe = false;
        let mut save_png: Option<std::path::PathBuf> = None;
        {
            let p = &mut self.prefs.view3d;
            section(ui, "Éclairage");
            row_with(ui, Some(ic::SUN_HORIZON), "Environnement", |ui| {
                let label = match &p.hdri {
                    Some(path) => std::path::Path::new(path).file_name().map(|f| f.to_string_lossy().into_owned()).unwrap_or_default(),
                    None => p.env.label().to_string(),
                };
                egui::ComboBox::from_id_salt("env3d").selected_text(label).show_ui(ui, |ui| {
                    for e in EnvPreset::ALL {
                        if ui.selectable_label(p.hdri.is_none() && p.env == e, e.label()).clicked() {
                            p.env = e;
                            p.hdri = None;
                        }
                    }
                });
                if ui.button(format!("{} HDRI…", ic::FOLDER_OPEN)).on_hover_text("Image d'environnement .hdr ou .exr (par exemple Poly Haven, libres de droits)").clicked()
                    && let Some(f) = rfd::FileDialog::new().add_filter("HDRI", &["hdr", "exr"]).pick_file()
                {
                    p.hdri = Some(f.to_string_lossy().into_owned());
                }
            });
            if p.hdri.is_some() {
                row_with(ui, Some(ic::SLIDERS_HORIZONTAL), "Luminance pour 1,0", |ui| {
                    let speed = p.hdri_scale * 0.01;
                    ui.add(egui::DragValue::new(&mut p.hdri_scale).range(0.01..=1.0e6).speed(speed).suffix(" cd/m²"))
                        .on_hover_text("Une HDRI n'est calibrée que si son auteur l'indique : cette valeur fixe la luminance d'un pixel de valeur 1.");
                });
            }
            if let Some(e) = &env_error {
                ui.colored_label(warn(), e);
            }
            row_with(ui, Some(ic::ARROWS_CLOCKWISE), "Rotation", |ui| {
                ui.add(egui::Slider::new(&mut p.env_yaw_deg, 0.0..=360.0).suffix("°"));
            });
            section(ui, "Exposition");
            row_with(ui, Some(ic::APERTURE), "Mode", |ui| {
                ui.selectable_value(&mut p.auto_exposure, true, "Mesurée").on_hover_text("EV100 = log2(L·100/12,5) sur la luminance moyenne de l'environnement (ISO 2720)");
                ui.selectable_value(&mut p.auto_exposure, false, "Manuelle");
            });
            if p.auto_exposure {
                row_with(ui, Some(ic::PLUS), "Correction", |ui| {
                    ui.add(egui::Slider::new(&mut p.ev_comp, -4.0..=6.0).step_by(0.5).suffix(" IL"));
                });
            } else {
                row_with(ui, Some(ic::APERTURE), "EV100", |ui| {
                    ui.add(egui::Slider::new(&mut p.ev_manual, -2.0..=18.0).step_by(0.25));
                });
            }
            if let Some(m) = env_mean {
                row(ui, Some(ic::LIGHTBULB), "EV100 utilisé", &format!("{:.1}", p.ev100(m)), Some(&format!("environnement {m:.0} cd/m²")));
            }
            section(ui, "Affichage");
            row_with(ui, Some(ic::SCISSORS), "Carters", |ui| {
                for (sec, label) in [(Section::Closed, "Fermés"), (Section::Longitudinal, "Coupe long."), (Section::Transverse, "Coupe trans."), (Section::XRay, "Rayons X")] {
                    ui.selectable_value(&mut p.section, sec, label);
                }
            });
            row_with(ui, Some(ic::FIRE), "Incandescence", |ui| {
                ui.checkbox(&mut p.glow, "corps noir à la température simulée");
            });
            row_with(ui, Some(ic::PAINT_BRUSH), "Métal nu", |ui| {
                ui.checkbox(&mut p.metal, "aucune couleur de données (gaz, parois, flammes)");
            });
            row_with(ui, Some(ic::THERMOMETER), "Gaz coloré", |ui| {
                ui.checkbox(&mut p.gas, "cylindres et conduits (palette de la vue)");
            });
            row_with(ui, Some(ic::FLAME), "Fronts de flamme", |ui| {
                ui.checkbox(&mut p.flame, "sphères autour des bougies (illustratif)");
            });
            section(ui, "Caméra");
            row_with(ui, Some(ic::CAMERA), "Focale", |ui| {
                ui.add(egui::Slider::new(&mut p.focal_mm, 14.0..=200.0).logarithmic(true).suffix(" mm"));
                if ui.button(format!("{} Recadrer", ic::FRAME_CORNERS)).clicked() {
                    reframe = true;
                }
            });
            row_with(ui, Some(ic::APERTURE), "Ouverture", |ui| {
                let mut dof = p.f_number > 0.0;
                if ui.checkbox(&mut dof, "profondeur de champ").changed() {
                    p.f_number = if dof { 4.0 } else { 0.0 };
                }
                if dof {
                    ui.add(egui::Slider::new(&mut p.f_number, 1.4..=22.0).logarithmic(true).prefix("f/")).on_hover_text("Pupille de diamètre f/N, mise au point sur le centre de l'orbite (rendu photoréaliste)");
                }
            });
            section(ui, "Rendu photoréaliste");
            row_with(ui, Some(ic::SPARKLE), "Path tracing", |ui| {
                ui.checkbox(&mut p.path_traced, "actif");
                ui.checkbox(&mut p.freeze, "figer l'instant");
            });
            row_with(ui, Some(ic::IMAGES), "Échantillons", |ui| {
                ui.add(egui::Slider::new(&mut p.max_spp, 16..=16384).logarithmic(true).suffix(" /pixel"));
            });
            row_with(ui, Some(ic::ARROWS_OUT), "Rebonds", |ui| {
                ui.add(egui::Slider::new(&mut p.bounces, 1..=16));
            });
            row_with(ui, Some(ic::FLOPPY_DISK), "Image", |ui| {
                if ui.button(format!("{} Enregistrer en PNG…", ic::DOWNLOAD_SIMPLE)).clicked() {
                    save_png = rfd::FileDialog::new().add_filter("PNG", &["png"]).set_file_name("motorsim.png").save_file();
                }
            });
        }
        if let (Some(path), Some(v)) = (save_png, &mut self.view3d) {
            v.export_png(&path, &self.prefs.view3d);
        }
        if let Some(m) = self.view3d.as_ref().and_then(|v| v.export_msg.clone()) {
            ui.colored_label(muted(), m);
        }
        if let Some((n, t)) = self.view3d.as_ref().and_then(|v| v.progress) {
            ui.colored_label(muted(), format!("{n} / {t} échantillons par pixel"));
        }
        if reframe && let Some(v) = &mut self.view3d {
            v.reframe();
        }
        if self.prefs.view3d != before {
            let _ = self.prefs.save();
        }
    }

    /// Camera shots (keyframes), preview and offline rendering.
    fn pane_cinema(&mut self, ui: &mut egui::Ui) {
        use render3d::camera::Orbit;
        use render3d::cinema::Key;
        let before = self.prefs.shot.clone();
        let view_cam = self.view3d.as_ref().map(|v| v.orbit_camera(&self.prefs.view3d));
        let mut goto: Option<render3d::Camera> = None;
        section(ui, "Plan");
        ui.horizontal_wrapped(|ui| {
            if ui
                .add_enabled(view_cam.is_some(), egui::Button::new(format!("{} Ajouter la vue actuelle", ic::CAMERA_PLUS)))
                .on_hover_text("Ajoute une image clé avec la caméra de la vue 3D, deux secondes après la dernière")
                .clicked()
                && let Some(cam) = view_cam
            {
                let shot = &mut self.prefs.shot;
                let t = shot.keys.last().map(|k| k.t + 2.0).unwrap_or(0.0);
                shot.keys.push(Key { t, camera: cam, throttle: self.throttle as f32 });
            }
            let playing = self.cinema_play.is_some();
            let label = if playing { format!("{} Pause", ic::PAUSE) } else { format!("{} Aperçu", ic::PLAY) };
            if ui.add_enabled(self.prefs.shot.keys.len() >= 2, egui::Button::new(label)).on_hover_text("La caméra de la vue 3D suit le plan (passer en vue 3D)").clicked() {
                if playing {
                    self.cinema_play = None;
                } else {
                    let t0 = if self.cinema_t >= self.prefs.shot.duration() { 0.0 } else { self.cinema_t };
                    self.cinema_play = Some((std::time::Instant::now(), t0));
                    self.view_kind = ViewKind::Scene3d;
                }
            }
            if ui.button(format!("{} Ouvrir…", ic::FOLDER_OPEN)).clicked()
                && let Some(f) = rfd::FileDialog::new().add_filter("Plan MotorSim", &["json"]).pick_file()
            {
                match std::fs::read_to_string(&f).map_err(|e| e.to_string()).and_then(|t| serde_json::from_str(&t).map_err(|e| e.to_string())) {
                    Ok(shot) => self.prefs.shot = shot,
                    Err(e) => self.cinema_msg = Some(format!("{}: {e}", f.display())),
                }
            }
            if ui.button(format!("{} Enregistrer…", ic::FLOPPY_DISK)).clicked()
                && let Some(f) = rfd::FileDialog::new().add_filter("Plan MotorSim", &["json"]).set_file_name("plan.json").save_file()
                && let Err(e) = serde_json::to_string_pretty(&self.prefs.shot).map_err(|e| e.to_string()).and_then(|t| std::fs::write(&f, t).map_err(|e| e.to_string()))
            {
                self.cinema_msg = Some(e);
            }
        });
        let dur = self.prefs.shot.duration();
        if dur > 0.0 {
            let mut t = self.cinema_t.min(dur);
            if ui.add(egui::Slider::new(&mut t, 0.0..=dur).suffix(" s").text("temps du film")).changed() {
                self.cinema_t = t;
                self.cinema_play = None;
                goto = self.prefs.shot.camera_at(t);
            }
        }
        let mut remove = None;
        let mut replace = None;
        egui::Grid::new("shot_keys").striped(true).num_columns(6).spacing([8.0, 4.0]).show(ui, |ui| {
            for h in ["Temps", "Focale", "Ouverture", "Papillon", ""] {
                ui.colored_label(muted(), h);
            }
            ui.end_row();
            for (i, k) in self.prefs.shot.keys.iter_mut().enumerate() {
                ui.add(egui::DragValue::new(&mut k.t).range(0.0..=3600.0).speed(0.05).suffix(" s"));
                ui.add(egui::DragValue::new(&mut k.camera.focal_mm).range(10.0..=300.0).speed(0.5).suffix(" mm"));
                ui.add(egui::DragValue::new(&mut k.camera.f_number).range(0.0..=32.0).speed(0.1).prefix("f/")).on_hover_text("0 : pas de flou de profondeur");
                let mut pct = k.throttle * 100.0;
                if ui.add(egui::DragValue::new(&mut pct).range(0.0..=100.0).speed(0.5).suffix(" %")).changed() {
                    k.throttle = pct / 100.0;
                }
                ui.horizontal(|ui| {
                    if icon_button(ui, ic::EYE, "Voir cette image clé dans la vue 3D", false).clicked() {
                        goto = Some(k.camera);
                    }
                    if icon_button(ui, ic::CAMERA_ROTATE, "Remplacer par la caméra actuelle", false).clicked() {
                        replace = Some(i);
                    }
                    if icon_button(ui, ic::TRASH, "Supprimer", false).clicked() {
                        remove = Some(i);
                    }
                });
                ui.end_row();
            }
        });
        if let (Some(i), Some(cam)) = (replace, view_cam) {
            self.prefs.shot.keys[i].camera = cam;
        }
        if let Some(i) = remove {
            self.prefs.shot.keys.remove(i);
        }
        if let (Some(cam), Some(v)) = (goto, &mut self.view3d) {
            v.orbit = Orbit::from_camera(&cam);
            self.prefs.view3d.focal_mm = cam.focal_mm;
            self.prefs.view3d.f_number = cam.f_number;
        }

        section(ui, "Rendu du film");
        {
            let job = &mut self.prefs.shot.job;
            row_with(ui, Some(ic::FRAME_CORNERS), "Format", |ui| {
                egui::ComboBox::from_id_salt("film_res").selected_text(format!("{} × {}", job.width, job.height)).show_ui(ui, |ui| {
                    for (w, h) in [(640, 360), (1280, 720), (1920, 1080), (2560, 1440), (3840, 2160)] {
                        if ui.selectable_label(job.width == w && job.height == h, format!("{w} × {h}")).clicked() {
                            job.width = w;
                            job.height = h;
                        }
                    }
                });
                egui::ComboBox::from_id_salt("film_fps").selected_text(format!("{} i/s", job.fps)).show_ui(ui, |ui| {
                    for f in [24, 25, 30, 50, 60] {
                        ui.selectable_value(&mut job.fps, f, format!("{f} i/s"));
                    }
                });
            });
            row_with(ui, Some(ic::CLOCK), "Vitesse", |ui| {
                ui.add(egui::Slider::new(&mut job.speed, 0.001..=1.0).logarithmic(true).custom_formatter(|v, _| if (v - 1.0).abs() < 1e-6 { "temps réel".into() } else { format!("ralenti ×{:.3}", v) }))
                    .on_hover_text("Secondes simulées par seconde de film. Un ralenti est muet : ralentir le son serait du pitch-shifting.");
            });
            row_with(ui, Some(ic::APERTURE), "Obturateur", |ui| {
                ui.add(egui::Slider::new(&mut job.shutter_deg, 0.0..=360.0).suffix("°")).on_hover_text("180° : exposition d'une demi-période d'image");
                ui.add(egui::DragValue::new(&mut job.motion_samples).range(1..=16).suffix(" poses")).on_hover_text("Poses de la simulation dans l'obturateur (flou de mouvement)");
            });
            row_with(ui, Some(ic::SPARKLE), "Qualité", |ui| {
                ui.add(egui::Slider::new(&mut job.spp, 0..=4096).logarithmic(true).custom_formatter(|v, _| if v < 0.5 { "temps réel (rapide)".into() } else { format!("{v:.0} éch./pixel") }));
                ui.add(egui::DragValue::new(&mut job.bounces).range(1..=16).suffix(" rebonds"));
            });
            row_with(ui, Some(ic::FOLDER_OPEN), "Dossier", |ui| {
                let shown = if job.folder.is_empty() { "(dossier temporaire)".to_string() } else { job.folder.clone() };
                ui.label(egui::RichText::new(shown).small());
                if ui.button("Choisir…").clicked()
                    && let Some(d) = rfd::FileDialog::new().pick_folder()
                {
                    job.folder = d.to_string_lossy().into_owned();
                }
            });
        }
        let job = self.prefs.shot.job.clone();
        let frames = job.frames(dur);
        ui.colored_label(
            muted(),
            format!(
                "{frames} images, {dur:.1} s de film, {:.2} s simulées. Son : {}.",
                dur * job.speed,
                if job.has_sound() { "oui, de la même simulation" } else { "aucun (ralenti)" }
            ),
        );
        if let Some(m) = &self.cinema_msg {
            ui.colored_label(text(), m);
        }
        if let Some(task) = &self.cinema_task {
            let p = task.progress();
            if let Some(done) = &p.done {
                self.cinema_msg = Some(match done {
                    Ok(m) => m.clone(),
                    Err(e) => e.clone(),
                });
                self.cinema_task = None;
            } else {
                let frac = if p.frames > 0 { p.frame as f32 / p.frames as f32 } else { 0.0 };
                let eta = p.started.filter(|_| frac > 0.0).map(|s| s.elapsed().as_secs_f32() * (1.0 - frac) / frac);
                ui.add(egui::ProgressBar::new(frac).text(format!("{} / {} · {}{}", p.frame, p.frames, p.stage, eta.map(|e| format!(" · reste {e:.0} s")).unwrap_or_default())));
                if ui.button(format!("{} Annuler", ic::STOP)).clicked() {
                    task.cancel();
                }
                ui.ctx().request_repaint_after(std::time::Duration::from_millis(200));
            }
        } else {
            let can = self.prefs.shot.keys.len() >= 2 && self.view3d.is_some() && self.host.is_some();
            if ui
                .add_enabled(can, egui::Button::new(format!("{} Lancer le rendu", ic::FILM_STRIP)).fill(accent().gamma_multiply(0.35)))
                .on_hover_text("Rend le plan image par image à partir d'une copie du moteur dans son état actuel ; MP4 si ffmpeg est installé")
                .clicked()
            {
                self.start_film();
            }
        }
        if self.prefs.shot != before {
            self.prefs.shot.sort();
            let _ = self.prefs.save();
        }
    }

    /// Starts the offline render of the shot from a copy of the live engine.
    fn start_film(&mut self) {
        let (Some(h), Some(v)) = (&mut self.host, &self.view3d) else { return };
        let model = match h.runtime.clone_model().map_err(|e| e.to_string()).and_then(|rx| rx.recv_timeout(std::time::Duration::from_secs(3)).map_err(|e| e.to_string())) {
            Ok(m) => m,
            Err(e) => {
                self.cinema_msg = Some(format!("Copie du moteur impossible : {e}"));
                return;
            }
        };
        let env = v.environment().cloned().unwrap_or_else(|| render3d::env::EnvMap::preset(self.prefs.view3d.env, 1024));
        self.cinema_msg = None;
        self.cinema_task = Some(crate::cinema::start(crate::cinema::Inputs {
            shot: self.prefs.shot.clone(),
            prefs: self.prefs.view3d.clone(),
            color_by: self.view.color_by,
            wall_colors: self.view.wall_temperatures,
            cfg: self.cfg.clone(),
            listener: self.listener,
            model,
            gpu: v.gpu().clone(),
            env,
        }));
    }

    fn pane_instruments(&mut self, ui: &mut egui::Ui) {
        let Some(t) = &self.telemetry else {
            return wait(ui);
        };
        let s = &t.snapshot;
        let last = s.last_cycle.as_ref();
        let rpm = s.omega * RPM;
        let max_rpm = if self.cfg.rev_limit.is_finite() { self.cfg.rev_limit * RPM } else { 8000.0 };
        let fmt = |v: Option<f64>, p: usize| v.filter(|x| x.is_finite()).map(|x| format!("{x:.p$}")).unwrap_or_else(|| "—".into());
        let tc = s.coolant.map(|c| c - K_ABS).unwrap_or(s.head - K_ABS);
        let to = s.oil - K_ABS;
        // Fuel flow from the last cycle: fuel per cycle × cycles per second, in litres per hour.
        let lph = last.map(|r| r.fuel_mass * (r.rpm / 60.0 / self.cfg.revolutions_per_cycle()) / self.cfg.fuel.rho_liquid * 3.6e6);
        let mut items: Vec<(&str, &str, String, String, Option<f32>)> = vec![
            (ic::GAUGE, "Régime", fig(rpm, 5, 0), "tr/min".into(), None),
            (ic::LIGHTNING, "Puissance", fmt(last.map(|r| r.power / 1e3), 1), "kW".into(), None),
            (ic::SPEEDOMETER, "Couple", fmt(last.map(|r| r.torque), 1), "N·m".into(), None),
            (ic::DROP, "Temp. huile", format!("{to:.0}"), "°C".into(), Some((to / 150.0) as f32)),
            (ic::THERMOMETER, if s.coolant.is_some() { "Temp. liquide" } else { "Temp. culasse" }, format!("{tc:.0}"), "°C".into(), Some((tc / 120.0) as f32)),
            (ic::GAS_PUMP, "Conso. inst.", fmt(lph, 1), "L/h".into(), None),
        ];
        // Boost above ambient at the compressor outlet; the bar is full at 1.3 × the pressure that
        // opens the wastegate fully when the engine has one.
        let target = self.wastegate_open();
        let many = s.turbos.len() > 1;
        for (k, (w_t, pr, _, _)) in s.turbos.iter().enumerate() {
            let p = self.boost.get(k).copied().unwrap_or(f64::NAN);
            let v = if p.is_finite() { format!("{:+.2}", p / 1e5) } else { "—".into() };
            let level = target.filter(|_| p.is_finite()).map(|t| (p / (1.3 * t)).max(0.0) as f32);
            items.push((ic::ARROWS_IN_LINE_VERTICAL, ["Pression turbo", "Pression turbo 2", "Pression turbo 3", "Pression turbo 4"][if many { k.min(3) } else { 0 }], v, "bar".into(), level));
            if k == 0 {
                items.push((ic::FAN, "Turbo", format!("{:.0}k", w_t * RPM / 1000.0), format!("tr/min · Π {pr:.2}"), None));
            }
        }
        // Speed, then boost, then the rest.
        items.sort_by_key(|i| if i.0 == ic::GAUGE { 0 } else if i.0 == ic::ARROWS_IN_LINE_VERTICAL { 1 } else { 2 });
        // As many columns as fit (at least 90 px each), wrapping into rows in a narrow pane.
        let n = items.len();
        let avail = ui.available_width();
        let cols = (((avail + 17.0) / 112.0).floor() as usize).clamp(1, n);
        let w = ((avail - (cols as f32 - 1.0) * 17.0) / cols as f32).max(70.0);
        let analog = self.prefs.analog_tach;
        let mut toggle = false;
        let mut it = items.into_iter().enumerate().peekable();
        while it.peek().is_some() {
            ui.horizontal(|ui| {
                for c in 0..cols {
                    let Some((k, (icon, label, value, unit, level))) = it.next() else { break };
                    if c > 0 {
                        let (r, _) = ui.allocate_exact_size(egui::vec2(1.0, crate::ui_kit::INSTRUMENT_H), egui::Sense::hover());
                        ui.painter().rect_filled(r, 0.0, line());
                    }
                    if k == 0 {
                        // Tachometer: needle dial or digits, switched by a click.
                        let block = ui
                            .scope(|ui| {
                                if analog {
                                    let lim = max_rpm;
                                    let max = (lim * 1.1 / 1000.0).ceil() * 1000.0;
                                    let size = w.min(crate::ui_kit::INSTRUMENT_H / 1.1);
                                    ui.allocate_ui_with_layout(egui::vec2(w, crate::ui_kit::INSTRUMENT_H), egui::Layout::top_down(egui::Align::Center), |ui| {
                                        dial(ui, size, rpm, 0.0, max, Some(lim), "tr/min × 1000", &format!("{rpm:.0}"), 1000.0);
                                    });
                                } else {
                                    instrument(ui, icon, label, &value, &unit, level, w);
                                }
                            })
                            .response
                            .rect;
                        let resp = ui.interact(block, ui.id().with("tach_block"), egui::Sense::click());
                        if resp.on_hover_text("Cliquer : compte-tours à aiguille ou numérique").on_hover_cursor(egui::CursorIcon::PointingHand).clicked() {
                            toggle = true;
                        }
                    } else {
                        instrument(ui, icon, label, &value, &unit, level, w);
                    }
                }
            });
            ui.add_space(4.0);
        }
        if toggle {
            self.prefs.analog_tach = !self.prefs.analog_tach;
            let _ = self.prefs.save();
        }
        ui.small(RichText::new("Puissance, couple et consommation : moyennes du dernier cycle simulé.").color(muted()));
    }

    /// Boost at which the wastegate is fully open (valve on the exhaust side against ambient), Pa.
    fn wastegate_open(&self) -> Option<f64> {
        use sim_core::engine::ducts::DuctLink;
        let (d, h) = (self.cfg.ducts.as_ref()?, self.host.as_ref()?);
        d.links.iter().find_map(|l| match l {
            DuctLink::Valve { a, reference: None, threshold, span, .. } if h.geometry.pipes.get(a.pipe).is_some_and(|p| p.exhaust) && *threshold > 0.0 => Some(threshold + span),
            _ => None,
        })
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
                    "collecteur (bar abs)",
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
        row_with(ui, Some(ic::THERMOMETER_SIMPLE), "Temp. air", |ui| {
            let mut t = self.cfg.ambient_temperature - K_ABS;
            if ui.add(egui::DragValue::new(&mut t).range(-40.0..=50.0).speed(0.5).suffix(" °C")).changed() {
                change = Some(t + K_ABS);
            }
        });
        if let Some(c) = self.telemetry.as_ref().and_then(|t| t.snapshot.coolant) {
            row(ui, Some(ic::THERMOMETER_HOT), "Temp. liquide", &format!("{:.0} °C", c - K_ABS), None);
        }
        row(ui, Some(ic::CLOUD), "Pression atmosph.", &format!("{:.0} hPa", self.cfg.ambient_pressure / 100.0), None);
        let warm = self.cfg.thermal_start == sim_core::engine::config::ThermalStart::Warm;
        row(ui, Some(if warm { ic::FIRE } else { ic::SNOWFLAKE }), "Démarrage", if warm { "à chaud (régime établi)" } else { "à froid" }, None);
        row(ui, Some(ic::CPU), "Fréquence interne", &format!("{:.0} kHz", self.cfg.rate_multiplier * 48.0), None);
        row(ui, Some(ic::DROP_HALF), "Humidité", "non modélisée", None);
        if let Some(v) = change {
            self.apply_param("thermal.ambient_temperature", v);
        }
    }

    /// Bench results in one card: power and torque, consumption under them on the same speed axis,
    /// key figures beside (or under, in a narrow card).
    fn pane_bench_summary(&mut self, ui: &mut egui::Ui) {
        if self.bench_points.is_empty() {
            ui.vertical_centered(|ui| {
                ui.add_space((ui.available_height() * 0.5 - 30.0).max(4.0));
                ui.label(RichText::new("Aucun point de banc.").color(muted()));
                if ui.button(format!("{}  Aller au banc de puissance", ic::FLASK)).clicked() {
                    self.workspace = crate::layout::Workspace::Analysis;
                }
            });
            return;
        }
        let full = ui.available_rect_before_wrap();
        let side = full.width() > 380.0;
        let fig_w = 172.0;
        let plots = if side { egui::Rect::from_min_max(full.min, egui::pos2(full.max.x - fig_w - 10.0, full.max.y)) } else { egui::Rect::from_min_max(full.min, egui::pos2(full.max.x, full.min.y + full.height() * 0.66)) };
        let figures = if side { egui::Rect::from_min_max(egui::pos2(plots.max.x + 10.0, full.min.y), full.max) } else { egui::Rect::from_min_max(egui::pos2(full.min.x, plots.max.y + 6.0), full.max) };
        ui.scope_builder(egui::UiBuilder::new().max_rect(plots), |ui| self.bench_curves(ui));
        ui.scope_builder(egui::UiBuilder::new().max_rect(figures), |ui| {
            egui::ScrollArea::vertical().id_salt("bench_figures").auto_shrink([false, false]).show(ui, |ui| self.bench_figures(ui));
        });
    }

    /// Key figures of the bench points.
    fn bench_figures(&self, ui: &mut egui::Ui) {
        let pts = &self.bench_points;
        let best = |f: &dyn Fn(&crate::bench::BenchPoint) -> f64| pts.iter().filter(|p| f(p).is_finite()).max_by(|a, b| f(a).total_cmp(&f(b))).map(|p| (f(p), p.rpm));
        let disp = self.cfg.kin.displacement() * self.cfg.cylinders.len() as f64 * 1e3; // L
        ui.spacing_mut().item_spacing.y = 1.0;
        ui.spacing_mut().interact_size.y = 14.0;
        let line = |ui: &mut egui::Ui, label: &str, value: String, at: Option<f64>| {
            ui.label(RichText::new(label).size(11.0).color(muted()));
            ui.horizontal(|ui| {
                ui.label(RichText::new(value).font(strong(13.5)).color(text()));
                if let Some(r) = at {
                    ui.label(RichText::new(format!("{r:.0} tr/min")).size(11.5).color(muted()));
                }
            });
        };
        if let Some((p, r)) = best(&|p| p.result.power) {
            line(ui, "Puissance max", format!("{:.1} kW", p / 1e3), Some(r));
            line(ui, "Puissance spécifique", format!("{:.1} kW/L", p / 1e3 / disp), None);
        }
        if let Some((t, r)) = best(&|p| p.result.torque) {
            line(ui, "Couple max", format!("{t:.1} N·m"), Some(r));
        }
        if let Some((b, r)) = best(&|p| -p.result.bsfc) {
            line(ui, "Conso. spécifique mini", format!("{:.0} g/kWh", -b), Some(r));
        }
        if let Some((e, r)) = best(&|p| p.result.brake_efficiency) {
            line(ui, "Rendement effectif max", format!("{:.1} %", e * 100.0), Some(r));
        }
    }

    /// Power and torque (own axes), consumption in a strip below, linked speed axis.
    fn bench_curves(&self, ui: &mut egui::Ui) {
        let mut pts: Vec<&crate::bench::BenchPoint> = self.bench_points.iter().collect();
        pts.sort_by(|a, b| a.rpm.total_cmp(&b.rpm));
        let power: Vec<[f64; 2]> = pts.iter().map(|p| [p.rpm, p.result.power / 1e3]).collect();
        let pmax = power.iter().map(|p| p[1]).fold(1.0, f64::max);
        let tmax = pts.iter().map(|p| p.result.torque).fold(1.0, f64::max);
        // Torque drawn scaled onto the power axis; the right axis shows its own values.
        let k = pmax / tmax;
        let torque: Vec<[f64; 2]> = pts.iter().map(|p| [p.rpm, p.result.torque * k]).collect();
        let bsfc: Vec<[f64; 2]> = pts.iter().filter(|p| p.result.bsfc.is_finite()).map(|p| [p.rpm, p.result.bsfc]).collect();
        ui.spacing_mut().item_spacing.y = 2.0;
        ui.horizontal(|ui| {
            legend_chip(ui, accent(), "kW");
            legend_chip(ui, accent2(), "N·m");
            legend_chip(ui, good(), "g/kWh");
        });
        let h = ui.available_height();
        let link = ui.id().with("bench_rpm_axis");
        let one = |c: Color32, name: &'static str, v: Vec<[f64; 2]>| Line::new(name, PlotPoints::from(v)).color(c).width(2.0_f32);
        Plot::new("curves")
            .height(h * 0.6)
            .link_axis(link, [true, false])
            .show_axes([false, true])
            .custom_y_axes(vec![
                AxisHints::new_y().min_thickness(Y_AXIS_W),
                AxisHints::new_y().min_thickness(Y_AXIS_W).placement(HPlacement::Right).formatter(move |m, _| format!("{:.0}", m.value / k)),
            ])
            .show(ui, |pl| {
                pl.line(one(accent(), "Puissance (kW)", power));
                pl.line(one(accent2(), "Couple (N·m)", torque));
            });
        Plot::new("bsfc")
            .height(h * 0.4 - 2.0)
            .link_axis(link, [true, false])
            .custom_y_axes(vec![AxisHints::new_y().min_thickness(Y_AXIS_W), AxisHints::new_y().min_thickness(Y_AXIS_W).placement(HPlacement::Right).formatter(|_, _| String::new())])
            .show(ui, |pl| pl.line(one(good(), "Conso. spécifique (g/kWh)", bsfc)));
    }

    fn pane_realtime(&mut self, ui: &mut egui::Ui) {
        if self.history.is_empty() {
            return wait(ui);
        }
        let t_end = self.history.back().map(|h| h.t).unwrap_or(0.0);
        let series: [Series; 5] = [
            ("Régime (×100 tr/min)", accent(), |h| h.rpm / 100.0),
            ("Puissance (kW)", accent2(), |h| h.power),
            ("Couple (N·m)", Color32::from_rgb(190, 120, 255), |h| h.torque),
            ("Temp. liquide (°C)", warn(), |h| h.coolant),
            ("Temp. huile (°C)", good(), |h| h.oil),
        ];
        let legend_w = 170.0;
        let plot_w = (ui.available_width() - legend_w - 8.0).max(100.0);
        let h = ui.available_height();
        ui.horizontal(|ui| {
            ui.allocate_ui(egui::vec2(plot_w, h), |ui| {
                Plot::new("realtime").x_axis_label("Temps (s)").y_axis_min_width(Y_AXIS_W).show(ui, |pl| {
                    for (k, (name, col, f)) in series.iter().enumerate() {
                        if self.rt_series[k] {
                            let pts: Vec<[f64; 2]> = self.history.iter().map(|s| [s.t - t_end, f(s)]).collect();
                            pl.line(Line::new(*name, PlotPoints::from(pts)).color(*col).width(1.8_f32));
                        }
                    }
                });
            });
            ui.vertical(|ui| {
                ui.add_space(16.0);
                for (k, (name, col, _)) in series.iter().enumerate() {
                    ui.horizontal(|ui| {
                        let on = self.rt_series[k];
                        let (r, resp) = ui.allocate_exact_size(egui::vec2(14.0, 14.0), egui::Sense::click());
                        if on {
                            ui.painter().rect_filled(r, 3.0, *col);
                            ui.painter().text(r.center(), egui::Align2::CENTER_CENTER, ic::CHECK, egui::FontId::proportional(11.0), bg());
                        } else {
                            ui.painter().rect_stroke(r, 3.0, egui::Stroke::new(1.5_f32, *col), egui::StrokeKind::Inside);
                        }
                        let lab = ui.add(egui::Label::new(RichText::new(*name).size(12.5)).sense(egui::Sense::click()));
                        if resp.clicked() || lab.clicked() {
                            self.rt_series[k] = !on;
                        }
                    });
                    ui.add_space(4.0);
                }
            });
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
        if ui.button(format!("{}  Ouvrir un fichier…", ic::FOLDER_OPEN)).clicked() {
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
                        .add(egui::Button::new(RichText::new(ic::STAR).size(16.0).color(if fav { warn() } else { muted() })).frame(false))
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
                        ui.label(RichText::new(file).color(muted()).size(11.5));
                    });
                    if ui.button(format!("{}  Ouvrir", ic::ARROW_SQUARE_OUT)).clicked() {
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
            Some(n) => RichText::new(format!("Manette : {n}")).color(good()),
            None => RichText::new("Aucune manette détectée").color(muted()),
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
    ui.label(RichText::new("En attente de la simulation…").color(accent()));
}
