//! Content of the panes (architecture §25.1). Every value shown is a simulation result or a
//! configuration value, never manufacturer data.

use sim_core::lang::{Lang, pick};
use sim_core::{t, tf};
use std::f64::consts::TAU;

use eframe::egui::{self, Color32, RichText};
use egui_plot::{AxisHints, HPlacement, Line, Plot, PlotPoints};
use sim_core::engine::config::CombustionKind;
use sim_core::fuel::FuelSystemKind;

use crate::layout::Pane;
use crate::input::Action;
use egui_phosphor::regular as ic;

use crate::theme::{accent, accent2, bg, good, line, muted, soft, strong, text, warn};
use crate::ui_kit::{dial, fig, icon_button, instrument, legend_chip, row, row_split, row_with, section};
use crate::view2d;
use render3d::scene::Look;
use crate::view3d::Eye;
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
    /// Vehicle speed, km/h, when the load is a vehicle.
    pub road_speed: Option<f64>,
}

/// Figures of an engine, from its configuration.
pub(crate) fn engine_sheet(ui: &mut egui::Ui, c: &sim_core::engine::EngineConfig) {
    let n = c.cylinders.len();
    let disp = c.kin.displacement() * n as f64 * 1e6;
    row(ui, None, t!("Cycle"), if c.two_stroke.is_some() { t!("two-stroke") } else { t!("four-stroke") }, None);
    row(ui, None, t!("Layout"), &crate::library::title(c), None);
    row(ui, None, t!("Displacement"), &format!("{disp:.0} cm³"), None);
    row(ui, None, t!("Bore"), &format!("{:.1} mm", c.kin.bore.si() * 1e3), None);
    row(ui, None, t!("Stroke"), &format!("{:.1} mm", c.kin.stroke.si() * 1e3), None);
    row(ui, None, t!("Compression ratio"), &format!("{:.1} : 1", c.kin.compression_ratio), None);
    let dist = if c.two_stroke.is_some() {
        t!("ports").to_string()
    } else {
        tf!("{} int. + {} exh. / cyl.", c.layout.intake_valves().count(), c.layout.exhaust_valves().count())
    };
    row(ui, None, t!("Valve gear"), &dist, None);
    let comb = match c.combustion {
        CombustionKind::Flame => tf!("spark ignition, {} plug(s)", c.layout.plugs.len()),
        CombustionKind::Wiebe => t!("spark ignition (Wiebe)").into(),
        CombustionKind::Motoring => t!("motored").into(),
        CombustionKind::Diesel => t!("diesel").into(),
    };
    row(ui, None, t!("Combustion"), &comb, None);
    let feed = match &c.fuel_system.kind {
        FuelSystemKind::Premixed => t!("premixed charge"),
        FuelSystemKind::PortInjection => t!("port injection"),
        FuelSystemKind::DirectInjection => t!("direct injection"),
        FuelSystemKind::Carburettor(_) => t!("carburettor"),
    };
    row(ui, None, t!("Fuel system"), feed, None);
    row(ui, None, t!("Fuel"), sim_core::params::fuel_name(&c.fuel), None);
    let turbos = c.ducts.as_ref().map(|d| d.turbos.len()).unwrap_or(0);
    row(ui, None, t!("Aspiration"), &if turbos > 0 { format!("{turbos} turbo(s)") } else { t!("natural").into() }, None);
    let air = matches!(c.cooling.cooling, sim_core::thermal::engine_walls::Cooling::Air(_));
    row(ui, None, t!("Cooling"), if air { t!("air") } else { t!("liquid") }, None);
    if c.rev_limit.is_finite() {
        row(ui, None, t!("Max speed"), &tf!("{:.0} rpm", c.rev_limit * RPM), None);
    }
}

/// Edges of the film over a wider view: what is outside does not show in the film.
fn film_frame(ui: &egui::Ui, view: egui::Rect, job: &render3d::cinema::RenderJob) {
    let w = view.height() * job.width.max(1) as f32 / job.height.max(1) as f32;
    // Both have the height of the image in common; in a narrower view the film goes on past the sides.
    if w >= view.width() - 2.0 {
        return;
    }
    let film = egui::Rect::from_center_size(view.center(), egui::vec2(w, view.height()));
    let p = ui.painter().with_clip_rect(view);
    for side in [egui::Rect::from_min_max(view.min, film.left_bottom()), egui::Rect::from_min_max(film.right_top(), view.max)] {
        p.rect_filled(side, 0.0, crate::theme::data::SHADE);
    }
    for x in [film.min.x, film.max.x] {
        p.vline(x, view.y_range(), egui::Stroke::new(1.0_f32, crate::theme::data::HANDLE_IDLE));
    }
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
            Pane::Load => self.pane_load(ui),
            Pane::Conditions => self.pane_conditions(ui),
            Pane::BenchSummary => self.pane_bench_summary(ui),
            Pane::RealTime => self.pane_realtime(ui),
            Pane::Cylinders => match &self.telemetry {
                Some(t) if t.snapshot.cylinders.len() > 1 => {
                    crate::tabs::cylinder_strip(ui, &t.snapshot)
                }
                Some(_) => {
                    ui.label(t!("Single-cylinder engine."));
                }
                None => wait(ui),
            },
            Pane::PV | Pane::PTheta | Pane::Flows | Pane::ChargeMotion => self.pane_cycle_plot(ui, pane),
            Pane::Bench => self.tab_bench(ui),
            Pane::Convergence => self.pane_convergence(ui),
            Pane::Thermal => self.gauges(ui),
            Pane::Mixer => self.pane_mixer(ui),
            Pane::Spectrum => self.spectrum.ui(ui),
            Pane::Library => self.pane_library(ui),
            Pane::LibraryPreview => self.pane_library_preview(ui),
            Pane::Blueprint => self.pane_blueprint(ui),
            Pane::Render3d => self.pane_render3d(ui),
            Pane::Cinema => self.pane_cinema(ui),
            Pane::Timeline => self.pane_timeline(ui),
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
            Pane::EcuMaps => self.pane_ecu_maps(ui),
            Pane::EcuHistory => self.pane_ecu_history(ui),
            Pane::EcuControl => self.pane_ecu_control(ui),
            Pane::EcuTools => self.pane_ecu_tools(ui),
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
        let sheet = ui.available_rect_before_wrap();
        let action = crate::blueprint::sheet(ui, &self.cfg, group, hl.as_ref().map(|(id, s)| crate::blueprint::Highlight { id, strength: *s }), self.started.elapsed().as_secs_f64(), cylinder);
        match action {
            Some(crate::blueprint::SheetAction::Touch(id)) => self.param_touch = Some((id, std::time::Instant::now())),
            Some(crate::blueprint::SheetAction::Ducts(cmd, all)) => self.duct_command(&cmd, all),
            Some(crate::blueprint::SheetAction::Wizard) => self.open_duct_wizard(),
            Some(crate::blueprint::SheetAction::Set { values, base }) => {
                self.param_touch = values.first().map(|v| (v.0.clone(), std::time::Instant::now()));
                let values = values.into_iter().flat_map(|(id, v)| self.same_on_all_cylinders(id).into_iter().map(move |i| (i, v))).collect();
                self.apply_params(values, base.map(|b| (*b).clone()));
            }
            None => {}
        }
        if group == "Conduits" {
            self.duct_overlay(ui, sheet);
        }
    }

    /// Changes the duct network from its drawing; nothing changes when it is refused.
    pub(crate) fn duct_command(&mut self, cmd: &crate::duct_edit::DuctCommand, all: bool) {
        let before = self.cfg.clone();
        let mut trial = self.cfg.clone();
        trial.throttle = self.throttle;
        match crate::duct_edit::apply(&mut trial, cmd, all) {
            Ok(note) => {
                self.cfg = trial;
                (self.settings_error, self.duct_note, self.rebuild_pending) = (None, note, true);
                self.history_cfg.break_gesture();
                self.history_cfg.record(before, &self.cfg, "ducts");
                self.history_cfg.break_gesture();
            }
            Err(e) => (self.settings_error, self.duct_note) = (Some(e), None),
        }
    }

    /// Undo, redo, « Apply » and the last message, over the drawing of the ducts.
    fn duct_overlay(&mut self, ui: &mut egui::Ui, sheet: egui::Rect) {
        let corner = egui::Rect::from_min_max(egui::pos2(sheet.max.x - 122.0, sheet.min.y + 12.0), egui::pos2(sheet.max.x - 12.0, sheet.min.y + 36.0));
        ui.scope_builder(egui::UiBuilder::new().max_rect(corner), |ui| {
            ui.horizontal(|ui| {
                self.history_buttons(ui);
                if ui.add_enabled(self.rebuild_pending, egui::Button::new(egui_phosphor::regular::ARROWS_CLOCKWISE)).on_hover_text(t!("Rebuilds the engine (cold start) for the settings marked ⟳.")).clicked() {
                    self.rebuild();
                }
            });
        });
        let message = self.settings_error.clone().map(|e| (e, crate::theme::bad())).or_else(|| self.duct_note.map(|n| (n.to_string(), crate::theme::accent())));
        if let Some((text, color)) = message {
            let line = egui::Rect::from_min_size(sheet.min + egui::vec2(14.0, 58.0), egui::vec2(sheet.width() - 28.0, 36.0));
            ui.scope_builder(egui::UiBuilder::new().max_rect(line), |ui| ui.add(egui::Label::new(egui::RichText::new(text).color(color)).wrap()));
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
                if crate::ui_kit::menu_entry(ui, p.label(), self.pref_page == p).clicked() {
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
                    PrefPage::Particles => self.pane_particles(ui),
                    PrefPage::General => self.pref_general(ui),
                    PrefPage::Controls => self.pane_controls(ui),
                    PrefPage::Colors => self.pref_colors(ui),
                }
            });
        });
    }

    /// General preferences: instruments display and sound.
    fn pref_general(&mut self, ui: &mut egui::Ui) {
        // In both languages, for who does not read the current one.
        section(ui, "Langue / Language");
        row_with(ui, Some(ic::TRANSLATE), t!("Interface language"), |ui| {
            for l in Lang::ALL {
                if ui.selectable_label(Lang::current() == l, l.name()).clicked() {
                    sim_core::lang::set(l);
                    self.prefs.language = crate::Language(l);
                    let _ = self.prefs.save();
                }
            }
        });
        ui.add_space(8.0);
        section(ui, t!("Display"));
        let mut analog = self.prefs.analog_tach;
        row_with(ui, Some(ic::GAUGE), t!("Needle tachometer"), |ui| {
            if ui.checkbox(&mut analog, "").on_hover_text(t!("Instruments: needle tachometer instead of digits")).changed() {
                self.prefs.analog_tach = analog;
                let _ = self.prefs.save();
            }
        });
        ui.add_space(8.0);
        section(ui, t!("Sound"));
        let mut muted = self.muted_all;
        row_with(ui, Some(ic::SPEAKER_SLASH), t!("Mute the sound"), |ui| {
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
        section(ui, t!("Themes"));
        ui.horizontal_wrapped(|ui| {
            for (name, set) in THEMES {
                if crate::ui_kit::theme_swatch(ui, pick(name), &set, c == set).clicked() {
                    c = set;
                }
            }
        });
        ui.add_space(10.0);
        section(ui, t!("Card layout"));
        ui.horizontal(|ui| {
            for (detached, label, tooltip) in [
                (false, t!("Joined"), t!("The cards touch, separated by a rule.")),
                (true, t!("Detached"), t!("Each card has its own frame, with a space around it.")),
            ] {
                if crate::ui_kit::text_button(ui, label, tooltip, self.prefs.detached_cards == detached).clicked() {
                    self.prefs.detached_cards = detached;
                    let _ = self.prefs.save();
                }
            }
        });
        ui.add_space(10.0);
        section(ui, t!("Colours"));
        // Defaults of the per-colour reset: the closest ready-made set (most colours in common).
        let base: Colors = THEMES.iter().map(|t| t.1).max_by_key(|t| t.0.iter().zip(&c.0).filter(|(a, b)| a == b).count()).unwrap_or_default();
        for slot in Slot::ALL {
            let i = slot as usize;
            row_with(ui, None, slot.label(), |ui| {
                ui.color_edit_button_srgb(&mut c.0[i]);
                let hex = format!("#{:02X}{:02X}{:02X}", c.0[i][0], c.0[i][1], c.0[i][2]);
                ui.label(RichText::new(hex).font(crate::theme::mono(12.0)).color(muted()));
                if c.0[i] != base.0[i] && ui.small_button(ic::ARROW_COUNTER_CLOCKWISE).on_hover_text(t!("Back to the colour of the theme")).clicked() {
                    c.0[i] = base.0[i];
                }
            });
        }
        ui.add_space(8.0);
        if ui.button(tf!("{}  Reset everything", ic::ARROW_COUNTER_CLOCKWISE)).clicked() {
            c = Colors::default();
        }
        ui.small(RichText::new(t!("The temperature, pressure and composition scales keep their colours: they stand for values.")).color(muted()));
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
        // Header: engine pictogram and name.
        ui.horizontal(|ui| {
            ui.label(RichText::new(ic::ENGINE).size(38.0).color(soft()));
            ui.add_space(6.0);
            ui.vertical(|ui| {
                ui.add_space(4.0);
                ui.add(egui::Label::new(RichText::new(crate::library::display_name(&self.cfg.name)).font(strong(15.5)).color(text())).wrap());
            });
        });
        ui.add_space(4.0);
        engine_sheet(ui, &self.cfg);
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
        // Every tool in one bar at the bottom; the drawing takes the rest.
        egui::Panel::bottom("view toolbar").frame(egui::Frame::NONE).show_separator_line(false).resizable(false).show(ui, |ui| self.view_toolbar(ui));
        let view_rect = ui.available_rect_before_wrap();
        // Photorealistic images are made in the rendering workspace only.
        let studio = self.workspace == crate::layout::Workspace::Cinema;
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
            let speed = self.time_speed();
            match self.view_kind {
                ViewKind::Scene3d => match (&mut self.view3d, &self.gpu) {
                    (Some(v), _) => {
                        // Shot preview: the camera follows the keys while playing.
                        if let Some((at, t0)) = self.cinema_play {
                            let t = t0 + at.elapsed().as_secs_f32();
                            let end = self.prefs.shot.duration();
                            self.cinema_t = t.min(end);
                            let film = self.prefs.shot.camera_at(self.cinema_t);
                            // From outside, the camera is seen moving.
                            if studio && v.eye() == Eye::Free {
                                if let Some(c) = film {
                                    v.set_film_camera(c, &mut self.prefs.view3d);
                                }
                            } else {
                                v.override_camera = film;
                            }
                            v.override_cut = self.prefs.shot.cut_at(self.cinema_t);
                            if t >= end {
                                self.cinema_play = self.timeline.looped.then(|| (std::time::Instant::now(), 0.0));
                                // The view stays on the last image instead of jumping back.
                                if let (None, Some(c)) = (self.cinema_play, v.override_camera) {
                                    v.set_film_camera(c, &mut self.prefs.view3d);
                                }
                            }
                            ui.ctx().request_repaint();
                        }
                        v.speed = speed;
                        v.show(ui, &self.prefs.view3d, geom, snap, opts.color_by, opts.wall_temperatures, studio);
                        if studio {
                            v.show_rig(ui, view_rect, &mut self.prefs.view3d, &self.prefs.shot, self.cinema_play.is_some());
                            if v.eye() == Eye::Camera {
                                film_frame(ui, view_rect, &self.prefs.shot.job);
                            }
                        }
                        let released = !ui.input(|i| i.pointer.primary_down());
                        if let Some((k, l)) = v.lights.edited.take() {
                            if let Some(old) = self.prefs.view3d.lights.get_mut(k) {
                                *old = l;
                            }
                            self.prefs_dragged = true;
                        }
                        if released && std::mem::take(&mut self.prefs_dragged) {
                            let _ = self.prefs.save();
                        }
                        if let Some(x) = v.dragged_cut.take() {
                            self.prefs.view3d.cut.offset = x;
                            if released {
                                let _ = self.prefs.save();
                            }
                        }
                    }
                    (None, Some(rs)) => {
                        let mut v = crate::view3d::View3d::new(rs, self.render_gpu.clone());
                        v.show(ui, &self.prefs.view3d, geom, snap, opts.color_by, opts.wall_temperatures, studio);
                        self.view3d = Some(v);
                    }
                    (None, None) => {
                        ui.centered_and_justified(|ui| ui.colored_label(muted(), t!("3D view unavailable: no wgpu renderer.")));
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
        if studio && self.view_kind == ViewKind::Scene3d {
            self.eye_bar(ui, view_rect);
        }
        let room = view_rect.width() > 440.0;
        if room && !matches!(self.view_kind, ViewKind::All | ViewKind::Ducts) {
            let c = &self.cfg;
            let n = c.cylinders.len();
            let valves = if c.two_stroke.is_some() { 0 } else { c.layout.valves.len() * n };
            let info = tf!("Cylinders      {n}\nValves         {valves}\nDisplacement   {:.2} L",
                c.kin.displacement() * n as f64 * 1e3
            );
            ui.painter().text(egui::pos2(view_rect.max.x - 120.0, view_rect.min.y + 10.0), egui::Align2::LEFT_TOP, info, crate::theme::font(12.5), crate::theme::data::VIEW_FIGURES);
        }
        self.view_legends(ui, view_rect);
    }

    /// Buttons over the 3D view of the rendering workspace: through the camera or from outside, its lens, and
    /// what to do with a camera moved by hand.
    fn eye_bar(&mut self, ui: &mut egui::Ui, view: egui::Rect) {
        let moved = self.camera_moved();
        let playing = self.cinema_play.is_some();
        let on_key = self.key_at_cursor().is_some();
        let Some(v) = &mut self.view3d else { return };
        let p = &mut self.prefs.view3d;
        let (mut record, mut back) = (false, false);
        let bar = egui::Rect::from_min_size(view.min + egui::vec2(8.0, 8.0), egui::vec2((view.width() - 16.0).max(40.0), 34.0));
        ui.scope_builder(egui::UiBuilder::new().max_rect(bar), |ui| {
            // A ground under the buttons, whatever the view shows there.
            let ground = ui.painter().add(egui::Shape::Noop);
            let used = ui.horizontal(|ui| {
                ui.spacing_mut().item_spacing.x = 4.0;
                for (eye, label, tip) in [
                    (Eye::Camera, t!("Camera"), t!("Look through the camera of the film: the mouse moves the camera")),
                    (Eye::Free, t!("Free (view)"), t!("Look from outside: the camera shows in the scene, with its path and handles")),
                ] {
                    if crate::ui_kit::text_button(ui, label, tip, v.eye() == eye).clicked() {
                        v.look_from(eye, p);
                    }
                }
                ui.add_space(6.0);
                // While playing, the lens is that of the shot.
                let mut lens = if playing { self.prefs.shot.camera_at(self.cinema_t).map_or(p.focal_mm, |c| c.focal_mm) } else { p.focal_mm };
                let field = crate::ui_kit::slider(&mut lens, crate::camera_rig::LENSES).logarithmic(true).max_decimals(0).suffix(" mm");
                if ui.add_enabled(!playing, field).on_hover_text(t!("Focal length of the camera")).changed() {
                    p.focal_mm = lens;
                    self.prefs_dragged = true;
                }
                if v.eye() == Eye::Free && !playing && icon_button(ui, ic::CAMERA_ROTATE, t!("Bring the camera here: it takes the place of this view"), false).clicked() {
                    let here = render3d::Camera { focal_mm: p.focal_mm, f_number: p.f_number, ..v.orbit_camera(p) };
                    v.set_film_camera(here, p);
                }
                if moved {
                    ui.add_space(6.0);
                    record = icon_button(ui, ic::DIAMOND, if on_key { t!("Camera moved: update the keyframe under the cursor") } else { t!("Camera moved: add a keyframe at the cursor") }, true).clicked();
                    back = icon_button(ui, ic::ARROW_COUNTER_CLOCKWISE, t!("Camera moved: put it back where the shot has it"), false).clicked();
                }
            });
            ui.painter().set(ground, egui::Shape::rect_filled(used.response.rect.expand(4.0), 20.0, crate::theme::data::SHADE_STRONG));
        });
        if record {
            self.key_the_view();
            self.prefs_dragged = true;
        }
        if back {
            self.cinema_goto(self.cinema_t);
        }
    }

    /// Scales of the false colours shown on the engine view.
    fn view_legends(&self, ui: &egui::Ui, rect: egui::Rect) {
        let painter = ui.painter().with_clip_rect(rect);
        let walls = self.view.wall_temperatures;
        match self.view_kind {
            // Top left: the status texts of the renderers are at the bottom.
            ViewKind::Scene3d if self.prefs.view3d.look == Look::Data => {
                // Below the buttons of the rendering workspace.
                let top = if self.workspace == crate::layout::Workspace::Cinema { 54.0 } else { 14.0 };
                let at = rect.left_top() + egui::vec2(10.0, top);
                view2d::colour_legend(&painter, at, self.view.color_by);
                if walls {
                    view2d::wall_legend(&painter, at + egui::vec2(0.0, 18.0));
                }
            }
            // The duct view draws the scale of the gas itself.
            ViewKind::Cross | ViewKind::Ducts if walls => view2d::wall_legend(&painter, egui::pos2(rect.max.x - 330.0, rect.min.y + 14.0)),
            _ => {}
        }
    }

    /// Selected keyframe, shot files and offline rendering. The shot itself is on the timeline.
    fn pane_cinema(&mut self, ui: &mut egui::Ui) {
        let before = self.prefs.shot.clone();
        section(ui, t!("Shot"));
        ui.horizontal_wrapped(|ui| {
            if ui.button(tf!("{} Open…", ic::FOLDER_OPEN)).clicked()
                && let Some(f) = rfd::FileDialog::new().add_filter(t!("PistonForge shot"), &["json"]).pick_file()
            {
                match std::fs::read_to_string(&f).map_err(|e| e.to_string()).and_then(|t| serde_json::from_str(&t).map_err(|e| e.to_string())) {
                    Ok(shot) => {
                        self.prefs.shot = shot;
                        (self.cinema_key, self.cinema_play, self.cinema_t) = (None, None, 0.0);
                    }
                    Err(e) => self.cinema_msg = Some(format!("{}: {e}", f.display())),
                }
            }
            if ui.button(tf!("{} Save…", ic::FLOPPY_DISK)).clicked()
                && let Some(f) = rfd::FileDialog::new().add_filter(t!("PistonForge shot"), &["json"]).set_file_name(t!("shot.json")).save_file()
                && let Err(e) = serde_json::to_string_pretty(&self.prefs.shot).map_err(|e| e.to_string()).and_then(|t| std::fs::write(&f, t).map_err(|e| e.to_string()))
            {
                self.cinema_msg = Some(e);
            }
        });
        let dur = self.prefs.shot.duration();
        match self.cinema_key.filter(|&i| i < self.prefs.shot.keys.len()) {
            Some(i) => self.key_settings(ui, i),
            None => {
                ui.label(RichText::new(t!("Select a keyframe on the timeline, under the 3D view, to change its settings.")).color(muted()));
            }
        }

        section(ui, t!("Film rendering"));
        {
            let job = &mut self.prefs.shot.job;
            row_split(ui, Some(ic::FRAME_CORNERS), t!("Format"), 0.36, |ui| {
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
            row_split(ui, Some(ic::CLOCK), t!("Time rate"), 0.36, |ui| {
                ui.add(crate::ui_kit::slider(&mut job.speed, 0.001..=1.0).logarithmic(true).custom_formatter(|v, _| if (v - 1.0).abs() < 1e-6 { t!("real time").into() } else { tf!("slow motion ×{:.3}", v) }))
                    .on_hover_text(t!("Simulated seconds per second of film. Slow motion is silent: slowing the sound down would be pitch-shifting."));
            });
            row_split(ui, Some(ic::APERTURE), t!("Shutter"), 0.36, |ui| {
                ui.add(crate::ui_kit::slider(&mut job.shutter_deg, 0.0..=360.0).suffix("°")).on_hover_text(t!("180°: exposure of half an image period"));
                ui.add(crate::ui_kit::num_field(&mut job.motion_samples).range(1..=16).suffix(t!(" poses"))).on_hover_text(t!("Poses of the simulation inside the shutter interval (motion blur)"));
            });
            row_split(ui, Some(ic::SPARKLE), t!("Quality"), 0.36, |ui| {
                ui.spacing_mut().slider_width = 60.0;
                ui.add(crate::ui_kit::slider(&mut job.spp, 0..=4096).logarithmic(true).custom_formatter(|v, _| if v < 0.5 { t!("real time (fast)").into() } else { tf!("{v:.0} samples/pixel") }));
                ui.add(crate::ui_kit::num_field(&mut job.bounces).range(1..=16).suffix(t!(" bounces")));
            });
            row_with(ui, Some(ic::FOLDER_OPEN), t!("Folder"), |ui| {
                let shown = if job.folder.is_empty() { t!("(temporary folder)").to_string() } else { job.folder.clone() };
                ui.label(egui::RichText::new(shown).small());
                if ui.button(t!("Choose…")).clicked()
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
            tf!("{frames} images, {dur:.1} s of film, {:.2} s simulated. Sound: {}.",
                dur * job.speed,
                if job.has_sound() { t!("yes, from the same simulation") } else { t!("none (slow motion)") }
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
                ui.add(egui::ProgressBar::new(frac).text(format!("{} / {} · {}{}", p.frame, p.frames, p.stage, eta.map(|e| tf!(" · {e:.0} s left")).unwrap_or_default())));
                if ui.button(tf!("{} Cancel", ic::STOP)).clicked() {
                    task.cancel();
                }
                ui.ctx().request_repaint_after(std::time::Duration::from_millis(200));
            }
        } else {
            let can = self.prefs.shot.keys.len() >= 2 && self.view3d.is_some() && self.host.is_some();
            if ui
                .add_enabled(can, egui::Button::new(RichText::new(tf!("{} Start rendering", ic::FILM_STRIP)).color(crate::theme::bg())).fill(text()))
                .on_hover_text(t!("Renders the shot image by image from a copy of the engine in its current state; MP4 if ffmpeg is installed"))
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

    /// Settings of the keyframe `i`.
    fn key_settings(&mut self, ui: &mut egui::Ui, i: usize) {
        let centre = self.view3d.as_ref().and_then(|v| v.stage()).map(|s| s.centre);
        section(ui, &tf!("Keyframe {}", i + 1));
        let k = &mut self.prefs.shot.keys[i];
        let old = k.camera;
        let c = &mut k.camera;
        row_split(ui, Some(ic::CAMERA), t!("Focal length"), 0.36, |ui| {
            ui.add(crate::ui_kit::slider(&mut c.focal_mm, 14.0..=200.0).logarithmic(true).max_decimals(0).suffix(" mm"));
        });
        row_split(ui, Some(ic::APERTURE), t!("Aperture"), 0.36, |ui| {
            ui.add(crate::ui_kit::num_field(&mut c.f_number).range(0.0..=32.0).speed(0.1).prefix("f/")).on_hover_text(t!("0: no depth-of-field blur"));
        });
        for (icon, label, v) in [(ic::ARROWS_OUT_CARDINAL, t!("Position"), &mut c.position), (ic::CROSSHAIR, t!("Target"), &mut c.target)] {
            row_split(ui, Some(icon), label, 0.36, |ui| {
                for (x, tip) in [(&mut v.x, t!("Along the crankshaft")), (&mut v.y, t!("Sideways")), (&mut v.z, t!("Up"))] {
                    let mut cm = *x * 100.0;
                    if ui.add(crate::ui_kit::num_field(&mut cm).range(-5000.0..=5000.0).speed(0.5).max_decimals(1).suffix(" cm")).on_hover_text(tip).changed() {
                        *x = cm / 100.0;
                    }
                }
            });
        }
        if let Some(p) = centre
            && ui.button(tf!("{} Aim at the centre of the engine", ic::CROSSHAIR)).clicked()
        {
            c.target = p;
        }
        let changed = *c != old;
        row_split(ui, Some(ic::GAUGE), t!("Throttle"), 0.36, |ui| {
            let mut pct = k.throttle * 100.0;
            if ui.add(crate::ui_kit::slider(&mut pct, 0.0..=100.0).max_decimals(0).suffix(" %")).on_hover_text(t!("Opening commanded to the engine in the film")).changed() {
                k.throttle = pct / 100.0;
            }
        });
        // The view shows the keyframe being changed.
        if changed {
            let at = self.prefs.shot.film_time(self.prefs.shot.keys[i].t);
            self.cinema_goto(at);
        }
    }

    /// Starts the offline render of the shot from a copy of the live engine.
    fn start_film(&mut self) {
        let (Some(h), Some(v)) = (&mut self.host, &self.view3d) else { return };
        let model = match h.runtime.clone_model().map_err(|e| e.to_string()).and_then(|rx| rx.recv_timeout(std::time::Duration::from_secs(3)).map_err(|e| e.to_string())) {
            Ok(m) => m,
            Err(e) => {
                self.cinema_msg = Some(tf!("The engine cannot be copied: {e}"));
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
            (ic::GAUGE, t!("Speed"), fig(rpm, 5, 0), t!("rpm").into(), None),
            (ic::LIGHTNING, t!("Power"), fmt(last.map(|r| r.power / 1e3), 1), "kW".into(), None),
            (ic::SPEEDOMETER, t!("Torque"), fmt(last.map(|r| r.torque), 1), "N·m".into(), None),
            (ic::DROP, t!("Oil temp."), format!("{to:.0}"), "°C".into(), Some((to / 150.0) as f32)),
            (ic::THERMOMETER, if s.coolant.is_some() { t!("Coolant temp.") } else { t!("Head temp.") }, format!("{tc:.0}"), "°C".into(), Some((tc / 120.0) as f32)),
            (ic::GAS_PUMP, t!("Inst. fuel use"), fmt(lph, 1), "L/h".into(), None),
        ];
        if let Some(b) = s.ecu.as_ref().filter(|_| sim_core::ecu::has_injection(&self.cfg)).and_then(|e| e.banks.first()) {
            items.push((ic::WAVEFORM, "Lambda", if b.lambda > 3.0 { "—".into() } else { format!("{:.2}", b.lambda) }, tf!("target {:.2}", b.target), None));
        }
        // Boost above ambient at the compressor outlet; the bar is full at 1.3 × the pressure that
        // opens the wastegate fully when the engine has one.
        let target = self.wastegate_open();
        let many = s.turbos.len() > 1;
        for (k, (w_t, pr, _, _)) in s.turbos.iter().enumerate() {
            let p = self.boost.get(k).copied().unwrap_or(f64::NAN);
            let v = if p.is_finite() { format!("{:+.2}", p / 1e5) } else { "—".into() };
            let level = target.filter(|_| p.is_finite()).map(|t| (p / (1.3 * t)).max(0.0) as f32);
            items.push((ic::ARROWS_IN_LINE_VERTICAL, [t!("Boost"), t!("Boost 2"), t!("Boost 3"), t!("Boost 4")][if many { k.min(3) } else { 0 }], v, "bar".into(), level));
            if k == 0 {
                items.push((ic::FAN, "Turbo", format!("{:.0}k", w_t * RPM / 1000.0), tf!("rpm · Π {pr:.2}"), None));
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
                    let Some((k, (_, label, value, unit, level))) = it.next() else { break };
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
                                        dial(ui, size, rpm, 0.0, max, Some(lim), t!("rpm × 1000"), &format!("{rpm:.0}"), 1000.0);
                                    });
                                } else {
                                    instrument(ui, label, &value, &unit, level, w);
                                }
                            })
                            .response
                            .rect;
                        let resp = ui.interact(block, ui.scope_id().with("tach_block"), egui::Sense::click());
                        if resp.on_hover_text(t!("Click: needle or digital tachometer")).on_hover_cursor(egui::CursorIcon::PointingHand).clicked() {
                            toggle = true;
                        }
                    } else {
                        instrument(ui, label, &value, &unit, level, w);
                    }
                }
            });
            ui.add_space(4.0);
        }
        if toggle {
            self.prefs.analog_tach = !self.prefs.analog_tach;
            let _ = self.prefs.save();
        }
        ui.small(RichText::new(t!("Power, torque and fuel use: averages of the last simulated cycle.")).color(muted()));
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
                t!("rpm × 1000"),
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
                    t!("manifold (bar abs)"),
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
                    t!("coolant (°C)")
                } else {
                    t!("head (°C)")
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
                    t!("turbo rpm × 1000"),
                    &format!("{:.0}k", w_t * RPM / 1000.0),
                    1000.0,
                );
            }
        });
    }

    fn pane_conditions(&mut self, ui: &mut egui::Ui) {
        let mut change = None;
        row_with(ui, Some(ic::THERMOMETER_SIMPLE), t!("Air temp."), |ui| {
            let mut t = self.cfg.ambient_temperature - K_ABS;
            if ui.add(crate::ui_kit::num_field(&mut t).range(-40.0..=50.0).speed(0.5).suffix(" °C")).changed() {
                change = Some(t + K_ABS);
            }
        });
        if let Some(c) = self.telemetry.as_ref().and_then(|t| t.snapshot.coolant) {
            row(ui, Some(ic::THERMOMETER_HOT), t!("Coolant temp."), &format!("{:.0} °C", c - K_ABS), None);
        }
        row(ui, Some(ic::CLOUD), t!("Air pressure"), &format!("{:.0} hPa", self.cfg.ambient_pressure / 100.0), None);
        let warm = self.cfg.thermal_start == sim_core::engine::config::ThermalStart::Warm;
        row(ui, Some(if warm { ic::FIRE } else { ic::SNOWFLAKE }), t!("Initial state"), if warm { t!("warm (settled temperatures)") } else { t!("cold") }, None);
        row(ui, Some(ic::CPU), t!("Internal rate"), &format!("{:.0} kHz", self.cfg.rate_multiplier * 48.0), None);
        row(ui, Some(ic::DROP_HALF), t!("Humidity"), t!("not modelled"), None);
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
                ui.label(RichText::new(t!("No dyno point.")).color(muted()));
                if ui.button(tf!("{}  Go to the power dyno", ic::FLASK)).clicked() {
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
                    ui.label(RichText::new(tf!("{r:.0} rpm")).size(11.5).color(muted()));
                }
            });
        };
        if let Some((p, r)) = best(&|p| p.result.power) {
            line(ui, t!("Max power"), format!("{:.1} kW", p / 1e3), Some(r));
            line(ui, t!("Specific power"), format!("{:.1} kW/L", p / 1e3 / disp), None);
        }
        if let Some((t, r)) = best(&|p| p.result.torque) {
            line(ui, t!("Max torque"), format!("{t:.1} N·m"), Some(r));
        }
        if let Some((b, r)) = best(&|p| -p.result.bsfc) {
            line(ui, t!("Min specific fuel use"), format!("{:.0} g/kWh", -b), Some(r));
        }
        if let Some((e, r)) = best(&|p| p.result.brake_efficiency) {
            line(ui, t!("Max brake efficiency"), format!("{:.1} %", e * 100.0), Some(r));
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
        let link = ui.scope_id().with("bench_rpm_axis");
        let one = |c: Color32, name: &'static str, v: Vec<[f64; 2]>| Line::new(name, PlotPoints::from(v)).color(c).width(2.0_f32);
        Plot::new("curves").grid_color(crate::theme::edge())
            .height(h * 0.6)
            .link_axis(link, [true, false])
            .show_axes([false, true])
            .custom_y_axes(vec![
                AxisHints::new_y().min_thickness(Y_AXIS_W),
                AxisHints::new_y().min_thickness(Y_AXIS_W).placement(HPlacement::Right).formatter(move |m, _| format!("{:.0}", m.value / k)),
            ])
            .show(ui, |pl| {
                pl.line(one(accent(), t!("Power (kW)"), power));
                pl.line(one(accent2(), t!("Torque (N·m)"), torque));
            });
        Plot::new("bsfc").grid_color(crate::theme::edge())
            .height(h * 0.4 - 2.0)
            .link_axis(link, [true, false])
            .custom_y_axes(vec![AxisHints::new_y().min_thickness(Y_AXIS_W), AxisHints::new_y().min_thickness(Y_AXIS_W).placement(HPlacement::Right).formatter(|_, _| String::new())])
            .show(ui, |pl| pl.line(one(good(), t!("Specific fuel use (g/kWh)"), bsfc)));
    }

    fn pane_realtime(&mut self, ui: &mut egui::Ui) {
        if self.history.is_empty() {
            return wait(ui);
        }
        let t_end = self.history.back().map(|h| h.t).unwrap_or(0.0);
        let series: [Series; 6] = [
            (t!("Speed (×100 rpm)"), accent(), |h| h.rpm / 100.0),
            (t!("Power (kW)"), accent2(), |h| h.power),
            (t!("Torque (N·m)"), crate::theme::data::SERIES_VIOLET, |h| h.torque),
            (t!("Coolant temp. (°C)"), warn(), |h| h.coolant),
            (t!("Oil temp. (°C)"), good(), |h| h.oil),
            (t!("Speed (km/h)"), crate::theme::soft(), |h| h.road_speed.unwrap_or(f64::NAN)),
        ];
        // The vehicle speed is listed only while there is one.
        let shown = if self.history.iter().any(|h| h.road_speed.is_some()) { 6 } else { 5 };
        let legend_w = 170.0;
        let plot_w = (ui.available_width() - legend_w - 8.0).max(100.0);
        let h = ui.available_height();
        ui.horizontal(|ui| {
            ui.allocate_ui(egui::vec2(plot_w, h), |ui| {
                Plot::new("realtime").grid_color(crate::theme::edge()).x_axis_label(t!("Time (s)")).y_axis_min_width(Y_AXIS_W).show(ui, |pl| {
                    for (k, (name, col, f)) in series[..shown].iter().enumerate() {
                        if self.rt_series[k] {
                            let pts: Vec<[f64; 2]> = self.history.iter().map(|s| [s.t - t_end, f(s)]).collect();
                            pl.line(Line::new(*name, PlotPoints::from(pts)).color(*col).width(1.8_f32));
                        }
                    }
                });
            });
            ui.vertical(|ui| {
                ui.spacing_mut().item_spacing.y = 2.0;
                for (k, (name, col, _)) in series[..shown].iter().enumerate() {
                    ui.horizontal(|ui| {
                        let on = self.rt_series[k];
                        let (r, resp) = ui.allocate_exact_size(egui::vec2(14.0, 14.0), egui::Sense::click());
                        if on {
                            ui.painter().rect_filled(r, 3.0, *col);
                            ui.painter().text(r.center(), egui::Align2::CENTER_CENTER, ic::CHECK, crate::theme::font(11.0), bg());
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
            Pane::ChargeMotion if !self.cfg.charge_motion.enabled => {
                ui.label(t!("Model off: Configuration, Geometry, Turbulence."));
            }
            Pane::ChargeMotion => plots::charge_motion(ui, trace),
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
            ui.label(t!("Speed"));
            ui.add(crate::ui_kit::num_field(&mut self.conv_rpm).range(500.0..=20000.0).speed(50.0).suffix(t!(" rpm")));
            if running {
                ui.spinner();
                if ui.button(t!("Cancel")).clicked() {
                    if let Some(j) = &self.conv {
                        j.cancel();
                    }
                }
            } else if ui.button(t!("Start")).on_hover_text(t!("Three resolution levels, observed order, Richardson extrapolation and GCI index.")).clicked() {
                self.conv = Some(crate::bench::ConvergenceJob::start(self.cfg.clone(), self.conv_rpm));
            }
        });
        match self.conv.as_ref().and_then(|j| j.result.as_ref()) {
            Some(Ok(s)) => crate::bench::convergence_table(ui, s),
            Some(Err(e)) => {
                ui.colored_label(crate::theme::bad(), e);
            }
            None => {}
        }
    }

    fn pane_mixer(&mut self, ui: &mut egui::Ui) {
        self.tab_sound_tracks(ui);
    }

    fn pane_controls(&mut self, ui: &mut egui::Ui) {
        let pad = self.input.pad_name.clone();
        ui.label(match &pad {
            Some(n) => RichText::new(tf!("Gamepad: {n}")).color(good()),
            None => RichText::new(t!("No gamepad detected")).color(muted()),
        });
        ui.add_space(4.0);
        let capture = self.input.capture;
        egui::Grid::new("bindings")
            .num_columns(3)
            .striped(true)
            .spacing([12.0, 5.0])
            .show(ui, |ui| {
                ui.label(RichText::new(t!("Action")).strong());
                ui.label(RichText::new(t!("Keyboard")).strong());
                ui.label(RichText::new(t!("Gamepad")).strong());
                ui.end_row();
                for a in Action::ALL {
                    ui.label(a.label());
                    let key = self.input.bindings.keys.get(&a).map_or_else(|| "—".into(), |k| key_label(k));
                    let waiting = capture == Some((a, false));
                    if ui
                        .button(if waiting {
                            t!("press a key…").into()
                        } else {
                            key
                        })
                        .clicked()
                    {
                        self.input.capture = Some((a, false));
                    }
                    let btn = self.input.bindings.pad.get(&a).map_or_else(|| "—".into(), |b| pad_button_label(b));
                    let waiting = capture == Some((a, true));
                    if ui
                        .button(if waiting {
                            t!("press a button…").into()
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
        section(ui, t!("Throttle"));
        let b = &mut self.input.bindings;
        ui.add(
            crate::ui_kit::slider(&mut b.rise_per_s, 0.1..=10.0)
                .logarithmic(true)
                .text(t!("opening (/s)")),
        );
        ui.add(
            crate::ui_kit::slider(&mut b.fall_per_s, 0.1..=10.0)
                .logarithmic(true)
                .text(t!("closing (/s)")),
        );
        ui.checkbox(
            &mut b.auto_return,
            t!("returns by itself when no key is pressed"),
        );
        section(ui, t!("Gamepad trigger"));
        egui::ComboBox::from_label(t!("axis"))
            .selected_text(pad_axis_label(&b.pad_axis))
            .show_ui(ui, |ui| {
                for ax in ["RightZ", "LeftZ", "RightStickY", "LeftStickY"] {
                    ui.selectable_value(&mut b.pad_axis, ax.to_string(), pad_axis_label(ax));
                }
            });
        if pad.is_some() {
            let raw = self.input.pad_raw;
            ui.add(
                egui::ProgressBar::new(raw.clamp(0.0, 1.0) as f32)
                    .desired_width(200.0)
                    .text(tf!("position read: {} %", fig(raw * 100.0, 3, 0))),
            );
        }
        ui.add(crate::ui_kit::slider(&mut b.dead_zone, 0.0..=0.4).text(t!("dead zone")));
        ui.add(crate::ui_kit::slider(&mut b.curve, 0.3..=4.0).text(t!("curve (exponent)")));
        ui.horizontal(|ui| {
            if ui.button(t!("Save the profile")).clicked() {
                self.banner = self
                    .input
                    .bindings
                    .save()
                    .err()
                    .map(|e| tf!("Profile not saved: {e}"));
            }
            if ui.button(t!("Default values")).clicked() {
                self.input.bindings = crate::input::Bindings::default();
            }
        });
        let _ = PAD_HINT;
    }
}

/// Label of a gamepad button (gilrs button name).
fn pad_button_label(button: &str) -> String {
    match button {
        "South" => t!("bottom button"),
        "East" => t!("right button"),
        "North" => t!("top button"),
        "West" => t!("left button"),
        "LeftTrigger" => t!("left bumper"),
        "RightTrigger" => t!("right bumper"),
        "Start" => "Start",
        "Select" => "Select",
        "DPadUp" => t!("D-pad up"),
        "DPadDown" => t!("D-pad down"),
        other => other,
    }
    .to_owned()
}

/// Label of a keyboard key (egui key name).
fn key_label(key: &str) -> String {
    match key {
        "ArrowUp" => t!("Up arrow"),
        "ArrowDown" => t!("Down arrow"),
        "ArrowLeft" => t!("Left arrow"),
        "ArrowRight" => t!("Right arrow"),
        "Space" => t!("Space"),
        "Period" => t!("Period"),
        "Home" => t!("Home key"),
        "PageUp" => t!("Page up"),
        "PageDown" => t!("Page down"),
        other => other,
    }
    .to_owned()
}

/// Label of a throttle axis (gilrs axis name).
fn pad_axis_label(axis: &str) -> &'static str {
    match axis {
        "LeftZ" => t!("left trigger"),
        "LeftStickY" => t!("left stick (up)"),
        "RightStickY" => t!("right stick (up)"),
        _ => t!("right trigger"),
    }
}

/// Hint for the gamepad buttons accepted by the binding screen.
const PAD_HINT: &[&str] = &crate::input::PAD_BUTTONS;

fn wait(ui: &mut egui::Ui) {
    ui.label(RichText::new(t!("Waiting for the simulation…")).color(muted()));
}
