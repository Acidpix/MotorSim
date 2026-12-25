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
use crate::ui_kit::{dial, fig, icon_button, instrument, legend_chip, row, row_with, section, text_button};
use crate::view2d::{self, ColorBy};
use crate::view3d::Renderer;
use render3d::scene::{CutSide, Look, Section};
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
                    ui.label(t!("Moteur monocylindre.", "Single-cylinder engine."));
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
        // In both languages, for who does not read the current one.
        section(ui, "Langue / Language");
        row_with(ui, Some(ic::TRANSLATE), t!("Langue de l'interface", "Interface language"), |ui| {
            for l in Lang::ALL {
                if ui.selectable_label(Lang::current() == l, l.name()).clicked() {
                    sim_core::lang::set(l);
                    self.prefs.language = crate::Language(l);
                    let _ = self.prefs.save();
                }
            }
        });
        ui.add_space(8.0);
        section(ui, t!("Affichage", "Display"));
        let mut analog = self.prefs.analog_tach;
        row_with(ui, Some(ic::GAUGE), t!("Compte-tours à aiguille", "Needle tachometer"), |ui| {
            if ui.checkbox(&mut analog, "").on_hover_text(t!("Instruments : compte-tours à aiguille au lieu des chiffres", "Instruments: needle tachometer instead of digits")).changed() {
                self.prefs.analog_tach = analog;
                let _ = self.prefs.save();
            }
        });
        ui.add_space(8.0);
        section(ui, t!("Son", "Sound"));
        let mut muted = self.muted_all;
        row_with(ui, Some(ic::SPEAKER_SLASH), t!("Couper le son", "Mute the sound"), |ui| {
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
        section(ui, t!("Thèmes", "Themes"));
        ui.horizontal_wrapped(|ui| {
            for (name, set) in THEMES {
                if crate::ui_kit::theme_swatch(ui, pick(name), &set, c == set).clicked() {
                    c = set;
                }
            }
        });
        ui.add_space(10.0);
        section(ui, t!("Couleurs", "Colours"));
        // Defaults of the per-colour reset: the closest ready-made set (most colours in common).
        let base: Colors = THEMES.iter().map(|t| t.1).max_by_key(|t| t.0.iter().zip(&c.0).filter(|(a, b)| a == b).count()).unwrap_or_default();
        for slot in Slot::ALL {
            let i = slot as usize;
            row_with(ui, None, slot.label(), |ui| {
                ui.color_edit_button_srgb(&mut c.0[i]);
                let hex = format!("#{:02X}{:02X}{:02X}", c.0[i][0], c.0[i][1], c.0[i][2]);
                ui.label(RichText::new(hex).font(egui::FontId::monospace(12.0)).color(muted()));
                if c.0[i] != base.0[i] && ui.small_button(ic::ARROW_COUNTER_CLOCKWISE).on_hover_text(t!("Reprendre la couleur du thème", "Back to the colour of the theme")).clicked() {
                    c.0[i] = base.0[i];
                }
            });
        }
        ui.add_space(8.0);
        if ui.button(tf!("{}  Tout remettre par défaut", "{}  Reset everything", ic::ARROW_COUNTER_CLOCKWISE)).clicked() {
            c = Colors::default();
        }
        ui.small(RichText::new(t!("Les échelles de température, de pression et de composition gardent leurs couleurs : elles représentent des valeurs.", "The temperature, pressure and composition scales keep their colours: they stand for values.")).color(muted()));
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
            sim_core::engine::config::Arrangement::Inline => tf!("{n} en ligne", "Inline {n}"),
            sim_core::engine::config::Arrangement::V { bank_angle } => format!("V{n} ({:.0}°)", bank_angle.to_degrees()),
            sim_core::engine::config::Arrangement::Flat => tf!("{n} à plat", "Flat {n}"),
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
        row(ui, None, "Cycle", if c.two_stroke.is_some() { t!("deux temps", "two-stroke") } else { t!("quatre temps", "four-stroke") }, None);
        row(ui, None, t!("Architecture", "Layout"), &arr, None);
        row(ui, None, t!("Cylindrée", "Displacement"), &format!("{disp:.0} cm³"), None);
        row(ui, None, t!("Alésage", "Bore"), &format!("{:.1} mm", c.kin.bore.si() * 1e3), None);
        row(ui, None, t!("Course", "Stroke"), &format!("{:.1} mm", c.kin.stroke.si() * 1e3), None);
        row(ui, None, t!("Rapport volumétrique", "Compression ratio"), &format!("{:.1} : 1", c.kin.compression_ratio), None);
        let dist = if c.two_stroke.is_some() {
            t!("lumières", "ports").to_string()
        } else {
            tf!("{} adm. + {} éch. / cyl.", "{} int. + {} exh. / cyl.", c.layout.intake_valves().count(), c.layout.exhaust_valves().count())
        };
        row(ui, None, t!("Distribution", "Valve gear"), &dist, None);
        let comb = match c.combustion {
            CombustionKind::Flame => tf!("allumage commandé, {} bougie(s)", "spark ignition, {} plug(s)", c.layout.plugs.len()),
            CombustionKind::Wiebe => t!("allumage commandé (Wiebe)", "spark ignition (Wiebe)").into(),
            CombustionKind::Motoring => t!("entraîné", "motored").into(),
            CombustionKind::Diesel => "diesel".into(),
        };
        row(ui, None, "Combustion", &comb, None);
        let feed = match &c.fuel_system.kind {
            FuelSystemKind::Premixed => t!("mélange préparé", "premixed charge"),
            FuelSystemKind::PortInjection => t!("injection indirecte", "port injection"),
            FuelSystemKind::DirectInjection => t!("injection directe", "direct injection"),
            FuelSystemKind::Carburettor(_) => t!("carburateur", "carburettor"),
        };
        row(ui, None, t!("Alimentation", "Fuel system"), feed, None);
        row(ui, None, t!("Carburant", "Fuel"), sim_core::params::fuel_name(&c.fuel), None);
        let turbos = c.ducts.as_ref().map(|d| d.turbos.len()).unwrap_or(0);
        row(ui, None, t!("Suralimentation", "Aspiration"), &if turbos > 0 { format!("{turbos} turbo(s)") } else { t!("atmosphérique", "natural").into() }, None);
        let air = matches!(c.cooling.cooling, sim_core::thermal::engine_walls::Cooling::Air(_));
        row(ui, None, t!("Refroidissement", "Cooling"), if air { "air" } else { t!("liquide", "liquid") }, None);
        if c.rev_limit.is_finite() {
            row(ui, None, t!("Régime max", "Max speed"), &tf!("{:.0} tr/min", "{:.0} rpm", c.rev_limit * RPM), None);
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
        // Ten icons, plus the looks in 3D; two rows when the card is too narrow.
        let bar_w = 10.0 * 40.0 + if self.view_kind == ViewKind::Scene3d { 210.0 } else { 30.0 };
        let narrow = full.width() < bar_w;
        let bar_h = if narrow { 80.0 } else { 44.0 };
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
                            v.override_cut = self.prefs.shot.cut_at(self.cinema_t);
                            if t >= end {
                                self.cinema_play = None;
                            }
                            ui.ctx().request_repaint();
                        }
                        v.show(ui, &self.prefs.view3d, geom, snap, opts.color_by, opts.wall_temperatures);
                        if let Some(x) = v.dragged_cut.take() {
                            self.prefs.view3d.cut.offset = x;
                            if !ui.input(|i| i.pointer.primary_down()) {
                                let _ = self.prefs.save();
                            }
                        }
                    }
                    (None, Some(rs)) => {
                        let mut v = crate::view3d::View3d::new(rs, self.render_gpu.clone());
                        v.show(ui, &self.prefs.view3d, geom, snap, opts.color_by, opts.wall_temperatures);
                        self.view3d = Some(v);
                    }
                    (None, None) => {
                        ui.centered_and_justified(|ui| ui.colored_label(muted(), t!("Vue 3D indisponible : pas de rendu wgpu.", "3D view unavailable: no wgpu renderer.")));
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
        // Not where the 3D tool row needs the place.
        let room = view_rect.width() > if self.view_kind == ViewKind::Scene3d { 720.0 } else { 440.0 };
        if room && !matches!(self.view_kind, ViewKind::All | ViewKind::Ducts) {
            let c = &self.cfg;
            let n = c.cylinders.len();
            let valves = if c.two_stroke.is_some() { 0 } else { c.layout.valves.len() * n };
            let info = tf!("Cylindres      {n}\nSoupapes       {valves}\nCylindrée      {:.2} L", "Cylinders      {n}\nValves         {valves}\nDisplacement   {:.2} L",
                c.kin.displacement() * n as f64 * 1e3
            );
            ui.painter().text(egui::pos2(view_rect.max.x - 120.0, view_rect.min.y + 10.0), egui::Align2::LEFT_TOP, info, egui::FontId::proportional(12.5), Color32::from_rgb(165, 172, 188));
        }
        if self.view_kind == ViewKind::Scene3d {
            // 3D options: a compact tool row in the top-left corner of the view.
            let row_rect = egui::Rect::from_min_size(view_rect.min + egui::vec2(8.0, 8.0), egui::vec2(14.0 * 40.0 + 40.0, 40.0));
            let two_rows = view_rect.width() < row_rect.width() + 16.0;
            ui.scope_builder(egui::UiBuilder::new().max_rect(row_rect).layout(egui::Layout::left_to_right(egui::Align::Center)), |ui| {
                egui::Frame::new().fill(crate::theme::raised().gamma_multiply(0.7)).corner_radius(crate::theme::CARD_RADIUS).inner_margin(egui::Margin::symmetric(4, 2)).show(ui, |ui| ui.horizontal_wrapped(|ui| {
                    ui.spacing_mut().item_spacing = egui::vec2(2.0, 2.0);
                    let p = &mut self.prefs.view3d;
                    let before = p.clone();
                    for (sec, icon, tip) in [
                        (Section::Closed, ic::CUBE, t!("Moteur fermé", "Closed engine")),
                        (Section::Longitudinal, ic::SCISSORS, t!("Coupe longitudinale (retire le côté qui fait face à la caméra au moment du clic)", "Longitudinal section (removes the side facing the camera when clicked)")),
                        (Section::Transverse, ic::SQUARE_HALF, t!("Coupe transversale par le cylindre suivi", "Transverse section through the followed cylinder")),
                        (Section::Horizontal, ic::SQUARE_HALF_BOTTOM, t!("Coupe horizontale sous le plan de joint", "Horizontal section below the head joint")),
                        (Section::Free, ic::ANGLE, t!("Coupe libre (angles dans Paramètres, Rendu 3D ; glisser la poignée orange pour la déplacer)", "Free section (angles in Settings, 3D rendering; drag the orange handle to move it)")),
                        (Section::XRay, ic::CUBE_TRANSPARENT, t!("Carters transparents (rayons X ; verre en rendu photoréaliste)", "Transparent housings (X-ray; glass in photorealistic rendering)")),
                    ] {
                        if icon_button(ui, icon, tip, p.section == sec).clicked() {
                            p.section = sec;
                            if let (Some(v), true) = (&self.view3d, sec.is_cut() && p.cut.removed != CutSide::Camera) {
                                p.cut.removed = v.facing_side(sec, &p.cut);
                            }
                        }
                    }
                    if p.section.is_cut() && icon_button(ui, ic::SWAP, t!("Retirer l'autre côté du plan de coupe", "Remove the other side of the section plane"), false).clicked()
                        && let Some(v) = &self.view3d
                    {
                        p.cut.removed = v.opposite_side(&p.cut);
                    }
                    if two_rows {
                        ui.end_row();
                    } else {
                        ui.separator();
                    }
                    if icon_button(ui, ic::SUN, t!("Incandescence des parois chaudes (corps noir à la température simulée)", "Incandescence of hot walls (black body at the simulated temperature)"), p.glow).clicked() {
                        p.glow = !p.glow;
                    }
                    if icon_button(ui, ic::DOTS_NINE, t!("Particules portées par l'écoulement simulé", "Particles carried by the simulated flow"), p.particles.on).clicked() {
                        p.particles.on = !p.particles.on;
                    }
                    if icon_button(ui, ic::PIPE, t!("Conduits transparents : le gaz se voit à l'intérieur", "Transparent ducts: the gas shows inside"), p.cut.clear_ducts).clicked() {
                        p.cut.clear_ducts = !p.cut.clear_ducts;
                    }
                    ui.separator();
                    for (r, icon, tip) in [
                        (Renderer::Fast, ic::LIGHTNING, t!("Vue rapide", "Fast view")),
                        (Renderer::Realtime, ic::FILM_STRIP, t!("RTX temps réel : rayons tracés à chaque image, reconstruits par DLSS", "RTX real time: rays traced at every image, reconstructed by DLSS")),
                        (Renderer::Photo, ic::SPARKLE, t!("Photoréaliste : l'image s'affine tant que rien ne bouge (figer l'instant)", "Photorealistic: the image refines as long as nothing moves (freeze the moment)")),
                    ] {
                        if icon_button(ui, icon, tip, p.renderer == r).clicked() {
                            p.renderer = r;
                        }
                    }
                    if icon_button(ui, ic::SNOWFLAKE, t!("Figer l'instant : la pose ne bouge plus et le rendu photoréaliste s'affine pendant que le moteur tourne", "Freeze the moment: the pose stops and the photorealistic image refines while the engine runs"), p.freeze).clicked() {
                        p.freeze = !p.freeze;
                    }
                    if *p != before {
                        let _ = self.prefs.save();
                    }
                }));
            });
        }
        ui.scope_builder(egui::UiBuilder::new().max_rect(bar_rect), |ui| {
            let align = if narrow { egui::Align::Min } else { egui::Align::Center };
            ui.with_layout(egui::Layout::left_to_right(align), |ui| {
                let tools = [
                    (ViewKind::Cross, "2D", t!("Vue 2D : coupe du cylindre", "2D view: section of the cylinder")),
                    (ViewKind::Scene3d, "3D", t!("Vue 3D (glisser : tourner, clic droit : déplacer, molette : zoom, double clic : recadrer)", "3D view (drag: orbit, right click: pan, wheel: zoom, double click: frame)")),
                    (ViewKind::Head, ic::CIRCLES_FOUR, t!("Culasse vue de dessus (soupapes, bougies, fronts de flamme)", "Cylinder head from above (valves, plugs, flame fronts)")),
                    (ViewKind::Wheel, ic::CLOCK_CLOCKWISE, t!("Diagramme de distribution", "Valve timing diagram")),
                    (ViewKind::Ducts, ic::PIPE, t!("Conduits et ondes de pression", "Ducts and pressure waves")),
                    (ViewKind::All, ic::SQUARES_FOUR, t!("Toutes les vues", "All views")),
                ];
                let in_3d = self.view_kind == ViewKind::Scene3d;
                // In 3D the data colours are one of three looks.
                let metal = in_3d && self.prefs.view3d.look != Look::Data;
                let mut leave_metal = false;
                // Widest row.
                let w = if !narrow { bar_w } else if in_3d { 4.0 * 40.0 + 210.0 } else { 6.0 * 40.0 + 8.0 };
                ui.add_space(((ui.available_width() - w) / 2.0).max(0.0));
                egui::Frame::new().fill(crate::theme::raised().gamma_multiply(0.6)).corner_radius(crate::theme::CARD_RADIUS).inner_margin(egui::Margin::symmetric(4, 2)).show(ui, |ui| ui.horizontal_wrapped(|ui| {
                    ui.spacing_mut().item_spacing = egui::vec2(2.0, 2.0);
                    for (k, icon, tip) in tools {
                        if icon_button(ui, icon, tip, self.view_kind == k).clicked() {
                            self.view_kind = k;
                        }
                    }
                    if narrow {
                        ui.end_row();
                    } else {
                        ui.separator();
                    }
                    for (cb, icon, tip) in [
                        (ColorBy::Temperature, ic::THERMOMETER, t!("Gaz colorés par la température", "Gas coloured by temperature")),
                        (ColorBy::Pressure, ic::GAUGE, t!("Gaz colorés par la pression", "Gas coloured by pressure")),
                        (ColorBy::Composition, ic::FLASK, t!("Gaz colorés par la composition", "Gas coloured by composition")),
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
                    if icon_button(ui, ic::FIRE, t!("Parois colorées par leur température", "Walls coloured by their temperature"), !metal && self.view.wall_temperatures).clicked() {
                        self.view.wall_temperatures = metal || !self.view.wall_temperatures;
                        leave_metal = true;
                    }
                    if in_3d {
                        ui.separator();
                        for (look, label, tip) in [
                            (Look::Realistic, t!("Réaliste", "Realistic"), t!("Matériaux naturels, gaz, flammes et particules", "Natural materials, gases, flames and particles")),
                            (Look::BlackBody, t!("Corps noir", "Black body"), t!("Aucune couleur de données ni voile : métaux nus. Seul brille ce qui est chaud, à sa température simulée.", "No data colour and no veil: bare metals. Only what is hot glows, at its simulated temperature.")),
                        ] {
                            if text_button(ui, label, tip, self.prefs.view3d.look == look).clicked() {
                                self.prefs.view3d.look = look;
                                let _ = self.prefs.save();
                            }
                        }
                    }
                }));
                if leave_metal && metal {
                    self.prefs.view3d.look = Look::Data;
                    let _ = self.prefs.save();
                }
            });
        });
    }

    /// Camera shots (keyframes), preview and offline rendering.
    fn pane_cinema(&mut self, ui: &mut egui::Ui) {
        use render3d::camera::Orbit;
        use render3d::cinema::Key;
        let before = self.prefs.shot.clone();
        let view_cam = self.view3d.as_ref().map(|v| v.orbit_camera(&self.prefs.view3d));
        let mut goto: Option<render3d::Camera> = None;
        section(ui, t!("Plan", "Shot"));
        ui.horizontal_wrapped(|ui| {
            if ui
                .add_enabled(view_cam.is_some(), egui::Button::new(tf!("{} Ajouter la vue actuelle", "{} Add the current view", ic::CAMERA_PLUS)))
                .on_hover_text(t!("Ajoute une image clé avec la caméra et le plan de coupe de la vue 3D, deux secondes après la dernière", "Adds a keyframe with the camera and section plane of the 3D view, two seconds after the last one"))
                .clicked()
                && let Some(cam) = view_cam
            {
                let shot = &mut self.prefs.shot;
                let t = shot.keys.last().map(|k| k.t + 2.0).unwrap_or(0.0);
                let v = &self.prefs.view3d;
                let cut = v.section.is_cut().then(|| render3d::cinema::CutKey::of(&v.cut));
                shot.keys.push(Key { t, camera: cam, throttle: self.throttle as f32, cut });
            }
            let playing = self.cinema_play.is_some();
            let label = if playing { format!("{} Pause", ic::PAUSE) } else { tf!("{} Aperçu", "{} Preview", ic::PLAY) };
            if ui.add_enabled(self.prefs.shot.keys.len() >= 2, egui::Button::new(label)).on_hover_text(t!("La caméra de la vue 3D suit le plan (passer en vue 3D)", "The camera of the 3D view follows the shot (switch to the 3D view)")).clicked() {
                if playing {
                    self.cinema_play = None;
                } else {
                    let t0 = if self.cinema_t >= self.prefs.shot.duration() { 0.0 } else { self.cinema_t };
                    self.cinema_play = Some((std::time::Instant::now(), t0));
                    self.view_kind = ViewKind::Scene3d;
                }
            }
            if ui.button(tf!("{} Ouvrir…", "{} Open…", ic::FOLDER_OPEN)).clicked()
                && let Some(f) = rfd::FileDialog::new().add_filter(t!("Plan MotorSim", "MotorSim shot"), &["json"]).pick_file()
            {
                match std::fs::read_to_string(&f).map_err(|e| e.to_string()).and_then(|t| serde_json::from_str(&t).map_err(|e| e.to_string())) {
                    Ok(shot) => self.prefs.shot = shot,
                    Err(e) => self.cinema_msg = Some(format!("{}: {e}", f.display())),
                }
            }
            if ui.button(tf!("{} Enregistrer…", "{} Save…", ic::FLOPPY_DISK)).clicked()
                && let Some(f) = rfd::FileDialog::new().add_filter(t!("Plan MotorSim", "MotorSim shot"), &["json"]).set_file_name(t!("plan.json", "shot.json")).save_file()
                && let Err(e) = serde_json::to_string_pretty(&self.prefs.shot).map_err(|e| e.to_string()).and_then(|t| std::fs::write(&f, t).map_err(|e| e.to_string()))
            {
                self.cinema_msg = Some(e);
            }
        });
        let dur = self.prefs.shot.duration();
        if dur > 0.0 {
            let mut t = self.cinema_t.min(dur);
            if ui.add(egui::Slider::new(&mut t, 0.0..=dur).suffix(" s").text(t!("temps du film", "film time"))).changed() {
                self.cinema_t = t;
                self.cinema_play = None;
                goto = self.prefs.shot.camera_at(t);
            }
        }
        let mut remove = None;
        let mut replace = None;
        egui::Grid::new("shot_keys").striped(true).num_columns(6).spacing([8.0, 4.0]).show(ui, |ui| {
            for h in [t!("Temps", "Time"), t!("Focale", "Focal length"), t!("Ouverture", "Aperture"), t!("Papillon", "Throttle"), ""] {
                ui.colored_label(muted(), h);
            }
            ui.end_row();
            for (i, k) in self.prefs.shot.keys.iter_mut().enumerate() {
                ui.add(egui::DragValue::new(&mut k.t).range(0.0..=3600.0).speed(0.05).suffix(" s"));
                ui.add(egui::DragValue::new(&mut k.camera.focal_mm).range(10.0..=300.0).speed(0.5).suffix(" mm"));
                ui.add(egui::DragValue::new(&mut k.camera.f_number).range(0.0..=32.0).speed(0.1).prefix("f/")).on_hover_text(t!("0 : pas de flou de profondeur", "0: no depth-of-field blur"));
                let mut pct = k.throttle * 100.0;
                if ui.add(egui::DragValue::new(&mut pct).range(0.0..=100.0).speed(0.5).suffix(" %")).changed() {
                    k.throttle = pct / 100.0;
                }
                ui.horizontal(|ui| {
                    if icon_button(ui, ic::EYE, t!("Voir cette image clé dans la vue 3D", "Show this keyframe in the 3D view"), false).clicked() {
                        goto = Some(k.camera);
                    }
                    if icon_button(ui, ic::CAMERA_ROTATE, t!("Remplacer par la caméra actuelle", "Replace by the current camera"), false).clicked() {
                        replace = Some(i);
                    }
                    if icon_button(ui, ic::TRASH, t!("Supprimer", "Delete"), false).clicked() {
                        remove = Some(i);
                    }
                });
                ui.end_row();
            }
        });
        if let (Some(i), Some(cam)) = (replace, view_cam) {
            self.prefs.shot.keys[i].camera = cam;
            let v = &self.prefs.view3d;
            self.prefs.shot.keys[i].cut = v.section.is_cut().then(|| render3d::cinema::CutKey::of(&v.cut));
        }
        if let Some(i) = remove {
            self.prefs.shot.keys.remove(i);
        }
        if let (Some(cam), Some(v)) = (goto, &mut self.view3d) {
            v.orbit = Orbit::from_camera(&cam);
            self.prefs.view3d.focal_mm = cam.focal_mm;
            self.prefs.view3d.f_number = cam.f_number;
        }

        section(ui, t!("Rendu du film", "Film rendering"));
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
            row_with(ui, Some(ic::CLOCK), t!("Vitesse", "Speed"), |ui| {
                ui.add(egui::Slider::new(&mut job.speed, 0.001..=1.0).logarithmic(true).custom_formatter(|v, _| if (v - 1.0).abs() < 1e-6 { t!("temps réel", "real time").into() } else { tf!("ralenti ×{:.3}", "slow motion ×{:.3}", v) }))
                    .on_hover_text(t!("Secondes simulées par seconde de film. Un ralenti est muet : ralentir le son serait du pitch-shifting.", "Simulated seconds per second of film. Slow motion is silent: slowing the sound down would be pitch-shifting."));
            });
            row_with(ui, Some(ic::APERTURE), t!("Obturateur", "Shutter"), |ui| {
                ui.add(egui::Slider::new(&mut job.shutter_deg, 0.0..=360.0).suffix("°")).on_hover_text(t!("180° : exposition d'une demi-période d'image", "180°: exposure of half an image period"));
                ui.add(egui::DragValue::new(&mut job.motion_samples).range(1..=16).suffix(" poses")).on_hover_text(t!("Poses de la simulation dans l'obturateur (flou de mouvement)", "Poses of the simulation inside the shutter interval (motion blur)"));
            });
            row_with(ui, Some(ic::SPARKLE), t!("Qualité", "Quality"), |ui| {
                ui.add(egui::Slider::new(&mut job.spp, 0..=4096).logarithmic(true).custom_formatter(|v, _| if v < 0.5 { t!("temps réel (rapide)", "real time (fast)").into() } else { tf!("{v:.0} éch./pixel", "{v:.0} samples/pixel") }));
                ui.add(egui::DragValue::new(&mut job.bounces).range(1..=16).suffix(t!(" rebonds", " bounces")));
            });
            row_with(ui, Some(ic::FOLDER_OPEN), t!("Dossier", "Folder"), |ui| {
                let shown = if job.folder.is_empty() { t!("(dossier temporaire)", "(temporary folder)").to_string() } else { job.folder.clone() };
                ui.label(egui::RichText::new(shown).small());
                if ui.button(t!("Choisir…", "Choose…")).clicked()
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
            tf!("{frames} images, {dur:.1} s de film, {:.2} s simulées. Son : {}.", "{frames} images, {dur:.1} s of film, {:.2} s simulated. Sound: {}.",
                dur * job.speed,
                if job.has_sound() { t!("oui, de la même simulation", "yes, from the same simulation") } else { t!("aucun (ralenti)", "none (slow motion)") }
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
                ui.add(egui::ProgressBar::new(frac).text(format!("{} / {} · {}{}", p.frame, p.frames, p.stage, eta.map(|e| tf!(" · reste {e:.0} s", " · {e:.0} s left")).unwrap_or_default())));
                if ui.button(tf!("{} Annuler", "{} Cancel", ic::STOP)).clicked() {
                    task.cancel();
                }
                ui.ctx().request_repaint_after(std::time::Duration::from_millis(200));
            }
        } else {
            let can = self.prefs.shot.keys.len() >= 2 && self.view3d.is_some() && self.host.is_some();
            if ui
                .add_enabled(can, egui::Button::new(tf!("{} Lancer le rendu", "{} Start rendering", ic::FILM_STRIP)).fill(accent().gamma_multiply(0.35)))
                .on_hover_text(t!("Rend le plan image par image à partir d'une copie du moteur dans son état actuel ; MP4 si ffmpeg est installé", "Renders the shot image by image from a copy of the engine in its current state; MP4 if ffmpeg is installed"))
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
                self.cinema_msg = Some(tf!("Copie du moteur impossible : {e}", "The engine cannot be copied: {e}"));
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
            (ic::GAUGE, t!("Régime", "Speed"), fig(rpm, 5, 0), t!("tr/min", "rpm").into(), None),
            (ic::LIGHTNING, t!("Puissance", "Power"), fmt(last.map(|r| r.power / 1e3), 1), "kW".into(), None),
            (ic::SPEEDOMETER, t!("Couple", "Torque"), fmt(last.map(|r| r.torque), 1), "N·m".into(), None),
            (ic::DROP, t!("Temp. huile", "Oil temp."), format!("{to:.0}"), "°C".into(), Some((to / 150.0) as f32)),
            (ic::THERMOMETER, if s.coolant.is_some() { t!("Temp. liquide", "Coolant temp.") } else { t!("Temp. culasse", "Head temp.") }, format!("{tc:.0}"), "°C".into(), Some((tc / 120.0) as f32)),
            (ic::GAS_PUMP, t!("Conso. inst.", "Inst. fuel use"), fmt(lph, 1), "L/h".into(), None),
        ];
        if let Some(b) = s.ecu.as_ref().filter(|_| sim_core::ecu::has_injection(&self.cfg)).and_then(|e| e.banks.first()) {
            items.push((ic::WAVEFORM, "Lambda", if b.lambda > 3.0 { "—".into() } else { format!("{:.2}", b.lambda) }, tf!("cible {:.2}", "target {:.2}", b.target), None));
        }
        // Boost above ambient at the compressor outlet; the bar is full at 1.3 × the pressure that
        // opens the wastegate fully when the engine has one.
        let target = self.wastegate_open();
        let many = s.turbos.len() > 1;
        for (k, (w_t, pr, _, _)) in s.turbos.iter().enumerate() {
            let p = self.boost.get(k).copied().unwrap_or(f64::NAN);
            let v = if p.is_finite() { format!("{:+.2}", p / 1e5) } else { "—".into() };
            let level = target.filter(|_| p.is_finite()).map(|t| (p / (1.3 * t)).max(0.0) as f32);
            items.push((ic::ARROWS_IN_LINE_VERTICAL, [t!("Pression turbo", "Boost"), t!("Pression turbo 2", "Boost 2"), t!("Pression turbo 3", "Boost 3"), t!("Pression turbo 4", "Boost 4")][if many { k.min(3) } else { 0 }], v, "bar".into(), level));
            if k == 0 {
                items.push((ic::FAN, "Turbo", format!("{:.0}k", w_t * RPM / 1000.0), tf!("tr/min · Π {pr:.2}", "rpm · Π {pr:.2}"), None));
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
                                        dial(ui, size, rpm, 0.0, max, Some(lim), t!("tr/min × 1000", "rpm × 1000"), &format!("{rpm:.0}"), 1000.0);
                                    });
                                } else {
                                    instrument(ui, icon, label, &value, &unit, level, w);
                                }
                            })
                            .response
                            .rect;
                        let resp = ui.interact(block, ui.scope_id().with("tach_block"), egui::Sense::click());
                        if resp.on_hover_text(t!("Cliquer : compte-tours à aiguille ou numérique", "Click: needle or digital tachometer")).on_hover_cursor(egui::CursorIcon::PointingHand).clicked() {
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
        ui.small(RichText::new(t!("Puissance, couple et consommation : moyennes du dernier cycle simulé.", "Power, torque and fuel use: averages of the last simulated cycle.")).color(muted()));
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
                t!("tr/min × 1000", "rpm × 1000"),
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
                    t!("collecteur (bar abs)", "manifold (bar abs)"),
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
                    t!("liquide (°C)", "coolant (°C)")
                } else {
                    t!("culasse (°C)", "head (°C)")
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
                    t!("turbo tr/min × 1000", "turbo rpm × 1000"),
                    &format!("{:.0}k", w_t * RPM / 1000.0),
                    1000.0,
                );
            }
        });
    }

    fn pane_conditions(&mut self, ui: &mut egui::Ui) {
        let mut change = None;
        row_with(ui, Some(ic::THERMOMETER_SIMPLE), t!("Temp. air", "Air temp."), |ui| {
            let mut t = self.cfg.ambient_temperature - K_ABS;
            if ui.add(egui::DragValue::new(&mut t).range(-40.0..=50.0).speed(0.5).suffix(" °C")).changed() {
                change = Some(t + K_ABS);
            }
        });
        if let Some(c) = self.telemetry.as_ref().and_then(|t| t.snapshot.coolant) {
            row(ui, Some(ic::THERMOMETER_HOT), t!("Temp. liquide", "Coolant temp."), &format!("{:.0} °C", c - K_ABS), None);
        }
        row(ui, Some(ic::CLOUD), t!("Pression atmosph.", "Air pressure"), &format!("{:.0} hPa", self.cfg.ambient_pressure / 100.0), None);
        let warm = self.cfg.thermal_start == sim_core::engine::config::ThermalStart::Warm;
        row(ui, Some(if warm { ic::FIRE } else { ic::SNOWFLAKE }), t!("Démarrage", "Start"), if warm { t!("à chaud (régime établi)", "warm (settled temperatures)") } else { t!("à froid", "cold") }, None);
        row(ui, Some(ic::CPU), t!("Fréquence interne", "Internal rate"), &format!("{:.0} kHz", self.cfg.rate_multiplier * 48.0), None);
        row(ui, Some(ic::DROP_HALF), t!("Humidité", "Humidity"), t!("non modélisée", "not modelled"), None);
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
                ui.label(RichText::new(t!("Aucun point de banc.", "No dyno point.")).color(muted()));
                if ui.button(tf!("{}  Aller au banc de puissance", "{}  Go to the power dyno", ic::FLASK)).clicked() {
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
                    ui.label(RichText::new(tf!("{r:.0} tr/min", "{r:.0} rpm")).size(11.5).color(muted()));
                }
            });
        };
        if let Some((p, r)) = best(&|p| p.result.power) {
            line(ui, t!("Puissance max", "Max power"), format!("{:.1} kW", p / 1e3), Some(r));
            line(ui, t!("Puissance spécifique", "Specific power"), format!("{:.1} kW/L", p / 1e3 / disp), None);
        }
        if let Some((t, r)) = best(&|p| p.result.torque) {
            line(ui, t!("Couple max", "Max torque"), format!("{t:.1} N·m"), Some(r));
        }
        if let Some((b, r)) = best(&|p| -p.result.bsfc) {
            line(ui, t!("Conso. spécifique mini", "Min specific fuel use"), format!("{:.0} g/kWh", -b), Some(r));
        }
        if let Some((e, r)) = best(&|p| p.result.brake_efficiency) {
            line(ui, t!("Rendement effectif max", "Max brake efficiency"), format!("{:.1} %", e * 100.0), Some(r));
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
        Plot::new("curves")
            .height(h * 0.6)
            .link_axis(link, [true, false])
            .show_axes([false, true])
            .custom_y_axes(vec![
                AxisHints::new_y().min_thickness(Y_AXIS_W),
                AxisHints::new_y().min_thickness(Y_AXIS_W).placement(HPlacement::Right).formatter(move |m, _| format!("{:.0}", m.value / k)),
            ])
            .show(ui, |pl| {
                pl.line(one(accent(), t!("Puissance (kW)", "Power (kW)"), power));
                pl.line(one(accent2(), t!("Couple (N·m)", "Torque (N·m)"), torque));
            });
        Plot::new("bsfc")
            .height(h * 0.4 - 2.0)
            .link_axis(link, [true, false])
            .custom_y_axes(vec![AxisHints::new_y().min_thickness(Y_AXIS_W), AxisHints::new_y().min_thickness(Y_AXIS_W).placement(HPlacement::Right).formatter(|_, _| String::new())])
            .show(ui, |pl| pl.line(one(good(), t!("Conso. spécifique (g/kWh)", "Specific fuel use (g/kWh)"), bsfc)));
    }

    fn pane_realtime(&mut self, ui: &mut egui::Ui) {
        if self.history.is_empty() {
            return wait(ui);
        }
        let t_end = self.history.back().map(|h| h.t).unwrap_or(0.0);
        let series: [Series; 6] = [
            (t!("Régime (×100 tr/min)", "Speed (×100 rpm)"), accent(), |h| h.rpm / 100.0),
            (t!("Puissance (kW)", "Power (kW)"), accent2(), |h| h.power),
            (t!("Couple (N·m)", "Torque (N·m)"), Color32::from_rgb(190, 120, 255), |h| h.torque),
            (t!("Temp. liquide (°C)", "Coolant temp. (°C)"), warn(), |h| h.coolant),
            (t!("Temp. huile (°C)", "Oil temp. (°C)"), good(), |h| h.oil),
            (t!("Vitesse (km/h)", "Speed (km/h)"), crate::theme::soft(), |h| h.road_speed.unwrap_or(f64::NAN)),
        ];
        // The vehicle speed is listed only while there is one.
        let shown = if self.history.iter().any(|h| h.road_speed.is_some()) { 6 } else { 5 };
        let legend_w = 170.0;
        let plot_w = (ui.available_width() - legend_w - 8.0).max(100.0);
        let h = ui.available_height();
        ui.horizontal(|ui| {
            ui.allocate_ui(egui::vec2(plot_w, h), |ui| {
                Plot::new("realtime").x_axis_label(t!("Temps (s)", "Time (s)")).y_axis_min_width(Y_AXIS_W).show(ui, |pl| {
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
            Pane::ChargeMotion if !self.cfg.charge_motion.enabled => {
                ui.label(t!("Modèle désactivé : Configuration, Géométrie, Turbulence.", "Model off: Configuration, Geometry, Turbulence."));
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
            ui.label(t!("Régime", "Speed"));
            ui.add(egui::DragValue::new(&mut self.conv_rpm).range(500.0..=20000.0).speed(50.0).suffix(t!(" tr/min", " rpm")));
            if running {
                ui.spinner();
                if ui.button(t!("Annuler", "Cancel")).clicked() {
                    if let Some(j) = &self.conv {
                        j.cancel();
                    }
                }
            } else if ui.button(t!("Lancer", "Start")).on_hover_text(t!("Trois niveaux de résolution, ordre observé, extrapolation de Richardson et indice GCI.", "Three resolution levels, observed order, Richardson extrapolation and GCI index.")).clicked() {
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
        if ui.button(tf!("{}  Ouvrir un fichier…", "{}  Open a file…", ic::FOLDER_OPEN)).clicked() {
            self.open_preset();
        }
        ui.add_space(4.0);
        let dir = crate::host::presets_dir();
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
                        .on_hover_text(t!("Favori", "Favourite"))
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
                    if ui.button(tf!("{}  Ouvrir", "{}  Open", ic::ARROW_SQUARE_OUT)).clicked() {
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
            Some(n) => RichText::new(tf!("Manette : {n}", "Gamepad: {n}")).color(good()),
            None => RichText::new(t!("Aucune manette détectée", "No gamepad detected")).color(muted()),
        });
        ui.add_space(4.0);
        let capture = self.input.capture;
        egui::Grid::new("bindings")
            .num_columns(3)
            .striped(true)
            .spacing([12.0, 5.0])
            .show(ui, |ui| {
                ui.label(RichText::new("Action").strong());
                ui.label(RichText::new(t!("Clavier", "Keyboard")).strong());
                ui.label(RichText::new(t!("Manette", "Gamepad")).strong());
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
                            t!("appuyez sur une touche…", "press a key…").into()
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
                            t!("appuyez sur un bouton…", "press a button…").into()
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
        section(ui, t!("Papillon", "Throttle"));
        let b = &mut self.input.bindings;
        ui.add(
            egui::Slider::new(&mut b.rise_per_s, 0.1..=10.0)
                .logarithmic(true)
                .text(t!("ouverture (/s)", "opening (/s)")),
        );
        ui.add(
            egui::Slider::new(&mut b.fall_per_s, 0.1..=10.0)
                .logarithmic(true)
                .text(t!("fermeture (/s)", "closing (/s)")),
        );
        ui.checkbox(
            &mut b.auto_return,
            t!("retour automatique quand aucune touche n'est appuyée", "returns by itself when no key is pressed"),
        );
        section(ui, t!("Gâchette de la manette", "Gamepad trigger"));
        egui::ComboBox::from_label(t!("axe", "axis"))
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
                    .text(tf!("position lue : {} %", "position read: {} %", fig(raw * 100.0, 3, 0))),
            );
        }
        ui.add(egui::Slider::new(&mut b.dead_zone, 0.0..=0.4).text(t!("zone morte", "dead zone")));
        ui.add(egui::Slider::new(&mut b.curve, 0.3..=4.0).text(t!("courbe (exposant)", "curve (exponent)")));
        ui.horizontal(|ui| {
            if ui.button(t!("Enregistrer le profil", "Save the profile")).clicked() {
                self.banner = self
                    .input
                    .bindings
                    .save()
                    .err()
                    .map(|e| tf!("Profil non enregistré : {e}", "Profile not saved: {e}"));
            }
            if ui.button(t!("Valeurs par défaut", "Default values")).clicked() {
                self.input.bindings = crate::input::Bindings::default();
            }
        });
        let _ = PAD_HINT;
    }
}

/// Label of a throttle axis (gilrs axis name).
fn pad_axis_label(axis: &str) -> &'static str {
    match axis {
        "LeftZ" => t!("gâchette gauche", "left trigger"),
        "LeftStickY" => t!("stick gauche (vers le haut)", "left stick (up)"),
        "RightStickY" => t!("stick droit (vers le haut)", "right stick (up)"),
        _ => t!("gâchette droite", "right trigger"),
    }
}

/// Hint for the gamepad buttons accepted by the binding screen.
const PAD_HINT: &[&str] = &crate::input::PAD_BUTTONS;

fn wait(ui: &mut egui::Ui) {
    ui.label(RichText::new(t!("En attente de la simulation…", "Waiting for the simulation…")).color(accent()));
}
