//! Settings panel generated from the parameter registry (architecture §9).

use eframe::egui::{self, Color32};
use sim_audio::model::ModelCommand;
use sim_core::params::{self, ApplyKind, ParamSpec};

use crate::App;
use crate::theme::{ACCENT, LINE, MUTED, RAISED, TEXT, WARN};

impl App {
    /// Applies a parameter (SI value): updates the configuration copy and, for hot parameters,
    /// the running engine. Rebuild parameters mark the engine as needing a rebuild.
    pub(crate) fn apply_param(&mut self, id: &str, si: f64) {
        let kind = params::registry(&self.cfg)
            .into_iter()
            .find(|s| s.id == id)
            .map(|s| (s.apply, s.clamp(si)));
        let Some((kind, v)) = kind else {
            self.settings_error = Some(format!("paramètre inconnu : {id}"));
            return;
        };
        let mut trial = self.cfg.clone();
        match params::set(&mut trial, id, v) {
            Ok(()) => {
                self.cfg = trial;
                self.settings_error = None;
                match kind {
                    ApplyKind::Hot => {
                        self.send(ModelCommand::Param(id.to_string(), v));
                        if id == "controls.throttle" {
                            self.throttle = v;
                            self.send(ModelCommand::Throttle(v));
                        }
                        if id == "ignition.advance" {
                            self.send(ModelCommand::Advance(v));
                        }
                    }
                    ApplyKind::Rebuild => self.rebuild_pending = true,
                }
            }
            Err(e) => self.settings_error = Some(format!("{id} : {e}")),
        }
    }

    /// Settings in tabs, one per parameter group, laid out in columns across the pane. A search
    /// across every group replaces the tab content while the query is not empty.
    pub(crate) fn settings_panel(&mut self, ui: &mut egui::Ui) {
        use egui_phosphor::regular as ic;
        let all: Vec<ParamSpec> = params::registry(&self.cfg);
        let mut groups: Vec<&'static str> = Vec::new();
        for s in &all {
            if !groups.contains(&s.group) {
                groups.push(s.group);
            }
        }
        if self.settings_filter.is_none_or(|g| !groups.contains(&g)) {
            self.settings_filter = groups.first().copied();
        }
        let query = self.settings_search.to_lowercase();
        // Tab row with the search field and the apply button on the right.
        ui.horizontal(|ui| {
            ui.spacing_mut().item_spacing.x = 2.0;
            let right = 330.0;
            let tabs_w = (ui.available_width() - right).max(200.0);
            egui::ScrollArea::horizontal().id_salt("settings_tabs").max_width(tabs_w).show(ui, |ui| {
                ui.horizontal(|ui| {
                    for g in &groups {
                        let sel = query.is_empty() && self.settings_filter == Some(*g);
                        if group_tab(ui, group_icon(g), g, sel).clicked() {
                            self.settings_filter = Some(g);
                            self.settings_search.clear();
                        }
                    }
                });
            });
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                if ui
                    .add_enabled(
                        self.rebuild_pending,
                        egui::Button::new(egui::RichText::new(format!("{}  Appliquer", ic::ARROWS_CLOCKWISE)).color(if self.rebuild_pending { WARN } else { MUTED })),
                    )
                    .on_hover_text("Reconstruit le moteur (démarrage à froid) pour les réglages marqués ⟳.")
                    .clicked()
                {
                    self.rebuild();
                }
                ui.add(egui::TextEdit::singleline(&mut self.settings_search).hint_text(format!("{}  rechercher un réglage", ic::MAGNIFYING_GLASS)).desired_width(190.0));
            });
        });
        let (r, _) = ui.allocate_exact_size(egui::vec2(ui.available_width(), 1.0), egui::Sense::hover());
        ui.painter().rect_filled(r, 0.0, LINE);
        if let Some(e) = &self.settings_error {
            ui.colored_label(Color32::RED, e);
        }
        if self.cfg.precision {
            ui.colored_label(
                Color32::LIGHT_BLUE,
                "Mode précision : environ 16 fois plus coûteux, le calcul n'est pas en temps réel et le son est haché. \
                 Pour des résultats, utilisez le banc ou l'étude de convergence ; pour observer, le ralenti ou la vitesse maximale.",
            );
        }
        let specs: Vec<&ParamSpec> = all
            .iter()
            .filter(|s| {
                if query.is_empty() {
                    self.settings_filter == Some(s.group)
                } else {
                    s.label.to_lowercase().contains(&query) || s.tooltip.to_lowercase().contains(&query) || s.group.to_lowercase().contains(&query)
                }
            })
            .collect();
        if specs.is_empty() {
            ui.label(egui::RichText::new("Aucun réglage ne correspond.").color(MUTED));
            return;
        }
        let mut change: Option<(String, f64)> = None;
        let mut touch: Option<String> = None;
        let cols = ((ui.available_width() / 340.0).floor() as usize).clamp(1, 4).min(specs.len());
        let per = specs.len().div_ceil(cols);
        egui::ScrollArea::vertical().id_salt("settings_body").auto_shrink([false, false]).show(ui, |ui| {
            ui.columns(cols, |columns| {
                for (c, ui) in columns.iter_mut().enumerate() {
                    for s in specs.iter().skip(c * per).take(per) {
                        let (v, touched) = param_row(ui, &self.cfg, s, !query.is_empty());
                        if let Some(v) = v {
                            change = Some((s.id.clone(), v));
                        }
                        if touched {
                            touch = Some(s.id.clone());
                        }
                    }
                }
            });
            ui.add_space(4.0);
            ui.small(egui::RichText::new(format!("{} : demande « Appliquer » (reconstruction à froid).", ic::ARROWS_CLOCKWISE)).color(MUTED));
        });
        if let Some(id) = touch {
            self.param_touch = Some((id, std::time::Instant::now()));
        }
        if let Some((id, v)) = change {
            self.apply_param(&id, v);
        }
    }
}

/// Icon of a parameter group.
pub(crate) fn group_icon(group: &str) -> &'static str {
    use egui_phosphor::regular as ic;
    match group {
        "Commandes" => ic::STEERING_WHEEL,
        "Allumage" => ic::LIGHTNING,
        "Mélange" => ic::DROP,
        "Alimentation" => ic::GAS_PUMP,
        "Démarreur" => ic::BATTERY_FULL,
        "Géométrie" => ic::CUBE,
        "Distribution" => ic::GEAR,
        "Inertie" => ic::ARROWS_CLOCKWISE,
        "Thermique" => ic::THERMOMETER,
        "Simulation" => ic::CPU,
        "Conduits" => ic::PIPE,
        "Turbo" => ic::FAN,
        "Diesel" => ic::FLAME,
        "Deux temps" => ic::WAVES,
        _ => ic::SLIDERS_HORIZONTAL,
    }
}

/// One category tab: icon and name, accent underline when selected.
fn group_tab(ui: &mut egui::Ui, icon: &str, label: &str, selected: bool) -> egui::Response {
    let text = format!("{icon}  {label}");
    let galley = ui.painter().layout_no_wrap(text, egui::FontId::proportional(13.5), Color32::WHITE);
    let size = egui::vec2(galley.size().x + 22.0, 32.0);
    let (r, resp) = ui.allocate_exact_size(size, egui::Sense::click());
    let p = ui.painter_at(r);
    if resp.hovered() && !selected {
        p.rect_filled(r, 4.0, RAISED);
    }
    let col = if selected { ACCENT } else if resp.hovered() { TEXT } else { MUTED };
    p.galley_with_override_text_color(egui::pos2(r.min.x + 11.0, r.center().y - galley.size().y / 2.0), galley, col);
    if selected {
        p.rect_filled(egui::Rect::from_min_max(egui::pos2(r.min.x + 6.0, r.max.y - 3.0), egui::pos2(r.max.x - 6.0, r.max.y)), 1.0, ACCENT);
    }
    resp.on_hover_cursor(egui::CursorIcon::PointingHand)
}

/// One parameter: label (with the rebuild mark), value editor with its unit. Returns the new SI value
/// and whether the row is hovered or being edited.
fn param_row(ui: &mut egui::Ui, cfg: &sim_core::engine::config::EngineConfig, s: &ParamSpec, show_group: bool) -> (Option<f64>, bool) {
    let Some(si) = params::get(cfg, &s.id) else {
        return (None, false);
    };
    let mut d = s.to_display(si);
    let (a, b) = (s.to_display(s.min), s.to_display(s.max));
    let (lo, hi) = (a.min(b), a.max(b));
    let mark = if s.apply == ApplyKind::Rebuild { format!("  {}", egui_phosphor::regular::ARROWS_CLOCKWISE) } else { String::new() };
    let label = if show_group { format!("{} · {}{mark}", s.group, s.label) } else { format!("{}{mark}", s.label) };
    let mut out = None;
    let mut active = false;
    let row = crate::ui_kit::row_with(ui, None, &label, |ui| {
        let w = ui.available_width().min(150.0);
        let drag = if s.integer {
            egui::DragValue::new(&mut d).range(lo..=hi).speed(0.1).fixed_decimals(0)
        } else {
            egui::DragValue::new(&mut d).range(lo..=hi).speed(((hi - lo) / 400.0).max(1e-9)).max_decimals(3)
        }
        .suffix(if s.unit.is_empty() { String::new() } else { format!(" {}", s.unit) });
        let resp = ui.add_sized([w, 22.0], drag).on_hover_text(format!("{}\nIntervalle : {lo:.3} à {hi:.3} {}", s.tooltip, s.unit));
        active = resp.hovered() || resp.dragged() || resp.has_focus();
        if resp.changed() {
            out = Some(s.clamp(s.from_display(d)));
        }
    });
    (out, active || row.contains_pointer())
}
