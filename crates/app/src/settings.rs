//! Settings panels generated from the parameter registry (architecture §9): tabs across the
//! Configuration workspace, a vertical list of categories on the home page, per-cylinder sub-tabs
//! for the ducts, and the simulation settings of the Paramètres page.

use eframe::egui::{self, Color32};
use sim_audio::model::ModelCommand;
use sim_core::engine::ducts::{DuctOwner, DuctRole};
use sim_core::params::{self, ApplyKind, ParamSpec};

use crate::App;
use crate::theme::{ACCENT, LINE, MUTED, RAISED, TEXT, WARN, strong};

/// Group of the software settings, shown on the Paramètres page instead of the Configuration.
pub(crate) const SIMULATION_GROUP: &str = "Simulation";
/// Group of the duct network, split per cylinder.
const DUCTS_GROUP: &str = "Conduits";

/// Sub-tab of the ducts category.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub(crate) enum DuctTab {
    /// One row per role, edited on every cylinder at once.
    #[default]
    All,
    /// The elements of one cylinder (0-based).
    Cylinder(usize),
    /// Elements shared by several cylinders.
    Shared,
}

/// A duct parameter with the element it belongs to.
struct DuctParam<'a> {
    spec: &'a ParamSpec,
    owner: DuctOwner,
    /// Element name in the preset (pipe or volume).
    element: String,
    /// `kind.field` of the id (`pipe.length`, `orifice.diameter`…), equal for matching parameters.
    field: String,
}

/// Configuration groups in registry order, without the simulation settings.
pub(crate) fn config_groups(all: &[ParamSpec]) -> Vec<&'static str> {
    let mut groups: Vec<&'static str> = Vec::new();
    for s in all {
        if s.group != SIMULATION_GROUP && !groups.contains(&s.group) {
            groups.push(s.group);
        }
    }
    groups
}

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

    /// Makes sure the selected group exists; returns the configuration groups.
    fn select_group(&mut self, all: &[ParamSpec]) -> Vec<&'static str> {
        let groups = config_groups(all);
        if self.settings_filter.is_none_or(|g| !groups.contains(&g)) {
            self.settings_filter = groups.first().copied();
        }
        groups
    }

    /// Search field and apply button.
    fn settings_tools(&mut self, ui: &mut egui::Ui, search_w: f32) {
        use egui_phosphor::regular as ic;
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
        ui.add(egui::TextEdit::singleline(&mut self.settings_search).hint_text(format!("{}  rechercher un réglage", ic::MAGNIFYING_GLASS)).desired_width(search_w));
    }

    /// Error and precision notices above the rows.
    fn settings_notices(&self, ui: &mut egui::Ui) {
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
    }

    /// Settings in tabs, one per configuration group, laid out in columns across the pane. A search
    /// across every group replaces the tab content while the query is not empty.
    pub(crate) fn settings_panel(&mut self, ui: &mut egui::Ui) {
        let all: Vec<ParamSpec> = params::registry(&self.cfg);
        let groups = self.select_group(&all);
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
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| self.settings_tools(ui, 190.0));
        });
        rule(ui);
        self.settings_notices(ui);
        let cols = ((ui.available_width() / 340.0).floor() as usize).clamp(1, 4);
        egui::ScrollArea::vertical().id_salt("settings_body").auto_shrink([false, false]).show(ui, |ui| {
            if query.is_empty() {
                let g = self.settings_filter.unwrap_or_default();
                self.group_body(ui, &all, g, cols);
            } else {
                self.search_body(ui, &all, &query, cols);
            }
            ui.add_space(4.0);
            ui.small(egui::RichText::new(format!("{} : demande « Appliquer » (reconstruction à froid).", egui_phosphor::regular::ARROWS_CLOCKWISE)).color(MUTED));
        });
    }

    /// Settings as a vertical list of categories; the selected one opens in place with its
    /// parameters in one column (home page).
    pub(crate) fn settings_vertical(&mut self, ui: &mut egui::Ui) {
        let all: Vec<ParamSpec> = params::registry(&self.cfg);
        let groups = self.select_group(&all);
        let query = self.settings_search.to_lowercase();
        ui.horizontal(|ui| {
            let w = (ui.available_width() - 110.0).max(80.0);
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| self.settings_tools(ui, w));
        });
        rule(ui);
        self.settings_notices(ui);
        egui::ScrollArea::vertical().id_salt("settings_vertical").auto_shrink([false, false]).show(ui, |ui| {
            if !query.is_empty() {
                self.search_body(ui, &all, &query, 1);
                return;
            }
            for g in groups {
                let open = self.settings_filter == Some(g);
                let n = all.iter().filter(|s| s.group == g).count();
                if category_row(ui, group_icon(g), g, n, open).clicked() {
                    self.settings_filter = Some(g);
                }
                if open {
                    ui.add_space(2.0);
                    egui::Frame::new().inner_margin(egui::Margin { left: 10, right: 2, top: 0, bottom: 6 }).show(ui, |ui| {
                        self.group_body(ui, &all, g, 1);
                    });
                }
            }
        });
    }

    /// Simulation settings (Paramètres page): the rows of the simulation group above its sheet.
    pub(crate) fn pane_sim_settings(&mut self, ui: &mut egui::Ui) {
        let all: Vec<ParamSpec> = params::registry(&self.cfg);
        ui.horizontal(|ui| {
            ui.label(egui::RichText::new("Calcul de la simulation").font(strong(14.0)).color(TEXT));
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                use egui_phosphor::regular as ic;
                if ui
                    .add_enabled(self.rebuild_pending, egui::Button::new(egui::RichText::new(format!("{}  Appliquer", ic::ARROWS_CLOCKWISE)).color(if self.rebuild_pending { WARN } else { MUTED })))
                    .clicked()
                {
                    self.rebuild();
                }
            });
        });
        rule(ui);
        self.settings_notices(ui);
        let specs: Vec<&ParamSpec> = all.iter().filter(|s| s.group == SIMULATION_GROUP).collect();
        self.rows(ui, &specs, 1, false);
        ui.add_space(8.0);
        let hl = self.highlight();
        let _ = crate::blueprint::sheet(ui, &self.cfg, SIMULATION_GROUP, hl.as_ref().map(|(id, s)| crate::blueprint::Highlight { id, strength: *s }), self.started.elapsed().as_secs_f64());
    }

    /// Last touched parameter and its fading highlight strength.
    pub(crate) fn highlight(&self) -> Option<(String, f32)> {
        self.param_touch.as_ref().map(|(id, at)| {
            let age = at.elapsed().as_secs_f32();
            (id.clone(), (1.0 - (age - 0.25).max(0.0) / 1.5).clamp(0.0, 1.0))
        })
    }

    /// Parameters of one group (the ducts with their per-cylinder sub-tabs).
    fn group_body(&mut self, ui: &mut egui::Ui, all: &[ParamSpec], group: &str, cols: usize) {
        if group == DUCTS_GROUP && self.cfg.cylinders.len() > 1 && self.cfg.ducts.is_some() {
            self.ducts_body(ui, all, cols);
            return;
        }
        let specs: Vec<&ParamSpec> = all.iter().filter(|s| s.group == group).collect();
        self.rows(ui, &specs, cols, false);
    }

    /// Search results across every configuration group.
    fn search_body(&mut self, ui: &mut egui::Ui, all: &[ParamSpec], query: &str, cols: usize) {
        let specs: Vec<&ParamSpec> = all
            .iter()
            .filter(|s| s.group != SIMULATION_GROUP)
            .filter(|s| s.label.to_lowercase().contains(query) || s.tooltip.to_lowercase().contains(query) || s.group.to_lowercase().contains(query))
            .collect();
        if specs.is_empty() {
            ui.label(egui::RichText::new("Aucun réglage ne correspond.").color(MUTED));
            return;
        }
        self.rows(ui, &specs, cols, true);
    }

    /// Parameter rows in columns; applies the edited value and records the touched parameter.
    fn rows(&mut self, ui: &mut egui::Ui, specs: &[&ParamSpec], cols: usize, show_group: bool) {
        if specs.is_empty() {
            return;
        }
        let cols = cols.clamp(1, specs.len());
        let per = specs.len().div_ceil(cols);
        let mut change: Option<(String, f64)> = None;
        let mut touch: Option<String> = None;
        ui.columns(cols, |columns| {
            for (c, ui) in columns.iter_mut().enumerate() {
                for s in specs.iter().skip(c * per).take(per) {
                    let (v, touched) = param_row(ui, &self.cfg, s, show_group);
                    if let Some(v) = v {
                        change = Some((s.id.clone(), v));
                    }
                    if touched {
                        touch = Some(s.id.clone());
                    }
                }
            }
        });
        if let Some(id) = touch {
            self.param_touch = Some((id, std::time::Instant::now()));
        }
        if let Some((id, v)) = change {
            self.apply_param(&id, v);
        }
    }

    /// Duct parameters with sub-tabs: every cylinder at once, one cylinder, shared elements.
    fn ducts_body(&mut self, ui: &mut egui::Ui, all: &[ParamSpec], cols: usize) {
        let n_cyl = self.cfg.cylinders.len();
        let Some(d) = self.cfg.ducts.as_ref() else { return };
        let own = d.ownership(n_cyl);
        let items: Vec<DuctParam> = all
            .iter()
            .filter(|s| s.group == DUCTS_GROUP)
            .filter_map(|s| {
                let (kind, rest) = s.id.split_once('.')?;
                let (name, field) = rest.rsplit_once('.')?;
                let owner = match kind {
                    "volume" => *own.volumes.get(d.volumes.iter().position(|v| v.name == name)?)?,
                    _ => *own.pipes.get(d.pipes.iter().position(|p| p.name == name)?)?,
                };
                Some(DuctParam { spec: s, owner, element: name.to_string(), field: format!("{kind}.{field}") })
            })
            .collect();
        let has_shared = items.iter().any(|i| i.owner == DuctOwner::Shared);
        if matches!(self.duct_tab, DuctTab::Cylinder(c) if c >= n_cyl) || (self.duct_tab == DuctTab::Shared && !has_shared) {
            self.duct_tab = DuctTab::All;
        }
        // Sub-tabs.
        ui.horizontal_wrapped(|ui| {
            ui.spacing_mut().item_spacing.x = 2.0;
            let mut tab = |ui: &mut egui::Ui, t: DuctTab, label: String| {
                if ui.selectable_label(self.duct_tab == t, label).clicked() {
                    self.duct_tab = t;
                }
            };
            tab(ui, DuctTab::All, "Tous les cylindres".into());
            for c in 0..n_cyl {
                tab(ui, DuctTab::Cylinder(c), format!("Cyl. {}", c + 1));
            }
            if has_shared {
                tab(ui, DuctTab::Shared, "Commun".into());
            }
        });
        ui.add_space(2.0);
        match self.duct_tab {
            DuctTab::Cylinder(c) => {
                let specs: Vec<&ParamSpec> = items.iter().filter(|i| matches!(i.owner, DuctOwner::Cylinder { cylinder, .. } if cylinder == c)).map(|i| i.spec).collect();
                if specs.is_empty() {
                    ui.label(egui::RichText::new("Aucun conduit propre à ce cylindre.").color(MUTED));
                }
                self.rows(ui, &specs, cols, false);
            }
            DuctTab::Shared => {
                let specs: Vec<&ParamSpec> = items.iter().filter(|i| i.owner == DuctOwner::Shared).map(|i| i.spec).collect();
                self.rows(ui, &specs, cols, false);
            }
            DuctTab::All => self.ducts_all_rows(ui, &items, cols),
        }
    }

    /// One row per (role, field): shows the first cylinder's value, sets every cylinder's.
    fn ducts_all_rows(&mut self, ui: &mut egui::Ui, items: &[DuctParam], cols: usize) {
        // Rows in first-appearance order.
        let mut keys: Vec<(DuctRole, String)> = Vec::new();
        for i in items {
            if let DuctOwner::Cylinder { role, .. } = i.owner {
                let k = (role, i.field.clone());
                if !keys.contains(&k) {
                    keys.push(k);
                }
            }
        }
        if keys.is_empty() {
            ui.label(egui::RichText::new("Aucun conduit propre aux cylindres : voir « Commun ».").color(MUTED));
            return;
        }
        let cols = cols.clamp(1, keys.len());
        let per = keys.len().div_ceil(cols);
        let mut change: Option<(Vec<String>, f64)> = None;
        let mut touch: Option<String> = None;
        let cfg = &self.cfg;
        ui.columns(cols, |columns| {
            for (c, ui) in columns.iter_mut().enumerate() {
                for (role, field) in keys.iter().skip(c * per).take(per) {
                    let mut members: Vec<(usize, &DuctParam)> = items
                        .iter()
                        .filter_map(|i| match i.owner {
                            DuctOwner::Cylinder { cylinder, role: r } if r == *role && i.field == *field => Some((cylinder, i)),
                            _ => None,
                        })
                        .collect();
                    members.sort_by_key(|m| m.0);
                    let Some(first) = members.first().map(|m| m.1) else { continue };
                    let s = first.spec;
                    let values: Vec<(usize, f64)> = members.iter().filter_map(|(c, i)| params::get(cfg, &i.spec.id).map(|v| (*c, v))).collect();
                    let v0 = values.first().map(|v| v.1).unwrap_or(0.0);
                    let differ = values.iter().any(|(_, v)| (v - v0).abs() > 1e-9 * v0.abs().max(1e-9));
                    let side = if role.exhaust { "Éch." } else { "Adm." };
                    let field_label = s.label.rsplit_once(" : ").map(|x| x.1).unwrap_or(&s.label);
                    let base = trim_cylinder_number(&first.element);
                    let mut label = format!("{side} {base} : {field_label}");
                    if differ {
                        label.push_str("  ≠");
                    }
                    let mut tip = format!("{} cylindres. ", members.len());
                    if differ {
                        tip.push_str("Valeurs différentes : ");
                        for (c, v) in &values {
                            tip.push_str(&format!("cyl. {} = {:.1} {}  ", c + 1, s.to_display(*v), s.unit));
                        }
                        tip.push_str("\nUne modification donne la même valeur à tous.");
                    } else {
                        tip.push_str("Une modification s'applique à tous.");
                    }
                    let (v, touched) = value_row(ui, s, v0, &label, &tip);
                    if let Some(v) = v {
                        change = Some((members.iter().map(|m| m.1.spec.id.clone()).collect(), v));
                    }
                    if touched {
                        touch = Some(s.id.clone());
                    }
                }
            }
        });
        if let Some(id) = touch {
            self.param_touch = Some((id, std::time::Instant::now()));
        }
        if let Some((ids, v)) = change {
            for id in ids {
                self.apply_param(&id, v);
            }
        }
    }
}

/// Element name without the trailing cylinder number (`runner3` → `runner`).
fn trim_cylinder_number(name: &str) -> &str {
    let t = name.trim_end_matches(|c: char| c.is_ascii_digit()).trim_end_matches(['_', '-', ' ']);
    if t.is_empty() { name } else { t }
}

/// Horizontal rule across the pane.
fn rule(ui: &mut egui::Ui) {
    let (r, _) = ui.allocate_exact_size(egui::vec2(ui.available_width(), 1.0), egui::Sense::hover());
    ui.painter().rect_filled(r, 0.0, LINE);
}

/// Icon of a parameter group.
pub(crate) fn group_icon(group: &str) -> &'static str {
    use egui_phosphor::regular as ic;
    match group {
        "Commande et mélange" => ic::STEERING_WHEEL,
        "Allumage" => ic::LIGHTNING,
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

/// One category of the vertical list: icon, name, count and an open/closed chevron; accent bar
/// on the left when open.
fn category_row(ui: &mut egui::Ui, icon: &str, label: &str, count: usize, open: bool) -> egui::Response {
    use egui_phosphor::regular as ic;
    let (r, resp) = ui.allocate_exact_size(egui::vec2(ui.available_width(), 32.0), egui::Sense::click());
    let p = ui.painter_at(r);
    if open {
        p.rect_filled(r, 4.0, ACCENT.gamma_multiply(0.10));
        p.rect_filled(egui::Rect::from_min_max(r.min, egui::pos2(r.min.x + 3.0, r.max.y)), 1.0, ACCENT);
    } else if resp.hovered() {
        p.rect_filled(r, 4.0, RAISED);
    }
    let col = if open { ACCENT } else if resp.hovered() { TEXT } else { Color32::from_rgb(196, 205, 220) };
    p.text(egui::pos2(r.min.x + 18.0, r.center().y), egui::Align2::CENTER_CENTER, icon, egui::FontId::proportional(16.0), col);
    p.text(egui::pos2(r.min.x + 34.0, r.center().y), egui::Align2::LEFT_CENTER, label, strong(13.5), col);
    p.text(egui::pos2(r.max.x - 28.0, r.center().y), egui::Align2::RIGHT_CENTER, count.to_string(), egui::FontId::proportional(12.0), MUTED);
    p.text(egui::pos2(r.max.x - 12.0, r.center().y), egui::Align2::CENTER_CENTER, if open { ic::CARET_DOWN } else { ic::CARET_RIGHT }, egui::FontId::proportional(13.0), MUTED);
    resp.on_hover_cursor(egui::CursorIcon::PointingHand)
}

/// One parameter: label (with the rebuild mark), value editor with its unit. Returns the new SI value
/// and whether the row is hovered or being edited.
fn param_row(ui: &mut egui::Ui, cfg: &sim_core::engine::config::EngineConfig, s: &ParamSpec, show_group: bool) -> (Option<f64>, bool) {
    let Some(si) = params::get(cfg, &s.id) else {
        return (None, false);
    };
    let label = if show_group { format!("{} · {}", s.group, s.label) } else { s.label.clone() };
    value_row(ui, s, si, &label, &s.tooltip)
}

/// A row editing `si` with the bounds and unit of `s` under a given label.
fn value_row(ui: &mut egui::Ui, s: &ParamSpec, si: f64, label: &str, tooltip: &str) -> (Option<f64>, bool) {
    let mut d = s.to_display(si);
    let (a, b) = (s.to_display(s.min), s.to_display(s.max));
    let (lo, hi) = (a.min(b), a.max(b));
    let mark = if s.apply == ApplyKind::Rebuild { format!("  {}", egui_phosphor::regular::ARROWS_CLOCKWISE) } else { String::new() };
    let label = format!("{label}{mark}");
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
        let resp = ui.add_sized([w, 22.0], drag).on_hover_text(format!("{tooltip}\nIntervalle : {lo:.3} à {hi:.3} {}", s.unit));
        active = resp.hovered() || resp.dragged() || resp.has_focus();
        if resp.changed() {
            out = Some(s.clamp(s.from_display(d)));
        }
    });
    let hovered = row.contains_pointer();
    row.on_hover_text(tooltip);
    (out, active || hovered)
}
