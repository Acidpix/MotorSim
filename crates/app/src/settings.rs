//! Settings generated from the parameter registry (architecture §9): a vertical list of categories,
//! per-cylinder sub-tabs for the ducts, and the simulation settings of the Paramètres page.

use sim_core::{t, tf};
use eframe::egui::{self, Color32};
use sim_audio::model::ModelCommand;
use sim_core::engine::ducts::{DuctOwner, DuctRole};
use sim_core::params::{self, ApplyKind, ParamSpec};

use crate::App;
use crate::theme::{accent, line, muted, raised, soft, text, warn, strong};

/// Group of the software settings, shown on the Paramètres page instead of the Configuration.
pub(crate) const SIMULATION_GROUP: &str = "Simulation";
/// Group of the duct network, split per cylinder.
const DUCTS_GROUP: &str = "Conduits";

/// Page of the software settings (Paramètres).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub(crate) enum PrefPage {
    /// Numerical settings of the simulation.
    #[default]
    Simulation,
    /// Lighting, exposure and display of the 3D view.
    Render3d,
    /// Instruments and sound.
    General,
    /// Keyboard and gamepad.
    Controls,
    /// Interface colours.
    Colors,
}

impl PrefPage {
    /// Menu order.
    pub const ALL: [PrefPage; 5] = [PrefPage::Simulation, PrefPage::Render3d, PrefPage::General, PrefPage::Controls, PrefPage::Colors];

    /// Menu label.
    pub fn label(self) -> &'static str {
        match self {
            PrefPage::Simulation => "Simulation",
            PrefPage::Render3d => t!("Rendu 3D", "3D rendering"),
            PrefPage::General => t!("Général", "General"),
            PrefPage::Controls => t!("Commandes", "Controls"),
            PrefPage::Colors => t!("Couleurs", "Colours"),
        }
    }

    /// Menu icon.
    pub fn icon(self) -> &'static str {
        use egui_phosphor::regular as ic;
        match self {
            PrefPage::Simulation => ic::CPU,
            PrefPage::Render3d => ic::APERTURE,
            PrefPage::General => ic::GEAR_SIX,
            PrefPage::Controls => ic::GAME_CONTROLLER,
            PrefPage::Colors => ic::PALETTE,
        }
    }
}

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
    /// Silencers: settings, adding and removing.
    Silencers,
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
        self.apply_params(vec![(id.to_string(), si)], None);
    }

    /// Applies several parameters together, all or none. With `base`, they apply to that
    /// configuration instead of the current one (start of a drag); the throttle stays the live one.
    pub(crate) fn apply_params(&mut self, values: Vec<(String, f64)>, base: Option<sim_core::engine::config::EngineConfig>) {
        let specs = params::registry(&self.cfg);
        let mut trial = base.unwrap_or_else(|| self.cfg.clone());
        trial.throttle = self.throttle;
        let mut done = Vec::new();
        for (id, si) in values {
            let Some(s) = specs.iter().find(|s| s.id == id) else {
                self.settings_error = Some(tf!("paramètre inconnu : {id}", "unknown parameter: {id}"));
                return;
            };
            let v = s.clamp(si);
            if let Err(e) = params::set(&mut trial, &id, v) {
                self.settings_error = Some(tf!("{} : {e}", "{}: {e}", s.label));
                return;
            }
            if params::get(&self.cfg, &id) != Some(v) {
                done.push((id, v, s.apply));
            }
        }
        self.cfg = trial;
        self.settings_error = None;
        for (id, v, kind) in done {
            match kind {
                ApplyKind::Hot => {
                    if id == "controls.throttle" {
                        self.throttle = v;
                        self.send(ModelCommand::Throttle(v));
                    }
                    if id == "ignition.advance" {
                        self.send(ModelCommand::Advance(v));
                    }
                    self.send(ModelCommand::Param(id, v));
                }
                ApplyKind::Rebuild => self.rebuild_pending = true,
            }
        }
    }

    /// Duct parameter `id` and its counterparts on the other cylinders when « Tous les cylindres » is
    /// selected; `id` alone otherwise.
    pub(crate) fn same_on_all_cylinders(&self, id: String) -> Vec<String> {
        let all = || -> Option<Vec<String>> {
            let d = self.cfg.ducts.as_ref().filter(|_| self.duct_tab == DuctTab::All)?;
            let (kind, rest) = id.split_once('.')?;
            let (name, field) = rest.rsplit_once('.')?;
            let own = d.ownership(self.cfg.cylinders.len());
            let names: Vec<&str> = if kind == "volume" { d.volumes.iter().map(|v| v.name.as_str()).collect() } else if matches!(kind, "pipe" | "orifice") { d.pipes.iter().map(|p| p.name.as_str()).collect() } else { return None };
            let owners = if kind == "volume" { &own.volumes } else { &own.pipes };
            let DuctOwner::Cylinder { role, .. } = owners[names.iter().position(|n| *n == name)?] else { return None };
            Some(
                names
                    .iter()
                    .zip(owners)
                    .filter(|(_, o)| matches!(o, DuctOwner::Cylinder { role: r, .. } if *r == role))
                    .map(|(n, _)| format!("{kind}.{n}.{field}"))
                    .filter(|i| params::get(&self.cfg, i).is_some())
                    .collect(),
            )
        };
        all().unwrap_or_else(|| vec![id.clone()])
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
                egui::Button::new(egui::RichText::new(tf!("{}  Appliquer", "{}  Apply", ic::ARROWS_CLOCKWISE)).color(if self.rebuild_pending { warn() } else { muted() })),
            )
            .on_hover_text(t!("Reconstruit le moteur (démarrage à froid) pour les réglages marqués ⟳.", "Rebuilds the engine (cold start) for the settings marked ⟳."))
            .clicked()
        {
            self.rebuild();
        }
        ui.add(egui::TextEdit::singleline(&mut self.settings_search).hint_text(tf!("{}  rechercher un réglage", "{}  search a setting", ic::MAGNIFYING_GLASS)).desired_width(search_w));
    }

    /// Error and precision notices above the rows.
    fn settings_notices(&self, ui: &mut egui::Ui) {
        if let Some(e) = &self.settings_error {
            ui.colored_label(Color32::RED, e);
        }
        if self.cfg.precision {
            ui.colored_label(
                Color32::LIGHT_BLUE,
                t!("Mode précision : environ 16 fois plus coûteux, le calcul n'est pas en temps réel et le son est haché. \
                 Pour des résultats, utilisez le banc ou l'étude de convergence ; pour observer, le ralenti ou la vitesse maximale.", "Precision mode: about 16 times more expensive, the computation is not real time and the sound breaks up. For results, use the dyno or the convergence study; to observe, use slow motion or maximum speed."),
            );
        }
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
                if category_row(ui, group_icon(g), params::group_label(g), n, open).clicked() {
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

    /// Simulation settings (Paramètres page).
    pub(crate) fn pane_sim_settings(&mut self, ui: &mut egui::Ui) {
        let all: Vec<ParamSpec> = params::registry(&self.cfg);
        ui.horizontal(|ui| {
            ui.label(egui::RichText::new(t!("Calcul de la simulation", "Simulation computing")).font(strong(14.0)).color(text()));
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                use egui_phosphor::regular as ic;
                if ui
                    .add_enabled(self.rebuild_pending, egui::Button::new(egui::RichText::new(tf!("{}  Appliquer", "{}  Apply", ic::ARROWS_CLOCKWISE)).color(if self.rebuild_pending { warn() } else { muted() })))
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
        if group == DUCTS_GROUP && self.cfg.ducts.is_some() {
            self.ducts_body(ui, all, cols);
            return;
        }
        let specs: Vec<&ParamSpec> = all.iter().filter(|s| s.group == group).collect();
        if group != "Architecture" || self.cfg.cylinders.len() < 2 {
            self.rows(ui, &specs, cols, false);
            return;
        }
        let per_cylinder = |s: &&&ParamSpec| s.id.starts_with("crank.") || s.id.starts_with("firing.");
        let (each, main): (Vec<&ParamSpec>, Vec<&ParamSpec>) = specs.iter().partition(|s| per_cylinder(s));
        self.rows(ui, &main, cols, false);
        self.firing_order_row(ui);
        ui.add_space(6.0);
        let (pins, firings): (Vec<&ParamSpec>, Vec<&ParamSpec>) = each.into_iter().partition(|s| s.id.starts_with("crank."));
        for (title, specs) in [(t!("Calage du vilebrequin", "Crank phasing"), pins), (t!("Angles d'allumage", "Firing angles"), firings)] {
            ui.label(egui::RichText::new(title).font(strong(13.5)).color(text()));
            let short: Vec<ParamSpec> = specs.iter().map(|s| ParamSpec { label: tf!("Cylindre {}", "Cylinder {}", s.id.rsplit('.').next().unwrap_or_default()), ..(*s).clone() }).collect();
            self.rows(ui, &short.iter().collect::<Vec<_>>(), 1, false);
            ui.add_space(6.0);
        }
    }

    /// Firing sequence typed as `1-3-4-2`; Enter or a click elsewhere applies it.
    fn firing_order_row(&mut self, ui: &mut egui::Ui) {
        use sim_core::engine::firing;
        let now = firing::sequence(&self.cfg).iter().map(|c| c.to_string()).collect::<Vec<_>>().join("-");
        let id = egui::Id::unique("firing_order");
        let mut typed: String = ui.data(|d| d.get_temp(id)).unwrap_or_else(|| now.clone());
        let label = format!("{}  {}", t!("Ordre d'allumage", "Firing order"), egui_phosphor::regular::ARROWS_CLOCKWISE);
        let mut done = false;
        let mut editing = false;
        let row = crate::ui_kit::row_split(ui, None, &label, 0.5, |ui| {
            let r = ui.add(egui::TextEdit::singleline(&mut typed).desired_width(ui.available_width() - 8.0));
            done = r.lost_focus();
            editing = r.has_focus();
        });
        row.on_hover_text(t!("Numéros des cylindres dans l'ordre où ils s'allument, par exemple 1-3-4-2. Les intervalles entre allumages ne changent pas ; le calage des manetons suit.", "Numbers of the cylinders in the order they fire, for example 1-3-4-2. The intervals between firings do not change; the crank pins follow."));
        if editing {
            ui.data_mut(|d| d.insert_temp(id, typed));
            return;
        }
        ui.data_mut(|d| d.remove::<String>(id));
        if done && typed != now && !ui.input(|i| i.key_pressed(egui::Key::Escape)) {
            // A word that is not a number makes the order invalid, and is reported as such.
            let order: Vec<usize> = typed.split(|c: char| !c.is_alphanumeric()).filter(|s| !s.is_empty()).map(|s| s.parse().unwrap_or(0)).collect();
            match firing::set_sequence(&mut self.cfg, &order) {
                Ok(()) => {
                    self.settings_error = None;
                    self.rebuild_pending = true;
                }
                Err(e) => self.settings_error = Some(e),
            }
        }
    }

    /// Search results across every configuration group.
    fn search_body(&mut self, ui: &mut egui::Ui, all: &[ParamSpec], query: &str, cols: usize) {
        let specs: Vec<&ParamSpec> = all
            .iter()
            .filter(|s| s.group != SIMULATION_GROUP)
            .filter(|s| s.label.to_lowercase().contains(query) || s.tooltip.to_lowercase().contains(query) || params::group_label(s.group).to_lowercase().contains(query))
            .collect();
        if specs.is_empty() {
            ui.label(egui::RichText::new(t!("Aucun réglage ne correspond.", "No matching setting.")).color(muted()));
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
            .filter(|s| s.group == DUCTS_GROUP && !s.id.starts_with("silencer."))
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
            if n_cyl == 1 {
                tab(ui, DuctTab::All, t!("Conduits", "Ducts").into());
            } else {
                tab(ui, DuctTab::All, t!("Tous les cylindres", "All cylinders").into());
                for c in 0..n_cyl {
                    tab(ui, DuctTab::Cylinder(c), tf!("Cyl. {}", "Cyl. {}", c + 1));
                }
                if has_shared {
                    tab(ui, DuctTab::Shared, t!("Commun", "Shared").into());
                }
            }
            tab(ui, DuctTab::Silencers, tf!("Silencieux ({})", "Silencers ({})", d.perforates.len()));
        });
        ui.add_space(2.0);
        match self.duct_tab {
            DuctTab::Cylinder(c) => {
                let specs: Vec<&ParamSpec> = items.iter().filter(|i| matches!(i.owner, DuctOwner::Cylinder { cylinder, .. } if cylinder == c)).map(|i| i.spec).collect();
                if specs.is_empty() {
                    ui.label(egui::RichText::new(t!("Aucun conduit propre à ce cylindre.", "No duct belongs to this cylinder alone.")).color(muted()));
                }
                self.rows(ui, &specs, cols, false);
            }
            DuctTab::Shared => {
                let specs: Vec<&ParamSpec> = items.iter().filter(|i| i.owner == DuctOwner::Shared).map(|i| i.spec).collect();
                self.rows(ui, &specs, cols, false);
            }
            DuctTab::All if n_cyl == 1 => {
                let specs: Vec<&ParamSpec> = items.iter().map(|i| i.spec).collect();
                self.rows(ui, &specs, cols, false);
            }
            DuctTab::All => self.ducts_all_rows(ui, &items, cols),
            DuctTab::Silencers => self.silencers_body(ui, all),
        }
    }

    /// Silencers of the exhaust: one block each with its settings, then the choice of a place for a
    /// new one.
    fn silencers_body(&mut self, ui: &mut egui::Ui, all: &[ParamSpec]) {
        use egui_phosphor::regular as ic;
        use sim_core::engine::ducts::PerforateTarget;
        let Some(d) = self.cfg.ducts.as_ref() else { return };
        // (core name, parameter ids)
        let blocks: Vec<(String, Vec<String>)> = d
            .perforates
            .iter()
            .map(|f| {
                let n = &d.pipes[f.pipe].name;
                let mut ids = vec![format!("pipe.{n}.length"), format!("pipe.{n}.diameter")];
                if let PerforateTarget::Volume(v) = f.target {
                    ids.push(format!("volume.{}.volume", d.volumes[v].name));
                }
                ids.extend(["porosity", "fibre", "resistivity", "thickness"].map(|k| format!("silencer.{n}.{k}")));
                (n.clone(), ids)
            })
            .collect();
        let sites: Vec<String> = d.silencer_sites().iter().map(|s| d.pipes[s.0].name.clone()).collect();
        let names = |id: &str| match id.rsplit('.').next().unwrap_or_default() {
            "length" => t!("Longueur", "Length"),
            "diameter" => t!("Diamètre du tube", "Tube diameter"),
            "volume" => t!("Volume de l'enveloppe", "Shell volume"),
            "porosity" => t!("Perforation du tube", "Tube perforation"),
            "fibre" => t!("Laine absorbante", "Absorbing wool"),
            "resistivity" => t!("Densité de la laine", "Wool density"),
            _ => t!("Épaisseur de laine", "Wool thickness"),
        };
        if blocks.is_empty() {
            ui.label(egui::RichText::new(t!("Aucun silencieux : l'échappement est libre.", "No silencer: the exhaust is open.")).color(muted()));
        }
        for (k, (name, ids)) in blocks.iter().enumerate() {
            egui::Frame::new().stroke(egui::Stroke::new(1.0_f32, line())).corner_radius(crate::theme::BUTTON_RADIUS).inner_margin(8).show(ui, |ui| {
                ui.label(egui::RichText::new(format!("{}  {name}", ic::SPEAKER_LOW)).font(strong(13.5)).color(text()));
                let specs: Vec<ParamSpec> = ids.iter().filter_map(|id| all.iter().find(|s| s.id == *id)).map(|s| ParamSpec { label: names(&s.id).into(), ..s.clone() }).collect();
                self.rows(ui, &specs.iter().collect::<Vec<_>>(), 1, false);
                ui.add_space(4.0);
                ui.horizontal_wrapped(|ui| {
                    if ui.button(t!("Remplacer par un tube", "Replace by a tube")).on_hover_text(t!("Le silencieux devient un tube lisse de la même longueur : l'accord de l'échappement ne change pas.", "The silencer becomes a plain tube of the same length: the exhaust tuning does not change.")).clicked() {
                        self.edit_ducts(|d, n| d.remove_silencer(k, false, n));
                    }
                    if ui.button(tf!("{}  Supprimer", "{}  Remove", ic::TRASH)).on_hover_text(t!("Enlève aussi le tube : l'échappement raccourcit d'autant.", "Removes the tube too: the exhaust gets shorter by as much.")).clicked() {
                        self.edit_ducts(|d, n| d.remove_silencer(k, true, n));
                    }
                });
            });
            ui.add_space(4.0);
        }
        ui.add_space(4.0);
        ui.label(egui::RichText::new(t!("Ajouter un silencieux", "Add a silencer")).font(strong(13.5)).color(text()));
        let Some(last) = sites.last() else {
            ui.label(egui::RichText::new(t!("Aucun conduit d'échappement libre hors de la culasse.", "No free exhaust pipe outside the cylinder head.")).color(muted()));
            return;
        };
        let mut site = self.silencer_site.clone().filter(|s| sites.contains(s)).unwrap_or_else(|| last.clone());
        egui::ComboBox::from_id_salt("silencer_site").selected_text(&site).width(190.0).show_ui(ui, |ui| {
            for s in &sites {
                ui.selectable_value(&mut site, s.clone(), s);
            }
        });
        let pipe = |d: &sim_core::engine::ducts::DuctSystem| d.pipes.iter().position(|p| p.name == site).unwrap_or(usize::MAX);
        let mut done = false;
        ui.horizontal_wrapped(|ui| {
            if ui.button(tf!("{}  Insérer après", "{}  Insert after", ic::PLUS)).on_hover_text(t!("Ajoute un silencieux de 420 mm et 6 L à la sortie de ce conduit.", "Adds a silencer of 420 mm and 6 L at the end of this pipe.")).clicked() {
                self.edit_ducts(|d, n| d.insert_silencer(pipe(d), n).map(|_| ()));
                done = true;
            }
            if ui.button(t!("Transformer ce conduit", "Convert this pipe")).on_hover_text(t!("Ce conduit est perforé et entouré d'une enveloppe : la longueur de l'échappement ne change pas.", "This pipe is perforated and wrapped in a shell: the length of the exhaust does not change.")).clicked() {
                self.edit_ducts(|d, n| d.silence_pipe(pipe(d), n));
                done = true;
            }
        });
        self.silencer_site = (!done).then_some(site);
    }

    /// Changes the duct network itself; needs a rebuild. An invalid change leaves it as it was.
    fn edit_ducts(&mut self, f: impl FnOnce(&mut sim_core::engine::ducts::DuctSystem, usize) -> Result<(), sim_core::preset::PresetError>) {
        let n = self.cfg.cylinders.len();
        let Some(mut d) = self.cfg.ducts.clone() else { return };
        match f(&mut d, n).and_then(|()| self.cfg.set_ducts(d)) {
            Ok(()) => {
                self.settings_error = None;
                self.rebuild_pending = true;
            }
            Err(e) => self.settings_error = Some(e.to_string()),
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
            ui.label(egui::RichText::new(t!("Aucun conduit propre aux cylindres : voir « Commun ».", "No duct belongs to a single cylinder: see “Shared”.")).color(muted()));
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
                    let side = if role.exhaust { t!("Éch.", "Exh.") } else { t!("Adm.", "Int.") };
                    let field_label = s.label.rsplit_once(t!(" : ", ": ")).map(|x| x.1).unwrap_or(&s.label);
                    let base = trim_cylinder_number(&first.element);
                    let mut label = tf!("{side} {base} : {field_label}", "{side} {base}: {field_label}");
                    if differ {
                        label.push_str("  ≠");
                    }
                    let mut tip = tf!("{} cylindres. ", "{} cylinders. ", members.len());
                    if differ {
                        tip.push_str(t!("Valeurs différentes : ", "Different values: "));
                        for (c, v) in &values {
                            tip.push_str(&tf!("cyl. {} = {:.1} {}  ", "cyl. {} = {:.1} {}  ", c + 1, s.to_display(*v), s.unit));
                        }
                        tip.push_str(t!("\nUne modification donne la même valeur à tous.", "\nA change gives the same value to all."));
                    } else {
                        tip.push_str(t!("Une modification s'applique à tous.", "A change applies to all."));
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
    ui.painter().rect_filled(r, 0.0, line());
}

/// Icon of a parameter group.
pub(crate) fn group_icon(group: &str) -> &'static str {
    use egui_phosphor::regular as ic;
    match group {
        "Architecture" => ic::ENGINE,
        "Carburant" => ic::GAS_PUMP,
        "Allumage" => ic::LIGHTNING,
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
        "Calculateur" => ic::CIRCUITRY,
        _ => ic::SLIDERS_HORIZONTAL,
    }
}

/// One category of the vertical list: icon, name, count and an open/closed chevron; accent bar
/// on the left when open.
fn category_row(ui: &mut egui::Ui, icon: &str, label: &str, count: usize, open: bool) -> egui::Response {
    use egui_phosphor::regular as ic;
    let (r, resp) = ui.allocate_exact_size(egui::vec2(ui.available_width(), 32.0), egui::Sense::click());
    let p = ui.painter_at(r);
    if open {
        p.rect_filled(r, 4.0, accent().gamma_multiply(0.10));
        p.rect_filled(egui::Rect::from_min_max(r.min, egui::pos2(r.min.x + 3.0, r.max.y)), 1.0, accent());
    } else if resp.hovered() {
        p.rect_filled(r, 4.0, raised());
    }
    let col = if open { accent() } else if resp.hovered() { text() } else { soft() };
    p.text(egui::pos2(r.min.x + 18.0, r.center().y), egui::Align2::CENTER_CENTER, icon, egui::FontId::proportional(16.0), col);
    p.text(egui::pos2(r.min.x + 34.0, r.center().y), egui::Align2::LEFT_CENTER, label, strong(13.5), col);
    p.text(egui::pos2(r.max.x - 28.0, r.center().y), egui::Align2::RIGHT_CENTER, count.to_string(), egui::FontId::proportional(12.0), muted());
    p.text(egui::pos2(r.max.x - 12.0, r.center().y), egui::Align2::CENTER_CENTER, if open { ic::CARET_DOWN } else { ic::CARET_RIGHT }, egui::FontId::proportional(13.0), muted());
    resp.on_hover_cursor(egui::CursorIcon::PointingHand)
}

/// One parameter: label (with the rebuild mark), value editor with its unit. Returns the new SI value
/// and whether the row is hovered or being edited.
fn param_row(ui: &mut egui::Ui, cfg: &sim_core::engine::config::EngineConfig, s: &ParamSpec, show_group: bool) -> (Option<f64>, bool) {
    let Some(si) = params::get(cfg, &s.id) else {
        return (None, false);
    };
    let label = if show_group { format!("{} · {}", params::group_label(s.group), s.label) } else { s.label.clone() };
    value_row(ui, s, si, &label, &s.tooltip)
}

/// A row editing `si` with the bounds and unit of `s` under a given label.
fn value_row(ui: &mut egui::Ui, s: &ParamSpec, si: f64, label: &str, tooltip: &str) -> (Option<f64>, bool) {
    if crate::blueprint::is_switch(s) {
        let mut on = si >= 0.5;
        let mut out = None;
        let label = label.replace(" (0/1)", "") + &if s.apply == ApplyKind::Rebuild { format!("  {}", egui_phosphor::regular::ARROWS_CLOCKWISE) } else { String::new() };
        let row = crate::ui_kit::row_split(ui, None, &label, 0.82, |ui| {
            if ui.checkbox(&mut on, "").changed() {
                out = Some(if on { 1.0 } else { 0.0 });
            }
        });
        let hovered = row.contains_pointer();
        row.on_hover_text(tooltip);
        return (out, hovered);
    }
    // Named values, and the number of cylinders: a list, so that no intermediate engine is built on the way.
    let listed: Vec<(f64, String)> = if s.id == "engine.cylinders" {
        (s.min as usize..=s.max as usize).map(|n| (n as f64, n.to_string())).collect()
    } else {
        s.choices.iter().enumerate().map(|(i, c)| (s.min + i as f64, c.to_string())).collect()
    };
    if !listed.is_empty() {
        let mut out = None;
        let label = format!("{label}  {}", egui_phosphor::regular::ARROWS_CLOCKWISE);
        let row = crate::ui_kit::row_split(ui, None, &label, 0.56, |ui| {
            let now = listed.iter().find(|c| c.0 == si.round()).map_or("—", |c| c.1.as_str());
            egui::ComboBox::from_id_salt(("choice", &s.id)).selected_text(now).width(ui.available_width() - 8.0).show_ui(ui, |ui| {
                for (v, name) in &listed {
                    if ui.selectable_label(*v == si.round(), name).clicked() && *v != si.round() {
                        out = Some(*v);
                    }
                }
            });
        });
        let hovered = row.contains_pointer();
        row.on_hover_text(tooltip);
        return (out, hovered);
    }
    let mut d = s.to_display(si);
    let (a, b) = (s.to_display(s.min), s.to_display(s.max));
    let (lo, hi) = (a.min(b), a.max(b));
    let mark = if s.apply == ApplyKind::Rebuild { format!("  {}", egui_phosphor::regular::ARROWS_CLOCKWISE) } else { String::new() };
    let label = format!("{label}{mark}");
    let mut out = None;
    let mut active = false;
    let row = crate::ui_kit::row_split(ui, None, &label, 0.6, |ui| {
        let w = ui.available_width().min(150.0);
        let drag = if s.integer {
            egui::DragValue::new(&mut d).range(lo..=hi).speed(0.1).fixed_decimals(0)
        } else {
            egui::DragValue::new(&mut d).range(lo..=hi).speed(((hi - lo) / 400.0).max(1e-9)).max_decimals(3)
        }
        .suffix(if s.unit.is_empty() { String::new() } else { format!(" {}", s.unit) });
        let resp = ui.add_sized([w, 22.0], drag).on_hover_text(tf!("{tooltip}\nIntervalle : {lo:.3} à {hi:.3} {}", "{tooltip}\nRange: {lo:.3} to {hi:.3} {}", s.unit));
        active = resp.hovered() || resp.dragged() || resp.has_focus();
        if resp.changed() {
            out = Some(s.clamp(s.from_display(d)));
        }
    });
    let hovered = row.contains_pointer();
    row.on_hover_text(tooltip);
    (out, active || hovered)
}
