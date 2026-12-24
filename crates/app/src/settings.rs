//! Settings panel generated from the parameter registry (architecture §9).

use eframe::egui::{self, Color32};
use sim_audio::model::ModelCommand;
use sim_core::params::{self, ApplyKind, ParamSpec};

use crate::App;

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

    pub(crate) fn settings_panel(&mut self, ui: &mut egui::Ui) {
        ui.horizontal(|ui| {
            ui.label("🔍");
            ui.add(
                egui::TextEdit::singleline(&mut self.settings_search)
                    .hint_text("rechercher un réglage")
                    .desired_width(220.0),
            );
            if let Some(g) = self.settings_filter {
                if ui
                    .button(format!("{g}  ✕"))
                    .on_hover_text("Afficher tous les groupes")
                    .clicked()
                {
                    self.settings_filter = None;
                }
            }
        });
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
        if self.rebuild_pending {
            ui.colored_label(
                Color32::YELLOW,
                "Des paramètres demandent une reconstruction du moteur.",
            );
        }
        if ui
            .add_enabled(
                self.rebuild_pending,
                egui::Button::new("Appliquer (reconstruit le moteur)"),
            )
            .clicked()
        {
            self.rebuild();
        }
        ui.separator();
        let query = self.settings_search.to_lowercase();
        let specs: Vec<ParamSpec> = params::registry(&self.cfg)
            .into_iter()
            .filter(|s| self.settings_filter.is_none_or(|g| s.group == g))
            .filter(|s| {
                query.is_empty()
                    || s.label.to_lowercase().contains(&query)
                    || s.tooltip.to_lowercase().contains(&query)
                    || s.group.to_lowercase().contains(&query)
            })
            .collect();
        let mut groups: Vec<&'static str> = Vec::new();
        for s in &specs {
            if !groups.contains(&s.group) {
                groups.push(s.group);
            }
        }
        let mut change: Option<(String, f64)> = None;
        for g in groups {
            let open = self.settings_filter.is_some() || !query.is_empty();
            egui::CollapsingHeader::new(g)
                .default_open(open)
                .open(if open { Some(true) } else { None })
                .show(ui, |ui| {
                    for s in specs.iter().filter(|s| s.group == g) {
                        let Some(si) = params::get(&self.cfg, &s.id) else {
                            continue;
                        };
                        let mut d = s.to_display(si);
                        let (a, b) = (s.to_display(s.min), s.to_display(s.max));
                        let (lo, hi) = (a.min(b), a.max(b));
                        ui.horizontal(|ui| {
                            let mark = if s.apply == ApplyKind::Rebuild {
                                " ⟳"
                            } else {
                                ""
                            };
                            ui.label(format!("{}{mark}", s.label));
                            let resp = if s.integer {
                                ui.add(
                                    egui::DragValue::new(&mut d)
                                        .range(lo..=hi)
                                        .speed(0.1)
                                        .fixed_decimals(0)
                                        .suffix(format!(" {}", s.unit)),
                                )
                            } else {
                                let speed = ((hi - lo) / 400.0).max(1e-9);
                                ui.add(
                                    egui::DragValue::new(&mut d)
                                        .range(lo..=hi)
                                        .speed(speed)
                                        .max_decimals(3)
                                        .suffix(format!(" {}", s.unit)),
                                )
                            };
                            let resp = resp.on_hover_text(format!(
                                "{}\nIntervalle : {lo:.3} à {hi:.3} {}",
                                s.tooltip, s.unit
                            ));
                            if resp.changed() {
                                change = Some((s.id.clone(), s.clamp(s.from_display(d))));
                            }
                        });
                    }
                });
        }
        if let Some((id, v)) = change {
            self.apply_param(&id, v);
        }
        ui.separator();
        ui.small("⟳ : demande « Appliquer » (reconstruction à froid).");
    }
}
