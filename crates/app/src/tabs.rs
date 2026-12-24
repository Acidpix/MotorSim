//! Central tabs: engine views, cycle plots, bench, sound (architecture §9).

use sim_core::{t, tf};
use eframe::egui;

use crate::bench::{self, Bench, ConvergenceJob};
use crate::view2d::{self, ColorBy};
use crate::{App, plots};

impl App {
    pub(crate) fn tab_engine(&mut self, ui: &mut egui::Ui) {
        ui.horizontal(|ui| {
            ui.label(t!("Couleur des gaz :", "Gas colour:"));
            ui.selectable_value(&mut self.view.color_by, ColorBy::Temperature, t!("température", "temperature"));
            ui.selectable_value(&mut self.view.color_by, ColorBy::Pressure, t!("pression", "pressure"));
            ui.selectable_value(&mut self.view.color_by, ColorBy::Composition, "composition");
            ui.checkbox(&mut self.view.wall_temperatures, t!("parois en température", "walls by temperature"));
        });
        let (Some(h), Some(t)) = (&self.host, &self.telemetry) else {
            ui.label(t!("En attente de la simulation…", "Waiting for the simulation…"));
            return;
        };
        let (geom, snap, opts) = (&h.geometry, &t.snapshot, &self.view);
        let mut focus = None;
        if snap.cylinders.len() > 1 {
            ui.horizontal(|ui| {
                ui.label(t!("Cylindre affiché :", "Displayed cylinder:"));
                for c in 0..snap.cylinders.len() {
                    if ui
                        .selectable_label(snap.focus == c, format!("{}", c + 1))
                        .on_hover_text(t!("Coupe, culasse et courbes du cycle de ce cylindre", "Section, head and cycle curves of this cylinder"))
                        .clicked()
                    {
                        focus = Some(c);
                    }
                }
            });
            cylinder_strip(ui, snap);
        }
        ui.columns(3, |cols| {
            view2d::cross_section(&mut cols[0], geom, snap, opts);
            view2d::head_top(&mut cols[1], geom, snap);
            view2d::timing_wheel(&mut cols[2], geom, snap);
        });
        ui.separator();
        focus = view2d::ducts(ui, geom, snap, opts).or(focus);
        self.set_focus(focus);
    }

    #[allow(dead_code)]
    pub(crate) fn tab_cycle(&mut self, ui: &mut egui::Ui) {
        let Some(t) = &self.telemetry else {
            ui.label(t!("En attente de la simulation…", "Waiting for the simulation…"));
            return;
        };
        let trace: &[_] = &t.trace;
        let snap = &t.snapshot;
        // Point of the traced (focus) cylinder, at its local crank angle.
        let current = Some((
            self.cfg.kin.volume(snap.angle_atdc_deg.to_radians()),
            snap.p,
        ));
        ui.columns(2, |cols| {
            plots::pv(&mut cols[0], trace, current);
            plots::p_theta(&mut cols[1], trace, Some(snap.angle_atdc_deg));
        });
        ui.separator();
        plots::flows(ui, trace);
    }

    pub(crate) fn tab_bench(&mut self, ui: &mut egui::Ui) {
        let running = self.bench.as_ref().is_some_and(Bench::is_running);
        ui.horizontal_wrapped(|ui| {
            let (a, b, c) = &mut self.bench_rpm;
            ui.label(t!("De", "From"));
            ui.add(egui::DragValue::new(a).range(500.0..=20000.0).speed(50.0).suffix(t!(" tr/min", " rpm")));
            ui.label(t!("à", "to"));
            ui.add(egui::DragValue::new(b).range(500.0..=20000.0).speed(50.0).suffix(t!(" tr/min", " rpm")));
            ui.label(t!("pas", "step"));
            ui.add(egui::DragValue::new(c).range(50.0..=5000.0).speed(10.0).suffix(t!(" tr/min", " rpm")));
            ui.checkbox(&mut self.bench_best_advance, t!("avance optimale", "optimal advance"));
            ui.checkbox(&mut self.bench_precision, t!("mode précision (lent)", "precision mode (slow)"))
                .on_hover_text(t!("Chaque point est calculé avec le profil précision (192 kHz, mailles × 0,5, parois à 0,1 ms), environ 16 fois plus long.", "Every point is computed with the precision profile (192 kHz, cells × 0.5, walls at 0.1 ms), about 16 times longer."));
            if running {
                if ui.button(t!("Annuler", "Cancel")).clicked() {
                    if let Some(bn) = &mut self.bench {
                        bn.cancel();
                    }
                }
            } else if ui.button(t!("Lancer le balayage", "Start the sweep")).clicked() {
                let (lo, hi, step) = self.bench_rpm;
                let mut rpms = Vec::new();
                let mut r = lo.min(hi);
                while r <= lo.max(hi) + 1e-9 && rpms.len() < 200 {
                    rpms.push(r);
                    r += step.max(1.0);
                }
                self.bench_points.clear();
                let mut cfg = self.cfg.clone();
                if self.bench_precision {
                    cfg.apply_precision(true);
                }
                self.bench = Some(Bench::start(cfg, rpms, self.bench_best_advance));
                self.bench_msg = None;
            }
            if ui.add_enabled(!self.bench_points.is_empty(), egui::Button::new(t!("Exporter CSV", "Export CSV"))).clicked() {
                if let (Some(path), Some(bn)) = (rfd::FileDialog::new().add_filter("CSV", &["csv"]).set_file_name(t!("banc.csv", "dyno.csv")).save_file(), &self.bench) {
                    self.bench_msg = Some(match bn.export_csv(&path) {
                        Ok(()) => tf!("Exporté : {}", "Exported: {}", path.display()),
                        Err(e) => tf!("Échec de l'export : {e}", "Export failed: {e}"),
                    });
                }
            }
        });
        if let Some(bn) = &self.bench {
            ui.add(egui::ProgressBar::new(bn.progress().clamp(0.0, 1.0)).show_percentage());
        }
        if let Some(m) = &self.bench_msg {
            ui.label(m);
        }
        bench::bench_plots(ui, &self.bench_points);
        ui.separator();
        egui::CollapsingHeader::new(t!("Étude de convergence (erreur de discrétisation)", "Convergence study (discretisation error)")).default_open(false).show(ui, |ui| {
            if let Some(job) = &mut self.conv {
                job.poll();
            }
            let running = self.conv.as_ref().is_some_and(ConvergenceJob::is_running);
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
                } else if ui
                    .button(t!("Lancer", "Start"))
                    .on_hover_text(t!("Calcule le point (pleine charge, régime thermique établi) à 192, 96 et 48 kHz avec des mailles × 0,5, × 1 et × 2, et estime l'erreur de discrétisation de chaque grandeur.", "Computes the point (full load, settled temperatures) at 192, 96 and 48 kHz with cells × 0.5, × 1 and × 2, and estimates the discretisation error of every quantity."))
                    .clicked()
                {
                    self.conv = Some(ConvergenceJob::start(self.cfg.clone(), self.conv_rpm));
                }
            });
            match self.conv.as_ref().and_then(|j| j.result.as_ref()) {
                Some(Ok(s)) => bench::convergence_table(ui, s),
                Some(Err(e)) => {
                    ui.colored_label(egui::Color32::RED, e);
                }
                None => {}
            }
        });
    }

    /// Listening point, levels and track gains (the spectrum is its own pane).
    pub(crate) fn tab_sound_tracks(&mut self, ui: &mut egui::Ui) {
        let mut new_listener = None;
        if let Some(h) = &self.host {
            ui.horizontal(|ui| {
                ui.label(t!("Point d'écoute", "Listening point"));
                egui::ComboBox::from_id_salt("listener").selected_text(self.listener.label()).show_ui(ui, |ui| {
                    for l in crate::host::Listener::ALL {
                        if ui.selectable_label(self.listener == l, l.label()).clicked() && l != self.listener {
                            new_listener = Some(l);
                        }
                    }
                });
            })
            .response
            .on_hover_text(t!("Le son est calculé pour ce point : distances, retards de propagation et réflexion sur le sol.", "The sound is computed for this point: distances, propagation delays and reflection on the ground."));
            if ui
                .checkbox(&mut self.auto_level, t!("Normalisation automatique (non physique)", "Automatic normalisation (not physical)"))
                .on_hover_text(t!("Gain global lent qui ramène le niveau crête vers −6 dBFS, plus un limiteur doux. L'équilibre entre pistes et le spectre restent ceux de la simulation. Désactivée : niveau étalonné (200 Pa = pleine échelle).", "Slow overall gain that brings the peak level to about −6 dBFS, plus a soft limiter. The balance between tracks and the spectrum stay those of the simulation. Off: calibrated level (200 Pa = full scale)."))
                .changed()
            {
                h.runtime.set_auto_level(self.auto_level);
            }
            if self.auto_level {
                ui.label(tf!("Gain appliqué : {:+.1} dB", "Applied gain: {:+.1} dB",
                    h.runtime.auto_gain_db()
                ));
            }
            if ui
                .add(egui::Slider::new(&mut self.master, 0.0..=2.0).text(t!("Volume général", "Master volume")))
                .changed()
            {
                h.runtime.set_master_gain(self.master);
            }
            ui.separator();
            let any_solo = self.solos.iter().any(|&s| s);
            let _ = any_solo;
            for (i, name) in h.track_names.iter().enumerate() {
                let (Some(g), Some(m), Some(s)) = (
                    self.gains.get_mut(i),
                    self.mutes.get_mut(i),
                    self.solos.get_mut(i),
                ) else {
                    continue;
                };
                ui.horizontal(|ui| {
                    ui.label(format!("{name:<12}"));
                    if ui.add(egui::Slider::new(g, 0.0..=2.0)).changed() {
                        h.runtime.set_track_gain(i, *g);
                    }
                    if ui.toggle_value(m, t!("Muet", "Mute")).changed() {
                        h.runtime.set_track_mute(i, *m);
                    }
                    if ui.toggle_value(s, "Solo").changed() {
                        h.runtime.set_track_solo(i, *s);
                    }
                });
            }
        }
        if let Some(l) = new_listener {
            self.listener = l;
            if let Some(h) = &mut self.host {
                // Built for the running model (its sources and rate), not for settings still
                // waiting to be applied.
                let made = crate::host::renderer_for(&h.layout, h.dt, &self.cfg, l)
                    .and_then(|r| h.runtime.set_renderer(Box::new(r)).map_err(|e| e.to_string()));
                if let Err(e) = made {
                    self.banner = Some(e);
                }
            }
        }
    }
}

/// One small panel per cylinder, in numbering order: pressure bar (log scale, 0.5–100 bar), combustion
/// in orange, the stroke it is in and its local crank angle.
pub(crate) fn cylinder_strip(ui: &mut egui::Ui, snap: &sim_core::engine::snapshot::EngineSnapshot) {
    let n = snap.cylinders.len();
    // As many as fit in a row (at least 84 px each), on several rows in a narrow pane.
    let avail = ui.available_width();
    let cols = ((avail / 84.0) as usize).clamp(1, n);
    let (w, h) = ((avail / cols as f32).min(140.0), 70.0);
    let (rect, _) = ui.allocate_exact_size(egui::vec2(w * cols as f32, (h + 6.0) * n.div_ceil(cols) as f32 - 6.0), egui::Sense::hover());
    let painter = ui.painter_at(rect);
    for (c, cy) in snap.cylinders.iter().enumerate() {
        let r = egui::Rect::from_min_size(
            rect.min + egui::vec2((c % cols) as f32 * w, (c / cols) as f32 * (h + 6.0)),
            egui::vec2(w - 6.0, h),
        );
        let frame = if c == snap.focus {
            crate::theme::accent()
        } else {
            crate::theme::line()
        };
        painter.rect_stroke(
            r,
            4.0,
            egui::Stroke::new(1.5_f32, frame),
            egui::StrokeKind::Inside,
        );
        let x = ((cy.p / 0.5e5).max(1.0).ln() / (100.0f64 / 0.5).ln()).clamp(0.0, 1.0) as f32;
        let bar = egui::Rect::from_min_max(
            egui::pos2(r.min.x + 4.0, r.max.y - 4.0 - x * (h - 26.0)),
            egui::pos2(r.min.x + 14.0, r.max.y - 4.0),
        );
        let col = if cy.burning {
            egui::Color32::from_rgb(255, 140, 30)
        } else {
            egui::Color32::from_rgb(110, 170, 230)
        };
        painter.rect_filled(bar, 2.0, col);
        let a = cy.angle_atdc_deg;
        let stroke = if (-360.0..-180.0).contains(&a) {
            t!("admission", "intake")
        } else if (-180.0..0.0).contains(&a) {
            "compression"
        } else if (0.0..180.0).contains(&a) {
            t!("détente", "expansion")
        } else {
            t!("échappement", "exhaust")
        };
        let txt = crate::theme::text();
        painter.text(
            r.min + egui::vec2(20.0, 4.0),
            egui::Align2::LEFT_TOP,
            tf!("Cyl. {}", "Cyl. {}", c + 1),
            egui::FontId::proportional(13.0),
            txt,
        );
        painter.text(
            r.min + egui::vec2(20.0, 22.0),
            egui::Align2::LEFT_TOP,
            format!("{:.1} bar", cy.p / 1e5),
            egui::FontId::proportional(12.0),
            txt,
        );
        painter.text(
            r.min + egui::vec2(20.0, 38.0),
            egui::Align2::LEFT_TOP,
            format!("{a:+.0}°"),
            egui::FontId::proportional(12.0),
            txt,
        );
        painter.text(
            r.min + egui::vec2(20.0, 53.0),
            egui::Align2::LEFT_TOP,
            stroke,
            egui::FontId::proportional(11.0),
            crate::theme::muted(),
        );
    }
}
