//! Central tabs: engine views, cycle plots, bench, sound (architecture §9).

use eframe::egui;

use crate::bench::{self, Bench};
use crate::view2d::{self, ColorBy};
use crate::{plots, App, Tab};

impl App {
    pub(crate) fn central(&mut self, ui: &mut egui::Ui) {
        ui.horizontal(|ui| {
            for (t, name) in [(Tab::Engine, "Moteur"), (Tab::Cycle, "Cycle"), (Tab::Bench, "Banc"), (Tab::Sound, "Son")] {
                ui.selectable_value(&mut self.tab, t, name);
            }
        });
        ui.separator();
        egui::ScrollArea::vertical().auto_shrink([false; 2]).show(ui, |ui| match self.tab {
            Tab::Engine => self.tab_engine(ui),
            Tab::Cycle => self.tab_cycle(ui),
            Tab::Bench => self.tab_bench(ui),
            Tab::Sound => self.tab_sound(ui),
        });
    }

    fn tab_engine(&mut self, ui: &mut egui::Ui) {
        ui.horizontal(|ui| {
            ui.label("Couleur des gaz :");
            ui.selectable_value(&mut self.view.color_by, ColorBy::Temperature, "température");
            ui.selectable_value(&mut self.view.color_by, ColorBy::Pressure, "pression");
            ui.selectable_value(&mut self.view.color_by, ColorBy::Composition, "composition");
            ui.checkbox(&mut self.view.wall_temperatures, "parois en température");
        });
        let (Some(h), Some(t)) = (&self.host, &self.telemetry) else {
            ui.label("En attente de la simulation…");
            return;
        };
        let (geom, snap, opts) = (&h.geometry, &t.snapshot, &self.view);
        ui.columns(3, |cols| {
            view2d::cross_section(&mut cols[0], geom, snap, opts);
            view2d::head_top(&mut cols[1], geom, snap);
            view2d::timing_wheel(&mut cols[2], geom, snap);
        });
        ui.separator();
        view2d::ducts(ui, geom, snap, opts);
    }

    fn tab_cycle(&mut self, ui: &mut egui::Ui) {
        let Some(t) = &self.telemetry else {
            ui.label("En attente de la simulation…");
            return;
        };
        let trace: &[_] = &t.trace;
        let snap = &t.snapshot;
        let current = Some((self.cfg.kin.volume(snap.theta), snap.p));
        ui.columns(2, |cols| {
            plots::pv(&mut cols[0], trace, current);
            plots::p_theta(&mut cols[1], trace, Some(snap.angle_atdc_deg));
        });
        ui.separator();
        plots::flows(ui, trace);
    }

    fn tab_bench(&mut self, ui: &mut egui::Ui) {
        let running = self.bench.as_ref().is_some_and(Bench::is_running);
        ui.horizontal_wrapped(|ui| {
            let (a, b, c) = &mut self.bench_rpm;
            ui.label("De");
            ui.add(egui::DragValue::new(a).range(500.0..=20000.0).speed(50.0).suffix(" tr/min"));
            ui.label("à");
            ui.add(egui::DragValue::new(b).range(500.0..=20000.0).speed(50.0).suffix(" tr/min"));
            ui.label("pas");
            ui.add(egui::DragValue::new(c).range(50.0..=5000.0).speed(10.0).suffix(" tr/min"));
            ui.checkbox(&mut self.bench_best_advance, "avance optimale");
            if running {
                if ui.button("Annuler").clicked() {
                    if let Some(bn) = &mut self.bench {
                        bn.cancel();
                    }
                }
            } else if ui.button("Lancer le balayage").clicked() {
                let (lo, hi, step) = self.bench_rpm;
                let mut rpms = Vec::new();
                let mut r = lo.min(hi);
                while r <= lo.max(hi) + 1e-9 && rpms.len() < 200 {
                    rpms.push(r);
                    r += step.max(1.0);
                }
                self.bench_points.clear();
                self.bench = Some(Bench::start(self.cfg.clone(), rpms, self.bench_best_advance));
                self.bench_msg = None;
            }
            if ui.add_enabled(!self.bench_points.is_empty(), egui::Button::new("Exporter CSV")).clicked() {
                if let (Some(path), Some(bn)) = (rfd::FileDialog::new().add_filter("CSV", &["csv"]).set_file_name("banc.csv").save_file(), &self.bench) {
                    self.bench_msg = Some(match bn.export_csv(&path) {
                        Ok(()) => format!("Exporté : {}", path.display()),
                        Err(e) => format!("Échec de l'export : {e}"),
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
    }

    fn tab_sound(&mut self, ui: &mut egui::Ui) {
        if let Some(h) = &self.host {
            if ui.add(egui::Slider::new(&mut self.master, 0.0..=2.0).text("Volume général")).changed() {
                h.runtime.set_master_gain(self.master);
            }
            ui.separator();
            let any_solo = self.solos.iter().any(|&s| s);
            let _ = any_solo;
            for (i, name) in h.track_names.iter().enumerate() {
                let (Some(g), Some(m), Some(s)) = (self.gains.get_mut(i), self.mutes.get_mut(i), self.solos.get_mut(i)) else { continue };
                ui.horizontal(|ui| {
                    ui.label(format!("{name:<12}"));
                    if ui.add(egui::Slider::new(g, 0.0..=2.0)).changed() {
                        h.runtime.set_track_gain(i, *g);
                    }
                    if ui.toggle_value(m, "Muet").changed() {
                        h.runtime.set_track_mute(i, *m);
                    }
                    if ui.toggle_value(s, "Solo").changed() {
                        h.runtime.set_track_solo(i, *s);
                    }
                });
            }
        }
        ui.separator();
        self.spectrum.ui(ui);
    }
}
