//! "Rendu 3D" page of the software settings: every option of the 3D view, by section, applied at
//! once and saved. None of them changes the simulation.

use eframe::egui::{self, RichText};
use egui_phosphor::regular as ic;
use render3d::env::EnvPreset;
use render3d::{Background, EnvMap, Section};

use crate::App;
use crate::theme::{muted, warn};
use crate::ui_kit::{row, row_with};
use crate::view3d::View3dPrefs;

/// Quality presets: label, mesh fineness, small hardware, samples per pixel, bounces.
const QUALITY: [(&str, f32, bool, u32, u32); 4] = [("Bas", 0.6, false, 256, 3), ("Moyen", 0.8, true, 512, 4), ("Élevé", 1.0, true, 1024, 6), ("Ultra", 1.6, true, 4096, 10)];

/// Row with a button that restores the default value when it was changed.
fn setting<T: PartialEq + Clone>(ui: &mut egui::Ui, icon: &str, label: &str, value: &mut T, default: &T, add: impl FnOnce(&mut egui::Ui, &mut T)) {
    row_with(ui, Some(icon), label, |ui| {
        add(ui, value);
        if value != default && ui.small_button(ic::ARROW_COUNTER_CLOCKWISE).on_hover_text("Valeur par défaut").clicked() {
            *value = default.clone();
        }
    });
}

/// Collapsible section, open by default.
fn group(ui: &mut egui::Ui, title: &str, add: impl FnOnce(&mut egui::Ui)) {
    egui::CollapsingHeader::new(RichText::new(title).strong()).default_open(true).id_salt(("render3d", title)).show(ui, add);
    ui.add_space(4.0);
}

fn display(c: [f32; 3]) -> egui::Color32 {
    egui::Rgba::from_rgb(c[0], c[1], c[2]).into()
}

/// Small tone-mapped picture of an environment.
fn thumbnail(ctx: &egui::Context, e: EnvPreset) -> egui::TextureHandle {
    let (w, h) = (112usize, 56usize);
    let map = EnvMap::preset(e, w as u32);
    let k = std::f32::consts::PI / map.incident_illuminance().max(1e-3);
    let px = (0..w * h)
        .map(|i| {
            let c = map.texels[((i / w) * map.height as usize / h) * map.width as usize + (i % w) * map.width as usize / w];
            display(c.map(|v| { let x = v * k; x / (1.0 + x) * 1.2 }))
        })
        .collect();
    ctx.load_texture(format!("env {e:?}"), egui::ColorImage { size: [w, h], source_size: egui::vec2(w as f32, h as f32), pixels: px }, egui::TextureOptions::LINEAR)
}

impl App {
    /// Lighting, exposure and display of the 3D view.
    pub(crate) fn pane_render3d(&mut self, ui: &mut egui::Ui) {
        let before = self.prefs.view3d.clone();
        let def = View3dPrefs::default();
        let env_lux = self.view3d.as_ref().map(|v| v.env_lux());
        let env_error = self.view3d.as_ref().and_then(|v| v.env_error.clone());
        let mut reframe = false;
        let mut save_png: Option<std::path::PathBuf> = None;
        let thumbs = &mut self.env_thumbs;
        let p = &mut self.prefs.view3d;

        group(ui, "Qualité", |ui| {
            row_with(ui, Some(ic::SPARKLE), "Préréglage", |ui| {
                let now = QUALITY.iter().position(|q| p.detail == q.1 && p.visible.details == q.2 && p.max_spp == q.3 && p.bounces == q.4);
                for (i, q) in QUALITY.iter().enumerate() {
                    if ui.selectable_label(now == Some(i), q.0).clicked() {
                        (p.detail, p.visible.details, p.max_spp, p.bounces) = (q.1, q.2, q.3, q.4);
                    }
                }
                if now.is_none() {
                    ui.label(RichText::new("Personnalisé").color(muted()));
                }
            });
        });

        group(ui, "Lumière et fond", |ui| {
            // One missing thumbnail per frame: decoding a photograph takes a moment.
            if let Some(e) = EnvPreset::ALL.into_iter().find(|e| !thumbs.iter().any(|t| t.0 == *e)) {
                thumbs.push((e, thumbnail(ui.ctx(), e)));
                ui.ctx().request_repaint();
            }
            ui.horizontal_wrapped(|ui| {
                ui.spacing_mut().item_spacing = egui::vec2(6.0, 6.0);
                for (e, t) in thumbs.iter() {
                    let on = p.hdri.is_none() && p.env == *e;
                    let img = egui::ImageButton::new(egui::load::SizedTexture::new(t.id(), [112.0, 56.0])).selected(on);
                    if ui.add(img).on_hover_text(e.label()).clicked() {
                        p.choose_environment(*e);
                    }
                }
            });
            row_with(ui, Some(ic::SUN_HORIZON), "Environnement", |ui| {
                let name = |path: &str| std::path::Path::new(path).file_name().map(|f| f.to_string_lossy().into_owned()).unwrap_or_default();
                let label = p.hdri.as_deref().map(name).unwrap_or_else(|| p.env.label().to_string());
                egui::ComboBox::from_id_salt("env3d").selected_text(label).width(230.0).show_ui(ui, |ui| {
                    for e in EnvPreset::ALL {
                        if ui.selectable_label(p.hdri.is_none() && p.env == e, e.label()).clicked() {
                            p.choose_environment(e);
                        }
                    }
                    for f in p.recent_hdri.clone() {
                        if ui.selectable_label(p.hdri.as_ref() == Some(&f), format!("{}  {}", ic::FILE_IMAGE, name(&f))).on_hover_text(&f).clicked() {
                            p.choose_hdri(f);
                        }
                    }
                });
                if ui.button(format!("{} HDRI…", ic::FOLDER_OPEN)).on_hover_text("Image d'environnement .hdr ou .exr (par exemple Poly Haven, libres de droits)").clicked()
                    && let Some(f) = rfd::FileDialog::new().add_filter("HDRI", &["hdr", "exr"]).pick_file()
                {
                    p.choose_hdri(f.to_string_lossy().into_owned());
                }
            });
            if p.hdri.is_some() {
                setting(ui, ic::SLIDERS_HORIZONTAL, "Luminance pour 1,0", &mut p.hdri_scale, &def.hdri_scale, |ui, v| {
                    let speed = *v * 0.01;
                    ui.add(egui::DragValue::new(v).range(0.01..=1.0e6).speed(speed).suffix(" cd/m²")).on_hover_text("Une HDRI n'est calibrée que si son auteur l'indique : cette valeur fixe la luminance d'un pixel de valeur 1.");
                });
            }
            if let Some(e) = &env_error {
                ui.colored_label(warn(), e);
            }
            setting(ui, ic::ARROWS_CLOCKWISE, "Rotation", &mut p.env_yaw_deg, &def.env_yaw_deg, |ui, v| {
                ui.add(egui::Slider::new(v, 0.0..=360.0).suffix("°")).on_hover_text("Fait tourner les lumières autour du moteur");
            });
            setting(ui, ic::LIGHTBULB, "Intensité", &mut p.env_intensity, &def.env_intensity, |ui, v| {
                ui.add(egui::Slider::new(v, 0.01..=10.0).logarithmic(true)).on_hover_text("Multiplie les lumières. En exposition mesurée, l'image ne s'éclaircit pas : l'incandescence paraît plus forte quand l'intensité baisse.");
            });
            setting(ui, ic::IMAGE, "Fond", &mut p.background, &def.background, |ui, b| {
                if ui.selectable_label(*b == Background::Environment, "Environnement").clicked() {
                    *b = Background::Environment;
                }
                if ui.selectable_label(*b == Background::Black, "Noir").clicked() {
                    *b = Background::Black;
                }
                if ui.selectable_label(matches!(b, Background::Colour(_)), "Couleur").clicked() && !matches!(b, Background::Colour(_)) {
                    *b = Background::Colour([0.05, 0.055, 0.065]);
                }
                if ui.selectable_label(matches!(b, Background::Gradient(..)), "Dégradé").clicked() && !matches!(b, Background::Gradient(..)) {
                    *b = Background::Gradient([0.12, 0.13, 0.15], [0.01, 0.012, 0.016]);
                }
                match b {
                    Background::Colour(c) => {
                        ui.color_edit_button_rgb(c);
                    }
                    Background::Gradient(a, c) => {
                        ui.color_edit_button_rgb(a).on_hover_text("Bas");
                        ui.color_edit_button_rgb(c).on_hover_text("Haut");
                    }
                    _ => {}
                }
            });
            if p.background == Background::Environment {
                setting(ui, ic::DROP_HALF, "Flou du fond", &mut p.background_blur, &def.background_blur, |ui, v| {
                    ui.add(egui::Slider::new(v, 0.0..=1.0)).on_hover_text("Seulement l'arrière-plan : les reflets restent nets");
                });
            }
        });

        group(ui, "Exposition", |ui| {
            row_with(ui, Some(ic::APERTURE), "Mode", |ui| {
                ui.selectable_value(&mut p.auto_exposure, true, "Mesurée").on_hover_text("EV100 = log2(E·100/250) sur l'éclairement de la face la plus éclairée (lumière incidente, ISO 2720)");
                ui.selectable_value(&mut p.auto_exposure, false, "Manuelle");
            });
            if p.auto_exposure {
                setting(ui, ic::PLUS, "Correction", &mut p.ev_bias, &def.ev_bias, |ui, v| {
                    ui.add(egui::Slider::new(v, -6.0..=8.0).step_by(0.5).suffix(" IL"));
                });
            } else {
                setting(ui, ic::APERTURE, "EV100", &mut p.ev_manual, &def.ev_manual, |ui, v| {
                    ui.add(egui::Slider::new(v, -2.0..=18.0).step_by(0.25));
                });
            }
            if let Some(m) = env_lux {
                row(ui, Some(ic::LIGHTBULB), "EV100 utilisé", &format!("{:.1}", p.ev100(m)), Some(&format!("éclairement {m:.0} lx")));
            }
        });

        group(ui, "Affichage", |ui| {
            setting(ui, ic::SCISSORS, "Carters", &mut p.section, &def.section, |ui, v| {
                for (sec, label) in [(Section::Closed, "Fermés"), (Section::Longitudinal, "Coupe long."), (Section::Transverse, "Coupe trans."), (Section::XRay, "Rayons X")] {
                    ui.selectable_value(v, sec, label);
                }
            });
            setting(ui, ic::EYE, "Pièces visibles", &mut p.visible, &def.visible, |ui, v| {
                ui.checkbox(&mut v.housings, "carters");
                ui.checkbox(&mut v.ducts, "conduits");
                ui.checkbox(&mut v.turbo, "turbo");
                ui.checkbox(&mut v.details, "visserie et soudures");
            });
            setting(ui, ic::POLYGON, "Finesse des formes", &mut p.detail, &def.detail, |ui, v| {
                // Rebuilt when the slider is released, not at every step of the drag.
                let id = ui.id().with("detail drag");
                let mut x = ui.data(|d| d.get_temp::<f32>(id)).unwrap_or(*v);
                let r = ui.add(egui::Slider::new(&mut x, 0.4..=2.0).step_by(0.1)).on_hover_text("Maillage des conduits et volumes ; la simulation n'est pas touchée");
                if r.dragged() {
                    ui.data_mut(|d| d.insert_temp(id, x));
                } else {
                    ui.data_mut(|d| d.remove::<f32>(id));
                    if r.changed() || r.drag_stopped() {
                        *v = x;
                    }
                }
            });
            setting(ui, ic::FIRE, "Incandescence", &mut p.glow, &def.glow, |ui, v| {
                ui.checkbox(v, "corps noir à la température simulée");
            });
            setting(ui, ic::PAINT_BRUSH, "Métal nu", &mut p.metal, &def.metal, |ui, v| {
                ui.checkbox(v, "aucune couleur de données (gaz, parois, flammes)");
            });
            setting(ui, ic::THERMOMETER, "Gaz coloré", &mut p.gas, &def.gas, |ui, v| {
                ui.checkbox(v, "cylindres et intérieur des conduits (palette de la vue)");
            });
            setting(ui, ic::FLAME, "Fronts de flamme", &mut p.flame, &def.flame, |ui, v| {
                ui.checkbox(v, "sphères autour des bougies (illustratif)");
            });
        });

        group(ui, "Caméra", |ui| {
            setting(ui, ic::CAMERA, "Focale", &mut p.focal_mm, &def.focal_mm, |ui, v| {
                ui.add(egui::Slider::new(v, 14.0..=200.0).logarithmic(true).suffix(" mm"));
                if ui.button(format!("{} Recadrer", ic::FRAME_CORNERS)).clicked() {
                    reframe = true;
                }
            });
            setting(ui, ic::APERTURE, "Ouverture", &mut p.f_number, &def.f_number, |ui, v| {
                let mut dof = *v > 0.0;
                if ui.checkbox(&mut dof, "profondeur de champ").changed() {
                    *v = if dof { 4.0 } else { 0.0 };
                }
                if dof {
                    ui.add(egui::Slider::new(v, 1.4..=22.0).logarithmic(true).prefix("f/")).on_hover_text("Pupille de diamètre f/N, mise au point sur le centre de l'orbite (rendu photoréaliste)");
                }
            });
        });

        group(ui, "Rendu photoréaliste", |ui| {
            row_with(ui, Some(ic::SPARKLE), "Path tracing", |ui| {
                ui.checkbox(&mut p.path_traced, "actif");
                ui.checkbox(&mut p.freeze, "figer l'instant");
            });
            setting(ui, ic::IMAGES, "Échantillons", &mut p.max_spp, &def.max_spp, |ui, v| {
                ui.add(egui::Slider::new(v, 16..=16384).logarithmic(true).suffix(" /pixel"));
            });
            setting(ui, ic::ARROWS_OUT, "Rebonds", &mut p.bounces, &def.bounces, |ui, v| {
                ui.add(egui::Slider::new(v, 1..=16));
            });
            row_with(ui, Some(ic::FLOPPY_DISK), "Image", |ui| {
                if ui.button(format!("{} Enregistrer en PNG…", ic::DOWNLOAD_SIMPLE)).clicked() {
                    save_png = rfd::FileDialog::new().add_filter("PNG", &["png"]).set_file_name("motorsim.png").save_file();
                }
            });
        });
        if ui.button(format!("{}  Tout remettre par défaut", ic::ARROW_COUNTER_CLOCKWISE)).clicked() {
            *p = View3dPrefs { recent_hdri: std::mem::take(&mut p.recent_hdri), ..def };
        }
        ui.small(RichText::new("Ces réglages ne changent que l'image, jamais la simulation. Coudes, visserie, soudures et teintes d'oxydation sont illustratifs ; longueurs, diamètres et volumes sont ceux de la simulation.").color(muted()));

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
        if self.prefs.view3d != before && !ui.input(|i| i.pointer.any_down()) {
            let _ = self.prefs.save();
        }
        // A drag changes the value at every frame: save once it is over.
        if ui.input(|i| i.pointer.any_released()) {
            let _ = self.prefs.save();
        }
    }
}
