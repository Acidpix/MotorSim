//! "Rendu 3D" page of the software settings: every option of the 3D view, by section, applied at
//! once and saved. None of them changes the simulation.

use eframe::egui::{self, RichText};
use egui_phosphor::regular as ic;
use render3d::env::EnvPreset;
use render3d::scene::CutSide;
use render3d::{Background, DlssQuality, EnvMap, Look, Section};

use crate::App;
use crate::theme::{muted, warn};
use crate::ui_kit::{row, row_with};
use crate::view3d::{Renderer, View3dPrefs};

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

/// Colour button that writes only what the user picks: egui's own conversions would otherwise
/// change the value by a rounding at every image.
fn colour(ui: &mut egui::Ui, c: &mut [f32; 3]) -> egui::Response {
    let mut x = *c;
    let r = ui.color_edit_button_rgb(&mut x);
    if r.changed() {
        *c = x;
    }
    r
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
    ctx.load_texture(format!("env {e:?}"), egui::ColorImage::new([w, h], px), egui::TextureOptions::LINEAR)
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
        let n_cyl = self.cfg.cylinders.len();
        let card = self.view3d.as_ref().map(|v| (v.gpu().name.clone(), v.gpu().ray_query));
        // Why there is no real-time path tracing, if so.
        let live_info = self.view3d.as_ref().and_then(|v| v.live_info.clone());
        let live_missing = match (&live_info, &self.render_gpu) {
            (Some(Err(e)), _) => Some(e.clone()),
            _ if !render3d::dlss::COMPILED => Some("compilé sans DLSS (voir le README)".to_string()),
            (_, Some(g)) if !g.ray_query => Some("carte graphique sans ray tracing matériel".into()),
            (_, Some(g)) if !g.dlss => Some("DLSS Ray Reconstruction indisponible sur cette carte".into()),
            _ => None,
        };
        // What the buttons of the section side set: the side facing the camera, the one now kept.
        let opposite = self.view3d.as_ref().map_or((CutSide::Normal, CutSide::Opposite), |v| (v.facing_side(self.prefs.view3d.section, &self.prefs.view3d.cut), v.opposite_side(&self.prefs.view3d.cut)));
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
                    let img = egui::Button::image(egui::load::SizedTexture::new(t.id(), [112.0, 56.0])).selected(on);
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
                        colour(ui, c);
                    }
                    Background::Gradient(a, c) => {
                        colour(ui, a).on_hover_text("Bas");
                        colour(ui, c).on_hover_text("Haut");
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

        group(ui, "Couleurs", |ui| {
            setting(ui, ic::PAINT_BRUSH, "Apparence", &mut p.look, &def.look, |ui, v| {
                ui.selectable_value(v, Look::BlackBody, "Corps noir seul").on_hover_text("Métaux nus. La seule lumière émise est celle de Planck à la température simulée.");
                ui.selectable_value(v, Look::Realistic, "Réaliste").on_hover_text("Matériaux naturels, gaz, flammes et particules");
                ui.selectable_value(v, Look::Data, "Données").on_hover_text("Palette des vues 2D (température, pression, composition)");
            });
            setting(ui, ic::FIRE, "Incandescence", &mut p.glow, &def.glow, |ui, v| {
                ui.checkbox(v, "parois chaudes, corps noir à la température simulée");
            });
            if p.look == Look::Data {
                setting(ui, ic::THERMOMETER, "Gaz coloré", &mut p.gas, &def.gas, |ui, v| {
                    ui.checkbox(v, "cylindres et intérieur des conduits ouverts");
                });
                setting(ui, ic::DROP_HALF, "Opacité des couleurs", &mut p.colour_opacity, &def.colour_opacity, |ui, v| {
                    ui.add(egui::Slider::new(v, 0.0..=1.0)).on_hover_text("Dans les cylindres et les conduits transparents (réglables dans Coupe)");
                });
                setting(ui, ic::FLAME, "Fronts de flamme", &mut p.flame, &def.flame, |ui, v| {
                    ui.checkbox(v, "sphères autour des bougies");
                });
            }
        });

        group(ui, "Coupe", |ui| {
            setting(ui, ic::SCISSORS, "Carters", &mut p.section, &def.section, |ui, v| {
                for (sec, label) in [(Section::Closed, "Fermés"), (Section::Longitudinal, "Longue"), (Section::Transverse, "Travers"), (Section::Horizontal, "Horiz."), (Section::Free, "Libre"), (Section::XRay, "Rayons X")] {
                    ui.selectable_value(v, sec, label);
                }
            });
            if p.section.is_cut() {
                let (c, d) = (&mut p.cut, &def.cut);
                setting(ui, ic::ARROWS_HORIZONTAL, "Position", &mut c.offset, &d.offset, |ui, v| {
                    let mut mm = *v * 1000.0;
                    if ui.add(egui::Slider::new(&mut mm, -600.0..=600.0).suffix(" mm")).on_hover_text("Le long de la perpendiculaire au plan. Se règle aussi à la souris avec la poignée orange de la vue.").changed() {
                        *v = mm / 1000.0;
                    }
                });
                if p.section == Section::Free {
                    setting(ui, ic::ARROWS_CLOCKWISE, "Azimut", &mut c.yaw_deg, &d.yaw_deg, |ui, v| {
                        ui.add(egui::Slider::new(v, -180.0..=180.0).suffix("°")).on_hover_text("Direction de la perpendiculaire : 0° vers l'avant du moteur, 90° vers le côté");
                    });
                    setting(ui, ic::ANGLE, "Inclinaison", &mut c.pitch_deg, &d.pitch_deg, |ui, v| {
                        ui.add(egui::Slider::new(v, -90.0..=90.0).suffix("°"));
                    });
                }
                if p.section == Section::Transverse {
                    setting(ui, ic::ENGINE, "Cylindre", &mut c.cylinder, &d.cylinder, |ui, v| {
                        ui.selectable_value(v, None, "Suivi");
                        for k in 0..n_cyl {
                            ui.selectable_value(v, Some(k), format!("{}", k + 1));
                        }
                    });
                }
                row_with(ui, Some(ic::SWAP), "Côté retiré", |ui| {
                    let follows = c.removed == CutSide::Camera;
                    if ui.selectable_label(!follows, "Fixe").on_hover_text("La coupe ne change pas quand la caméra tourne").clicked() && follows {
                        c.removed = opposite.0;
                    }
                    if ui.selectable_label(follows, "Suit la caméra").on_hover_text("Passé 10° derrière le plan, la coupe glisse d'un côté à l'autre du moteur").clicked() {
                        c.removed = CutSide::Camera;
                    }
                    if ui.button(format!("{} Inverser", ic::SWAP)).clicked() {
                        c.removed = opposite.1;
                    }
                });
                row_with(ui, Some(ic::KNIFE), "Pièces coupées", |ui| {
                    ui.checkbox(&mut c.housings, "carters");
                    let mut ducts = c.ducts.unwrap_or(p.section != Section::Longitudinal);
                    if ui.checkbox(&mut ducts, "conduits").changed() {
                        c.ducts = Some(ducts);
                    }
                    ui.checkbox(&mut c.turbo, "turbo");
                    ui.checkbox(&mut c.moving, "pièces mobiles");
                });
                row_with(ui, Some(ic::DOTS_NINE), "Gaz coupés", |ui| {
                    ui.checkbox(&mut p.medium.cut, "gaz des cylindres");
                    ui.checkbox(&mut p.particles.cut, "particules");
                });
                if p.section != Section::Longitudinal {
                    setting(ui, ic::ENGINE, "Pièces isolées", &mut c.keep_loose, &d.keep_loose, |ui, v| {
                        ui.checkbox(v, "garder les pièces mobiles du côté retiré");
                    });
                }
                setting(ui, ic::LINE_SEGMENTS, "Hachures", &mut c.hatch, &d.hatch, |ui, v| {
                    ui.checkbox(v, "sur les faces de coupe");
                });
                if c.hatch {
                    setting(ui, ic::CIRCLE_HALF, "Contraste des hachures", &mut p.surfaces.hatch, &def.surfaces.hatch, |ui, v| {
                        ui.add(egui::Slider::new(v, 0.0..=1.0));
                    });
                    setting(ui, ic::ARROWS_OUT_LINE_HORIZONTAL, "Pas des hachures", &mut p.surfaces.hatch_size, &def.surfaces.hatch_size, |ui, v| {
                        ui.add(egui::Slider::new(v, 0.3..=4.0).logarithmic(true).prefix("× "));
                    });
                }
                setting(ui, ic::HAND_GRABBING, "Poignée", &mut p.cut_handle, &def.cut_handle, |ui, v| {
                    ui.checkbox(v, "affichée dans la vue").on_hover_text("Glisser : déplacer le plan ; double clic : le recentrer");
                });
            }
            setting(ui, ic::PIPE, "Conduits", &mut p.cut.clear_ducts, &def.cut.clear_ducts, |ui, v| {
                ui.checkbox(v, "transparents, pour voir le gaz circuler");
            });
        });

        group(ui, "Matières", |ui| {
            use render3d::surfaces::{Surface, Surfaces};
            type Get = fn(&mut Surfaces) -> &mut Surface;
            let families: [(&str, &str, &str, Get); 9] = [
                (ic::CUBE, "Fonderies d'aluminium", "bloc, culasse, plénum", |s| &mut s.castings),
                (ic::GEAR, "Aluminium usiné", "pistons, brides, échangeur", |s| &mut s.machined),
                (ic::WRENCH, "Acier", "vilebrequin, bielles, soupapes, visserie", |s| &mut s.steel),
                (ic::HAMMER, "Fonte", "volant, paliers, carter de turbine", |s| &mut s.iron),
                (ic::PAINT_ROLLER, "Peinture", "couvre-culasse", |s| &mut s.paint),
                (ic::PACKAGE, "Plastique", "carter d'huile, boîte à air", |s| &mut s.plastic),
                (ic::PIPE, "Conduits d'admission", "aluminium", |s| &mut s.intake),
                (ic::PIPE, "Conduits d'échappement", "acier, avant les teintes d'oxydation", |s| &mut s.exhaust),
                (ic::DROP, "Huile", "au fond du carter", |s| &mut s.oil),
            ];
            let mut std = def.surfaces;
            for (icon, label, what, get) in families {
                let d = *get(&mut std);
                setting(ui, icon, label, get(&mut p.surfaces), &d, |ui, v| {
                    colour(ui, &mut v.colour).on_hover_text(what);
                    ui.add(egui::Slider::new(&mut v.roughness, 0.02..=1.0).text("rugosité")).on_hover_text("0 : miroir, 1 : mat");
                    let mut metal = v.metallic > 0.5;
                    if ui.checkbox(&mut metal, "métal").changed() {
                        v.metallic = f32::from(metal);
                    }
                });
            }
            let (g, d) = (&mut p.surfaces.glass, &def.surfaces.glass);
            setting(ui, ic::DROP_HALF, "Opacité du verre", &mut g.opacity, &d.opacity, |ui, v| {
                ui.add(egui::Slider::new(v, 0.0..=0.8)).on_hover_text("Conduits transparents et carters en rayons X, vue rapide");
            });
            setting(ui, ic::CIRCLE_DASHED, "Contour du verre", &mut g.rim, &d.rim, |ui, v| {
                ui.add(egui::Slider::new(v, 0.0..=1.0)).on_hover_text("Éclat des bords vus de biais, vue rapide");
            });
            setting(ui, ic::DIAMOND, "Indice de réfraction", &mut g.ior, &d.ior, |ui, v| {
                ui.add(egui::Slider::new(v, 1.0..=2.4)).on_hover_text("Vues à rayons tracés. 1,0 : aucune déviation ; 1,5 : verre ; 2,4 : diamant");
            });
            setting(ui, ic::EYEDROPPER, "Teinte du verre", &mut g.tint, &d.tint, |ui, v| {
                colour(ui, v).on_hover_text("Lumière transmise par chaque paroi, vues à rayons tracés");
            });
        });

        group(ui, "Gaz", |ui| {
            let (m, d) = (&mut p.medium, &def.medium);
            if p.look == Look::Data {
                ui.label(RichText::new("Sans effet avec l'apparence « Données ».").color(muted()));
            }
            row_with(ui, Some(ic::WIND), "Affichés", |ui| {
                ui.checkbox(&mut m.fresh, "gaz frais");
                ui.checkbox(&mut m.combustion, "combustion");
                ui.checkbox(&mut m.exhaust, "échappement");
            });
            setting(ui, ic::DROP_HALF, "Opacité", &mut m.opacity, &d.opacity, |ui, v| {
                ui.add(egui::Slider::new(v, 0.0..=4.0)).on_hover_text("Illustratif : l'air et les gaz brûlés sont presque invisibles en réalité");
            });
            setting(ui, ic::FLAME, "Éclat de la flamme", &mut m.flame, &d.flame, |ui, v| {
                ui.add(egui::Slider::new(v, 0.0..=5.0)).on_hover_text("Lueur bleue du front de flamme (illustratif)");
            });
            setting(ui, ic::WAVES, "Plissement", &mut m.wrinkle, &d.wrinkle, |ui, v| {
                ui.add(egui::Slider::new(v, 0.0..=3.0)).on_hover_text("Relief du front autour du rayon de flamme simulé (illustratif ; 0 : sphère exacte)");
            });
            setting(ui, ic::SUN, "Émissivité des suies", &mut m.soot, &d.soot, |ui, v| {
                ui.add(egui::Slider::new(v, 0.0..=0.2).logarithmic(true).smallest_positive(1e-4).suffix(" /m")).on_hover_text("Part de corps noir du gaz brûlé, par mètre traversé, à sa température simulée. La valeur est illustrative.");
            });
            setting(ui, ic::STACK, "Finesse du calcul", &mut m.steps, &d.steps, |ui, v| {
                ui.add(egui::Slider::new(v, 8..=96).suffix(" pas"));
            });
        });

        group(ui, "Particules", |ui| {
            let (q, d) = (&mut p.particles, &def.particles);
            setting(ui, ic::DOTS_NINE, "Particules", &mut q.on, &d.on, |ui, v| {
                ui.checkbox(v, "portées par la vitesse simulée du gaz (calcul sur la carte graphique)");
            });
            if q.on {
                setting(ui, ic::HASH, "Nombre", &mut q.count, &d.count, |ui, v| {
                    ui.add(egui::Slider::new(v, 1000..=render3d::particles::MAX_PARTICLES).logarithmic(true));
                });
                setting(ui, ic::CIRCLE, "Taille", &mut q.size_mm, &d.size_mm, |ui, v| {
                    ui.add(egui::Slider::new(v, 0.1..=3.0).logarithmic(true).suffix(" mm"));
                });
                setting(ui, ic::CLOCK, "Durée de vie", &mut q.life, &d.life, |ui, v| {
                    ui.add(egui::Slider::new(v, 0.5..=40.0).logarithmic(true).suffix(" tours"));
                });
                setting(ui, ic::WAVES, "Turbulence", &mut q.turbulence, &d.turbulence, |ui, v| {
                    ui.add(egui::Slider::new(v, 0.0..=4.0)).on_hover_text("Mélange et rouleau dans le cylindre (illustratif)");
                });
                setting(ui, ic::WIND, "Traînées", &mut q.trail, &d.trail, |ui, v| {
                    ui.add(egui::Slider::new(v, 0.0..=4.0)).on_hover_text("Longueur, en part du chemin parcouru entre deux images. En temps réel le gaz va trop vite pour être suivi : passer au ralenti.");
                });
                row_with(ui, Some(ic::EYE), "Où", |ui| {
                    ui.checkbox(&mut q.cylinders, "cylindres");
                    ui.checkbox(&mut q.ducts, "conduits");
                });
            }
        });

        group(ui, "Formes", |ui| {
            setting(ui, ic::EYE, "Pièces visibles", &mut p.visible, &def.visible, |ui, v| {
                ui.checkbox(&mut v.housings, "carters");
                ui.checkbox(&mut v.valve_gear, "distribution");
                ui.checkbox(&mut v.crank, "équipage mobile");
                ui.checkbox(&mut v.ducts, "conduits");
                ui.checkbox(&mut v.turbo, "turbo");
                ui.checkbox(&mut v.details, "visserie");
                ui.checkbox(&mut v.oil, "huile");
            });
            setting(ui, ic::POLYGON, "Finesse des formes", &mut p.detail, &def.detail, |ui, v| {
                // Rebuilt when the slider is released, not at every step of the drag.
                let id = ui.scope_id().with("detail drag");
                let mut x = ui.data(|d| d.get_temp::<f32>(id)).unwrap_or(*v);
                let r = ui.add(egui::Slider::new(&mut x, 0.4..=2.0).step_by(0.1)).on_hover_text("Maillage des conduits et volumes ; la simulation n'est pas touchée");
                if r.dragged() {
                    ui.data_mut(|d| {
                        d.insert_temp(id, x);
                    });
                } else {
                    ui.data_mut(|d| d.remove::<f32>(id));
                    if r.changed() || r.drag_stopped() {
                        *v = x;
                    }
                }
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

        group(ui, "Moteur de rendu", |ui| {
            setting(ui, ic::SPARKLE, "Rendu", &mut p.renderer, &def.renderer, |ui, v| {
                ui.selectable_value(v, Renderer::Fast, "Rapide").on_hover_text("Pixellisation, environ 1 ms par image");
                let ok = live_missing.is_none();
                let r = ui.add_enabled_ui(ok, |ui| ui.selectable_value(v, Renderer::Realtime, "RTX temps réel")).inner;
                r.on_hover_text("Rayons tracés à chaque image, débruités et agrandis par NVIDIA DLSS Ray Reconstruction").on_disabled_hover_text(live_missing.clone().unwrap_or_default());
                ui.selectable_value(v, Renderer::Photo, "Photoréaliste").on_hover_text("Référence, sans IA : l'image s'affine tant que rien ne bouge");
            });
            if let Some(e) = &live_missing {
                ui.small(RichText::new(format!("RTX temps réel : {e}.")).color(muted()));
            }
            if let Some((_, true)) = &card {
                setting(ui, ic::CPU, "Cœurs RT", &mut p.rt_cores, &def.rt_cores, |ui, v| {
                    ui.checkbox(v, "rayons tracés par le matériel RTX (sinon par un calcul équivalent, plus lent)");
                });
            }
        });

        if live_missing.is_none() {
            group(ui, "NVIDIA DLSS", |ui| {
                setting(ui, ic::ARROWS_OUT_SIMPLE, "Résolution tracée", &mut p.dlss, &def.dlss, |ui, v| {
                    for q in DlssQuality::ALL {
                        ui.selectable_value(v, q, q.label());
                    }
                });
                setting(ui, ic::IMAGES, "Échantillons", &mut p.rt_samples, &def.rt_samples, |ui, v| {
                    ui.add(egui::Slider::new(v, 1..=8).suffix(" /pixel tracé"));
                });
                setting(ui, ic::ARROWS_OUT, "Rebonds", &mut p.rt_bounces, &def.rt_bounces, |ui, v| {
                    ui.add(egui::Slider::new(v, 1..=12));
                });
                if let Some(Ok((s, t))) = &live_info {
                    row(ui, Some(ic::TIMER), "Temps carte graphique", &format!("{:.1} ms", t.trace + t.reconstruct), Some(&format!("rayons {:.1} ms à {} × {}, DLSS {:.1} ms", t.trace, s[0], s[1], t.reconstruct)));
                }
                ui.small(RichText::new("NVIDIA, GeForce RTX et DLSS sont des marques de NVIDIA Corporation. Au régime réel, les pièces mobiles font plus d'un tour par image : elles restent plus floues qu'au ralenti.").color(muted()));
            });
        }

        group(ui, "Rendu photoréaliste", |ui| {
            row_with(ui, Some(ic::SNOWFLAKE), "Instant", |ui| {
                ui.checkbox(&mut p.freeze, "figer : la pose ne bouge plus et l'image s'affine");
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
        group(ui, "Diagnostic", |ui| match &card {
            Some((name, rt)) => {
                row(ui, Some(ic::GRAPHICS_CARD), "Carte graphique", name, None);
                row(ui, Some(ic::CPU), "Ray tracing matériel", if *rt { "disponible" } else { "indisponible" }, (!rt).then_some("le path tracer utilise un calcul logiciel"));
                row(ui, Some(ic::MAGIC_WAND), "DLSS Ray Reconstruction", if live_missing.is_none() { "disponible" } else { "indisponible" }, live_missing.as_deref());
            }
            None => {
                ui.label(RichText::new("Ouvrir la vue 3D pour voir l'état de la carte graphique.").color(muted()));
            }
        });
        if ui.button(format!("{}  Tout remettre par défaut", ic::ARROW_COUNTER_CLOCKWISE)).clicked() {
            *p = View3dPrefs { recent_hdri: std::mem::take(&mut p.recent_hdri), ..def };
        }
        ui.small(RichText::new("Ces réglages ne changent que l'image, jamais la simulation. Vitesses, températures, compositions, rayon de flamme, longueurs, diamètres et volumes viennent de la simulation ; coudes, visserie, teintes, opacités et turbulence visible sont illustratifs.").color(muted()));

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
