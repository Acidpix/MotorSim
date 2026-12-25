//! "Rendu 3D" page of the software settings: every option of the 3D view, by section, applied at
//! once and saved. None of them changes the simulation.

use sim_core::lang::pick;
use sim_core::{t, tf};
use eframe::egui::{self, RichText};
use egui_phosphor::regular as ic;
use render3d::env::EnvPreset;
use render3d::scene::CutSide;
use render3d::{Background, DlssQuality, EnvMap, Fit, Look, Section};

use crate::App;
use crate::theme::{muted, warn};
use crate::ui_kit::{row, row_with};
use crate::view3d::{Renderer, View3dPrefs};

/// Quality presets: label, mesh fineness, small hardware, samples per pixel, bounces.
const QUALITY: [([&str; 2], f32, bool, u32, u32); 4] = [(["Bas", "Low"], 0.6, false, 256, 3), (["Moyen", "Medium"], 0.8, true, 512, 4), (["Élevé", "High"], 1.0, true, 1024, 6), (["Ultra", "Ultra"], 1.6, true, 4096, 10)];

/// Row with a button that restores the default value when it was changed.
fn setting<T: PartialEq + Clone>(ui: &mut egui::Ui, icon: &str, label: &str, value: &mut T, default: &T, add: impl FnOnce(&mut egui::Ui, &mut T)) {
    row_with(ui, Some(icon), label, |ui| {
        add(ui, value);
        if value != default && ui.small_button(ic::ARROW_COUNTER_CLOCKWISE).on_hover_text(t!("Valeur par défaut", "Default value")).clicked() {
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

/// Pictures of the built-in environments; returns the one clicked.
fn gallery(ui: &mut egui::Ui, thumbs: &[(EnvPreset, egui::TextureHandle)], chosen: Option<EnvPreset>) -> Option<EnvPreset> {
    let mut clicked = None;
    ui.horizontal_wrapped(|ui| {
        ui.spacing_mut().item_spacing = egui::vec2(6.0, 6.0);
        for (e, t) in thumbs {
            let img = egui::Button::image(egui::load::SizedTexture::new(t.id(), [112.0, 56.0])).selected(chosen == Some(*e));
            if ui.add(img).on_hover_text(e.label()).clicked() {
                clicked = Some(*e);
            }
        }
    });
    clicked
}

fn file_name(path: &str) -> String {
    std::path::Path::new(path).file_name().map(|f| f.to_string_lossy().into_owned()).unwrap_or_default()
}

/// What stands behind the engine, chosen apart from the lights.
fn background(ui: &mut egui::Ui, p: &mut View3dPrefs, def: &View3dPrefs, thumbs: &[(EnvPreset, egui::TextureHandle)], error: Option<&str>) {
    ui.horizontal_wrapped(|ui| {
        for (kind, label, hint) in [
            (Background::Environment, t!("Éclairage", "Lighting"), t!("L'environnement qui éclaire le moteur", "The environment that lights the engine")),
            (Background::Decor, t!("Décor", "Scenery"), t!("Un autre environnement, qui n'éclaire pas le moteur", "Another environment, which does not light the engine")),
            (Background::Picture, "Image", t!("Un fichier image, fixe derrière le moteur", "A picture file, fixed behind the engine")),
            (Background::Colour([0.05, 0.055, 0.065]), t!("Couleur", "Colour"), t!("Une couleur unie", "One plain colour")),
            (Background::Gradient([0.12, 0.13, 0.15], [0.01, 0.012, 0.016]), t!("Dégradé", "Gradient"), t!("De bas en haut", "From bottom to top")),
            (Background::Black, t!("Noir", "Black"), t!("Noir pur", "Pure black")),
        ] {
            let on = std::mem::discriminant(&p.background) == std::mem::discriminant(&kind);
            if ui.selectable_label(on, label).on_hover_text(hint).clicked() && !on {
                p.background = kind;
            }
        }
    });
    ui.label(RichText::new(t!("Les lumières et les reflets viennent toujours de l'environnement choisi dans Lumière.", "Lights and reflections always come from the environment chosen in Light.")).small().color(muted()));
    match &mut p.background {
        Background::Colour(c) => {
            row_with(ui, Some(ic::PALETTE), t!("Couleur", "Colour"), |ui| {
                colour(ui, c);
            });
        }
        Background::Gradient(a, c) => {
            row_with(ui, Some(ic::GRADIENT), t!("Bas et haut", "Bottom and top"), |ui| {
                colour(ui, a).on_hover_text(t!("Bas", "Bottom"));
                colour(ui, c).on_hover_text(t!("Haut", "Top"));
                if ui.small_button(ic::SWAP).on_hover_text(t!("Inverser", "Swap")).clicked() {
                    std::mem::swap(a, c);
                }
            });
        }
        Background::Decor => {
            if let Some(e) = gallery(ui, thumbs, p.decor_hdri.is_none().then_some(p.decor)) {
                (p.decor, p.decor_hdri) = (e, None);
            }
            row_with(ui, Some(ic::MOUNTAINS), t!("Décor", "Scenery"), |ui| {
                let label = p.decor_hdri.as_deref().map(file_name).unwrap_or_else(|| p.decor.label().to_string());
                egui::ComboBox::from_id_salt("decor3d").selected_text(label).width(230.0).show_ui(ui, |ui| {
                    for e in EnvPreset::ALL {
                        if ui.selectable_label(p.decor_hdri.is_none() && p.decor == e, e.label()).clicked() {
                            (p.decor, p.decor_hdri) = (e, None);
                        }
                    }
                    for f in p.recent_hdri.clone() {
                        if ui.selectable_label(p.decor_hdri.as_ref() == Some(&f), format!("{}  {}", ic::FILE_IMAGE, file_name(&f))).on_hover_text(&f).clicked() {
                            p.choose_decor_hdri(f);
                        }
                    }
                });
                if ui.button(format!("{} HDRI…", ic::FOLDER_OPEN)).clicked()
                    && let Some(f) = rfd::FileDialog::new().add_filter("HDRI", &["hdr", "exr"]).pick_file()
                {
                    p.choose_decor_hdri(f.to_string_lossy().into_owned());
                }
            });
            setting(ui, ic::ARROWS_CLOCKWISE, "Rotation", &mut p.decor_yaw_deg, &def.decor_yaw_deg, |ui, v| {
                ui.add(egui::Slider::new(v, 0.0..=360.0).suffix("°")).on_hover_text(t!("Tourne le décor sans toucher aux lumières", "Turns the scenery without moving the lights"));
            });
        }
        Background::Picture => {
            row_with(ui, Some(ic::FILE_IMAGE), t!("Fichier", "File"), |ui| {
                let label = p.picture.as_deref().map(file_name).unwrap_or_else(|| t!("aucun", "none").to_string());
                if p.recent_pictures.is_empty() {
                    ui.label(RichText::new(label).color(muted()));
                } else {
                    egui::ComboBox::from_id_salt("picture3d").selected_text(label).width(230.0).show_ui(ui, |ui| {
                        for f in p.recent_pictures.clone() {
                            if ui.selectable_label(p.picture.as_ref() == Some(&f), file_name(&f)).on_hover_text(&f).clicked() {
                                p.choose_picture(f);
                            }
                        }
                    });
                }
                if ui.button(format!("{} {}", ic::FOLDER_OPEN, t!("Choisir…", "Choose…"))).on_hover_text("PNG, JPEG, WebP, BMP").clicked()
                    && let Some(f) = rfd::FileDialog::new().add_filter("Images", &["png", "jpg", "jpeg", "webp", "bmp"]).pick_file()
                {
                    p.choose_picture(f.to_string_lossy().into_owned());
                }
            });
            setting(ui, ic::FRAME_CORNERS, t!("Cadrage", "Framing"), &mut p.picture_fit, &def.picture_fit, |ui, v| {
                ui.selectable_value(v, Fit::Cover, t!("Remplir", "Fill")).on_hover_text(t!("Couvre toute la vue, l'image est rognée", "Covers the whole view, the picture is cropped"));
                ui.selectable_value(v, Fit::Contain, t!("Entière", "Whole")).on_hover_text(t!("Toute l'image, bandes noires autour", "The whole picture, black bars around it"));
                ui.selectable_value(v, Fit::Stretch, t!("Étirer", "Stretch"));
            });
        }
        _ => {}
    }
    if let Some(e) = error {
        ui.colored_label(warn(), e);
    }
    if matches!(p.background, Background::Decor | Background::Picture) {
        setting(ui, ic::SUN, t!("Luminosité", "Brightness"), &mut p.backdrop_gain, &def.backdrop_gain, |ui, v| {
            ui.add(egui::Slider::new(v, 0.05..=5.0).logarithmic(true)).on_hover_text(t!("Seulement l'arrière-plan. Il ne change pas avec l'exposition du moteur.", "Background only. It does not change with the exposure of the engine."));
        });
    }
    let blur = match p.background {
        Background::Environment => Some((&mut p.background_blur, &def.background_blur)),
        Background::Decor => Some((&mut p.decor_blur, &def.decor_blur)),
        Background::Picture => Some((&mut p.picture_blur, &def.picture_blur)),
        _ => None,
    };
    if let Some((v, d)) = blur {
        setting(ui, ic::DROP_HALF, t!("Flou", "Blur"), v, d, |ui, v| {
            ui.add(egui::Slider::new(v, 0.0..=1.0)).on_hover_text(t!("Seulement l'arrière-plan : les reflets restent nets", "Background only: reflections stay sharp"));
        });
    }
}

impl App {
    /// Lighting, exposure and display of the 3D view.
    pub(crate) fn pane_render3d(&mut self, ui: &mut egui::Ui) {
        let before = self.prefs.view3d.clone();
        let def = View3dPrefs::default();
        let env_lux = self.view3d.as_ref().map(|v| v.env_lux());
        let env_error = self.view3d.as_ref().and_then(|v| v.env_error.clone());
        let backdrop_error = self.view3d.as_ref().and_then(|v| v.backdrop_error.clone());
        let mut reframe = false;
        let mut save_png: Option<std::path::PathBuf> = None;
        let n_cyl = self.cfg.cylinders.len();
        let card = self.view3d.as_ref().map(|v| (v.gpu().name.clone(), v.gpu().ray_query));
        // Why there is no real-time path tracing, if so.
        let live_info = self.view3d.as_ref().and_then(|v| v.live_info.clone());
        let live_missing = match (&live_info, &self.render_gpu) {
            (Some(Err(e)), _) => Some(e.clone()),
            (_, Some(g)) if !g.ray_query => Some(t!("carte graphique sans ray tracing matériel", "graphics card without hardware ray tracing").into()),
            (_, Some(g)) => g.dlss.err().map(|m| m.label().to_string()),
            _ => None,
        };
        // What the buttons of the section side set: the side facing the camera, the one now kept.
        let opposite = self.view3d.as_ref().map_or((CutSide::Normal, CutSide::Opposite), |v| (v.facing_side(self.prefs.view3d.section, &self.prefs.view3d.cut), v.opposite_side(&self.prefs.view3d.cut)));
        let thumbs = &mut self.env_thumbs;
        let p = &mut self.prefs.view3d;

        group(ui, t!("Qualité", "Quality"), |ui| {
            row_with(ui, Some(ic::SPARKLE), t!("Préréglage", "Preset"), |ui| {
                let now = QUALITY.iter().position(|q| p.detail == q.1 && p.visible.details == q.2 && p.max_spp == q.3 && p.bounces == q.4);
                for (i, q) in QUALITY.iter().enumerate() {
                    if ui.selectable_label(now == Some(i), pick(q.0)).clicked() {
                        (p.detail, p.visible.details, p.max_spp, p.bounces) = (q.1, q.2, q.3, q.4);
                    }
                }
                if now.is_none() {
                    ui.label(RichText::new(t!("Personnalisé", "Custom")).color(muted()));
                }
            });
        });

        group(ui, t!("Lumière", "Light"), |ui| {
            // One missing thumbnail per frame: decoding a photograph takes a moment.
            if let Some(e) = EnvPreset::ALL.into_iter().find(|e| !thumbs.iter().any(|t| t.0 == *e)) {
                thumbs.push((e, thumbnail(ui.ctx(), e)));
                ui.ctx().request_repaint();
            }
            if let Some(e) = gallery(ui, thumbs, p.hdri.is_none().then_some(p.env)) {
                p.choose_environment(e);
            }
            row_with(ui, Some(ic::SUN_HORIZON), t!("Environnement", "Environment"), |ui| {
                let name = file_name;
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
                if ui.button(format!("{} HDRI…", ic::FOLDER_OPEN)).on_hover_text(t!("Image d'environnement .hdr ou .exr (par exemple Poly Haven, libres de droits)", ".hdr or .exr environment image (for example from Poly Haven, free of rights)")).clicked()
                    && let Some(f) = rfd::FileDialog::new().add_filter("HDRI", &["hdr", "exr"]).pick_file()
                {
                    p.choose_hdri(f.to_string_lossy().into_owned());
                }
            });
            if p.hdri.is_some() {
                setting(ui, ic::SLIDERS_HORIZONTAL, t!("Luminance pour 1,0", "Luminance for 1.0"), &mut p.hdri_scale, &def.hdri_scale, |ui, v| {
                    let speed = *v * 0.01;
                    ui.add(egui::DragValue::new(v).range(0.01..=1.0e6).speed(speed).suffix(" cd/m²")).on_hover_text(t!("Une HDRI n'est calibrée que si son auteur l'indique : cette valeur fixe la luminance d'un pixel de valeur 1.", "An HDRI is calibrated only if its author says so: this value sets the luminance of a pixel of value 1."));
                });
            }
            if let Some(e) = &env_error {
                ui.colored_label(warn(), e);
            }
            setting(ui, ic::ARROWS_CLOCKWISE, "Rotation", &mut p.env_yaw_deg, &def.env_yaw_deg, |ui, v| {
                ui.add(egui::Slider::new(v, 0.0..=360.0).suffix("°")).on_hover_text(t!("Fait tourner les lumières autour du moteur", "Turns the lights around the engine"));
            });
            setting(ui, ic::LIGHTBULB, t!("Intensité", "Intensity"), &mut p.env_intensity, &def.env_intensity, |ui, v| {
                ui.add(egui::Slider::new(v, 0.01..=10.0).logarithmic(true)).on_hover_text(t!("Multiplie les lumières. En exposition mesurée, l'image ne s'éclaircit pas : l'incandescence paraît plus forte quand l'intensité baisse.", "Multiplies the lights. With metered exposure the image does not get brighter: incandescence looks stronger when the intensity goes down."));
            });
        });

        group(ui, t!("Fond", "Background"), |ui| background(ui, p, &def, thumbs, backdrop_error.as_deref()));

        group(ui, t!("Exposition", "Exposure"), |ui| {
            row_with(ui, Some(ic::APERTURE), "Mode", |ui| {
                ui.selectable_value(&mut p.auto_exposure, true, t!("Mesurée", "Metered")).on_hover_text(t!("EV100 = log2(E·100/250) sur l'éclairement de la face la plus éclairée (lumière incidente, ISO 2720)", "EV100 = log2(E·100/250) from the illuminance of the brightest-lit face (incident light, ISO 2720)"));
                ui.selectable_value(&mut p.auto_exposure, false, t!("Manuelle", "Manual"));
            });
            if p.auto_exposure {
                setting(ui, ic::PLUS, t!("Correction", "Compensation"), &mut p.ev_bias, &def.ev_bias, |ui, v| {
                    ui.add(egui::Slider::new(v, -6.0..=8.0).step_by(0.5).suffix(t!(" IL", " EV")));
                });
            } else {
                setting(ui, ic::APERTURE, "EV100", &mut p.ev_manual, &def.ev_manual, |ui, v| {
                    ui.add(egui::Slider::new(v, -2.0..=18.0).step_by(0.25));
                });
            }
            if let Some(m) = env_lux {
                row(ui, Some(ic::LIGHTBULB), t!("EV100 utilisé", "EV100 used"), &format!("{:.1}", p.ev100(m)), Some(&tf!("éclairement {m:.0} lx", "illuminance {m:.0} lx")));
            }
        });

        group(ui, t!("Couleurs", "Colours"), |ui| {
            setting(ui, ic::PAINT_BRUSH, t!("Apparence", "Look"), &mut p.look, &def.look, |ui, v| {
                ui.selectable_value(v, Look::BlackBody, t!("Corps noir seul", "Black body only")).on_hover_text(t!("Métaux nus. La seule lumière émise est celle de Planck à la température simulée.", "Bare metals. The only light emitted is Planck's at the simulated temperature."));
                ui.selectable_value(v, Look::Realistic, t!("Réaliste", "Realistic")).on_hover_text(t!("Matériaux naturels, gaz, flammes et particules", "Natural materials, gases, flames and particles"));
                ui.selectable_value(v, Look::Data, t!("Données", "Data")).on_hover_text(t!("Palette des vues 2D (température, pression, composition)", "Palette of the 2D views (temperature, pressure, composition)"));
            });
            setting(ui, ic::FIRE, "Incandescence", &mut p.glow, &def.glow, |ui, v| {
                ui.checkbox(v, t!("parois chaudes, corps noir à la température simulée", "hot walls, black body at the simulated temperature"));
            });
            if p.look == Look::Data {
                setting(ui, ic::THERMOMETER, t!("Gaz coloré", "Coloured gas"), &mut p.gas, &def.gas, |ui, v| {
                    ui.checkbox(v, t!("cylindres et intérieur des conduits ouverts", "cylinders and inside of the open ducts"));
                });
                setting(ui, ic::DROP_HALF, t!("Opacité des couleurs", "Colour opacity"), &mut p.colour_opacity, &def.colour_opacity, |ui, v| {
                    ui.add(egui::Slider::new(v, 0.0..=1.0)).on_hover_text(t!("Dans les cylindres et les conduits transparents (réglables dans Coupe)", "In the cylinders and the transparent ducts (set in Section)"));
                });
                setting(ui, ic::FLAME, t!("Fronts de flamme", "Flame fronts"), &mut p.flame, &def.flame, |ui, v| {
                    ui.checkbox(v, t!("sphères autour des bougies", "spheres around the plugs"));
                });
            }
        });

        group(ui, t!("Coupe", "Section"), |ui| {
            setting(ui, ic::SCISSORS, t!("Carters", "Housings"), &mut p.section, &def.section, |ui, v| {
                for (sec, label) in [(Section::Closed, t!("Fermés", "Closed")), (Section::Longitudinal, t!("Longue", "Long.")), (Section::Transverse, t!("Travers", "Transv.")), (Section::Horizontal, "Horiz."), (Section::Free, t!("Libre", "Free")), (Section::XRay, t!("Rayons X", "X-ray"))] {
                    ui.selectable_value(v, sec, label);
                }
            });
            if p.section.is_cut() {
                let (c, d) = (&mut p.cut, &def.cut);
                setting(ui, ic::ARROWS_HORIZONTAL, "Position", &mut c.offset, &d.offset, |ui, v| {
                    let mut mm = *v * 1000.0;
                    if ui.add(egui::Slider::new(&mut mm, -600.0..=600.0).suffix(" mm")).on_hover_text(t!("Le long de la perpendiculaire au plan. Se règle aussi à la souris avec la poignée orange de la vue.", "Along the normal of the plane. Also set with the mouse, with the orange handle of the view.")).changed() {
                        *v = mm / 1000.0;
                    }
                });
                if p.section == Section::Free {
                    setting(ui, ic::ARROWS_CLOCKWISE, t!("Azimut", "Azimuth"), &mut c.yaw_deg, &d.yaw_deg, |ui, v| {
                        ui.add(egui::Slider::new(v, -180.0..=180.0).suffix("°")).on_hover_text(t!("Direction de la perpendiculaire : 0° vers l'avant du moteur, 90° vers le côté", "Direction of the normal: 0° towards the front of the engine, 90° sideways"));
                    });
                    setting(ui, ic::ANGLE, t!("Inclinaison", "Tilt"), &mut c.pitch_deg, &d.pitch_deg, |ui, v| {
                        ui.add(egui::Slider::new(v, -90.0..=90.0).suffix("°"));
                    });
                }
                if p.section == Section::Transverse {
                    setting(ui, ic::ENGINE, t!("Cylindre", "Cylinder"), &mut c.cylinder, &d.cylinder, |ui, v| {
                        ui.selectable_value(v, None, t!("Suivi", "Followed"));
                        for k in 0..n_cyl {
                            ui.selectable_value(v, Some(k), format!("{}", k + 1));
                        }
                    });
                }
                row_with(ui, Some(ic::SWAP), t!("Côté retiré", "Removed side"), |ui| {
                    let follows = c.removed == CutSide::Camera;
                    if ui.selectable_label(!follows, t!("Fixe", "Fixed")).on_hover_text(t!("La coupe ne change pas quand la caméra tourne", "The section does not change when the camera turns")).clicked() && follows {
                        c.removed = opposite.0;
                    }
                    if ui.selectable_label(follows, t!("Suit la caméra", "Follows the camera")).on_hover_text(t!("Passé 10° derrière le plan, la coupe glisse d'un côté à l'autre du moteur", "Once 10° behind the plane, the section slides from one side of the engine to the other")).clicked() {
                        c.removed = CutSide::Camera;
                    }
                    if ui.button(tf!("{} Inverser", "{} Swap", ic::SWAP)).clicked() {
                        c.removed = opposite.1;
                    }
                });
                row_with(ui, Some(ic::KNIFE), t!("Pièces coupées", "Parts cut"), |ui| {
                    ui.checkbox(&mut c.housings, t!("carters", "housings"));
                    let mut ducts = c.ducts.unwrap_or(p.section != Section::Longitudinal);
                    if ui.checkbox(&mut ducts, t!("conduits", "ducts")).changed() {
                        c.ducts = Some(ducts);
                    }
                    ui.checkbox(&mut c.turbo, "turbo");
                    ui.checkbox(&mut c.moving, t!("pièces mobiles", "moving parts"));
                });
                row_with(ui, Some(ic::DOTS_NINE), t!("Gaz coupés", "Gas cut"), |ui| {
                    ui.checkbox(&mut p.medium.cut, t!("gaz des cylindres", "cylinder gas"));
                    ui.checkbox(&mut p.particles.cut, t!("particules", "particles"));
                });
                if p.section != Section::Longitudinal {
                    setting(ui, ic::ENGINE, t!("Pièces isolées", "Loose parts"), &mut c.keep_loose, &d.keep_loose, |ui, v| {
                        ui.checkbox(v, t!("garder les pièces mobiles du côté retiré", "keep the moving parts of the removed side"));
                    });
                }
                setting(ui, ic::LINE_SEGMENTS, t!("Hachures", "Hatching"), &mut c.hatch, &d.hatch, |ui, v| {
                    ui.checkbox(v, t!("sur les faces de coupe", "on the cut faces"));
                });
                if c.hatch {
                    setting(ui, ic::CIRCLE_HALF, t!("Contraste des hachures", "Hatching contrast"), &mut p.surfaces.hatch, &def.surfaces.hatch, |ui, v| {
                        ui.add(egui::Slider::new(v, 0.0..=1.0));
                    });
                    setting(ui, ic::ARROWS_OUT_LINE_HORIZONTAL, t!("Pas des hachures", "Hatching spacing"), &mut p.surfaces.hatch_size, &def.surfaces.hatch_size, |ui, v| {
                        ui.add(egui::Slider::new(v, 0.3..=4.0).logarithmic(true).prefix("× "));
                    });
                }
                setting(ui, ic::HAND_GRABBING, t!("Poignée", "Handle"), &mut p.cut_handle, &def.cut_handle, |ui, v| {
                    ui.checkbox(v, t!("affichée dans la vue", "shown in the view")).on_hover_text(t!("Glisser : déplacer le plan ; double clic : le recentrer", "Drag: move the plane; double click: centre it"));
                });
            }
            setting(ui, ic::PIPE, t!("Conduits", "Ducts"), &mut p.cut.clear_ducts, &def.cut.clear_ducts, |ui, v| {
                ui.checkbox(v, t!("transparents, pour voir le gaz circuler", "transparent, to see the gas flow"));
            });
        });

        group(ui, t!("Matières", "Materials"), |ui| {
            use render3d::surfaces::{Surface, Surfaces};
            type Get = fn(&mut Surfaces) -> &mut Surface;
            let families: [(&str, &str, &str, Get); 9] = [
                (ic::CUBE, t!("Fonderies d'aluminium", "Aluminium castings"), t!("bloc, culasse, plénum", "block, cylinder head, plenum"), |s| &mut s.castings),
                (ic::GEAR, t!("Aluminium usiné", "Machined aluminium"), t!("pistons, brides, échangeur", "pistons, flanges, intercooler"), |s| &mut s.machined),
                (ic::WRENCH, t!("Acier", "Steel"), t!("vilebrequin, bielles, soupapes, visserie", "crankshaft, rods, valves, screws"), |s| &mut s.steel),
                (ic::HAMMER, t!("Fonte", "Cast iron"), t!("volant, paliers, carter de turbine", "flywheel, bearings, turbine housing"), |s| &mut s.iron),
                (ic::PAINT_ROLLER, t!("Peinture", "Paint"), t!("couvre-culasse", "valve covers"), |s| &mut s.paint),
                (ic::PACKAGE, t!("Plastique", "Plastic"), t!("carter d'huile, boîte à air", "oil pan, airbox"), |s| &mut s.plastic),
                (ic::PIPE, t!("Conduits d'admission", "Intake ducts"), "aluminium", |s| &mut s.intake),
                (ic::PIPE, t!("Conduits d'échappement", "Exhaust ducts"), t!("acier, avant les teintes d'oxydation", "steel, before the oxide tints"), |s| &mut s.exhaust),
                (ic::DROP, t!("Huile", "Oil"), t!("au fond du carter", "at the bottom of the sump"), |s| &mut s.oil),
            ];
            let mut std = def.surfaces;
            for (icon, label, what, get) in families {
                let d = *get(&mut std);
                setting(ui, icon, label, get(&mut p.surfaces), &d, |ui, v| {
                    colour(ui, &mut v.colour).on_hover_text(what);
                    ui.add(egui::Slider::new(&mut v.roughness, 0.02..=1.0).text(t!("rugosité", "roughness"))).on_hover_text(t!("0 : miroir, 1 : mat", "0: mirror, 1: matt"));
                    let mut metal = v.metallic > 0.5;
                    if ui.checkbox(&mut metal, t!("métal", "metal")).changed() {
                        v.metallic = f32::from(metal);
                    }
                });
            }
            let (g, d) = (&mut p.surfaces.glass, &def.surfaces.glass);
            setting(ui, ic::DROP_HALF, t!("Opacité du verre", "Glass opacity"), &mut g.opacity, &d.opacity, |ui, v| {
                ui.add(egui::Slider::new(v, 0.0..=0.8)).on_hover_text(t!("Conduits transparents et carters en rayons X, vue rapide", "Transparent ducts and X-ray housings, fast view"));
            });
            setting(ui, ic::CIRCLE_DASHED, t!("Contour du verre", "Glass rim"), &mut g.rim, &d.rim, |ui, v| {
                ui.add(egui::Slider::new(v, 0.0..=1.0)).on_hover_text(t!("Éclat des bords vus de biais, vue rapide", "Brightness of the edges seen at an angle, fast view"));
            });
            setting(ui, ic::DIAMOND, t!("Indice de réfraction", "Refractive index"), &mut g.ior, &d.ior, |ui, v| {
                ui.add(egui::Slider::new(v, 1.0..=2.4)).on_hover_text(t!("Vues à rayons tracés. 1,0 : aucune déviation ; 1,5 : verre ; 2,4 : diamant", "Ray-traced views. 1.0: no deviation; 1.5: glass; 2.4: diamond"));
            });
            setting(ui, ic::EYEDROPPER, t!("Teinte du verre", "Glass tint"), &mut g.tint, &d.tint, |ui, v| {
                colour(ui, v).on_hover_text(t!("Lumière transmise par chaque paroi, vues à rayons tracés", "Light transmitted by each wall, ray-traced views"));
            });
        });

        group(ui, t!("Gaz", "Gas"), |ui| {
            let (m, d) = (&mut p.medium, &def.medium);
            if p.look == Look::Data {
                ui.label(RichText::new(t!("Sans effet avec l'apparence « Données ».", "No effect with the “Data” look.")).color(muted()));
            }
            row_with(ui, Some(ic::WIND), t!("Affichés", "Shown"), |ui| {
                ui.checkbox(&mut m.fresh, t!("gaz frais", "fresh gas"));
                ui.checkbox(&mut m.combustion, "combustion");
                ui.checkbox(&mut m.exhaust, t!("échappement", "exhaust"));
            });
            setting(ui, ic::DROP_HALF, t!("Opacité", "Opacity"), &mut m.opacity, &d.opacity, |ui, v| {
                ui.add(egui::Slider::new(v, 0.0..=4.0)).on_hover_text(t!("Illustratif : l'air et les gaz brûlés sont presque invisibles en réalité", "Illustrative: air and burned gas are almost invisible in reality"));
            });
            setting(ui, ic::FLAME, t!("Éclat de la flamme", "Flame brightness"), &mut m.flame, &d.flame, |ui, v| {
                ui.add(egui::Slider::new(v, 0.0..=5.0)).on_hover_text(t!("Lueur bleue du front de flamme (illustratif)", "Blue glow of the flame front (illustrative)"));
            });
            setting(ui, ic::WAVES, t!("Plissement", "Wrinkling"), &mut m.wrinkle, &d.wrinkle, |ui, v| {
                ui.add(egui::Slider::new(v, 0.0..=3.0)).on_hover_text(t!("Relief du front autour du rayon de flamme simulé (illustratif ; 0 : sphère exacte)", "Relief of the front around the simulated flame radius (illustrative; 0: exact sphere)"));
            });
            setting(ui, ic::SUN, t!("Émissivité des suies", "Soot emissivity"), &mut m.soot, &d.soot, |ui, v| {
                ui.add(egui::Slider::new(v, 0.0..=0.2).logarithmic(true).smallest_positive(1e-4).suffix(" /m")).on_hover_text(t!("Part de corps noir du gaz brûlé, par mètre traversé, à sa température simulée. La valeur est illustrative.", "Black-body share of the burned gas, per metre crossed, at its simulated temperature. The value is illustrative."));
            });
            setting(ui, ic::STACK, t!("Finesse du calcul", "Computation steps"), &mut m.steps, &d.steps, |ui, v| {
                ui.add(egui::Slider::new(v, 8..=96).suffix(t!(" pas", " steps")));
            });
        });

        group(ui, t!("Particules", "Particles"), |ui| {
            let (q, d) = (&mut p.particles, &def.particles);
            setting(ui, ic::DOTS_NINE, t!("Particules", "Particles"), &mut q.on, &d.on, |ui, v| {
                ui.checkbox(v, t!("portées par la vitesse simulée du gaz (calcul sur la carte graphique)", "carried by the simulated gas velocity (computed on the graphics card)"));
            });
            if q.on {
                setting(ui, ic::HASH, t!("Nombre", "Number"), &mut q.count, &d.count, |ui, v| {
                    ui.add(egui::Slider::new(v, 1000..=render3d::particles::MAX_PARTICLES).logarithmic(true));
                });
                setting(ui, ic::CIRCLE, t!("Taille", "Size"), &mut q.size_mm, &d.size_mm, |ui, v| {
                    ui.add(egui::Slider::new(v, 0.1..=3.0).logarithmic(true).suffix(" mm"));
                });
                setting(ui, ic::CLOCK, t!("Durée de vie", "Lifetime"), &mut q.life, &d.life, |ui, v| {
                    ui.add(egui::Slider::new(v, 0.5..=40.0).logarithmic(true).suffix(t!(" tours", " turns")));
                });
                setting(ui, ic::WAVES, "Turbulence", &mut q.turbulence, &d.turbulence, |ui, v| {
                    ui.add(egui::Slider::new(v, 0.0..=4.0)).on_hover_text(t!("Mélange et rouleau dans le cylindre (illustratif)", "Mixing and tumble in the cylinder (illustrative)"));
                });
                setting(ui, ic::WIND, t!("Traînées", "Trails"), &mut q.trail, &d.trail, |ui, v| {
                    ui.add(egui::Slider::new(v, 0.0..=4.0)).on_hover_text(t!("Longueur, en part du chemin parcouru entre deux images. En temps réel le gaz va trop vite pour être suivi : passer au ralenti.", "Length, as a share of the way covered between two images. In real time the gas is too fast to follow: use slow motion."));
                });
                row_with(ui, Some(ic::EYE), t!("Où", "Where"), |ui| {
                    ui.checkbox(&mut q.cylinders, t!("cylindres", "cylinders"));
                    ui.checkbox(&mut q.ducts, t!("conduits", "ducts"));
                });
            }
        });

        group(ui, t!("Formes", "Shapes"), |ui| {
            setting(ui, ic::EYE, t!("Pièces visibles", "Visible parts"), &mut p.visible, &def.visible, |ui, v| {
                ui.checkbox(&mut v.housings, t!("carters", "housings"));
                ui.checkbox(&mut v.valve_gear, t!("distribution", "valve gear"));
                ui.checkbox(&mut v.crank, t!("équipage mobile", "crank train"));
                ui.checkbox(&mut v.ducts, t!("conduits", "ducts"));
                ui.checkbox(&mut v.turbo, "turbo");
                ui.checkbox(&mut v.details, t!("visserie", "screws"));
                ui.checkbox(&mut v.oil, t!("huile", "oil"));
            });
            setting(ui, ic::POLYGON, t!("Finesse des formes", "Mesh fineness"), &mut p.detail, &def.detail, |ui, v| {
                // Rebuilt when the slider is released, not at every step of the drag.
                let id = ui.scope_id().with("detail drag");
                let mut x = ui.data(|d| d.get_temp::<f32>(id)).unwrap_or(*v);
                let r = ui.add(egui::Slider::new(&mut x, 0.4..=2.0).step_by(0.1)).on_hover_text(t!("Maillage des conduits et volumes ; la simulation n'est pas touchée", "Mesh of the ducts and volumes; the simulation is not affected"));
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

        group(ui, t!("Caméra", "Camera"), |ui| {
            setting(ui, ic::CAMERA, t!("Focale", "Focal length"), &mut p.focal_mm, &def.focal_mm, |ui, v| {
                ui.add(egui::Slider::new(v, 14.0..=200.0).logarithmic(true).suffix(" mm"));
                if ui.button(tf!("{} Recadrer", "{} Frame", ic::FRAME_CORNERS)).clicked() {
                    reframe = true;
                }
            });
            setting(ui, ic::APERTURE, t!("Ouverture", "Aperture"), &mut p.f_number, &def.f_number, |ui, v| {
                let mut dof = *v > 0.0;
                if ui.checkbox(&mut dof, t!("profondeur de champ", "depth of field")).changed() {
                    *v = if dof { 4.0 } else { 0.0 };
                }
                if dof {
                    ui.add(egui::Slider::new(v, 1.4..=22.0).logarithmic(true).prefix("f/")).on_hover_text(t!("Pupille de diamètre f/N, mise au point sur le centre de l'orbite (rendu photoréaliste)", "Pupil of diameter f/N, focused on the centre of the orbit (photorealistic rendering)"));
                }
            });
        });

        group(ui, t!("Moteur de rendu", "Renderer"), |ui| {
            setting(ui, ic::SPARKLE, t!("Rendu", "Rendering"), &mut p.renderer, &def.renderer, |ui, v| {
                ui.selectable_value(v, Renderer::Fast, t!("Rapide", "Fast")).on_hover_text(t!("Pixellisation, environ 1 ms par image", "Rasterisation, about 1 ms per image"));
                let ok = live_missing.is_none();
                let r = ui.add_enabled_ui(ok, |ui| ui.selectable_value(v, Renderer::Realtime, t!("RTX temps réel", "RTX real time"))).inner;
                r.on_hover_text(t!("Rayons tracés à chaque image, débruités et agrandis par NVIDIA DLSS Ray Reconstruction", "Rays traced at every image, denoised and upscaled by NVIDIA DLSS Ray Reconstruction")).on_disabled_hover_text(live_missing.clone().unwrap_or_default());
                ui.selectable_value(v, Renderer::Photo, t!("Photoréaliste", "Photorealistic")).on_hover_text(t!("Référence, sans IA : l'image s'affine tant que rien ne bouge", "Reference, without AI: the image refines as long as nothing moves"));
            });
            if let Some(e) = &live_missing {
                ui.small(RichText::new(tf!("RTX temps réel : {e}.", "RTX real time: {e}.")).color(muted()));
            }
            if let Some((_, true)) = &card {
                setting(ui, ic::CPU, t!("Cœurs RT", "RT cores"), &mut p.rt_cores, &def.rt_cores, |ui, v| {
                    ui.checkbox(v, t!("rayons tracés par le matériel RTX (sinon par un calcul équivalent, plus lent)", "rays traced by the RTX hardware (otherwise by an equivalent, slower computation)"));
                });
            }
        });

        if live_missing.is_none() {
            group(ui, "NVIDIA DLSS", |ui| {
                setting(ui, ic::ARROWS_OUT_SIMPLE, t!("Résolution tracée", "Traced resolution"), &mut p.dlss, &def.dlss, |ui, v| {
                    for q in DlssQuality::ALL {
                        ui.selectable_value(v, q, q.label());
                    }
                });
                setting(ui, ic::IMAGES, t!("Échantillons", "Samples"), &mut p.rt_samples, &def.rt_samples, |ui, v| {
                    ui.add(egui::Slider::new(v, 1..=8).suffix(t!(" /pixel tracé", " /traced pixel")));
                });
                setting(ui, ic::ARROWS_OUT, t!("Rebonds", "Bounces"), &mut p.rt_bounces, &def.rt_bounces, |ui, v| {
                    ui.add(egui::Slider::new(v, 1..=12));
                });
                if let Some(Ok((s, t))) = &live_info {
                    row(ui, Some(ic::TIMER), t!("Temps carte graphique", "Graphics card time"), &format!("{:.1} ms", t.trace + t.reconstruct), Some(&tf!("rayons {:.1} ms à {} × {}, DLSS {:.1} ms", "rays {:.1} ms at {} × {}, DLSS {:.1} ms", t.trace, s[0], s[1], t.reconstruct)));
                }
                ui.small(RichText::new(t!("NVIDIA, GeForce RTX et DLSS sont des marques de NVIDIA Corporation. Au régime réel, les pièces mobiles font plus d'un tour par image : elles restent plus floues qu'au ralenti.", "NVIDIA, GeForce RTX and DLSS are trademarks of NVIDIA Corporation. At real speed the moving parts make more than one turn per image: they stay blurrier than in slow motion.")).color(muted()));
            });
        }

        group(ui, t!("Rendu photoréaliste", "Photorealistic rendering"), |ui| {
            row_with(ui, Some(ic::SNOWFLAKE), t!("Instant", "Moment"), |ui| {
                ui.checkbox(&mut p.freeze, t!("figer : la pose ne bouge plus et l'image s'affine", "freeze: the pose stops and the image refines"));
            });
            setting(ui, ic::IMAGES, t!("Échantillons", "Samples"), &mut p.max_spp, &def.max_spp, |ui, v| {
                ui.add(egui::Slider::new(v, 16..=16384).logarithmic(true).suffix(" /pixel"));
            });
            setting(ui, ic::ARROWS_OUT, t!("Rebonds", "Bounces"), &mut p.bounces, &def.bounces, |ui, v| {
                ui.add(egui::Slider::new(v, 1..=16));
            });
            row_with(ui, Some(ic::FLOPPY_DISK), "Image", |ui| {
                if ui.button(tf!("{} Enregistrer en PNG…", "{} Save as PNG…", ic::DOWNLOAD_SIMPLE)).clicked() {
                    save_png = rfd::FileDialog::new().add_filter("PNG", &["png"]).set_file_name("motorsim.png").save_file();
                }
            });
        });
        group(ui, t!("Diagnostic", "Diagnostics"), |ui| match &card {
            Some((name, rt)) => {
                row(ui, Some(ic::GRAPHICS_CARD), t!("Carte graphique", "Graphics card"), name, None);
                row(ui, Some(ic::CPU), t!("Ray tracing matériel", "Hardware ray tracing"), if *rt { t!("disponible", "available") } else { t!("indisponible", "unavailable") }, (!rt).then_some(t!("le path tracer utilise un calcul logiciel", "the path tracer uses a software computation")));
                row(ui, Some(ic::MAGIC_WAND), "DLSS Ray Reconstruction", if live_missing.is_none() { t!("disponible", "available") } else { t!("indisponible", "unavailable") }, live_missing.as_deref());
            }
            None => {
                ui.label(RichText::new(t!("Ouvrir la vue 3D pour voir l'état de la carte graphique.", "Open the 3D view to see the state of the graphics card.")).color(muted()));
            }
        });
        if ui.button(tf!("{}  Tout remettre par défaut", "{}  Reset everything", ic::ARROW_COUNTER_CLOCKWISE)).clicked() {
            *p = View3dPrefs { recent_hdri: std::mem::take(&mut p.recent_hdri), ..def };
        }
        ui.small(RichText::new(t!("Ces réglages ne changent que l'image, jamais la simulation. Vitesses, températures, compositions, rayon de flamme, longueurs, diamètres et volumes viennent de la simulation ; coudes, visserie, teintes, opacités et turbulence visible sont illustratifs.", "These settings only change the picture, never the simulation. Speeds, temperatures, compositions, flame radius, lengths, diameters and volumes come from the simulation; bends, screws, tints, opacities and visible turbulence are illustrative.")).color(muted()));

        if let (Some(path), Some(v)) = (save_png, &mut self.view3d) {
            v.export_png(&path, &self.prefs.view3d);
        }
        if let Some(m) = self.view3d.as_ref().and_then(|v| v.export_msg.clone()) {
            ui.colored_label(muted(), m);
        }
        if let Some((n, t)) = self.view3d.as_ref().and_then(|v| v.progress) {
            ui.colored_label(muted(), tf!("{n} / {t} échantillons par pixel", "{n} / {t} samples per pixel"));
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
