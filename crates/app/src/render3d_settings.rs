//! "Rendu 3D" page of the software settings: every option of the 3D view, by section, applied at
//! once and saved. None of them changes the simulation.

use sim_core::lang::pick;
use sim_core::tl;
use sim_core::{t, tf};
use eframe::egui::{self, RichText};
use egui_phosphor::regular as ic;
use render3d::env::EnvPreset;
use render3d::scene::CutSide;
use render3d::reconstruct::{METHOD, Method};
use render3d::{ParticleOptions, Background, ReconstructionQuality, EnvMap, Fit, Look, Section};

use crate::App;
use crate::theme::{muted, warn};
use crate::ui_kit::{row, row_split, row_with};
use crate::view3d::{Renderer, View3dPrefs};

/// Quality presets: label, mesh fineness, small hardware, samples per pixel, bounces.
const QUALITY: [([&str; sim_core::lang::Lang::COUNT], f32, bool, u32, u32); 4] = [(tl!("Low"), 0.6, false, 256, 3), (tl!("Medium"), 0.8, true, 512, 4), (tl!("High"), 1.0, true, 1024, 6), (tl!("Ultra"), 1.6, true, 4096, 10)];

/// Row with a button that restores the default value when it was changed.
fn setting<T: PartialEq + Clone>(ui: &mut egui::Ui, icon: &str, label: &str, value: &mut T, default: &T, add: impl FnOnce(&mut egui::Ui, &mut T)) {
    row_split(ui, Some(icon), label, 0.36, |ui| {
        add(ui, value);
        if value != default && ui.small_button(ic::ARROW_COUNTER_CLOCKWISE).on_hover_text(t!("Default value")).clicked() {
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
            let img = egui::Button::image(egui::load::SizedTexture::new(t.id(), [112.0, 56.0])).selected(chosen == Some(*e)).corner_radius(crate::theme::CARD_RADIUS);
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
            (Background::Environment, t!("Lighting"), t!("The environment that lights the engine")),
            (Background::Decor, t!("Scenery"), t!("Another environment, which does not light the engine")),
            (Background::Picture, t!("Image"), t!("A picture file, fixed behind the engine")),
            (Background::Colour([0.05, 0.055, 0.065]), t!("Colour"), t!("One plain colour")),
            (Background::Gradient([0.12, 0.13, 0.15], [0.01, 0.012, 0.016]), t!("Gradient"), t!("From bottom to top")),
            (Background::Black, t!("Black"), t!("Pure black")),
        ] {
            let on = std::mem::discriminant(&p.background) == std::mem::discriminant(&kind);
            if ui.selectable_label(on, label).on_hover_text(hint).clicked() && !on {
                p.background = kind;
            }
        }
    });
    ui.label(RichText::new(t!("Lights and reflections always come from the environment chosen in Light.")).small().color(muted()));
    match &mut p.background {
        Background::Colour(c) => {
            row_with(ui, Some(ic::PALETTE), t!("Colour"), |ui| {
                colour(ui, c);
            });
        }
        Background::Gradient(a, c) => {
            row_with(ui, Some(ic::GRADIENT), t!("Bottom and top"), |ui| {
                colour(ui, a).on_hover_text(t!("Bottom"));
                colour(ui, c).on_hover_text(t!("Top"));
                if ui.small_button(ic::SWAP).on_hover_text(t!("Swap")).clicked() {
                    std::mem::swap(a, c);
                }
            });
        }
        Background::Decor => {
            if let Some(e) = gallery(ui, thumbs, p.decor_hdri.is_none().then_some(p.decor)) {
                (p.decor, p.decor_hdri) = (e, None);
            }
            row_with(ui, Some(ic::MOUNTAINS), t!("Scenery"), |ui| {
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
            setting(ui, ic::ARROWS_CLOCKWISE, t!("Rotation"), &mut p.decor_yaw_deg, &def.decor_yaw_deg, |ui, v| {
                ui.add(crate::ui_kit::slider(v, 0.0..=360.0).suffix("°")).on_hover_text(t!("Turns the scenery without moving the lights"));
            });
        }
        Background::Picture => {
            row_with(ui, Some(ic::FILE_IMAGE), t!("File"), |ui| {
                let label = p.picture.as_deref().map(file_name).unwrap_or_else(|| t!("none").to_string());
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
                if ui.button(format!("{} {}", ic::FOLDER_OPEN, t!("Choose…"))).on_hover_text("PNG, JPEG, WebP, BMP").clicked()
                    && let Some(f) = rfd::FileDialog::new().add_filter(t!("Images"), &["png", "jpg", "jpeg", "webp", "bmp"]).pick_file()
                {
                    p.choose_picture(f.to_string_lossy().into_owned());
                }
            });
            setting(ui, ic::FRAME_CORNERS, t!("Framing"), &mut p.picture_fit, &def.picture_fit, |ui, v| {
                ui.selectable_value(v, Fit::Cover, t!("Fill")).on_hover_text(t!("Covers the whole view, the picture is cropped"));
                ui.selectable_value(v, Fit::Contain, t!("Whole")).on_hover_text(t!("The whole picture, black bars around it"));
                ui.selectable_value(v, Fit::Stretch, t!("Stretch"));
            });
        }
        _ => {}
    }
    if let Some(e) = error {
        ui.colored_label(warn(), e);
    }
    if matches!(p.background, Background::Decor | Background::Picture) {
        setting(ui, ic::SUN, t!("Brightness"), &mut p.backdrop_gain, &def.backdrop_gain, |ui, v| {
            ui.add(crate::ui_kit::slider(v, 0.05..=5.0).logarithmic(true)).on_hover_text(t!("Background only. It does not change with the exposure of the engine."));
        });
    }
    let blur = match p.background {
        Background::Environment => Some((&mut p.background_blur, &def.background_blur)),
        Background::Decor => Some((&mut p.decor_blur, &def.decor_blur)),
        Background::Picture => Some((&mut p.picture_blur, &def.picture_blur)),
        _ => None,
    };
    if let Some((v, d)) = blur {
        setting(ui, ic::DROP_HALF, t!("Blur"), v, d, |ui, v| {
            ui.add(crate::ui_kit::slider(v, 0.0..=1.0)).on_hover_text(t!("Background only: reflections stay sharp"));
        });
    }
}

/// Number and colours of the particles: what the button of the 3D view offers at once.
pub(crate) fn particle_look(ui: &mut egui::Ui, q: &mut ParticleOptions, colours: bool) {
    let d = ParticleOptions::default();
    group(ui, t!("Number"), |ui| {
        setting(ui, ic::HASH, t!("Number"), &mut q.count, &d.count, |ui, v| {
            ui.add(crate::ui_kit::slider(v, 1000..=render3d::particles::MAX_PARTICLES).logarithmic(true));
        });
        let mut percent = |icon: &str, label: &str, tip: &str, x: &mut f32, or: f32| {
            setting(ui, icon, label, x, &or, |ui, v| {
                let mut p = 100.0 * *v;
                if ui.add(crate::ui_kit::slider(&mut p, 0.0..=100.0).step_by(1.0).suffix(" %")).on_hover_text(tip).changed() {
                    *v = p / 100.0;
                }
            });
        };
        if q.cylinders && q.ducts {
            percent(ic::ENGINE, t!("Share in the cylinders"), t!("The others are in the ducts"), &mut q.inside, d.inside);
        }
        if q.spray {
            percent(ic::DROP, t!("Fuel droplets"), t!("Most droplets of injected fuel, as a share of the number of particles, to which they are added"), &mut q.droplets, d.droplets);
        }
    });
    if colours && q.beads {
        group(ui, t!("Colours"), |ui| {
            let (c, d) = (&mut q.colours, &d.colours);
            for (icon, label, tip, v, or) in [
                (ic::SNOWFLAKE, t!("Fresh gas"), t!("Up to about 60 °C"), &mut c.fresh, &d.fresh),
                (ic::THERMOMETER, t!("Warm gas"), t!("Around 320 °C"), &mut c.warm, &d.warm),
                (ic::THERMOMETER_HOT, t!("Hot gas"), t!("From about 580 °C"), &mut c.hot, &d.hot),
                (ic::FIRE, t!("Flame"), t!("Above 2200 °C, brighter than the others"), &mut c.flame, &d.flame),
                (ic::GAS_PUMP, t!("Fuel"), t!("Droplets, and as many particles as there is fuel vapour in the gas"), &mut c.fuel, &d.fuel),
            ] {
                setting(ui, icon, label, v, or, |ui, v| {
                    colour(ui, v).on_hover_text(tip);
                });
            }
            ui.small(RichText::new(t!("Between two temperatures the colours blend. The “Data” look keeps the colours of its scale.")).color(muted()));
        });
    }
}

impl App {
    /// "Particles" page of the software settings.
    pub(crate) fn pane_particles(&mut self, ui: &mut egui::Ui) {
        let before = self.prefs.view3d.clone();
        let q = &mut self.prefs.view3d.particles;
        let d = ParticleOptions::default();
        group(ui, t!("Display"), |ui| {
            setting(ui, ic::DOTS_NINE, t!("Particles"), &mut q.on, &d.on, |ui, v| {
                ui.checkbox(v, t!("carried by the simulated gas velocity (computed on the graphics card)"));
            });
            if !q.on {
                return;
            }
            setting(ui, ic::LIGHTBULB, t!("Lit beads"), &mut q.beads, &d.beads, |ui, v| {
                ui.checkbox(v, t!("solid and lit, coloured by temperature")).on_hover_text(t!("The air is seen too. Without it: faint trails, and invisible air."));
            });
            row_with(ui, Some(ic::EYE), t!("Where"), |ui| {
                ui.checkbox(&mut q.cylinders, t!("cylinders"));
                ui.checkbox(&mut q.ducts, t!("ducts"));
                ui.checkbox(&mut q.spray, t!("injected fuel")).on_hover_text(t!("Droplets from the injectors, at the simulated pressure and time. Their size and the shape of the jets are illustrative."));
            });
            setting(ui, ic::CIRCLE, t!("Size"), &mut q.size_mm, &d.size_mm, |ui, v| {
                ui.add(crate::ui_kit::slider(v, 0.1..=3.0).logarithmic(true).suffix(" mm"));
            });
        });
        if q.on {
            particle_look(ui, q, true);
            group(ui, t!("Motion"), |ui| {
                setting(ui, ic::WIND, t!("Trails"), &mut q.trail, &d.trail, |ui, v| {
                    ui.add(crate::ui_kit::slider(v, 0.0..=4.0)).on_hover_text(t!("How far the particles are drawn out along their way (0: not at all). At full speed only a part of the way of the gas is shown: use slow motion to follow it."));
                });
                setting(ui, ic::WAVES, t!("Turbulence"), &mut q.turbulence, &d.turbulence, |ui, v| {
                    ui.add(crate::ui_kit::slider(v, 0.0..=4.0)).on_hover_text(t!("Mixing by the eddies in the cylinder (1: the simulated turbulence) and in the ducts (illustrative). Swirl and tumble are always the simulated ones."));
                });
                setting(ui, ic::CLOCK, t!("Lifetime"), &mut q.life, &d.life, |ui, v| {
                    ui.add(crate::ui_kit::slider(v, 0.5..=40.0).logarithmic(true).suffix(t!(" turns")));
                });
            });
        }
        if ui.button(tf!("{}  Reset everything", ic::ARROW_COUNTER_CLOCKWISE)).clicked() {
            *q = d;
        }
        if self.prefs.view3d != before && !ui.input(|i| i.pointer.any_down()) {
            let _ = self.prefs.save();
        }
        // A drag changes the value at every frame: save once it is over.
        if ui.input(|i| i.pointer.any_released()) {
            let _ = self.prefs.save();
        }
    }

    /// Lighting, exposure and display of the 3D view.
    pub(crate) fn pane_render3d(&mut self, ui: &mut egui::Ui) {
        let before = self.prefs.view3d.clone();
        let def = View3dPrefs::default();
        let lux = self.view3d.as_ref().map(|v| v.lux());
        let studio_view = self.view3d.as_ref().and_then(|v| Some((v.stage()?, v.orbit_camera(&self.prefs.view3d))));
        let mut frame_lights = false;
        let env_error = self.view3d.as_ref().and_then(|v| v.env_error.clone());
        let backdrop_error = self.view3d.as_ref().and_then(|v| v.backdrop_error.clone());
        let mut reframe = false;
        let mut save_png: Option<std::path::PathBuf> = None;
        let n_cyl = self.cfg.cylinders.len();
        let card = self.view3d.as_ref().map(|v| (v.gpu().name.clone(), v.gpu().ray_query));
        // Each system has its own reconstruction, and its own words.
        let apple = METHOD == Method::MetalFx;
        let able = self.render_gpu.as_ref().and_then(|g| g.reconstruction.ok());
        // Why there is no real-time path tracing, if so.
        let live_info = self.view3d.as_ref().and_then(|v| v.live_info.clone());
        let live_missing = match (&live_info, &self.render_gpu) {
            (Some(Err(e)), _) => Some(e.clone()),
            (_, Some(g)) if !g.ray_query => Some(t!("graphics card without hardware ray tracing").into()),
            (_, Some(g)) => g.reconstruction.err().map(|m| m.label().to_string()),
            _ => None,
        };
        // What the buttons of the section side set: the side facing the camera, the one now kept.
        let opposite = self.view3d.as_ref().map_or((CutSide::Normal, CutSide::Opposite), |v| (v.facing_side(self.prefs.view3d.section, &self.prefs.view3d.cut), v.opposite_side(&self.prefs.view3d.cut)));
        // Without the view, lights are set for an engine of ordinary size.
        let mut unused = crate::lights::Handles::default();
        let handles = self.view3d.as_mut().map_or(&mut unused, |v| &mut v.lights);
        let thumbs = &mut self.env_thumbs;
        let p = &mut self.prefs.view3d;

        group(ui, t!("Quality"), |ui| {
            row_split(ui, Some(ic::SPARKLE), t!("Preset"), 0.36, |ui| {
                let now = QUALITY.iter().position(|q| p.detail == q.1 && p.visible.details == q.2 && p.max_spp == q.3 && p.bounces == q.4);
                for (i, q) in QUALITY.iter().enumerate() {
                    if ui.selectable_label(now == Some(i), pick(q.0)).clicked() {
                        (p.detail, p.visible.details, p.max_spp, p.bounces) = (q.1, q.2, q.3, q.4);
                    }
                }
                if now.is_none() {
                    ui.label(RichText::new(t!("Custom")).color(muted()));
                }
            });
        });

        group(ui, t!("Light"), |ui| {
            // One missing thumbnail per frame: decoding a photograph takes a moment.
            if let Some(e) = EnvPreset::ALL.into_iter().find(|e| !thumbs.iter().any(|t| t.0 == *e)) {
                thumbs.push((e, thumbnail(ui.ctx(), e)));
                ui.ctx().request_repaint();
            }
            if let Some(e) = gallery(ui, thumbs, p.hdri.is_none().then_some(p.env)) {
                p.choose_environment(e);
            }
            row_with(ui, Some(ic::SUN_HORIZON), t!("Environment"), |ui| {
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
                if ui.button(format!("{} HDRI…", ic::FOLDER_OPEN)).on_hover_text(t!(".hdr or .exr environment image (for example from Poly Haven, free of rights)")).clicked()
                    && let Some(f) = rfd::FileDialog::new().add_filter("HDRI", &["hdr", "exr"]).pick_file()
                {
                    p.choose_hdri(f.to_string_lossy().into_owned());
                }
            });
            if p.hdri.is_some() {
                setting(ui, ic::SLIDERS_HORIZONTAL, t!("Luminance for 1.0"), &mut p.hdri_scale, &def.hdri_scale, |ui, v| {
                    let speed = *v * 0.01;
                    ui.add(crate::ui_kit::num_field(v).range(0.01..=1.0e6).speed(speed).suffix(" cd/m²")).on_hover_text(t!("An HDRI is calibrated only if its author says so: this value sets the luminance of a pixel of value 1."));
                });
            }
            if let Some(e) = &env_error {
                ui.colored_label(warn(), e);
            }
            setting(ui, ic::ARROWS_CLOCKWISE, t!("Rotation"), &mut p.env_yaw_deg, &def.env_yaw_deg, |ui, v| {
                ui.add(crate::ui_kit::slider(v, 0.0..=360.0).suffix("°")).on_hover_text(t!("Turns the lights around the engine"));
            });
            setting(ui, ic::LIGHTBULB, t!("Intensity"), &mut p.env_intensity, &def.env_intensity, |ui, v| {
                ui.add(crate::ui_kit::slider(v, 0.01..=10.0).logarithmic(true)).on_hover_text(t!("Multiplies the lights. With metered exposure the image does not get brighter: incandescence looks stronger when the intensity goes down."));
            });
        });

        group(ui, t!("3D lights"), |ui| {
            let (stage, camera) = studio_view.unwrap_or((render3d::Stage { centre: Default::default(), radius: 0.3 }, Default::default()));
            crate::lights::settings(ui, p, stage, &camera, handles, &mut frame_lights);
        });

        group(ui, t!("Background"), |ui| background(ui, p, &def, thumbs, backdrop_error.as_deref()));

        group(ui, t!("Exposure"), |ui| {
            row_with(ui, Some(ic::APERTURE), t!("Mode"), |ui| {
                ui.selectable_value(&mut p.auto_exposure, true, t!("Metered")).on_hover_text(t!("EV100 = log2(E·100/250) from the illuminance of the brightest-lit face (incident light, ISO 2720)"));
                ui.selectable_value(&mut p.auto_exposure, false, t!("Manual"));
            });
            if p.auto_exposure {
                setting(ui, ic::PLUS, t!("Compensation"), &mut p.ev_bias, &def.ev_bias, |ui, v| {
                    ui.add(crate::ui_kit::slider(v, -6.0..=8.0).step_by(0.5).suffix(t!(" EV")));
                });
            } else {
                setting(ui, ic::APERTURE, "EV100", &mut p.ev_manual, &def.ev_manual, |ui, v| {
                    ui.add(crate::ui_kit::slider(v, -2.0..=18.0).step_by(0.25));
                });
            }
            if let Some(m) = lux {
                row(ui, Some(ic::LIGHTBULB), t!("EV100 used"), &format!("{:.1}", p.ev100(m)), Some(&tf!("illuminance {m:.0} lx")));
            }
        });

        group(ui, t!("Colours"), |ui| {
            setting(ui, ic::PAINT_BRUSH, t!("Look"), &mut p.look, &def.look, |ui, v| {
                ui.selectable_value(v, Look::Real, t!("Real")).on_hover_text(t!("What a camera would see: bare materials, hot parts glowing, blue flame and fuel droplets. Air and burned gas are invisible, unless the particles are lit beads."));
                ui.selectable_value(v, Look::Data, t!("Data")).on_hover_text(t!("False colours of the simulated values, with their scale"));
            });
            setting(ui, ic::FIRE, t!("Incandescence"), &mut p.glow, &def.glow, |ui, v| {
                ui.checkbox(v, t!("hot walls, black body at the simulated temperature"));
            });
            let dim_before = p.dim;
            setting(ui, ic::MOON, t!("Low light"), &mut p.dim, &def.dim, |ui, v| {
                ui.checkbox(v, t!("a dim room, where the glow of hot parts shows"));
            });
            // The dim room is there to see the glow.
            p.glow |= p.dim && !dim_before;
            if p.look == Look::Data {
                setting(ui, ic::THERMOMETER, t!("Coloured gas"), &mut p.gas, &def.gas, |ui, v| {
                    ui.checkbox(v, t!("cylinders and inside of the open ducts"));
                });
                setting(ui, ic::DROP_HALF, t!("Colour opacity"), &mut p.colour_opacity, &def.colour_opacity, |ui, v| {
                    ui.add(crate::ui_kit::slider(v, 0.0..=1.0)).on_hover_text(t!("In the cylinders and the transparent ducts (set in Section)"));
                });
                setting(ui, ic::FLAME, t!("Flame fronts"), &mut p.flame, &def.flame, |ui, v| {
                    ui.checkbox(v, t!("spheres around the plugs"));
                });
            }
        });

        group(ui, t!("Section"), |ui| {
            setting(ui, ic::SCISSORS, t!("Housings"), &mut p.section, &def.section, |ui, v| {
                for (sec, label) in [(Section::Closed, t!("Closed")), (Section::Longitudinal, t!("Long.")), (Section::Transverse, t!("Transv.")), (Section::Horizontal, t!("Horiz.")), (Section::Free, t!("Free")), (Section::XRay, t!("X-ray"))] {
                    ui.selectable_value(v, sec, label);
                }
            });
            if p.section.is_cut() {
                let (c, d) = (&mut p.cut, &def.cut);
                setting(ui, ic::ARROWS_HORIZONTAL, t!("Position"), &mut c.offset, &d.offset, |ui, v| {
                    let mut mm = *v * 1000.0;
                    if ui.add(crate::ui_kit::slider(&mut mm, -600.0..=600.0).suffix(" mm")).on_hover_text(t!("Along the normal of the plane. Also set with the mouse, with the orange handle of the view.")).changed() {
                        *v = mm / 1000.0;
                    }
                });
                if p.section == Section::Free {
                    setting(ui, ic::ARROWS_CLOCKWISE, t!("Azimuth"), &mut c.yaw_deg, &d.yaw_deg, |ui, v| {
                        ui.add(crate::ui_kit::slider(v, -180.0..=180.0).suffix("°")).on_hover_text(t!("Direction of the normal: 0° towards the front of the engine, 90° sideways"));
                    });
                    setting(ui, ic::ANGLE, t!("Tilt"), &mut c.pitch_deg, &d.pitch_deg, |ui, v| {
                        ui.add(crate::ui_kit::slider(v, -90.0..=90.0).suffix("°"));
                    });
                }
                if p.section == Section::Transverse {
                    setting(ui, ic::ENGINE, t!("Cylinder"), &mut c.cylinder, &d.cylinder, |ui, v| {
                        ui.selectable_value(v, None, t!("Followed"));
                        for k in 0..n_cyl {
                            ui.selectable_value(v, Some(k), format!("{}", k + 1));
                        }
                    });
                }
                row_with(ui, Some(ic::SWAP), t!("Removed side"), |ui| {
                    let follows = c.removed == CutSide::Camera;
                    if ui.selectable_label(!follows, t!("Fixed")).on_hover_text(t!("The section does not change when the camera turns")).clicked() && follows {
                        c.removed = opposite.0;
                    }
                    if ui.selectable_label(follows, t!("Follows the camera")).on_hover_text(t!("Once 10° behind the plane, the section slides from one side of the engine to the other")).clicked() {
                        c.removed = CutSide::Camera;
                    }
                    if ui.button(tf!("{} Swap", ic::SWAP)).clicked() {
                        c.removed = opposite.1;
                    }
                });
                row_with(ui, Some(ic::KNIFE), t!("Parts cut"), |ui| {
                    ui.checkbox(&mut c.housings, t!("housings"));
                    let mut ducts = c.ducts.unwrap_or(p.section != Section::Longitudinal);
                    if ui.checkbox(&mut ducts, t!("ducts")).changed() {
                        c.ducts = Some(ducts);
                    }
                    ui.checkbox(&mut c.turbo, "turbo");
                    ui.checkbox(&mut c.moving, t!("moving parts"));
                });
                row_with(ui, Some(ic::DOTS_NINE), t!("Gas cut"), |ui| {
                    ui.checkbox(&mut p.particles.cut, t!("particles"));
                });
                if p.section != Section::Longitudinal {
                    setting(ui, ic::ENGINE, t!("Loose parts"), &mut c.keep_loose, &d.keep_loose, |ui, v| {
                        ui.checkbox(v, t!("keep the moving parts of the removed side"));
                    });
                }
                setting(ui, ic::LINE_SEGMENTS, t!("Hatching"), &mut c.hatch, &d.hatch, |ui, v| {
                    ui.checkbox(v, t!("on the cut faces"));
                });
                if c.hatch {
                    setting(ui, ic::CIRCLE_HALF, t!("Hatching contrast"), &mut p.surfaces.hatch, &def.surfaces.hatch, |ui, v| {
                        ui.add(crate::ui_kit::slider(v, 0.0..=1.0));
                    });
                    setting(ui, ic::ARROWS_OUT_LINE_HORIZONTAL, t!("Hatching spacing"), &mut p.surfaces.hatch_size, &def.surfaces.hatch_size, |ui, v| {
                        ui.add(crate::ui_kit::slider(v, 0.3..=4.0).logarithmic(true).prefix("× "));
                    });
                }
                setting(ui, ic::HAND_GRABBING, t!("Handle"), &mut p.cut_handle, &def.cut_handle, |ui, v| {
                    ui.checkbox(v, t!("shown in the view")).on_hover_text(t!("Drag: move the plane; double click: centre it"));
                });
            }
            setting(ui, ic::PIPE, t!("Ducts"), &mut p.cut.clear_ducts, &def.cut.clear_ducts, |ui, v| {
                ui.checkbox(v, t!("transparent, to see the gas flow"));
            });
        });

        group(ui, t!("Materials"), |ui| {
            use render3d::surfaces::{Surface, Surfaces};
            type Get = fn(&mut Surfaces) -> &mut Surface;
            let families: [(&str, &str, &str, Get); 9] = [
                (ic::CUBE, t!("Aluminium castings"), t!("block, cylinder head, plenum"), |s| &mut s.castings),
                (ic::GEAR, t!("Machined aluminium"), t!("pistons, flanges, intercooler"), |s| &mut s.machined),
                (ic::WRENCH, t!("Steel"), t!("crankshaft, rods, valves, screws"), |s| &mut s.steel),
                (ic::HAMMER, t!("Cast iron"), t!("flywheel, bearings, turbine housing"), |s| &mut s.iron),
                (ic::PAINT_ROLLER, t!("Paint"), t!("valve covers"), |s| &mut s.paint),
                (ic::PACKAGE, t!("Plastic"), t!("oil pan, airbox"), |s| &mut s.plastic),
                (ic::PIPE, t!("Intake ducts"), "aluminium", |s| &mut s.intake),
                (ic::PIPE, t!("Exhaust ducts"), t!("steel, before the oxide tints"), |s| &mut s.exhaust),
                (ic::DROP, t!("Oil"), t!("at the bottom of the sump"), |s| &mut s.oil),
            ];
            let mut std = def.surfaces;
            for (icon, label, what, get) in families {
                let d = *get(&mut std);
                setting(ui, icon, label, get(&mut p.surfaces), &d, |ui, v| {
                    colour(ui, &mut v.colour).on_hover_text(what);
                    ui.add(crate::ui_kit::slider(&mut v.roughness, 0.02..=1.0).text(t!("roughness"))).on_hover_text(t!("0: mirror, 1: matt"));
                    let mut metal = v.metallic > 0.5;
                    if ui.checkbox(&mut metal, t!("metal")).changed() {
                        v.metallic = f32::from(metal);
                    }
                });
            }
            setting(ui, ic::GRAINS, t!("Surface finish"), &mut p.surfaces.grain, &def.surfaces.grain, |ui, v| {
                ui.add(crate::ui_kit::slider(v, 0.0..=2.0).prefix("× ")).on_hover_text(t!("Grain, honing scratches and machining marks (real look)"));
            });
            let (g, d) = (&mut p.surfaces.glass, &def.surfaces.glass);
            setting(ui, ic::DROP_HALF, t!("Glass opacity"), &mut g.opacity, &d.opacity, |ui, v| {
                ui.add(crate::ui_kit::slider(v, 0.0..=0.8)).on_hover_text(t!("Transparent ducts and X-ray housings, fast view"));
            });
            setting(ui, ic::CIRCLE_DASHED, t!("Glass rim"), &mut g.rim, &d.rim, |ui, v| {
                ui.add(crate::ui_kit::slider(v, 0.0..=1.0)).on_hover_text(t!("Brightness of the edges seen at an angle, fast view"));
            });
            setting(ui, ic::DIAMOND, t!("Refractive index"), &mut g.ior, &d.ior, |ui, v| {
                ui.add(crate::ui_kit::slider(v, 1.0..=2.4)).on_hover_text(t!("Ray-traced views. 1.0: no deviation; 1.5: glass; 2.4: diamond"));
            });
            setting(ui, ic::EYEDROPPER, t!("Glass tint"), &mut g.tint, &d.tint, |ui, v| {
                colour(ui, v).on_hover_text(t!("Light transmitted by each wall, ray-traced views"));
            });
        });

        group(ui, t!("Gas"), |ui| {
            let (m, d) = (&mut p.medium, &def.medium);
            if p.look == Look::Data {
                ui.label(RichText::new(t!("No effect with the “Data” look.")).color(muted()));
            }
            row_with(ui, Some(ic::WIND), t!("Shown"), |ui| {
                ui.checkbox(&mut m.combustion, "combustion");
                ui.checkbox(&mut m.exhaust, t!("exhaust"));
            });
            setting(ui, ic::FLAME, t!("Flame brightness"), &mut m.flame, &d.flame, |ui, v| {
                ui.add(crate::ui_kit::slider(v, 0.0..=5.0)).on_hover_text(t!("Blue glow of the flame front (illustrative)"));
            });
            setting(ui, ic::WAVES, t!("Wrinkling"), &mut m.wrinkle, &d.wrinkle, |ui, v| {
                ui.add(crate::ui_kit::slider(v, 0.0..=3.0)).on_hover_text(t!("Relief of the front around the simulated flame radius (illustrative; 0: exact sphere)"));
            });
            setting(ui, ic::SUN, t!("Soot emissivity"), &mut m.soot, &d.soot, |ui, v| {
                ui.add(crate::ui_kit::slider(v, 0.0..=0.2).logarithmic(true).smallest_positive(1e-4).suffix(" /m")).on_hover_text(t!("Black-body share of the burned gas, per metre crossed, at its simulated temperature. The value is illustrative."));
            });
            setting(ui, ic::STACK, t!("Computation steps"), &mut m.steps, &d.steps, |ui, v| {
                ui.add(crate::ui_kit::slider(v, 8..=96).suffix(t!(" steps")));
            });
        });

        group(ui, t!("Shapes"), |ui| {
            setting(ui, ic::EYE, t!("Visible parts"), &mut p.visible, &def.visible, |ui, v| {
                ui.checkbox(&mut v.housings, t!("housings"));
                ui.add_enabled(v.housings, egui::Checkbox::new(&mut v.timing_cover, t!("timing cover")));
                ui.checkbox(&mut v.valve_gear, t!("valve gear"));
                ui.checkbox(&mut v.crank, t!("crank train"));
                ui.checkbox(&mut v.ducts, t!("ducts"));
                ui.checkbox(&mut v.turbo, "turbo");
                ui.checkbox(&mut v.details, t!("screws"));
                ui.checkbox(&mut v.oil, t!("oil"));
            });
            setting(ui, ic::POLYGON, t!("Mesh fineness"), &mut p.detail, &def.detail, |ui, v| {
                // Rebuilt when the slider is released, not at every step of the drag.
                let id = ui.scope_id().with("detail drag");
                let mut x = ui.data(|d| d.get_temp::<f32>(id)).unwrap_or(*v);
                let r = ui.add(crate::ui_kit::slider(&mut x, 0.4..=2.0).step_by(0.1)).on_hover_text(t!("Mesh of the ducts and volumes; the simulation is not affected"));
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

        group(ui, t!("Camera"), |ui| {
            setting(ui, ic::CAMERA, t!("Focal length"), &mut p.focal_mm, &def.focal_mm, |ui, v| {
                ui.add(crate::ui_kit::slider(v, 14.0..=200.0).logarithmic(true).suffix(" mm"));
                if ui.button(tf!("{} Frame", ic::FRAME_CORNERS)).clicked() {
                    reframe = true;
                }
            });
            setting(ui, ic::APERTURE, t!("Aperture"), &mut p.f_number, &def.f_number, |ui, v| {
                let mut dof = *v > 0.0;
                if ui.checkbox(&mut dof, t!("depth of field")).changed() {
                    *v = if dof { 4.0 } else { 0.0 };
                }
                if dof {
                    ui.add(crate::ui_kit::slider(v, 1.4..=22.0).logarithmic(true).prefix("f/")).on_hover_text(t!("Pupil of diameter f/N, focused on the centre of the orbit (photorealistic rendering)"));
                }
            });
        });

        // Photorealistic images are made in the rendering workspace only.
        let studio = self.workspace == crate::layout::Workspace::Cinema;
        group(ui, t!("Renderer"), |ui| {
            setting(ui, ic::SPARKLE, t!("Rendering"), &mut p.renderer, &def.renderer, |ui, v| {
                ui.selectable_value(v, Renderer::Fast, t!("Fast")).on_hover_text(t!("Rasterisation, about 1 ms per image"));
                let ok = live_missing.is_none();
                let r = ui.add_enabled_ui(ok, |ui| ui.selectable_value(v, Renderer::Realtime, if apple { t!("Real time") } else { t!("RTX real time") })).inner;
                r.on_hover_text(if apple { t!("Rays traced at every image, denoised and upscaled by Apple MetalFX") } else { t!("Rays traced at every image, denoised and upscaled by NVIDIA DLSS Ray Reconstruction") }).on_disabled_hover_text(live_missing.clone().unwrap_or_default());
                if studio {
                    ui.selectable_value(v, Renderer::Photo, t!("Photorealistic")).on_hover_text(t!("Reference, without AI: the image refines as long as nothing moves"));
                }
            });
            if let Some(e) = &live_missing {
                ui.small(RichText::new(if apple { tf!("Real time: {e}.") } else { tf!("RTX real time: {e}.") }).color(muted()));
            }
            if let Some((_, true)) = &card {
                setting(ui, ic::CPU, t!("RT cores"), &mut p.rt_cores, &def.rt_cores, |ui, v| {
                    ui.checkbox(v, if apple { t!("rays traced by the hardware (otherwise by an equivalent, slower computation)") } else { t!("rays traced by the RTX hardware (otherwise by an equivalent, slower computation)") });
                });
            }
        });

        if live_missing.is_none() {
            group(ui, if apple { "Apple MetalFX" } else { "NVIDIA DLSS" }, |ui| {
                setting(ui, ic::ARROWS_OUT_SIMPLE, t!("Traced resolution"), &mut p.dlss, &def.dlss, |ui, v| {
                    // Those the device can do; a finer one stands for a choice out of its reach.
                    let now = able.map_or(*v, |a| v.within(a));
                    for q in ReconstructionQuality::ALL.into_iter().filter(|q| able.is_none_or(|a| q.within(a) == *q)) {
                        if ui.selectable_label(now == q, q.label()).clicked() {
                            *v = q;
                        }
                    }
                });
                setting(ui, ic::IMAGES, t!("Samples"), &mut p.rt_samples, &def.rt_samples, |ui, v| {
                    ui.add(crate::ui_kit::slider(v, 1..=8).suffix(t!(" /traced pixel")));
                });
                setting(ui, ic::ARROWS_OUT, t!("Bounces"), &mut p.rt_bounces, &def.rt_bounces, |ui, v| {
                    ui.add(crate::ui_kit::slider(v, 1..=12));
                });
                // Nothing rather than zero where the card does not measure.
                if let Some(Ok((s, t))) = &live_info
                    && *t != Default::default()
                {
                    let parts = if apple { tf!("rays {:.1} ms at {} × {}, MetalFX {:.1} ms", t.trace, s[0], s[1], t.reconstruct) } else { tf!("rays {:.1} ms at {} × {}, DLSS {:.1} ms", t.trace, s[0], s[1], t.reconstruct) };
                    row(ui, Some(ic::TIMER), t!("Graphics card time"), &format!("{:.1} ms", t.trace + t.reconstruct), Some(&parts));
                }
                if !apple {
                    ui.small(RichText::new(t!("NVIDIA, GeForce RTX and DLSS are trademarks of NVIDIA Corporation.")).color(muted()));
                }
                ui.small(RichText::new(t!("At real speed the moving parts make more than one turn per image: they stay blurrier than in slow motion.")).color(muted()));
            });
        }

        if studio {
            group(ui, t!("Photorealistic rendering"), |ui| {
                row_with(ui, Some(ic::SNOWFLAKE), t!("Moment"), |ui| {
                    ui.checkbox(&mut p.freeze, t!("freeze: the pose stops and the image refines"));
                });
                setting(ui, ic::IMAGES, t!("Samples"), &mut p.max_spp, &def.max_spp, |ui, v| {
                    ui.add(crate::ui_kit::slider(v, 16..=16384).logarithmic(true).suffix(" /pixel"));
                });
                setting(ui, ic::ARROWS_OUT, t!("Bounces"), &mut p.bounces, &def.bounces, |ui, v| {
                    ui.add(crate::ui_kit::slider(v, 1..=16));
                });
                row_with(ui, Some(ic::FLOPPY_DISK), t!("Image"), |ui| {
                    if ui.button(tf!("{} Save as PNG…", ic::DOWNLOAD_SIMPLE)).clicked() {
                        save_png = rfd::FileDialog::new().add_filter("PNG", &["png"]).set_file_name("pistonforge.png").save_file();
                    }
                });
            });
        }
        group(ui, t!("Diagnostics"), |ui| match &card {
            Some((name, rt)) => {
                row(ui, Some(ic::GRAPHICS_CARD), t!("Graphics card"), name, None);
                row(ui, Some(ic::CPU), t!("Hardware ray tracing"), if *rt { t!("available") } else { t!("unavailable") }, (!rt).then_some(t!("the path tracer uses a software computation")));
                row(ui, Some(ic::MAGIC_WAND), if apple { "Apple MetalFX" } else { "DLSS Ray Reconstruction" }, if live_missing.is_none() { t!("available") } else { t!("unavailable") }, live_missing.as_deref());
            }
            None => {
                ui.label(RichText::new(t!("Open the 3D view to see the state of the graphics card.")).color(muted()));
            }
        });
        if ui.button(tf!("{}  Reset everything", ic::ARROW_COUNTER_CLOCKWISE)).clicked() {
            *p = View3dPrefs { recent_hdri: std::mem::take(&mut p.recent_hdri), ..def };
        }
        ui.small(RichText::new(t!("These settings only change the picture, never the simulation. Speeds, temperatures, compositions, flame radius, lengths, diameters and volumes come from the simulation; bends, screws, tints, opacities and visible turbulence are illustrative.")).color(muted()));

        if let (Some(path), Some(v)) = (save_png, &mut self.view3d) {
            v.export_png(&path, &self.prefs.view3d);
        }
        if let Some(m) = self.view3d.as_ref().and_then(|v| v.export_msg.clone()) {
            ui.colored_label(muted(), m);
        }
        if let Some((n, t)) = self.view3d.as_ref().and_then(|v| v.progress) {
            ui.colored_label(muted(), tf!("{n} / {t} samples per pixel"));
        }
        if frame_lights && let Some(v) = &mut self.view3d {
            // From outside: the camera of the film stays where it is.
            if studio {
                v.look_from(crate::view3d::Eye::Free, &self.prefs.view3d);
            }
            v.frame_lights(&self.prefs.view3d.lights);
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
