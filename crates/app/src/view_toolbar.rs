//! The toolbar of the engine view: every tool in one place, at the bottom, in named groups.

use render3d::reconstruct::{METHOD, Method};
use sim_core::t;
use eframe::egui;
use egui_phosphor::regular as ic;
use render3d::scene::{CutSide, Look, Section};

use crate::App;
use crate::layout::Workspace;
use crate::panes::ViewKind;
use crate::theme::{muted, strong, text};
use crate::ui_kit::{icon_button, text_button};
use crate::view2d::ColorBy;
use crate::view3d::Renderer;

const BUTTON_W: f32 = 38.0;
const GAP: f32 = 2.0;
/// Horizontal margin inside the frame of a group.
const MARGIN: i8 = 5;

/// A family of tools.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Group {
    View,
    Section,
    Display,
    Colours,
    Renderer,
    Studio,
    Cylinder,
}

impl Group {
    fn title(self) -> &'static str {
        match self {
            Group::View => t!("View"),
            Group::Section => t!("Section"),
            Group::Display => t!("Display"),
            Group::Colours => t!("Colours"),
            Group::Renderer => t!("Renderer"),
            Group::Studio => t!("Studio"),
            Group::Cylinder => t!("Cylinder"),
        }
    }
}

impl App {
    /// Draws the toolbar: whole groups, on as many centred rows as the width asks for.
    pub(crate) fn view_toolbar(&mut self, ui: &mut egui::Ui) {
        let in_3d = self.view_kind == ViewKind::Scene3d;
        let cylinders = self.telemetry.as_ref().map_or(0, |t| t.snapshot.cylinders.len());
        let mut groups = vec![Group::View];
        if in_3d {
            groups.extend([Group::Section, Group::Display, Group::Colours, Group::Renderer, Group::Studio]);
        } else if !matches!(self.view_kind, ViewKind::Head | ViewKind::Wheel) {
            groups.push(Group::Colours);
        }
        if self.view_kind == ViewKind::All && cylinders > 1 {
            groups.push(Group::Cylinder);
        }

        let buttons = |n: usize| n as f32 * BUTTON_W + n.saturating_sub(1) as f32 * GAP;
        let word = |ui: &egui::Ui, s: &str, size: f32| ui.painter().layout_no_wrap(s.into(), strong(size), egui::Color32::PLACEHOLDER).size().x;
        let widths: Vec<(Group, f32)> = groups
            .into_iter()
            .map(|g| {
                let content = match g {
                    Group::View | Group::Colours if g == Group::View => buttons(6),
                    Group::Colours => buttons(4),
                    Group::Section => buttons(6 + usize::from(self.prefs.view3d.section.is_cut())),
                    // Two words, then five icons.
                    Group::Display => word(ui, t!("Real"), 13.5) + word(ui, t!("Data"), 13.5) + 40.0 + 2.0 * GAP + buttons(5),
                    Group::Renderer => buttons(if self.workspace == Workspace::Cinema { 3 } else { 2 }),
                    // A word, then the way back and the handles of the lights.
                    Group::Studio => word(ui, t!("Magic button"), 13.5) + 30.0 + (GAP + BUTTON_W) * (usize::from(self.magic_undo.is_some()) + usize::from(self.workspace == Workspace::Cinema && !self.prefs.view3d.lights.is_empty())) as f32,
                    Group::Cylinder => buttons(cylinders),
                    Group::View => unreachable!(),
                };
                (g, content.max(word(ui, g.title(), 11.0)) + 2.0 * f32::from(MARGIN))
            })
            .collect();

        let room = ui.available_width();
        let mut rows: Vec<(Vec<(Group, f32)>, f32)> = Vec::new();
        for (g, w) in widths {
            match rows.last_mut() {
                Some((row, total)) if *total + 6.0 + w <= room => {
                    row.push((g, w));
                    *total += 6.0 + w;
                }
                _ => rows.push((vec![(g, w)], w)),
            }
        }

        let before = self.prefs.view3d.clone();
        ui.add_space(4.0);
        for (row, total) in rows {
            ui.horizontal(|ui| {
                ui.spacing_mut().item_spacing.x = 6.0;
                ui.add_space(((room - total) / 2.0).max(0.0));
                for (g, w) in row {
                    egui::Frame::new().inner_margin(egui::Margin::symmetric(MARGIN, 3)).show(ui, |ui| {
                        ui.vertical(|ui| {
                            ui.set_width(w - 2.0 * f32::from(MARGIN));
                            ui.spacing_mut().item_spacing = egui::vec2(GAP, 1.0);
                            ui.label(crate::theme::kicker(g.title(), 9.5, muted()));
                            // A group wider than the card (many cylinders) folds inside itself.
                            ui.horizontal_wrapped(|ui| self.tool_group(ui, g));
                        });
                    });
                }
            });
        }
        if self.prefs.view3d != before {
            let _ = self.prefs.save();
        }
    }

    fn tool_group(&mut self, ui: &mut egui::Ui, group: Group) {
        match group {
            Group::View => self.view_tools(ui),
            Group::Section => self.section_tools(ui),
            Group::Display => self.display_tools(ui),
            Group::Colours => self.colour_tools(ui),
            Group::Renderer => self.renderer_tools(ui),
            Group::Studio => self.studio_tools(ui),
            Group::Cylinder => self.cylinder_tools(ui),
        }
    }

    fn view_tools(&mut self, ui: &mut egui::Ui) {
        for (k, icon, tip) in [
            (ViewKind::Cross, "2D", t!("2D view: section of the cylinder")),
            (ViewKind::Scene3d, "3D", t!("3D view (drag: orbit, right click: pan, wheel: zoom, double click: frame)")),
            (ViewKind::Head, ic::CIRCLES_FOUR, t!("Cylinder head from above (valves, plugs, flame fronts)")),
            (ViewKind::Wheel, ic::CLOCK_CLOCKWISE, t!("Valve timing diagram")),
            (ViewKind::Ducts, ic::PIPE, t!("Ducts and pressure waves")),
            (ViewKind::All, ic::SQUARES_FOUR, t!("All views")),
        ] {
            if icon_button(ui, icon, tip, self.view_kind == k).clicked() {
                self.view_kind = k;
            }
        }
    }

    fn section_tools(&mut self, ui: &mut egui::Ui) {
        let p = &mut self.prefs.view3d;
        for (sec, icon, tip) in [
            (Section::Closed, ic::CUBE, t!("Closed engine")),
            (Section::Longitudinal, ic::SCISSORS, t!("Longitudinal section (removes the side facing the camera when clicked)")),
            (Section::Transverse, ic::SQUARE_HALF, t!("Transverse section through the followed cylinder")),
            (Section::Horizontal, ic::SQUARE_HALF_BOTTOM, t!("Horizontal section below the head joint")),
            (Section::Free, ic::ANGLE, t!("Free section (angles in Settings, 3D rendering; drag the orange handle to move it)")),
            (Section::XRay, ic::CUBE_TRANSPARENT, t!("Transparent housings (X-ray)")),
        ] {
            if icon_button(ui, icon, tip, p.section == sec).clicked() {
                p.section = sec;
                if let (Some(v), true) = (&self.view3d, sec.is_cut() && p.cut.removed != CutSide::Camera) {
                    p.cut.removed = v.facing_side(sec, &p.cut);
                }
            }
        }
        if p.section.is_cut() && icon_button(ui, ic::SWAP, t!("Remove the other side of the section plane"), false).clicked()
            && let Some(v) = &self.view3d
        {
            p.cut.removed = v.opposite_side(&p.cut);
        }
    }

    fn display_tools(&mut self, ui: &mut egui::Ui) {
        let p = &mut self.prefs.view3d;
        for (look, label, tip) in [
            (Look::Real, t!("Real"), t!("What a camera would see: bare materials, hot parts glowing, blue flame and fuel droplets. Air and burned gas are invisible, unless the particles are lit beads.")),
            (Look::Data, t!("Data"), t!("False colours of the simulated values, with their scale")),
        ] {
            if text_button(ui, label, tip, p.look == look).clicked() {
                p.look = look;
            }
        }
        if icon_button(ui, ic::SUN, t!("Incandescence of hot walls (black body at the simulated temperature)"), p.glow).clicked() {
            p.glow = !p.glow;
        }
        if icon_button(ui, ic::MOON, t!("Low light: a dim room, where the glow of hot parts shows. Exhaust valves and pipes redden at full load; pistons stay too cold to glow."), p.dim).clicked() {
            p.dim = !p.dim;
            // The dim room is there to see the glow.
            p.glow |= p.dim;
        }
        if icon_button(ui, ic::DOTS_NINE, t!("Particles carried by the simulated flow"), p.particles.on).clicked() {
            p.particles.on = !p.particles.on;
        }
        let mut all = false;
        if p.particles.on {
            let real = p.look == Look::Real;
            ui.menu_button(ic::CARET_DOWN, |ui| {
                ui.set_width(380.0);
                crate::render3d_settings::particle_look(ui, &mut p.particles, real);
                all = ui.button(t!("All the settings of the particles")).clicked();
            }).response.on_hover_text(t!("Number and colours of the particles"));
        }
        if icon_button(ui, ic::PIPE, t!("Transparent ducts: the gas shows inside"), p.cut.clear_ducts).clicked() {
            p.cut.clear_ducts = !p.cut.clear_ducts;
        }
        if icon_button(ui, ic::SNOWFLAKE, t!("Freeze the moment: the pose stops while the engine runs"), p.freeze).clicked() {
            p.freeze = !p.freeze;
        }
        if all {
            self.workspace = Workspace::Preferences;
            self.pref_page = crate::settings::PrefPage::Particles;
        }
    }

    /// Asking for a colour in the real look switches to the data colours.
    fn colour_tools(&mut self, ui: &mut egui::Ui) {
        let in_3d = self.view_kind == ViewKind::Scene3d;
        let real = in_3d && self.prefs.view3d.look == Look::Real;
        let mut to_data = false;
        for (cb, icon, tip) in [
            (ColorBy::Temperature, ic::THERMOMETER, t!("Gas coloured by temperature")),
            (ColorBy::Pressure, ic::GAUGE, t!("Gas coloured by pressure")),
            (ColorBy::Composition, ic::FLASK, t!("Gas coloured by composition")),
        ] {
            if icon_button(ui, icon, tip, !real && self.view.color_by == cb).clicked() {
                self.view.color_by = cb;
                to_data = true;
                // A colour asked for in 3D shows, even if the gas was switched off.
                self.prefs.view3d.gas |= in_3d;
            }
        }
        if icon_button(ui, ic::FIRE, t!("Temperature of the parts, in false colours"), !real && self.view.wall_temperatures).clicked() {
            self.view.wall_temperatures = real || !self.view.wall_temperatures;
            to_data = true;
        }
        if to_data && real {
            self.prefs.view3d.look = Look::Data;
        }
    }

    fn renderer_tools(&mut self, ui: &mut egui::Ui) {
        let studio = self.workspace == Workspace::Cinema;
        let p = &mut self.prefs.view3d;
        // Outside the rendering workspace, the photorealistic choice made there shows as real time.
        let shown = crate::view3d::effective_renderer(p.renderer, p.freeze, studio);
        for (r, icon, tip) in [
            (Renderer::Fast, ic::LIGHTNING, t!("Fast view")),
            (Renderer::Realtime, ic::FILM_STRIP, if METHOD == Method::MetalFx { t!("Real time: rays traced at every image, reconstructed by MetalFX") } else { t!("RTX real time: rays traced at every image, reconstructed by DLSS") }),
            (Renderer::Photo, ic::SPARKLE, t!("Photorealistic: the image refines as long as nothing moves (freeze the moment)")),
        ] {
            let selected = if studio { p.renderer == r } else { shown == r };
            if (studio || r != Renderer::Photo) && icon_button(ui, icon, tip, selected).clicked() {
                p.renderer = r;
            }
        }
    }

    fn studio_tools(&mut self, ui: &mut egui::Ui) {
        let studio = self.workspace == Workspace::Cinema;
        let p = &mut self.prefs.view3d;
        if text_button(ui, t!("Magic button"), t!("The look of the films on the web site: black background, a section across the engine, lit particles, and real lights, warm and cold, that you can move and change. Undone in one click."), false).clicked() {
            self.magic_undo = Some(Box::new(p.clone()));
            p.magic();
        }
        if self.magic_undo.is_some() && icon_button(ui, ic::ARROW_COUNTER_CLOCKWISE, t!("Undo the Magic button: the light, colours and section from before"), false).clicked()
            && let Some(old) = self.magic_undo.take()
        {
            p.undo_magic(&old);
        }
        if studio && !p.lights.is_empty() && icon_button(ui, ic::LIGHTBULB, t!("Handles of the lights (settings: 3D lights)"), p.light_handles).clicked() {
            p.light_handles = !p.light_handles;
        }
    }

    fn cylinder_tools(&mut self, ui: &mut egui::Ui) {
        let Some((n, shown)) = self.telemetry.as_ref().map(|t| (t.snapshot.cylinders.len(), t.snapshot.focus)) else { return };
        let mut focus = None;
        for c in 0..n {
            let (r, resp) = ui.allocate_exact_size(egui::vec2(BUTTON_W, 32.0), egui::Sense::click());
            let selected = shown == c;
            if selected || resp.hovered() {
                ui.painter().circle_filled(r.center(), 15.0, if selected { text() } else { crate::theme::raised() });
            }
            ui.painter().text(r.center(), egui::Align2::CENTER_CENTER, c + 1, strong(13.5), if selected { crate::theme::bg() } else { crate::theme::soft() });
            if resp.on_hover_text(t!("Section, head and cycle curves of this cylinder")).clicked() {
                focus = Some(c);
            }
        }
        self.set_focus(focus);
    }
}
