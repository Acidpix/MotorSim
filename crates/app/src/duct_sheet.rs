//! Editing on the drawing of the ducts: elements are picked, and a small panel says what can be done with them.

use eframe::egui::{self, Color32, Rect, Stroke, pos2, vec2};
use egui_phosphor::regular as ic;
use sim_core::engine::config::EngineConfig;
use sim_core::engine::ducts::edit::{Ending, Joint};
use sim_core::engine::ducts::{DuctLink, DuctSystem, PerforateTarget, PortRef};
use sim_core::flow::face::End;
use sim_core::fuel::FuelSystemKind;
use sim_core::params::{self, ParamSpec};
use sim_core::{t, tf};

use crate::blueprint::{SheetAction, hot_ink};
use crate::duct_edit::{At, DuctCommand};

/// An element drawn on the sheet, by names so that it survives the edits.
#[derive(Debug, Clone, PartialEq)]
pub(crate) enum Picked {
    Pipe(String),
    Volume(String),
    /// What joins a pipe end to another.
    Joint(At),
    /// Mouth or plug.
    End(At),
}

/// Where the elements were drawn this frame.
pub(crate) type Places = Vec<(Picked, Rect)>;

fn selection() -> egui::Id {
    egui::Id::unique("duct_selection")
}

fn all_id() -> egui::Id {
    egui::Id::unique("duct_all_cylinders")
}

/// Opens the panel of the element named `name` (a pipe, or `pipe:left` for what is at one of its ends), for the
/// screenshots.
pub(crate) fn select(ctx: &egui::Context, name: &str) {
    let what = match name.split_once(':') {
        Some((pipe, end)) => Picked::Joint((pipe.into(), if end == "left" { End::Left } else { End::Right })),
        None => Picked::Pipe(name.into()),
    };
    ctx.data_mut(|d| d.insert_temp(selection(), what));
}

/// Settings given by the panel of their element only: printed on the drawing they would bury it.
pub(crate) fn in_panel(id: &str) -> bool {
    id.ends_with(".diameter_left") || id.ends_with(".diameter_right") || id.starts_with("throttle.") || id.starts_with("filter.")
}

/// Makes the elements clickable. Called before the values and handles, which take precedence.
pub(crate) fn pick(ui: &mut egui::Ui, painter: &egui::Painter, places: &Places) {
    #[cfg(test)]
    ui.data_mut(|d| d.insert_temp(egui::Id::unique("duct_places"), places.clone()));
    let selected: Option<Picked> = ui.data(|d| d.get_temp(selection()));
    for (k, (what, r)) in places.iter().enumerate() {
        let resp = ui.interact(*r, egui::Id::unique(("duct_element", k)), egui::Sense::click()).on_hover_cursor(egui::CursorIcon::PointingHand);
        if resp.clicked() {
            ui.data_mut(|d| d.insert_temp(selection(), what.clone()));
        }
        if resp.hovered() || selected.as_ref() == Some(what) {
            painter.rect_stroke(r.expand(2.0), 4.0, Stroke::new(1.5_f32, hot_ink()), egui::StrokeKind::Outside);
        }
    }
}

fn port(d: &DuctSystem, at: &At) -> Option<PortRef> {
    Some(PortRef { pipe: d.pipes.iter().position(|p| p.name == at.0)?, end: at.1 })
}

fn end_name(end: End) -> &'static str {
    if end == End::Left { t!("left") } else { t!("right") }
}

/// Why the network does not take a command, when that is quick to tell.
fn refusal(cfg: &EngineConfig, cmd: &DuctCommand, all: bool) -> Option<String> {
    cmd.is_cheap().then(|| crate::duct_edit::apply(&mut cfg.clone(), cmd, all).err()).flatten()
}

/// A button of the toolbar: greyed with its reason when the network does not accept the command.
fn command(ui: &mut egui::Ui, cfg: &EngineConfig, out: &mut Option<DuctCommand>, all: bool, label: &str, cmd: DuctCommand) {
    let refusal = refusal(cfg, &cmd, all);
    let button = ui.add_enabled(refusal.is_none(), egui::Button::new(label));
    let button = match &refusal {
        Some(why) => button.on_disabled_hover_text(why),
        None => button,
    };
    if button.clicked() {
        *out = Some(cmd);
    }
}

/// An entry of a panel or a menu: the same command, as a whole row.
fn entry(ui: &mut egui::Ui, cfg: &EngineConfig, out: &mut Option<DuctCommand>, all: bool, icon: &str, label: &str, cmd: DuctCommand) {
    let removes = matches!(cmd, DuctCommand::RemoveTube(_) | DuctCommand::RemoveTurbos | DuctCommand::RemoveSilencer(_, true));
    let refusal = refusal(cfg, &cmd, all);
    if crate::ui_kit::action(ui, icon, label, removes, refusal.as_deref()).clicked() {
        *out = Some(cmd);
    }
}

/// An entry that shows or hides further entries under it.
fn unfolding(ui: &mut egui::Ui, key: &str, icon: &str, label: &str, add: impl FnOnce(&mut egui::Ui)) {
    let id = egui::Id::unique(("duct_unfolded", key));
    let mut open: bool = ui.data(|d| d.get_temp(id)).unwrap_or(false);
    let row = crate::ui_kit::action(ui, icon, label, false, None);
    let caret = if open { ic::CARET_DOWN } else { ic::CARET_RIGHT };
    ui.painter().text(pos2(row.rect.max.x - 12.0, row.rect.center().y), egui::Align2::CENTER_CENTER, caret, crate::theme::font(12.0), crate::theme::muted());
    if row.clicked() {
        open = !open;
        ui.data_mut(|d| d.insert_temp(id, open));
    }
    if open {
        ui.indent(id, add);
    }
}

/// A part of the panel, with its title.
fn part(ui: &mut egui::Ui, title: &str) {
    ui.add_space(10.0);
    crate::ui_kit::section(ui, title);
}

/// Settings of the element, the same values as on the drawing.
fn settings(ui: &mut egui::Ui, cfg: &EngineConfig, ids: &[String], out: &mut Option<SheetAction>) {
    let specs: Vec<ParamSpec> = params::registry(cfg);
    for id in ids {
        let Some(s) = specs.iter().find(|s| s.id == *id) else { continue };
        let Some(si) = params::get(cfg, id) else { continue };
        let label = s.label.rsplit_once(t!(": ")).map_or(s.label.as_str(), |x| x.1);
        if let (Some(v), _) = crate::settings::value_row(ui, s, si, label, &s.tooltip) {
            *out = Some(SheetAction::Set { values: vec![(id.clone(), v)], base: None });
        }
    }
}

const JOINTS: [Joint; 5] = [Joint::Plain, Joint::Throttle, Joint::Filter, Joint::Restriction, Joint::Chamber];

fn joint_name(j: Joint) -> &'static str {
    match j {
        Joint::Plain => t!("Plain joint"),
        Joint::Throttle => t!("Throttle"),
        Joint::Filter => t!("Air filter"),
        Joint::Restriction => t!("Restriction"),
        Joint::Chamber => t!("Chamber"),
    }
}

const PANEL_WIDTH: f32 = 330.0;

/// What kind of element is picked, and its name.
fn heading(d: &DuctSystem, what: &Picked) -> (&'static str, String) {
    match what {
        Picked::Pipe(n) => (t!("Pipe"), n.clone()),
        Picked::Volume(n) => (t!("Chamber"), n.clone()),
        Picked::Joint(at) => (port(d, at).and_then(|p| d.joint_at(p)).map_or(t!("Connection"), |j| joint_name(j.0)), at.0.clone()),
        Picked::End(at) => (t!("Pipe end"), tf!("{} end of {}", end_name(at.1), at.0)),
    }
}

/// Panel of the selected element, at its side.
pub(crate) fn panel(ui: &mut egui::Ui, cfg: &EngineConfig, sheet: Rect, places: &Places) -> Option<SheetAction> {
    let what: Picked = ui.data(|d| d.get_temp(selection()))?;
    let d = cfg.ducts.as_ref()?;
    let Some(anchor) = places.iter().find(|p| p.0 == what).map(|p| p.1) else {
        ui.data_mut(|d| d.remove::<Picked>(selection()));
        return None;
    };
    let many = cfg.cylinders.len() > 1;
    let mut all: bool = ui.data(|d| d.get_temp(all_id())).unwrap_or(true);
    let mut out = None;
    let mut cmd = None;
    let mut close = ui.input(|i| i.key_pressed(egui::Key::Escape));
    let outer = PANEL_WIDTH + 36.0;
    let x = if anchor.max.x + outer + 14.0 < sheet.max.x { anchor.max.x + 12.0 } else { (anchor.min.x - outer - 12.0).max(sheet.min.x + 4.0) };
    let id = egui::Id::unique("duct_panel");
    let height = ui.ctx().memory(|m| m.area_rect(id)).map_or(360.0, |r| r.height());
    let top = sheet.min.y + 44.0;
    let y = (anchor.min.y - 20.0).clamp(top, (sheet.max.y - height - 8.0).max(top));
    egui::Area::new(id).order(egui::Order::Foreground).fixed_pos(pos2(x, y)).show(ui.ctx(), |ui| {
        egui::Frame::popup(ui.style()).inner_margin(egui::Margin::same(16)).corner_radius(crate::theme::BOX_RADIUS).show(ui, |ui| {
            ui.set_width(PANEL_WIDTH);
            let (kind, name) = heading(d, &what);
            ui.horizontal(|ui| {
                ui.vertical(|ui| {
                    ui.set_width(PANEL_WIDTH - 40.0);
                    ui.spacing_mut().item_spacing.y = 2.0;
                    ui.label(crate::theme::kicker(kind, 11.0, crate::theme::muted()));
                    ui.label(egui::RichText::new(name).font(crate::theme::strong(17.0)));
                });
                ui.with_layout(egui::Layout::right_to_left(egui::Align::TOP), |ui| close |= crate::ui_kit::icon_button(ui, ic::X, t!("Close"), false).clicked());
            });
            if many {
                ui.add_space(6.0);
                ui.checkbox(&mut all, t!("All cylinders"));
            }
            let all = all && many;
            // Both bounds: inside a floating area the list would otherwise keep the height of its first frame.
            let room = (sheet.height() - 170.0).max(160.0);
            egui::ScrollArea::vertical().max_height(room).min_scrolled_height(room).auto_shrink([false, true]).show(ui, |ui| {
                ui.spacing_mut().item_spacing.y = 4.0;
                match &what {
                    Picked::Pipe(name) => pipe_panel(ui, cfg, d, name, all, &mut cmd, &mut out),
                    Picked::Volume(name) => volume_panel(ui, cfg, d, name, all, &mut cmd, &mut out),
                    Picked::Joint(at) => joint_panel(ui, cfg, d, at, all, &mut cmd, &mut out),
                    Picked::End(at) => {
                        part(ui, t!("This end"));
                        entry(ui, cfg, &mut cmd, all, ic::WIND, t!("Open (inlet or outlet)"), DuctCommand::Ending(at.clone(), Ending::Mouth));
                        entry(ui, cfg, &mut cmd, all, ic::PROHIBIT, t!("Plugged"), DuctCommand::Ending(at.clone(), Ending::Plug));
                    }
                }
            });
        });
    });
    ui.data_mut(|d| d.insert_temp(all_id(), all));
    if close {
        ui.data_mut(|d| d.remove::<Picked>(selection()));
    }
    cmd.map(|c| SheetAction::Ducts(c, all && many)).or(out)
}

/// The three ways to lengthen the network at a pipe end.
fn additions(ui: &mut egui::Ui, cfg: &EngineConfig, at: &At, all: bool, cmd: &mut Option<DuctCommand>) {
    entry(ui, cfg, cmd, all, ic::PLUS, t!("Add a tube"), DuctCommand::AddTube(at.clone()));
    entry(ui, cfg, cmd, all, ic::GIT_BRANCH, t!("Branch to an inlet"), DuctCommand::Branch(at.clone(), Ending::Mouth));
    entry(ui, cfg, cmd, all, ic::GIT_COMMIT, t!("Plugged branch"), DuctCommand::Branch(at.clone(), Ending::Plug));
}

fn pipe_panel(ui: &mut egui::Ui, cfg: &EngineConfig, d: &DuctSystem, name: &str, all: bool, cmd: &mut Option<DuctCommand>, out: &mut Option<SheetAction>) {
    let Some(i) = d.pipes.iter().position(|p| p.name == name) else { return };
    let ids = ["length", "diameter_left", "diameter_right"].map(|f| format!("pipe.{name}.{f}"));
    part(ui, t!("Dimensions"));
    settings(ui, cfg, &ids, out);

    // One end at a time: the same entries twice over would hide which is which.
    part(ui, t!("At one end"));
    let side = egui::Id::unique("duct_side");
    let mut end = if ui.data(|d| d.get_temp::<bool>(side)).unwrap_or(false) { End::Right } else { End::Left };
    ui.horizontal(|ui| {
        for e in [End::Left, End::Right] {
            if crate::ui_kit::text_button(ui, &tf!("{} end", end_name(e)), "", end == e).clicked() {
                end = e;
                ui.data_mut(|d| d.insert_temp(side, e == End::Right));
            }
        }
    });
    let at: At = (name.to_string(), end);
    additions(ui, cfg, &at, all, cmd);
    // Every place this end could be moved to: one per joint or volume.
    let here = d.link_of(PortRef { pipe: i, end });
    let targets: Vec<At> = d
        .links
        .iter()
        .enumerate()
        .filter(|(k, l)| Some(*k) != here && matches!(l, DuctLink::Junction { .. } | DuctLink::Volume { .. }))
        .filter_map(|(_, l)| DuctSystem::link_ports(l).first().map(|p| (d.pipes[p.pipe].name.clone(), p.end)))
        .collect();
    unfolding(ui, "connect", ic::PLUGS_CONNECTED, t!("Connect to…"), |ui| {
        for to in targets {
            let label = match d.link_of(port(d, &to).expect("listed pipe")).map(|k| &d.links[k]) {
                Some(DuctLink::Volume { volume, .. }) => tf!("{} ({})", d.volumes[*volume].name, to.0),
                _ => tf!("joint of {}", to.0),
            };
            entry(ui, cfg, cmd, false, ic::ARROW_RIGHT, &label, DuctCommand::Reconnect(at.clone(), to));
        }
    });

    part(ui, t!("The pipe"));
    if let Some(k) = d.perforates.iter().position(|f| f.pipe == i) {
        entry(ui, cfg, cmd, false, ic::SWAP, t!("Replace by a tube"), DuctCommand::RemoveSilencer(k, false));
        entry(ui, cfg, cmd, false, ic::TRASH, t!("Remove the silencer"), DuctCommand::RemoveSilencer(k, true));
    } else if d.silencer_sites().iter().any(|s| s.0 == i) {
        entry(ui, cfg, cmd, false, ic::SPEAKER_SLASH, t!("Convert this pipe"), DuctCommand::Silence(name.to_string()));
        entry(ui, cfg, cmd, false, ic::PLUS, t!("Add a silencer"), DuctCommand::SilencerAfter(name.to_string()));
    }
    entry(ui, cfg, cmd, all, ic::TRASH, t!("Remove the tube"), DuctCommand::RemoveTube(name.to_string()));
}

fn volume_panel(ui: &mut egui::Ui, cfg: &EngineConfig, d: &DuctSystem, name: &str, all: bool, cmd: &mut Option<DuctCommand>, out: &mut Option<SheetAction>) {
    let Some(v) = d.volumes.iter().position(|x| x.name == name) else { return };
    part(ui, t!("Dimensions"));
    settings(ui, cfg, &[format!("volume.{name}.volume")], out);
    let ports: Vec<At> = d.links.iter().filter_map(|l| if let DuctLink::Volume { volume, port, .. } = l { (*volume == v).then(|| (d.pipes[port.pipe].name.clone(), port.end)) } else { None }).collect();
    let shell = d.perforates.iter().any(|f| f.target == PerforateTarget::Volume(v));
    if let Some(at) = ports.first().filter(|_| !shell) {
        part(ui, t!("The chamber"));
        entry(ui, cfg, cmd, all, ic::GIT_BRANCH, t!("Branch to an inlet"), DuctCommand::Branch(at.clone(), Ending::Mouth));
        entry(ui, cfg, cmd, all, ic::TRASH, t!("Remove the chamber"), DuctCommand::Joint(at.clone(), Joint::Plain));
    }
}

fn joint_icon(j: Joint) -> &'static str {
    match j {
        Joint::Plain => ic::MINUS,
        Joint::Throttle => ic::GAUGE,
        Joint::Filter => ic::FUNNEL,
        Joint::Restriction => ic::ARROWS_IN_LINE_VERTICAL,
        Joint::Chamber => ic::SQUARE,
    }
}

fn joint_panel(ui: &mut egui::Ui, cfg: &EngineConfig, d: &DuctSystem, at: &At, all: bool, cmd: &mut Option<DuctCommand>, out: &mut Option<SheetAction>) {
    let Some(p) = port(d, at) else { return };
    match d.link_of(p).map(|k| &d.links[k]) {
        Some(DuctLink::Compressor { .. } | DuctLink::Turbine { .. }) => {
            let ids: Vec<String> = d.turbos.iter().map(|t| format!("turbo.{}.size", t.name)).collect();
            part(ui, t!("Dimensions"));
            settings(ui, cfg, &ids, out);
            part(ui, t!("Turbocharger"));
            entry(ui, cfg, cmd, false, ic::TRASH, t!("Remove the turbocharger"), DuctCommand::RemoveTurbos);
            return;
        }
        Some(DuctLink::Valve { a, .. }) => {
            let name = &d.pipes[a.pipe].name;
            part(ui, t!("Settings"));
            settings(ui, cfg, &[format!("valve.{name}.threshold"), format!("valve.{name}.discharge")], out);
            return;
        }
        _ => {}
    }
    let now = d.joint_at(p).map(|j| j.0);
    if let Some(link) = d.link_of(p).map(|k| &d.links[k]) {
        let ids = match link {
            DuctLink::Throttle { a, .. } => ["bore", "shaft"].map(|f| format!("throttle.{}.{f}", d.pipes[a.pipe].name)).to_vec(),
            DuctLink::Filter { a, .. } => ["area", "loss"].map(|f| format!("filter.{}.{f}", d.pipes[a.pipe].name)).to_vec(),
            DuctLink::Orifice { a, .. } => vec![format!("orifice.{}.diameter", d.pipes[a.pipe].name)],
            _ => Vec::new(),
        };
        if !ids.is_empty() {
            part(ui, t!("Settings"));
            settings(ui, cfg, &ids, out);
        }
    }
    if now == Some(Joint::Throttle) && matches!(cfg.fuel_system.kind, FuelSystemKind::Carburettor(_)) && crate::ui_kit::action(ui, ic::TRASH, t!("Remove the carburettors"), true, None).clicked() {
        *out = Some(SheetAction::Set { values: vec![("fuel_system.type".into(), 0.0)], base: None });
    }
    if let Some(now) = now {
        part(ui, t!("Replace by"));
        for j in JOINTS.into_iter().filter(|j| *j != now) {
            entry(ui, cfg, cmd, all, joint_icon(j), joint_name(j), DuctCommand::Joint(at.clone(), j));
        }
    }
    part(ui, t!("Add here"));
    additions(ui, cfg, at, all, cmd);
}

/// Commands on the whole intake, in a row at the top of the sheet. Without ducts, the button that makes them.
pub(crate) fn toolbar(ui: &mut egui::Ui, cfg: &EngineConfig, sheet: Rect) -> Option<SheetAction> {
    let mut cmd = None;
    let place = if cfg.ducts.is_some() {
        Rect::from_min_size(sheet.min + vec2(14.0, 12.0), vec2(sheet.width() - 134.0, 24.0))
    } else {
        Rect::from_center_size(sheet.center() + vec2(0.0, 36.0), vec2(320.0, 28.0))
    };
    let mut wizard = false;
    ui.scope_builder(egui::UiBuilder::new().max_rect(place), |ui| {
        ui.horizontal_wrapped(|ui| {
            wizard = ui.button(t!("Assistant…")).on_hover_text(t!("Makes a whole duct plan in a few steps. Nothing changes before the last one.")).clicked();
            let Some(d) = &cfg.ducts else {
                command(ui, cfg, &mut cmd, false, t!("Create the network"), DuctCommand::Create);
                return;
            };
            if d.links.iter().any(|l| matches!(l, DuctLink::Throttle { .. })) {
                command(ui, cfg, &mut cmd, false, t!("One throttle per cylinder"), DuctCommand::ThrottlePerCylinder);
                command(ui, cfg, &mut cmd, false, t!("One throttle before the plenum"), DuctCommand::SingleThrottle);
            }
            if d.turbos.is_empty() {
                ui.menu_button(t!("Add a turbocharger"), |ui| {
                    ui.set_min_width(PANEL_WIDTH - 20.0);
                    ui.spacing_mut().item_spacing.y = 4.0;
                    entry(ui, cfg, &mut cmd, false, ic::FAN, t!("One turbocharger"), DuctCommand::AddTurbos(1));
                    entry(ui, cfg, &mut cmd, false, ic::FAN, t!("Two turbochargers, one per bank"), DuctCommand::AddTurbos(2));
                });
            } else {
                command(ui, cfg, &mut cmd, false, t!("Remove the turbocharger"), DuctCommand::RemoveTurbos);
            }
        });
    });
    wizard.then_some(SheetAction::Wizard).or_else(|| cmd.map(|c| SheetAction::Ducts(c, false)))
}

/// Marker of a joint or an end, `r` px around `c`.
pub(crate) fn marker(p: &egui::Painter, c: egui::Pos2, link: &DuctLink, ink: Color32, paper: Color32) {
    let stroke = Stroke::new(1.3_f32, ink);
    let r = 8.0;
    match link {
        DuctLink::Throttle { .. } => {
            p.circle(c, r, paper, stroke);
            p.line_segment([c + vec2(-0.6 * r, 0.6 * r), c + vec2(0.6 * r, -0.6 * r)], Stroke::new(2.0_f32, ink));
        }
        DuctLink::Filter { .. } => {
            p.rect(Rect::from_center_size(c, vec2(14.0, 18.0)), 2.0, paper, stroke, egui::StrokeKind::Inside);
            let zig = (0..=6).map(|i| c + vec2(if i % 2 == 0 { -4.0 } else { 4.0 }, -7.0 + i as f32 * 14.0 / 6.0)).collect();
            p.add(egui::Shape::line(zig, stroke));
        }
        DuctLink::Compressor { .. } | DuctLink::Turbine { .. } => {
            p.circle(c, r + 3.0, paper, Stroke::new(1.8_f32, ink));
            let turn = if matches!(link, DuctLink::Turbine { .. }) { -1.0 } else { 1.0 };
            for i in 0..6 {
                let a = i as f32 * std::f32::consts::TAU / 6.0;
                p.line_segment([c, c + vec2((a + turn).cos(), (a + turn).sin()) * r], stroke);
            }
        }
        DuctLink::Valve { .. } => {
            let pts = vec![c + vec2(0.0, -r), c + vec2(r, 0.0), c + vec2(0.0, r), c + vec2(-r, 0.0)];
            p.add(egui::Shape::convex_polygon(pts, paper, stroke));
        }
        DuctLink::Open { .. } => {
            for k in 1..=3 {
                let r = k as f32 * 3.5;
                let pts = (-3..=3).map(|i| i as f32 / 3.0 * 0.7).map(|a| c + vec2(r * a.cos(), r * a.sin())).collect();
                p.add(egui::Shape::line(pts, stroke));
            }
        }
        DuctLink::Closed { .. } => {
            p.line_segment([c + vec2(0.0, -r), c + vec2(0.0, r)], Stroke::new(3.0_f32, ink));
        }
        _ => {
            p.circle(c, 3.5, paper, stroke);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn preset(name: &str) -> EngineConfig {
        crate::host::load_config(&format!("{}/../../presets/{name}.toml", env!("CARGO_MANIFEST_DIR"))).unwrap()
    }

    fn draw(ctx: &egui::Context, cfg: &EngineConfig, events: Vec<egui::Event>) -> Option<SheetAction> {
        let input = egui::RawInput { screen_rect: Some(Rect::from_min_size(egui::Pos2::ZERO, vec2(1400.0, 900.0))), events, ..Default::default() };
        let mut out = None;
        let _ = crate::tests::run_ui(ctx, input, |ui| {
            egui::CentralPanel::default().show(ui, |ui| out = crate::blueprint::sheet(ui, cfg, "Conduits", None, 0.4, None));
        });
        out
    }

    /// Every element drawn can be clicked, and its panel drawn.
    #[test]
    fn every_element_opens_its_panel() {
        for name in ["inline4_4t_si", "inline4_4t_si_turbo", "single_cylinder_4t_si_carb", "v8_4t_si"] {
            let cfg = preset(name);
            let ctx = egui::Context::default();
            draw(&ctx, &cfg, vec![]);
            let places: Places = ctx.data(|d| d.get_temp(egui::Id::unique("duct_places"))).unwrap();
            let count = |f: &dyn Fn(&Picked) -> bool| places.iter().filter(|p| f(&p.0)).count();
            assert!(count(&|p| matches!(p, Picked::Joint(_))) > 0 && count(&|p| matches!(p, Picked::End(_))) > 0, "{name}");
            for (what, _) in &places {
                ctx.data_mut(|d| d.insert_temp(selection(), what.clone()));
                draw(&ctx, &cfg, vec![]);
                draw(&ctx, &cfg, vec![]);
                assert_eq!(ctx.data(|d| d.get_temp::<Picked>(selection())).as_ref(), Some(what), "{name}");
            }
        }
    }

    /// Every command either changes the engine into a valid one, or is refused and changes nothing.
    #[test]
    fn commands_apply_whole_or_not_at_all() {
        let cfg = preset("inline4_4t_si");
        let at = |pipe: &str, end| (pipe.to_string(), end);
        let (open, shut) = (at("snorkel", End::Left), at("throttle_body", End::Right));
        let commands = [
            DuctCommand::AddTube(shut.clone()),
            DuctCommand::Joint(shut.clone(), Joint::Plain),
            DuctCommand::Joint(shut.clone(), Joint::Restriction),
            DuctCommand::Joint(at("runner1", End::Right), Joint::Restriction),
            DuctCommand::Branch(shut.clone(), Ending::Plug),
            DuctCommand::Ending(open.clone(), Ending::Mouth),
            DuctCommand::Ending(open, Ending::Plug),
            DuctCommand::RemoveTube("intake_port1".into()),
            DuctCommand::RemoveTube("clean_duct".into()),
            DuctCommand::Silence("front_pipe".into()),
            DuctCommand::RemoveSilencer(0, false),
            DuctCommand::ThrottlePerCylinder,
            DuctCommand::SingleThrottle,
            DuctCommand::AddTurbos(1),
            DuctCommand::AddTurbos(2),
            DuctCommand::RemoveTurbos,
            DuctCommand::Create,
        ];
        let mut done = 0;
        for cmd in commands {
            for all in [false, true] {
                let mut c = cfg.clone();
                match crate::duct_edit::apply(&mut c, &cmd, all) {
                    Ok(_) => {
                        c.ducts.as_ref().unwrap().validate(c.cylinders.len()).unwrap_or_else(|e| panic!("{cmd:?}: {e}"));
                        done += 1;
                    }
                    Err(e) => {
                        assert!(!e.is_empty());
                        assert_eq!(format!("{c:?}"), format!("{cfg:?}"), "{cmd:?} refused: {e}");
                    }
                }
            }
        }
        assert!(done > 15, "{done}");
    }
}

