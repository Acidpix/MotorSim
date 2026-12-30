//! Menus of the right button: on the empty drawing, on a node, on a wire, and where a wire is dropped.

use eframe::egui::{self, Pos2};
use egui_phosphor::regular as ic;
use sim_core::engine::ducts::draft::{DuctDraft, Kit, NodeRef, Part, Socket, Wire};
use sim_core::flow::valve::ValveKind;
use sim_core::t;

use super::node;
use crate::ui_kit::{action, section};

/// What a menu was opened on.
#[derive(Debug, Clone, PartialEq)]
pub(super) enum On {
    /// The empty drawing.
    Blank,
    /// Nodes, the one under the pointer first.
    Nodes(Vec<String>),
    /// A wire.
    Wire(Wire),
    /// A wire from this socket was dropped on the empty drawing.
    Drop(Socket),
}

/// An open menu.
#[derive(Debug, Clone)]
pub(super) struct Menu {
    pub(super) on: On,
    /// Screen place.
    pub(super) at: Pos2,
    /// Place on the drawing, where a new node goes.
    pub(super) world: Pos2,
}

/// What was chosen.
#[derive(Debug, Clone, PartialEq)]
pub(super) enum Choice {
    Add(Part),
    AddTo(Socket, Part),
    Insert(Wire, Part),
    Disconnect(Wire),
    Remove(Vec<String>),
    Detach(Vec<String>),
    Duplicate(Vec<String>),
    Silencer(String, bool),
    ShowAll,
    Arrange,
}

const WIDTH: f32 = 250.0;

/// Shows the menu. Returns the choice, and whether the menu stays open.
pub(super) fn show(ctx: &egui::Context, menu: &Menu, d: &DuctDraft, kit: &Kit, many: usize) -> (Option<Choice>, bool) {
    let mut out = None;
    let screen = ctx.content_rect();
    let id = egui::Id::unique("duct_menu");
    let height = ctx.memory(|m| m.area_rect(id)).map_or(300.0, |r| r.height());
    let at = egui::pos2(menu.at.x.min(screen.max.x - WIDTH - 40.0), menu.at.y.min(screen.max.y - height - 8.0).max(screen.min.y + 8.0));
    let area = egui::Area::new(id).order(egui::Order::Foreground).fixed_pos(at).show(ctx, |ui| {
        egui::Frame::popup(ui.style()).inner_margin(egui::Margin::same(12)).corner_radius(14).show(ui, |ui| {
            ui.set_width(WIDTH);
            ui.spacing_mut().item_spacing.y = 2.0;
            let room = (screen.height() - 60.0).max(120.0);
            egui::ScrollArea::vertical().max_height(room).min_scrolled_height(room).auto_shrink([false, true]).show(ui, |ui| {
                out = match &menu.on {
                    On::Blank => blank(ui, d, kit),
                    On::Nodes(keys) => nodes(ui, d, kit, keys, many),
                    On::Wire(w) => wire(ui, d, kit, w),
                    On::Drop(s) => {
                        section(ui, t!("Continue with"));
                        parts(ui, d, kit, d.side_of(s), |_| true).map(|p| Choice::AddTo(s.clone(), p))
                    }
                };
            });
        });
    });
    let outside = ctx.input(|i| i.pointer.any_pressed() && i.pointer.interact_pos().is_some_and(|p| !area.response.rect.contains(p)));
    let stays = out.is_none() && !outside && !ctx.input(|i| i.key_pressed(egui::Key::Escape));
    (out, stays)
}

/// One entry for each kind of node that fits `side`; those the engine cannot take are greyed with the reason.
fn parts(ui: &mut egui::Ui, d: &DuctDraft, kit: &Kit, side: Option<ValveKind>, keep: impl Fn(Part) -> bool) -> Option<Part> {
    let mut out = None;
    for p in Part::ALL.into_iter().filter(|p| keep(*p)).filter(|p| side.is_none() || p.side().is_none() || p.side() == side) {
        let refusal = d.part_refusal(p, kit);
        let (name, icon) = node::part(p);
        if action(ui, icon, name, false, refusal.as_deref()).clicked() {
            out = Some(p);
        }
    }
    out
}

fn is_fuel(p: Part) -> bool {
    matches!(p, Part::Carburettor | Part::Injector | Part::SingleInjector)
}

fn blank(ui: &mut egui::Ui, d: &DuctDraft, kit: &Kit) -> Option<Choice> {
    let mut out = None;
    for (title, side) in [(t!("Add"), None), (t!("Intake"), Some(ValveKind::Intake)), (t!("Exhaust"), Some(ValveKind::Exhaust))] {
        section(ui, title);
        out = out.or(parts(ui, d, kit, None, |p| p.side() == side && !is_fuel(p)).map(Choice::Add));
        ui.add_space(6.0);
    }
    section(ui, t!("Fuel"));
    out = out.or(parts(ui, d, kit, None, is_fuel).map(Choice::Add));
    ui.add_space(6.0);
    section(ui, t!("View"));
    if action(ui, ic::CORNERS_OUT, t!("Show everything"), false, None).clicked() {
        out = Some(Choice::ShowAll);
    }
    if action(ui, ic::TREE_STRUCTURE, t!("Arrange"), false, None).clicked() {
        out = Some(Choice::Arrange);
    }
    out
}

fn nodes(ui: &mut egui::Ui, d: &DuctDraft, kit: &Kit, keys: &[String], many: usize) -> Option<Choice> {
    let mut out = None;
    let first = keys.first()?;
    let n = d.node(first)?;
    section(ui, &if keys.len() > 1 { sim_core::tf!("{} elements", keys.len()) } else { node::title(d, n) });
    if many > keys.len() {
        ui.label(egui::RichText::new(sim_core::tf!("{many} elements with those of the other cylinders")).size(12.0).color(crate::theme::muted()));
    }
    let fixed = matches!(n, NodeRef::Cylinder(_));
    let cylinders = t!("the cylinders are set in the architecture of the engine");
    if action(ui, ic::PLUGS, t!("Detach from the others"), false, fixed.then_some(cylinders)).clicked() {
        out = Some(Choice::Detach(keys.to_vec()));
    }
    if !matches!(n, NodeRef::Injector(_)) && action(ui, ic::COPY, t!("Duplicate"), false, fixed.then_some(cylinders)).clicked() {
        out = Some(Choice::Duplicate(keys.to_vec()));
    }
    if keys.len() == 1 && let NodeRef::Pipe(i) = n {
        if d.silencer(i).is_some() {
            if action(ui, ic::RECTANGLE, t!("Make it a plain tube"), false, None).clicked() {
                out = Some(Choice::Silencer(first.clone(), false));
            }
        } else if d.can_silence(first) && action(ui, ic::SPEAKER_SLASH, t!("Make it a silencer"), false, None).clicked() {
            out = Some(Choice::Silencer(first.clone(), true));
        }
    }
    let refusal = keys.iter().find_map(|k| d.removal_refusal(k, kit));
    if action(ui, ic::TRASH, t!("Delete"), true, refusal.as_deref()).clicked() {
        out = Some(Choice::Remove(keys.to_vec()));
    }
    out
}

fn wire(ui: &mut egui::Ui, d: &DuctDraft, kit: &Kit, w: &Wire) -> Option<Choice> {
    let mut out = None;
    section(ui, t!("Connection"));
    let refusal = d.clone().disconnect(&w.a, kit).err();
    if action(ui, ic::PLUGS, t!("Disconnect"), true, refusal.as_deref()).clicked() {
        out = Some(Choice::Disconnect(w.clone()));
    }
    if refusal.is_none() && !w.is_spray() {
        ui.add_space(6.0);
        section(ui, t!("Insert here"));
        out = out.or(parts(ui, d, kit, d.side_of(&w.a), |p| !matches!(p, Part::Junction | Part::Injector | Part::SingleInjector)).map(|p| Choice::Insert(w.clone(), p)));
    }
    out
}
