//! The ducts as nodes and wires (architecture §40.8). What is drawn is a [`DuctDraft`], which may be incomplete; the
//! engine takes it as soon as it is whole.

mod arrange;
mod menu;
mod node;

use std::collections::HashMap;

use eframe::egui::{self, Align2, Color32, Pos2, Rect, Shape, Stroke, StrokeKind, Vec2, pos2, vec2};
use egui_phosphor::regular as ic;
use sim_core::engine::config::EngineConfig;
use sim_core::engine::conversion;
use sim_core::engine::ducts::DuctOwner;
use sim_core::engine::ducts::draft::{DuctDraft, Kit, NodeRef, Part, Places, Problem, Socket, Wire};
use sim_core::flow::face::End;
use sim_core::flow::valve::ValveKind;
use sim_core::{params, t, tf};

use crate::App;
use crate::duct_edit::DuctCommand;
use crate::settings::DuctTab;
use crate::theme::{self, accent, bad, muted, popup, strong, text, warn};
use crate::ui_kit;
use menu::{Choice, Menu, On};
use node::{Lens, Look};

const ZOOM: (f32, f32) = (0.05, 3.0);
/// Width of the panel of the chosen node.
const PANEL: f32 = 300.0;
/// Room of the commands at the top.
const BAR: f32 = 46.0;

/// What the pointer is doing.
#[derive(Debug, Clone)]
enum Gesture {
    Pan,
    /// Moves the chosen nodes by this much, on the drawing.
    Move(Vec2),
    /// Draws a wire from a socket; the wire it was, when an existing one was taken by its end.
    Wire(Socket, Option<Wire>),
    /// Draws a frame around nodes, from this place of the drawing.
    Band(Pos2),
}

/// The network drawn, with what is worked out of it: only made again when it changes.
struct Scene {
    draft: DuctDraft,
    known: Places,
    places: Places,
    wires: Vec<Wire>,
    /// Way of each wire that goes back, between the nodes; empty for the others, which are plain curves.
    detours: Vec<Vec<Pos2>>,
    problems: Vec<Problem>,
    /// Nodes with their key and their side.
    nodes: Vec<(NodeRef, String, Option<ValveKind>)>,
}

/// State of the editor.
pub(crate) struct View {
    /// Point of the drawing in the middle of the screen, and scale; none until the first image.
    lens: Option<(Pos2, f32)>,
    selected: Vec<String>,
    /// Changes go to every cylinder.
    all: bool,
    gesture: Option<Gesture>,
    menu: Option<Menu>,
    /// Why the last gesture was refused.
    refused: Option<String>,
    scene: Option<Scene>,
    kit: Option<Kit>,
    tab: DuctTab,
    /// Over the whole window.
    wide: bool,
}

impl Default for View {
    fn default() -> Self {
        View { lens: None, selected: Vec::new(), all: true, gesture: None, menu: None, refused: None, scene: None, kit: None, tab: DuctTab::default(), wide: false }
    }
}

impl View {
    /// Opens on a node, for the screenshots: `menu` or `wire` for a menu, otherwise the name of a pipe.
    pub(crate) fn shot(&mut self, what: &str) {
        match what {
            "menu" => self.menu = Some(Menu { on: On::Blank, at: pos2(560.0, 200.0), world: Pos2::ZERO }),
            "wide" => self.wide = true,
            name => {
                self.selected = vec![format!("p:{name}")];
                self.menu = Some(Menu { on: On::Nodes(self.selected.clone()), at: pos2(520.0, 420.0), world: Pos2::ZERO });
            }
        }
    }
}

/// Colour of what carries fuel.
pub(crate) fn fuel_ink() -> Color32 {
    node::fuel_ink()
}

/// The network of an engine as it is drawn: the unfinished one if there is one.
fn draft_of(cfg: &EngineConfig) -> Option<DuctDraft> {
    cfg.duct_draft.as_deref().cloned().or_else(|| DuctDraft::of_engine(cfg))
}

impl Scene {
    fn new(draft: DuctDraft, known: Places, cylinders: usize) -> Self {
        let places = arrange::complete(&draft, &known);
        let nodes = draft
            .nodes()
            .into_iter()
            .map(|n| {
                let key = draft.key(n);
                let side = if matches!(n, NodeRef::Cylinder(_)) { None } else { draft.side_of(&Socket { node: key.clone(), side: End::Left }) };
                (n, key, side)
            })
            .collect();
        let mut s = Scene { wires: draft.wires(), detours: Vec::new(), problems: draft.problems(cylinders), places, nodes, known, draft };
        s.detour();
        s
    }

    /// Finds the way of the wires whose far end is behind them: out, along a free lane between the rows, and in.
    /// To do again when a node has moved.
    fn detour(&mut self) {
        let nodes: Vec<Rect> = self.nodes.iter().map(|(n, k, _)| self.rect(*n, k)).collect();
        let mut lanes: Vec<f32> = nodes.iter().flat_map(|r| [r.top() - 0.5 * arrange::GAP.y, r.bottom() + 0.5 * arrange::GAP.y]).map(f32::round).collect();
        lanes.sort_by(f32::total_cmp);
        lanes.dedup();
        let mut taken: Vec<[Pos2; 2]> = Vec::new();
        let mut detours = Vec::new();
        for w in &self.wires {
            let Some([(from, _), (to, _)]) = self.ends(w).and_then(backward) else {
                detours.push(Vec::new());
                continue;
            };
            let price = |a: Pos2, b: Pos2| {
                let r = Rect::from_two_pos(a, b);
                let under: f32 = nodes.iter().map(|n| n.expand(3.0).intersect(r)).filter(|i| !i.is_negative()).map(|i| i.width().max(i.height())).sum();
                // Two wires one on the other cannot be told apart.
                let same: f32 = taken
                    .iter()
                    .filter(|t| (t[0].x == t[1].x) == (a.x == b.x))
                    .map(|t| Rect::from_two_pos(t[0], t[1]).expand(2.5).intersect(r))
                    .filter(|i| !i.is_negative())
                    .map(|i| i.width().max(i.height()))
                    .sum();
                10.0 * under + 5.0 * same + r.width() + r.height()
            };
            let mut best = (f32::INFINITY, Vec::new());
            for &y in &lanes {
                for out in [12.0, 20.0, 28.0] {
                    for back in [12.0, 20.0, 28.0] {
                        let way = vec![from, pos2(from.x + out, from.y), pos2(from.x + out, y), pos2(to.x - back, y), pos2(to.x - back, to.y), to];
                        let total: f32 = way[1..].windows(2).take(3).map(|s| price(s[0], s[1])).sum();
                        // At the same length, along the row of one of its ends rather than through the middle.
                        let total = total + 0.1 * (y - from.y).abs().min((y - to.y).abs());
                        if total < best.0 {
                            best = (total, way);
                        }
                    }
                }
            }
            taken.extend(best.1.windows(2).map(|s| [s[0], s[1]]));
            detours.push(rounded(&best.1, 9.0));
        }
        self.detours = detours;
    }

    /// The wire that runs under a node, the nearest to its middle.
    fn wire_under(&self, key: &str) -> Option<Wire> {
        let r = self.rect(self.draft.node(key)?, key);
        let drawing = Lens { origin: Pos2::ZERO, zoom: 1.0 };
        let away = |i: usize| {
            let line = self.line(i, drawing)?;
            let near = line.windows(2).map(|s| {
                let (p, q) = (s[0], s[1]);
                p + (q - p) * ((r.center() - p).dot(q - p) / (q - p).length_sq().max(1e-3)).clamp(0.0, 1.0)
            });
            near.filter(|p| r.contains(*p)).map(|p| (p - r.center()).length()).min_by(f32::total_cmp)
        };
        let under = (0..self.wires.len()).filter(|&i| !self.wires[i].is_spray() && self.wires[i].a.node != key && self.wires[i].b.node != key);
        under.filter_map(|i| Some((i, away(i)?))).min_by(|a, b| a.1.total_cmp(&b.1)).map(|(i, _)| self.wires[i].clone())
    }

    /// The line of a wire on the screen.
    fn line(&self, i: usize, lens: Lens) -> Option<Vec<Pos2>> {
        if let Some(way) = self.detours.get(i).filter(|w| !w.is_empty()) {
            return Some(way.iter().map(|p| lens.to(*p)).collect());
        }
        let c = curve(self.ends(&self.wires[i])?.map(|(at, way)| (lens.to(at), way)), Stroke::NONE);
        Some((0..=24).map(|k| c.sample(k as f32 / 24.0)).collect())
    }

    /// Rectangle of a node on the drawing.
    fn rect(&self, n: NodeRef, key: &str) -> Rect {
        let p = self.places.get(key).copied().unwrap_or_default();
        Rect::from_center_size(pos2(p[0], p[1]), node::size(&self.draft, n))
    }

    /// Place of a socket on the drawing.
    fn socket(&self, s: &Socket) -> Option<Pos2> {
        let n = self.draft.node(&s.node)?;
        let r = self.rect(n, &s.node);
        if matches!(n, NodeRef::Injector(_)) {
            return Some(r.center_bottom());
        }
        Some(match (node::is_dot(&self.draft, n), s.side) {
            (true, _) => r.center(),
            (_, End::Left) => r.left_center(),
            (_, End::Right) => r.right_center(),
        })
    }

    /// Ends of a wire on the drawing, each with the way it leaves by.
    fn ends(&self, w: &Wire) -> Option<[(Pos2, Vec2); 2]> {
        let a = (self.socket(&w.a)?, toward(&self.draft, &w.a));
        // An injector stands on its tube.
        let b = if w.is_spray() { (self.rect(self.draft.node(&w.b.node)?, &w.b.node).center_top(), vec2(0.0, -1.0)) } else { (self.socket(&w.b)?, toward(&self.draft, &w.b)) };
        Some([a, b])
    }

    fn bounds(&self, keep: impl Fn(&(NodeRef, String, Option<ValveKind>)) -> bool) -> Option<Rect> {
        self.nodes.iter().filter(|n| keep(n)).map(|(n, k, _)| self.rect(*n, k)).reduce(Rect::union)
    }

    /// The wire at a socket that takes one only.
    fn wire_at(&self, s: &Socket) -> Option<&Wire> {
        let n = self.draft.node(&s.node)?;
        let single = match n {
            NodeRef::Pipe(_) => true,
            NodeRef::Link(_) => self.draft.is_taken(s),
            // Drawn again from the injector: it only changes tube.
            _ => false,
        };
        // A mouth or a plug has one wire, whichever side it is drawn on.
        let only = !matches!(n, NodeRef::Pipe(_)) && self.wires.iter().filter(|w| w.b.node == s.node).count() == 1 && self.draft.is_single(n);
        self.wires.iter().filter(|w| !w.is_spray()).find(|w| single && (w.a == *s || (w.b.node == s.node && (w.b.side == s.side || only))))
    }
}

/// A view that shows `r` whole in `canvas`; `centre`: where the middle of the view is on the screen.
fn fit(r: Rect, canvas: Rect, centre: Pos2) -> (Pos2, f32) {
    let k = ((canvas.width() - 40.0) / r.width().max(1.0)).min((canvas.height() - 40.0) / r.height().max(1.0));
    let k = k.clamp(ZOOM.0, 1.25);
    (r.center() + (centre - canvas.center()) / k, k)
}

/// The two ends of a wire, the one it leaves to the right first, when the other is behind it.
fn backward(ends: [(Pos2, Vec2); 2]) -> Option<[(Pos2, Vec2); 2]> {
    let [a, b] = ends;
    let [from, to] = if a.1.x > 0.0 || b.1.x < 0.0 { [a, b] } else { [b, a] };
    // A junction has no way of its own.
    let level = from.1.y == 0.0 && to.1.y == 0.0 && from.1.x >= 0.0 && to.1.x <= 0.0 && from.1.x > to.1.x;
    (level && to.0.x < from.0.x).then_some([from, to])
}

/// A broken line with its corners rounded.
fn rounded(way: &[Pos2], radius: f32) -> Vec<Pos2> {
    let mut out = vec![way[0]];
    for c in way.windows(3) {
        let (before, after) = (c[0] - c[1], c[2] - c[1]);
        let r = radius.min(0.5 * before.length()).min(0.5 * after.length());
        let (a, b) = (c[1] + before.normalized() * r, c[1] + after.normalized() * r);
        out.extend((0..=6).map(|i| {
            let t = i as f32 / 6.0;
            a.lerp(c[1], t).lerp(c[1].lerp(b, t), t)
        }));
    }
    out.push(way[way.len() - 1]);
    out
}

/// A wire between two screen points; `da` and `db`: way it leaves by.
fn curve([(a, da), (b, db)]: [(Pos2, Vec2); 2], stroke: Stroke) -> egui::epaint::CubicBezierShape {
    let (along, across) = if da.y != 0.0 { ((b.y - a.y).abs(), (b.x - a.x).abs()) } else { ((b.x - a.x).abs(), (b.y - a.y).abs()) };
    let reach = (0.45 * along).max(0.18 * across).clamp(4.0, 160.0);
    egui::epaint::CubicBezierShape::from_points_stroke([a, a + da * reach, b + db * reach, b], false, Color32::TRANSPARENT, stroke)
}

fn toward(d: &DuctDraft, s: &Socket) -> Vec2 {
    match d.node(&s.node) {
        Some(NodeRef::Injector(_)) => vec2(0.0, 1.0),
        Some(n) if node::is_dot(d, n) => Vec2::ZERO,
        _ if s.side == End::Left => vec2(-1.0, 0.0),
        _ => vec2(1.0, 0.0),
    }
}

/// Draws the wires, then the nodes.
fn paint(p: &egui::Painter, s: &Scene, lens: Lens, look: impl Fn(&str) -> Look, lit: Option<&Wire>) {
    let sides: HashMap<&str, Option<ValveKind>> = s.nodes.iter().map(|(_, k, side)| (k.as_str(), *side)).collect();
    for (i, w) in s.wires.iter().enumerate() {
        let ink = if lit == Some(w) { accent() } else if w.is_spray() { node::fuel_ink() } else { node::side_ink(sides.get(w.a.node.as_str()).copied().flatten()) };
        let width = (2.4 * lens.zoom).clamp(1.0, 5.0) + if lit == Some(w) { 1.0 } else { 0.0 };
        let stroke = Stroke::new(width, ink);
        if s.detours[i].is_empty() {
            let Some(ends) = s.ends(w) else { continue };
            p.add(curve(ends.map(|(at, way)| (lens.to(at), way)), stroke));
        } else if let Some(line) = s.line(i, lens) {
            p.add(egui::Shape::line(line, stroke));
        }
    }
    for (n, key, side) in &s.nodes {
        let r = s.rect(*n, key);
        let r = Rect::from_min_max(lens.to(r.min), lens.to(r.max));
        if r.intersects(p.clip_rect()) {
            node::draw(p, &s.draft, *n, *side, r, lens.zoom, look(key));
        }
    }
}

/// The ducts of an engine that is not the running one, to look at only.
pub(crate) fn preview(ui: &mut egui::Ui, cfg: &EngineConfig, size: Vec2) {
    let (rect, _) = ui.allocate_exact_size(size, egui::Sense::hover());
    let p = ui.painter_at(rect);
    crate::blueprint::background(&p, rect);
    if let Some(d) = draft_of(cfg) {
        let id = egui::Id::unique("duct_preview");
        // Worked out once for a plan, not at each image.
        let scene = match ui.data(|m| m.get_temp::<std::sync::Arc<Scene>>(id)).filter(|s| s.draft == d) {
            Some(s) => s,
            None => {
                let s = std::sync::Arc::new(Scene::new(d, Places::new(), cfg.cylinders.len()));
                ui.data_mut(|m| m.insert_temp(id, s.clone()));
                s
            }
        };
        if let Some(b) = scene.bounds(|_| true) {
            let (c, zoom) = fit(b, rect, rect.center());
            paint(&p, &scene, Lens { origin: rect.center() - c.to_vec2() * zoom, zoom }, |_| Look::default(), None);
        }
    }
    crate::layout::round_corners(&p, rect, 8.0);
}

/// What is under the pointer.
#[derive(Debug, Clone, PartialEq)]
enum Hit {
    Socket(Socket),
    Node(String),
    Wire(Wire),
}

fn hit(s: &Scene, lens: Lens, at: Pos2) -> Option<Hit> {
    let grip = (9.0 * lens.zoom).clamp(7.0, 14.0);
    for (n, key, _) in s.nodes.iter().rev() {
        // The ports of the cylinder head stay at their valves; a dot is moved by its middle and wired by its rim.
        if matches!(n, NodeRef::Cylinder(_)) {
            continue;
        }
        if node::is_dot(&s.draft, *n) {
            let far = (lens.to(s.rect(*n, key).center()) - at).length();
            let r = 13.0 * lens.zoom;
            if far > 0.55 * r && far < r + 5.0 {
                return Some(Hit::Socket(Socket { node: key.clone(), side: End::Right }));
            }
            continue;
        }
        for &side in node::sides(&s.draft, *n) {
            let socket = Socket { node: key.clone(), side };
            if s.socket(&socket).is_some_and(|p| (lens.to(p) - at).length() < grip) {
                return Some(Hit::Socket(socket));
            }
        }
    }
    let on = lens.from(at);
    if let Some((_, key, _)) = s.nodes.iter().rev().find(|(n, k, _)| s.rect(*n, k).contains(on)) {
        return Some(Hit::Node(key.clone()));
    }
    let near = |line: Vec<Pos2>| {
        line.windows(2).any(|s| {
            let (p, q) = (s[0], s[1]);
            let along = ((at - p).dot(q - p) / (q - p).length_sq().max(1e-3)).clamp(0.0, 1.0);
            (p + (q - p) * along - at).length() < 6.0
        })
    };
    (0..s.wires.len()).find(|&i| s.line(i, lens).is_some_and(near)).map(|i| Hit::Wire(s.wires[i].clone()))
}

impl App {
    /// The editor, in the rest of `ui` or over the whole window.
    pub(crate) fn duct_graph(&mut self, ui: &mut egui::Ui, highlighted: Option<&str>) {
        let rect = ui.available_rect_before_wrap();
        ui.allocate_rect(rect, egui::Sense::hover());
        if !self.duct_view.wide {
            self.duct_editor(ui, rect, highlighted);
            return;
        }
        let screen = ui.ctx().content_rect();
        egui::Area::new(egui::Id::unique("duct_wide")).order(egui::Order::Middle).fixed_pos(screen.min).constrain(false).show(ui.ctx(), |ui| {
            ui.set_min_size(screen.size());
            ui.painter().rect_filled(screen, 0.0, theme::bg());
            self.duct_editor(ui, screen.shrink(10.0), highlighted);
        });
    }

    fn duct_editor(&mut self, ui: &mut egui::Ui, rect: Rect, highlighted: Option<&str>) {
        let Some(draft) = draft_of(&self.cfg) else {
            crate::blueprint::background(&ui.painter_at(rect), rect);
            self.no_ducts(ui, rect);
            return;
        };
        let n = self.cfg.cylinders.len();
        if !self.duct_view.scene.as_ref().is_some_and(|s| s.draft == draft && s.known == self.cfg.duct_places) {
            self.duct_view.scene = Some(Scene::new(draft, self.cfg.duct_places.clone(), n));
            self.duct_view.kit = None;
        }
        let mut view = std::mem::take(&mut self.duct_view);
        let mut scene = view.scene.take().expect("just made");
        view.selected.retain(|k| scene.draft.node(k).is_some());
        let kit = view.kit.get_or_insert_with(|| conversion::duct_kit(&self.cfg)).clone();

        let panel = !view.selected.is_empty() && rect.width() > 560.0;
        let canvas = if panel { rect.with_max_x(rect.max.x - PANEL - 8.0) } else { rect };
        crate::blueprint::background(&ui.painter_at(rect), rect);
        let p = ui.painter_at(canvas);

        // --- View -----------------------------------------------------------------------------------
        let room = canvas.with_min_y(canvas.min.y + BAR);
        let everything = scene.bounds(|_| true).unwrap_or(Rect::from_center_size(Pos2::ZERO, Vec2::splat(100.0)));
        // Not the middle of the canvas, which the panel moves.
        let centre = rect.center() + vec2(0.0, 0.5 * BAR);
        let (mut middle, mut zoom) = view.lens.unwrap_or_else(|| fit(everything, room, centre));
        if self.duct_tab != view.tab {
            view.tab = self.duct_tab;
            let own = scene.draft.padded().ownership(n);
            let of = |c: usize, n: &NodeRef| match n {
                NodeRef::Pipe(i) => matches!(own.pipes[*i], DuctOwner::Cylinder { cylinder, .. } if cylinder == c),
                NodeRef::Volume(v) => matches!(own.volumes[*v], DuctOwner::Cylinder { cylinder, .. } if cylinder == c),
                NodeRef::Cylinder(k) | NodeRef::Injector(k) => *k == c,
                NodeRef::Link(_) => false,
            };
            let part = match self.duct_tab {
                DuctTab::Cylinder(c) => scene.bounds(|x| of(c, &x.0)),
                _ => None,
            };
            (middle, zoom) = fit(part.unwrap_or(everything), room, centre);
        }
        let resp = ui.interact(canvas, egui::Id::unique("duct_canvas"), egui::Sense::click_and_drag());
        let lens_of = |middle: Pos2, zoom: f32| Lens { origin: centre - middle.to_vec2() * zoom, zoom };
        let pointer = ui.input(|i| i.pointer.latest_pos()).filter(|q| canvas.contains(*q));
        if resp.contains_pointer() && view.menu.is_none() {
            let (scroll, pinch) = ui.input(|i| (i.smooth_scroll_delta().y, i.zoom_delta()));
            let factor = pinch * (scroll / 300.0).exp();
            if let Some(q) = pointer.filter(|_| factor != 1.0) {
                let under = lens_of(middle, zoom).from(q);
                zoom = (zoom * factor).clamp(ZOOM.0, ZOOM.1);
                // The point under the pointer stays there.
                middle = under - (q - centre) / zoom;
            }
        }
        if resp.dragged_by(egui::PointerButton::Middle) || matches!(view.gesture, Some(Gesture::Pan)) {
            middle -= resp.drag_delta() / zoom;
        }
        let lens = lens_of(middle, zoom);

        // --- Gestures -------------------------------------------------------------------------------
        let under = pointer.filter(|_| resp.contains_pointer()).and_then(|q| hit(&scene, lens, q));
        let (shift, ctrl) = ui.input(|i| (i.modifiers.shift, i.modifiers.command));
        let mut choice = None;
        let mut forget = false;
        if resp.drag_started_by(egui::PointerButton::Primary) {
            view.refused = None;
            let from = ui.input(|i| i.pointer.press_origin()).unwrap_or_default();
            view.gesture = Some(match hit(&scene, lens, from) {
                Some(Hit::Socket(s)) => match scene.wire_at(&s).cloned() {
                    // Taken by its end, a wire stays plugged at the other.
                    Some(w) => match scene.draft.clone().disconnect(&w.a, &kit) {
                        Ok(()) => Gesture::Wire(if w.a == s { w.b.clone() } else { w.a.clone() }, Some(w)),
                        Err(e) => {
                            view.refused = Some(e);
                            Gesture::Pan
                        }
                    },
                    None => Gesture::Wire(s, None),
                },
                Some(Hit::Node(k)) => {
                    if !view.selected.contains(&k) {
                        view.selected = vec![k];
                    }
                    Gesture::Move(Vec2::ZERO)
                }
                _ if shift => Gesture::Band(lens.from(from)),
                _ => Gesture::Pan,
            });
        }
        if let Some(Gesture::Move(by)) = &mut view.gesture {
            let step = resp.drag_delta() / zoom;
            *by += step;
            for k in &view.selected {
                if let Some(p) = scene.places.get_mut(k) {
                    *p = [p[0] + step.x, p[1] + step.y];
                }
            }
            scene.detour();
        }
        // Where a wire being drawn may end, and why not elsewhere.
        let target = match (&view.gesture, pointer) {
            (Some(Gesture::Wire(from, was)), Some(q)) => {
                let mut without = scene.draft.clone();
                if let Some(w) = was {
                    let _ = without.disconnect(&w.a, &kit);
                }
                // A node takes the wire anywhere, by its nearest socket.
                let to = match hit(&scene, lens, q) {
                    Some(Hit::Socket(s)) => Some(s),
                    Some(Hit::Node(k)) => scene.draft.node(&k).and_then(|n| {
                        let sides = node::sides(&scene.draft, n).iter().map(|&side| Socket { node: k.clone(), side });
                        let far = |s: &Socket| scene.socket(s).map_or(f32::MAX, |p| (lens.to(p) - q).length());
                        sides.min_by(|a, b| far(a).total_cmp(&far(b)))
                    }),
                    _ => None,
                };
                Some((from.clone(), was.clone(), to.map(|s| (without.can_connect(from, &s, &kit), s)), without))
            }
            _ => None,
        };
        // A free node moved over a wire goes between what it joins when let go.
        let drop = match (&view.gesture, view.selected.as_slice()) {
            (Some(Gesture::Move(by)), [k]) if *by != Vec2::ZERO && scene.draft.can_splice(k) => scene.wire_under(k).map(|w| (k.clone(), w)),
            _ => None,
        };
        if resp.drag_stopped() || (view.gesture.is_some() && !ui.input(|i| i.pointer.any_down())) {
            match view.gesture.take() {
                Some(Gesture::Move(by)) if by != Vec2::ZERO => match &drop {
                    Some((k, w)) => self.duct_drop(&mut view, &scene, &kit, k, w),
                    None => self.move_duct_nodes(scene.places.clone()),
                },
                Some(Gesture::Band(from)) => {
                    if let Some(q) = pointer {
                        let r = Rect::from_two_pos(from, lens.from(q));
                        let inside: Vec<String> = scene.nodes.iter().filter(|(n, k, _)| r.intersects(scene.rect(*n, k))).map(|x| x.1.clone()).collect();
                        if !ctrl {
                            view.selected.clear();
                        }
                        view.selected.extend(inside);
                        view.selected.dedup();
                    }
                }
                Some(Gesture::Wire(..)) => match (&target, pointer) {
                    (Some((from, was, Some((can, to)), _)), _) => {
                        let same = was.as_ref().is_some_and(|w| w.a == *to || w.b == *to);
                        match can {
                            _ if same => {}
                            Ok(()) => {
                                let (from, was, to, kit) = (from.clone(), was.clone(), to.clone(), kit.clone());
                                self.edit_draft(&mut view, &scene, None, move |d| {
                                    if let Some(w) = &was {
                                        d.disconnect(&w.a, &kit)?;
                                    }
                                    d.connect(&from, &to, &kit).map(|()| Vec::new())
                                });
                            }
                            Err(e) => view.refused = Some(e.clone()),
                        }
                    }
                    (Some((_, Some(w), None, _)), _) => choice = Some(Choice::Disconnect(w.clone())),
                    (Some((from, None, None, _)), Some(q)) if !from.node.starts_with("i:") => view.menu = Some(Menu { on: On::Drop(from.clone()), at: q, world: lens.from(q) }),
                    _ => {}
                },
                _ => {}
            }
        }
        if resp.clicked() {
            view.refused = None;
            match &under {
                Some(Hit::Node(k)) if ctrl => {
                    if let Some(i) = view.selected.iter().position(|s| s == k) {
                        view.selected.remove(i);
                    } else {
                        view.selected.push(k.clone());
                    }
                }
                Some(Hit::Node(k)) => view.selected = vec![k.clone()],
                Some(Hit::Socket(s)) => view.selected = vec![s.node.clone()],
                _ => view.selected.clear(),
            }
        }
        if resp.secondary_clicked()
            && let Some(q) = pointer
        {
            view.refused = None;
            let on = match &under {
                Some(Hit::Node(k) | Hit::Socket(Socket { node: k, .. })) => {
                    if !view.selected.contains(k) {
                        view.selected = vec![k.clone()];
                    }
                    let mut keys = view.selected.clone();
                    keys.sort_by_key(|x| x != k);
                    On::Nodes(keys)
                }
                Some(Hit::Wire(w)) => On::Wire(w.clone()),
                None => On::Blank,
            };
            view.menu = Some(Menu { on, at: q, world: lens.from(q) });
        }
        let typing = ui.ctx().egui_wants_keyboard_input();
        if !typing && view.menu.is_none() && !view.selected.is_empty() && ui.input(|i| i.key_pressed(egui::Key::Delete) || i.key_pressed(egui::Key::Backspace)) {
            choice = Some(Choice::Remove(view.selected.clone()));
        }
        if !typing && ui.input(|i| i.key_pressed(egui::Key::Escape)) && view.menu.is_none() {
            // Nodes on the move go back.
            forget = matches!(view.gesture, Some(Gesture::Move(_)));
            view.gesture = None;
            view.selected.clear();
        }

        // --- Drawing --------------------------------------------------------------------------------
        let hot = highlighted.and_then(|id| node_of_setting(&scene, id));
        let fits = |key: &str| {
            target.as_ref().is_none_or(|(from, _, _, without)| {
                key == from.node || [End::Left, End::Right].iter().any(|&side| without.can_connect(from, &Socket { node: key.into(), side }, &kit).is_ok())
            })
        };
        let look = |key: &str| Look {
            selected: view.selected.iter().any(|k| k == key),
            hovered: hot.as_deref() == Some(key) || matches!(&under, Some(Hit::Node(k)) if k == key),
            problem: scene.problems.iter().any(|q| q.node == key),
            faded: !fits(key),
        };
        let lit = match (&view.gesture, &under, &view.menu) {
            (Some(Gesture::Move(_)), ..) => drop.as_ref().map(|d| &d.1),
            (Some(Gesture::Wire(_, Some(w))), ..) => Some(w),
            (None, _, Some(Menu { on: On::Wire(w), .. })) => Some(w),
            (None, Some(Hit::Wire(w)), None) => Some(w),
            _ => None,
        };
        paint(&p, &scene, lens, look, lit);
        // Sockets, once near enough to aim at.
        for (n, key, side) in scene.nodes.iter().filter(|(n, ..)| !matches!(n, NodeRef::Cylinder(_)) && !node::is_dot(&scene.draft, *n)) {
            for &end in node::sides(&scene.draft, *n) {
                let s = Socket { node: key.clone(), side: end };
                let Some(at) = scene.socket(&s) else { continue };
                let used = scene.wires.iter().any(|w| w.a == s || (w.b == s && !w.is_spray()));
                let hot = matches!(&under, Some(Hit::Socket(x)) if *x == s);
                let many = matches!(n, NodeRef::Volume(_));
                let ink = if hot { accent() } else if !(used || many) { warn() } else if matches!(n, NodeRef::Injector(_)) { node::fuel_ink() } else { node::side_ink(*side) };
                let r = (5.0 * lens.zoom).clamp(2.0, 9.0) + if hot { 2.0 } else { 0.0 };
                p.circle(lens.to(at), r, if used { ink } else { popup() }, Stroke::new(1.6_f32, ink));
            }
        }
        if let (Some((from, _, to, _)), Some(q)) = (&target, pointer) {
            if let Some(a) = scene.socket(from) {
                let ok = !matches!(to, Some((Err(_), _)));
                let b = to.as_ref().filter(|_| ok).and_then(|(_, s)| scene.socket(s)).map_or(q, |s| lens.to(s));
                p.add(curve([(lens.to(a), toward(&scene.draft, from)), (b, Vec2::ZERO)], Stroke::new(2.4_f32, if ok { accent() } else { bad() })));
            }
            if let Some((Err(why), _)) = to {
                hint(&p, q + vec2(16.0, 18.0), why, bad());
            }
        }
        if let (Some(Gesture::Band(from)), Some(q)) = (&view.gesture, pointer) {
            p.rect(Rect::from_two_pos(lens.to(*from), q), 2.0, accent().gamma_multiply(0.08), Stroke::new(1.0_f32, accent()), StrokeKind::Inside);
        }
        if resp.hovered() {
            ui.ctx().set_cursor_icon(match (&view.gesture, &under) {
                (Some(Gesture::Pan | Gesture::Move(_)), _) => egui::CursorIcon::Grabbing,
                (Some(Gesture::Wire(..)), _) | (_, Some(Hit::Socket(_))) => egui::CursorIcon::Crosshair,
                (_, Some(_)) => egui::CursorIcon::PointingHand,
                _ => egui::CursorIcon::Default,
            });
        }
        crate::layout::round_corners(&ui.painter_at(rect), rect, 8.0);

        // --- Commands -------------------------------------------------------------------------------
        view.lens = Some((middle, zoom));
        let command = self.duct_bar(ui, rect, &mut view, &mut choice);
        if let Some(k) = self.duct_state(ui, canvas, &view, &scene) {
            if let Some(n) = scene.draft.node(&k) {
                view.lens = Some((scene.rect(n, &k).center(), zoom.max(0.8)));
            }
            view.selected = vec![k];
        }
        if panel {
            let place = Rect::from_min_max(pos2(rect.max.x - PANEL, rect.min.y + BAR), rect.max);
            choice = choice.or(self.duct_node_panel(ui, place, &mut view, &scene, &kit));
        }
        if let Some(m) = view.menu.take() {
            let many = if let On::Nodes(keys) = &m.on { spread(&view, &scene.draft, keys, n).len() } else { 0 };
            let (picked, stays) = menu::show(ui.ctx(), &m, &scene.draft, &kit, many);
            if let Some(c) = picked {
                self.duct_choice(&mut view, &scene, &kit, c, m.world);
            } else if stays {
                view.menu = Some(m);
            }
        }
        if let Some(c) = choice {
            self.duct_choice(&mut view, &scene, &kit, c, middle);
        }
        // A frame later if something changed; the drawing under way is kept.
        view.scene = Some(scene).filter(|_| !forget);
        self.duct_view = view;
        if let Some(c) = command {
            self.duct_command(&c);
        }
    }

    /// A node let go on a wire: between its two ends if it can, else only moved, with the reason.
    fn duct_drop(&mut self, view: &mut View, scene: &Scene, kit: &Kit, key: &str, wire: &Wire) {
        if let Err(why) = scene.draft.clone().splice(key, wire, kit) {
            self.move_duct_nodes(scene.places.clone());
            view.refused = Some(why);
            return;
        }
        // A carburettor goes to each cylinder with all of them on.
        let carb = matches!(scene.draft.node(key), Some(NodeRef::Link(i)) if scene.draft.carburettor(i).is_some());
        let others = if view.all && carb { scene.draft.peer_wires(wire, self.cfg.cylinders.len()) } else { Vec::new() };
        self.edit_draft(view, scene, None, |d| {
            d.splice(key, wire, kit)?;
            for w in others.iter().filter(|w| *w != wire) {
                d.insert(w, Part::Carburettor, kit)?;
            }
            Ok(Vec::new())
        });
    }

    fn duct_choice(&mut self, view: &mut View, scene: &Scene, kit: &Kit, c: Choice, world: Pos2) {
        let n = self.cfg.cylinders.len();
        let kit = kit.clone();
        let one = |k: String| vec![k];
        match c {
            // One for each cylinder without, on their ports: they find their place by themselves.
            Choice::Add(Part::Injector) if view.all => self.edit_draft(view, scene, None, |d| {
                let mut added = Vec::new();
                while d.part_refusal(Part::Injector, &kit).is_none() {
                    added.push(d.add(Part::Injector, &kit)?);
                }
                if added.is_empty() { d.add(Part::Injector, &kit).map(one) } else { Ok(added) }
            }),
            Choice::Add(part) => self.edit_draft(view, scene, Some(world), |d| d.add(part, &kit).map(one)),
            Choice::AddTo(from, part) => self.edit_draft(view, scene, Some(world), |d| {
                let k = d.add(part, &kit)?;
                // Gas goes left to right: plugged by the side that faces the wire.
                let side = if from.side == End::Right { End::Left } else { End::Right };
                d.connect(&from, &Socket { node: k.clone(), side }, &kit)?;
                Ok(vec![k])
            }),
            Choice::Insert(w, part) => {
                let mid = |s: &Socket| scene.socket(s).unwrap_or(world);
                let at = mid(&w.a) + (mid(&w.b) - mid(&w.a)) * 0.5;
                let peers = if view.all && part == Part::Carburettor { scene.draft.peer_wires(&w, n) } else { vec![w.clone()] };
                self.edit_draft(view, scene, Some(at), |d| peers.iter().map(|w| d.insert(w, part, &kit)).collect());
            }
            Choice::Disconnect(w) => self.edit_draft(view, scene, None, |d| d.disconnect(&w.a, &kit).map(|()| Vec::new())),
            Choice::Remove(keys) => {
                let keys = spread(view, &scene.draft, &keys, n);
                self.edit_draft(view, scene, None, |d| d.remove(&keys, &kit).map(|()| Vec::new()));
            }
            Choice::Detach(keys) => {
                let keys = spread(view, &scene.draft, &keys, n);
                self.edit_draft(view, scene, None, |d| {
                    d.detach(&keys, &kit);
                    Ok(Vec::new())
                });
            }
            Choice::Duplicate(keys) => self.edit_draft(view, scene, Some(world), |d| Ok(d.duplicate(&keys, &kit)?.into_iter().map(|c| c.1).collect())),
            Choice::Silencer(key, on) => self.edit_draft(view, scene, None, |d| {
                d.set_silencer(&key, on);
                Ok(Vec::new())
            }),
            Choice::ShowAll => view.lens = None,
            Choice::Arrange => {
                let places = arrange::complete(&scene.draft, &Places::new());
                self.move_duct_nodes(places);
                view.lens = None;
            }
        }
    }

    /// Applies an edit to the network drawn. `f` returns the keys of the nodes it added, which go to `at`. Nothing else
    /// moves. The engine takes the network if it is whole.
    fn edit_draft(&mut self, view: &mut View, scene: &Scene, at: Option<Pos2>, f: impl FnOnce(&mut DuctDraft) -> Result<Vec<String>, String>) {
        let mut d = scene.draft.clone();
        let added = match f(&mut d) {
            Ok(a) => a,
            Err(e) => {
                view.refused = Some(e);
                return;
            }
        };
        let mut places = scene.places.clone();
        places.retain(|k, _| d.node(k).is_some());
        for (i, k) in added.iter().enumerate() {
            if let (Some(at), Some(n)) = (at, d.node(k)) {
                let p = arrange::free_spot(&d, &places, at + vec2(30.0, 30.0) * i as f32, node::size(&d, n));
                places.insert(k.clone(), p.into());
            }
        }
        let mut places = arrange::complete(&d, &places);
        if !added.is_empty() {
            view.selected = added;
        }
        let before = self.cfg.clone();
        let mut c = self.cfg.clone();
        c.throttle = self.throttle;
        self.duct_note = None;
        view.refused = None;
        let whole = d.problems(c.cylinders.len()).is_empty();
        let mut adopted = false;
        if whole {
            match conversion::adopt_ducts(&mut c, d.clone()) {
                Ok(conversion::Adopted { redone, renamed }) => {
                    // The nodes named after their pipes follow, all at once: a name may pass from one to another.
                    let moved: Vec<(String, [f32; 2])> = renamed.iter().filter_map(|(a, b)| Some((b.clone(), places.remove(a)?))).collect();
                    places.extend(moved);
                    for k in &mut view.selected {
                        if let Some((_, b)) = renamed.iter().find(|r| r.0 == *k) {
                            *k = b.clone();
                        }
                    }
                    adopted = true;
                    self.duct_note = redone.then_some(t!("The maps of the control unit were estimated again: run an automatic calibration."));
                }
                Err(e) => view.refused = Some(e),
            }
        }
        if !adopted {
            c.duct_draft = Some(Box::new(d));
        }
        c.duct_places = places;
        self.settings_error = None;
        self.rebuild_pending |= adopted;
        self.record_ducts(before, c, "ducts");
    }

    fn record_ducts(&mut self, before: EngineConfig, after: EngineConfig, what: &str) {
        self.cfg = after;
        if what == "ducts" {
            self.history_cfg.break_gesture();
        }
        self.history_cfg.record(before, &self.cfg, what);
        if what == "ducts" {
            self.history_cfg.break_gesture();
        }
    }

    /// New places of the nodes: undone like any change, but nothing for the engine.
    fn move_duct_nodes(&mut self, places: Places) {
        let before = self.cfg.clone();
        let mut c = self.cfg.clone();
        c.duct_places = places;
        self.record_ducts(before, c, "ducts");
    }

    /// Settings of nodes, by the ids of [`DuctDraft::settings`].
    fn set_duct_values(&mut self, values: Vec<(String, f64)>) {
        let Some(mut d) = self.cfg.duct_draft.as_deref().cloned() else {
            self.apply_params(values, None);
            return;
        };
        let before = self.cfg.clone();
        let mut c = self.cfg.clone();
        c.ducts = Some(d.padded());
        let what = values.iter().map(|v| v.0.as_str()).collect::<Vec<_>>().join("+");
        if let Err((id, e)) = params::set_all(&mut c, &values) {
            self.settings_error = Some(tf!("{}: {e}", id));
            return;
        }
        d.absorb(c.ducts.take().unwrap_or_default());
        (c.ducts, c.duct_draft) = (before.ducts.clone(), Some(Box::new(d)));
        self.settings_error = None;
        self.record_ducts(before, c, &what);
    }

    /// Without ducts: what there is to do.
    fn no_ducts(&mut self, ui: &mut egui::Ui, rect: Rect) {
        let place = Rect::from_center_size(rect.center(), vec2(420.0, 110.0));
        let mut command = None;
        ui.scope_builder(egui::UiBuilder::new().max_rect(place), |ui| {
            ui.vertical_centered(|ui| {
                ui.label(egui::RichText::new(t!("No duct network: valves connected to reservoirs.")).color(muted()));
                ui.add_space(12.0);
                if ui_kit::text_button(ui, t!("Create the network"), "", true).clicked() {
                    command = Some(DuctCommand::Create);
                }
                ui.add_space(6.0);
                if ui_kit::text_button(ui, t!("Assistant…"), t!("Makes a whole duct plan in a few steps. Nothing changes before the last one."), false).clicked() {
                    self.open_duct_wizard();
                }
            });
        });
        if let Some(c) = command {
            self.duct_command(&c);
        }
        if let Some(e) = &self.settings_error {
            ui.painter_at(rect).text(place.center_bottom() + vec2(0.0, 20.0), Align2::CENTER_TOP, e, theme::font(theme::BODY), bad());
        }
    }

    /// Commands over the drawing.
    fn duct_bar(&mut self, ui: &mut egui::Ui, canvas: Rect, view: &mut View, choice: &mut Option<Choice>) -> Option<DuctCommand> {
        let mut out = None;
        let place = Rect::from_min_size(canvas.min + vec2(14.0, 11.0), vec2(canvas.width() - 28.0, 28.0));
        ui.scope_builder(egui::UiBuilder::new().max_rect(place), |ui| {
            ui.horizontal(|ui| {
                ui.spacing_mut().item_spacing.x = 6.0;
                if ui.button(t!("Assistant…")).on_hover_text(t!("Makes a whole duct plan in a few steps. Nothing changes before the last one.")).clicked() {
                    self.open_duct_wizard();
                }
                ui.menu_button(t!("Ready-made"), |ui| {
                    ui.set_min_width(290.0);
                    let free = if self.cfg.duct_draft.is_some() { Some(t!("finish or undo the network being drawn first")) } else { None };
                    for (icon, name, c) in crate::duct_edit::ready_made(&self.cfg) {
                        if ui_kit::action(ui, icon, name, matches!(c, DuctCommand::RemoveTurbos), free).clicked() {
                            out = Some(c);
                        }
                    }
                });
                if self.cfg.cylinders.len() > 1 {
                    ui.toggle_value(&mut view.all, t!("All cylinders")).on_hover_text(t!("Settings, removals and detachments also go to the same element of the other cylinders. Wires drawn by hand only join what they join."));
                }
                self.history_buttons(ui);
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if ui.add_enabled(self.rebuild_pending, egui::Button::new(ic::ARROWS_CLOCKWISE)).on_hover_text(t!("Rebuilds the engine (cold start) for the settings marked ⟳.")).clicked() {
                        self.rebuild();
                    }
                    let (icon, tip) = if view.wide { (ic::ARROWS_IN, t!("Back to the page")) } else { (ic::ARROWS_OUT, t!("Over the whole window")) };
                    if ui.button(icon).on_hover_text(tip).clicked() {
                        view.wide = !view.wide;
                        view.lens = None;
                    }
                    if ui.button(ic::TREE_STRUCTURE).on_hover_text(t!("Arrange")).clicked() {
                        *choice = Some(Choice::Arrange);
                    }
                    if ui.button(ic::CORNERS_OUT).on_hover_text(t!("Show everything")).clicked() {
                        *choice = Some(Choice::ShowAll);
                    }
                });
            });
        });
        out
    }

    /// At the bottom: what is missing, or what was refused. Returns the node to show.
    fn duct_state(&self, ui: &mut egui::Ui, canvas: Rect, view: &View, scene: &Scene) -> Option<String> {
        let mut out = None;
        let mut lines: Vec<(Option<&str>, String, Color32)> = Vec::new();
        if let Some(e) = view.refused.clone().or_else(|| self.settings_error.clone()) {
            lines.push((None, e, bad()));
        }
        const SHOWN: usize = 4;
        for q in scene.problems.iter().take(SHOWN) {
            lines.push((Some(q.node.as_str()).filter(|n| !n.is_empty()), q.text.clone(), warn()));
        }
        if scene.problems.len() > SHOWN {
            lines.push((None, tf!("and {} more", scene.problems.len() - SHOWN), muted()));
        }
        if lines.is_empty() && let Some(n) = self.duct_note {
            lines.push((None, n.to_string(), accent()));
        }
        if lines.is_empty() {
            return None;
        }
        let place = Rect::from_min_max(canvas.min + vec2(14.0, BAR), canvas.max - vec2(14.0, 14.0));
        ui.scope_builder(egui::UiBuilder::new().max_rect(place).layout(egui::Layout::bottom_up(egui::Align::Min)), |ui| {
            egui::Frame::popup(ui.style()).inner_margin(egui::Margin::symmetric(14, 10)).corner_radius(12).show(ui, |ui| {
                ui.set_width((canvas.width() - 60.0).min(560.0));
                // From the bottom up.
                for (node, line, ink) in lines.into_iter().rev() {
                    let label = egui::Label::new(egui::RichText::new(line).size(12.5).color(ink)).wrap();
                    if let Some(k) = node {
                        if ui.add(label.sense(egui::Sense::click())).on_hover_cursor(egui::CursorIcon::PointingHand).clicked() {
                            out = Some(k.to_string());
                        }
                    } else {
                        ui.add(label);
                    }
                }
                if !scene.problems.is_empty() {
                    ui.label(egui::RichText::new(t!("Network incomplete: the engine keeps the last whole one.")).font(strong(theme::BODY)).color(text()));
                }
            });
        });
        out
    }

    /// Settings, connections and actions of the chosen node.
    fn duct_node_panel(&mut self, ui: &mut egui::Ui, place: Rect, view: &mut View, scene: &Scene, kit: &Kit) -> Option<Choice> {
        let mut out = None;
        let d = &scene.draft;
        ui.painter().rect(place, 8.0, popup(), Stroke::new(1.0_f32, theme::line()), StrokeKind::Inside);
        let inner = place.shrink(16.0);
        ui.scope_builder(egui::UiBuilder::new().max_rect(inner), |ui| {
            ui.set_clip_rect(place.intersect(ui.clip_rect()));
            egui::ScrollArea::vertical().id_salt("duct_node").auto_shrink([false, false]).show(ui, |ui| {
                ui.spacing_mut().item_spacing.y = 4.0;
                let [key] = &view.selected.clone()[..] else {
                    ui.label(egui::RichText::new(tf!("{} elements", view.selected.len())).font(strong(17.0)));
                    ui.add_space(8.0);
                    out = node_actions(ui, d, kit, &view.selected);
                    return;
                };
                let Some(n) = d.node(key) else { return };
                ui.label(theme::kicker(node::kind(d, n), 11.0, muted()));
                let name = node::name(d, n);
                if !name.is_empty() {
                    ui.label(egui::RichText::new(name).font(strong(17.0)));
                }
                let peers = if view.all { d.siblings(key, self.cfg.cylinders.len()) } else { vec![key.clone()] };
                if peers.len() > 1 {
                    ui.label(egui::RichText::new(tf!("Settings shared with {} cylinders", peers.len())).size(12.0).color(muted()));
                }
                // The network drawn, whole or not, read as that of an engine.
                let mut c = self.cfg.clone();
                c.ducts = Some(d.padded());
                let specs = params::registry(&c);
                let mut ids = d.settings(key);
                // The fuel system is that of the engine: it follows once the network is whole.
                if self.cfg.duct_draft.is_some() {
                    ids.retain(|id| !id.starts_with("fuel_system.") && !id.starts_with("carburettor."));
                }
                let rows: Vec<_> = ids.iter().enumerate().filter_map(|(k, id)| Some((k, specs.iter().find(|s| s.id == *id)?, params::get(&c, id)?))).collect();
                if !rows.is_empty() {
                    ui.add_space(10.0);
                    ui_kit::section(ui, t!("Settings"));
                }
                let mut set = Vec::new();
                for (k, spec, v) in rows {
                    let label = match spec.id.rsplit_once('.') {
                        Some((_, "diameter_left")) => format!("Ø {}", t!("left")),
                        Some((_, "diameter_right")) => format!("Ø {}", t!("right")),
                        _ => spec.label.rsplit_once(t!(": ")).map_or(spec.label.as_str(), |x| x.1).to_string(),
                    };
                    if let (Some(v), _) = crate::settings::value_row(ui, spec, v, &label, &spec.tooltip) {
                        // The same field of each counterpart.
                        let same = |id: &String| id.split('.').next() == ids[k].split('.').next() && id.rsplit('.').next() == ids[k].rsplit('.').next();
                        set = peers.iter().filter_map(|p| d.settings(p).into_iter().find(same)).filter(|id| params::get(&c, id).is_some()).map(|id| (id, v)).collect();
                    }
                }
                set.dedup_by(|a: &mut (String, f64), b| a.0 == b.0);
                if !set.is_empty() {
                    self.set_duct_values(set);
                }
                ui.add_space(10.0);
                ui_kit::section(ui, t!("Connections"));
                let wires: Vec<&Wire> = scene.wires.iter().filter(|w| w.a.node == *key || w.b.node == *key).collect();
                if wires.is_empty() {
                    ui.label(egui::RichText::new(t!("None: draw a wire from one of its sockets.")).color(muted()));
                }
                for w in wires {
                    let to = if w.a.node == *key { &w.b.node } else { &w.a.node };
                    let Some(m) = d.node(to) else { continue };
                    let fixed = matches!(m, NodeRef::Cylinder(_)) || matches!(n, NodeRef::Cylinder(_));
                    ui.horizontal(|ui| {
                        if !fixed && ui.button(ic::X).on_hover_text(t!("Disconnect")).clicked() {
                            out = Some(Choice::Disconnect(w.clone()));
                        }
                        if ui.add(egui::Label::new(node::title(d, m)).truncate().sense(egui::Sense::click())).on_hover_cursor(egui::CursorIcon::PointingHand).clicked() {
                            view.selected = vec![to.clone()];
                        }
                    });
                }
                if !matches!(n, NodeRef::Cylinder(_)) {
                    ui.add_space(10.0);
                    ui_kit::section(ui, t!("Element"));
                    out = out.take().or(node_actions(ui, d, kit, std::slice::from_ref(key)));
                }
            });
        });
        out
    }
}

fn node_actions(ui: &mut egui::Ui, d: &DuctDraft, kit: &Kit, keys: &[String]) -> Option<Choice> {
    let mut out = None;
    if ui_kit::action(ui, ic::PLUGS, t!("Detach from the others"), false, None).clicked() {
        out = Some(Choice::Detach(keys.to_vec()));
    }
    if ui_kit::action(ui, ic::COPY, t!("Duplicate"), false, None).clicked() {
        out = Some(Choice::Duplicate(keys.to_vec()));
    }
    let refusal = keys.iter().find_map(|k| d.removal_refusal(k, kit));
    if ui_kit::action(ui, ic::TRASH, t!("Delete"), true, refusal.as_deref()).clicked() {
        out = Some(Choice::Remove(keys.to_vec()));
    }
    out
}

/// The nodes an action goes to: with « All cylinders », their counterparts too.
fn spread(view: &View, d: &DuctDraft, keys: &[String], cylinders: usize) -> Vec<String> {
    let mut out = keys.to_vec();
    // Several nodes chosen by hand are exactly those meant.
    if let ([k], true) = (keys, view.all) {
        out = d.siblings(k, cylinders);
    }
    out
}

/// The node a setting belongs to.
fn node_of_setting(s: &Scene, id: &str) -> Option<String> {
    let (kind, rest) = id.split_once('.')?;
    let name = rest.rsplit_once('.')?.0;
    match kind {
        "pipe" | "silencer" => Some(format!("p:{name}")),
        "volume" => Some(format!("v:{name}")),
        "throttle" | "filter" | "orifice" | "valve" => s.wires.iter().find(|w| w.b.node.starts_with("e:") && w.b.side == End::Left && w.a.node.strip_prefix("p:") == Some(name)).map(|w| w.b.node.clone()),
        _ => None,
    }
}

/// A short text beside the pointer.
fn hint(p: &egui::Painter, at: Pos2, line: &str, ink: Color32) {
    let g = p.layout(line.into(), theme::font(12.5), ink, 260.0);
    let r = Rect::from_min_size(at, g.size() + vec2(16.0, 12.0));
    let r = r.translate(vec2((p.clip_rect().max.x - r.max.x - 6.0).min(0.0), (p.clip_rect().max.y - r.max.y - 6.0).min(0.0)));
    p.add(Shape::rect_filled(r, 8.0, popup()));
    p.rect_stroke(r, 8.0, Stroke::new(1.0_f32, ink), StrokeKind::Inside);
    p.galley(r.min + vec2(8.0, 6.0), g, ink);
}

#[cfg(test)]
mod tests {
    use super::*;

    const SCREEN: Vec2 = vec2(1400.0, 900.0);

    fn app(name: &str) -> App {
        let mut a = App::new(crate::host::load_config(&format!("{}/../../presets/{name}.toml", env!("CARGO_MANIFEST_DIR"))).unwrap(), false);
        a.duct_view.all = false;
        a
    }

    struct Bench {
        app: App,
        ctx: egui::Context,
        time: f64,
    }

    impl Bench {
        fn new(name: &str) -> Self {
            let mut b = Bench { app: app(name), ctx: egui::Context::default(), time: 0.0 };
            b.frame(vec![]);
            b.frame(vec![]);
            b
        }

        fn frame(&mut self, events: Vec<egui::Event>) {
            self.time += 0.05;
            let input = egui::RawInput { screen_rect: Some(Rect::from_min_size(Pos2::ZERO, SCREEN)), time: Some(self.time), events, ..Default::default() };
            let app = &mut self.app;
            let _ = crate::tests::run_ui(&self.ctx, input, |ui| {
                egui::CentralPanel::default().show(ui, |ui| app.duct_graph(ui, None));
            });
        }

        fn button(&mut self, at: Pos2, button: egui::PointerButton, pressed: bool) {
            self.frame(vec![egui::Event::PointerMoved(at), egui::Event::PointerButton { pos: at, button, pressed, modifiers: Default::default() }]);
        }

        fn click(&mut self, at: Pos2, button: egui::PointerButton) {
            self.frame(vec![egui::Event::PointerMoved(at)]);
            self.button(at, button, true);
            self.button(at, button, false);
            self.frame(vec![]);
        }

        fn drag(&mut self, from: Pos2, to: Pos2) {
            self.frame(vec![egui::Event::PointerMoved(from)]);
            self.button(from, egui::PointerButton::Primary, true);
            for k in 1..=6 {
                self.frame(vec![egui::Event::PointerMoved(from + (to - from) * (k as f32 / 6.0))]);
            }
            self.button(to, egui::PointerButton::Primary, false);
            self.frame(vec![]);
        }

        fn lens(&self) -> Lens {
            let (middle, zoom) = self.app.duct_view.lens.unwrap();
            // As in the editor, for a central panel with its margin.
            let rect = Rect::from_min_size(Pos2::ZERO, SCREEN).shrink(8.0);
            Lens { origin: rect.center() + vec2(0.0, 0.5 * BAR) - middle.to_vec2() * zoom, zoom }
        }

        fn scene(&self) -> &Scene {
            self.app.duct_view.scene.as_ref().unwrap()
        }

        fn node(&self, key: &str) -> Pos2 {
            let s = self.scene();
            self.lens().to(s.rect(s.draft.node(key).unwrap(), key).center())
        }

        fn socket(&self, node: &str, side: End) -> Pos2 {
            self.lens().to(self.scene().socket(&Socket { node: node.into(), side }).unwrap())
        }

        fn choose(&mut self, c: Choice) {
            let mut view = std::mem::take(&mut self.app.duct_view);
            let scene = view.scene.take().unwrap();
            let kit = conversion::duct_kit(&self.app.cfg);
            self.app.duct_choice(&mut view, &scene, &kit, c, Pos2::ZERO);
            view.scene = Some(scene);
            self.app.duct_view = view;
            self.frame(vec![]);
        }
    }

    /// Every preset is laid out without a node over another.
    #[test]
    fn no_node_covers_another() {
        for f in std::fs::read_dir(concat!(env!("CARGO_MANIFEST_DIR"), "/../../presets")).unwrap() {
            let path = f.unwrap().path();
            let cfg = crate::host::load_config(&path.to_string_lossy()).unwrap();
            let Some(d) = draft_of(&cfg) else { continue };
            let s = Scene::new(d, Places::new(), cfg.cylinders.len());
            let rects: Vec<(Rect, &String)> = s.nodes.iter().map(|(n, k, _)| (s.rect(*n, k), k)).collect();
            for (i, a) in rects.iter().enumerate() {
                for b in &rects[i + 1..] {
                    assert!(!a.0.intersects(b.0), "{}: {} and {}", cfg.name, a.1, b.1);
                }
            }
        }
    }

    /// No wire that goes back runs under a node.
    #[test]
    fn wires_going_back_pass_between_the_nodes() {
        for name in ["inline4_4t_si", "inline4_4t_si_turbo", "single_cylinder_4t_si_carb", "v12_4t_si"] {
            let b = Bench::new(name);
            let s = b.scene();
            assert!(s.detours.iter().any(|w| !w.is_empty()), "{name}");
            for (w, way) in s.wires.iter().zip(&s.detours) {
                for (n, k, _) in &s.nodes {
                    let r = s.rect(*n, k).shrink(1.0);
                    let own = *k == w.a.node || *k == w.b.node;
                    assert!(own || !way.iter().zip(way.iter().skip(1)).any(|(p, q)| r.intersects(Rect::from_two_pos(*p, *q))), "{name}: {w:?} under {k}");
                }
            }
        }
    }

    /// A node added aside and let go on a wire goes between the two nodes it joined.
    #[test]
    fn a_node_dropped_on_a_wire_is_inserted() {
        use sim_core::engine::ducts::draft::Part;
        let mut b = Bench::new("inline4_4t_si");
        b.choose(Choice::Add(Part::Restriction));
        let key = b.app.duct_view.selected[0].clone();
        let on = b.socket("p:runner1", End::Right).lerp(b.socket("p:intake_port1", End::Left), 0.5);
        let from = b.node(&key);
        b.drag(from, on);
        assert!(b.app.duct_view.refused.is_none(), "{:?}", b.app.duct_view.refused);
        assert!(b.app.cfg.duct_draft.is_none(), "{:?}", b.scene().problems);
        let wires = &b.scene().wires;
        assert!(wires.iter().any(|w| w.a.node == "p:runner1" || w.b.node == "p:runner1"));
        assert!(!wires.iter().any(|w| (w.a.node == "p:runner1" && w.b.node == "p:intake_port1") || (w.b.node == "p:runner1" && w.a.node == "p:intake_port1")));
    }

    /// The wheel keeps the point under the pointer where it is.
    #[test]
    fn the_wheel_zooms_under_the_pointer() {
        let mut b = Bench::new("inline4_4t_si");
        let at = pos2(500.0, 420.0);
        b.frame(vec![egui::Event::PointerMoved(at)]);
        let (before, zoom) = (b.lens().from(at), b.lens().zoom);
        for _ in 0..10 {
            b.frame(vec![egui::Event::MouseWheel { source: egui::MouseWheelSource::Wheel, unit: egui::MouseWheelUnit::Point, delta: vec2(0.0, 40.0), phase: egui::TouchPhase::Move, modifiers: Default::default() }]);
        }
        assert!(b.lens().zoom > 1.3 * zoom, "{} {zoom}", b.lens().zoom);
        assert!((b.lens().from(at) - before).length() < 0.5, "{:?} {before:?}", b.lens().from(at));
    }

    /// A node goes where it is dragged with its wires, the others and the engine stay; undo brings it back.
    #[test]
    fn a_node_is_moved_without_breaking_its_wires() {
        let mut b = Bench::new("inline4_4t_si");
        let (places, wires, net) = (b.scene().places.clone(), b.scene().wires.clone(), b.app.cfg.ducts.clone());
        let from = b.node("p:runner1");
        b.drag(from, from + vec2(60.0, -50.0));
        let now = &b.scene().places;
        assert!(now.iter().all(|(k, p)| (*p == places[k]) != (k == "p:runner1")));
        assert_eq!((b.scene().wires.clone(), b.app.cfg.ducts.clone()), (wires, net));
        assert!(!b.app.rebuild_pending, "nothing for the engine");
        b.app.step_history(false);
        b.frame(vec![]);
        assert_eq!(b.scene().places, places);
        assert!(!b.app.rebuild_pending);
    }

    /// A wire is pulled off by its end, the engine keeps its network; plugged back, the engine takes the new one.
    #[test]
    fn a_wire_is_unplugged_and_plugged_again() {
        let mut b = Bench::new("inline4_4t_si");
        let net = b.app.cfg.ducts.clone();
        let (from, places) = (b.socket("p:runner1", End::Right), b.scene().places.clone());
        b.drag(from, from + vec2(20.0, -130.0));
        assert!(b.app.cfg.duct_draft.is_some() && b.app.cfg.ducts == net);
        assert!(!b.scene().problems.is_empty());
        assert_eq!(b.scene().places, places, "nothing else moves");
        let (a, c) = (b.socket("p:runner1", End::Right), b.socket("p:intake_port1", End::Left));
        b.drag(a, c);
        assert!(b.app.cfg.duct_draft.is_none(), "{:?} {:?}", b.app.duct_view.refused, b.scene().problems.iter().map(|p| &p.text).collect::<Vec<_>>());
        assert!(b.app.rebuild_pending);
        b.app.step_history(false);
        b.app.step_history(false);
        assert!(b.app.cfg.duct_draft.is_none() && b.app.cfg.ducts == net);
    }

    /// The intake does not go to the exhaust, and says why.
    #[test]
    fn a_wrong_wire_is_refused_with_its_reason() {
        let mut b = Bench::new("inline4_4t_si");
        let cfg = format!("{:?}", b.app.cfg);
        let (a, c) = (b.socket("p:runner1", End::Right), b.socket("p:primary1", End::Left));
        b.drag(a, c);
        assert!(b.app.duct_view.refused.is_some());
        assert_eq!(format!("{:?}", b.app.cfg), cfg);
    }

    /// The right button on the empty drawing offers every node; the one chosen goes under the pointer.
    #[test]
    fn a_node_is_added_from_the_menu() {
        let mut b = Bench::new("inline4_4t_si");
        let places = b.scene().places.clone();
        let blank = (0..40).map(|i| pos2(120.0, 120.0 + 5.0 * i as f32)).find(|p| hit(b.scene(), b.lens(), *p).is_none()).unwrap();
        b.click(blank, egui::PointerButton::Secondary);
        assert!(matches!(&b.app.duct_view.menu, Some(Menu { on: On::Blank, .. })));
        b.frame(vec![]);
        let area = b.ctx.memory(|m| m.area_rect(egui::Id::unique("duct_menu"))).unwrap();
        // The first entry: a tube.
        b.click(area.min + vec2(80.0, 62.0), egui::PointerButton::Primary);
        assert!(b.app.duct_view.menu.is_none());
        let [key] = &b.app.duct_view.selected.clone()[..] else { panic!("the new node is chosen") };
        assert!(key.starts_with("p:tube"), "{key}");
        assert!(places.iter().all(|(k, p)| b.scene().places[k] == *p), "the others stay");
        assert!((b.lens().to(b.scene().places[key].into()) - blank).length() < 80.0);
    }

    /// Removing, detaching, copying, inserting: every node and wire of an engine, on its menu, panel and state drawn.
    #[test]
    fn every_menu_is_drawn_and_removal_reaches_the_other_cylinders() {
        let mut b = Bench::new("inline4_4t_si_turbo");
        let keys: Vec<String> = b.scene().nodes.iter().map(|n| n.1.clone()).collect();
        for k in keys {
            b.app.duct_view.selected = vec![k.clone()];
            b.app.duct_view.menu = Some(Menu { on: On::Nodes(vec![k.clone()]), at: pos2(300.0, 300.0), world: Pos2::ZERO });
            b.frame(vec![]);
            b.frame(vec![]);
            assert_eq!(b.app.duct_view.selected, [k]);
        }
        let w = b.scene().wires[3].clone();
        for on in [On::Wire(w.clone()), On::Drop(w.a.clone()), On::Blank] {
            b.app.duct_view.menu = Some(Menu { on, at: pos2(300.0, 300.0), world: Pos2::ZERO });
            b.frame(vec![]);
        }
        b.app.duct_view.menu = None;
        b.app.duct_view.all = true;
        b.choose(Choice::Remove(vec!["p:runner1".into()]));
        assert!((1..=4).all(|k| b.scene().draft.node(&format!("p:runner{k}")).is_none()));
        assert!(b.scene().problems.len() >= 4 && b.app.cfg.duct_draft.is_some());
        b.app.step_history(false);
        b.frame(vec![]);
        assert!(b.scene().problems.is_empty() && b.app.cfg.duct_draft.is_none());
    }

    /// The settings of a loose node are its own, those of a wired one are the engine's.
    #[test]
    fn settings_reach_the_network_drawn() {
        let mut b = Bench::new("inline4_4t_si");
        b.app.set_duct_values(vec![("pipe.runner1.length".into(), 0.35)]);
        assert_eq!(params::get(&b.app.cfg, "pipe.runner1.length"), Some(0.35));
        b.frame(vec![]);
        b.choose(Choice::Add(sim_core::engine::ducts::draft::Part::Throttle));
        let key = b.app.duct_view.selected[0].clone();
        let id = b.scene().draft.settings(&key)[0].clone();
        b.app.set_duct_values(vec![(id.clone(), 0.052)]);
        // A setting of the list reaches the unfinished network too.
        b.app.apply_param("pipe.runner2.length", 0.41);
        let d = b.app.cfg.duct_draft.clone().unwrap();
        let mut c = b.app.cfg.clone();
        c.ducts = Some(d.padded());
        assert_eq!(params::get(&c, &id), Some(0.052));
        assert_eq!(params::get(&c, "pipe.runner2.length"), Some(0.41));
        assert_eq!(params::get(&b.app.cfg, "pipe.runner2.length"), Some(0.41));
    }

    /// An injector is drawn onto another tube, removed with the others, and all come back at once.
    #[test]
    fn injectors_are_moved_and_put_back() {
        let mut b = Bench::new("inline4_4t_si");
        let onto = b.node("p:runner1");
        let from = b.socket("i:0", End::Right);
        b.drag(from, onto);
        assert!(b.app.duct_view.refused.is_none(), "{:?}", b.app.duct_view.refused);
        assert_eq!(b.app.cfg.fuel_system.injector_pipes[0], "runner1");
        assert!(b.app.cfg.duct_draft.is_none() && b.app.rebuild_pending);
        // On the exhaust it is refused.
        let (from, onto) = (b.socket("i:1", End::Right), b.node("p:primary2"));
        b.drag(from, onto);
        assert!(b.app.duct_view.refused.is_some());
        b.app.duct_view.all = true;
        b.choose(Choice::Remove(vec!["i:0".into()]));
        assert_eq!(b.scene().problems.len(), 1, "no fuel left");
        b.choose(Choice::Add(Part::Injector));
        assert!(b.scene().problems.is_empty() && b.app.cfg.duct_draft.is_none());
        assert!(b.app.cfg.fuel_system.injector_pipes.is_empty(), "back on the ports");
    }
}
