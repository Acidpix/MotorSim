//! The wizard of duct plans (architecture §40): what to renew, architecture of the intake, main dimensions, preview.
//! The engine is changed at the last step only. A new exhaust alone has no architecture to choose.

use eframe::egui::{self, Align2, Color32, Rect, RichText, Sense, Stroke, StrokeKind, pos2, vec2};
use egui_phosphor::regular as ic;
use sim_core::engine::config::{CombustionKind, EngineConfig};
use sim_core::engine::plan::{self, Dim, DuctPlan, Extent, Layout};
use sim_core::fuel::FuelSystemKind;
use sim_core::{t, tf};

use crate::theme::{self, BODY, BOX_RADIUS, accent, bad, bg, edge, font, line, mix, muted, popup, strong, text, warn};
use crate::{App, host};

const STEPS: usize = 4;
const EXTENTS: [Extent; 3] = [Extent::All, Extent::Exhaust, Extent::Intake];
/// Width of the window and height of a step: the same for all, the buttons stay where they are.
const WIDTH: f32 = 780.0;
const BODY_H: f32 = 440.0;
const CARD_GAP: f32 = 16.0;

pub(crate) struct Wizard {
    step: usize,
    extent: Extent,
    layout: Layout,
    /// Proposed and chosen dimensions, SI; empty until the third step.
    suggested: Vec<(Dim, f64)>,
    dims: Vec<(Dim, f64)>,
    /// The engine of the plan, built on the way into the last step.
    built: Option<Result<EngineConfig, String>>,
}

const LAYOUTS: [Layout; 4] = [Layout::Single, Layout::PerCylinder, Layout::SinglePoint, Layout::Open];

/// What feeds an engine with fuel, as far as the architectures of intake differ by it.
#[derive(Clone, Copy, PartialEq)]
enum Feed {
    Carburettor,
    PortInjection,
    Other,
}

fn feed(cfg: &EngineConfig) -> Feed {
    match cfg.fuel_system.kind {
        FuelSystemKind::Carburettor(_) => Feed::Carburettor,
        FuelSystemKind::PortInjection => Feed::PortInjection,
        _ => Feed::Other,
    }
}

/// The architectures offered to this engine.
fn layouts(cfg: &EngineConfig) -> impl Iterator<Item = Layout> {
    let single_point = feed(cfg) == Feed::PortInjection;
    LAYOUTS.into_iter().filter(move |l| *l != Layout::SinglePoint || single_point)
}

impl Wizard {
    fn new(cfg: &EngineConfig) -> Self {
        let extent = if cfg.ducts.is_some() { Extent::Intake } else { Extent::All };
        let layout = layouts(cfg).find(|l| plan::layout_refusal(cfg, *l).is_none()).unwrap_or(Layout::Single);
        Wizard { step: 0, extent, layout, suggested: Vec::new(), dims: Vec::new(), built: None }
    }

    /// Why the choices made up to now cannot go on.
    fn refusal(&self, cfg: &EngineConfig) -> Option<&'static str> {
        let layout = (self.step > 0 && self.extent != Extent::Exhaust).then(|| plan::layout_refusal(cfg, self.layout)).flatten();
        plan::extent_refusal(cfg, self.extent).or(layout)
    }

    /// Goes to step `to`, preparing what it shows.
    pub(crate) fn go(&mut self, cfg: &EngineConfig, to: usize) {
        let to = to.min(STEPS - 1);
        if to >= 2 && self.suggested.is_empty() {
            match DuctPlan::suggest(cfg, self.extent, self.layout) {
                Ok(s) => (self.suggested, self.dims) = (s.clone(), s),
                Err(e) => {
                    (self.step, self.built) = (3, Some(Err(e)));
                    return;
                }
            }
        }
        if to == 3 {
            self.built = Some(DuctPlan { extent: self.extent, layout: self.layout, dims: self.dims.clone() }.build(cfg));
        }
        self.step = to;
    }

    /// The steps this plan goes through.
    fn steps(&self) -> &'static [usize] {
        if self.extent == Extent::Exhaust { &[0, 2, 3] } else { &[0, 1, 2, 3] }
    }

    /// The proposals depend on the choices of the first two steps.
    fn forget(&mut self) {
        (self.suggested, self.dims, self.built) = (Vec::new(), Vec::new(), None);
    }
}

fn layout_texts(layout: Layout, feed: Feed) -> (&'static str, &'static str) {
    match layout {
        Layout::Single if feed == Feed::Carburettor => (t!("One carburettor"), t!("A single carburettor feeds a manifold from which each cylinder draws.")),
        Layout::PerCylinder if feed == Feed::Carburettor => (t!("One carburettor per cylinder"), t!("Each cylinder has its own carburettor, behind a common air box.")),
        Layout::Single if feed == Feed::PortInjection => (t!("One throttle, one injector per cylinder"), t!("A single throttle and a plenum, with an injector at each intake port.")),
        Layout::PerCylinder if feed == Feed::PortInjection => (t!("One throttle and injector per cylinder"), t!("Each cylinder has its own throttle and its own injector.")),
        Layout::SinglePoint => (t!("Single-point injection"), t!("One injector ahead of the throttle feeds all the cylinders.")),
        Layout::Single => (t!("One throttle and a plenum"), t!("A single throttle feeds a plenum from which each cylinder draws.")),
        Layout::PerCylinder => (t!("One throttle per cylinder"), t!("Each cylinder has its own throttle, behind a common air box.")),
        Layout::Open => (t!("Empty plan"), t!("The least that runs: a short open tube per cylinder, without throttle, plenum or filter.")),
    }
}

fn dim_label(dim: Dim, layout: Layout) -> &'static str {
    match dim {
        Dim::RunnerLength => t!("Intake runner: length"),
        Dim::RunnerDiameter => t!("Intake runner: diameter"),
        Dim::ThrottleBore => t!("Throttle bore"),
        Dim::Plenum if layout == Layout::PerCylinder => t!("Air box volume"),
        Dim::Plenum => t!("Plenum volume"),
        Dim::PrimaryLength => t!("Exhaust primary: length"),
        Dim::PrimaryDiameter => t!("Exhaust primary: diameter"),
    }
}

/// Factor from SI and unit shown.
fn unit(dim: Dim) -> (f64, &'static str) {
    if dim == Dim::Plenum { (1e3, "L") } else { (1e3, "mm") }
}

fn shown(dim: Dim, si: f64) -> String {
    let (k, u) = unit(dim);
    let decimals = if dim == Dim::Plenum { 2 } else { 0 };
    format!("{:.decimals$} {u}", si * k)
}

fn extent_texts(extent: Extent) -> (&'static str, &'static str) {
    match extent {
        Extent::All => (t!("All new"), t!("A new intake and a new exhaust.")),
        Extent::Exhaust => (t!("Exhaust only"), t!("A new exhaust; the intake stays as it is.")),
        Extent::Intake => (t!("Intake only"), t!("A new intake; the exhaust stays as it is.")),
    }
}

/// The engine seen from the side, its intake on the left and its exhaust on the right: what is renewed stands out.
fn extent_drawing(p: &egui::Painter, r: Rect, extent: Extent, ink: Color32) {
    let kept = mix(popup(), muted(), 0.55);
    let side = |renewed: bool| Stroke::new(if renewed { 2.4_f32 } else { 1.4 }, if renewed { ink } else { kept });
    let (intake, exhaust) = (side(extent != Extent::Exhaust), side(extent != Extent::Intake));
    let c = r.center();
    let block = Rect::from_center_size(c + vec2(0.0, 14.0), vec2(40.0, 54.0));
    let body = Stroke::new(1.4_f32, muted());
    p.rect_stroke(block, 4.0, body, StrokeKind::Inside);
    p.line_segment([block.left_top() + vec2(0.0, 16.0), block.right_top() + vec2(0.0, 16.0)], body);
    p.line_segment([pos2(c.x, block.min.y + 16.0), pos2(c.x, block.min.y + 34.0)], body);
    // Intake: a throttle, a plenum, the runner down to the port.
    let port = block.left_top() + vec2(0.0, 8.0);
    let plenum = Rect::from_center_size(pos2(port.x - 36.0, port.y - 24.0), vec2(30.0, 22.0));
    p.rect_stroke(plenum, 5.0, intake, StrokeKind::Inside);
    p.add(egui::Shape::line(vec![plenum.center_bottom(), pos2(plenum.center().x + 8.0, port.y), port], intake));
    let inlet = plenum.left_center();
    p.line_segment([inlet - vec2(22.0, 0.0), inlet], intake);
    p.circle_stroke(inlet - vec2(11.0, 0.0), 5.0, intake);
    // Exhaust: the primary pipe, then the silencer.
    let port = block.right_top() + vec2(0.0, 8.0);
    let silencer = Rect::from_center_size(pos2(port.x + 48.0, port.y + 30.0), vec2(34.0, 16.0));
    p.add(egui::Shape::line(vec![port, port + vec2(14.0, 4.0), pos2(port.x + 18.0, silencer.center().y), silencer.left_center()], exhaust));
    p.rect_stroke(silencer, 7.0, exhaust, StrokeKind::Inside);
    p.line_segment([silencer.right_center(), silencer.right_center() + vec2(16.0, 0.0)], exhaust);
}

/// An architecture of intake: four cylinders at the bottom, what feeds them above.
fn layout_drawing(p: &egui::Painter, r: Rect, layout: Layout, feed: Feed, ink: Color32) {
    let s = Stroke::new(1.5_f32, ink);
    let x = |c: usize| r.center().x + 36.0 * (c as f32 - 1.5);
    let (top, mid, low) = (r.center().y - 36.0, r.center().y - 6.0, r.center().y + 24.0);
    // A carburettor is drawn as its venturi, its jet in the colour of the fuel.
    let throttle = |c: egui::Pos2| {
        if feed == Feed::Carburettor {
            for side in [-1.0f32, 1.0] {
                p.add(egui::Shape::line(vec![c + vec2(8.0 * side, -9.0), c + vec2(3.5 * side, 0.0), c + vec2(8.0 * side, 9.0)], s));
            }
            p.circle_filled(c, 2.0, crate::duct_graph::fuel_ink());
        } else {
            p.circle_stroke(c, 7.0, s);
            p.line_segment([c + vec2(-4.5, 4.5), c + vec2(4.5, -4.5)], s);
        }
    };
    let injector = |c: egui::Pos2| {
        p.circle_filled(c, 3.5, crate::duct_graph::fuel_ink());
    };
    for c in 0..4 {
        p.rect_stroke(Rect::from_min_size(pos2(x(c) - 11.0, low), vec2(22.0, 18.0)), 3.0, s, StrokeKind::Inside);
        let from = match layout {
            Layout::Single | Layout::SinglePoint => mid + 10.0,
            Layout::PerCylinder => top + 10.0,
            Layout::Open => mid,
        };
        p.line_segment([pos2(x(c), from), pos2(x(c), low)], s);
        if layout == Layout::PerCylinder {
            throttle(pos2(x(c), mid + 4.0));
        }
        if feed == Feed::PortInjection && matches!(layout, Layout::Single | Layout::PerCylinder) {
            injector(pos2(x(c) + 6.0, low - 6.0));
        }
    }
    let box_at = |y: f32| Rect::from_min_max(pos2(x(0) - 12.0, y - 10.0), pos2(x(3) + 12.0, y + 10.0));
    match layout {
        Layout::Single | Layout::SinglePoint => {
            p.rect_stroke(box_at(mid), 6.0, s, StrokeKind::Inside);
            p.line_segment([pos2(r.center().x, top - 12.0), pos2(r.center().x, mid - 10.0)], s);
            throttle(pos2(r.center().x, top + 2.0));
            if layout == Layout::SinglePoint {
                injector(pos2(r.center().x + 8.0, top - 10.0));
            }
        }
        Layout::PerCylinder => {
            p.rect_stroke(box_at(top), 6.0, s, StrokeKind::Inside);
        }
        Layout::Open => {}
    }
}

/// A choice as a large card: its drawing, its name and what it does, or why it cannot be taken. True when picked.
fn card(ui: &mut egui::Ui, width: f32, on: bool, name: &str, note: &str, refusal: Option<&str>, draw: impl FnOnce(&egui::Painter, Rect, Color32)) -> bool {
    let free = refusal.is_none();
    let sense = if free { Sense::click() } else { Sense::hover() };
    let (r, resp) = ui.allocate_exact_size(vec2(width, 330.0), sense);
    let p = ui.painter_at(r);
    let on = on && free;
    let fill = if on { mix(popup(), accent(), 0.09) } else if free && resp.hovered() { mix(popup(), text(), 0.05) } else { popup() };
    let border = if on { Stroke::new(2.0_f32, accent()) } else { Stroke::new(1.0_f32, edge()) };
    p.rect(r, 14.0, fill, border, StrokeKind::Inside);
    let faded = mix(popup(), muted(), 0.6);
    draw(&p, Rect::from_min_size(r.min + vec2(0.0, 16.0), vec2(width, 144.0)), if !free { faded } else if on { text() } else { muted() });
    p.line_segment([pos2(r.min.x + 18.0, r.min.y + 172.0), pos2(r.max.x - 18.0, r.min.y + 172.0)], Stroke::new(1.0_f32, line()));
    let block = |label: &str, font: egui::FontId, color: Color32, y: f32| {
        let mut job = egui::text::LayoutJob::simple(label.into(), font, color, width - 32.0);
        job.halign = egui::Align::Center;
        let g = ui.painter().layout_job(job);
        let h = g.size().y;
        p.galley(pos2(r.center().x, y), g, color);
        y + h
    };
    let y = block(name, strong(15.5), if free { text() } else { muted() }, r.min.y + 188.0);
    match refusal {
        Some(why) => block(&tf!("Not possible: {why}."), font(BODY), warn(), y + 10.0),
        None => block(note, font(BODY), muted(), y + 10.0),
    };
    if on {
        p.text(r.right_top() + vec2(-20.0, 20.0), Align2::CENTER_CENTER, ic::CHECK_CIRCLE, font(20.0), accent());
    }
    free && resp.on_hover_cursor(egui::CursorIcon::PointingHand).clicked()
}

/// The steps along the top: those done, the present one, those to come.
fn stepper(ui: &mut egui::Ui, w: &Wizard) {
    let names = [t!("What to change"), t!("Architecture"), t!("Main dimensions"), t!("Preview")];
    let steps = w.steps();
    let (r, _) = ui.allocate_exact_size(vec2(ui.available_width(), 28.0), Sense::hover());
    let p = ui.painter_at(r);
    let now = steps.iter().position(|s| *s == w.step).unwrap_or(0);
    let labels: Vec<_> = steps.iter().enumerate().map(|(i, s)| p.layout_no_wrap(names[*s].into(), font(BODY), if i == now { text() } else { muted() })).collect();
    // The room left after the circles and their names is shared by the lines between them.
    let taken: f32 = labels.iter().map(|g| 26.0 + 8.0 + g.size().x).sum();
    let between = ((r.width() - taken) / (steps.len() - 1) as f32).max(12.0);
    let mut x = r.min.x;
    for (i, label) in labels.into_iter().enumerate() {
        let c = pos2(x + 13.0, r.center().y);
        let (fill, stroke, ink) = if i <= now { (accent(), Stroke::NONE, bg()) } else { (Color32::TRANSPARENT, Stroke::new(1.0_f32, edge()), muted()) };
        p.circle(c, 12.0, fill, stroke);
        let mark = if i < now { ic::CHECK.to_string() } else { (i + 1).to_string() };
        p.text(c, Align2::CENTER_CENTER, mark, strong(12.5), ink);
        x += 34.0;
        let width = label.size().x;
        p.galley(pos2(x, r.center().y - label.size().y / 2.0), label, text());
        x += width;
        if i + 1 < steps.len() {
            let stroke = Stroke::new(1.0_f32, if i < now { accent() } else { line() });
            p.line_segment([pos2(x + 12.0, r.center().y), pos2(x + between - 12.0, r.center().y)], stroke);
            x += between;
        }
    }
}

/// The fields of the third step, intake then exhaust, in one column.
fn dimensions(ui: &mut egui::Ui, w: &mut Wizard) {
    let width = 480.0;
    ui.horizontal(|ui| {
        ui.add_space((ui.available_width() - width) / 2.0);
        ui.vertical(|ui| {
            ui.set_width(width);
            ui.label(RichText::new(t!("Proposed for this engine. They can all be changed afterwards on the drawing.")).color(muted()));
            let exhaust = |d: Dim| matches!(d, Dim::PrimaryLength | Dim::PrimaryDiameter);
            for (part, title) in [(false, t!("Intake")), (true, t!("Exhaust"))] {
                if !w.dims.iter().any(|d| exhaust(d.0) == part) {
                    continue;
                }
                ui.add_space(14.0);
                crate::ui_kit::section(ui, title);
                for (dim, si) in w.dims.iter_mut().filter(|d| exhaust(d.0) == part) {
                    let (k, u) = unit(*dim);
                    let (lo, hi) = dim.range();
                    let mut v = *si * k;
                    crate::ui_kit::row_split(ui, None, dim_label(*dim, w.layout), 0.68, |ui| {
                        let speed = if *dim == Dim::Plenum { 0.05 } else { 1.0 };
                        let decimals = if *dim == Dim::Plenum { 2 } else { 0 };
                        ui.spacing_mut().interact_size.x = 130.0;
                        if ui.add(crate::ui_kit::num_field(&mut v).range(lo * k..=hi * k).speed(speed).max_decimals(decimals).suffix(format!(" {u}"))).changed() {
                            *si = v / k;
                        }
                    });
                }
            }
            ui.add_space(14.0);
            if ui.add_enabled(w.dims != w.suggested, egui::Button::new(t!("Back to the proposed values"))).clicked() {
                w.dims = w.suggested.clone();
            }
        });
    });
}

/// What the last step says of the engine to come.
fn summary(ui: &mut egui::Ui, w: &Wizard, old: &EngineConfig, new: &EngineConfig) {
    let count = |c: &EngineConfig| {
        c.ducts.as_ref().map_or((0, 0), |d| (d.links.iter().filter(|l| matches!(l, sim_core::engine::ducts::DuctLink::Throttle { .. })).count(), d.pipes.len()))
    };
    let ((t0, p0), (t1, p1)) = (count(old), count(new));
    let mut notes = Vec::new();
    if w.extent == Extent::All && old.ducts.is_some() {
        notes.push(t!("The present exhaust is replaced too."));
    }
    if w.extent != Extent::Exhaust && w.layout == Layout::Open && new.combustion != CombustionKind::Diesel {
        notes.push(t!("Without a throttle the engine always runs wide open: the pedal does nothing."));
    }
    if old.ecu != new.ecu {
        notes.push(t!("The maps of the control unit were estimated again: run an automatic calibration."));
    }
    egui::Grid::new("wizard_summary").num_columns(3).striped(true).min_col_width(150.0).spacing(vec2(28.0, 3.0)).show(ui, |ui| {
        ui.label("");
        ui.label(theme::kicker(t!("Before"), 11.0, muted()));
        ui.label(theme::kicker(t!("After"), 11.0, muted()));
        ui.end_row();
        let mut row = |label: &str, before: String, after: String| {
            ui.label(RichText::new(label).color(muted()));
            let changed = before != after;
            ui.label(RichText::new(before).color(muted()));
            ui.label(RichText::new(after).color(if changed { accent() } else { text() }));
            ui.end_row();
        };
        row(t!("Throttles"), t0.to_string(), t1.to_string());
        row(t!("Pipes"), p0.to_string(), p1.to_string());
        for &(dim, _) in &w.dims {
            let value = |c| plan::dimension(c, dim).map_or_else(|| "–".into(), |v| shown(dim, v));
            row(dim_label(dim, w.layout), value(old), value(new));
        }
    });
    for note in notes {
        ui.add_space(10.0);
        egui::Frame::NONE.fill(mix(popup(), warn(), 0.1)).corner_radius(10).inner_margin(egui::Margin::symmetric(12, 9)).show(ui, |ui| {
            ui.set_width(ui.available_width());
            ui.horizontal(|ui| {
                ui.label(RichText::new(ic::WARNING).color(warn()).size(17.0));
                ui.add(egui::Label::new(note).wrap());
            });
        });
    }
}

impl App {
    pub(crate) fn open_duct_wizard(&mut self) {
        self.duct_wizard = Some(Wizard::new(&self.cfg));
    }

    pub(crate) fn duct_wizard_window(&mut self, ctx: &egui::Context) {
        let Some(mut w) = self.duct_wizard.take() else { return };
        let (mut keep, mut apply) = (true, false);
        let frame = egui::Frame::popup(&ctx.global_style()).inner_margin(egui::Margin::same(28)).corner_radius(BOX_RADIUS);
        let modal = egui::Modal::new(egui::Id::unique("duct_wizard")).frame(frame).show(ctx, |ui| {
            ui.set_width(WIDTH);
            ui.label(theme::kicker(t!("Duct assistant"), 11.5, accent()));
            let question = match w.step {
                0 => t!("What do you want to renew?"),
                1 => t!("Which intake?"),
                2 => t!("Main dimensions"),
                _ => t!("Preview"),
            };
            ui.label(RichText::new(question).font(strong(22.0)));
            ui.add_space(14.0);
            stepper(ui, &w);
            ui.add_space(22.0);
            let height = BODY_H.min(ui.ctx().content_rect().height() - 260.0).max(200.0);
            egui::ScrollArea::vertical().max_height(height).min_scrolled_height(height).auto_shrink([false, false]).show(ui, |ui| {
                ui.spacing_mut().item_spacing = vec2(10.0, 6.0);
                let across = |n: usize| (WIDTH - (n - 1) as f32 * CARD_GAP) / n as f32;
                let width = across(3);
                match w.step {
                    0 => {
                        ui.horizontal(|ui| {
                            ui.spacing_mut().item_spacing.x = CARD_GAP;
                            for extent in EXTENTS {
                                let (name, note) = extent_texts(extent);
                                let refusal = plan::extent_refusal(&self.cfg, extent);
                                if card(ui, width, w.extent == extent, name, note, refusal, |p, r, ink| extent_drawing(p, r, extent, ink)) && w.extent != extent {
                                    w.extent = extent;
                                    w.forget();
                                }
                            }
                        });
                    }
                    1 => {
                        ui.horizontal(|ui| {
                            ui.spacing_mut().item_spacing.x = CARD_GAP;
                            let (feed, width) = (feed(&self.cfg), across(layouts(&self.cfg).count()));
                            for layout in layouts(&self.cfg) {
                                let (name, note) = layout_texts(layout, feed);
                                let refusal = plan::layout_refusal(&self.cfg, layout);
                                if card(ui, width, w.layout == layout, name, note, refusal, |p, r, ink| layout_drawing(p, r, layout, feed, ink)) && w.layout != layout {
                                    w.layout = layout;
                                    w.forget();
                                }
                            }
                        });
                    }
                    2 => dimensions(ui, &mut w),
                    _ => match &w.built {
                        Some(Ok(new)) => {
                            crate::duct_graph::preview(ui, new, vec2(ui.available_width(), 190.0));
                            ui.add_space(12.0);
                            summary(ui, &w, &self.cfg, new);
                        }
                        Some(Err(e)) => {
                            ui.colored_label(bad(), e);
                        }
                        None => {}
                    },
                }
            });
            let refusal = w.refusal(&self.cfg);
            ui.add_space(18.0);
            let (rule, _) = ui.allocate_exact_size(vec2(ui.available_width(), 1.0), Sense::hover());
            ui.painter().rect_filled(rule, 0.0, line());
            ui.add_space(14.0);
            ui.horizontal(|ui| {
                ui.spacing_mut().interact_size.y = 34.0;
                ui.spacing_mut().button_padding = vec2(18.0, 7.0);
                ui.spacing_mut().item_spacing.x = 10.0;
                if ui.button(t!("Cancel")).clicked() {
                    keep = false;
                }
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    let primary = |label: &str| egui::Button::new(RichText::new(label).font(strong(14.0)).color(bg())).fill(text()).min_size(vec2(140.0, 34.0));
                    let at = w.steps().iter().position(|s| *s == w.step).unwrap_or(0);
                    if w.step + 1 < STEPS {
                        if ui.add_enabled(refusal.is_none(), primary(t!("Next"))).clicked() {
                            let next = w.steps()[at + 1];
                            w.go(&self.cfg, next);
                        }
                    } else {
                        let label = if self.cfg.ducts.is_none() { t!("Create") } else { t!("Replace") };
                        apply = ui.add_enabled(matches!(w.built, Some(Ok(_))), primary(label)).clicked();
                    }
                    if at > 0 && ui.button(t!("Back")).clicked() {
                        w.step = w.steps()[at - 1];
                    }
                });
            });
        });
        if apply && let Some(Ok(new)) = &w.built {
            match self.apply_duct_plan(new.clone()) {
                Ok(()) => keep = false,
                Err(e) => w.built = Some(Err(e)),
            }
        }
        if keep && !modal.should_close() {
            self.duct_wizard = Some(w);
        }
    }

    /// Puts the engine of a plan in place of the running one, as one step of the history.
    fn apply_duct_plan(&mut self, mut new: EngineConfig) -> Result<(), String> {
        // Tried first: an engine that cannot be built leaves everything as it was.
        host::build_model(&new)?;
        self.sync_learned();
        let before = self.cfg.clone();
        new.throttle = self.throttle;
        new.duct_places.clear();
        self.duct_view = Default::default();
        self.cfg = new;
        self.history_cfg.break_gesture();
        self.history_cfg.record(before, &self.cfg, "ducts");
        self.history_cfg.break_gesture();
        (self.settings_error, self.duct_note) = (None, None);
        self.rebuild();
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_the_last_step_changes_the_engine_and_it_is_undone() {
        let cfg = crate::host::load_config(concat!(env!("CARGO_MANIFEST_DIR"), "/../../presets/inline4_4t_si.toml")).unwrap();
        let mut app = App::new(cfg, false);
        let before = format!("{:?}", app.cfg.ducts);
        app.open_duct_wizard();
        let mut w = app.duct_wizard.take().unwrap();
        w.layout = Layout::PerCylinder;
        for step in 0..STEPS {
            w.go(&app.cfg, step);
        }
        assert_eq!(format!("{:?}", app.cfg.ducts), before);
        let new = w.built.expect("built").expect("accepted");
        app.apply_duct_plan(new).unwrap();
        assert!(app.settings_error.is_none());
        assert_ne!(format!("{:?}", app.cfg.ducts), before);
        app.step_history(false);
        assert_eq!(format!("{:?}", app.cfg.ducts), before);
    }
}
