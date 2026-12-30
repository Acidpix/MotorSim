//! The wizard of duct plans (architecture §40): kind of plan, architecture, main dimensions, preview. The engine is
//! changed at the last step only.

use eframe::egui::{self, RichText, Sense, Stroke, pos2, vec2};
use sim_core::engine::config::{CombustionKind, EngineConfig};
use sim_core::engine::plan::{self, Dim, DuctPlan, Extent, Layout};
use sim_core::{t, tf};

use crate::theme::{accent, bad, bg, line, muted, strong, text, warn};
use crate::{App, host};

const STEPS: usize = 4;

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

const LAYOUTS: [Layout; 3] = [Layout::Single, Layout::PerCylinder, Layout::Open];

impl Wizard {
    fn new(cfg: &EngineConfig) -> Self {
        let extent = if cfg.ducts.is_some() { Extent::Replace } else { Extent::New };
        let layout = LAYOUTS.into_iter().find(|l| plan::layout_refusal(cfg, *l).is_none()).unwrap_or(Layout::Single);
        Wizard { step: 0, extent, layout, suggested: Vec::new(), dims: Vec::new(), built: None }
    }

    /// Why the choices made up to now cannot go on.
    fn refusal(&self, cfg: &EngineConfig) -> Option<&'static str> {
        let layout = (self.step > 0).then(|| plan::layout_refusal(cfg, self.layout)).flatten();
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

    /// The proposals depend on the choices of the first two steps.
    fn forget(&mut self) {
        (self.suggested, self.dims, self.built) = (Vec::new(), Vec::new(), None);
    }
}

fn layout_texts(layout: Layout) -> (&'static str, &'static str) {
    match layout {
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

/// A small drawing of an architecture: four cylinders at the bottom, what feeds them above.
fn schema(ui: &mut egui::Ui, layout: Layout, on: bool) -> egui::Response {
    let (r, resp) = ui.allocate_exact_size(vec2(150.0, 92.0), Sense::click());
    let p = ui.painter_at(r);
    let ink = if on { text() } else { muted() };
    p.rect(r.shrink(1.0), 6.0, egui::Color32::TRANSPARENT, Stroke::new(if on { 1.8_f32 } else { 1.0 }, if on { accent() } else { line() }), egui::StrokeKind::Inside);
    let s = Stroke::new(1.3_f32, ink);
    let x = |c: usize| r.min.x + 30.0 + 30.0 * c as f32;
    let (top, mid, low) = (r.min.y + 14.0, r.min.y + 38.0, r.max.y - 24.0);
    let throttle = |c: egui::Pos2| {
        p.circle_stroke(c, 6.0, s);
        p.line_segment([c + vec2(-4.0, 4.0), c + vec2(4.0, -4.0)], s);
    };
    for c in 0..4 {
        p.rect_stroke(egui::Rect::from_min_size(pos2(x(c) - 9.0, low), vec2(18.0, 14.0)), 2.0, s, egui::StrokeKind::Inside);
        let from = match layout {
            Layout::Single => mid + 8.0,
            Layout::PerCylinder => top + 10.0,
            Layout::Open => mid,
        };
        p.line_segment([pos2(x(c), from), pos2(x(c), low)], s);
        if layout == Layout::PerCylinder {
            throttle(pos2(x(c), mid + 8.0));
        }
    }
    let box_at = |y: f32| egui::Rect::from_min_max(pos2(x(0) - 10.0, y - 8.0), pos2(x(3) + 10.0, y + 8.0));
    match layout {
        Layout::Single => {
            p.rect_stroke(box_at(mid), 4.0, s, egui::StrokeKind::Inside);
            p.line_segment([pos2(r.center().x, top - 8.0), pos2(r.center().x, mid - 8.0)], s);
            throttle(pos2(r.center().x, top + 4.0));
        }
        Layout::PerCylinder => {
            p.rect_stroke(box_at(top + 2.0), 4.0, s, egui::StrokeKind::Inside);
        }
        Layout::Open => {}
    }
    resp.on_hover_cursor(egui::CursorIcon::PointingHand)
}

/// What the last step says of the engine to come.
fn summary(ui: &mut egui::Ui, w: &Wizard, old: &EngineConfig, new: &EngineConfig) {
    let count = |c: &EngineConfig| {
        c.ducts.as_ref().map_or((0, 0), |d| (d.links.iter().filter(|l| matches!(l, sim_core::engine::ducts::DuctLink::Throttle { .. })).count(), d.pipes.len()))
    };
    let ((t0, p0), (t1, p1)) = (count(old), count(new));
    egui::Grid::new("wizard_summary").num_columns(2).spacing(vec2(24.0, 3.0)).show(ui, |ui| {
        let mut row = |label: &str, before: String, after: String| {
            ui.label(RichText::new(label).color(muted()));
            ui.label(if before == after { after } else { format!("{before} → {after}") });
            ui.end_row();
        };
        row(t!("Throttles"), t0.to_string(), t1.to_string());
        row(t!("Pipes"), p0.to_string(), p1.to_string());
        for &(dim, _) in &w.dims {
            let value = |c| plan::dimension(c, dim).map_or_else(|| "–".into(), |v| shown(dim, v));
            row(dim_label(dim, w.layout), value(old), value(new));
        }
    });
    let mut notes = Vec::new();
    if w.extent == Extent::New && old.ducts.is_some() {
        notes.push(t!("The present exhaust is replaced too."));
    }
    if w.layout == Layout::Open && new.combustion != CombustionKind::Diesel {
        notes.push(t!("Without a throttle the engine always runs wide open: the pedal does nothing."));
    }
    if old.ecu != new.ecu {
        notes.push(t!("The maps of the control unit were estimated again: run an automatic calibration."));
    }
    for note in notes {
        ui.label(RichText::new(note).color(warn()));
    }
}

impl App {
    pub(crate) fn open_duct_wizard(&mut self) {
        self.duct_wizard = Some(Wizard::new(&self.cfg));
    }

    pub(crate) fn duct_wizard_window(&mut self, ctx: &egui::Context) {
        let Some(mut w) = self.duct_wizard.take() else { return };
        let (mut keep, mut apply) = (true, false);
        let modal = egui::Modal::new(egui::Id::unique("duct_wizard")).show(ctx, |ui| {
            ui.set_width(if w.step == STEPS - 1 { 720.0 } else { 560.0 });
            let titles = [t!("What to change"), t!("Architecture"), t!("Main dimensions"), t!("Preview")];
            ui.label(RichText::new(tf!("{title} ({step} of {count})", title = titles[w.step], step = w.step + 1, count = STEPS)).font(strong(17.0)));
            ui.add_space(8.0);
            match w.step {
                0 => {
                    let choices = [
                        (Extent::New, t!("New plan"), t!("A new intake and a new exhaust.")),
                        (Extent::Replace, t!("Replace the current plan"), t!("A new intake; the exhaust stays as it is.")),
                    ];
                    for (extent, name, note) in choices {
                        let refusal = plan::extent_refusal(&self.cfg, extent);
                        let r = ui.add_enabled(refusal.is_none(), egui::RadioButton::new(w.extent == extent, name));
                        if r.clicked() && w.extent != extent {
                            w.extent = extent;
                            w.forget();
                        }
                        ui.label(RichText::new(refusal.map_or_else(|| note.to_string(), |why| tf!("Not possible: {why}."))).size(12.5).color(muted()));
                        ui.add_space(6.0);
                    }
                }
                1 => {
                    ui.horizontal(|ui| {
                        for layout in LAYOUTS {
                            let refusal = plan::layout_refusal(&self.cfg, layout);
                            ui.vertical(|ui| {
                                ui.set_width(170.0);
                                let (name, note) = layout_texts(layout);
                                let clicked = ui.add_enabled_ui(refusal.is_none(), |ui| {
                                    let drawing = schema(ui, layout, w.layout == layout).clicked();
                                    ui.radio(w.layout == layout, name).clicked() || drawing
                                });
                                if clicked.inner && w.layout != layout {
                                    w.layout = layout;
                                    w.forget();
                                }
                                ui.label(RichText::new(refusal.map_or_else(|| note.to_string(), |why| tf!("Not possible: {why}."))).size(12.5).color(muted()));
                            });
                        }
                    });
                }
                2 => {
                    ui.label(RichText::new(t!("Proposed for this engine. They can all be changed afterwards on the drawing.")).size(12.5).color(muted()));
                    ui.add_space(6.0);
                    egui::Grid::new("wizard_dims").num_columns(2).spacing(vec2(24.0, 6.0)).show(ui, |ui| {
                        for (dim, si) in &mut w.dims {
                            let (k, u) = unit(*dim);
                            let (lo, hi) = dim.range();
                            let mut v = *si * k;
                            ui.label(dim_label(*dim, w.layout));
                            let speed = if *dim == Dim::Plenum { 0.05 } else { 1.0 };
                            let decimals = if *dim == Dim::Plenum { 2 } else { 0 };
                            if ui.add(crate::ui_kit::num_field(&mut v).range(lo * k..=hi * k).speed(speed).max_decimals(decimals).suffix(format!(" {u}"))).changed() {
                                *si = v / k;
                            }
                            ui.end_row();
                        }
                    });
                    ui.add_space(6.0);
                    if ui.add_enabled(w.dims != w.suggested, egui::Button::new(t!("Back to the proposed values"))).clicked() {
                        w.dims = w.suggested.clone();
                    }
                }
                _ => match &w.built {
                    Some(Ok(new)) => {
                        crate::blueprint::duct_preview(ui, new, vec2(ui.available_width(), 260.0));
                        ui.add_space(6.0);
                        summary(ui, &w, &self.cfg, new);
                    }
                    Some(Err(e)) => {
                        ui.colored_label(bad(), e);
                    }
                    None => {}
                },
            }
            let refusal = w.refusal(&self.cfg);
            ui.add_space(12.0);
            ui.horizontal(|ui| {
                if ui.button(t!("Cancel")).clicked() {
                    keep = false;
                }
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    let primary = |label: &str| egui::Button::new(RichText::new(label).font(strong(14.0)).color(bg())).fill(text());
                    if w.step + 1 < STEPS {
                        if ui.add_enabled(refusal.is_none(), primary(t!("Next"))).clicked() {
                            w.go(&self.cfg, w.step + 1);
                        }
                    } else {
                        let label = if w.extent == Extent::New { t!("Create") } else { t!("Replace") };
                        apply = ui.add_enabled(matches!(w.built, Some(Ok(_))), primary(label)).clicked();
                    }
                    if w.step > 0 && ui.button(t!("Back")).clicked() {
                        w.step -= 1;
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
