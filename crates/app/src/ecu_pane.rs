//! Control unit workspace (architecture §36.2): map editor, lambda history, loop panel.

use std::collections::VecDeque;

use eframe::egui::{self, Align2, Color32, Key, Pos2, Rect, RichText, Sense, Stroke, StrokeKind, pos2, vec2};
use egui_phosphor::regular as ic;
use egui_plot::{Line, Plot, PlotPoints};
use sim_audio::model::ModelCommand;
use sim_core::ecu::{EcuConfig, LambdaSensor, LoadAxis, LoopStatus, Map2, has_ignition, has_injection, least_speed_step, map_top, regular_speeds};
use sim_core::engine::snapshot::EcuSample;
use sim_core::{t, tf};

use crate::App;
use crate::theme::{accent, accent2, bad, card, good, line, muted, soft, strong, text, warn};
use crate::ui_kit::{fig, icon_button, instrument, row_with, section, text_button};

const RPM: f64 = 60.0 / std::f64::consts::TAU;

/// Map shown by the editor.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Which {
    /// Volumetric efficiency.
    #[default]
    Ve,
    /// Target λ.
    Lambda,
    /// Spark advance.
    Advance,
    /// Learned correction (read only).
    Learned,
}

impl Which {
    const ALL: [Which; 4] = [Which::Ve, Which::Lambda, Which::Advance, Which::Learned];

    fn label(self) -> &'static str {
        match self {
            Which::Ve => t!("Volumetric efficiency"),
            Which::Lambda => t!("Target λ"),
            Which::Advance => t!("Advance"),
            Which::Learned => t!("Learned"),
        }
    }

    fn tip(self) -> &'static str {
        match self {
            Which::Ve => t!("Inducted air, in % of the displacement at manifold density: sets the fuel quantity"),
            Which::Lambda => t!("Mixture aimed at: 1 stoichiometric, below 1 rich, above 1 lean"),
            Which::Advance => t!("Spark advance, degrees before TDC"),
            Which::Learned => t!("What the sensor has learned, in % of fuel added (read only)"),
        }
    }

    /// Display factor, decimals, step of the + and − keys (displayed), bounds (displayed).
    fn scale(self) -> (f64, usize, f64, [f64; 2]) {
        match self {
            Which::Ve => (100.0, 0, 1.0, [1.0, 300.0]),
            Which::Lambda => (1.0, 2, 0.01, [0.5, 2.0]),
            Which::Advance => (1f64.to_degrees(), 1, 0.5, [-20.0, 60.0]),
            Which::Learned => (100.0, 1, 1.0, [-50.0, 50.0]),
        }
    }

    pub(crate) fn of(self, e: &EcuConfig) -> &Map2 {
        match self {
            Which::Ve => &e.ve,
            Which::Lambda => &e.lambda,
            Which::Advance => &e.advance,
            Which::Learned => &e.learned,
        }
    }

    pub(crate) fn of_mut(self, e: &mut EcuConfig) -> &mut Map2 {
        match self {
            Which::Ve => &mut e.ve,
            Which::Lambda => &mut e.lambda,
            Which::Advance => &mut e.advance,
            Which::Learned => &mut e.learned,
        }
    }
}

/// Block of cells: rows (loads) and columns (speeds), both ends included.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Block {
    /// Cell where the selection started.
    pub from: [usize; 2],
    /// Its other corner.
    pub to: [usize; 2],
}

impl Block {
    fn rows(&self) -> std::ops::RangeInclusive<usize> {
        self.from[0].min(self.to[0])..=self.from[0].max(self.to[0])
    }
    fn cols(&self) -> std::ops::RangeInclusive<usize> {
        self.from[1].min(self.to[1])..=self.from[1].max(self.to[1])
    }
    fn cells(&self) -> impl Iterator<Item = (usize, usize)> + '_ {
        self.rows().flat_map(|r| self.cols().map(move |c| (r, c)))
    }
    fn contains(&self, r: usize, c: usize) -> bool {
        self.rows().contains(&r) && self.cols().contains(&c)
    }
}

/// Applies `f` to the selected nodes, within `[lo, hi]`.
fn change(m: &mut Map2, b: &Block, [lo, hi]: [f64; 2], f: impl Fn(f64) -> f64) {
    for (r, c) in b.cells() {
        let k = m.index(r, c);
        let v = &mut m.values_mut()[k];
        *v = f(*v).clamp(lo, hi);
    }
}

/// Fills the block from its four corners, linear in speed and load.
fn interpolate(m: &mut Map2, b: &Block) {
    let (rows, cols) = (b.rows(), b.cols());
    let (r0, r1, c0, c1) = (*rows.start(), *rows.end(), *cols.start(), *cols.end());
    let corner = |r, c| m.values()[m.index(r, c)];
    let q = [corner(r0, c0), corner(r0, c1), corner(r1, c0), corner(r1, c1)];
    let part = |a: &[f64], i: usize, i0: usize, i1: usize| if i1 > i0 { (a[i] - a[i0]) / (a[i1] - a[i0]) } else { 0.0 };
    let new: Vec<(usize, f64)> = b
        .cells()
        .map(|(r, c)| {
            let (y, x) = (part(m.loads(), r, r0, r1), part(m.speeds(), c, c0, c1));
            (m.index(r, c), (q[0] * (1.0 - x) + q[1] * x) * (1.0 - y) + (q[2] * (1.0 - x) + q[3] * x) * y)
        })
        .collect();
    new.into_iter().for_each(|(k, v)| m.values_mut()[k] = v);
}

/// Moves every selected node half way to the mean of its neighbours.
fn smooth(m: &mut Map2, b: &Block) {
    let (nr, nc) = (m.loads().len(), m.speeds().len());
    let new: Vec<(usize, f64)> = b
        .cells()
        .map(|(r, c)| {
            let mut v = Vec::new();
            if r > 0 { v.push((r - 1, c)) }
            if r + 1 < nr { v.push((r + 1, c)) }
            if c > 0 { v.push((r, c - 1)) }
            if c + 1 < nc { v.push((r, c + 1)) }
            let k = m.index(r, c);
            let mean = v.iter().map(|&(r, c)| m.values()[m.index(r, c)]).sum::<f64>() / v.len().max(1) as f64;
            (k, if v.is_empty() { m.values()[k] } else { 0.5 * (m.values()[k] + mean) })
        })
        .collect();
    new.into_iter().for_each(|(k, v)| m.values_mut()[k] = v);
}

/// A sample of the lambda history.
#[derive(Debug, Clone, Copy)]
struct Past {
    t: f64,
    lambda: f64,
    target: f64,
    correction: f64,
    learned: f64,
}

/// Length of the lambda history, s.
const PAST: f64 = 30.0;
/// Points of the trail of the operating point.
const TRAIL: usize = 90;

/// What the workspace remembers.
#[derive(Default)]
pub struct EcuUi {
    which: Which,
    select: Option<Block>,
    /// Value being typed.
    typing: Option<String>,
    /// Header being typed: speed axis, index, text.
    axis: Option<(bool, usize, String)>,
    undo: Vec<EcuConfig>,
    redo: Vec<EcuConfig>,
    trail: VecDeque<[f64; 2]>,
    past: Vec<VecDeque<Past>>,
    /// Speed step being dragged, rpm.
    step: Option<f64>,
    /// Load step being dragged, in %.
    load_pct: Option<f64>,
    relief: bool,
    turn: f32,
}

impl EcuUi {
    /// Follows the telemetry; called at every image.
    pub fn sample(&mut self, time: f64, omega: f64, s: Option<&EcuSample>) {
        let Some(s) = s else {
            self.trail.clear();
            self.past.clear();
            return;
        };
        if self.trail.back().is_none_or(|p| p[0] != omega || p[1] != s.load) {
            self.trail.push_back([omega, s.load]);
            while self.trail.len() > TRAIL {
                self.trail.pop_front();
            }
        }
        self.past.resize(s.banks.len(), VecDeque::new());
        let learned = s.learned.at(omega, s.load);
        for (h, b) in self.past.iter_mut().zip(&s.banks) {
            match h.back() {
                Some(p) if time < p.t => h.clear(),
                Some(p) if time - p.t < 0.02 => continue,
                _ => {}
            }
            h.push_back(Past { t: time, lambda: b.lambda, target: b.target, correction: b.correction, learned });
            while h.front().is_some_and(|p| time - p.t > PAST) {
                h.pop_front();
            }
        }
    }

    /// Keeps `e` for undo, before a change made elsewhere.
    pub fn remember(&mut self, e: &EcuConfig) {
        self.undo.push(e.clone());
        self.redo.clear();
    }

    /// The map on screen and its display factor.
    pub fn shown(&self) -> (Which, f64) {
        (self.which, self.which.scale().0)
    }

    /// Another engine: nothing of the previous one is left.
    pub fn forget(&mut self) {
        *self = EcuUi { which: self.which, relief: self.relief, turn: self.turn, ..EcuUi::default() };
    }
}

/// Colour of a value between the smallest and the largest of its map: blue, green, yellow, red.
fn heat(x: f64) -> Color32 {
    const C: [[f32; 3]; 5] = [[45.0, 85.0, 170.0], [35.0, 140.0, 150.0], [70.0, 155.0, 80.0], [200.0, 165.0, 50.0], [195.0, 70.0, 55.0]];
    let x = x.clamp(0.0, 1.0) as f32 * 4.0;
    let i = (x as usize).min(3);
    let f = x - i as f32;
    let c: [u8; 3] = std::array::from_fn(|k| (C[i][k] + (C[i + 1][k] - C[i][k]) * f) as u8);
    Color32::from_rgb(c[0], c[1], c[2])
}

fn range(m: &Map2) -> (f64, f64) {
    m.values().iter().fold((f64::MAX, f64::MIN), |(a, b), &v| (a.min(v), b.max(v)))
}

/// Place of `x` among the nodes of an axis, in node numbers (fractional).
fn place(axis: &[f64], x: f64) -> f64 {
    let n = axis.len();
    if n < 2 {
        return 0.0;
    }
    let i = axis.partition_point(|&a| a <= x).clamp(1, n - 1) - 1;
    i as f64 + ((x - axis[i]) / (axis[i + 1] - axis[i])).clamp(0.0, 1.0)
}

fn status_text(s: LoopStatus) -> (&'static str, Color32) {
    match s {
        LoopStatus::Off => (t!("off (loop)"), muted()),
        LoopStatus::SensorCold => (t!("sensor heating"), warn()),
        LoopStatus::Cranking => (t!("engine too slow"), muted()),
        LoopStatus::FuelCut => (t!("overrun fuel cut"), warn()),
        LoopStatus::NoSpark => (t!("ignition cut"), warn()),
        LoopStatus::Misfire => (t!("misfires"), bad()),
        LoopStatus::OutOfRange => (t!("target out of the sensor's range"), warn()),
        LoopStatus::Active => (t!("active"), good()),
    }
}

impl App {
    /// Sends the maps and settings to the engine, keeping the previous ones for undo.
    pub(crate) fn edit_ecu(&mut self, new: EcuConfig) {
        if new == self.cfg.ecu || new.check().is_err() {
            return;
        }
        self.ecu_ui.undo.push(std::mem::replace(&mut self.cfg.ecu, new));
        if self.ecu_ui.undo.len() > 100 {
            self.ecu_ui.undo.remove(0);
        }
        self.ecu_ui.redo.clear();
        self.send(ModelCommand::Ecu(Box::new(self.cfg.ecu.clone())));
    }

    fn undo_ecu(&mut self, redo: bool) {
        let u = &mut self.ecu_ui;
        let (from, to) = if redo { (&mut u.redo, &mut u.undo) } else { (&mut u.undo, &mut u.redo) };
        if let Some(e) = from.pop() {
            to.push(std::mem::replace(&mut self.cfg.ecu, e));
            self.send(ModelCommand::Ecu(Box::new(self.cfg.ecu.clone())));
        }
    }

    fn ecu_sample(&self) -> Option<&EcuSample> {
        self.telemetry.as_ref().and_then(|t| t.snapshot.ecu.as_ref())
    }

    /// Map editor.
    pub(crate) fn pane_ecu_maps(&mut self, ui: &mut egui::Ui) {
        if !has_ignition(&self.cfg) {
            ui.label(t!("The maps are for spark-ignition engines: this one is a diesel or is not fired."));
            return;
        }
        let inject = has_injection(&self.cfg);
        if !inject {
            self.ecu_ui.which = Which::Advance;
        }
        let which = self.ecu_ui.which;
        let (k, prec, step, bounds) = which.scale();
        let mut e = self.cfg.ecu.clone();
        if let Some(s) = self.ecu_sample().filter(|s| s.learned.same_axes(&e.ve)) {
            e.learned = (*s.learned).clone();
        }
        let shown = e.clone();
        let writable = which != Which::Learned;
        let si = [bounds[0] / k, bounds[1] / k];
        let mut undo = None;
        ui.horizontal_wrapped(|ui| {
            ui.spacing_mut().item_spacing.x = 3.0;
            for w in Which::ALL {
                let on = inject || w == Which::Advance;
                ui.add_enabled_ui(on, |ui| {
                    let tip = if on { w.tip() } else { t!("This engine has no electronic injectors") };
                    if text_button(ui, w.label(), tip, which == w).clicked() {
                        self.ecu_ui.which = w;
                        self.ecu_ui.typing = None;
                    }
                });
            }
            ui.separator();
            if let Some(b) = self.ecu_ui.select.filter(|_| writable) {
                let m = which.of_mut(&mut e);
                let at = m.index(b.from[0].min(m.loads().len() - 1), b.from[1].min(m.speeds().len() - 1));
                let mut v = m.values()[at] * k;
                if ui.add(crate::ui_kit::num_field(&mut v).range(bounds[0]..=bounds[1]).speed(step * 0.2).fixed_decimals(prec)).on_hover_text(t!("Value of the selected cells. A number can also be typed in the map, then Enter.")).changed() {
                    change(m, &b, si, |_| v / k);
                }
                if icon_button(ui, ic::MINUS, t!("Decrease (− key)"), false).clicked() {
                    change(m, &b, si, |x| x - step / k);
                }
                if icon_button(ui, ic::PLUS, t!("Increase (+ key)"), false).clicked() {
                    change(m, &b, si, |x| x + step / k);
                }
                if icon_button(ui, ic::GRID_NINE, t!("Interpolate between the corners of the selection"), false).clicked() {
                    interpolate(m, &b);
                }
                if icon_button(ui, ic::WAVE_SINE, t!("Smooth the selection"), false).clicked() {
                    smooth(m, &b);
                }
                ui.separator();
            }
            if icon_button(ui, ic::ARROW_U_UP_LEFT, t!("Undo (Ctrl+Z)"), false).clicked() {
                undo = Some(false);
            }
            if icon_button(ui, ic::ARROW_U_UP_RIGHT, t!("Redo (Ctrl+Y)"), false).clicked() {
                undo = Some(true);
            }
            if icon_button(ui, ic::MOUNTAINS, t!("Relief view (drag to turn)"), self.ecu_ui.relief).clicked() {
                self.ecu_ui.relief = !self.ecu_ui.relief;
            }
        });
        if !self.cfg.ecu.enabled {
            ui.horizontal(|ui| {
                ui.colored_label(warn(), format!("{}  {}", ic::INFO, t!("The engine still follows the ideal control.")));
                if ui.button(t!("Enable the maps")).clicked() {
                    e.enabled = true;
                }
            });
        }
        ui.add_space(4.0);
        let point = self.ecu_sample().map(|s| (self.telemetry.as_ref().unwrap().snapshot.omega, s.load));
        let rect = ui.available_rect_before_wrap();
        if self.ecu_ui.relief {
            relief(ui, rect, which.of(&e), point, &mut self.ecu_ui.turn);
        } else {
            // Many columns: they keep a readable width, and the map scrolls.
            let width = HEAD_W + 4.0 + LEAST_CELL * e.ve.speeds().len() as f32;
            let st = &mut self.ecu_ui;
            let asked = if width > rect.width() {
                let area = egui::ScrollArea::horizontal().id_salt("map columns").scroll_source(egui::scroll_area::ScrollSource { drag: egui::scroll_area::DragScroll::Never, ..Default::default() });
                area.show(ui, |ui| {
                    let (r, _) = ui.allocate_exact_size(vec2(width, rect.height() - 12.0), Sense::hover());
                    grid(ui, r, st, which, &mut e, point, writable)
                })
                .inner
            } else {
                grid(ui, rect, st, which, &mut e, point, writable)
            };
            undo = asked.or(undo);
        }
        if let Some(r) = undo {
            return self.undo_ecu(r);
        }
        if e != shown {
            // The learned map belongs to the engine.
            e.learned = self.cfg.ecu.learned.resampled(e.ve.speeds(), e.ve.loads());
            self.edit_ecu(e);
        }
    }

    /// λ, target and corrections over time.
    pub(crate) fn pane_ecu_history(&mut self, ui: &mut egui::Ui) {
        if !has_injection(&self.cfg) {
            ui.label(RichText::new(t!("No sensor: this engine has no electronic injectors.")).color(muted()));
            return;
        }
        if self.ecu_ui.past.iter().all(|h| h.is_empty()) {
            ui.label(RichText::new(t!("Enable the maps to see the sensor.")).color(muted()));
            return;
        }
        let end = self.ecu_ui.past.iter().filter_map(|h| h.back()).map(|p| p.t).fold(0.0, f64::max);
        let tone = [accent(), good(), crate::theme::data::SERIES_VIOLET, warn()];
        let h = ui.available_height();
        let curve = |h: &VecDeque<Past>, f: &dyn Fn(&Past) -> f64| -> PlotPoints<'static> { h.iter().map(|p| [p.t - end, f(p)]).collect::<Vec<_>>().into() };
        let link = ui.scope_id().with("lambda time");
        let many = self.ecu_ui.past.len() > 1;
        let name = |s: &str, k: usize| if many { format!("{s} {}", k + 1) } else { s.to_string() };
        let plot = |id: &str, height: f32| Plot::new(id.to_string()).grid_color(crate::theme::edge()).height(height).link_axis(link, [true, false]).legend(egui_plot::Legend::default()).y_axis_min_width(42.0).allow_scroll(false);
        plot("lambda", h * 0.56).include_y(0.95).include_y(1.05).show(ui, |pl| {
            for (k, h) in self.ecu_ui.past.iter().enumerate() {
                if k == 0 {
                    pl.line(Line::new(t!("target λ"), curve(h, &|p| p.target)).color(soft()).width(1.2_f32));
                }
                // The scale stays readable during a fuel cut.
                pl.line(Line::new(name(t!("sensor λ"), k), curve(h, &|p| p.lambda.min(1.6))).color(tone[k % 4]).width(1.8_f32));
            }
        });
        plot("correction", h * 0.44 - 4.0).x_axis_label(t!("Time (s)")).include_y(-5.0).include_y(5.0).show(ui, |pl| {
            for (k, h) in self.ecu_ui.past.iter().enumerate() {
                pl.line(Line::new(name(t!("correction (%)"), k), curve(h, &|p| 100.0 * p.correction)).color(tone[k % 4]).width(1.8_f32));
                if k == 0 {
                    pl.line(Line::new(t!("learned (%)"), curve(h, &|p| 100.0 * p.learned)).color(accent2()).width(1.4_f32));
                }
            }
        });
    }

    /// State of the unit, switches and actions.
    pub(crate) fn pane_ecu_control(&mut self, ui: &mut egui::Ui) {
        if !has_ignition(&self.cfg) {
            ui.label(RichText::new(t!("No effect on this engine.")).color(muted()));
            return;
        }
        let inject = has_injection(&self.cfg);
        let mut e = self.cfg.ecu.clone();
        let sample = self.ecu_sample().cloned();
        let snap = self.telemetry.as_ref().map(|t| (t.snapshot.omega, t.snapshot.advance_deg));
        let third = ((ui.available_width() - 16.0) / 3.0).max(64.0);
        ui.horizontal(|ui| {
            let axis = if e.load_axis == LoadAxis::Pressure { ("kPa", 1e-3, t!("Intake press.")) } else { ("%", 100.0, t!("Throttle")) };
            instrument(ui, t!("Speed"), &fig(snap.map_or(f64::NAN, |s| s.0 * RPM), 5, 0), t!("rpm"), None, third);
            instrument(ui, axis.2, &fig(sample.as_ref().map_or(f64::NAN, |s| s.load * axis.1), 3, 0), axis.0, None, third);
            instrument(ui, t!("Advance"), &fig(snap.map_or(f64::NAN, |s| s.1), 4, 1), "°", None, third);
        });
        ui.add_space(4.0);
        let switch = |ui: &mut egui::Ui, icon, label, v: &mut bool, tip: &str| {
            row_with(ui, Some(icon), label, |ui| {
                ui.checkbox(v, "");
            })
            .on_hover_text(tip);
        };
        switch(ui, ic::CIRCUITRY, t!("Maps enabled"), &mut e.enabled, t!("The engine follows the maps. Otherwise: ideal control, as before."));
        row_with(ui, Some(ic::ARROWS_VERTICAL), t!("Load axis"), |ui| {
            for (a, label, tip) in [
                (LoadAxis::Pressure, t!("Pressure"), t!("Intake pressure: the usual choice, needed with a turbocharger")),
                (LoadAxis::Throttle, t!("Throttle"), t!("Throttle opening: for individual throttles, without a plenum")),
            ] {
                if ui.selectable_label(e.load_axis == a, label).on_hover_text(tip).clicked() && e.load_axis != a {
                    // Other axis, other maps: start again from an estimate, with the same settings.
                    let new = EcuConfig::estimate(&self.cfg, a);
                    e = EcuConfig { load_axis: a, ve: new.ve, lambda: new.lambda, advance: new.advance, learned: new.learned, ..e.clone() };
                }
            }
        });
        // The columns: a calibration under way writes in the present ones.
        let top = map_top(&self.cfg);
        let idle = !self.calibration.as_ref().is_some_and(crate::calibration::Calibration::is_running);
        row_with(ui, Some(ic::ARROWS_HORIZONTAL), t!("Speed step"), |ui| {
            ui.add_enabled_ui(idle, |ui| {
                let mut rpm = self.ecu_ui.step.unwrap_or(e.speed_step * RPM);
                let least = least_speed_step(top) * RPM;
                let r = ui.add(crate::ui_kit::num_field(&mut rpm).range(least..=2000.0).speed(5.0).fixed_decimals(0).suffix(t!(" rpm")));
                if r.changed() {
                    self.ecu_ui.step = Some((rpm / 10.0).round() * 10.0);
                }
                // At the end of a drag only: each change interpolates the maps again.
                if !r.dragged() && let Some(rpm) = self.ecu_ui.step.take() {
                    e.set_speed_step(rpm / RPM, top);
                }
                let regular = regular_speeds(top, e.speed_step);
                let even = regular.len() == e.ve.speeds().len() && regular.iter().zip(e.ve.speeds()).all(|(a, b)| (a - b).abs() * RPM < 1.0);
                if !even && ui.button(t!("Even out")).on_hover_text(t!("The columns do not follow this step: puts them back on it")).clicked() {
                    e.set_speed_step(e.speed_step, top);
                }
            });
        })
        .on_hover_text(t!("Speed between two columns of the maps, up to the rev limiter. The values are interpolated onto the new columns."));
        row_with(ui, Some(ic::ARROWS_VERTICAL), t!("Load step"), |ui| {
            ui.add_enabled_ui(idle, |ui| {
                let mut pct = self.ecu_ui.load_pct.unwrap_or(e.load_step * 100.0);
                let r = ui.add(crate::ui_kit::num_field(&mut pct).range(1.0..=25.0).speed(0.1).fixed_decimals(1).suffix("%"));
                if r.changed() {
                    self.ecu_ui.load_pct = Some(pct);
                }
                // At the end of a drag only, as the speed step.
                if !r.dragged() && let Some(p) = self.ecu_ui.load_pct.take() {
                    e.set_load_step(&self.cfg, p * 1e-2);
                }
            });
        })
        .on_hover_text(t!("Share of the full load between two rows of the maps: the values are interpolated onto the new rows."));
        let mut learned_reset = false;
        if inject {
            switch(ui, ic::ARROWS_CLOCKWISE, t!("Lambda correction"), &mut e.closed_loop, t!("The sensor corrects the injection continuously"));
            switch(ui, ic::GRADUATION_CAP, t!("Learning"), &mut e.learning, t!("At a steady point, the correction slowly moves into the “Learned” map"));
            row_with(ui, Some(ic::BROADCAST), t!("Sensor"), |ui| {
                ui.selectable_value(&mut e.sensor, LambdaSensor::Wideband, t!("Wideband")).on_hover_text(t!("Measures λ"));
                ui.selectable_value(&mut e.sensor, LambdaSensor::Switching, t!("Switching")).on_hover_text(t!("Only tells rich from lean around λ = 1"));
            });
            if let Some(s) = &sample {
                ui.add_space(6.0);
                section(ui, t!("Loop"));
                for (k, b) in s.banks.iter().enumerate() {
                    let (state, col) = status_text(b.status);
                    let read = if e.sensor == LambdaSensor::Wideband { format!("λ {}", if b.lambda > 3.0 { t!("air").to_string() } else { format!("{:.3}", b.lambda) }) } else { format!("{:.2} V", b.voltage) };
                    let tip = tf!("Sensor in “{}” (cylinders {})", b.pipe, b.cylinders.iter().map(|c| (c + 1).to_string()).collect::<Vec<_>>().join(", "));
                    row_with(ui, Some(ic::WAVEFORM), &if s.banks.len() > 1 { tf!("Sensor {}", k + 1) } else { t!("Reading").to_string() }, |ui| {
                        ui.label(RichText::new(format!("{read}   {:+.1} %", 100.0 * b.correction)).font(strong(13.5)));
                    })
                    .on_hover_text(tip);
                    row_with(ui, Some(ic::CIRCLE_HALF), t!("State"), |ui| {
                        ui.colored_label(col, state);
                    });
                    if b.correction.abs() > 0.98 * e.limit {
                        ui.colored_label(bad(), format!("{}  {}", ic::WARNING, t!("Correction at its limit: the volumetric efficiency map is too far off here.")));
                    }
                }
                let (w, duty) = s.injection;
                row_with(ui, Some(ic::DROP), t!("Injection"), |ui| {
                    ui.label(format!("{:.2} ms · {:.0} %", w * 1e3, duty * 100.0));
                })
                .on_hover_text(t!("Opening time of the injector, and share of the cycle"));
                if duty > 0.9 {
                    ui.colored_label(bad(), format!("{}  {}", ic::WARNING, t!("Injectors open almost all the time: too small for this speed.")));
                }
                ui.add_space(4.0);
                ui.horizontal_wrapped(|ui| {
                    if ui.button(format!("{}  {}", ic::CHECK, t!("Merge into the map"))).on_hover_text(t!("Multiplies the volumetric efficiency by what was learned, then clears it")).clicked() {
                        let l = s.learned.resampled(e.ve.speeds(), e.ve.loads());
                        e.ve.values_mut().iter_mut().zip(l.values()).for_each(|(v, l)| *v *= 1.0 + l);
                        learned_reset = true;
                    }
                    if ui.button(format!("{}  {}", ic::ERASER, t!("Clear learned"))).clicked() {
                        learned_reset = true;
                    }
                });
            }
        } else {
            ui.add_space(4.0);
            ui.label(RichText::new(t!("This engine has no electronic injectors: only the advance map acts.")).color(muted()));
        }
        ui.add_space(4.0);
        ui.small(RichText::new(t!("Gains, limits and response times: Configuration, Control unit group.")).color(muted()));
        if e != self.cfg.ecu {
            self.edit_ecu(e);
        }
        if learned_reset {
            let mut zero = self.cfg.ecu.ve.clone();
            zero.values_mut().fill(0.0);
            self.cfg.ecu.learned = zero.clone();
            self.send(ModelCommand::EcuLearned(zero));
        }
    }
}

/// Width of the load headers, and least width of a cell, for its value to stay readable.
const HEAD_W: f32 = 52.0;
const LEAST_CELL: f32 = 26.0;

/// The table: headers, cells, operating point, mouse and keyboard. Returns an undo (`false`) or redo request.
fn grid(ui: &mut egui::Ui, rect: Rect, st: &mut EcuUi, which: Which, e: &mut EcuConfig, point: Option<(f64, f64)>, writable: bool) -> Option<bool> {
    let (k, prec, step, bounds) = which.scale();
    let si = [bounds[0] / k, bounds[1] / k];
    let (nr, nc) = (e.ve.loads().len(), e.ve.speeds().len());
    let (head_w, head_h) = (HEAD_W, 22.0);
    let area = Rect::from_min_max(rect.min + vec2(head_w, 0.0), rect.max - vec2(4.0, head_h + 16.0));
    let cell = vec2(area.width() / nc as f32, area.height() / nr as f32);
    if cell.x < 8.0 || cell.y < 6.0 {
        return None;
    }
    // Largest load on top.
    let cell_rect = |r: usize, c: usize| Rect::from_min_size(area.min + vec2(c as f32 * cell.x, (nr - 1 - r) as f32 * cell.y), cell);
    let hit = |p: Pos2| {
        let q = (p - area.min) / cell;
        [nr - 1 - (q.y.max(0.0) as usize).min(nr - 1), (q.x.max(0.0) as usize).min(nc - 1)]
    };
    let id = ui.scope_id().with("ecu grid");
    let resp = ui.interact(area, id, Sense::click_and_drag());
    let p = ui.painter_at(rect);
    if let Some(b) = &mut st.select {
        for v in [&mut b.from, &mut b.to] {
            *v = [v[0].min(nr - 1), v[1].min(nc - 1)];
        }
    }
    // A typed value goes to the cells it was typed in, before a click selects others.
    let commit = |st: &mut EcuUi, e: &mut EcuConfig| {
        if let (Some(v), Some(b)) = (st.typing.take().and_then(|s| s.parse::<f64>().ok()), st.select) {
            change(which.of_mut(e), &b, si, |_| v / k);
        }
    };
    if ui.input(|i| i.pointer.any_pressed()) {
        commit(st, e);
    }
    if let Some(q) = resp.interact_pointer_pos() {
        if ui.input(|i| i.pointer.primary_pressed()) {
            let c = hit(q);
            let extend = ui.input(|i| i.modifiers.shift);
            st.select = Some(Block { from: st.select.filter(|_| extend).map_or(c, |b| b.from), to: c });
            resp.request_focus();
        } else if resp.dragged()
            && let Some(b) = &mut st.select
        {
            b.to = hit(q);
        }
    }
    // A click elsewhere gives the keyboard back to the engine controls.
    if ui.input(|i| i.pointer.any_pressed()) && !resp.is_pointer_button_down_on() {
        resp.surrender_focus();
    }
    // Tab, like a click elsewhere, ends the typing.
    if !resp.has_focus() {
        commit(st, e);
    }
    let mut undo = None;
    if resp.has_focus() {
        ui.memory_mut(|m| m.set_focus_lock_filter(id, egui::EventFilter { tab: false, horizontal_arrows: true, vertical_arrows: true, escape: true }));
        for ev in ui.input(|i| i.events.clone()) {
            let Some(b) = st.select else { break };
            match ev {
                egui::Event::Text(s) => {
                    for ch in s.chars() {
                        match ch {
                            '0'..='9' | '.' | ',' if writable => st.typing.get_or_insert_default().push(if ch == ',' { '.' } else { ch }),
                            '-' if writable && st.typing.is_none() && which == Which::Advance && ui.input(|i| i.modifiers.shift) => st.typing = Some("-".into()),
                            '+' | '-' if writable && st.typing.is_none() => {
                                let d = if ch == '+' { step } else { -step };
                                change(which.of_mut(e), &b, si, |x| x + d / k);
                            }
                            _ => {}
                        }
                    }
                }
                egui::Event::Key { key, pressed: true, modifiers, .. } => {
                    let go = |d: [i32; 2]| {
                        let q = [(b.to[0] as i32 + d[0]).clamp(0, nr as i32 - 1) as usize, (b.to[1] as i32 + d[1]).clamp(0, nc as i32 - 1) as usize];
                        Some(Block { from: if modifiers.shift { b.from } else { q }, to: q })
                    };
                    let mut enter = |st: &mut EcuUi| commit(st, e);
                    match key {
                        Key::Enter => enter(st),
                        Key::Escape if st.typing.is_some() => st.typing = None,
                        Key::Escape => resp.surrender_focus(),
                        Key::Backspace => {
                            st.typing = st.typing.take().and_then(|mut s| { s.pop(); (!s.is_empty()).then_some(s) });
                        }
                        Key::ArrowUp => { enter(st); st.select = go([1, 0]) }
                        Key::ArrowDown => { enter(st); st.select = go([-1, 0]) }
                        Key::ArrowLeft => { enter(st); st.select = go([0, -1]) }
                        Key::ArrowRight => { enter(st); st.select = go([0, 1]) }
                        Key::Z if modifiers.command => undo = Some(modifiers.shift),
                        Key::Y if modifiers.command => undo = Some(true),
                        Key::A if modifiers.command => st.select = Some(Block { from: [0, 0], to: [nr - 1, nc - 1] }),
                        _ => {}
                    }
                }
                _ => {}
            }
        }
    }
    // Cells.
    let m = which.of(e);
    let (lo, hi) = if which == Which::Learned { (-0.15, 0.15) } else { range(m) };
    let font = crate::theme::font((cell.y * 0.5).min(cell.x * 0.32).clamp(7.0, 14.0));
    for r in 0..nr {
        for c in 0..nc {
            let q = cell_rect(r, c).shrink(0.75);
            let v = m.values()[m.index(r, c)];
            let on = st.select.is_some_and(|b| b.contains(r, c));
            let fill = heat(if hi - lo > 1e-9 { (v - lo) / (hi - lo) } else { 0.45 });
            p.rect_filled(q, 2.0, if on { fill } else { fill.gamma_multiply(0.72) });
            let s = match &st.typing {
                Some(s) if on => format!("{s}▏"),
                _ => format!("{:.prec$}", v * k + 0.0),
            };
            p.text(q.center(), Align2::CENTER_CENTER, s, font.clone(), crate::theme::data::MARK);
        }
    }
    if let Some(b) = st.select {
        let q = cell_rect(*b.rows().end(), *b.cols().start()).union(cell_rect(*b.rows().start(), *b.cols().end()));
        p.rect_stroke(q, 3.0, Stroke::new(2.0_f32, if resp.has_focus() { crate::theme::data::MARK } else { soft() }), StrokeKind::Inside);
    }
    // Headers, changed by a double click.
    let (lk, lp) = if e.load_axis == LoadAxis::Pressure { (1e-3, 0) } else { (100.0, 0) };
    let mut axes: Option<(Vec<f64>, Vec<f64>)> = None;
    for (speed, n) in [(false, nr), (true, nc)] {
        for i in 0..n {
            let q = if speed { Rect::from_min_size(pos2(area.min.x + i as f32 * cell.x, area.max.y), vec2(cell.x, head_h)) } else { Rect::from_min_size(pos2(rect.min.x, area.min.y + (nr - 1 - i) as f32 * cell.y), vec2(head_w, cell.y)) };
            let (axis, k, prec) = if speed { (e.ve.speeds(), RPM, 0) } else { (e.ve.loads(), lk, lp) };
            let r = ui.interact(q, id.with((speed, i)), Sense::click());
            if let Some((_, _, s)) = st.axis.as_mut().filter(|a| a.0 == speed && a.1 == i) {
                let edit = ui.put(q.shrink(1.0), egui::TextEdit::singleline(s).align(Align2::CENTER_CENTER).margin(vec2(1.0, 1.0)));
                if edit.lost_focus() {
                    let mut v = axis.to_vec();
                    let given_up = ui.input(|i| i.key_pressed(Key::Escape));
                    if let Some(x) = s.replace(',', ".").parse::<f64>().ok().filter(|_| !given_up) {
                        v[i] = x / k;
                        v.sort_by(f64::total_cmp);
                        axes = Some(if speed { (v, e.ve.loads().to_vec()) } else { (e.ve.speeds().to_vec(), v) });
                    }
                    st.axis = None;
                } else {
                    edit.request_focus();
                }
                continue;
            }
            let near = point.is_some_and(|(w, l)| place(axis, if speed { w } else { l }).round() as usize == i);
            p.text(q.center(), Align2::CENTER_CENTER, format!("{:.prec$}", axis[i] * k), crate::theme::font(font.size.min(12.0)), if near { accent() } else if r.hovered() { text() } else { soft() });
            if r.double_clicked() {
                st.axis = Some((speed, i, format!("{:.prec$}", axis[i] * k)));
                resp.surrender_focus();
            }
            let axis = axis.to_vec();
            let mut set = |v: Vec<f64>| axes = Some(if speed { (v, e.ve.loads().to_vec()) } else { (e.ve.speeds().to_vec(), v) });
            r.on_hover_text(t!("Double click: change this value. Right click: add or remove.")).context_menu(|ui| {
                if ui.add_enabled(axis.len() < sim_core::ecu::map::MAX_AXIS, egui::Button::new(t!("Add a row or column after"))).clicked() {
                    let mut v = axis.clone();
                    let x = if i + 1 < v.len() { 0.5 * (v[i] + v[i + 1]) } else { 2.0 * v[i] - v[i - 1] };
                    v.insert(i + 1, x);
                    set(v);
                    ui.close();
                }
                if ui.add_enabled(axis.len() > 2, egui::Button::new(t!("Remove"))).clicked() {
                    let mut v = axis.clone();
                    v.remove(i);
                    set(v);
                    ui.close();
                }
            });
        }
    }
    p.text(pos2(area.center().x, rect.max.y), Align2::CENTER_BOTTOM, t!("Speed (rpm)"), crate::theme::font(11.0), muted());
    p.text(pos2(rect.min.x + 2.0, rect.max.y), Align2::LEFT_BOTTOM, if e.load_axis == LoadAxis::Pressure { "kPa" } else { t!("Throttle %") }, crate::theme::font(11.0), muted());
    if let Some((s, l)) = axes.filter(|(s, l)| Map2::new(s.clone(), l.clone(), vec![0.0; s.len() * l.len()]).is_ok() && s[0] > 0.0 && l[0] > 0.0) {
        e.set_axes(&s, &l);
    }
    // Trail and operating point, between the centres of the cells.
    let at = |w: f64, l: f64| {
        let (x, y) = (place(e.ve.speeds(), w), place(e.ve.loads(), l));
        pos2(area.min.x + (x as f32 + 0.5) * cell.x, area.max.y - (y as f32 + 0.5) * cell.y)
    };
    let n = st.trail.len();
    for (i, (a, b)) in st.trail.iter().zip(st.trail.iter().skip(1)).enumerate() {
        p.line_segment([at(a[0], a[1]), at(b[0], b[1])], Stroke::new(1.5_f32, crate::theme::data::MARK.gamma_multiply(0.6 * i as f32 / n as f32)));
    }
    if let Some((w, l)) = point {
        let c = at(w, l);
        p.circle(c, 6.0, crate::theme::data::SHADE_LIGHT, Stroke::new(2.0_f32, crate::theme::data::MARK));
        p.circle_filled(c, 2.0, crate::theme::data::MARK);
        ui.ctx().request_repaint_after(std::time::Duration::from_millis(33));
    }
    undo
}

/// The map as a surface seen from above one corner.
fn relief(ui: &mut egui::Ui, rect: Rect, m: &Map2, point: Option<(f64, f64)>, turn: &mut f32) {
    let resp = ui.interact(rect, ui.scope_id().with("relief"), Sense::drag());
    *turn += resp.drag_delta().x * 0.01;
    let p = ui.painter_at(rect);
    p.rect_filled(rect, 4.0, card());
    let (lo, hi) = range(m);
    let (nr, nc) = (m.loads().len(), m.speeds().len());
    let unit = |v: f64| if hi - lo > 1e-9 { ((v - lo) / (hi - lo)) as f32 } else { 0.5 };
    let (s, c) = (0.65 + *turn).sin_cos();
    let size = (rect.width() * 0.62).min(rect.height() * 0.95);
    // Node coordinates to the screen, and depth.
    let at = |x: f32, y: f32, z: f32| {
        let (x, y) = (x - 0.5, y - 0.5);
        let (u, v) = (x * c - y * s, x * s + y * c);
        (rect.center() + vec2(u * size, (-v * 0.45 - z * 0.42 + 0.21) * size), v)
    };
    let node = |r: usize, k: usize| (k as f32 / (nc - 1).max(1) as f32, r as f32 / (nr - 1).max(1) as f32, unit(m.values()[m.index(r, k)]));
    let mut faces: Vec<(f32, Vec<Pos2>, Color32)> = Vec::new();
    for r in 0..nr.saturating_sub(1) {
        for k in 0..nc.saturating_sub(1) {
            let q = [node(r, k), node(r, k + 1), node(r + 1, k + 1), node(r + 1, k)];
            let v = q.map(|(x, y, z)| at(x, y, z));
            faces.push((v.iter().map(|v| v.1).sum::<f32>(), v.iter().map(|v| v.0).collect(), heat(q.iter().map(|q| q.2 as f64).sum::<f64>() / 4.0)));
        }
    }
    // Farthest first.
    faces.sort_by(|a, b| b.0.total_cmp(&a.0));
    for (_, v, col) in faces {
        p.add(egui::Shape::convex_polygon(v, col.gamma_multiply(0.9), Stroke::new(0.8_f32, line())));
    }
    if let Some((w, l)) = point {
        let (x, y) = (place(m.speeds(), w) as f32 / (nc - 1).max(1) as f32, place(m.loads(), l) as f32 / (nr - 1).max(1) as f32);
        let (q, _) = at(x, y, unit(m.at(w, l)));
        p.circle(q, 6.0, crate::theme::data::SHADE_LIGHT, Stroke::new(2.0_f32, crate::theme::data::MARK));
    }
    for (x, y, s) in [(0.5, -0.1, t!("speed →")), (1.1, 0.5, t!("load →"))] {
        p.text(at(x, y, 0.0).0, Align2::CENTER_CENTER, s, crate::theme::font(12.0), soft());
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn map() -> Map2 {
        Map2::from_fn(&[100.0, 200.0, 400.0, 500.0], &[1.0, 2.0, 4.0], |_, _| 1.0)
    }

    #[test]
    fn selection_is_changed_interpolated_and_smoothed() {
        let mut m = map();
        let all = Block { from: [2, 3], to: [0, 0] };
        change(&mut m, &Block { from: [0, 1], to: [1, 2] }, [0.0, 5.0], |v| v + 9.0);
        assert_eq!((m.at(200.0, 1.0), m.at(400.0, 2.0), m.at(100.0, 1.0)), (5.0, 5.0, 1.0));
        // From the corners, linear in speed and load rather than in cell numbers.
        for (r, c, v) in [(0, 0, 1.0), (0, 3, 5.0), (2, 0, 4.0), (2, 3, 8.0)] {
            let k = m.index(r, c);
            m.values_mut()[k] = v;
        }
        interpolate(&mut m, &all);
        assert!((m.at(200.0, 1.0) - 2.0).abs() < 1e-12 && (m.at(100.0, 2.0) - 2.0).abs() < 1e-12 && (m.at(300.0, 3.0) - 5.0).abs() < 1e-12);
        let mut m = map();
        let k = m.index(1, 1);
        m.values_mut()[k] = 2.0;
        smooth(&mut m, &Block { from: [1, 1], to: [1, 1] });
        assert_eq!(m.values()[k], 1.5);
    }

    #[test]
    fn new_axes_keep_the_surfaces() {
        let cfg = crate::host::load_config(concat!(env!("CARGO_MANIFEST_DIR"), "/../../presets/inline4_4t_si.toml")).unwrap();
        let mut e = cfg.ecu.clone();
        let before = e.lambda.at(300.0, 60e3);
        let mut s = e.ve.speeds().to_vec();
        s.insert(3, 0.5 * (s[2] + s[3]));
        let l = e.ve.loads().to_vec();
        e.set_axes(&s, &l);
        assert!(Which::ALL.iter().all(|w| w.of(&e).speeds().len() == s.len()));
        assert!((e.lambda.at(300.0, 60e3) - before).abs() < 1e-12);
        assert!(e.check().is_ok());
    }
}
