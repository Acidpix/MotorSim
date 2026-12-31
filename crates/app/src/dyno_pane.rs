//! Automatic power-dyno sequence on the displayed engine: warm-up in the background, curve drawn as it is measured.

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, mpsc};

use eframe::egui::{self, Color32, RichText};
use egui_phosphor::regular as ic;
use egui_plot::{AxisHints, HPlacement, HoverPosition, Line, LineStyle, Plot, PlotPoints, Points, uniform_grid_spacer};
use sim_audio::engine_model::EngineModel;
use sim_audio::model::ModelCommand;
use sim_audio::runtime::{ModeKind, SpeedMode};
use sim_core::engine::EngineConfig;
use sim_core::engine::dyno::{DynoEnd, DynoPhase, DynoPoint, DynoRun};
use sim_core::{t, tf};

use crate::App;
use crate::theme::{accent, accent2, bad, edge, good, muted, soft, strong, text, warn};
use crate::ui_kit::{horsepower, icon_button, kw_and_ps, legend_chip, text_button};

/// Engine being warmed up on its own thread; given up when dropped.
struct Warming {
    rx: mpsc::Receiver<Result<Option<EngineModel>, String>>,
    cancel: Arc<AtomicBool>,
    /// Settings it is built with, see [`settings`].
    settings: String,
    /// The engine on show was already paused.
    paused: bool,
}

impl Drop for Warming {
    fn drop(&mut self) {
        self.cancel.store(true, Ordering::Relaxed);
    }
}

/// Sequence of the engine-load pane.
#[derive(Default)]
pub struct Dyno {
    warming: Option<Warming>,
    /// Sequence under way or last finished.
    run: Option<DynoRun>,
    /// Curve kept to compare.
    kept: Option<Arc<Vec<DynoPoint>>>,
    error: Option<String>,
}

impl Dyno {
    fn sweeping(&self) -> bool {
        self.run.as_ref().is_some_and(DynoRun::is_running)
    }

    /// Warming up or measuring.
    pub fn is_busy(&self) -> bool {
        self.warming.is_some() || self.sweeping()
    }

    fn points(&self) -> Option<&Arc<Vec<DynoPoint>>> {
        self.run.as_ref().map(DynoRun::points).filter(|p| !p.is_empty())
    }
}

impl App {
    /// Starts the sequence: the same engine, new and warm, takes the place of the running one as soon as it is ready.
    pub(crate) fn start_dyno(&mut self) {
        // The sequence needs the simulation, which a calculation stops.
        if self.is_computing() {
            return;
        }
        // Settings waiting to be applied belong to the engine to measure.
        if self.rebuild_pending {
            self.rebuild();
        }
        if self.settings_error.is_some() {
            return;
        }
        self.sync_learned();
        self.dyno.error = None;
        if self.dyno.kept.is_none() {
            self.dyno.kept = self.dyno.points().cloned();
        }
        let (tx, rx) = mpsc::channel();
        let (cfg, cancel) = (self.cfg.clone(), Arc::new(AtomicBool::new(false)));
        let stop = Arc::clone(&cancel);
        let spawned = std::thread::Builder::new().name("pistonforge-dyno".into()).spawn(move || {
            let made = DynoRun::prepare(&cfg, &stop).map(|e| e.map(EngineModel::on_dyno)).map_err(|e| e.to_string());
            let _ = tx.send(made);
        });
        match spawned {
            Ok(_) => {
                // The engine on show is about to be replaced: paused, it leaves the processor to the warm-up.
                let paused = self.host.as_ref().is_some_and(|h| h.runtime.stats().mode == ModeKind::Pause);
                self.run_at(SpeedMode::Pause);
                self.dyno.warming = Some(Warming { rx, cancel, settings: settings(&self.cfg), paused });
            }
            Err(e) => self.dyno.error = Some(e.to_string()),
        }
    }

    fn run_at(&mut self, mode: SpeedMode) {
        self.slow_on = false;
        if let Some(h) = &mut self.host {
            let _ = h.runtime.set_mode(mode);
        }
    }

    /// The engine being warmed up is of no use any more: the one on show goes on.
    pub(crate) fn give_up_warming(&mut self) {
        if self.dyno.warming.take().is_some_and(|w| !w.paused) {
            self.run_at(SpeedMode::RealTime);
        }
    }

    /// Interrupts the warm-up or the measurement. The points already measured stay.
    pub(crate) fn stop_dyno(&mut self) {
        self.give_up_warming();
        if self.dyno.sweeping() {
            self.send(ModelCommand::StopDyno);
        }
    }

    /// Another engine: its curves start from nothing.
    pub(crate) fn forget_dyno(&mut self) {
        self.dyno = Dyno::default();
    }

    /// Puts the warm engine in place when it is ready and follows the sequence, once per interface frame.
    pub(crate) fn tick_dyno(&mut self) {
        let made = self.dyno.warming.as_ref().map(|w| w.rx.try_recv());
        match made {
            Some(Ok(Ok(Some(model)))) => {
                let same = self.dyno.warming.as_ref().is_some_and(|w| w.settings == settings(&self.cfg));
                let done = if same { self.mount_dyno(model) } else { Err(t!("The settings changed during the warm-up: start again.").into()) };
                self.give_up_warming();
                self.dyno.error = done.err();
            }
            Some(Ok(Err(e))) => {
                self.give_up_warming();
                self.dyno.error = Some(e);
            }
            Some(Ok(Ok(None)) | Err(mpsc::TryRecvError::Disconnected)) => self.give_up_warming(),
            Some(Err(mpsc::TryRecvError::Empty)) | None => {}
        }
        let was = self.dyno.sweeping();
        // A rebuilt engine has no sequence: the last curve stays on show.
        if let Some(run) = self.telemetry.as_ref().and_then(|t| t.dyno.as_ref()) {
            if self.dyno.run.as_ref() != Some(run) {
                self.dyno.run = Some(run.clone());
            }
        } else if let (Some(run), Some(_)) = (&mut self.dyno.run, &self.telemetry) {
            run.abandon();
        }
        // The pedal shown is the one of the sequence, released at its end.
        let now = self.dyno.sweeping();
        if now || was {
            self.throttle = f64::from(u8::from(now));
            self.cfg.throttle = self.throttle;
        }
    }

    /// Swaps the warm engine, already on its brake, into the runtime.
    fn mount_dyno(&mut self, model: EngineModel) -> Result<(), String> {
        let renderer = crate::host::renderer(&model, &self.cfg, self.listener)?;
        let Some(h) = &mut self.host else { return Err(t!("Waiting for the simulation…").into()) };
        h.runtime.reset_with(model, Box::new(renderer)).map_err(|e| e.to_string())?;
        self.run_at(SpeedMode::RealTime);
        (self.starter_held, self.auto_start) = (false, None);
        // Telemetry of the former engine must not pass for an interrupted sequence.
        self.telemetry = None;
        self.dyno.run = None;
        Ok(())
    }

    /// Button, state, curve and highest values.
    pub(crate) fn dyno_sequence(&mut self, ui: &mut egui::Ui) {
        let (mut start, mut stop) = (false, false);
        ui.horizontal_wrapped(|ui| {
            if self.dyno.is_busy() {
                stop = text_button(ui, t!("Interrupt"), t!("Stops the sequence and releases the engine. The points already measured stay."), true).clicked();
            } else {
                let free = !self.is_computing();
                start = ui
                    .add_enabled_ui(free, |ui| text_button(ui, t!("Start the sequence"), t!("Full throttle, warm engine: the brake lets the speed rise from the bottom to the top of the range, about 40 s."), free))
                    .inner
                    .on_disabled_hover_text(t!("Another calculation or a dyno sequence is under way."))
                    .clicked();
            }
            if self.dyno.points().is_some() && !self.dyno.sweeping() && text_button(ui, t!("Keep the curve"), t!("Keeps this curve in the background to compare the next ones"), false).clicked() {
                self.dyno.kept = self.dyno.points().cloned();
            }
        });
        if start {
            self.start_dyno();
        }
        if stop {
            self.stop_dyno();
        }
        ui.add_space(4.0);
        self.dyno_state(ui);
        ui.add_space(4.0);
        let none = Vec::new();
        let new = self.dyno.points().map_or(&none, |p| p.as_ref());
        // The curve just kept is the one on show: drawn once.
        let kept = self.dyno.kept.as_ref().filter(|k| self.dyno.points().is_none_or(|p| !Arc::ptr_eq(p, k) && p != *k));
        let old = kept.map_or(&none, |p| p.as_ref());
        let range = self.dyno.run.as_ref().map(DynoRun::range_rpm);
        if new.is_empty() && old.is_empty() && !self.dyno.sweeping() {
            return;
        }
        curves(ui, new, old, range);
        highest(ui, new, old);
        if !old.is_empty() {
            let clear = ui
                .horizontal(|ui| {
                    ui.label(RichText::new(t!("dashed: kept curve")).size(12.0).color(muted()));
                    icon_button(ui, ic::X, t!("Removes the curve kept in the background"), false).clicked()
                })
                .inner;
            if clear {
                self.dyno.kept = None;
            }
        }
    }

    fn dyno_state(&self, ui: &mut egui::Ui) {
        let line = |ui: &mut egui::Ui, icon: &str, col: Color32, s: String| {
            ui.label(RichText::new(format!("{icon}  {s}")).font(strong(13.5)).color(col));
        };
        if let Some(e) = &self.dyno.error {
            return line(ui, ic::WARNING, bad(), e.clone());
        }
        if self.dyno.warming.is_some() {
            ui.horizontal(|ui| {
                ui.spinner();
                line(ui, "", text(), t!("Warming the engine up…").into());
            });
            return;
        }
        let Some(run) = &self.dyno.run else {
            line(ui, ic::CIRCLE, soft(), t!("Ready").into());
            ui.small(RichText::new(t!("The displayed engine is first replaced by the same one, new and warm, so that two sequences start alike.")).color(muted()));
            return;
        };
        let (lo, hi) = run.range_rpm();
        match run.phase() {
            DynoPhase::Settling => line(ui, ic::RECORD, accent(), tf!("Under way: steadying at {lo:.0} rpm")),
            DynoPhase::Sweeping => {
                let at = run.points().last().map_or(lo, |p| p.rpm);
                line(ui, ic::RECORD, accent(), tf!("Under way: {at:.0} of {hi:.0} rpm"));
                ui.add(egui::ProgressBar::new(((at - lo) / (hi - lo)).clamp(0.0, 1.0) as f32).desired_height(4.0));
            }
            DynoPhase::Finished(end) => {
                let (icon, col, s) = match end {
                    DynoEnd::Complete => (ic::CHECK_CIRCLE, good(), t!("Finished: whole range measured")),
                    DynoEnd::RevLimiter => (ic::CHECK_CIRCLE, good(), t!("Finished: rev limiter reached")),
                    DynoEnd::NoTorque => (ic::WARNING, warn(), t!("Stopped: the engine gives no more torque to rev higher")),
                    DynoEnd::Stalled => (ic::WARNING, bad(), t!("Stopped: the engine stalled")),
                    DynoEnd::Stopped => (ic::MINUS_CIRCLE, warn(), t!("Interrupted")),
                };
                line(ui, icon, col, s.into());
            }
        }
    }
}

/// Everything that makes the measured engine, to compare. Not the pedal: the driver may move it, the sequence takes it.
fn settings(cfg: &EngineConfig) -> String {
    format!("{:?}", EngineConfig { throttle: 0.0, ..cfg.clone() })
}

/// Smallest round step that covers `max` in five steps.
fn round_step(max: f64) -> f64 {
    let raw = (max / 5.0).max(1e-3);
    let ten = 10f64.powf(raw.log10().floor());
    [1.0, 1.5, 2.0, 2.5, 3.0, 4.0, 5.0, 6.0, 8.0, 10.0].into_iter().map(|k| k * ten).find(|s| *s >= raw * (1.0 - 1e-9)).unwrap_or(10.0 * ten)
}

/// Value of an axis, without needless decimals.
fn mark(v: f64, step: f64) -> String {
    if step.fract() > 1e-9 { format!("{v:.1}") } else { format!("{v:.0}") }
}

fn most(p: &[DynoPoint], f: fn(&DynoPoint) -> f64) -> Option<&DynoPoint> {
    p.iter().max_by(|a, b| f(a).total_cmp(&f(b)))
}

/// Power (left axis) and torque (right axis) over the speed; `old` in the background.
fn curves(ui: &mut egui::Ui, new: &[DynoPoint], old: &[DynoPoint], range: Option<(f64, f64)>) {
    let all = || new.iter().chain(old);
    // Both axes have the same grid, at round values: torque is drawn on the power axis, `k` kW for 1 N·m.
    let p_step = round_step(all().map(|p| p.power / 1e3).fold(1.0, f64::max));
    let t_step = round_step(all().map(|p| p.torque).fold(1.0, f64::max));
    let k = p_step / t_step;
    let low = all().map(|p| (p.power / 1e3).min(p.torque * k)).fold(0.0, f64::min);
    // A little room above the last mark, for its value.
    let (y0, y1) = ((low / p_step).floor() * p_step, 5.3 * p_step);
    let (x0, x1) = all().map(|p| p.rpm).fold(range.unwrap_or((f64::MAX, f64::MIN)), |(a, b), r| (a.min(r), b.max(r)));
    let (x0, x1) = if x1 > x0 { (x0, x1) } else { (x0 - 1.0, x0 + 1.0) };
    let margin = 0.02 * (x1 - x0);
    // Few marks: their numbers need room in a narrow pane.
    let x_step = round_step((x1 - x0) * if ui.available_width() < 360.0 { 5.0 / 3.0 } else { 1.0 });

    ui.horizontal(|ui| {
        legend_chip(ui, accent(), t!("Power (kW)"));
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| legend_chip(ui, accent2(), t!("Torque (N·m)")));
    });
    let line = |name: &'static str, c: Color32, p: &[DynoPoint], f: &dyn Fn(&DynoPoint) -> f64| {
        let v: Vec<[f64; 2]> = p.iter().map(|q| [q.rpm, f(q)]).collect();
        Line::new(name, PlotPoints::from(v)).color(c)
    };
    let hover = |pos: &HoverPosition<'_>| {
        let x = match pos {
            HoverPosition::NearDataPoint { position, .. } | HoverPosition::Elsewhere { position } => position.x,
        };
        let near = |p: &[DynoPoint]| p.iter().min_by(|a, b| (a.rpm - x).abs().total_cmp(&(b.rpm - x).abs())).copied();
        let say = |p: DynoPoint| tf!("{:.0} rpm: {}, {:.1} N·m", p.rpm, kw_and_ps(p.power / 1e3, 1), p.torque);
        let mut s: Vec<String> = near(new).map(say).into_iter().collect();
        if let Some(p) = near(old) {
            s.push(tf!("Kept: {}", say(p)));
        }
        (!s.is_empty()).then(|| s.join("\n"))
    };
    let width = 32.0;
    Plot::new("dyno_sequence")
        .height((ui.available_width() * 0.7).clamp(170.0, 320.0))
        .grid_color(edge())
        .allow_drag(false)
        .allow_zoom(false)
        .allow_scroll(false)
        .allow_boxed_zoom(false)
        .default_x_bounds(x0 - margin, x1 + margin)
        .default_y_bounds(y0, y1)
        .y_grid_spacer(uniform_grid_spacer(move |_| [p_step, 5.0 * p_step, 25.0 * p_step]))
        .x_grid_spacer(uniform_grid_spacer(move |_| [x_step, 5.0 * x_step, 25.0 * x_step]))
        .x_axis_formatter(|m, _| format!("{:.0}", m.value))
        .x_axis_label(t!("Speed (rpm)"))
        .custom_y_axes(vec![
            AxisHints::new_y().min_thickness(width).formatter(move |m, _| mark(m.value, p_step)),
            AxisHints::new_y().min_thickness(width).placement(HPlacement::Right).formatter(move |m, _| mark(m.value / k, t_step)),
        ])
        .label_formatter(hover)
        .show(ui, |pl| {
            // The view follows the curve: the limits change while it is measured.
            pl.set_plot_bounds_x(x0 - margin..=x1 + margin);
            pl.set_plot_bounds_y(y0..=y1);
            let faded = |c: Color32| c.gamma_multiply(0.5);
            let kw = |p: &DynoPoint| p.power / 1e3;
            let nm = |p: &DynoPoint| p.torque * k;
            if y0 < 0.0 {
                pl.hline(egui_plot::HLine::new("", 0.0).color(muted()).width(1.0_f32));
            }
            pl.line(line("", faded(accent()), old, &kw).style(LineStyle::dashed_dense()).width(1.5_f32));
            pl.line(line("", faded(accent2()), old, &nm).style(LineStyle::dashed_dense()).width(1.5_f32));
            pl.line(line("", accent(), new, &kw).width(2.2_f32));
            pl.line(line("", accent2(), new, &nm).width(2.2_f32));
            if let Some(p) = most(new, |p| p.power) {
                pl.points(Points::new("", vec![[p.rpm, kw(p)]]).color(accent()).radius(4.5_f32));
            }
            if let Some(p) = most(new, |p| p.torque) {
                pl.points(Points::new("", vec![[p.rpm, nm(p)]]).color(accent2()).radius(4.5_f32));
            }
        });
}

/// Highest torque and power with their speeds side by side, and under them those of the kept curve.
fn highest(ui: &mut egui::Ui, new: &[DynoPoint], old: &[DynoPoint]) {
    // Power (kW) also in horsepower, on the line under its value; `kw` tells it is a power.
    let one = |ui: &mut egui::Ui, name: &str, color: Color32, f: fn(&DynoPoint) -> f64, unit: &str, kw: bool| {
        ui.spacing_mut().item_spacing.y = 1.0;
        ui.label(RichText::new(name).size(12.0).color(color));
        let show = |ui: &mut egui::Ui, v: f64, rpm: f64, c: Color32, big: bool| {
            if big {
                ui.label(RichText::new(format!("{v:.1} {unit}")).font(strong(19.0)).color(text()));
            } else {
                ui.label(RichText::new(tf!("Kept: {}", format!("{v:.1} {unit}"))).size(12.0).color(c));
            }
            if kw {
                let ps = format!("{:.1} {}", horsepower(v), t!("PS"));
                ui.label(RichText::new(if big { ps } else { tf!("Kept: {}", ps) }).size(12.0).color(if big { soft() } else { c }));
            }
            ui.label(RichText::new(tf!("at {:.0} rpm", rpm)).size(12.0).color(if big { soft() } else { c }));
        };
        if let Some(m) = most(new, f) {
            show(ui, f(m), m.rpm, text(), true);
        }
        if let Some(m) = most(old, f) {
            show(ui, f(m), m.rpm, muted(), false);
        }
    };
    ui.columns(2, |c| {
        one(&mut c[0], t!("Max power"), accent(), |p| p.power / 1e3, "kW", true);
        one(&mut c[1], t!("Max torque"), accent2(), |p| p.torque, "N·m", false);
    });
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::load_pane::LoadMode;
    use std::time::{Duration, Instant};

    #[test]
    fn axis_steps_are_round_and_cover_the_curve() {
        for (max, step) in [(1.0, 0.2), (9.9, 2.0), (45.1, 10.0), (100.0, 20.0), (105.8, 25.0), (320.0, 80.0)] {
            assert!((round_step(max) - step).abs() < 1e-9 && 5.0 * step >= max, "{max}: {}", round_step(max));
        }
    }

    /// From the button to the curve in the pane: warm-up, points as they come, interruption, curve kept through a rebuild,
    /// change of settings during the warm-up refused.
    #[test]
    #[cfg_attr(debug_assertions, ignore)]
    fn sequence_from_the_pane() {
        let ctx = egui::Context::default();
        let mut app = App::new(crate::host::load_config(&crate::host::default_preset()).unwrap(), false);
        app.load.mode = LoadMode::Dyno;
        let until = |app: &mut App, done: &dyn Fn(&App) -> bool| {
            let t = Instant::now();
            while !done(app) {
                assert!(t.elapsed() < Duration::from_secs(60), "{:?}", app.dyno.error);
                app.poll();
                let mut out = ctx.run_ui(egui::RawInput::default(), |ui| app.pane_load(ui));
                out.textures_delta.clear();
                std::thread::sleep(Duration::from_millis(16));
            }
        };
        let points = |a: &App| a.dyno.points().map_or(0, |p| p.len());
        app.start_dyno();
        assert!(app.dyno.is_busy());
        until(&mut app, &|a| points(a) >= 3);
        assert_eq!(app.throttle, 1.0);
        app.stop_dyno();
        until(&mut app, &|a| !a.dyno.is_busy());
        let first = app.dyno.points().unwrap().clone();
        assert_eq!((app.throttle, app.dyno.run.as_ref().unwrap().phase()), (0.0, DynoPhase::Finished(DynoEnd::Stopped)));
        app.rebuild();
        until(&mut app, &|a| a.telemetry.as_ref().is_some_and(|t| t.dyno.is_none()));
        assert!(points(&app) >= 3 && app.load.mode == LoadMode::Dyno);
        // The next one: the first stays in the background, the same engine gives the same points.
        app.start_dyno();
        until(&mut app, &|a| a.dyno.sweeping() && points(a) >= 3);
        assert_eq!(app.dyno.kept.as_ref(), Some(&first));
        assert_eq!(app.dyno.points().unwrap()[..3], first[..3]);
        // Another load interrupts it.
        app.load.mode = LoadMode::Free;
        app.send_load();
        until(&mut app, &|a| !a.dyno.is_busy());
        app.start_dyno();
        app.cfg.advance += 0.05;
        until(&mut app, &|a| a.dyno.warming.is_none());
        assert!(app.dyno.error.is_some() && !app.dyno.is_busy());
    }
}
