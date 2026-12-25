//! Cycle plots (architecture §9). Owner: bench/plots agent.

use sim_core::t;
use std::ops::RangeInclusive;

use eframe::egui::{self, Color32};
use egui_plot::{GridInput, GridMark, Legend, Line, MarkerShape, Plot, PlotPoints, Points, VLine};
use sim_core::engine::TracePoint;

pub(crate) const BLUE: Color32 = Color32::from_rgb(70, 140, 230);
pub(crate) const RED: Color32 = Color32::from_rgb(230, 80, 70);
pub(crate) const GREEN: Color32 = Color32::from_rgb(90, 190, 110);
pub(crate) const ORANGE: Color32 = Color32::from_rgb(235, 160, 50);
pub(crate) const PURPLE: Color32 = Color32::from_rgb(170, 120, 220);

/// Grid marks of a log10 axis: 1..9 times each decade (decades are the thick lines).
pub(crate) fn log_grid(input: GridInput) -> Vec<GridMark> {
    let (lo, hi) = input.bounds;
    let mut marks = Vec::new();
    if !(lo.is_finite() && hi.is_finite()) || hi - lo > 40.0 {
        return marks;
    }
    for d in (lo.floor() as i32 - 1)..=(hi.ceil() as i32) {
        for m in 1..=9 {
            let value = d as f64 + (m as f64).log10();
            if value >= lo && value <= hi {
                marks.push(GridMark { value, step_size: if m == 1 { 1.0 } else { 0.1 } });
            }
        }
    }
    marks
}

/// Label of a log10 axis mark: only 1, 2 and 5 times a decade are labelled.
pub(crate) fn log_label(mark: GridMark, _range: &RangeInclusive<f64>) -> String {
    let v = 10f64.powf(mark.value);
    let exp = v.log10().floor();
    let mant = (v / 10f64.powf(exp)).round();
    if mant == 1.0 || mant == 2.0 || mant == 5.0 {
        let r = mant * 10f64.powf(exp);
        if (1000.0..1e6).contains(&r) { format!("{}k", r / 1000.0) } else { format!("{r}") }
    } else {
        String::new()
    }
}

fn line(name: &str, pts: Vec<[f64; 2]>, color: Color32) -> Line<'static> {
    Line::new(name.to_string(), PlotPoints::from(pts)).color(color).width(1.6_f32)
}

fn memory_bool(ui: &egui::Ui, id: egui::Id) -> bool {
    ui.memory_mut(|m| *m.data.get_persisted_mut_or_default::<bool>(id))
}

/// Pressure–volume diagram of the last cycle (log axes option), current point highlighted.
/// `current` is `(V in m³, p in Pa)`.
pub fn pv(ui: &mut egui::Ui, trace: &[TracePoint], current: Option<(f64, f64)>) {
    let id = ui.scope_id().with("pv_log");
    let mut log = memory_bool(ui, id);
    if ui.checkbox(&mut log, "log-log").changed() {
        ui.memory_mut(|m| m.data.insert_persisted(id, log));
    }
    if trace.is_empty() {
        ui.label(t!("aucun cycle enregistré", "no cycle recorded yet"));
        return;
    }
    let map = |v_m3: f64, p_pa: f64| -> [f64; 2] {
        let (v, p) = (v_m3 * 1e6, p_pa / 1e5);
        if log { [v.max(1e-9).log10(), p.max(1e-9).log10()] } else { [v, p] }
    };
    let pts: Vec<[f64; 2]> = trace.iter().map(|t| map(t.v, t.p)).collect();
    let mut plot = Plot::new("pv_plot")
        .y_axis_min_width(42.0)
        .height(ui.available_height().max(180.0))
        .x_axis_label("V (cm³)")
        .y_axis_label("p (bar)")
        .legend(Legend::default());
    if log {
        plot = plot
            .x_grid_spacer(log_grid)
            .y_grid_spacer(log_grid)
            .x_axis_formatter(log_label)
            .y_axis_formatter(log_label);
    }
    plot.show(ui, |pui| {
        pui.line(line("p-V", pts, BLUE));
        if let Some((v, p)) = current {
            let m = map(v, p);
            pui.points(
                Points::new(t!("maintenant", "now"), PlotPoints::from(vec![m]))
                    .color(RED)
                    .radius(5.0_f32)
                    .shape(MarkerShape::Circle),
            );
        }
    });
}

/// Pressure versus crank angle, current angle marked.
pub fn p_theta(ui: &mut egui::Ui, trace: &[TracePoint], current_angle: Option<f64>) {
    if trace.is_empty() {
        ui.label(t!("aucun cycle enregistré", "no cycle recorded yet"));
        return;
    }
    let total = ui.available_height().max(240.0);
    let p: Vec<[f64; 2]> = trace.iter().map(|t| [t.angle_deg, t.p / 1e5]).collect();
    let xb: Vec<[f64; 2]> = trace.iter().map(|t| [t.angle_deg, t.x_b]).collect();
    let link = ui.scope_id().with("ptheta_link");
    Plot::new("ptheta_p")
        .y_axis_min_width(42.0)
        .height(total * 0.62)
        .x_axis_label(t!("° ap. PMH", "° ATDC"))
        .y_axis_label("p (bar)")
        .include_x(-360.0)
        .include_x(360.0)
        .link_axis(link, [true, false])
        .show(ui, |pui| {
            pui.line(line("p", p, BLUE));
            if let Some(a) = current_angle {
                pui.vline(VLine::new("angle", a).color(RED));
            }
        });
    Plot::new("ptheta_xb")
        .y_axis_min_width(42.0)
        .height(total * 0.3)
        .x_axis_label(t!("° ap. PMH", "° ATDC"))
        .y_axis_label(t!("fraction brûlée", "burned fraction"))
        .include_x(-360.0)
        .include_x(360.0)
        .include_y(0.0)
        .include_y(1.0)
        .link_axis(link, [true, false])
        .show(ui, |pui| {
            pui.line(line("x_b", xb, ORANGE));
            if let Some(a) = current_angle {
                pui.vline(VLine::new("angle", a).color(RED));
            }
        });
}

/// Swirl and tumble ratios, and turbulence intensity, versus crank angle.
pub fn charge_motion(ui: &mut egui::Ui, trace: &[TracePoint]) {
    if trace.is_empty() {
        ui.label(t!("aucun cycle enregistré", "no cycle recorded yet"));
        return;
    }
    let total = ui.available_height().max(240.0);
    let series = |f: &dyn Fn(&TracePoint) -> f64| -> Vec<[f64; 2]> { trace.iter().map(|t| [t.angle_deg, f(t)]).collect() };
    let link = ui.scope_id().with("motion_link");
    Plot::new("motion_ratios")
        .y_axis_min_width(42.0)
        .height(total * 0.45)
        .y_axis_label(t!("rapport", "ratio"))
        .legend(Legend::default())
        .link_axis(link, [true, false])
        .show(ui, |pui| {
            pui.line(line("tumble", series(&|t| t.tumble_ratio), GREEN));
            pui.line(line("swirl", series(&|t| t.swirl_ratio), RED));
        });
    Plot::new("motion_turbulence")
        .y_axis_min_width(42.0)
        .height(total * 0.45)
        .x_axis_label(t!("° ap. PMH", "° ATDC"))
        .y_axis_label("u′ (m/s)")
        .include_y(0.0)
        .link_axis(link, [true, false])
        .show(ui, |pui| pui.line(line("u′", series(&|t| t.u_prime), BLUE)));
}

/// Valve lifts and mass flows versus crank angle.
pub fn flows(ui: &mut egui::Ui, trace: &[TracePoint]) {
    if trace.is_empty() {
        ui.label(t!("aucun cycle enregistré", "no cycle recorded yet"));
        return;
    }
    let total = ui.available_height().max(240.0);
    let series = |f: &dyn Fn(&TracePoint) -> f64| -> Vec<[f64; 2]> {
        trace.iter().map(|t| [t.angle_deg, f(t)]).collect()
    };
    let link = ui.scope_id().with("flows_link");
    Plot::new("flows_lift")
        .y_axis_min_width(42.0)
        .height(total * 0.45)
        .y_axis_label(t!("levée des soupapes (mm)", "valve lift (mm)"))
        .legend(Legend::default())
        .link_axis(link, [true, false])
        .show(ui, |pui| {
            pui.line(line(t!("admission", "intake"), series(&|t| t.lift_intake * 1e3), GREEN));
            pui.line(line(t!("échappement", "exhaust"), series(&|t| t.lift_exhaust * 1e3), RED));
        });
    Plot::new("flows_mdot")
        .y_axis_min_width(42.0)
        .height(total * 0.45)
        .x_axis_label(t!("° ap. PMH", "° ATDC"))
        .y_axis_label(t!("débit massique (g/s)", "mass flow (g/s)"))
        .legend(Legend::default())
        .link_axis(link, [true, false])
        .show(ui, |pui| {
            pui.line(line(t!("admission", "intake"), series(&|t| t.mdot_intake * 1e3), GREEN));
            pui.line(line(t!("échappement", "exhaust"), series(&|t| t.mdot_exhaust * 1e3), RED));
        });
}
