//! Cycle plots (architecture §9). Owner: bench/plots agent.

use eframe::egui;

use sim_core::engine::TracePoint;

/// Pressure–volume diagram of the last cycle (log axes option), current point highlighted.
pub fn pv(ui: &mut egui::Ui, trace: &[TracePoint], current: Option<(f64, f64)>) {
    let _ = (trace, current);
    ui.label("P-V (to be drawn)");
}

/// Pressure versus crank angle, current angle marked.
pub fn p_theta(ui: &mut egui::Ui, trace: &[TracePoint], current_angle: Option<f64>) {
    let _ = (trace, current_angle);
    ui.label("P-θ (to be drawn)");
}

/// Valve lifts and mass flows versus crank angle.
pub fn flows(ui: &mut egui::Ui, trace: &[TracePoint]) {
    let _ = trace;
    ui.label("flows (to be drawn)");
}
