//! 2D drawing of the engine from `sim-core` snapshots (architecture §9). Owner: view agent.

use eframe::egui;

use sim_core::engine::snapshot::{EngineGeometry, EngineSnapshot};

/// What the gas colour represents.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ColorBy {
    /// Temperature.
    #[default]
    Temperature,
    /// Pressure.
    Pressure,
    /// Composition (fresh / fuel / burned).
    Composition,
}

/// Display options shared by the views.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct ViewOptions {
    /// Gas colouring.
    pub color_by: ColorBy,
    /// Colour the walls by their temperature.
    pub wall_temperatures: bool,
}

/// Cross-section of the cylinder: piston, rod, crank, valves, gas zones and flame, head and liner.
pub fn cross_section(ui: &mut egui::Ui, geom: &EngineGeometry, snap: &EngineSnapshot, opts: &ViewOptions) {
    let _ = (geom, snap, opts);
    ui.label("cross-section (to be drawn)");
}

/// Top view of the head: valves, plugs and flame fronts.
pub fn head_top(ui: &mut egui::Ui, geom: &EngineGeometry, snap: &EngineSnapshot) {
    let _ = (geom, snap);
    ui.label("head top view (to be drawn)");
}

/// Intake and exhaust ducts coloured by the gas state of every cell.
pub fn ducts(ui: &mut egui::Ui, geom: &EngineGeometry, snap: &EngineSnapshot, opts: &ViewOptions) {
    let _ = (geom, snap, opts);
    ui.label("ducts (to be drawn)");
}

/// Circular valve-timing diagram with the current crank angle.
pub fn timing_wheel(ui: &mut egui::Ui, geom: &EngineGeometry, snap: &EngineSnapshot) {
    let _ = (geom, snap);
    ui.label("timing wheel (to be drawn)");
}
