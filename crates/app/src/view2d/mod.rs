//! 2D drawing of the engine from `sim-core` snapshots (architecture §9). Owner: view agent.

use eframe::egui;

pub mod colors;
mod cross;
mod ducts;
mod fuel_parts;
mod geom2d;
mod head;
mod wheel;

pub use ducts::{colour_legend, wall_legend};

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
    cross::draw(ui, geom, snap, opts);
}

/// Top view of the head: valves, plugs and flame fronts.
pub fn head_top(ui: &mut egui::Ui, geom: &EngineGeometry, snap: &EngineSnapshot) {
    head::draw(ui, geom, snap);
}

/// Intake and exhaust ducts coloured by the gas state of every cell. Returns the cylinder clicked.
pub fn ducts(ui: &mut egui::Ui, geom: &EngineGeometry, snap: &EngineSnapshot, opts: &ViewOptions) -> Option<usize> {
    ducts::draw(ui, geom, snap, opts)
}

/// Circular valve-timing diagram with the current crank angle.
pub fn timing_wheel(ui: &mut egui::Ui, geom: &EngineGeometry, snap: &EngineSnapshot) {
    wheel::draw(ui, geom, snap);
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim_core::engine::snapshot::{CellSample, LinkGeom, PipeGeom, RoofGeom, ValveGeom};

    fn geometry(roof: RoofGeom, valves: usize, plugs: usize) -> EngineGeometry {
        let mut vs = Vec::new();
        for i in 0..valves {
            vs.push(ValveGeom { exhaust: false, x: -0.015, y: 0.01 * i as f64 - 0.01, head_diameter: 0.03, stem_diameter: 0.006 });
            vs.push(ValveGeom { exhaust: true, x: 0.015, y: 0.01 * i as f64 - 0.01, head_diameter: 0.026, stem_diameter: 0.006 });
        }
        let pipe = |name: &str, exhaust| PipeGeom { name: name.into(), exhaust, length: 0.3, d_left: 0.03, d_right: 0.04, n_cells: 12, emissivity: 0.8, ..Default::default() };
        EngineGeometry {
            injector_sites: Vec::new(),
            bore: 0.08,
            dome_height: 0.0,
            valve_drive: Default::default(),
            cam_drive: Default::default(),
            silencers: vec![],
            stroke: 0.09,
            rod_length: 0.15,
            pin_offset: 0.0,
            deck_clearance: 0.001,
            roof,
            valves: vs,
            plugs: (0..plugs).map(|i| [0.004 * i as f64, 0.0]).collect(),
            pipes: vec![pipe("runner", false), pipe("airbox", false), pipe("header", true), pipe("tail", true)],
            volumes: vec![("airbox".into(), 2e-3)],
            links: vec![
                LinkGeom::Valves { cylinder: 0, exhaust: false, port: (0, true) },
                LinkGeom::Throttle { a: (0, false), b: (1, true) },
                LinkGeom::Open { port: (1, false) },
                LinkGeom::Valves { cylinder: 0, exhaust: true, port: (2, false) },
                LinkGeom::Volume { volume: 0, port: (2, true) },
                LinkGeom::Volume { volume: 0, port: (3, true) },
                LinkGeom::Open { port: (3, false) },
            ],
            cylinders: vec![sim_core::engine::snapshot::CylinderGeom { firing_angle: 0.0, bank: 0, axial: 0.0 }],
            bank_angle: 0.0,
            cycle_angle: 4.0 * std::f64::consts::PI,
            valve_events_deg: [-10.0, 220.0, -250.0, 20.0],
            ..Default::default()
        }
    }

    fn snapshot(angle: f64, burning: bool) -> EngineSnapshot {
        let cell = |i: usize| CellSample { p: 101_325.0 + 5000.0 * i as f64, t: 300.0 + 20.0 * i as f64, u: 1.0, y_burned: 0.1, y_fuel: 0.01, way: 0.0 };
        EngineSnapshot {
            angle_atdc_deg: angle,
            theta: angle.to_radians(),
            piston_from_tdc: 0.02,
            valve_lifts: vec![0.004; 10],
            p: 30e5,
            t_unburned: 700.0,
            t_burned: 2400.0,
            burning,
            burned_fraction: 0.3,
            flame_radius: 0.02,
            walls: vec![("head_face", 500.0), ("liner", 400.0), ("liner", 380.0), ("piston", 550.0), ("valve", 700.0), ("valve", 800.0), ("intake_port", 350.0), ("exhaust_port", 600.0)],
            pipes: (0..4).map(|_| (0..12).map(cell).collect()).collect(),
            pipe_walls: (0..4).map(|_| vec![350.0; 6]).collect(),
            volumes: vec![(101_325.0, 320.0)],
            throttle: 0.4,
            ignition: true,
            advance_deg: 20.0,
            turbos: Vec::new(),
            valves: Vec::new(),
            ..Default::default()
        }
    }

    fn run_all(geom: &EngineGeometry, snap: &EngineSnapshot) {
        let ctx = egui::Context::default();
        for color_by in [ColorBy::Temperature, ColorBy::Pressure, ColorBy::Composition] {
            for wall_temperatures in [false, true] {
                let opts = ViewOptions { color_by, wall_temperatures };
                let _ = crate::tests::run_ui(&ctx, egui::RawInput::default(), |ui| {
                    egui::CentralPanel::default().show(ui, |ui| {
                        cross_section(ui, geom, snap, &opts);
                        head_top(ui, geom, snap);
                        ducts(ui, geom, snap, &opts);
                        timing_wheel(ui, geom, snap);
                    });
                });
            }
        }
    }

    #[test]
    fn smoke_all_roofs_and_counts() {
        for roof in [RoofGeom::Flat, RoofGeom::PentRoof(0.3, 0.3), RoofGeom::PentRoof(0.2, 0.4), RoofGeom::Hemispherical] {
            for (v, p) in [(1, 1), (2, 2), (3, 4), (5, 3)] {
                run_all(&geometry(roof, v, p), &snapshot(-5.0, true));
            }
        }
        run_all(&geometry(RoofGeom::Flat, 1, 1), &snapshot(300.0, false));
    }

    #[test]
    fn smoke_empty_and_nan() {
        let mut g = geometry(RoofGeom::Flat, 0, 0);
        g.pipes.clear();
        g.links.clear();
        g.volumes.clear();
        run_all(&g, &EngineSnapshot::default());
        let mut g = geometry(RoofGeom::PentRoof(f64::NAN, f64::NAN), 1, 1);
        g.bore = f64::NAN;
        g.stroke = 0.0;
        let mut s = snapshot(f64::NAN, true);
        s.p = f64::NAN;
        s.flame_radius = f64::NAN;
        run_all(&g, &s);
    }
}
