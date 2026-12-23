//! Automatic dynamometer bench (architecture §9). Owner: bench/plots agent.

use eframe::egui;

use sim_core::engine::{CycleResult, EngineConfig};

/// One bench point.
#[derive(Debug, Clone, PartialEq)]
pub struct BenchPoint {
    /// Speed, rpm.
    pub rpm: f64,
    /// Spark advance used, degrees BTDC.
    pub advance_deg: f64,
    /// Converged cycle at thermal steady state.
    pub result: CycleResult,
}

/// Bench running on a background thread.
pub struct Bench {
    points: Vec<BenchPoint>,
}

impl Bench {
    /// Starts a sweep over `rpms` (full load) on a clone of `cfg`; `best_advance` searches the
    /// knock-limited best advance at each speed.
    pub fn start(cfg: EngineConfig, rpms: Vec<f64>, best_advance: bool) -> Self {
        let _ = (cfg, rpms, best_advance);
        Bench { points: Vec::new() }
    }

    /// Collects finished points; returns all points so far.
    pub fn poll(&mut self) -> &[BenchPoint] {
        &self.points
    }

    /// Progress 0..1.
    pub fn progress(&self) -> f32 {
        1.0
    }

    /// Still running.
    pub fn is_running(&self) -> bool {
        false
    }

    /// Stops the sweep.
    pub fn cancel(&mut self) {}

    /// Writes the points as CSV.
    pub fn export_csv(&self, path: &std::path::Path) -> std::io::Result<()> {
        let _ = path;
        Ok(())
    }
}

/// Torque/power, VE, BSFC and temperature curves of the bench points.
pub fn bench_plots(ui: &mut egui::Ui, points: &[BenchPoint]) {
    let _ = points;
    ui.label("bench curves (to be drawn)");
}
