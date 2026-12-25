//! Automatic dynamometer bench (architecture §9). Owner: bench/plots agent.

use sim_core::{t, tf};
use std::fmt::Write as _;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::{Arc, mpsc};
use std::thread::JoinHandle;

use eframe::egui;
use egui_plot::{Legend, Line, Plot, PlotPoints, Points};
use sim_core::engine::config::PRECISION;
use sim_core::engine::convergence::{study, Level, Study};
use sim_core::engine::{CycleResult, EngineConfig, Engine, ThermalStart};
use sim_core::units::AngularVelocity;

use crate::plots::{BLUE, GREEN, ORANGE, PURPLE, RED};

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
    rx: Option<mpsc::Receiver<BenchPoint>>,
    cancel: Arc<AtomicBool>,
    done: Arc<AtomicUsize>,
    total: usize,
    thread: Option<JoinHandle<()>>,
}

const CONV_TOL: f64 = 0.005;
const CONV_MAX_CYCLES: usize = 30;

fn converge(e: &mut Engine) -> Option<CycleResult> {
    e.run_until_converged(CONV_TOL, CONV_MAX_CYCLES).ok().flatten()
}

/// Knock-limited best advance (degrees BTDC) by hot parameter changes on a warm engine: coarse
/// scan 4..44 degrees in 4 degree steps, then refinement at +-2 degrees; best BMEP without knock.
fn search_best_advance(e: &mut Engine, cancel: &AtomicBool) -> Option<(f64, CycleResult)> {
    let mut best: Option<(f64, CycleResult)> = None;
    let eval = |e: &mut Engine, adv: f64, best: &mut Option<(f64, CycleResult)>| {
        e.cfg.advance = adv.to_radians();
        if let Some(r) = converge(e) {
            let better = best.as_ref().is_none_or(|(_, b)| r.bmep > b.bmep);
            if r.knock_angle.is_none() && better {
                *best = Some((adv, r));
            }
        }
    };
    let mut adv = 4.0;
    while adv <= 44.0 {
        if cancel.load(Ordering::Relaxed) {
            return None;
        }
        eval(e, adv, &mut best);
        adv += 4.0;
    }
    if let Some((a0, _)) = best.clone() {
        for a in [a0 - 2.0, a0 + 2.0] {
            if cancel.load(Ordering::Relaxed) {
                return None;
            }
            if a >= 0.0 {
                eval(e, a, &mut best);
            }
        }
    }
    best
}

fn run_point(cfg: &EngineConfig, rpm: f64, best_advance: bool, cancel: &AtomicBool) -> Option<BenchPoint> {
    let mut cfg = cfg.clone();
    cfg.thermal_start = ThermalStart::Warm;
    let fixed_advance = cfg.advance;
    let mut e = Engine::new(cfg, AngularVelocity::from_rpm(rpm).si()).ok()?;
    e.warm_up(2).ok()?;
    if cancel.load(Ordering::Relaxed) {
        return None;
    }
    let (advance_deg, result) = if best_advance {
        match search_best_advance(&mut e, cancel) {
            Some(x) => x,
            None => {
                // No non-knocking advance (or cancelled): fall back to a conservative 4 degrees.
                if cancel.load(Ordering::Relaxed) {
                    return None;
                }
                e.cfg.advance = 4f64.to_radians();
                (4.0, converge(&mut e)?)
            }
        }
    } else {
        e.cfg.advance = fixed_advance;
        (fixed_advance.to_degrees(), converge(&mut e)?)
    };
    Some(BenchPoint { rpm, advance_deg, result })
}

impl Bench {
    /// Starts a sweep over `rpms` (full load) on a clone of `cfg`; `best_advance` searches the
    /// knock-limited best advance at each speed.
    pub fn start(cfg: EngineConfig, rpms: Vec<f64>, best_advance: bool) -> Self {
        let (tx, rx) = mpsc::channel();
        let cancel = Arc::new(AtomicBool::new(false));
        let done = Arc::new(AtomicUsize::new(0));
        let total = rpms.len();
        let (c2, d2) = (Arc::clone(&cancel), Arc::clone(&done));
        let thread = std::thread::Builder::new()
            .name("motorsim-bench".into())
            .spawn(move || {
                for rpm in rpms {
                    if c2.load(Ordering::Relaxed) {
                        break;
                    }
                    if let Some(p) = run_point(&cfg, rpm, best_advance, &c2) {
                        if tx.send(p).is_err() {
                            break;
                        }
                    }
                    d2.fetch_add(1, Ordering::Relaxed);
                }
            })
            .ok();
        Bench { points: Vec::new(), rx: Some(rx), cancel, done, total, thread }
    }

    /// Collects finished points; returns all points so far.
    pub fn poll(&mut self) -> &[BenchPoint] {
        if let Some(rx) = &self.rx {
            while let Ok(p) = rx.try_recv() {
                self.points.push(p);
            }
        }
        &self.points
    }

    /// Progress 0..1.
    pub fn progress(&self) -> f32 {
        if self.total == 0 {
            return 1.0;
        }
        (self.done.load(Ordering::Relaxed) as f32 / self.total as f32).min(1.0)
    }

    /// Still running.
    pub fn is_running(&self) -> bool {
        self.thread.as_ref().is_some_and(|t| !t.is_finished())
    }

    /// Stops the sweep (the thread finishes its current engine run first).
    pub fn cancel(&mut self) {
        self.cancel.store(true, Ordering::Relaxed);
    }

    /// Writes the points as CSV.
    pub fn export_csv(&self, path: &std::path::Path) -> std::io::Result<()> {
        std::fs::write(path, points_to_csv(&self.points))
    }
}

impl Drop for Bench {
    fn drop(&mut self) {
        self.cancel.store(true, Ordering::Relaxed);
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

/// Convergence study of one operating point on a background thread (see
/// `sim_core::engine::convergence`).
pub struct ConvergenceJob {
    rx: mpsc::Receiver<Result<Study, String>>,
    cancel: Arc<AtomicBool>,
    thread: Option<JoinHandle<()>>,
    /// Result, once finished.
    pub result: Option<Result<Study, String>>,
}

impl ConvergenceJob {
    /// Starts a three-level study at `rpm` whose finest level is the precision profile.
    pub fn start(cfg: EngineConfig, rpm: f64) -> Self {
        let (tx, rx) = mpsc::channel();
        let cancel = Arc::new(AtomicBool::new(false));
        let c2 = Arc::clone(&cancel);
        let thread = std::thread::Builder::new()
            .name("motorsim-convergence".into())
            .spawn(move || {
                let finest = Level { rate_multiplier: PRECISION.rate_multiplier, cell_scale: PRECISION.cell_scale };
                let _ = tx.send(study(&cfg, rpm, finest, 1e-3, 40, Some(&c2)));
            })
            .ok();
        Self { rx, cancel, thread, result: None }
    }

    /// Collects the result when it is ready.
    pub fn poll(&mut self) {
        if self.result.is_none() {
            if let Ok(r) = self.rx.try_recv() {
                self.result = Some(r);
            }
        }
    }

    /// Still running.
    pub fn is_running(&self) -> bool {
        self.result.is_none() && self.thread.as_ref().is_some_and(|t| !t.is_finished())
    }

    /// Asks the study to stop.
    pub fn cancel(&self) {
        self.cancel.store(true, Ordering::Relaxed);
    }
}

impl Drop for ConvergenceJob {
    fn drop(&mut self) {
        self.cancel.store(true, Ordering::Relaxed);
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

/// Table of a finished study.
pub fn convergence_table(ui: &mut egui::Ui, s: &Study) {
    for ((l, n), t) in s.levels.iter().zip(&s.numerics).zip(&s.seconds) {
        ui.label(tf!("{:.0} kHz, mailles × {:.2} : {t:.1} s ; sous-pas CFL {}, limiteur de combustion {} pas, limiteur de débit {} pas", "{:.0} kHz, cells × {:.2}: {t:.1} s; CFL substeps {}, combustion limiter {} steps, flow limiter {} steps",
            l.rate_multiplier * 48.0,
            l.cell_scale,
            n.cfl_substeps,
            n.burn_limited,
            n.outflow_limited
        ));
    }
    egui::Grid::new("convergence").striped(true).show(ui, |ui| {
        for h in [t!("Grandeur", "Quantity"), t!("Fin", "Fine"), t!("Moyen", "Medium"), t!("Grossier", "Coarse"), t!("Ordre", "Order"), t!("Extrapolé", "Extrapolated"), t!("Incertitude (GCI)", "Uncertainty (GCI)")] {
            ui.strong(h);
        }
        ui.end_row();
        for e in &s.estimates {
            ui.label(if e.unit.is_empty() { e.name.to_string() } else { format!("{} ({})", e.name, e.unit) });
            for v in e.values {
                ui.label(format!("{v:.4}"));
            }
            ui.label(e.order.map_or("—".into(), |p| format!("{p:.2}")));
            ui.label(e.extrapolated.map_or("—".into(), |v| format!("{v:.4}")));
            ui.label(e.gci.map_or("—".into(), |g| format!("{:.3} %", g * 100.0)));
            ui.end_row();
        }
    });
    ui.small(
        t!("Trois niveaux, pas de temps et mailles divisés par 2 à chaque niveau ; extrapolation de Richardson et indice GCI \
         (Roache 1994, Celik et al. 2008). Un ordre très éloigné de 1 à 2 signale des niveaux hors du domaine asymptotique : \
         l'incertitude est alors indicative. « — » : convergence oscillante ou déjà atteinte.", "Three levels, time step and cells divided by 2 at each level; Richardson extrapolation and GCI index (Roache 1994, Celik et al. 2008). An order far from 1 to 2 means that the levels are outside the asymptotic range: the uncertainty is then only indicative. “—”: oscillating or already reached convergence."),
    );
}

/// CSV header of [`points_to_csv`].
pub const CSV_HEADER: &str = "rpm,advance_deg,imep_bar,bmep_bar,torque_nm,power_kw,ve,bsfc_g_kwh,p_max_bar,knock_deg,egt_k,coolant_k,exhaust_valve_k";

/// Formats the points as CSV (header + one row per point; empty `knock_deg` means no knock).
pub fn points_to_csv(points: &[BenchPoint]) -> String {
    let mut s = String::from(CSV_HEADER);
    s.push('\n');
    for p in points {
        let r = &p.result;
        let knock = r.knock_angle.map(|k| format!("{k}")).unwrap_or_default();
        let _ = writeln!(
            s,
            "{},{},{},{},{},{},{},{},{},{},{},{},{}",
            p.rpm,
            p.advance_deg,
            r.imep / 1e5,
            r.bmep / 1e5,
            r.torque,
            r.power / 1e3,
            r.volumetric_efficiency,
            r.bsfc,
            r.p_max / 1e5,
            knock,
            r.exhaust_temperature,
            r.wall_temperatures[4],
            r.wall_temperatures[1],
        );
    }
    s
}

fn curve(ui: &mut egui::Ui, id: &str, ylabel: &str, series: &[(&str, egui::Color32, Vec<[f64; 2]>)]) {
    Plot::new(id.to_string())
        .y_axis_min_width(42.0)
        .height(190.0)
        .x_axis_label(t!("tr/min", "rpm"))
        .y_axis_label(ylabel.to_string())
        .legend(Legend::default())
        .show(ui, |pui| {
            for (name, color, pts) in series {
                pui.line(Line::new(name.to_string(), PlotPoints::from(pts.clone())).color(*color).width(1.6_f32));
                pui.points(Points::new(name.to_string(), PlotPoints::from(pts.clone())).color(*color).radius(3.0_f32));
            }
        });
}

/// Torque/power, VE, BSFC and temperature curves of the bench points.
pub fn bench_plots(ui: &mut egui::Ui, points: &[BenchPoint]) {
    if points.is_empty() {
        ui.label(t!("aucun point de banc", "no bench point yet"));
        return;
    }
    let mut pts: Vec<&BenchPoint> = points.iter().collect();
    pts.sort_by(|a, b| a.rpm.total_cmp(&b.rpm));
    let xy = |f: &dyn Fn(&BenchPoint) -> f64| -> Vec<[f64; 2]> { pts.iter().map(|p| [p.rpm, f(p)]).collect() };
    egui::ScrollArea::vertical().show(ui, |ui| {
        ui.columns(2, |cols| {
            curve(&mut cols[0], "bench_torque", t!("couple (N·m)", "torque (N·m)"), &[(t!("couple", "torque"), BLUE, xy(&|p| p.result.torque))]);
            curve(&mut cols[1], "bench_power", t!("puissance (kW)", "power (kW)"), &[(t!("puissance", "power"), RED, xy(&|p| p.result.power / 1e3))]);
            curve(&mut cols[0], "bench_bmep", t!("PME (bar)", "BMEP (bar)"), &[(t!("PME", "BMEP"), GREEN, xy(&|p| p.result.bmep / 1e5))]);
            curve(&mut cols[1], "bench_ve", t!("rendement volumétrique", "volumetric efficiency"), &[(t!("remplissage", "VE"), ORANGE, xy(&|p| p.result.volumetric_efficiency))]);
            curve(&mut cols[0], "bench_bsfc", t!("CSE (g/kWh)", "BSFC (g/kWh)"), &[(t!("CSE", "BSFC"), PURPLE, xy(&|p| p.result.bsfc))]);
            curve(&mut cols[1], "bench_pmax", "p max (bar)", &[("p max", BLUE, xy(&|p| p.result.p_max / 1e5))]);
            curve(&mut cols[0], "bench_egt", t!("T échappement (°C)", "exhaust gas T (°C)"), &[(t!("T éch.", "EGT"), RED, xy(&|p| p.result.exhaust_temperature - 273.15))]);
            curve(&mut cols[1], "bench_adv", t!("avance à l'allumage (° av. PMH)", "spark advance (° BTDC)"), &[(t!("avance", "advance"), GREEN, xy(&|p| p.advance_deg))]);
        });
    });
}

#[cfg(test)]
mod tests {
    use super::*;

    impl Bench {
        fn start_with_points(points: Vec<BenchPoint>) -> Self {
            Bench {
                points,
                rx: None,
                cancel: Arc::default(),
                done: Arc::default(),
                total: 0,
                thread: None,
            }
        }
    }

    fn synthetic(rpm: f64, knock: Option<f64>) -> BenchPoint {
        BenchPoint {
            rpm,
            advance_deg: 22.0,
            result: CycleResult {
                rpm,
                imep: 11.5e5,
                fmep: 1.5e5,
                bmep: 10.0e5,
                torque: 45.25,
                power: rpm * 0.01 * 1e3,
                volumetric_efficiency: 0.85,
                bsfc: 270.5,
                brake_efficiency: 0.3,
                p_max: 52.5e5,
                angle_p_max: 14.0,
                burn_angles: [Some(-5.0), Some(8.0), Some(20.0)],
                knock_angle: knock,
                fuel_mass: 3e-5,
                air_mass: 4e-4,
                residual_fraction: 0.05,
                exhaust_temperature: 1100.0,
                energy_split: [0.3, 0.05, 0.2, 0.45],
                wall_temperatures: [500.0, 700.0, 450.0, 400.0, 360.0, 370.0],
                cylinders: Vec::new(),
                misfires: 0,
                trapping_efficiency: 0.0,
                pmep: 0.0,
                duct_fuel_burned: [0.0; 2],
                chemical_loss: 0.0,
            },
        }
    }

    #[test]
    fn csv_round_trip() {
        let pts = vec![synthetic(3000.0, None), synthetic(4000.0, Some(12.5))];
        let dir = std::env::temp_dir().join("motorsim_bench_csv_test");
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("bench.csv");
        let b = Bench::start_with_points(pts.clone());
        b.export_csv(&path).unwrap();
        let text = std::fs::read_to_string(&path).unwrap();
        let mut lines = text.lines();
        assert_eq!(lines.next().unwrap(), CSV_HEADER);
        for p in &pts {
            let f: Vec<&str> = lines.next().unwrap().split(',').collect();
            assert_eq!(f.len(), CSV_HEADER.split(',').count());
            let num = |i: usize| f[i].parse::<f64>().unwrap();
            assert_eq!(num(0), p.rpm);
            assert_eq!(num(1), p.advance_deg);
            assert!((num(2) - 11.5).abs() < 1e-9);
            assert!((num(3) - 10.0).abs() < 1e-9);
            assert_eq!(num(4), 45.25);
            assert!((num(5) - p.result.power / 1e3).abs() < 1e-9);
            assert_eq!(num(6), 0.85);
            assert_eq!(num(7), 270.5);
            assert!((num(8) - 52.5).abs() < 1e-9);
            assert_eq!(f[9].parse::<f64>().ok(), p.result.knock_angle);
            assert_eq!(num(10), 1100.0);
            assert_eq!(num(11), 360.0);
            assert_eq!(num(12), 700.0);
        }
        assert!(lines.next().is_none());
    }

    #[test]
    #[ignore = "runs real engine cycles (about a minute in release)"]
    fn tiny_bench_run() {
        let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../../presets/single_cylinder_4t_si.toml");
        let cfg = EngineConfig::load(path).expect("preset");
        let mut b = Bench::start(cfg, vec![3000.0], false);
        let t0 = std::time::Instant::now();
        while b.is_running() && t0.elapsed().as_secs() < 300 {
            b.poll();
            std::thread::sleep(std::time::Duration::from_millis(50));
        }
        let pts = b.poll().to_vec();
        assert_eq!(pts.len(), 1);
        assert_eq!(b.progress(), 1.0);
        let r = &pts[0].result;
        assert!(r.torque > 5.0 && r.power > 0.0 && r.volumetric_efficiency > 0.3, "{r:?}");
    }
}
