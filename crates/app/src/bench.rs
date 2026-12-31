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
use sim_core::ecu::calibrate::best_advance;
use sim_core::ecu::has_ignition;
use sim_core::engine::dyno::{self, speed_range};
use sim_core::engine::{CycleResult, EngineConfig};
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
    /// Speeds whose point failed or did not settle, rpm: told, never drawn as a value.
    unsettled: Vec<f64>,
    rx: Option<mpsc::Receiver<(f64, Option<BenchPoint>)>>,
    cancel: Arc<AtomicBool>,
    done: Arc<AtomicUsize>,
    total: usize,
    threads: Vec<JoinHandle<()>>,
}

/// Range of a sweep suited to an engine, rpm: from, to, step. It stops below the speed where spark or fuel is cut.
pub fn default_range(cfg: &EngineConfig) -> (f64, f64, f64) {
    let rpm = 60.0 / std::f64::consts::TAU;
    let (lo, hi) = speed_range(cfg);
    let step = if (hi - lo) * rpm < 3000.0 { 250.0 } else { 500.0 };
    ((lo * rpm / step - 1e-6).ceil() * step, ((hi * rpm - 1.0) / step).floor() * step, step)
}

/// Settled cycle, if the engine runs and does settle.
fn converge(b: &mut dyno::Bench) -> Option<CycleResult> {
    b.settle().ok().filter(|(_, settled)| *settled).map(|(r, _)| r)
}

/// Cycles for a change of advance to settle: the boost of a turbocharger follows it.
const ADVANCE_CYCLES: usize = 60;

/// One point; `None` if the engine does not run or settle there, or if cancelled.
fn run_point(cfg: &EngineConfig, rpm: f64, search: bool, cancel: &AtomicBool) -> Option<BenchPoint> {
    let mut b = dyno::Bench::new(cfg, AngularVelocity::from_rpm(rpm).si()).ok()?;
    if cancel.load(Ordering::Relaxed) {
        return None;
    }
    if search && has_ignition(cfg) {
        let guess = b.engine.spark_advance();
        best_advance(&mut b.engine, guess, 0.0, ADVANCE_CYCLES, cancel).ok()?.filter(|s| s.fires)?;
    }
    let result = converge(&mut b)?;
    Some(BenchPoint { rpm, advance_deg: b.engine.spark_advance().to_degrees(), result })
}

/// Threads for a computation while the simulation is stopped: every core but one, left to the interface.
pub fn workers(jobs: usize) -> usize {
    std::thread::available_parallelism().map_or(2, |n| n.get()).saturating_sub(1).clamp(1, jobs.max(1))
}

impl Bench {
    /// Starts a sweep over `rpms` (full load) on a clone of `cfg`; `search` looks for the
    /// knock-limited best advance at each speed. One thread per speed at a time.
    pub fn start(mut cfg: EngineConfig, rpms: Vec<f64>, search: bool) -> Self {
        let (tx, rx) = mpsc::channel();
        let cancel = Arc::new(AtomicBool::new(false));
        let done = Arc::new(AtomicUsize::new(0));
        let total = rpms.len();
        cfg.threads = 1;
        let work = Arc::new((cfg, rpms, AtomicUsize::new(0)));
        let threads = (0..workers(total))
            .filter_map(|_| {
                let (work, tx, cancel, done) = (Arc::clone(&work), tx.clone(), Arc::clone(&cancel), Arc::clone(&done));
                let run = move || {
                    let (cfg, rpms, next) = &*work;
                    while let Some(&rpm) = rpms.get(next.fetch_add(1, Ordering::Relaxed)) {
                        if cancel.load(Ordering::Relaxed) {
                            break;
                        }
                        let p = run_point(cfg, rpm, search, &cancel);
                        if cancel.load(Ordering::Relaxed) || tx.send((rpm, p)).is_err() {
                            break;
                        }
                        done.fetch_add(1, Ordering::Relaxed);
                    }
                };
                std::thread::Builder::new().name("pistonforge-bench".into()).spawn(run).ok()
            })
            .collect();
        Bench { points: Vec::new(), unsettled: Vec::new(), rx: Some(rx), cancel, done, total, threads }
    }

    /// Collects finished points; returns all points so far.
    pub fn poll(&mut self) -> &[BenchPoint] {
        if let Some(rx) = &self.rx {
            while let Ok((rpm, p)) = rx.try_recv() {
                match p {
                    Some(p) => self.points.push(p),
                    None => self.unsettled.push(rpm),
                }
                // The speeds end in any order.
                self.points.sort_by(|a, b| a.rpm.total_cmp(&b.rpm));
                self.unsettled.sort_by(f64::total_cmp);
            }
        }
        &self.points
    }

    /// Speeds without a value, rpm: the engine did not settle or could not run.
    pub fn unsettled(&self) -> &[f64] {
        &self.unsettled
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
        self.threads.iter().any(|t| !t.is_finished())
    }

    /// Stops the sweep (each thread finishes its current engine run first).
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
        for t in self.threads.drain(..) {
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
            .name("pistonforge-convergence".into())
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
        ui.label(tf!("{:.0} kHz, cells × {:.2}: {t:.1} s; CFL substeps {}, combustion limiter {} steps, flow limiter {} steps",
            l.rate_multiplier * 48.0,
            l.cell_scale,
            n.cfl_substeps,
            n.burn_limited,
            n.outflow_limited
        ));
    }
    egui::Grid::new("convergence").striped(true).show(ui, |ui| {
        for h in [t!("Quantity"), t!("Fine"), t!("Medium"), t!("Coarse"), t!("Order"), t!("Extrapolated"), t!("Uncertainty (GCI)")] {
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
        t!("Three levels, time step and cells divided by 2 at each level; Richardson extrapolation and GCI index (Roache 1994, Celik et al. 2008). An order far from 1 to 2 means that the levels are outside the asymptotic range: the uncertainty is then only indicative. “—”: oscillating or already reached convergence."),
    );
}

/// CSV header of [`points_to_csv`].
pub const CSV_HEADER: &str = "rpm,advance_deg,imep_bar,bmep_bar,torque_nm,power_kw,ve,bsfc_g_kwh,p_max_bar,knock_deg,egt_k,coolant_k,exhaust_valve_k,power_ps";

/// Formats the points as CSV (header + one row per point; empty `knock_deg` means no knock).
pub fn points_to_csv(points: &[BenchPoint]) -> String {
    let mut s = String::from(CSV_HEADER);
    s.push('\n');
    for p in points {
        let r = &p.result;
        let knock = r.knock_angle.map(|k| format!("{k}")).unwrap_or_default();
        let _ = writeln!(
            s,
            "{},{},{},{},{},{},{},{},{},{},{},{},{},{}",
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
            // Metric horsepower (735.49875 W), last so that the columns above keep their place.
            r.power / 735.49875,
        );
    }
    s
}

fn curve(ui: &mut egui::Ui, id: &str, ylabel: &str, series: &[(&str, egui::Color32, Vec<[f64; 2]>)]) {
    Plot::new(id.to_string()).grid_color(crate::theme::edge())
        .y_axis_min_width(42.0)
        .height(190.0)
        .x_axis_label(t!("rpm"))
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
        ui.label(t!("no bench point yet"));
        return;
    }
    let mut pts: Vec<&BenchPoint> = points.iter().collect();
    pts.sort_by(|a, b| a.rpm.total_cmp(&b.rpm));
    let xy = |f: &dyn Fn(&BenchPoint) -> f64| -> Vec<[f64; 2]> { pts.iter().map(|p| [p.rpm, f(p)]).collect() };
    egui::ScrollArea::vertical().show(ui, |ui| {
        ui.columns(2, |cols| {
            curve(&mut cols[0], "bench_torque", t!("torque (N·m)"), &[(t!("torque"), BLUE, xy(&|p| p.result.torque))]);
            curve(&mut cols[1], "bench_power", t!("power (kW)"), &[(t!("power"), RED, xy(&|p| p.result.power / 1e3))]);
            curve(&mut cols[0], "bench_bmep", t!("BMEP (bar)"), &[(t!("BMEP"), GREEN, xy(&|p| p.result.bmep / 1e5))]);
            curve(&mut cols[1], "bench_ve", t!("volumetric efficiency"), &[(t!("VE"), ORANGE, xy(&|p| p.result.volumetric_efficiency))]);
            curve(&mut cols[0], "bench_bsfc", t!("BSFC (g/kWh)"), &[(t!("BSFC"), PURPLE, xy(&|p| p.result.bsfc))]);
            curve(&mut cols[1], "bench_pmax", "p max (bar)", &[("p max", BLUE, xy(&|p| p.result.p_max / 1e5))]);
            curve(&mut cols[0], "bench_egt", t!("exhaust gas T (°C)"), &[(t!("EGT"), RED, xy(&|p| p.result.exhaust_temperature - 273.15))]);
            curve(&mut cols[1], "bench_adv", t!("spark advance (° BTDC)"), &[(t!("advance"), GREEN, xy(&|p| p.advance_deg))]);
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
                unsettled: Vec::new(),
                rx: None,
                cancel: Arc::default(),
                done: Arc::default(),
                total: 0,
                threads: Vec::new(),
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

    /// Every engine of the library: the default sweep stays below the cut of spark or fuel.
    #[test]
    fn default_range_suits_every_preset() {
        for f in std::fs::read_dir(crate::host::presets_dir()).unwrap() {
            let cfg = crate::host::load_config(&f.unwrap().path().to_string_lossy()).unwrap();
            let (lo, hi, step) = default_range(&cfg);
            assert!(lo >= 1000.0 && hi >= lo + 4.0 * step && hi < dyno::top_speed(&cfg) * 60.0 / std::f64::consts::TAU, "{lo} {hi} {step}");
        }
    }

    #[test]
    fn csv_round_trip() {
        let pts = vec![synthetic(3000.0, None), synthetic(4000.0, Some(12.5))];
        let dir = std::env::temp_dir().join("pistonforge_bench_csv_test");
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

    /// The simulation stops for a sweep, stays stopped whatever is pressed, and goes on afterwards.
    #[test]
    #[cfg_attr(debug_assertions, ignore = "runs real engine cycles")]
    fn the_simulation_is_cut_during_a_sweep() {
        use sim_audio::runtime::ModeKind;
        let mut app = crate::App::new(crate::host::load_config(&crate::host::default_preset()).unwrap(), false);
        let wait = |app: &mut crate::App, done: &dyn Fn(&crate::App) -> bool| {
            let t0 = std::time::Instant::now();
            while !done(app) {
                assert!(t0.elapsed().as_secs() < 120);
                app.poll();
                std::thread::sleep(std::time::Duration::from_millis(5));
            }
        };
        let mode = |app: &crate::App| app.host.as_ref().unwrap().runtime.stats().mode;
        wait(&mut app, &|a| mode(a) == ModeKind::RealTime);
        app.bench = Some(Bench::start(app.cfg.clone(), vec![3000.0, 4000.0, 5000.0], false));
        app.poll();
        wait(&mut app, &|a| mode(a) == ModeKind::Pause);
        assert!(app.is_computing());
        app.do_action(crate::input::Action::Pause);
        app.start_dyno();
        app.poll();
        assert!(app.is_computing() && mode(&app) == ModeKind::Pause);
        wait(&mut app, &|a| !a.is_computing());
        wait(&mut app, &|a| mode(a) == ModeKind::RealTime);
        assert_eq!(app.bench_points.iter().map(|p| p.rpm).collect::<Vec<_>>(), [3000.0, 4000.0, 5000.0]);
    }

    /// Near the top of its range the two-stroke only runs when it comes there already lit, and goes out with too
    /// little advance: neither may spoil a point.
    #[test]
    #[cfg_attr(debug_assertions, ignore = "runs real engine cycles")]
    fn the_two_stroke_has_a_point_where_it_does_not_light_by_itself() {
        let cfg = crate::host::load_config(concat!(env!("CARGO_MANIFEST_DIR"), "/../../presets/single_cylinder_2t_125_gp.toml")).unwrap();
        let p = run_point(&cfg, 10_500.0, true, &AtomicBool::new(false)).unwrap();
        println!("{:.1}°, {:.2} bar", p.advance_deg, p.result.imep / 1e5);
        assert!(p.result.imep > 7e5 && (25.0..50.0).contains(&p.advance_deg), "{} {}", p.advance_deg, p.result.imep);
    }

    #[test]
    #[cfg_attr(debug_assertions, ignore = "runs real engine cycles")]
    fn tiny_bench_run() {
        let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../../presets/single_cylinder_4t_si_ducts.toml");
        // As the interface has it just after opening: pedal released. The bench is at full load all the same.
        let cfg = crate::host::load_config(path).expect("preset");
        assert_eq!(cfg.throttle, 0.0);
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
