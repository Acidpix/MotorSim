//! Ringing of the sheet metal of an exhaust (the metallic note of a two-stroke expansion chamber).
//!
//! Each duct is a thin steel shell. Its natural frequencies are those of a simply supported thin cylinder
//! (Soedel, *Vibrations of Shells and Plates*, 3rd ed., 2004, §6.12), a cone being taken at its mean diameter **[S]**:
//! `w² = E / (rho a²) [ l⁴ / (l² + n²)² + (h/a)² (n² + l²)² / (12 (1 − nu²)) ]`, `l = m pi a / L`.
//!
//! The excitation is the rate of change of the simulated gas pressure at mid length. A uniform pressure would only
//! drive the breathing mode of a perfect cylinder: the share that reaches the other modes (welds, mounts, ovality),
//! the damping and the level are **[SE]**, chosen by ear: **not physical**.

use crate::model::ShellSource;
use std::f64::consts::PI;

/// Poisson's ratio of the wall metals **[S]**.
const POISSON: f64 = 0.3;
/// Modes kept per duct, the lowest ones.
const MODES: usize = 6;
/// Highest mode kept, Hz.
const MAX_HZ: f64 = 12_000.0;
/// Damping ratio of a welded thin-walled exhaust **[SE]**: 13 ms of ringing at 3 kHz.
pub(crate) const DAMPING: f64 = 0.004;
/// Source (pressure at 1 m, Pa·m) per unit of wall area (m²) and of pressure rate (Pa/s) **[SE]**.
const COUPLING: f64 = 9.0e-6;

/// Natural frequency of the mode (`m` half waves along the duct, `n` around it), Hz.
fn frequency(s: &ShellSource, m: u32, n: u32) -> f64 {
    let a = 0.25 * (s.diameter_left + s.diameter_right);
    let l = f64::from(m) * PI * a / s.length;
    let k = l * l + f64::from(n * n);
    let bending = (s.thickness / a).powi(2) / (12.0 * (1.0 - POISSON * POISSON));
    let omega2 = s.young / (s.density * a * a) * (l.powi(4) / (k * k) + bending * k * k);
    omega2.sqrt() / (2.0 * PI)
}

/// The lowest natural frequencies of the duct, Hz, rising.
pub(crate) fn modes(s: &ShellSource) -> Vec<f64> {
    let mut f: Vec<f64> = (1..=2).flat_map(|m| (2..=8).map(move |n| frequency(s, m, n))).filter(|&f| f < MAX_HZ).collect();
    f.sort_by(f64::total_cmp);
    f.truncate(MODES);
    f
}

/// Excitation of one duct: from its gas pressure to the drive of its modes.
#[derive(Debug, Clone)]
pub(crate) struct ShellDrive {
    scale: f64,
    fs: f64,
    previous: Option<f64>,
}

impl ShellDrive {
    pub(crate) fn new(s: &ShellSource, fs: f64) -> Self {
        let area = PI * 0.5 * (s.diameter_left + s.diameter_right) * s.length;
        Self { scale: COUPLING * area, fs, previous: None }
    }

    /// Drive of the step, Pa·m; `None` (still simulation) keeps the last pressure.
    pub(crate) fn step(&mut self, pressure: Option<f64>) -> f64 {
        let Some(p) = pressure else { return 0.0 };
        let previous = self.previous.replace(p).unwrap_or(p);
        self.scale * (p - previous) * self.fs
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn steel(diameter: f64) -> ShellSource {
        ShellSource { length: 0.1, diameter_left: diameter, diameter_right: diameter, thickness: 1.0e-3, young: 200.0e9, density: 7832.0, position: [0.0; 3] }
    }

    #[test]
    fn a_narrower_duct_rings_higher() {
        let (wide, narrow) = (modes(&steel(0.112)), modes(&steel(0.06)));
        assert_eq!(wide.len(), MODES);
        assert!(wide[0] > 1_000.0 && wide[0] < 4_000.0, "{wide:?}");
        assert!(narrow[0] > wide[0], "{narrow:?} {wide:?}");
    }

    #[test]
    fn a_steady_or_absent_pressure_drives_nothing() {
        let mut d = ShellDrive::new(&steel(0.112), 96_000.0);
        assert_eq!(d.step(Some(2.0e5)), 0.0);
        assert_eq!(d.step(Some(2.0e5)), 0.0);
        assert_eq!(d.step(None), 0.0);
        assert!(d.step(Some(2.1e5)) > 0.0);
    }
}
