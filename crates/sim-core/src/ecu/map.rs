//! Calibration table of the control unit: a value over engine speed and load.

use crate::{t, tf};
/// Most rows or columns of a map.
pub const MAX_AXIS: usize = 24;

/// Table over engine speed (columns, rad/s) and load (rows, Pa or throttle opening), bilinear between
/// its nodes and constant beyond its edges.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Map2 {
    speeds: Vec<f64>,
    loads: Vec<f64>,
    /// Row by row (one row per load).
    values: Vec<f64>,
}

/// Interval of `x` in an increasing axis and place in it, 0..1.
fn locate(axis: &[f64], x: f64) -> (usize, f64) {
    let n = axis.len();
    if n < 2 || x.is_nan() {
        return (0, 0.0);
    }
    let i = axis.partition_point(|&a| a <= x).clamp(1, n - 1) - 1;
    (i, ((x - axis[i]) / (axis[i + 1] - axis[i])).clamp(0.0, 1.0))
}

fn valid_axis(a: &[f64]) -> bool {
    !a.is_empty() && a.len() <= MAX_AXIS && a.iter().all(|x| x.is_finite()) && a.windows(2).all(|w| w[1] > w[0])
}

impl Map2 {
    /// A map from its axes (strictly increasing) and values, row by row.
    pub fn new(speeds: Vec<f64>, loads: Vec<f64>, values: Vec<f64>) -> Result<Map2, String> {
        if !valid_axis(&speeds) || !valid_axis(&loads) {
            return Err(tf!("map axes must increase and hold 1 to {MAX_AXIS} values"));
        }
        if values.len() != speeds.len() * loads.len() {
            return Err(tf!("a map of {} loads and {} speeds needs {} values, not {}", loads.len(), speeds.len(), speeds.len() * loads.len(), values.len()));
        }
        if values.iter().any(|v| !v.is_finite()) {
            return Err(t!("map values must be finite").into());
        }
        Ok(Map2 { speeds, loads, values })
    }

    /// A map computed at every node: `f(speed, load)`.
    pub fn from_fn(speeds: &[f64], loads: &[f64], f: impl Fn(f64, f64) -> f64) -> Map2 {
        let values = loads.iter().flat_map(|&l| speeds.iter().map(move |&s| (s, l))).map(|(s, l)| f(s, l)).collect();
        Map2 { speeds: speeds.to_vec(), loads: loads.to_vec(), values }
    }

    /// Speeds of the columns, rad/s.
    pub fn speeds(&self) -> &[f64] {
        &self.speeds
    }

    /// Loads of the rows.
    pub fn loads(&self) -> &[f64] {
        &self.loads
    }

    /// Values, row by row.
    pub fn values(&self) -> &[f64] {
        &self.values
    }

    /// Values, for editing.
    pub fn values_mut(&mut self) -> &mut [f64] {
        &mut self.values
    }

    /// Index of a node.
    pub fn index(&self, load: usize, speed: usize) -> usize {
        load * self.speeds.len() + speed
    }

    /// The nodes around a point and their weights (sum 1; repeated nodes at the edges).
    pub fn weights(&self, speed: f64, load: f64) -> [(usize, f64); 4] {
        let ((i, x), (j, y)) = (locate(&self.speeds, speed), locate(&self.loads, load));
        let (i1, j1) = ((i + 1).min(self.speeds.len() - 1), (j + 1).min(self.loads.len() - 1));
        [
            (self.index(j, i), (1.0 - x) * (1.0 - y)),
            (self.index(j, i1), x * (1.0 - y)),
            (self.index(j1, i), (1.0 - x) * y),
            (self.index(j1, i1), x * y),
        ]
    }

    /// Value at a point.
    pub fn at(&self, speed: f64, load: f64) -> f64 {
        self.weights(speed, load).iter().map(|&(k, w)| w * self.values[k]).sum()
    }

    /// Changes the nodes around a point, each by its weight, so that the value there moves by `d`; nodes
    /// stay in `[-limit, limit]`. Returns the change obtained.
    pub fn nudge(&mut self, speed: f64, load: f64, d: f64, limit: f64) -> f64 {
        let before = self.at(speed, load);
        let w = self.weights(speed, load);
        let s: f64 = w.iter().map(|x| x.1 * x.1).sum();
        for (k, w) in w {
            self.values[k] = (self.values[k] + d * w / s).clamp(-limit, limit);
        }
        self.at(speed, load) - before
    }

    /// The same surface on other axes.
    pub fn resampled(&self, speeds: &[f64], loads: &[f64]) -> Map2 {
        Map2::from_fn(speeds, loads, |s, l| self.at(s, l))
    }

    /// Whether both maps have the same axes.
    pub fn same_axes(&self, o: &Map2) -> bool {
        self.speeds == o.speeds && self.loads == o.loads
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn map() -> Map2 {
        Map2::from_fn(&[100.0, 200.0, 400.0], &[20e3, 60e3, 100e3], |s, l| 1.0 + s * 1e-3 + l * 1e-6 + s * l * 1e-9)
    }

    #[test]
    fn nodes_are_exact_and_the_surface_is_continuous_and_bounded() {
        let m = map();
        for (j, &l) in m.loads().iter().enumerate() {
            for (i, &s) in m.speeds().iter().enumerate() {
                assert!((m.at(s, l) - m.values()[m.index(j, i)]).abs() < 1e-14);
            }
        }
        // A bilinear surface is reproduced everywhere inside.
        let f = |s: f64, l: f64| 1.0 + s * 1e-3 + l * 1e-6 + s * l * 1e-9;
        assert!((m.at(317.0, 71e3) - f(317.0, 71e3)).abs() < 1e-12);
        // Continuous across a node, held beyond the edges.
        assert!((m.at(200.0 - 1e-9, 60e3) - m.at(200.0 + 1e-9, 60e3)).abs() < 1e-10);
        assert_eq!(m.at(1e4, 1e9), m.at(400.0, 100e3));
        assert_eq!(m.at(-1.0, 0.0), m.at(100.0, 20e3));
        assert!(m.at(f64::NAN, 50e3).is_finite());
    }

    #[test]
    fn nudge_moves_the_value_there_by_the_amount() {
        let mut m = map().resampled(&[100.0, 200.0, 400.0], &[20e3, 60e3, 100e3]);
        m.values_mut().fill(0.0);
        for (s, l) in [(150.0, 30e3), (200.0, 60e3), (390.0, 99e3)] {
            assert!((m.nudge(s, l, 0.01, 1.0) - 0.01).abs() < 1e-12);
        }
        assert!(m.nudge(150.0, 30e3, 9.0, 0.25) < 0.26);
        assert!(m.values().iter().all(|v| v.abs() <= 0.25));
    }

    #[test]
    fn bad_maps_are_refused() {
        assert!(Map2::new(vec![1.0, 1.0], vec![1.0], vec![0.0; 2]).is_err());
        assert!(Map2::new(vec![1.0, 2.0], vec![1.0], vec![0.0; 3]).is_err());
        assert!(Map2::new(vec![1.0, 2.0], vec![1.0], vec![0.0, f64::NAN]).is_err());
        assert!(Map2::new(vec![1.0], vec![1.0], vec![3.0]).unwrap().at(5.0, 5.0) == 3.0);
    }
}
