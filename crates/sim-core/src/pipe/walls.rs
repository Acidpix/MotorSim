//! Pipe wall nodes (architecture §6.4): axial conduction, outside convection and radiation, and the
//! implicit (backward Euler, linearised) wall step applied to the gas heat accumulated since the last
//! call. In external mode the nodes are not integrated: the caller sets their temperature and collects
//! the gas heat.

use std::f64::consts::PI;

use super::{ExternalConvection, PipeWallSpec};
use crate::thermal::convection::{churchill_bernstein, churchill_chu_horizontal_cylinder, nusselt_to_h, radiation_coefficient};
use crate::thermo::transport;

/// Standard gravity, m/s².
const G: f64 = 9.806_65;
/// Ambient pressure for the air properties of the outside film, Pa (standard atmosphere).
const P_ATM: f64 = 101_325.0;
/// Specific gas constant of dry air, J/(kg·K) (Incropera 2011, Table A.4 values).
const R_AIR: f64 = 287.05;
/// Specific heat of air at ~300 K, J/(kg·K) (Incropera 2011, Table A.4).
const CP_AIR: f64 = 1007.0;

/// Annular wall cross-section for inner diameter `d` and thickness `t`, m².
fn annulus(d: f64, t: f64) -> f64 {
    0.25 * PI * ((d + 2.0 * t).powi(2) - d * d)
}

#[derive(Clone)]
pub(super) struct WallNodes {
    /// Wall node index of each gas cell.
    pub(super) cell_node: Vec<usize>,
    /// Wall node temperatures, K.
    pub(super) temp: Vec<f64>,
    /// Gas→wall energy accumulated since the last wall step (or `take_wall_heat`), J.
    pub(super) pending: Vec<f64>,
    /// Capacity scale factor k: capacities are divided by k.
    pub(super) scale: f64,
    /// Cumulative heat flow from the walls to the ambient, J.
    pub(super) to_ambient: f64,
    /// Whether the nodes are integrated by the pipe (false: external wall mode).
    pub(super) integrated: bool,
    cap: Vec<f64>,
    len: Vec<f64>,
    d_in: Vec<f64>,
    thickness: f64,
    k_wall: f64,
    ins_resistance: f64,
    emissivity: f64,
    t_amb: f64,
    natural: bool,
}

impl WallNodes {
    /// Builds the wall nodes over the cells of diameters `d` and length `dx` each.
    pub(super) fn new(spec: &PipeWallSpec, d: &[f64], dx: f64, integrated: bool) -> Self {
        let n = d.len();
        let length = dx * n as f64;
        let nn = if spec.segment_length > 0.0 {
            ((length / spec.segment_length).round() as usize).clamp(1, n)
        } else {
            1
        };
        let cell_node: Vec<usize> =
            (0..n).map(|i| ((((i as f64) + 0.5) * nn as f64 / n as f64) as usize).min(nn - 1)).collect();
        let mut count = vec![0usize; nn];
        let mut dsum = vec![0.0; nn];
        for i in 0..n {
            count[cell_node[i]] += 1;
            dsum[cell_node[i]] += d[i];
        }
        let len: Vec<f64> = count.iter().map(|&c| c as f64 * dx).collect();
        let d_in: Vec<f64> = (0..nn).map(|k| dsum[k] / count[k] as f64).collect();
        // Volumetric heat capacity from the material tables (Incropera 2011, Table A.1).
        let rho_c = spec.material.density().si() * spec.material.specific_heat().si();
        let cap: Vec<f64> = (0..nn).map(|k| rho_c * annulus(d_in[k], spec.thickness) * len[k]).collect();
        // Insulation: planar series resistance per unit area, t/k [S].
        let ins_resistance = spec.insulation.map_or(0.0, |(k, t)| t / k);
        WallNodes {
            cell_node,
            temp: vec![spec.initial_temperature; nn],
            pending: vec![0.0; nn],
            scale: 1.0,
            to_ambient: 0.0,
            integrated,
            cap,
            len,
            d_in,
            thickness: spec.thickness,
            k_wall: spec.material.conductivity().si(),
            ins_resistance,
            emissivity: spec.emissivity,
            t_amb: spec.ambient_temperature,
            natural: matches!(spec.external, ExternalConvection::Natural),
        }
    }

    /// Outside heat transfer coefficient (convection + linearised radiation), W/(m²·K).
    /// Natural: Churchill and Chu (1975) horizontal cylinder; forced: Churchill and Bernstein (1977)
    /// with `air_speed`. Air properties at the film temperature (Incropera 2011, App. A).
    fn outer_h(&self, tw: f64, d_out: f64, air_speed: f64) -> f64 {
        let ta = self.t_amb;
        let tf = 0.5 * (tw + ta);
        let rho_f = P_ATM / (R_AIR * tf);
        let nu = transport::air_viscosity(tf) / rho_f;
        let k = transport::air_conductivity(tf);
        let pr = transport::prandtl(CP_AIR, tf);
        let alpha = k / (rho_f * CP_AIR);
        let h_conv = if self.natural {
            let ra = G / tf * (tw - ta).abs() * d_out.powi(3) / (nu * alpha);
            nusselt_to_h(churchill_chu_horizontal_cylinder(ra, pr), k, d_out)
        } else {
            let re = air_speed * d_out / nu;
            nusselt_to_h(churchill_bernstein(re, pr), k, d_out)
        };
        h_conv + radiation_coefficient(self.emissivity, tw, ta)
    }

    /// Implicit wall step over `dt`: backward Euler on every node, linearised outside exchange.
    /// Conservation: `Σ C_k ΔT_k = Σ pending − Σ G_out (T_new − T_amb) dt` exactly.
    pub(super) fn step(&mut self, dt: f64, air_speed: f64) {
        if !self.integrated {
            return;
        }
        let nn = self.temp.len();
        let a_w: Vec<f64> = self.d_in.iter().map(|&d| annulus(d, self.thickness)).collect();
        // Axial conduction between neighbouring nodes, W/K.
        let g_ax: Vec<f64> = (0..nn.saturating_sub(1))
            .map(|k| self.k_wall * 0.5 * (a_w[k] + a_w[k + 1]) / (0.5 * (self.len[k] + self.len[k + 1])))
            .collect();
        // Outside conductance (per node), W/K, outer surface h linearised at the old temperature.
        let g_out: Vec<f64> = (0..nn)
            .map(|k| {
                let d_out = self.d_in[k] + 2.0 * self.thickness;
                let h = self.outer_h(self.temp[k], d_out, air_speed).max(1e-9);
                PI * d_out * self.len[k] / (self.ins_resistance + 1.0 / h)
            })
            .collect();
        let mut lo = vec![0.0; nn];
        let mut di = vec![0.0; nn];
        let mut up = vec![0.0; nn];
        let mut rhs = vec![0.0; nn];
        for k in 0..nn {
            let c = self.cap[k] / self.scale;
            let mut diag = c / dt + g_out[k];
            if k > 0 {
                diag += g_ax[k - 1];
                lo[k] = -g_ax[k - 1];
            }
            if k + 1 < nn {
                diag += g_ax[k];
                up[k] = -g_ax[k];
            }
            di[k] = diag;
            rhs[k] = c * self.temp[k] / dt + self.pending[k] / dt + g_out[k] * self.t_amb;
        }
        // Thomas algorithm (tridiagonal solve).
        let mut cp = vec![0.0; nn];
        let mut dp = vec![0.0; nn];
        cp[0] = up[0] / di[0];
        dp[0] = rhs[0] / di[0];
        for k in 1..nn {
            let m = di[k] - lo[k] * cp[k - 1];
            cp[k] = up[k] / m;
            dp[k] = (rhs[k] - lo[k] * dp[k - 1]) / m;
        }
        let mut x = vec![0.0; nn];
        x[nn - 1] = dp[nn - 1];
        for k in (0..nn - 1).rev() {
            x[k] = dp[k] - cp[k] * x[k + 1];
        }
        for k in 0..nn {
            self.to_ambient += g_out[k] * (x[k] - self.t_amb) * dt;
            self.temp[k] = x[k];
            self.pending[k] = 0.0;
        }
    }

    /// Energy stored in the wall nodes relative to 0 K, J (capacity scale applied).
    pub(super) fn energy(&self) -> f64 {
        self.cap.iter().zip(&self.temp).map(|(c, t)| c / self.scale * t).sum()
    }

    /// Capacity-weighted mean wall temperature, K.
    pub(super) fn mean_temp(&self) -> f64 {
        let c: f64 = self.cap.iter().sum();
        self.cap.iter().zip(&self.temp).map(|(c, t)| c * t).sum::<f64>() / c
    }

    /// Sum of gas→wall energy not yet applied to the nodes, J.
    pub(super) fn pending_total(&self) -> f64 {
        self.pending.iter().sum()
    }

    /// Sets every node to temperature `t` (external mode).
    pub(super) fn set_uniform(&mut self, t: f64) {
        self.temp.fill(t);
    }
}
