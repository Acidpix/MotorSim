//! Air filter element between two pipe ends (architecture §7.3 extension).
//!
//! Pressure drop of a porous element by the Darcy-Forchheimer law (Darcy 1856, *Les fontaines
//! publiques de la ville de Dijon*; Forchheimer 1901, Z. Ver. Dtsch. Ing. 45) **[SE]**:
//! `Δp = K₁·μ·u + K₂·ρ·u²`, with `u = ṁ/(ρ·A)` the superficial velocity over the face area `A`.
//!
//! Parameterisation by the rated operating point (usual in filter catalogues, e.g. a car air filter
//! of about 2.5 kPa at 0.1 kg/s, typical, to verify against the product sheet; the order of magnitude
//! is the 2-3 kPa maximum intake restriction recommended by engine makers):
//! `Δp(ṁ) = Δp_r · (ρ_ref/ρ) · [ s·(μ/μ_ref)·x + (1−s)·x|x| ]`, `x = ṁ/ṁ_r`, with `s` the linear
//! (Darcy) share of the rated drop. At the reference gas (air at 293.15 K, 101325 Pa) this reproduces
//! `Δp_r` exactly at `ṁ_r`; at other densities and temperatures the density and viscosity scale as in
//! the Darcy-Forchheimer law (`K₁`, `K₂` constant). Density and viscosity are the mean of the two end
//! states, constant during one solve **[S]**. The face area `A` only enters through the superficial
//! velocity reported by [`AirFilter::superficial_velocity`] and the implied `K₁`, `K₂`.
//!
//! Coupling: both pipe ends are characteristic-coupled (Benson 1982): for a trial mass flow `ṁ` each
//! end has the face pressure that its outgoing Riemann invariant and the isentrope of its cell allow;
//! the root of `p_a − p_b − Δp(ṁ) = 0` (bracketed, Illinois) fixes the flow. The gas is
//! isenthalpic across the element (total enthalpy of the upstream cell, no heat exchange) **[S]**.
//! Switched off (`enabled = false`) the element is a straight connection and the result is the
//! constant-pressure junction of the two ends.

use super::junction::{branch_d, junction_fluxes};
use super::solve::illinois;
use crate::flow::face::{EndState, FaceFlux};
use crate::pipe::closure::viscosity;
use crate::thermo::mixture::GasModel;

/// Reference density of the rating (dry air, 293.15 K, 101325 Pa, R = 287.05 J/(kg·K)), kg/m³.
const RHO_REF: f64 = 101_325.0 / (287.05 * 293.15);
/// Reference temperature of the rating, K.
const T_REF: f64 = 293.15;

/// Air filter element.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct AirFilter {
    /// Face area of the element, m².
    pub area: f64,
    /// Rated mass flow, kg/s.
    pub rated_flow: f64,
    /// Pressure drop at the rated flow of the reference gas, Pa.
    pub rated_dp: f64,
    /// Linear (Darcy) share of the rated drop, 0 to 1 (0.5 typical for pleated paper, to verify:
    /// element curves are between linear and quadratic).
    pub linear_share: f64,
    /// `false` bypasses the element (straight connection).
    pub enabled: bool,
}

impl AirFilter {
    /// Pressure drop (Pa, odd in `mdot`) at mass flow `mdot` (kg/s) for gas of density `rho` and
    /// viscosity `mu`.
    pub fn pressure_drop(&self, mdot: f64, rho: f64, mu: f64) -> f64 {
        let x = mdot / self.rated_flow;
        let mu_ref = viscosity(T_REF);
        let s = self.linear_share.clamp(0.0, 1.0);
        self.rated_dp * (RHO_REF / rho) * (s * (mu / mu_ref) * x + (1.0 - s) * x * x.abs())
    }

    /// Pressure-drop law between two pipe ends, with the constants of one solve.
    pub(super) fn law(&self, a: &EndState, b: &EndState) -> FilterLaw {
        let rho = 0.5 * (a.rho + b.rho);
        let mu = viscosity(0.5 * (a.t + b.t));
        let s = self.linear_share.clamp(0.0, 1.0);
        let k = self.rated_dp * (RHO_REF / rho) / self.rated_flow;
        FilterLaw {
            k1: k * s * mu / viscosity(T_REF),
            k2: k * (1.0 - s) / self.rated_flow,
            cap: 0.5 * (a.rho * a.sound_speed() * a.area).min(b.rho * b.sound_speed() * b.area),
        }
    }

    /// Darcy coefficient `K₁` (1/m, `Δp = K₁ μ u`) implied by the rating at the reference gas.
    pub fn k1(&self) -> f64 {
        let u_r = self.rated_flow / (RHO_REF * self.area);
        self.linear_share * self.rated_dp / (viscosity(T_REF) * u_r)
    }

    /// Forchheimer coefficient `K₂` (-, `Δp = K₂ ρ u²`) implied by the rating at the reference gas.
    pub fn k2(&self) -> f64 {
        let u_r = self.rated_flow / (RHO_REF * self.area);
        (1.0 - self.linear_share) * self.rated_dp / (RHO_REF * u_r * u_r)
    }

    /// Superficial velocity through the element at mass flow `mdot` and density `rho`, m/s.
    pub fn superficial_velocity(&self, mdot: f64, rho: f64) -> f64 {
        mdot / (rho * self.area)
    }
}

/// `Δp(ṁ) = k1·ṁ + k2·ṁ|ṁ|` of a filter for given gas states, and the flow limit of the solve.
pub(super) struct FilterLaw {
    k1: f64,
    k2: f64,
    /// Half the sonic flow of the weaker end, kg/s.
    pub(super) cap: f64,
}

impl FilterLaw {
    /// Pressure drop (Pa) and its derivative by the mass flow.
    #[inline]
    pub(super) fn at(&self, m: f64) -> (f64, f64) {
        (m * (self.k1 + self.k2 * m.abs()), self.k1 + 2.0 * self.k2 * m.abs())
    }
}

/// Face pressure of a pipe end for a given mass flow into the pipe (inverse of the characteristic
/// branch law, safeguarded Newton; the branch flow increases with the face pressure).
pub(crate) fn face_pressure(e: &EndState, target: f64) -> f64 {
    let (mut lo, mut hi) = (0.0_f64, f64::INFINITY);
    let mut p = e.p;
    for _ in 0..40 {
        let (m, _, d) = branch_d(e, p);
        let f = m - target;
        if f == 0.0 {
            return p;
        }
        if f > 0.0 {
            hi = p;
        } else {
            lo = p;
        }
        let mut pn = p - f / d;
        if !(pn > lo && pn < hi) || !pn.is_finite() {
            pn = if hi.is_finite() { 0.5 * (lo + hi) } else { 2.0 * p };
            if lo == 0.0 && hi.is_finite() {
                pn = pn.max(0.01 * hi);
            }
        }
        let dp = (pn - p).abs();
        p = pn;
        if dp <= 1e-12 * p {
            break;
        }
    }
    p
}

/// Fluxes `(into a, into b)` of an air filter between the pipe ends `a` and `b`. Exactly opposite in
/// mass, energy and species. See the module documentation for the model.
pub fn air_filter_between(gas: &GasModel, filter: &AirFilter, a: &EndState, b: &EndState) -> (FaceFlux, FaceFlux) {
    let (fa, fb, _) = air_filter_between_from(gas, filter, a, b, 0.0);
    (fa, fb)
}

/// [`air_filter_between`] with the mass flow `guess` (kg/s, a → b) as the starting point of the
/// solve, e.g. the flow of the previous time step; also returns the solved flow. Same result as the
/// bracketed solve to the root tolerance, several times cheaper when the guess is close.
pub fn air_filter_between_from(gas: &GasModel, filter: &AirFilter, a: &EndState, b: &EndState, guess: f64) -> (FaceFlux, FaceFlux, f64) {
    if !filter.enabled {
        let mut out = [FaceFlux::zero(); 2];
        junction_fluxes(gas, &[*a, *b], &mut out);
        return (out[0], out[1], out[1].mass);
    }
    let rho = 0.5 * (a.rho + b.rho);
    let mu = viscosity(0.5 * (a.t + b.t));
    // |ṁ| limit: half the sonic flow of the weaker end.
    let cap = 0.5 * (a.rho * a.sound_speed() * a.area).min(b.rho * b.sound_speed() * b.area);
    // Residual in the mass flow `m` from a to b: decreasing.
    let resid = |m: f64| face_pressure(a, -m) - face_pressure(b, m) - filter.pressure_drop(m, rho, mu);
    // Safeguarded Newton from the guess: d(resid)/dm = −1/(dṁ_a/dp) − 1/(dṁ_b/dp) − dΔp/dm.
    let s_lin = filter.linear_share.clamp(0.0, 1.0);
    let k = filter.rated_dp * (RHO_REF / rho) / filter.rated_flow;
    let mu_ratio = mu / viscosity(T_REF);
    let (mut lo, mut hi) = (-cap, cap);
    let mut m = guess.clamp(-cap, cap);
    let mut solved = None;
    for _ in 0..20 {
        let (pa, pb) = (face_pressure(a, -m), face_pressure(b, m));
        let (_, _, da) = branch_d(a, pa);
        let (_, _, db) = branch_d(b, pb);
        let x = m / filter.rated_flow;
        let f = pa - pb - filter.pressure_drop(m, rho, mu);
        let df = -1.0 / da - 1.0 / db - k * (s_lin * mu_ratio + 2.0 * (1.0 - s_lin) * x.abs());
        if f > 0.0 {
            lo = m;
        } else {
            hi = m;
        }
        let mut mn = m - f / df;
        if !(mn > lo && mn < hi) || !mn.is_finite() {
            mn = 0.5 * (lo + hi);
        }
        let dm = (mn - m).abs();
        m = mn;
        if dm <= 1e-10 * cap {
            solved = Some(m);
            break;
        }
    }
    let m = match solved {
        Some(m) => m,
        None => {
            let (f_lo, f_hi) = (resid(-cap), resid(cap));
            if f_lo <= 0.0 {
                -cap
            } else if f_hi >= 0.0 {
                cap
            } else {
                illinois(resid, -cap, cap, f_lo, f_hi, 1e-10)
            }
        }
    };
    let (pa, pb) = (face_pressure(a, -m), face_pressure(b, m));
    let (_, ua, _) = branch_d(a, pa);
    let (_, ub, _) = branch_d(b, pb);
    // Upstream (donor) gas: stagnation enthalpy and composition.
    let (src, h0) = if m >= 0.0 { (a, a.h + 0.5 * a.u_in * a.u_in) } else { (b, b.h + 0.5 * b.u_in * b.u_in) };
    let species = [m * src.y[0], m * src.y[1], m * src.y[2]];
    let into_b = FaceFlux {
        mass: m,
        momentum: m * ub + pb * b.area,
        energy: m * h0,
        species,
    };
    let into_a = FaceFlux {
        mass: -m,
        momentum: -m * ua + pa * a.area,
        energy: -m * h0,
        species: [-species[0], -species[1], -species[2]],
    };
    (into_a, into_b, m)
}

