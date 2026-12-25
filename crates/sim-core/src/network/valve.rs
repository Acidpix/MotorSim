//! Valve or port between a 0D volume and a pipe end (architecture §4.5, §7.3; Benson 1982;
//! Winterbone & Pearson 2000).
//!
//! The orifice (Heywood App. C, [`crate::flow::orifice`]) connects the volume to the face. The face
//! pressure `p_f` is the unknown of a bracketed 1D solve: the orifice mass flow must equal the mass
//! flux `ρ_f·u_f·A_pipe` that the face carries into the pipe. The face state lies on the isentrope of
//! the pipe end cell and its velocity follows from the outgoing characteristic of the pipe, which is the
//! only pipe-side information. The face entropy is therefore the pipe's **[S]**: taking the volume's
//! isentrope instead would make the large-pipe limit (`p_f → p_pipe`) inconsistent.
//!
//! Upstream gas: the volume when `p_f < p_vol` (inflow to the pipe; the orifice sink is `p_f`), the pipe
//! end when `p_f ≥ p_vol` (outflow; the orifice sink is `p_vol`, the upstream is the face stagnation
//! state). The transported composition and total enthalpy are those of the upstream gas.
//!
//! The flow area is `min(cd_area, A_pipe)`. For `cd_area → 0` the face velocity tends to zero and the
//! face pressure to the reflecting-wall value of [`super::boundary::closed_end`].

use super::boundary::closed_end;
use super::common::{flux, outgoing_invariant};
use super::solve::illinois;
use crate::flow::face::{EndState, FaceFlux, VolumeState};
use crate::thermo::mixture::GasModel;

/// Relative tolerance of the face-pressure root.
const ROOT_TOL: f64 = 1e-10;

/// Relative pressure difference below which the orifice law is linear (same constant and meaning as
/// the private `REGULARISATION_DP_REL` of [`crate::flow::orifice`], which this module's fast
/// evaluation must reproduce; checked by a unit test against [`crate::flow::orifice::mass_flow`]).
const REGULARISATION_DP_REL: f64 = 0.01;

/// Flux into a pipe end from a 0D volume through a valve or port of effective area `cd_area`.
///
/// `cd_area` is `C_D·A_R` in m² (use `C_D = 1` for a plain area). Returns the flux **into the pipe**;
/// the volume receives the negated mass, energy and species.
///
/// The root bracket starts between the pipe-end and the volume pressure (the face pressure lies
/// between them for all but strongly wave-dominated faces) and is widened geometrically if needed.
pub fn valve_flux(gas: &GasModel, cd_area: f64, vol: &VolumeState, end: &EndState) -> FaceFlux {
    valve_flux_hinted(gas, cd_area, vol, end, &mut FaceHint::default())
}

/// Warm start of a face solve: the face pressure found at the previous solve of the same face and
/// the slope of the residual there. A face is solved at every internal step (about 20 µs apart) and
/// its pressure moves little in between, so starting from it converges in two or three residual
/// evaluations instead of eight or nine from the bracket.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct FaceHint {
    /// Last face pressure, Pa (0: none).
    pub p: f64,
    /// Residual slope `∂R/∂p` at that pressure, kg/(s·Pa) (negative; 0: unknown).
    pub slope: f64,
}

/// Most secant iterations of a warm start before falling back to the bracketed solve.
const WARM_ITERATIONS: usize = 8;

/// Root of the face residual from the hint by quasi-Newton then secant steps. Returns `None` (the
/// caller then runs the bracketed solve, so the answer is the same root) when the hint is missing,
/// when a step finds a non-decreasing residual, when it does not converge quickly, or when the root
/// lies below the sonic pressure `p_sonic` of a choking pipe outflow.
fn warm_root(face: &mut ValveFace, hint: &mut FaceHint, p_sonic: Option<f64>) -> Option<f64> {
    if !(hint.p > 0.0 && hint.p.is_finite()) {
        return None;
    }
    let mut x0 = hint.p;
    let mut f0 = face.eval(x0).residual;
    let mut slope = hint.slope;
    if !(slope < 0.0 && slope.is_finite()) {
        let x1 = x0 * (1.0 + 1e-4);
        let f1 = face.eval(x1).residual;
        slope = (f1 - f0) / (x1 - x0);
        x0 = x1;
        f0 = f1;
    }
    for _ in 0..WARM_ITERATIONS {
        if !(slope < 0.0 && slope.is_finite() && f0.is_finite()) {
            return None;
        }
        let x1 = (x0 - f0 / slope).clamp(0.5 * x0, 2.0 * x0);
        if (x1 - x0).abs() <= ROOT_TOL * x0 || f0 == 0.0 {
            // `x0` is within the tolerance of the root and already evaluated.
            if p_sonic.is_some_and(|ps| x0 < ps) {
                return None;
            }
            *hint = FaceHint { p: x0, slope };
            return Some(x0);
        }
        let f1 = face.eval(x1).residual;
        slope = (f1 - f0) / (x1 - x0);
        x0 = x1;
        f0 = f1;
    }
    None
}

/// [`valve_flux`] warm-started from `hint`, which is updated with the new root.
pub fn valve_flux_hinted(_gas: &GasModel, cd_area: f64, vol: &VolumeState, end: &EndState, hint: &mut FaceHint) -> FaceFlux {
    let a_eff = if cd_area.is_nan() { 0.0 } else { cd_area.clamp(0.0, end.area) };
    if a_eff <= 0.0 {
        return closed_end(end);
    }
    if let Some(f) = newton_face(vol, end, a_eff, hint) {
        return f;
    }
    let mut face = ValveFace::new(vol, end, a_eff);
    let mut lo = vol.p.min(end.p);
    let mut hi = vol.p.max(end.p);
    if lo.is_nan() || lo <= 0.0 || !hi.is_finite() {
        return closed_end(end);
    }
    let p_sonic = if vol.p < end.p {
        let g = end.gamma;
        let a_e = end.sound_speed();
        let a_s = outgoing_invariant(end) * (g - 1.0) / (g + 1.0);
        (a_s > 0.0 && a_s < a_e).then(|| end.p * (a_s / a_e).powf(2.0 * g / (g - 1.0)))
    } else {
        None
    };
    if let Some(p) = warm_root(&mut face, hint, p_sonic) {
        return face_flux(&mut face, p);
    }
    // Outflow from the pipe: the face cannot leave faster than sound. The sonic face on the outgoing
    // characteristic has `a_s = (γ−1)/(γ+1)·R_out` (Benson 1982, choked pipe exit). If the orifice
    // could pass more than that sonic face flux (effective area close to the pipe area, very low
    // volume pressure), the pipe end chokes and fixes the flow; otherwise the root lies above the
    // sonic pressure (subsonic branch, where the residual is monotone).
    if vol.p < end.p {
        let g = end.gamma;
        let a_e = end.sound_speed();
        let a_s = outgoing_invariant(end) * (g - 1.0) / (g + 1.0);
        if a_s > 0.0 && a_s < a_e {
            let p_s = end.p * (a_s / a_e).powf(2.0 * g / (g - 1.0));
            if p_s > lo {
                if face.eval(p_s).residual < 0.0 {
                    let rho_s = end.rho * (p_s / end.p).powf(1.0 / g);
                    return flux(-rho_s * a_s * end.area, &end.y, end.h + 0.5 * end.u_in * end.u_in, -a_s, p_s, end.area);
                }
                lo = p_s;
            }
        }
    }
    // The residual decreases with the face pressure: positive near zero, negative at large pressure
    // (monotonicity of the orifice and characteristic terms).
    let mut f_lo = face.eval(lo).residual;
    let mut f_hi = if hi > lo { face.eval(hi).residual } else { f_lo };
    for _ in 0..200 {
        if f_lo >= 0.0 {
            break;
        }
        hi = lo;
        f_hi = f_lo;
        lo *= 0.5;
        f_lo = face.eval(lo).residual;
    }
    for _ in 0..200 {
        if f_hi <= 0.0 {
            break;
        }
        lo = hi;
        f_lo = f_hi;
        hi *= 2.0;
        f_hi = face.eval(hi).residual;
    }
    let p = illinois(|p| face.eval(p).residual, lo, hi, f_lo, f_hi, ROOT_TOL);
    *hint = FaceHint { p, slope: 0.0 };
    face_flux(&mut face, p)
}

/// Newton iterations before the secant and bracketed solves take over.
const NEWTON_ITERATIONS: usize = 8;
/// A Newton correction below this fraction of the face pressure is applied to first order and ends the
/// solve: the neglected part is of the order of its square.
const NEWTON_LAST_STEP: f64 = 1e-7;

/// Face flux by Newton iteration from the pressure of `hint`, with the closed-form derivative of the
/// residual. Same equations and same root as [`ValveFace`]; `None` without a hint, without convergence,
/// or when the face would leave the pipe faster than sound (the bracketed solve then handles the choked
/// pipe end).
///
/// With `y = ratio^((γ−1)/γ)` the orifice law reads `ṁ = A p₀/√(RT₀) · ratio/y · √(2γ/(γ−1)·(1 − y))`, choked
/// for `y ≤ 2/(γ+1)`. For an outflow, `p₀ = p τ^(γ/(γ−1))` with `τ = T₀/T = 1 + (γ−1)/2·M²`, so
/// `y = (p_vol/p)^((γ−1)/γ)/τ` and `p₀·ratio = p_vol`: the stagnation pressure drops out.
fn newton_face(vol: &VolumeState, end: &EndState, a_eff: f64, hint: &mut FaceHint) -> Option<FaceFlux> {
    let mut p = hint.p;
    if !(p > 0.0 && p.is_finite()) {
        return None;
    }
    let g = end.gamma;
    let (a_e, r_out, ap) = (end.sound_speed(), outgoing_invariant(end), end.area);
    let shape = |g: f64| {
        let k = OrificeK::new(g);
        let th: f64 = 1.0 - REGULARISATION_DP_REL;
        let y = th.powf((g - 1.0) / g);
        (k.choked, th / y * (2.0 * g / (g - 1.0) * (1.0 - y)).sqrt() / REGULARISATION_DP_REL)
    };
    let base_in = a_eff * vol.p / (vol.r * vol.t).sqrt();
    let ln_pe_pv = (end.p / vol.p).ln();
    for _ in 0..NEWTON_ITERATIONS {
        // Pipe side: isentrope of the end cell and outgoing characteristic.
        let lr = (p / end.p).ln();
        let d = (lr / g).exp();
        let rho = end.rho * d;
        let a = a_e * (p / (end.p * d)).sqrt();
        let u = 2.0 * a / (g - 1.0) - r_out;
        let inv_gp = 1.0 / (g * p);
        let (du, dpipe) = (a * inv_gp, rho * (u + a) * ap * inv_gp);
        // Orifice flow into the pipe and its derivative by the face pressure.
        let inflow = p < vol.p;
        let (m, dm) = if inflow {
            let gv = vol.gamma;
            let ratio = p / vol.p;
            if 1.0 - ratio < REGULARISATION_DP_REL {
                let slope = shape(gv).1;
                (base_in * slope * (1.0 - ratio), -base_in * slope / vol.p)
            } else {
                let y = ((lr + ln_pe_pv) * (gv - 1.0) / gv).exp();
                if y <= 2.0 / (gv + 1.0) {
                    (base_in * shape(gv).0, 0.0)
                } else {
                    let m = base_in * (ratio / y) * (2.0 * gv / (gv - 1.0) * (1.0 - y)).sqrt();
                    (m, m * (2.0 - (gv + 1.0) * y) / (2.0 * gv * p * (1.0 - y)))
                }
            }
        } else {
            let mach = u / a;
            let tau = 1.0 + 0.5 * (g - 1.0) * mach * mach;
            // d ln τ/dp, from dM/dp = (1 − (γ−1)/2·M)/(γp).
            let dtau = (g - 1.0) * mach * (1.0 - 0.5 * (g - 1.0) * mach) * inv_gp / tau;
            let t = a * a / (g * end.r);
            let flow = a_eff / (end.r * t * tau).sqrt();
            // d ln(1/√T₀)/dp.
            let dflow = -0.5 * ((g - 1.0) * inv_gp + dtau);
            let y = (-(lr + ln_pe_pv) * (g - 1.0) / g).exp() / tau;
            // d ln y/dp.
            let dy = -(g - 1.0) * inv_gp - dtau;
            // Linear branch below 1 % of pressure difference: only there is p₀ itself needed; 1 − y is
            // then below 0.01·(γ−1)/γ.
            let (m, dm) = if y <= 2.0 / (g + 1.0) {
                let p0 = p * (g / (g - 1.0) * tau.ln()).exp();
                let m = flow * p0 * shape(g).0;
                (m, m * (dflow + 1.0 / p + g / (g - 1.0) * dtau))
            } else {
                let near = 1.0 - y < 1.05 * REGULARISATION_DP_REL * (g - 1.0) / g;
                let p0 = if near { p * (g / (g - 1.0) * tau.ln()).exp() } else { f64::INFINITY };
                if near && 1.0 - vol.p / p0 < REGULARISATION_DP_REL {
                    let slope = flow * shape(g).1;
                    let m = slope * (p0 - vol.p).max(0.0);
                    (m, m * dflow + slope * p0 * (1.0 / p + g / (g - 1.0) * dtau))
                } else {
                    let m = flow * vol.p / y * (2.0 * g / (g - 1.0) * (1.0 - y)).sqrt();
                    (m, m * (dflow - dy * (1.0 + 0.5 * y / (1.0 - y))))
                }
            };
            (-m, -dm)
        };
        let slope = dm - dpipe;
        if slope.is_nan() || slope >= 0.0 {
            return None;
        }
        let dp = -(m - rho * u * ap) / slope;
        let pn = p + dp;
        if dp.abs() <= NEWTON_LAST_STEP * p && (pn < vol.p) == inflow {
            let (m, u, a) = (m + dm * dp, u + du * dp, a + 0.5 * (g - 1.0) * du * dp);
            if -u > a {
                return None;
            }
            *hint = FaceHint { p: pn, slope };
            return Some(if inflow {
                // As `face_flux`: the jet enters the pipe at most at the face sound speed.
                flux(m, &vol.y, vol.h, u.min(a), pn, ap)
            } else {
                flux(m, &end.y, end.h + 0.5 * end.u_in * end.u_in, u, pn, ap)
            });
        }
        if !(pn > 0.5 * p && pn < 2.0 * p) {
            return None;
        }
        p = pn;
    }
    None
}

/// Flux of the face at the converged pressure `p`.
fn face_flux(face: &mut ValveFace, p: f64) -> FaceFlux {
    let (vol, end) = (face.vol, face.end);
    let ev = face.eval(p);
    let (y, h_total) = if ev.from_volume { (vol.y, vol.h) } else { (end.y, end.h + 0.5 * end.u_in * end.u_in) };
    // Inflow: the jet from the valve enters the pipe at most at the face sound speed; the rest of its
    // momentum is lost in the mixing (Borda-Carnot), as for the orifice links **[S]**. Without the cap a
    // strong blowdown (boosted engine, high exhaust-valve-opening pressure) injected a supersonic stream
    // that no downstream junction law could take.
    let mut u = ev.u;
    if ev.from_volume {
        let g = end.gamma;
        let a_face = end.sound_speed() * (p / end.p).powf((g - 1.0) / (2.0 * g));
        u = u.min(a_face);
    }
    flux(ev.mass, &y, h_total, u, p, end.area)
}

/// Result of one residual evaluation at a trial face pressure.
#[derive(Clone, Copy)]
struct Eval {
    /// Mass-balance residual: orifice mass into the pipe minus the face mass flux, kg/s.
    residual: f64,
    /// Orifice mass flow into the pipe, kg/s (sign as flux into the pipe).
    mass: f64,
    /// Face velocity into the pipe, m/s.
    u: f64,
    /// Whether the upstream gas is the volume.
    from_volume: bool,
}

/// Constants of the Heywood orifice law for one ratio of specific heats.
#[derive(Clone, Copy)]
struct OrificeK {
    gamma: f64,
    /// `ln` of the critical pressure ratio.
    ln_crit: f64,
    /// Choked dimensionless flow `√γ (2/(γ+1))^((γ+1)/(2(γ−1)))`.
    choked: f64,
}

impl OrificeK {
    fn new(g: f64) -> Self {
        let ln_c = (2.0 / (g + 1.0)).ln();
        Self { gamma: g, ln_crit: g / (g - 1.0) * ln_c, choked: g.sqrt() * ((g + 1.0) / (2.0 * (g - 1.0)) * ln_c).exp() }
    }

    /// Mass flow of [`crate::flow::orifice::mass_flow`] from stagnation `(p0, t0, r)` to a sink with
    /// `p_sink/p0 = ratio` and `ln(ratio) = ln_ratio`, evaluated with one `exp` instead of `powf` calls.
    #[inline]
    fn mass(&self, a_eff: f64, p0: f64, t0: f64, r: f64, ratio: f64, ln_ratio: f64) -> f64 {
        if p0.is_nan() || p0 <= 0.0 || ln_ratio >= 0.0 {
            return 0.0;
        }
        let base = a_eff * p0 / (r * t0).sqrt();
        let g = self.gamma;
        if ln_ratio <= self.ln_crit {
            return base * self.choked;
        }
        let dp_rel = 1.0 - ratio;
        if dp_rel >= REGULARISATION_DP_REL {
            // ratio^(1/γ) = ratio / ratio^((γ−1)/γ).
            let y = (ln_ratio * (g - 1.0) / g).exp();
            base * (ratio / y) * (2.0 * g / (g - 1.0) * (1.0 - y)).sqrt()
        } else {
            let th: f64 = 1.0 - REGULARISATION_DP_REL;
            let shape = th.powf(1.0 / g) * (2.0 * g / (g - 1.0) * (1.0 - th.powf((g - 1.0) / g))).sqrt();
            base * shape * (dp_rel / REGULARISATION_DP_REL)
        }
    }
}

struct ValveFace<'a> {
    vol: &'a VolumeState,
    end: &'a EndState,
    a_eff: f64,
    r_out: f64,
    /// Speed of sound of the end cell, m/s.
    a_e: f64,
    /// `ln(p_end/p_vol)`.
    ln_pe_pv: f64,
    /// Orifice constants for the volume gas and for the pipe gas (built on first use).
    k_vol: Option<OrificeK>,
    k_end: Option<OrificeK>,
    /// Last evaluation (the root finder returns the iterate it evaluated last).
    last: Option<(f64, Eval)>,
}

impl<'a> ValveFace<'a> {
    fn new(vol: &'a VolumeState, end: &'a EndState, a_eff: f64) -> Self {
        Self {
            vol,
            end,
            a_eff,
            r_out: outgoing_invariant(end),
            a_e: end.sound_speed(),
            ln_pe_pv: (end.p / vol.p).ln(),
            k_vol: None,
            k_end: None,
            last: None,
        }
    }

    fn eval(&mut self, p: f64) -> Eval {
        if let Some((lp, ev)) = self.last {
            if lp == p {
                return ev;
            }
        }
        let ev = self.eval_uncached(p);
        self.last = Some((p, ev));
        ev
    }

    fn eval_uncached(&mut self, p: f64) -> Eval {
        let (vol, end) = (self.vol, self.end);
        let g = end.gamma;
        let lr = (p / end.p).max(1e-300).ln();
        // Isentrope of the end cell: ρ ∝ p^(1/γ), a² ∝ p/ρ.
        let d = (lr / g).exp();
        let a = self.a_e * (p / (end.p * d)).sqrt();
        let rho = end.rho * d;
        let u = 2.0 * a / (g - 1.0) - self.r_out;
        let ap = end.area;
        // ln(p/p_vol)
        let ln_p_pv = lr + self.ln_pe_pv;
        if p < vol.p {
            let k = *self.k_vol.get_or_insert_with(|| OrificeK::new(vol.gamma));
            let m = k.mass(self.a_eff, vol.p, vol.t, vol.r, p / vol.p, ln_p_pv);
            Eval { residual: m - rho * u * ap, mass: m, u, from_volume: true }
        } else {
            // Isentropic stagnation state of the face (frozen γ and c_p **[S]**).
            let t = a * a / (g * end.r);
            let cp = g * end.r / (g - 1.0);
            let t0 = t + 0.5 * u * u / cp;
            let ln_tt = (t0 / t).ln();
            let p0 = p * (g / (g - 1.0) * ln_tt).exp();
            let k = *self.k_end.get_or_insert_with(|| OrificeK::new(g));
            let m = k.mass(self.a_eff, p0, t0, end.r, vol.p / p0, -ln_p_pv - g / (g - 1.0) * ln_tt);
            Eval { residual: -m - rho * u * ap, mass: -m, u, from_volume: false }
        }
    }
}

/// Largest fraction of the end cell's mass that a valve outflow may take from a pipe in one step.
pub const MAX_OUTFLOW_FRACTION: f64 = 0.25;

/// Positivity limiter on a valve flux held over a step of `dt` **[S]**.
///
/// The face flux is computed once per step from the state at its start and held over every CFL
/// sub-step of the pipe (explicit coupling, architecture §3.3). With a large step (internal rate below
/// 24 kHz) and a strong suction (high speed, closed throttle: 7900 rpm on the ducted single cylinder at
/// 20 kHz) the held outflow can take more gas from the end cell than it holds, and the cell empties
/// and diverges. The outflow is scaled down so that it removes at most [`MAX_OUTFLOW_FRACTION`] of the
/// end cell's mass per step. Mass, species and energy are scaled together; in the momentum flux only
/// the convective part `ṁ·u` is scaled, with the face velocity estimated from the end-cell density.
/// The same limited flux is applied to the pipe and to the volume, so conservation is exact.
pub fn limit_outflow(f: FaceFlux, end: &EndState, dt: f64) -> FaceFlux {
    let out = -f.mass * dt;
    let cell = end.rho * end.area * end.dx;
    if out <= 0.0 || out <= MAX_OUTFLOW_FRACTION * cell {
        return f;
    }
    let s = MAX_OUTFLOW_FRACTION * cell / out;
    let u_face = f.mass / (end.rho * end.area).max(1e-30);
    FaceFlux {
        mass: f.mass * s,
        momentum: f.momentum - (1.0 - s) * f.mass * u_face,
        energy: f.energy * s,
        species: [f.species[0] * s, f.species[1] * s, f.species[2] * s],
    }
}

/// [`limit_outflow`] for a restriction between the ends `a` and `b` of two pipes: the flow takes at most
/// [`MAX_OUTFLOW_FRACTION`] of the end cell it leaves, and both sides are scaled alike, so that what leaves one
/// pipe still enters the other. It acts after an explosion of the mixture in a duct (backfire): at 2500 K the end
/// cell is light, and a flux held over the step would empty it. `dt`: time over which each pipe holds its flux, s.
pub fn limit_exchange(fa: FaceFlux, fb: FaceFlux, a: &EndState, b: &EndState, dt: [f64; 2]) -> (FaceFlux, FaceFlux) {
    let (from, out) = if fa.mass < 0.0 { (a, -fa.mass * dt[0]) } else { (b, -fb.mass * dt[1]) };
    let most = MAX_OUTFLOW_FRACTION * from.rho * from.area * from.dx;
    if out <= most {
        return (fa, fb);
    }
    let s = most / out;
    let scaled = |f: FaceFlux, e: &EndState| {
        let u = (f.mass / (e.rho * e.area)).clamp(-e.sound_speed(), e.sound_speed());
        FaceFlux {
            mass: f.mass * s,
            momentum: f.momentum - (1.0 - s) * f.mass * u,
            energy: f.energy * s,
            species: f.species.map(|x| x * s),
        }
    };
    (scaled(fa, a), scaled(fb, b))
}

#[cfg(test)]
mod fast_law_tests {
    use super::*;
    use crate::flow::orifice::{mass_flow, GasState};

    #[test]
    fn fast_orifice_matches_mass_flow() {
        for g in [1.25, 1.3, 1.4] {
            let k = OrificeK::new(g);
            let up = GasState { p: 2.3e5, t: 450.0, r: 290.0, gamma: g };
            for ratio in [0.01, 0.3, 0.5, 0.53, 0.7, 0.95, 0.985, 0.995, 0.9999] {
                let want = mass_flow(2e-4, &up, ratio * up.p);
                let got = k.mass(2e-4, up.p, up.t, up.r, ratio, f64::ln(ratio));
                assert!(((got - want) / want).abs() < 1e-12, "g {g} ratio {ratio}: {got} vs {want}");
            }
            assert_eq!(k.mass(2e-4, up.p, up.t, up.r, 1.0, 0.0), 0.0);
        }
    }

    /// The Newton solve finds the root of the bracketed solve, from hints a few percent away, for inflow,
    /// outflow, choked and nearly balanced faces.
    #[test]
    fn newton_face_matches_the_bracketed_solve() {
        use crate::thermo::mixture::FuelSpec;
        let gas = GasModel::new(FuelSpec::isooctane());
        let mut seed = 99u64;
        let mut rnd = |a: f64, b: f64| {
            seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            a + (b - a) * (seed >> 11) as f64 / (1u64 << 53) as f64
        };
        let (mut solved, mut total) = (0, 0);
        for i in 0..20_000 {
            let y = [0.3, 0.02, 0.68];
            let (te, tv) = (rnd(300.0, 1200.0), rnd(300.0, 2200.0));
            let pe = 1.1e5;
            // From nearly equal pressures to a choked blowdown or suction.
            let pv = pe * [rnd(0.98, 1.02), rnd(0.7, 1.4), rnd(0.2, 8.0)][i % 3];
            let r = gas.r(&y);
            let end = EndState { rho: pe / (r * te), u_in: rnd(-120.0, 120.0), p: pe, t: te, y, r, gamma: gas.gamma(&y, te), h: gas.h(&y, te), area: 1e-3, dx: 0.03 };
            let vol = VolumeState { p: pv, t: tv, y, r, gamma: gas.gamma(&y, tv), h: gas.h(&y, tv) };
            let area = 1e-3 * rnd(0.01, 0.9);
            let mut cold = FaceHint::default();
            let exact = valve_flux_hinted(&gas, area, &vol, &end, &mut cold);
            if cold.p <= 0.0 {
                continue; // choked pipe end: no root
            }
            total += 1;
            let mut hint = FaceHint { p: cold.p * rnd(0.98, 1.02), slope: 0.0 };
            if let Some(f) = newton_face(&vol, &end, area, &mut hint) {
                solved += 1;
                let m = end.rho * end.sound_speed() * end.area;
                // The bracketed root is within 1e-10 of the pressure, and the flow is sensitive to small
                // pressure differences.
                assert!((f.mass - exact.mass).abs() < 1e-7 * m, "{i}: {} vs {}", f.mass, exact.mass);
                assert!((f.momentum - exact.momentum).abs() < 1e-8 * pe.max(pv) * end.area, "{i}");
                assert!((f.energy - exact.energy).abs() < 1e-7 * m * 3e6, "{i}");
            }
        }
        assert!(solved as f64 > 0.97 * total as f64, "{solved} of {total}");
    }
}
