//! Links of the duct network solved four at a time (`wide::f64x4`): two-pipe junctions, volume–pipe
//! openings and perforated cells coupled to a volume.
//!
//! These are the numerous links of a multi-cylinder engine. Each lane solves the **same equations** as
//! the scalar model ([`super::junction`], [`super::volume`], [`super::perforate`]), by Newton iteration
//! with the closed-form derivative, from the root of the previous steps ([`Warm`]). A lane that leaves the
//! ordinary range (choked or nearly choked orifice, no convergence in [`MAX_ITER`] iterations, non-finite
//! state) is solved by the scalar model, so the lanes only have to handle the common case.
//!
//! Stopping rule: when a Newton correction is below [`LAST_STEP`] (relative), it is applied to the last
//! evaluation to first order. Its neglected second-order part is of the order of the square of the
//! correction, 10⁻¹⁴: the root is as accurate as the scalar one (tolerances 10⁻¹⁰ to 10⁻¹¹), which the unit
//! tests check on random states.
//!
//! The grouping is fixed when the duct system is built, so the results do not depend on the thread count.

use wide::{f64x4, CmpEq, CmpGe, CmpGt, CmpLe, CmpLt};

use super::common::supersonic_outflow;
use super::filter::AirFilter;
use super::perforate::{cell_exchange, limit_lateral, perforate_cell_to_volume, Perforate};
use super::valve::FaceHint;
use crate::flow::face::{EndState, FaceFlux, VolumeState};
use crate::pipe::{CellSource, CellState};
use crate::thermo::mixture::GasModel;

/// Number of links of a batch.
pub const LANES: usize = 4;
/// Newton corrections below this fraction of the unknown are applied to first order and end the solve.
const LAST_STEP: f64 = 1e-7;
/// Newton iterations before a lane goes to the scalar model.
const MAX_ITER: usize = 10;
/// Pressure ratio below which an orifice may be choked (critical ratio 0.53 to 0.58 for γ from 1.4 to
/// 1.1): left to the scalar model.
const MIN_RATIO: f64 = 0.6;
/// Relative pressure difference below which the orifice law is linear (as `flow::orifice`).
const LINEAR_DP: f64 = 0.01;

/// Warm start of a batch: the roots of the last two steps. The solve starts from their linear
/// extrapolation (one Newton iteration fewer than from the last root).
#[derive(Debug, Clone, Copy)]
pub struct Warm {
    last: [f64; LANES],
    before: [f64; LANES],
}

impl Default for Warm {
    fn default() -> Self {
        Warm { last: [0.0; LANES], before: [0.0; LANES] }
    }
}

impl Warm {
    /// Extrapolated start, `fallback` for the lanes without history.
    #[inline(always)]
    fn start(&self, fallback: f64x4) -> f64x4 {
        let (a, b) = (f64x4::new(self.last), f64x4::new(self.before));
        let lin = b.cmp_gt(k(0.0)).blend(a + (a - b), a);
        let lin = clamp(lin, k(0.8) * a, k(1.25) * a);
        a.cmp_gt(k(0.0)).blend(lin, fallback)
    }

    /// Books the roots of this step (0: none).
    #[inline(always)]
    fn store(&mut self, root: [f64; LANES]) {
        for i in 0..LANES {
            self.before[i] = if root[i] > 0.0 { self.last[i] } else { 0.0 };
            self.last[i] = root[i];
        }
    }
}

#[inline(always)]
fn k(x: f64) -> f64x4 {
    f64x4::splat(x)
}

#[inline(always)]
fn clamp(x: f64x4, lo: f64x4, hi: f64x4) -> f64x4 {
    let a = x.cmp_lt(lo).blend(lo, x);
    a.cmp_gt(hi).blend(hi, a)
}

#[inline(always)]
fn gather<T>(v: &[&T; LANES], f: impl Fn(&T) -> f64) -> f64x4 {
    f64x4::new([f(v[0]), f(v[1]), f(v[2]), f(v[3])])
}

/// Four pipe ends with the constants of their characteristic and isentrope.
struct Ends {
    rho: f64x4,
    u_in: f64x4,
    p: f64x4,
    inv_p: f64x4,
    g: f64x4,
    inv_g: f64x4,
    two_gm1: f64x4,
    r_out: f64x4,
    area: f64x4,
}

/// State of four faces at a trial pressure.
struct Branch {
    /// Mass flow into the pipe and its derivative by the face pressure.
    m: f64x4,
    dm: f64x4,
    /// Velocity into the pipe and its derivative.
    u: f64x4,
    du: f64x4,
    /// Sound speed.
    a: f64x4,
    /// `ln(p/p_end)`.
    ln: f64x4,
}

impl Ends {
    #[inline(always)]
    fn new(e: &[&EndState; LANES]) -> Self {
        let g = gather(e, |e| e.gamma);
        let p = gather(e, |e| e.p);
        let rho = gather(e, |e| e.rho);
        let u_in = gather(e, |e| e.u_in);
        let two_gm1 = k(2.0) / (g - k(1.0));
        let inv = k(1.0) / (g * p);
        // Outgoing invariant −u_in + 2a/(γ−1) with a² = γp/ρ.
        let r_out = two_gm1 * (g * p / rho).sqrt() - u_in;
        Ends { rho, u_in, p, inv_p: g * inv, g, inv_g: p * inv, two_gm1, r_out, area: gather(e, |e| e.area) }
    }

    /// The characteristic branch of [`super::junction`]: face velocity from the outgoing invariant,
    /// density on the isentrope of the end cell, mass flow with (`cap`) or without the compression limit.
    ///
    /// One logarithm and one exponential: `ρ = ρ_e (p/p_e)^(1/γ)` and then `a = √(γp/ρ)`, the same
    /// isentrope.
    #[inline(always)]
    fn branch(&self, p: f64x4, cap: bool) -> Branch {
        let ln = (p * self.inv_p).ln();
        let rho = self.rho * (ln * self.inv_g).exp();
        let gp = self.g * p;
        let a = (gp / rho).sqrt();
        let u = self.two_gm1 * a - self.r_out;
        let inv_gp = k(1.0) / gp;
        let ra = rho * self.area;
        let m = ra * u;
        let dm = ra * (u + a) * inv_gp;
        let du = a * inv_gp;
        if !cap {
            return Branch { m, dm, u, du, a, ln };
        }
        let lim = self.rho * self.u_in.cmp_lt(k(0.0)).blend(self.u_in, k(0.0)) * self.area;
        let on = p.cmp_gt(self.p) & m.cmp_lt(k(0.0)) & m.cmp_lt(lim);
        Branch { m: on.blend(lim, m), dm: on.blend(k(0.0), dm), u: on.blend(lim / ra, u), du: on.blend(k(0.0), du), a, ln }
    }
}

/// Total (stagnation) enthalpy of the gas of an end cell.
#[inline(always)]
fn total_h(e: &EndState) -> f64 {
    e.h + 0.5 * e.u_in * e.u_in
}

/// Flux of a mass flow `m` (into the pipe) of composition `y` and total enthalpy `h0`.
#[inline(always)]
fn face(m: f64, u: f64, p: f64, area: f64, h0: f64, y: &[f64; 3]) -> FaceFlux {
    FaceFlux { mass: m, momentum: m * u + p * area, energy: m * h0, species: [m * y[0], m * y[1], m * y[2]] }
}

/// Four constant-pressure junctions of two pipe ends each, `a[i]` with `b[i]` (see
/// [`super::junction_fluxes`]): fluxes into the ends. Mass, energy and species leaving one pipe are
/// exactly those entering the other.
pub fn junctions(gas: &GasModel, a: &[&EndState; LANES], b: &[&EndState; LANES], warm: &mut Warm) -> [[FaceFlux; 2]; LANES] {
    let (ea, eb) = (Ends::new(a), Ends::new(b));
    let mut p = warm.start(k(0.5) * (ea.p + eb.p));
    let mut done = false;
    let (mut ba, mut bb, mut dp);
    let mut it = 0;
    loop {
        ba = ea.branch(p, true);
        bb = eb.branch(p, true);
        dp = -(ba.m + bb.m) / (ba.dm + bb.dm);
        it += 1;
        if dp.abs().cmp_le(k(LAST_STEP) * p).all() {
            done = true;
            break;
        }
        if it == MAX_ITER {
            break;
        }
        // Lanes that diverge (NaN included) stay at a harmless pressure until the scalar fallback.
        let pn = p + dp;
        let ok = pn.cmp_gt(k(0.5) * p) & pn.cmp_lt(k(2.0) * p);
        p = ok.blend(pn, p);
    }
    let good = if done { 0b1111 } else { dp.abs().cmp_le(k(LAST_STEP) * p).move_mask() };
    let (ma, ua) = ((ba.m + ba.dm * dp).to_array(), (ba.u + ba.du * dp).to_array());
    let (mb, ub) = ((bb.m + bb.dm * dp).to_array(), (bb.u + bb.du * dp).to_array());
    let pj = (p + dp).to_array();
    let mut root = [0.0; LANES];
    let out = std::array::from_fn(|i| {
        if good & (1 << i) == 0 {
            let mut res = [FaceFlux::zero(); 2];
            let mut hint = 0.0;
            super::junction::junction_fluxes_hinted(gas, &[*a[i], *b[i]], &mut res, &mut hint);
            root[i] = hint;
            return res;
        }
        root[i] = pj[i];
        // The gas leaving one pipe enters the other: one flow, two signs.
        let (m, h0, y) = if ma[i] < 0.0 {
            (ma[i], total_h(a[i]), &a[i].y)
        } else if mb[i] < 0.0 {
            (-mb[i], total_h(b[i]), &b[i].y)
        } else {
            (0.0, 0.0, &a[i].y)
        };
        [supersonic_outflow(face(m, ua[i], pj[i], a[i].area, h0, y), a[i]), supersonic_outflow(face(-m, ub[i], pj[i], b[i].area, h0, y), b[i])]
    });
    warm.store(root);
    out
}

/// Air filter between the pipe ends `a` and `b` (see [`super::air_filter_between`]): fluxes into the two
/// ends and the mass flow from `a` to `b`. `None` when the solve does not converge or the flow reaches
/// the limit of the scalar model, which then has to be used.
///
/// Newton iteration on the two face pressures (`ṁ_a + ṁ_b = 0`, `p_a − p_b = Δp(ṁ_b)`), both ends being
/// evaluated together, instead of a solve in the mass flow with two inner solves.
pub fn filter(filter: &AirFilter, a: &EndState, b: &EndState, warm: &mut Warm) -> Option<(FaceFlux, FaceFlux, f64)> {
    if !filter.enabled {
        return None;
    }
    let ends = Ends::new(&[a, b, a, b]);
    let law = filter.law(a, b);
    let mut p = warm.start(ends.p);
    for _ in 0..MAX_ITER {
        let br = ends.branch(p, true);
        let ([pa, pb, ..], [ma, mb, ..], [da, db, ..]) = (p.to_array(), br.m.to_array(), br.dm.to_array());
        let (drop, slope) = law.at(mb);
        let (r1, r2) = (ma + mb, pa - pb - drop);
        // [ da  db ; 1  −(1 + Δp'·db) ] · (dpa, dpb) = −(r1, r2)
        let c = 1.0 + slope * db;
        let det = da * c + db;
        let dpa = -(r1 * c + r2 * db) / det;
        let dpb = (r2 * da - r1) / det;
        if dpa.abs() <= LAST_STEP * pa && dpb.abs() <= LAST_STEP * pb {
            let m = mb + db * dpb;
            if m.abs() >= law.cap {
                break;
            }
            let ([ua, ub, ..], [dua, dub, ..]) = (br.u.to_array(), br.du.to_array());
            let (pa, pb) = (pa + dpa, pb + dpb);
            warm.store([pa, pb, pa, pb]);
            let src = if m >= 0.0 { a } else { b };
            let h0 = total_h(src);
            return Some((face(-m, ua + dua * dpa, pa, a.area, h0, &src.y), face(m, ub + dub * dpb, pb, b.area, h0, &src.y), m));
        }
        let (na, nb) = (pa + dpa, pb + dpb);
        if !(na > 0.5 * pa && na < 2.0 * pa && nb > 0.5 * pb && nb < 2.0 * pb) {
            break;
        }
        p = f64x4::new([na, nb, na, nb]);
    }
    *warm = Warm::default();
    None
}

/// Orifice law (Heywood App. C, unchoked) of four upstream stagnation states.
struct Orifice {
    /// `A p₀/√(R T₀)`, kg/s.
    base: f64x4,
    inv_p0: f64x4,
    g: f64x4,
    /// `(γ−1)/γ` and `2γ/(γ−1)`.
    e: f64x4,
    c: f64x4,
    /// Slope of the linear branch by the relative pressure difference.
    lin: f64x4,
}

impl Orifice {
    #[inline(always)]
    fn new(a_eff: f64x4, p0: f64x4, rt0: f64x4, g: f64x4) -> Self {
        let e = (g - k(1.0)) / g;
        let c = k(2.0) / e;
        // Flow at the edge of the linear branch: th^((γ−1)/γ) by its Taylor series (exponent below 0.003).
        let z = k((1.0 - LINEAR_DP).ln()) * e;
        let y1 = z * (k(1.0) + z * (k(0.5) + z * (k(1.0 / 6.0) + z * (k(1.0 / 24.0) + z * (k(1.0 / 120.0) + z * k(1.0 / 720.0))))));
        let base = a_eff * p0 / rt0.sqrt();
        let lin = base * (k(1.0 - LINEAR_DP) / (k(1.0) + y1)) * (c * -y1).sqrt() * k(1.0 / LINEAR_DP);
        Orifice { base, inv_p0: k(1.0) / p0, g, e, c, lin }
    }

    /// Mass flow to the pressure `p` (`ln = ln(p/p₀)`) and its derivative by `p`.
    #[inline(always)]
    fn flow(&self, p: f64x4, ln: f64x4) -> (f64x4, f64x4) {
        let r = p * self.inv_p0;
        let linear = (k(1.0) - r).cmp_lt(k(LINEAR_DP));
        let (ml, dl) = (self.lin * (k(1.0) - r), -self.lin * self.inv_p0);
        if linear.all() {
            return (ml, dl);
        }
        // With y = r^((γ−1)/γ): r^(1/γ) = r/y, dṁ/dp = ṁ/(2γp) · (2 − (γ+1)y)/(1 − y).
        let y = (ln * self.e).exp();
        let w = linear.blend(k(1.0), k(1.0) - y);
        let m = self.base * (r / y) * (self.c * w).sqrt();
        let dm = m * (k(2.0) - (self.g + k(1.0)) * y) / (k(2.0) * self.g * p * w);
        (linear.blend(ml, m), linear.blend(dl, dm))
    }
}

/// Four pipe ends opening into 0D volumes (see [`super::volume_pipe_flux`]), `a_eff` being the inflow area
/// `A/√(1+ζ)` of each: fluxes into the ends.
pub fn volume_ends(gas: &GasModel, vol: &[&VolumeState; LANES], end: &[&EndState; LANES], a_eff: &[f64; LANES], loss: &[f64; LANES], warm: &mut Warm) -> [FaceFlux; LANES] {
    let ends = Ends::new(end);
    let pv = gather(vol, |v| v.p);
    // At the volume pressure: the outflow solution, and the sign of the face velocity, which tells
    // whether the residual of the inflow face has its root below the volume pressure.
    let at = ends.branch(pv, true);
    let inflow = pv.cmp_gt(ends.p) & at.u.cmp_gt(k(0.0));
    let wanted = inflow.move_mask();
    let (m0, u0) = (at.m.to_array(), at.u.to_array());
    let (mut mi, mut ui, mut pi, mut good) = ([0.0; LANES], [0.0; LANES], [0.0; LANES], 0);
    if wanted != 0 {
        let or = Orifice::new(f64x4::new(*a_eff), pv, gather(vol, |v| v.r * v.t), gather(vol, |v| v.gamma));
        let mid = |x: f64x4| k(0.5) * (x + pv);
        let mut p = warm.start(mid(ends.p));
        p = p.cmp_lt(pv).blend(p, mid(ends.p));
        // Idle lanes sit at a pressure where everything is finite.
        p = inflow.blend(p, k(0.9) * pv);
        let (mut b, mut m, mut dm, mut dp);
        let mut it = 0;
        let mut conv;
        loop {
            b = ends.branch(p, false);
            (m, dm) = or.flow(p, b.ln - at.ln);
            dp = (b.m - m) / (dm - b.dm);
            conv = dp.abs().cmp_le(k(LAST_STEP) * p) & (p + dp).cmp_lt(pv);
            it += 1;
            if (conv.move_mask() & wanted) == wanted || it == MAX_ITER {
                break;
            }
            let pn = p + dp;
            let pn = pn.cmp_lt(pv).blend(pn, mid(p));
            p = (pn.cmp_gt(k(0.3) * p) & inflow).blend(pn, p);
        }
        good = conv.move_mask() & (p * or.inv_p0).cmp_gt(k(MIN_RATIO)).move_mask();
        // The jet enters the pipe at most at the face sound speed (as `super::valve`).
        let u = b.u + b.du * dp;
        let a = b.a * (k(1.0) + k(0.5) * (ends.g - k(1.0)) * dp / (ends.g * p));
        mi = (m + dm * dp).to_array();
        ui = u.cmp_lt(a).blend(u, a).to_array();
        pi = (p + dp).to_array();
    }
    let mut root = [0.0; LANES];
    let out = std::array::from_fn(|i| {
        let (v, e) = (vol[i], end[i]);
        if wanted & (1 << i) != 0 {
            if good & (1 << i) == 0 {
                let mut hint = FaceHint::default();
                let f = super::volume::volume_pipe_flux_hinted(gas, v, e, loss[i], &mut hint);
                root[i] = hint.p;
                return f;
            }
            root[i] = pi[i];
            return face(mi[i], ui[i], pi[i], e.area, v.h, &v.y);
        }
        if m0[i] < 0.0 {
            supersonic_outflow(face(m0[i], u0[i], v.p, e.area, total_h(e), &e.y), e)
        } else {
            super::boundary::closed_end(e)
        }
    });
    warm.store(root);
    out
}

/// Four cells `cs` of a perforated section exchanging with a volume seen as `vs` (see
/// [`super::perforate_cell_to_volume`]): the lateral source of each cell and its flux into the volume.
pub fn perforated_cells(perf: &Perforate, cs: &[&CellState; LANES], dx: f64, vol: &VolumeState, vs: &CellState, dt: f64, warm: &mut Warm) -> [(CellSource, FaceFlux); LANES] {
    use std::f64::consts::PI;
    let up: [&CellState; LANES] = cs.map(|c| if c.p >= vs.p { c } else { vs });
    let down: [&CellState; LANES] = cs.map(|c| if c.p >= vs.p { vs } else { c });
    let (pu, pd) = (gather(&up, |c| c.p), gather(&down, |c| c.p));
    let surf = (k(4.0 * PI) * gather(cs, |c| c.area)).sqrt() * k(dx);
    let or = Orifice::new(k(perf.cd * perf.porosity) * surf, pu, gather(&up, |c| c.r * c.t), gather(&up, |c| c.gamma));
    let dp = pu - pd;
    let flows = dp.cmp_gt(k(0.0));
    let wanted = flows.move_mask();
    let resist = match perf.absorbent {
        Some(ab) => ab.resistivity * ab.thickness,
        None => 0.0,
    };
    let mut root = [0.0; LANES];
    let (m, good) = if resist > 0.0 {
        // Pressure behind the holes p_d + q: root of ṁ_orifice(p_d + q) − q/k = 0. The unknown is the
        // share x = q/Δp of the drop taken by the absorbent, which also serves as the warm start.
        let g_lin = gather(&up, |c| c.rho) * surf / k(resist);
        let mut x = clamp(warm.start(k(0.5)), k(0.0), k(1.0));
        let (mut m, mut dxs, mut conv);
        let mut it = 0;
        loop {
            let p = pd + x * dp;
            let (mo, dmo) = or.flow(p, (p * or.inv_p0).ln());
            // Newton on the share: d/dx (ṁ_o − g·x·Δp) = (ṁ_o' − g) Δp.
            dxs = (mo - g_lin * x * dp) / ((g_lin - dmo) * dp);
            m = g_lin * (x + dxs) * dp;
            conv = dxs.abs().cmp_le(k(LAST_STEP));
            it += 1;
            if (conv.move_mask() & wanted) == wanted || it == MAX_ITER {
                break;
            }
            let xn = x + dxs;
            let xn = xn.cmp_le(k(1.0)).blend(xn, k(0.5) * (x + k(1.0)));
            let xn = xn.cmp_ge(k(0.0)).blend(xn, k(0.5) * x);
            x = flows.blend(xn, k(0.5));
        }
        root = flows.blend(x + dxs, k(0.0)).to_array();
        (m, conv)
    } else {
        // The orifice alone is evaluated directly.
        let m = or.flow(pd, (pd * or.inv_p0).ln()).0;
        (m, m.cmp_eq(m))
    };
    let good = good.move_mask() & (pd * or.inv_p0).cmp_gt(k(MIN_RATIO)).move_mask();
    let m = m.to_array();
    warm.store(root);
    std::array::from_fn(|i| {
        if wanted & (1 << i) == 0 {
            return cell_exchange(0.0, cs[i], vol);
        }
        if good & (1 << i) == 0 {
            return perforate_cell_to_volume(perf, cs[i], dx, vol, vs, dt);
        }
        let s = limit_lateral(m[i], up[i], down[i], dt);
        cell_exchange(if cs[i].p >= vs.p { s } else { -s }, cs[i], vol)
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::network::common::outgoing_invariant;
    use crate::network::perforate::Absorbent;
    use crate::network::{junction_fluxes, volume_as_cell, volume_pipe_flux};
    use crate::thermo::mixture::FuelSpec;

    struct Lcg(u64);
    impl Lcg {
        fn next(&mut self) -> f64 {
            self.0 = self.0.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            (self.0 >> 11) as f64 / (1u64 << 53) as f64
        }
        fn range(&mut self, a: f64, b: f64) -> f64 {
            a + (b - a) * self.next()
        }
    }

    fn mix(g: &mut Lcg) -> [f64; 3] {
        let yb = g.next();
        let yf = 0.06 * g.next() * (1.0 - yb);
        [1.0 - yb - yf, yf, yb]
    }

    fn end(g: &mut Lcg, gas: &GasModel, p0: f64, spread: f64) -> EndState {
        let y = mix(g);
        let t = g.range(280.0, 1500.0);
        let p = p0 * (1.0 + g.range(-spread, spread));
        let r = gas.r(&y);
        EndState { rho: p / (r * t), u_in: g.range(-150.0, 150.0), p, t, y, r, gamma: gas.gamma(&y, t), h: gas.h(&y, t), area: g.range(5e-4, 3e-3), dx: 0.03 }
    }

    fn close(a: &FaceFlux, b: &FaceFlux, e: &EndState, tol: f64, what: &str) {
        // Scale: the flows of the sonic end.
        let m = e.rho * e.sound_speed() * e.area;
        assert!((a.mass - b.mass).abs() < tol * m, "{what} mass {} vs {}", a.mass, b.mass);
        assert!((a.momentum - b.momentum).abs() < tol * e.p * e.area, "{what} momentum {} vs {}", a.momentum, b.momentum);
        let h = e.h.abs().max(a.energy.abs() / m).max(3e5);
        assert!((a.energy - b.energy).abs() < tol * m * h, "{what} energy {} vs {}", a.energy, b.energy);
        for k in 0..3 {
            assert!((a.species[k] - b.species[k]).abs() < tol * m, "{what} species");
        }
    }

    #[test]
    fn four_junctions_match_the_scalar_junction_and_conserve_exactly() {
        let gas = GasModel::new(FuelSpec::isooctane());
        let mut g = Lcg(7);
        for spread in [0.001, 0.05, 0.4] {
            for _ in 0..500 {
                let a: [EndState; 4] = std::array::from_fn(|_| end(&mut g, &gas, 1.2e5, spread));
                let b: [EndState; 4] = std::array::from_fn(|_| end(&mut g, &gas, 1.2e5, spread));
                let mut warm = Warm::default();
                // Cold, then from the root (as in a run).
                for _ in 0..3 {
                    let f = junctions(&gas, &a.each_ref(), &b.each_ref(), &mut warm);
                    for i in 0..4 {
                        let mut s = [FaceFlux::zero(); 2];
                        junction_fluxes(&gas, &[a[i], b[i]], &mut s);
                        close(&f[i][0], &s[0], &a[i], 1e-9, "junction a");
                        close(&f[i][1], &s[1], &b[i], 1e-9, "junction b");
                        assert_eq!(f[i][0].mass, -f[i][1].mass);
                        assert_eq!(f[i][0].energy, -f[i][1].energy);
                    }
                }
            }
        }
    }

    #[test]
    fn four_volume_ends_match_the_scalar_model() {
        let gas = GasModel::new(FuelSpec::isooctane());
        let mut g = Lcg(11);
        let mut inflows = 0;
        for spread in [0.001, 0.05, 0.5] {
            for _ in 0..500 {
                let e: [EndState; 4] = std::array::from_fn(|_| end(&mut g, &gas, 1.2e5, spread));
                let v: [VolumeState; 4] = std::array::from_fn(|_| {
                    let s = end(&mut g, &gas, 1.2e5, spread);
                    VolumeState { p: s.p, t: s.t, y: s.y, r: s.r, gamma: s.gamma, h: s.h }
                });
                let loss: [f64; 4] = std::array::from_fn(|_| g.range(0.0, 0.5));
                let a_eff = std::array::from_fn(|i| e[i].area / (1.0 + loss[i]).sqrt());
                let mut warm = Warm::default();
                for _ in 0..3 {
                    let f = volume_ends(&gas, &v.each_ref(), &e.each_ref(), &a_eff, &loss, &mut warm);
                    for i in 0..4 {
                        let s = volume_pipe_flux(&gas, &v[i], &e[i], loss[i]);
                        inflows += (s.mass > 0.0) as u32;
                        // The scalar root is within 1e-10 of the face pressure; the flow depends on
                        // the difference p_vol − p_face, which can be 1000 times smaller.
                        close(&f[i], &s, &e[i], if s.mass > 0.0 { 1e-7 } else { 1e-9 }, "volume");
                    }
                }
            }
        }
        assert!(inflows > 1000);
    }

    /// Fast gas reaching a volume at a slightly higher pressure enters it (it used to be stopped dead by
    /// the scalar model when its solve ended on the discontinuity of the residual).
    #[test]
    fn fast_gas_enters_a_volume_at_nearly_the_same_pressure() {
        let gas = GasModel::new(FuelSpec::isooctane());
        let y = [0.0, 0.0, 1.0];
        let (t, p, r) = (790.0, 1.79e5, gas.r(&y));
        let e = EndState { rho: p / (r * t), u_in: -320.0, p, t, y, r, gamma: gas.gamma(&y, t), h: gas.h(&y, t), area: 1.13e-3, dx: 0.0375 };
        for dp in [0.0, 1.0, 100.0, 1000.0, 5000.0] {
            let v = VolumeState { p: p + dp, t: 850.0, y, r, gamma: gas.gamma(&y, 850.0), h: gas.h(&y, 850.0) };
            let arriving = e.rho * e.u_in * e.area;
            let s = volume_pipe_flux(&gas, &v, &e, 0.0);
            let b = volume_ends(&gas, &[&v; 4], &[&e; 4], &[e.area; 4], &[0.0; 4], &mut Warm::default())[2];
            assert!(s.mass < 0.9 * arriving && s.mass > 1.1 * arriving, "+{dp} Pa: {} of {arriving}", s.mass);
            close(&b, &s, &e, 1e-9, "volume");
        }
    }

    #[test]
    fn four_perforated_cells_match_the_scalar_model() {
        let gas = GasModel::new(FuelSpec::isooctane());
        let mut g = Lcg(13);
        for absorbent in [None, Some(Absorbent { resistivity: 15_000.0, thickness: 0.04 }), Some(Absorbent { resistivity: 1e3, thickness: 0.01 })] {
            let perf = Perforate { porosity: 0.1, hole_diameter: 3.5e-3, cd: 0.7, absorbent };
            for spread in [0.0, 0.001, 0.05, 0.4] {
                for _ in 0..300 {
                    let c: [CellState; 4] = std::array::from_fn(|_| {
                        let s = end(&mut g, &gas, 1.2e5, spread);
                        CellState { mass: s.rho * s.area * 0.04, area: s.area, rho: s.rho, u: s.u_in, p: s.p, t: s.t, y: s.y, r: s.r, gamma: s.gamma, h: s.h }
                    });
                    let s = end(&mut g, &gas, 1.2e5, 0.0);
                    let vol = VolumeState { p: s.p, t: s.t, y: s.y, r: s.r, gamma: s.gamma, h: s.h };
                    let vs = volume_as_cell(&vol, 5e-3, 9);
                    let dt = 1.0 / 48_000.0;
                    let mut warm = Warm::default();
                    for _ in 0..3 {
                        let f = perforated_cells(&perf, &c.each_ref(), 0.04, &vol, &vs, dt, &mut warm);
                        for i in 0..4 {
                            let (src, flux) = perforate_cell_to_volume(&perf, &c[i], 0.04, &vol, &vs, dt);
                            let scale = 0.7 * 0.1 * 0.04 * (4.0 * std::f64::consts::PI * c[i].area).sqrt() * c[i].p / (c[i].r * c[i].t).sqrt();
                            assert!((f[i].0.mass - src.mass).abs() < 1e-9 * scale, "{} vs {}", f[i].0.mass, src.mass);
                            assert_eq!(f[i].0.mass, -f[i].1.mass);
                            assert!((f[i].1.energy - flux.energy).abs() < 1e-9 * scale * 3e6);
                        }
                    }
                }
            }
        }
    }

    #[test]
    fn filter_matches_the_scalar_model() {
        let gas = GasModel::new(FuelSpec::isooctane());
        let mut g = Lcg(17);
        let el = AirFilter { area: 0.03, rated_flow: 0.1, rated_dp: 2500.0, linear_share: 0.5, enabled: true };
        let mut solved = 0;
        for spread in [0.001, 0.05, 0.3] {
            for _ in 0..500 {
                let (a, b) = (end(&mut g, &gas, 1e5, spread), end(&mut g, &gas, 1e5, spread));
                let mut warm = Warm::default();
                for _ in 0..3 {
                    if let Some((fa, fb, m)) = filter(&el, &a, &b, &mut warm) {
                        let (sa, sb) = crate::network::air_filter_between(&gas, &el, &a, &b);
                        close(&fa, &sa, &a, 1e-8, "filter a");
                        close(&fb, &sb, &b, 1e-8, "filter b");
                        assert_eq!((fa.mass, fa.energy), (-m, -fb.energy));
                        solved += 1;
                    }
                }
            }
        }
        assert!(solved > 4000, "{solved} of 4500");
    }

    /// The invariant used by the lanes is the one of the scalar helpers.
    #[test]
    fn outgoing_invariant_matches() {
        let gas = GasModel::new(FuelSpec::isooctane());
        let mut g = Lcg(3);
        let e: [EndState; 4] = std::array::from_fn(|_| end(&mut g, &gas, 1.2e5, 0.3));
        let r = Ends::new(&e.each_ref()).r_out.to_array();
        for i in 0..4 {
            assert!((r[i] - outgoing_invariant(&e[i])).abs() < 1e-10 * r[i].abs());
        }
    }
}
