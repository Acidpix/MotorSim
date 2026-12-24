//! Interior face fluxes of one or several pipes: van Leer slopes, MUSCL-Hancock predictor and HLLC, on
//! the cells of all the pipes laid end to end.
//!
//! **Why end to end.** An engine has many short pipes (2 to 23 cells on the inline-4): one pipe at a time,
//! an eight-lane kernel would be mostly empty. The slopes are zero in the end cells of each pipe, so no
//! information crosses from one pipe to the next, and the fluxes computed at the joints are discarded.
//!
//! **Formation energy.** With the lump-linear frozen EOS of a cell (module documentation of [`super`]),
//! `ρE = Σ ρ_k a_k + ρu²/2 + p/(γ−1)`. The first part is linear in the conserved lump densities, with
//! coefficients constant over the cell, so it goes through the predictor unchanged, cancels in the pressure
//! recovery and is carried through a face by the lump fluxes of the upwind side:
//! `F_E = F_E' + Σ a_k F_k`. The kernels therefore work on the thermal and kinetic energies only (`F_E'`),
//! and [`Faces::fluxes_of`] adds the formation part in double precision.
//!
//! **Precision.** The kernels exist in double and in single precision. In single precision (eight cells
//! per instruction instead of four) only the *reconstruction and the fluxes* are rounded, to about 10⁻⁷ of
//! their value; the conserved quantities, their update, the temperature inversion, the formation energies,
//! the areas, the friction and the heat transfer stay in double precision. The same flux leaves one cell and
//! enters its neighbour: mass, energy and species are conserved exactly as in double precision, and the
//! rounding does not accumulate. The measured effect is documented in the architecture, §35.4.

use super::simd::{hllc, load, store, Lane, Side};
use super::{padded, Pipe};
use wide::CmpGe;

/// Edge state columns: ρ, u, p, Y_F, Y_B, 1/ρ, γ − 1, 1/(γ − 1).
const EDGE: usize = 8;

/// Work columns of the kernels for the cells of several pipes end to end. Cell `c` is at index `V::N + c`,
/// so that the loads shifted by one cell stay inside.
#[derive(Clone)]
pub(super) struct Faces<V: Lane> {
    /// First cell of each pipe.
    start: Vec<usize>,
    /// Number of cells of all the pipes.
    cells: usize,
    r_lin: [f64; 3],
    /// Constant columns: A'/A, 1/D, 1/(2Δx), and 1 inside a pipe or 0 in its end cells.
    area_ratio: Vec<V::S>,
    inv_d: Vec<V::S>,
    half_inv_dx: Vec<V::S>,
    inner: Vec<V::S>,
    /// Gathered from the pipes: ρ, u, p, Y_F, Y_B; lump specific heats; friction factor; 1/(γ − 1).
    w: [Vec<V::S>; 5],
    cv: [Vec<V::S>; 3],
    fric: Vec<V::S>,
    inv_gm1: Vec<V::S>,
    /// Predicted states at the left and right edge of each cell.
    el: [Vec<V::S>; EDGE],
    er: [Vec<V::S>; EDGE],
    /// Flux per unit area through the right face of each cell.
    flux: [Vec<V::S>; 5],
}

impl<V: Lane> Faces<V> {
    /// Columns for `pipes` (each keeps its place, see [`Faces::gather`]).
    pub(super) fn new(pipes: &[&Pipe]) -> Self {
        let mut start = Vec::with_capacity(pipes.len());
        let mut cells = 0;
        for p in pipes {
            start.push(cells);
            cells += p.n;
        }
        let len = V::N + cells.div_ceil(V::N) * V::N + V::N;
        let zero = || vec![V::narrow(0.0); len];
        let one = || vec![V::narrow(1.0); len];
        let mut f = Faces {
            start,
            cells,
            r_lin: pipes[0].r_lin,
            area_ratio: zero(),
            inv_d: one(),
            half_inv_dx: one(),
            inner: zero(),
            w: std::array::from_fn(|_| one()),
            cv: std::array::from_fn(|_| one()),
            fric: zero(),
            inv_gm1: one(),
            el: std::array::from_fn(|_| one()),
            er: std::array::from_fn(|_| one()),
            flux: std::array::from_fn(|_| zero()),
        };
        for (p, &s) in pipes.iter().zip(&f.start) {
            for i in 0..p.n {
                let c = V::N + s + i;
                f.area_ratio[c] = V::narrow(p.area_ratio[i]);
                f.inv_d[c] = V::narrow(p.inv_d[i]);
                f.half_inv_dx[c] = V::narrow(0.5 / p.dx);
                f.inner[c] = V::narrow(if i > 0 && i + 1 < p.n { 1.0 } else { 0.0 });
            }
        }
        f
    }

    /// Copies the primitive columns, closures and specific heats of pipe `slot`.
    #[inline]
    pub(super) fn gather(&mut self, slot: usize, p: &Pipe) {
        let s = &p.scratch;
        let at = V::N + self.start[slot];
        let copy = |to: &mut [V::S], from: &[f64]| {
            for (t, f) in to[at..at + p.n].iter_mut().zip(&from[..p.n]) {
                *t = V::narrow(*f);
            }
        };
        for (to, from) in self.w.iter_mut().zip(&s.w) {
            copy(to, from);
        }
        for (to, from) in self.cv.iter_mut().zip(&s.lin[3..]) {
            copy(to, from);
        }
        copy(&mut self.fric, &s.fric);
        copy(&mut self.inv_gm1, &s.inv_gm1);
    }

    /// Fluxes through every face between two neighbouring cells, for a step `dt`.
    pub(super) fn compute(&mut self, dt: f64) {
        self.predict(dt);
        self.riemann();
    }

    /// Edge states of every cell: limited slopes of the primitive columns, then the MUSCL-Hancock
    /// half-step predictor (the edge states advanced by `dt/2` with the physical fluxes of the cell's own
    /// edge states and the cell sources: friction, pressure and area-taper terms, density form).
    #[inline(never)]
    fn predict(&mut self, dt: f64) {
        let len = self.inner.len();
        // Every column re-cut to the same length: a single bounds check per load.
        let w = self.w.each_ref().map(|c| &c[..len]);
        let cv = self.cv.each_ref().map(|c| &c[..len]);
        let [area_ratio, inv_d, half_inv_dx, inner, fric, igm] = [&self.area_ratio, &self.inv_d, &self.half_inv_dx, &self.inner, &self.fric, &self.inv_gm1].map(|c| &c[..len]);
        let mut el = self.el.each_mut().map(|c| &mut c[..len]);
        let mut er = self.er.each_mut().map(|c| &mut c[..len]);
        let k = V::splat;
        let r_lin = self.r_lin.map(k);
        let (half, dt, hdt) = (k(0.5), k(dt), k(0.5 * dt));
        for i in (V::N..V::N + self.cells).step_by(V::N) {
            let ld = |c: &[V::S]| V::load(c, i);
            let inside = ld(inner);
            // Van Leer (1974) limited slope, branch-free: where the slope is kept `dl·dr > 0`, so the
            // denominator is positive and its guard changes nothing.
            let base = w.map(ld);
            let half_slope: [V; 5] = std::array::from_fn(|v| {
                let dl = base[v] - V::load(w[v], i - 1);
                let dr = V::load(w[v], i + 1) - base[v];
                let den = dl.abs() + dr.abs();
                let q = (dl * dr.abs() + dl.abs() * dr) / den.gt(V::tiny()).pick(den, V::tiny());
                half * ((dl * dr).gt(k(0.0)).pick(q, k(0.0)) * inside)
            });
            let eos = Eos { cv: cv.map(ld), r: r_lin };
            let vl: [V; 5] = std::array::from_fn(|v| base[v] - half_slope[v]);
            let vr: [V; 5] = std::array::from_fn(|v| base[v] + half_slope[v]);
            let (gl, gr) = (eos.at(vl[3], vl[4]), eos.at(vr[3], vr[4]));
            let (mut cl, fl) = cons_flux(&vl, gl.1);
            let (mut cr, fr) = cons_flux(&vr, gr.1);
            let [rho, u, p, yf, yb] = base;
            let frc = k(2.0) * ld(fric) * ld(inv_d) * rho * u * u.abs();
            let etot = rho * (half * u * u) + p * ld(igm);
            let arat = ld(area_ratio);
            let ru = rho * u * arat;
            let src = [-ru, -ru * u - frc, -u * (etot + p) * arat, -ru * yf, -ru * yb];
            let fac = dt * ld(half_inv_dx);
            for v in 0..5 {
                let du = fac * (fl[v] - fr[v]) + hdt * src[v];
                cl[v] = cl[v] + du;
                cr[v] = cr[v] + du;
            }
            for (col, v) in el.iter_mut().zip(to_edge(&cl, &vl, gl, &eos)) {
                v.store(col, i);
            }
            for (col, v) in er.iter_mut().zip(to_edge(&cr, &vr, gr, &eos)) {
                v.store(col, i);
            }
        }
    }

    /// HLLC between the right edge state of each cell and the left edge state of the next one.
    #[inline(never)]
    fn riemann(&mut self) {
        let len = self.inner.len();
        let el = self.el.each_ref().map(|c| &c[..len]);
        let er = self.er.each_ref().map(|c| &c[..len]);
        let mut flux = self.flux.each_mut().map(|c| &mut c[..len]);
        let side = |c: &[&[V::S]; EDGE], i: usize| {
            let [rho, u, p, yf, yb, inv_rho, gm1, inv_gm1] = c.map(|c| V::load(c, i));
            Side { rho, u, p, yf, yb, inv_rho, gm1, inv_gm1 }
        };
        for i in (V::N..V::N + self.cells).step_by(V::N) {
            let f = hllc(&side(&er, i), &side(&el, i + 1));
            for (col, v) in flux.iter_mut().zip(f) {
                v.store(col, i);
            }
        }
    }

    /// Writes the rates (flux × area, formation energy included) through the interior faces `1..n` of pipe
    /// `slot` into its flux columns. The entries of the end faces are left to the boundary fluxes.
    #[inline]
    pub(super) fn fluxes_of(&self, slot: usize, p: &mut Pipe) {
        let m = padded(p.n - 1);
        let at = V::N + self.start[slot];
        let s = &mut p.scratch;
        let [la, lf, lb, ..] = s.lin.each_ref().map(|c| &c[..m + 1]);
        let area = &p.area_face[..m + 1];
        let [f0, f1, f2, f3, f4] = s.flux.each_mut().map(|c| &mut c[..m + 1]);
        for i in (0..m).step_by(4) {
            let a = load(area, i + 1);
            let [mass, mom, en, fuel, burned] = self.flux.each_ref().map(|c| V::widen(c, at + i) * a);
            // Upwind side of the contact: the sign of the mass flux.
            let left = mass.cmp_ge(wide::f64x4::splat(0.0));
            let up = |c: &[f64]| left.blend(load(c, i), load(c, i + 1));
            store(f0, i + 1, mass);
            store(f1, i + 1, mom);
            store(f2, i + 1, en + (up(la) * mass + up(lf) * fuel + up(lb) * burned));
            store(f3, i + 1, fuel);
            store(f4, i + 1, burned);
        }
    }
}

/// Specific heats of the lumps of the cells (`c_v,air` and the differences of the other two with it) and
/// their gas constants likewise.
struct Eos<V> {
    cv: [V; 3],
    r: [V; 3],
}

impl<V: Lane> Eos<V> {
    /// `(γ − 1, 1/(γ − 1))` of the composition (Y_F, Y_B): `1/(γ−1) = Σ Y_k c_v,k / Σ Y_k R_k`, with a
    /// single division.
    #[inline(always)]
    fn at(&self, yf: V, yb: V) -> (V, V) {
        let cv = self.cv[0] + yf * self.cv[1] + yb * self.cv[2];
        let r = self.r[0] + yf * self.r[1] + yb * self.r[2];
        let d = V::splat(1.0) / (cv * r);
        (r * r * d, cv * cv * d)
    }
}

/// Conserved vector and physical flux of edge states `[ρ, u, p, Y_F, Y_B]` (without formation energy).
#[inline(always)]
fn cons_flux<V: Lane>(v: &[V; 5], inv_gm1: V) -> ([V; 5], [V; 5]) {
    let m = v[0] * v[1];
    let e = v[0] * (V::splat(0.5) * v[1] * v[1]) + v[2] * inv_gm1;
    ([v[0], m, e, v[0] * v[3], v[0] * v[4]], [m, m * v[1] + v[2], v[1] * (e + v[2]), m * v[3], m * v[4]])
}

/// Edge state columns of an advanced conserved vector `c`; the unadvanced edge state `v` (with its
/// `(γ − 1, 1/(γ − 1))` `g`) where the result is not physical (non-positive or non-finite ρ or p).
#[inline(always)]
fn to_edge<V: Lane>(c: &[V; 5], v: &[V; 5], g: (V, V), eos: &Eos<V>) -> [V; EDGE] {
    let k = V::splat;
    let rho = c[0];
    let inv_rho = k(1.0) / rho;
    let u = c[1] * inv_rho;
    let (yf, yb) = (c[3] * inv_rho, c[4] * inv_rho);
    let (gm1, inv_gm1) = eos.at(yf, yb);
    let p = (c[2] - rho * (k(0.5) * u * u)) * gm1;
    // Physical when ρ > 0 and 0 < p < ∞ (false for NaN).
    let ok = rho.gt(k(0.0)).and(p.gt(k(0.0))).and(p.lt(k(f64::INFINITY)));
    let old = [v[0], v[1], v[2], v[3], v[4], k(1.0) / v[0], g.0, g.1];
    let new = [rho, u, p, yf, yb, inv_rho, gm1, inv_gm1];
    std::array::from_fn(|i| ok.pick(new[i], old[i]))
}
