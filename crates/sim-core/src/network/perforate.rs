//! Perforated tube sections with optional absorbent fill (architecture §7.3 extension).
//!
//! A section of cells `[i0, i1)` of a pipe exchanges gas laterally, through the holes of its wall,
//! either with a [`VolumeState`] (concentric resonator or reverse-flow chamber cavity, case a) or with
//! the cells of a second pipe covering the same length (concentric annulus modelled as its own 1D
//! pipe, case b). Concept: Sullivan & Crocker (1978), J. Acoust. Soc. Am. 64(1), 207-215; element
//! catalogue in Munjal (2014), *Acoustics of Ducts and Mufflers*, 2nd ed., ch. 5 (perforated elements).
//!
//! Model **[S]**: each cell is a quasi-steady compressible orifice (Heywood 1988 App. C, via
//! [`mass_flow`]) of effective area `C_D · φ · P · Δx` (porosity `φ`, wall perimeter `P`, cell length
//! `Δx`). The gas inertance of the holes (Sullivan & Crocker's `l_eff`/mass term) is not modelled, so
//! the element is resistive, not resonant: it damps and shunts the pipe like an acoustic side branch
//! with a nonlinear resistance, but a Helmholtz-type tuned peak needs the neck inertia of the holes.
//! Static pressures of the cells are used as stagnation pressures (axial velocity neglected) **[S]**.
//!
//! Absorbent fill **[SE]** (switchable: `absorbent = None` ≡ σ = 0): a layer of fibrous material of
//! thickness `t` and flow resistivity `σ` between the perforate and the outer volume adds a linear
//! pressure drop `Δp = σ·t·u_s` in series with the orifice, where `u_s = ṁ/(ρ·P·Δx)` is the
//! superficial velocity through the layer (flow spread over the perforated wall surface; this is
//! `φ` times the hole velocity, the usual equivalent-impedance reduction of Sullivan & Crocker).
//! Darcy (1856) law; the resistivity range of validity of the Delany & Bazley (1970), Applied
//! Acoustics 3, 105-116, empirical fit of fibrous absorbers is `10³ ≲ σ ≲ 5·10⁴ Pa·s/m²` (rayl/m),
//! which spans glass and rock wool of 20-200 kg/m³ (typical, to verify per product).
//!
//! Conservation: for every cell pair one mass flow is computed and applied with opposite signs. Mass,
//! energy (absolute total energy `h + u²/2` of the donor gas) and species are conserved to round-off;
//! axial momentum is: entering gas brings zero, leaving gas takes the cell momentum (see
//! [`CellSource`]).
//!
//! Stability **[S]**: the flow per cell is limited to half of the mass that would equalise the two
//! pressures over the step (compliances `γp/m`), which keeps the explicit coupling free of overshoot
//! for stiff (large-area or low-resistance) perforations, and to 20 % of the donor mass per step.

use std::ops::Range;

use super::solve::illinois;
use crate::flow::face::{FaceFlux, VolumeState};
use crate::flow::orifice::{mass_flow, GasState};
use crate::pipe::{CellSource, CellState, Pipe};
use crate::thermo::mixture::Composition;
use std::f64::consts::PI;

/// Maximum fraction of the donor mass a lateral flow may remove in one call (stability).
const MAX_DONOR_FRACTION: f64 = 0.2;
/// Fraction of the pressure-equalising mass a lateral flow may transfer in one call (stability).
const MAX_EQUALISE_FRACTION: f64 = 0.5;

/// Absorbent fill between the perforate and the outer volume **[SE]**.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Absorbent {
    /// Flow resistivity σ, Pa·s/m² (Delany & Bazley range 1e3 to 5e4; 0 disables the fill).
    pub resistivity: f64,
    /// Layer thickness `t`, m.
    pub thickness: f64,
}

/// Perforated wall description.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Perforate {
    /// Porosity φ: open area over wall area (-), 0.02 to 0.30 for exhaust perforates (Munjal 2014).
    pub porosity: f64,
    /// Hole diameter, m (informational: hole count per area, see [`Perforate::hole_density`]; the
    /// quasi-steady model depends only on the open area **[S]**).
    pub hole_diameter: f64,
    /// Discharge coefficient of the holes (-): 0.6 to 0.8 for sharp-edged perforates of wall thickness
    /// comparable to the hole diameter (typical, to verify; orifice values of Heywood 1988 §6.3 and
    /// the 0.6-0.7 usually used in exhaust-system models).
    pub cd: f64,
    /// Optional absorbent fill [SE].
    pub absorbent: Option<Absorbent>,
}

impl Perforate {
    /// Number of holes per square metre of wall, `4φ/(π d²)`.
    pub fn hole_density(&self) -> f64 {
        4.0 * self.porosity / (PI * self.hole_diameter * self.hole_diameter)
    }
}

/// Mass flow from the upstream state `up` (stagnation) to the pressure `p_down` through the orifice of
/// effective area `cd_area` in series with a linear resistance `k` (Pa per kg/s), kg/s (≥ 0).
///
/// With `k = 0` this is the plain orifice law. Otherwise the pressure after the orifice `p_down + q` is
/// the root of `ṁ_orifice(p_down + q) − q/k = 0` in `q ∈ [0, p_up − p_down]` (bracketed; the first
/// term decreases and the second increases with `q`).
pub fn series_flow(cd_area: f64, up: &GasState, p_down: f64, k: f64) -> f64 {
    if k <= 0.0 {
        return mass_flow(cd_area, up, p_down);
    }
    let dp = up.p - p_down;
    if dp <= 0.0 || cd_area <= 0.0 {
        return 0.0;
    }
    let f = |q: f64| mass_flow(cd_area, up, p_down + q) - q / k;
    let f0 = f(0.0);
    let f1 = -dp / k;
    let q = illinois(f, 0.0, dp, f0, f1, 1e-10);
    q / k
}

/// Flow rate (kg/s, positive out of `a`) between two cell states and the donor index (true = `a`).
fn pair_flow(perf: &Perforate, a: &CellState, b: &CellState, area_open: f64, area_surf: f64, dt: f64) -> f64 {
    let (up, down, a_is_up) = if a.p >= b.p { (a, b, true) } else { (b, a, false) };
    let k = match perf.absorbent {
        Some(ab) if ab.resistivity > 0.0 && ab.thickness > 0.0 => ab.resistivity * ab.thickness / (up.rho * area_surf),
        _ => 0.0,
    };
    let m = limit_lateral(series_flow(perf.cd * area_open, &up.gas_state(), down.p, k), up, down, dt);
    if a_is_up {
        m
    } else {
        -m
    }
}

/// Stability limiters of a lateral flow `m` from `up` to `down` (module documentation).
#[inline]
pub(super) fn limit_lateral(m: f64, up: &CellState, down: &CellState, dt: f64) -> f64 {
    let dp = up.p - down.p;
    let comp = up.gamma * up.p / up.mass.max(1e-300) + down.gamma * down.p / down.mass.max(1e-300);
    m.min(MAX_EQUALISE_FRACTION * dp / (comp * dt)).min(MAX_DONOR_FRACTION * up.mass / dt)
}

fn cell_geometry(perf: &Perforate, cs: &CellState, dx: f64) -> (f64, f64) {
    let perimeter = (4.0 * PI * cs.area).sqrt();
    let area_surf = perimeter * dx;
    (perf.porosity * area_surf, area_surf)
}

/// State of a 0D volume as seen by one of the `n` cells of a perforated section (it is shared by
/// the `n` cells: each sees 1/n of its mass, i.e. n-fold compliance and a 1/n donor cap).
pub fn volume_as_cell(vol: &VolumeState, vol_mass: f64, n: usize) -> CellState {
    CellState {
        mass: vol_mass / n.max(1) as f64,
        area: 0.0,
        rho: vol.rho(),
        u: 0.0,
        p: vol.p,
        t: vol.t,
        y: vol.y,
        r: vol.r,
        gamma: vol.gamma,
        h: vol.h,
    }
}

/// One cell `cs` of a perforated section (cell length `dx`) exchanging with a volume seen as `vs`
/// (from [`volume_as_cell`]): the lateral source of the cell and the flux into the volume. Pure
/// function of the states, so the cells of a section can be evaluated in parallel.
pub fn perforate_cell_to_volume(perf: &Perforate, cs: &CellState, dx: f64, vol: &VolumeState, vs: &CellState, dt: f64) -> (CellSource, FaceFlux) {
    let (a_open, a_surf) = cell_geometry(perf, cs, dx);
    cell_exchange(pair_flow(perf, cs, vs, a_open, a_surf, dt), cs, vol)
}

/// Lateral source of the cell `cs` and flux into the volume `vol` of a flow `s` (kg/s, > 0 out of the
/// cell).
#[inline]
pub(super) fn cell_exchange(s: f64, cs: &CellState, vol: &VolumeState) -> (CellSource, FaceFlux) {
    if s >= 0.0 {
        // Out of the pipe cell into the volume.
        (CellSource::outflow(s, cs), transport(s, &cs.y, cs.h + 0.5 * cs.u * cs.u))
    } else {
        let r = -s;
        (CellSource::inflow(r, &vol.y, vol.h), transport(-r, &vol.y, vol.h))
    }
}

/// Perforated section of `pipe` (cells `cells`) exchanging with a 0D volume of state `vol` and gas mass
/// `vol_mass` (kg) over the step `dt` (s). Sets the lateral sources of the pipe for its next
/// [`Pipe::step`] (added to any already present) and returns the flux **into the volume** (mass,
/// energy, species; apply with `Volume0D::apply(dt, &flux)`).
pub fn perforate_to_volume(
    perf: &Perforate,
    pipe: &mut Pipe,
    cells: Range<usize>,
    vol: &VolumeState,
    vol_mass: f64,
    dt: f64,
) -> FaceFlux {
    let vs = volume_as_cell(vol, vol_mass, cells.len());
    let dx = pipe.dx();
    let mut into_vol = FaceFlux::zero();
    for i in cells {
        let (src, flux) = perforate_cell_to_volume(perf, &pipe.cell_state(i), dx, vol, &vs, dt);
        pipe.add_lateral(i, &src);
        into_vol = into_vol.axpy(1.0, &flux);
    }
    into_vol
}

fn transport(mass_into_volume: f64, y: &Composition, e_tot: f64) -> FaceFlux {
    FaceFlux {
        mass: mass_into_volume,
        momentum: 0.0,
        energy: mass_into_volume * e_tot,
        species: [mass_into_volume * y[0], mass_into_volume * y[1], mass_into_volume * y[2]],
    }
}

/// Perforated section of pipe `a` (cells `cells_a`) exchanging with the cells `cells_b` of pipe `b`
/// (same number of cells; `reverse_b` pairs the first cell of `a` with the last of `b`, for a
/// reverse-flow annulus). Hole geometry from pipe `a` (the perforated tube). Sets the lateral sources
/// of both pipes for their next step.
pub fn perforate_between(
    perf: &Perforate,
    a: &mut Pipe,
    cells_a: Range<usize>,
    b: &mut Pipe,
    cells_b: Range<usize>,
    reverse_b: bool,
    dt: f64,
) {
    assert_eq!(cells_a.len(), cells_b.len(), "perforated sections must cover the same number of cells");
    let dx = a.dx();
    let n_b = cells_b.len();
    for (k, i) in cells_a.clone().enumerate() {
        let j = if reverse_b { cells_b.start + n_b - 1 - k } else { cells_b.start + k };
        let ca = a.cell_state(i);
        let cb = b.cell_state(j);
        let (a_open, a_surf) = cell_geometry(perf, &ca, dx);
        let s = pair_flow(perf, &ca, &cb, a_open, a_surf, dt);
        if s >= 0.0 {
            // Gas leaves `a` and enters `b` with its total energy and zero axial momentum.
            let e = ca.h + 0.5 * ca.u * ca.u;
            a.add_lateral(i, &CellSource::outflow(s, &ca));
            b.add_lateral(j, &CellSource::inflow(s, &ca.y, e));
        } else {
            let r = -s;
            let e = cb.h + 0.5 * cb.u * cb.u;
            b.add_lateral(j, &CellSource::outflow(r, &cb));
            a.add_lateral(i, &CellSource::inflow(r, &cb.y, e));
        }
    }
}
