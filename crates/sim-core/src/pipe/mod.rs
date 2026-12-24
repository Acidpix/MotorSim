//! Quasi-1D compressible pipe solver (architecture §3.2, §3.3, §6.4, §7).
//!
//! Finite-volume solver of the conservation laws of a duct of slowly varying area A(x)
//! (Winterbone and Pearson 2000, ch. 2–3):
//!
//! * `∂(ρA)/∂t + ∂(ρuA)/∂x = 0`
//! * `∂(ρuA)/∂t + ∂((ρu²+p)A)/∂x = p dA/dx − (4f/D)·½ρu|u|·A`
//! * `∂(ρEA)/∂t + ∂(u(ρE+p)A)/∂x = q̇_wall·A`, with `E` the absolute total energy
//! * `∂(ρY_k A)/∂t + ∂(ρuY_k A)/∂x = 0` for the FUEL and BURNED lumps (AIR = remainder).
//!
//! Scheme: MUSCL-Hancock on primitive variables, van Leer limiter, HLLC fluxes (Toro 2009, ch. 10, 14).
//! The pressure term is discretised as `p_i (A_{i+½} − A_{i−½})` **[S]** (conservative, not
//! well-balanced in general; exactly balanced for a uniform pressure at rest).
//!
//! Thermodynamics: the energy is absolute and inverted through [`GasModel`]. Each cell keeps its
//! temperature; one warm-started Newton step per time step inverts `GasModel::u`. The MUSCL
//! reconstruction, the predictor and the Riemann solver use an equation of state frozen per cell over
//! the step **[S]**, linearised *per lump* about the cell temperature: each lump k has the energy
//! `e_k(T) ≈ a_k + c_v,k T`, so a state of composition Y has `ρe = ρ Σ Y_k a_k + p Σ Y_k c_v,k / Σ Y_k R_k`.
//! Every reconstructed or predicted state thus carries the energy of its own composition: with a single
//! offset per cell (the composition of the cell mean), the energy and the species fluxes did not match
//! at a composition interface, which produced spurious pressure and velocity oscillations (up to 3.7 %
//! and 12 m/s at a fresh/burned interface; see `pipe::tests::contact_interfaces_keep_pressure`).
//!
//! Conservation: mass, momentum, energy and species change only through the boundary face fluxes and
//! the wall heat exchange, which is transferred exactly to the wall nodes (or taken by the caller).
//!
//! Walls: either integrated by the pipe (`external_wall: false`, wall nodes every ~5 cm with axial
//! conduction, outside convection and radiation), or driven from outside (`external_wall: true`,
//! see [`Pipe::set_wall_temperature`] and [`Pipe::take_wall_heat`]).

#![allow(clippy::needless_range_loop)] // indexed loops over several structure-of-arrays columns

pub(crate) mod closure;
mod hllc;
mod simd;

/// Tests only: run the scalar kernels everywhere (reference for the four-cell paths).
#[cfg(test)]
pub(crate) static FORCE_SCALAR: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);

/// Number of leading cells handled four at a time (`n` rounded down to a multiple of 4).
#[inline(always)]
fn quads(n: usize) -> usize {
    #[cfg(test)]
    if FORCE_SCALAR.load(std::sync::atomic::Ordering::Relaxed) {
        return 0;
    }
    n / 4 * 4
}
mod walls;
#[cfg(test)]
mod tests;

use std::f64::consts::PI;

use crate::flow::face::{End, EndState, FaceFlux};
use crate::prof::{time, Slot};
use crate::thermal::materials::Material;
use crate::thermo::mixture::{Composition, GasModel, BURNED, FUEL};
use closure::{fanning_friction, gas_side_h, GasSide};
use hllc::{hllc, Prim};
use walls::WallNodes;

/// CFL number of the explicit scheme (Δt ≤ C·Δx/max(|u|+a)), architecture §3.3.
pub const CFL: f64 = 0.8;

/// Wall friction model of a pipe (architecture §7.1).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum FrictionModel {
    /// No wall friction (inviscid pipe).
    Inviscid,
    /// Blasius (1913) Fanning factor, `0.0791 Re^−0.25` turbulent, `16/Re` laminar below Re = 2300 **[SE]**.
    Blasius,
    /// Haaland (1983) fit to the Colebrook equation with absolute roughness `roughness` (m) **[SE]**.
    Haaland {
        /// Absolute wall roughness, m.
        roughness: f64,
    },
}

/// Gas-side wall heat transfer model (architecture §6.4, §7.1).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum WallHeatModel {
    /// No heat exchange with the walls.
    Adiabatic,
    /// Constant coefficient `h` in W/(m²·K).
    Constant {
        /// Heat transfer coefficient, W/(m²·K).
        h: f64,
    },
    /// Colburn analogy `h = (f/2) ρ|u| c_p Pr^−2/3` **[SE]**.
    Colburn,
    /// Caton and Heywood (1981) port correlation **[SE]**. Currently a Dittus-Boelter stand-in
    /// (constants not verified against the primary source, see `closure.rs`).
    CatonHeywood,
}

/// Outside convection of the pipe wall (architecture §6.4).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum ExternalConvection {
    /// Natural convection, Churchill and Chu (1975) horizontal cylinder, plus radiation.
    Natural,
    /// Forced cross-flow, Churchill and Bernstein (1977), at the given air speed (m/s), plus radiation.
    Forced {
        /// Air speed across the pipe, m/s.
        air_speed: f64,
    },
}

/// Wall description of a pipe (used only when `PipeSpec::external_wall` is false).
#[derive(Debug, Clone, PartialEq)]
pub struct PipeWallSpec {
    /// Wall material (thermal properties from `thermal::materials`).
    pub material: Material,
    /// Wall thickness, m.
    pub thickness: f64,
    /// Optional insulation layer: (conductivity W/(m·K), thickness m). Planar series resistance **[S]**.
    pub insulation: Option<(f64, f64)>,
    /// Outer surface emissivity (-).
    pub emissivity: f64,
    /// Target axial length of one wall node, m.
    pub segment_length: f64,
    /// Outside convection model.
    pub external: ExternalConvection,
    /// Ambient temperature, K.
    pub ambient_temperature: f64,
    /// Initial wall temperature, K.
    pub initial_temperature: f64,
}

/// Construction parameters of a pipe.
#[derive(Debug, Clone, PartialEq)]
pub struct PipeSpec {
    /// Display name.
    pub name: String,
    /// Length, m.
    pub length: f64,
    /// Inner diameter at the left end, m.
    pub d_left: f64,
    /// Inner diameter at the right end, m (linear taper in between).
    pub d_right: f64,
    /// Target cell size, m; the number of cells is `ceil(length / dx_target)`.
    pub dx_target: f64,
    /// Wall friction model.
    pub friction: FrictionModel,
    /// Gas-side heat transfer model.
    pub heat: WallHeatModel,
    /// Wall description (ignored in external wall mode, but still required).
    pub wall: PipeWallSpec,
    /// If true the pipe does not integrate its own wall nodes: the caller sets the wall temperature
    /// with [`Pipe::set_wall_temperature`], calls to [`Pipe::step_walls`] do nothing, and the gas→wall
    /// heat is collected with [`Pipe::take_wall_heat`] (for the engine thermal model, e.g. head ports).
    pub external_wall: bool,
}

/// Read-only view of one gas cell, for telemetry and UI.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CellView {
    /// Cell centre position from the left end, m.
    pub x: f64,
    /// Cell-centre cross-section, m².
    pub area: f64,
    /// Density, kg/m³.
    pub rho: f64,
    /// Velocity, m/s.
    pub u: f64,
    /// Static pressure, Pa.
    pub p: f64,
    /// Temperature, K.
    pub t: f64,
    /// Lump mass fractions (air, fuel, burned).
    pub y: Composition,
}

/// Lateral (wall) source rates of one cell, held constant over the next [`Pipe::step`] and applied
/// as `Δ = rate·dt` (proportionally over sub-steps). Sign: positive = into the cell.
///
/// Momentum convention: gas entering laterally brings zero axial momentum; gas leaving takes the
/// axial momentum of its cell (`−u·ṁ`). The caller applies the opposite sources to the other side so
/// that mass, energy and species are conserved to round-off (momentum is not: the lateral jet
/// momentum is absorbed by the wall **[S]**).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct CellSource {
    /// Mass rate, kg/s.
    pub mass: f64,
    /// Axial momentum rate, N.
    pub momentum: f64,
    /// Absolute total energy rate, W.
    pub energy: f64,
    /// Fuel-lump mass rate, kg/s.
    pub fuel: f64,
    /// Burned-lump mass rate, kg/s.
    pub burned: f64,
}

impl CellSource {
    /// Source of a mass flow `mass` (kg/s, positive into the cell) of composition `y` carrying specific
    /// total energy `e_tot` (J/kg, `h + v²/2`) and zero axial momentum.
    pub fn inflow(mass: f64, y: &Composition, e_tot: f64) -> Self {
        CellSource { mass, momentum: 0.0, energy: mass * e_tot, fuel: mass * y[FUEL], burned: mass * y[BURNED] }
    }

    /// Source of gas of the cell state `cs` leaving laterally at the rate `mass_out` (kg/s, > 0): the
    /// gas takes the cell's composition, total energy `h + u²/2` and axial momentum `u`.
    pub fn outflow(mass_out: f64, cs: &CellState) -> Self {
        CellSource {
            mass: -mass_out,
            momentum: -mass_out * cs.u,
            energy: -mass_out * (cs.h + 0.5 * cs.u * cs.u),
            fuel: -mass_out * cs.y[FUEL],
            burned: -mass_out * cs.y[BURNED],
        }
    }

    /// Adds `other` to `self`.
    pub fn add(&mut self, other: &CellSource) {
        self.mass += other.mass;
        self.momentum += other.momentum;
        self.energy += other.energy;
        self.fuel += other.fuel;
        self.burned += other.burned;
    }
}

/// Full thermodynamic state of one cell, for the coupling models of the caller (lateral exchange).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CellState {
    /// Gas mass of the cell, kg.
    pub mass: f64,
    /// Cell-centre cross-section, m².
    pub area: f64,
    /// Density, kg/m³.
    pub rho: f64,
    /// Axial velocity, m/s.
    pub u: f64,
    /// Static pressure, Pa.
    pub p: f64,
    /// Temperature, K.
    pub t: f64,
    /// Lump mass fractions.
    pub y: Composition,
    /// Specific gas constant, J/(kg·K).
    pub r: f64,
    /// Ratio of specific heats at `t`.
    pub gamma: f64,
    /// Absolute specific enthalpy at `t`, J/kg.
    pub h: f64,
}

impl CellState {
    /// Static gas state for the orifice equations (velocity neglected **[S]**).
    pub fn gas_state(&self) -> crate::flow::orifice::GasState {
        crate::flow::orifice::GasState { p: self.p, t: self.t, r: self.r, gamma: self.gamma }
    }
}

/// Per-cell scratch arrays of the solver (structure-of-arrays where it matters).
#[derive(Clone)]
struct Scratch {
    /// Primitive cell values, columns: ρ, u, p, Y_FUEL, Y_BURNED.
    w: [Vec<f64>; 5],
    /// Frozen γ per cell.
    gam: Vec<f64>,
    /// 1/(γ−1) per cell.
    inv_gm1: Vec<f64>,
    /// Specific heat at constant pressure per cell, J/(kg·K).
    cp: Vec<f64>,
    /// Absolute enthalpies of the AIR, BURNED and FUEL lumps at the cell temperature, J/kg (the fuel one is
    /// NaN when the cell held no fuel at the start of the step), reused by the temperature inversion.
    hl: [Vec<f64>; 3],
    /// Frozen energy offset per cell, J/kg.
    off: Vec<f64>,
    /// Lump-linear frozen EOS per cell: `a_air`, `a_fuel − a_air`, `a_burned − a_air` (J/kg) and
    /// `c_v,air`, `c_v,fuel − c_v,air`, `c_v,burned − c_v,air` (J/(kg·K)) at the cell temperature, with
    /// `a_k = h_k(T) − c_p,k(T)·T` (fuel terms zero when the cell holds no fuel: its edge states then
    /// hold none either).
    lin: [Vec<f64>; 6],
    /// 1/c_v per cell at the start of the step, kg·K/J (Newton slope).
    inv_cv: Vec<f64>,
    /// Fanning friction factor per cell (-).
    fric: Vec<f64>,
    /// Gas-side heat transfer coefficient per cell, W/(m²·K).
    h: Vec<f64>,
    /// Wall heat flow into the gas per unit volume, W/m³ (positive = into the gas).
    q: Vec<f64>,
    /// Limited slopes of the primitive columns.
    sig: [Vec<f64>; 5],
    /// Predicted states at the left and right edge of each cell, columns: ρ, u, p, Y_FUEL, Y_BURNED, 1/ρ.
    el: [Vec<f64>; 6],
    er: [Vec<f64>; 6],
    /// Face rates (not per unit area): mass, momentum, energy, fuel, burned, in +x direction.
    flux: [Vec<f64>; 5],
}

/// Quasi-1D gas pipe. See the module documentation for the equations and the scheme.
#[derive(Clone)]
pub struct Pipe {
    gas: GasModel,
    /// Gas constants of the lumps for the lump-linear EOS: `R_air`, `R_fuel − R_air`, `R_burned − R_air`.
    r_lin: [f64; 3],
    name: String,
    length: f64,
    dx: f64,
    d_left: f64,
    d_right: f64,
    friction: FrictionModel,
    heat: WallHeatModel,
    air_speed: f64,
    walls: WallNodes,
    /// Cell-centre positions, m.
    x: Vec<f64>,
    /// Cell-centre diameters, m.
    d: Vec<f64>,
    /// Cell-centre cross-sections, m².
    area: Vec<f64>,
    /// Face cross-sections (n+1 values), m².
    area_face: Vec<f64>,
    /// A'/A at the cell centres, 1/m.
    area_ratio: Vec<f64>,
    /// Cell volumes, m³.
    vol: Vec<f64>,
    /// Reciprocals of the cell volumes (1/m³) and diameters (1/m), for the hot loops.
    inv_vol: Vec<f64>,
    inv_d: Vec<f64>,
    /// Extensive conserved quantities per cell: mass (kg), momentum (kg·m/s), absolute total energy (J),
    /// fuel mass (kg), burned mass (kg).
    mass: Vec<f64>,
    mom: Vec<f64>,
    energy: Vec<f64>,
    mass_fuel: Vec<f64>,
    mass_burned: Vec<f64>,
    /// Temperature per cell, K (warm start of the inversion).
    temp: Vec<f64>,
    scratch: Scratch,
    substeps: u64,
    /// Lateral sources of the next step (dense, one per cell) and whether any was requested.
    lateral: Vec<CellSource>,
    lateral_active: bool,
}

/// Boundary rule of one pipe end for [`Pipe::step_with`].
pub enum Boundary<'a> {
    /// A flux held over the whole step (all CFL sub-steps): the rate into the pipe.
    Fixed(FaceFlux),
    /// A flux re-evaluated at every CFL sub-step from the current end state, for a boundary whose
    /// face solve depends on the pipe end (valve faces). `held` is used when the pipe takes a single
    /// sub-step (the step then matches [`Boundary::Fixed`] bit for bit); otherwise `rule(end, tau, h)`
    /// is called at each sub-step with the end state at its start, the sub-step's mid-time as a
    /// fraction `tau` of the step, and its length `h`.
    PerSubstep {
        /// Flux used when there is a single sub-step.
        held: FaceFlux,
        /// Face solve at a sub-step.
        rule: &'a mut dyn FnMut(&EndState, f64, f64) -> FaceFlux,
    },
}

impl Boundary<'_> {
    fn flux(&mut self, pipe: &Pipe, end: End, n_sub: u64, tau: f64, h: f64) -> FaceFlux {
        match self {
            Boundary::Fixed(f) => *f,
            Boundary::PerSubstep { held, .. } if n_sub == 1 => *held,
            Boundary::PerSubstep { rule, .. } => rule(&pipe.end_state(end), tau, h),
        }
    }
}

impl Pipe {
    /// Builds a pipe at rest with uniform pressure `p` (Pa), temperature `t` (K) and composition `y`.
    pub fn new(spec: &PipeSpec, gas: &GasModel, p: f64, t: f64, y: Composition) -> Self {
        let length = spec.length;
        let n = ((length / spec.dx_target).ceil() as usize).max(1);
        let dx = length / n as f64;
        let dd = (spec.d_right - spec.d_left) / length;
        let diam = |x: f64| spec.d_left + dd * x;
        let x: Vec<f64> = (0..n).map(|i| (i as f64 + 0.5) * dx).collect();
        let d: Vec<f64> = x.iter().map(|&x| diam(x)).collect();
        let area: Vec<f64> = d.iter().map(|&d| 0.25 * PI * d * d).collect();
        let area_face: Vec<f64> = (0..=n)
            .map(|k| {
                let dk = diam(k as f64 * dx);
                0.25 * PI * dk * dk
            })
            .collect();
        let area_ratio: Vec<f64> = d.iter().map(|&d| 2.0 * dd / d).collect();
        let vol: Vec<f64> = area.iter().map(|a| a * dx).collect();
        let inv_vol: Vec<f64> = vol.iter().map(|v| 1.0 / v).collect();
        let inv_d: Vec<f64> = d.iter().map(|d| 1.0 / d).collect();
        let rho = p / (gas.r(&y) * t);
        let e_abs = gas.u(&y, t);
        let mass: Vec<f64> = vol.iter().map(|v| rho * v).collect();
        let energy: Vec<f64> = mass.iter().map(|m| m * e_abs).collect();
        let mass_fuel: Vec<f64> = mass.iter().map(|m| m * y[FUEL]).collect();
        let mass_burned: Vec<f64> = mass.iter().map(|m| m * y[BURNED]).collect();
        let walls = WallNodes::new(&spec.wall, &d, dx, !spec.external_wall);
        let scratch = Scratch {
            w: std::array::from_fn(|_| vec![0.0; n]),
            gam: vec![1.4; n],
            off: vec![0.0; n],
            lin: std::array::from_fn(|_| vec![0.0; n]),
            inv_cv: vec![1.0; n],
            inv_gm1: vec![2.5; n],
            cp: vec![1000.0; n],
            hl: std::array::from_fn(|_| vec![0.0; n]),
            fric: vec![0.0; n],
            h: vec![0.0; n],
            q: vec![0.0; n],
            sig: std::array::from_fn(|_| vec![0.0; n]),
            el: std::array::from_fn(|_| vec![1.0; n]),
            er: std::array::from_fn(|_| vec![1.0; n]),
            flux: std::array::from_fn(|_| vec![0.0; n + 1]),
        };
        let air_speed = match spec.wall.external {
            ExternalConvection::Forced { air_speed } => air_speed,
            ExternalConvection::Natural => 0.0,
        };
        let rl = gas.lump_r();
        Pipe {
            r_lin: [rl[0], rl[1] - rl[0], rl[2] - rl[0]],
            gas: gas.clone(),
            name: spec.name.clone(),
            length,
            dx,
            d_left: spec.d_left,
            d_right: spec.d_right,
            friction: spec.friction,
            heat: spec.heat,
            air_speed,
            walls,
            x,
            d,
            area,
            area_face,
            area_ratio,
            vol,
            inv_vol,
            inv_d,
            mass,
            mom: vec![0.0; n],
            energy,
            mass_fuel,
            mass_burned,
            temp: vec![t; n],
            scratch,
            substeps: 0,
            lateral: vec![CellSource::default(); n],
            lateral_active: false,
        }
    }

    /// Display name given in the spec.
    pub fn name(&self) -> &str {
        &self.name
    }

    /// Length, m.
    pub fn length(&self) -> f64 {
        self.length
    }

    /// Left and right inner diameters, m.
    pub fn diameters(&self) -> (f64, f64) {
        (self.d_left, self.d_right)
    }

    /// Number of cells.
    pub fn n_cells(&self) -> usize {
        self.mass.len()
    }

    /// Uniform cell size, m.
    pub fn dx(&self) -> f64 {
        self.dx
    }

    /// Composition, temperature and primitive state of cell `i` from the conserved variables.
    fn cell_values(&self, i: usize) -> (f64, f64, f64, f64, Composition) {
        let m = self.mass[i];
        let rho = m / self.vol[i];
        let u = self.mom[i] / m;
        let y = self.composition(i);
        let t = self.temp[i];
        (rho, u, rho * self.gas.r(&y) * t, t, y)
    }

    /// Mass fractions of cell `i` (air is the remainder), clamped to the physical range.
    fn composition(&self, i: usize) -> Composition {
        let m = self.mass[i];
        let yf = (self.mass_fuel[i] / m).clamp(0.0, 1.0);
        let yb = (self.mass_burned[i] / m).clamp(0.0, 1.0 - yf);
        [1.0 - yf - yb, yf, yb]
    }

    /// Thermodynamic state of the cell adjacent to a boundary, as seen by the face models.
    pub fn end_state(&self, end: End) -> EndState {
        let n = self.n_cells();
        let (i, area) = match end {
            End::Left => (0, self.area_face[0]),
            End::Right => (n - 1, self.area_face[n]),
        };
        let (rho, u, p, t, y) = self.cell_values(i);
        EndState {
            rho,
            u_in: end.normal() * u,
            p,
            t,
            y,
            r: self.gas.r(&y),
            gamma: self.gas.gamma(&y, t),
            h: self.gas.h(&y, t),
            area,
            dx: self.dx,
        }
    }

    /// Largest stable time step, `C·Δx / max(|u|+a)`, s.
    pub fn max_stable_dt(&self) -> f64 {
        let n = self.n_cells();
        let (mass, mom, mf, mb, temp) = (&self.mass[..n], &self.mom[..n], &self.mass_fuel[..n], &self.mass_burned[..n], &self.temp[..n]);
        let mut smax = 0.0_f64;
        for i in 0..n {
            let inv_m = 1.0 / mass[i];
            let yf = (mf[i] * inv_m).clamp(0.0, 1.0);
            let yb = (mb[i] * inv_m).clamp(0.0, 1.0 - yf);
            let y = [1.0 - yf - yb, yf, yb];
            let t = temp[i];
            let r = self.gas.r(&y);
            let cp = self.gas.cp(&y, t);
            // γ R T = c_p/c_v · p/ρ, with p/ρ = R T.
            let a2 = cp / (cp - r) * r * t;
            smax = smax.max((mom[i] * inv_m).abs() + a2.sqrt());
        }
        CFL * self.dx / smax
    }

    /// Advances the gas by `dt` (s). Boundary fluxes are the rates into the pipe at each end (see
    /// `flow::face`), held constant over the step. If `dt` exceeds the stable step, the step is split
    /// into equal sub-steps; the number of extra sub-steps is counted by [`Pipe::substeps`].
    pub fn step(&mut self, gas: &GasModel, dt: f64, left: &FaceFlux, right: &FaceFlux) {
        self.step_with(gas, dt, Boundary::Fixed(*left), Boundary::Fixed(*right));
    }

    /// [`Pipe::step`] with boundary rules that may be re-evaluated at every CFL sub-step (see
    /// [`Boundary`]).
    pub fn step_with(&mut self, gas: &GasModel, dt: f64, mut left: Boundary<'_>, mut right: Boundary<'_>) {
        let smax = time(Slot::PipePrimitives, || self.primitives(gas));
        time(Slot::PipeClosures, || self.closures());
        let n_sub = ((dt * smax) / (CFL * self.dx) - 1e-9).ceil().max(1.0) as u64;
        let h = dt / n_sub as f64;
        self.substeps += n_sub - 1;
        for s in 0..n_sub {
            if s > 0 {
                time(Slot::PipePrimitives, || self.primitives(gas));
                time(Slot::PipeClosures, || self.closures());
            }
            let tau = (s as f64 + 0.5) / n_sub as f64;
            let l = left.flux(self, End::Left, n_sub, tau, h);
            let r = right.flux(self, End::Right, n_sub, tau, h);
            time(Slot::PipeSlopes, || self.slopes());
            time(Slot::PipePredict, || self.predict(h));
            time(Slot::PipeFluxes, || self.fluxes(&l, &r));
            time(Slot::PipeUpdate, || self.update(gas, h));
        }
        if self.lateral_active {
            self.lateral.fill(CellSource::default());
            self.lateral_active = false;
        }
    }

    /// Dense per-cell lateral source buffer for the next [`Pipe::step`] (zeroed after each step).
    /// The sources are rates held constant over the step and applied in the cell update, not in the
    /// MUSCL-Hancock predictor **[S]** (first-order in the source). With no source requested the
    /// step costs the same as before.
    pub fn lateral_mut(&mut self) -> &mut [CellSource] {
        self.lateral_active = true;
        &mut self.lateral
    }

    /// Adds a lateral source to cell `i` for the next step.
    pub fn add_lateral(&mut self, i: usize, src: &CellSource) {
        self.lateral_active = true;
        self.lateral[i].add(src);
    }

    /// Overwrites cell `i` with pressure `p` (Pa), axial velocity `u` (m/s), temperature `t` (K) and
    /// composition `y` (initial conditions, test excitations). Not conservative by construction.
    pub fn set_cell_primitive(&mut self, i: usize, p: f64, u: f64, t: f64, y: Composition) {
        let rho = p / (self.gas.r(&y) * t);
        let v = self.vol[i];
        self.mass[i] = rho * v;
        self.mom[i] = rho * u * v;
        self.energy[i] = rho * (self.gas.u(&y, t) + 0.5 * u * u) * v;
        self.mass_fuel[i] = rho * v * y[FUEL];
        self.mass_burned[i] = rho * v * y[BURNED];
        self.temp[i] = t;
    }

    /// Conserved columns of the cells: gas mass, axial momentum, absolute total energy, fuel-lump mass,
    /// burned-lump mass, and the temperature (kg, kg·m/s, J, kg, kg, K).
    pub fn columns(&self) -> [&[f64]; 6] {
        let n = self.n_cells();
        [&self.mass[..n], &self.mom[..n], &self.energy[..n], &self.mass_fuel[..n], &self.mass_burned[..n], &self.temp[..n]]
    }

    /// Cell-centre cross-section of cell `i`, m².
    pub fn cell_area(&self, i: usize) -> f64 {
        self.area[i]
    }

    /// Mean diameter of the pipe, m.
    pub fn mean_diameter(&self) -> f64 {
        let (a, b) = self.diameters();
        0.5 * (a + b)
    }

    /// Burns `fuel` kg of the fuel lump of cell `i` with its stoichiometric air (complete combustion,
    /// architecture §4.3): the species change at constant mass, momentum and absolute energy, then the
    /// temperature is re-solved from the energy (full Newton). Conservative by construction.
    pub fn burn_cell(&mut self, i: usize, fuel: f64) {
        if fuel <= 0.0 {
            return;
        }
        let afr = self.gas.afr_st;
        self.mass_fuel[i] -= fuel;
        self.mass_burned[i] += fuel * (1.0 + afr);
        let m = self.mass[i];
        let y = crate::thermo::mixture::fractions(&[m - self.mass_fuel[i] - self.mass_burned[i], self.mass_fuel[i], self.mass_burned[i]]);
        let u = self.mom[i] / m;
        let e = self.energy[i] / m - 0.5 * u * u;
        self.temp[i] = self.gas.t_from_u(&y, e, self.temp[i]);
    }

    /// Full state of cell `i` (pressure, temperature, composition, γ, h…) for lateral coupling models.
    pub fn cell_state(&self, i: usize) -> CellState {
        let (rho, u, p, t, y) = self.cell_values(i);
        CellState {
            mass: self.mass[i],
            area: self.area[i],
            rho,
            u,
            p,
            t,
            y,
            r: self.gas.r(&y),
            gamma: self.gas.gamma(&y, t),
            h: self.gas.h(&y, t),
        }
    }

    /// Implicit wall step over `dt` (s), applying the gas heat accumulated since the last call to the
    /// wall nodes. No-op in external wall mode.
    pub fn step_walls(&mut self, dt: f64) {
        self.walls.step(dt, self.air_speed);
    }

    /// Sets the outside air speed for forced convection (m/s).
    pub fn set_external_air_speed(&mut self, v: f64) {
        self.air_speed = v;
    }

    /// Sets the thermal capacity scale factor k (capacities divided by k); k ≥ 1 accelerates warm-up
    /// non-physically **[S]**; large k makes the walls effectively isothermal.
    pub fn set_capacity_scale(&mut self, k: f64) {
        assert!(k > 0.0, "capacity scale must be > 0");
        self.walls.scale = k;
    }

    /// Sets the wall temperature uniformly over the pipe (external wall mode), K.
    pub fn set_wall_temperature(&mut self, t: f64) {
        self.walls.set_uniform(t);
    }

    /// Returns the gas→wall energy accumulated since the last call and resets it (external wall
    /// mode), J, positive when the gas gives heat to the walls. In normal wall mode the pipe keeps the
    /// energy for its own wall nodes and this returns 0.
    pub fn take_wall_heat(&mut self) -> f64 {
        if self.walls.integrated {
            return 0.0;
        }
        let q = self.walls.pending_total();
        self.walls.pending.fill(0.0);
        q
    }

    /// Gas-side heat transfer coefficient of cell `i` at the last step, W/(m²·K).
    pub fn wall_h(&self, i: usize) -> f64 {
        self.scratch.h[i]
    }

    /// Total gas mass, kg.
    pub fn mass(&self) -> f64 {
        self.mass.iter().sum()
    }

    /// Gas mass of the lumps [AIR, FUEL, BURNED], kg (air is the remainder, so the sum is [`Pipe::mass`]).
    pub fn species_mass(&self) -> Composition {
        let mf: f64 = self.mass_fuel.iter().sum();
        let mb: f64 = self.mass_burned.iter().sum();
        [self.mass() - mf - mb, mf, mb]
    }

    /// Total absolute gas energy (kinetic included), J.
    pub fn energy(&self) -> f64 {
        self.energy.iter().sum()
    }

    /// Energy stored in the wall nodes relative to 0 K, J.
    pub fn wall_energy(&self) -> f64 {
        self.walls.energy()
    }

    /// Cumulative heat flow from the walls to the ambient, J (normal wall mode).
    pub fn heat_to_ambient(&self) -> f64 {
        self.walls.to_ambient
    }

    /// Gas→wall energy not yet applied to the wall nodes, J (normal wall mode).
    pub fn pending_wall_heat(&self) -> f64 {
        self.walls.pending_total()
    }

    /// Temperatures of the wall nodes, K.
    pub fn wall_temperatures(&self) -> &[f64] {
        &self.walls.temp
    }

    /// Capacity-weighted mean wall temperature, K.
    pub fn mean_wall_temperature(&self) -> f64 {
        self.walls.mean_temp()
    }

    /// Number of extra sub-steps taken because a step exceeded the CFL limit.
    pub fn substeps(&self) -> u64 {
        self.substeps
    }

    /// Read-only view of cell `i`.
    pub fn cell(&self, i: usize) -> CellView {
        let (rho, u, p, t, y) = self.cell_values(i);
        CellView { x: self.x[i], area: self.area[i], rho, u, p, t, y }
    }

    /// Computes the primitive variables, frozen EOS, friction and heat coefficients of all cells from
    /// the current state. Returns `max(|u| + a)` over the cells, m/s.
    ///
    /// The mixture `c_p` and `h` are evaluated once per cell (γ, `c_v`, `u` and the energy offset follow
    /// from them), and the transport properties only when a friction or heat model needs them.
    fn primitives(&mut self, gas: &GasModel) -> f64 {
        let n = self.n_cells();
        let mut smax = 0.0_f64;
        {
            let s = &mut self.scratch;
            let [w0, w1, w2, w3, w4] = &mut s.w;
            let (w0, w1, w2, w3, w4) = (&mut w0[..n], &mut w1[..n], &mut w2[..n], &mut w3[..n], &mut w4[..n]);
            let (gam_s, off_s, icv_s, igm_s, cp_s) =
                (&mut s.gam[..n], &mut s.off[..n], &mut s.inv_cv[..n], &mut s.inv_gm1[..n], &mut s.cp[..n]);
            let [ha_s, hb_s, hf_s] = &mut s.hl;
            let (ha_s, hb_s, hf_s) = (&mut ha_s[..n], &mut hb_s[..n], &mut hf_s[..n]);
            let [la, lf, lb, ca, cf, cb] = &mut s.lin;
            let (la, lf, lb, ca, cf, cb) = (&mut la[..n], &mut lf[..n], &mut lb[..n], &mut ca[..n], &mut cf[..n], &mut cb[..n]);
            let rl = gas.lump_r();
            let (mass, mom, mf, mb) = (&self.mass[..n], &self.mom[..n], &self.mass_fuel[..n], &self.mass_burned[..n]);
            let (inv_vol, temp) = (&self.inv_vol[..n], &self.temp[..n]);
            // Four cells at a time when their temperatures share a polynomial range (operation for
            // operation the scalar body below); the other cells take the scalar path.
            let mut scalar_from = quads(n);
            let mut smax4 = wide::f64x4::splat(0.0);
            let mut mixed: [usize; 64] = [0; 64];
            let mut n_mixed = 0usize;
            for i in (0..scalar_from).step_by(4) {
                use simd::{load, store};
                use wide::{f64x4, CmpGt, CmpLt};
                let k = f64x4::splat;
                let t = load(temp, i);
                let Some(([cpa, cpb], [ha, hb])) = gas.lump_cp_h_x4(t) else {
                    if n_mixed < mixed.len() {
                        mixed[n_mixed] = i;
                        n_mixed += 1;
                    } else {
                        scalar_from = scalar_from.min(i);
                    }
                    continue;
                };
                let m = load(mass, i);
                let inv_m = k(1.0) / m;
                let rho = m * load(inv_vol, i);
                let u = load(mom, i) * inv_m;
                let clamp = |x: f64x4, lo: f64x4, hi: f64x4| {
                    let a = x.cmp_lt(lo).blend(lo, x);
                    a.cmp_gt(hi).blend(hi, a)
                };
                let yf = clamp(load(mf, i) * inv_m, k(0.0), k(1.0));
                let yb = clamp(load(mb, i) * inv_m, k(0.0), k(1.0) - yf);
                let y0 = k(1.0) - yf - yb;
                let r = y0 * k(rl[0]) + yf * k(rl[1]) + yb * k(rl[2]);
                let (cpf, hf) = gas.fuel_cp_h_x4(t);
                let cp = y0 * cpa + yb * cpb + yf * cpf;
                let h_abs = y0 * ha + yb * hb + yf * hf;
                store(hf_s, i, hf);
                let a_air = ha - cpa * t;
                store(la, i, a_air);
                store(lb, i, hb - cpb * t - a_air);
                let ca4 = cpa - k(rl[0]);
                store(ca, i, ca4);
                store(cb, i, (cpb - k(rl[2])) - ca4);
                store(lf, i, hf - cpf * t - a_air);
                store(cf, i, (cpf - k(rl[1])) - ca4);
                store(ha_s, i, ha);
                store(hb_s, i, hb);
                let cv = cp - r;
                let d = k(1.0) / (cv * r);
                let inv_cv = r * d;
                let gam = k(1.0) + r * inv_cv;
                let rt = r * t;
                store(w0, i, rho);
                store(w1, i, u);
                store(w2, i, rho * rt);
                store(w3, i, yf);
                store(w4, i, yb);
                store(gam_s, i, gam);
                store(off_s, i, h_abs - rt - cv * t);
                store(icv_s, i, inv_cv);
                store(igm_s, i, cv * (cv * d));
                store(cp_s, i, cp);
                smax4 = smax4.max(u.abs() + (gam * rt).sqrt());
            }
            for v in smax4.to_array() {
                smax = smax.max(v);
            }
            let scalar_cells = mixed[..n_mixed].iter().flat_map(|&q| q..q + 4).chain(scalar_from..n);
            for i in scalar_cells {
                let m = mass[i];
                let inv_m = 1.0 / m;
                let rho = m * inv_vol[i];
                let u = mom[i] * inv_m;
                let yf = (mf[i] * inv_m).clamp(0.0, 1.0);
                let yb = (mb[i] * inv_m).clamp(0.0, 1.0 - yf);
                let y = [1.0 - yf - yb, yf, yb];
                let t = temp[i];
                let r = gas.r(&y);
                let ([cpa, cpb], [ha, hb]) = gas.lump_cp_h(t);
                // The fuel lump is always evaluated and weighted by Y_F (no branch: the loop
                // vectorises). With Y_F = 0 the products vanish exactly and the fuel EOS terms are
                // only ever multiplied by a zero fraction, so the results are those of the former
                // branch, bit for bit.
                let (cpf, hf) = (gas.fuel_cp(t), gas.fuel_h(t));
                let cp = y[0] * cpa + y[2] * cpb + yf * cpf;
                let h_abs = y[0] * ha + y[2] * hb + yf * hf;
                hf_s[i] = hf;
                let a_air = ha - cpa * t;
                la[i] = a_air;
                lb[i] = hb - cpb * t - a_air;
                ca[i] = cpa - rl[0];
                cb[i] = (cpb - rl[2]) - ca[i];
                lf[i] = hf - cpf * t - a_air;
                cf[i] = (cpf - rl[1]) - ca[i];
                ha_s[i] = ha;
                hb_s[i] = hb;
                let cv = cp - r;
                // One division for 1/c_v and 1/(γ−1) = c_v/R: d = 1/(c_v R).
                let d = 1.0 / (cv * r);
                let inv_cv = r * d;
                let gam = 1.0 + r * inv_cv; // γ − 1 = R / c_v
                let rt = r * t;
                w0[i] = rho;
                w1[i] = u;
                w2[i] = rho * rt;
                w3[i] = yf;
                w4[i] = yb;
                gam_s[i] = gam;
                off_s[i] = h_abs - rt - cv * t;
                icv_s[i] = inv_cv;
                igm_s[i] = cv * (cv * d); // 1/(γ − 1) = c_v / R
                cp_s[i] = cp;
                // p/ρ = R·T, so the sound speed needs no division.
                smax = smax.max(u.abs() + (gam * rt).sqrt());
            }
        }
        smax
    }

    /// Wall friction factor, gas-side heat transfer coefficient and wall heat source of every cell
    /// (architecture §7.1, §6.4) from the primitive columns of [`Pipe::primitives`].
    fn closures(&mut self) {
        let n = self.n_cells();
        let need_heat = !matches!(self.heat, WallHeatModel::Adiabatic);
        let colburn = matches!(self.heat, WallHeatModel::Colburn);
        let caton = matches!(self.heat, WallHeatModel::CatonHeywood);
        let need_friction = !matches!(self.friction, FrictionModel::Inviscid);
        let need_transport = need_friction || colburn || caton;
        let s = &mut self.scratch;
        let (fric, hh, q) = (&mut s.fric[..n], &mut s.h[..n], &mut s.q[..n]);
        let (rho_s, u_s) = (&s.w[0][..n], &s.w[1][..n]);
        let (temp, inv_d, dia) = (&self.temp[..n], &self.inv_d[..n], &self.d[..n]);
        let cell_node = &self.walls.cell_node[..n];
        let wall_t = &self.walls.temp;
        if !need_transport {
            let h_const = match self.heat {
                WallHeatModel::Constant { h } => h,
                _ => 0.0,
            };
            for i in 0..n {
                fric[i] = 0.0;
                hh[i] = h_const;
                q[i] = if need_heat { h_const * (wall_t[cell_node[i]] - temp[i]) * 4.0 * inv_d[i] } else { 0.0 };
            }
            return;
        }
        let friction = self.friction;
        let heat = self.heat;
        for i in 0..n {
            let (rho, u, t, d) = (rho_s[i], u_s[i], temp[i], dia[i]);
            let cp = s.cp[i];
            let speed = u.abs();
            let (num, den) = closure::reynolds_parts(rho * speed * d, t);
            let f = match friction {
                FrictionModel::Inviscid => 0.0,
                FrictionModel::Blasius => closure::blasius_parts(num, den),
                FrictionModel::Haaland { .. } => fanning_friction(&friction, num / den, d),
            };
            fric[i] = f;
            let tw = wall_t[cell_node[i]];
            hh[i] = match heat {
                WallHeatModel::Colburn => {
                    // The Colburn analogy needs a friction factor even when the pipe is inviscid.
                    let f_heat = if matches!(friction, FrictionModel::Inviscid) { closure::blasius_parts(num, den) } else { f };
                    closure::colburn_h(rho, speed, cp, closure::prandtl(cp, t), f_heat)
                }
                WallHeatModel::CatonHeywood => {
                    let pr = closure::prandtl(cp, t);
                    let g = GasSide { rho, speed, d, re: num / den, cp, pr, k: closure::conductivity(t), f, t_gas: t };
                    gas_side_h(&heat, &g, tw)
                }
                WallHeatModel::Constant { h } => h,
                WallHeatModel::Adiabatic => 0.0,
            };
            q[i] = if need_heat { hh[i] * (tw - t) * 4.0 * inv_d[i] } else { 0.0 };
        }
    }

    /// Van Leer limited slopes of the primitive columns (zero in the end cells).
    fn slopes(&mut self) {
        let n = self.n_cells();
        let s = &mut self.scratch;
        let [g0, g1, g2, g3, g4] = &mut s.sig;
        slopes_kernel(&s.w, [&mut g0[..n], &mut g1[..n], &mut g2[..n], &mut g3[..n], &mut g4[..n]]);
    }

    /// MUSCL-Hancock half-step predictor: edge states of every cell advanced by `dt/2` with the
    /// physical fluxes of the cell's own edge states and the cell sources (friction, pressure
    /// and area-taper terms, density form).
    fn predict(&mut self, dt: f64) {
        let n = self.n_cells();
        let hdt = 0.5 * dt;
        let fac = 0.5 * dt / self.dx;
        let s = &mut self.scratch;
        let [l0, l1, l2, l3, l4, l5] = &mut s.el;
        let [r0, r1, r2, r3, r4, r5] = &mut s.er;
        let inp = PredictIn {
            w: &s.w,
            sig: &s.sig,
            gam: &s.gam,
            off: &s.off,
            inv_gm1: &s.inv_gm1,
            lin: &s.lin,
            r_lin: self.r_lin,
            fric: &s.fric,
            area_ratio: &self.area_ratio,
            inv_d: &self.inv_d,
        };
        predict_kernel(
            &inp,
            fac,
            hdt,
            [&mut l0[..n], &mut l1[..n], &mut l2[..n], &mut l3[..n], &mut l4[..n], &mut l5[..n]],
            [&mut r0[..n], &mut r1[..n], &mut r2[..n], &mut r3[..n], &mut r4[..n], &mut r5[..n]],
        );
    }

    /// Face rates in +x direction: HLLC between predicted edge states inside the pipe, given
    /// boundary rates at the ends (left: as given; right: inward normal is −x, so all signs flip).
    fn fluxes(&mut self, left: &FaceFlux, right: &FaceFlux) {
        let n = self.n_cells();
        let s = &mut self.scratch;
        if n > 1 {
            let [f0, f1, f2, f3, f4] = &mut s.flux;
            hllc_faces(
                &s.er,
                &s.el,
                &s.lin,
                self.r_lin,
                &self.area_face,
                [&mut f0[1..n], &mut f1[1..n], &mut f2[1..n], &mut f3[1..n], &mut f4[1..n]],
            );
        }
        let lb = boundary_rates(left, End::Left.normal());
        let rb = boundary_rates(right, End::Right.normal());
        for v in 0..5 {
            s.flux[v][0] = lb[v];
            s.flux[v][n] = rb[v];
        }
    }

    /// Conservative update of the cells over `dt` (fluxes, pressure and friction sources, wall heat),
    /// then the warm-started temperature inversion.
    fn update(&mut self, gas: &GasModel, dt: f64) {
        let n = self.n_cells();
        let s = &self.scratch;
        let (w0, w1, w2) = (&s.w[0][..n], &s.w[1][..n], &s.w[2][..n]);
        let (fric, qs, icv) = (&s.fric[..n], &s.q[..n], &s.inv_cv[..n]);
        let (hla, hlb, hlf) = (&s.hl[0][..n], &s.hl[1][..n], &s.hl[2][..n]);
        let [f0, f1, f2, f3, f4] = &s.flux;
        let (f0, f1, f2, f3, f4) = (&f0[..=n], &f1[..=n], &f2[..=n], &f3[..=n], &f4[..=n]);
        let (vol, inv_d, area_face) = (&self.vol[..n], &self.inv_d[..n], &self.area_face[..=n]);
        let (mass, mom, energy) = (&mut self.mass[..n], &mut self.mom[..n], &mut self.energy[..n]);
        let (mass_fuel, mass_burned, temp) = (&mut self.mass_fuel[..n], &mut self.mass_burned[..n], &mut self.temp[..n]);
        let cell_node = &self.walls.cell_node[..n];
        let pending = &mut self.walls.pending;
        let (lateral, lateral_active) = (&self.lateral[..], self.lateral_active);
        // Four cells at a time (no lateral sources: those steps take the scalar path), operation for
        // operation the scalar body below. The wall heat is booked afterwards in cell order, as the
        // scalar loop does, and a lane that needs the full Newton iteration is redone with it.
        let quads = if lateral_active { 0 } else { quads(n) };
        for i in (0..quads).step_by(4) {
            use simd::{load, store};
            use wide::{f64x4, CmpGt, CmpLt};
            let k = f64x4::splat;
            let ld = |c: &[f64]| load(c, i);
            let (rho, u, p) = (ld(w0), ld(w1), ld(w2));
            let v = ld(vol);
            let fric_force = k(2.0) * ld(fric) * ld(inv_d) * rho * u * u.abs() * v;
            let q_w = ld(qs) * v;
            let ld1 = |c: &[f64]| load(c, i + 1);
            let dt4 = k(dt);
            let dm = dt4 * (ld(f0) - ld1(f0));
            let dmom = dt4 * (ld(f1) - ld1(f1) + p * (ld1(area_face) - ld(area_face)) - fric_force);
            let de = dt4 * (ld(f2) - ld1(f2) + q_w);
            let dmf = dt4 * (ld(f3) - ld1(f3));
            let dmb = dt4 * (ld(f4) - ld1(f4));
            let m = ld(mass) + dm;
            let mo = ld(mom) + dmom;
            let en = ld(energy) + de;
            let mfu = ld(mass_fuel) + dmf;
            let mbu = ld(mass_burned) + dmb;
            store(mass, i, m);
            store(mom, i, mo);
            store(energy, i, en);
            store(mass_fuel, i, mfu);
            store(mass_burned, i, mbu);
            let inv_m = k(1.0) / m;
            let uu = mo * inv_m;
            let clamp = |x: f64x4, lo: f64x4, hi: f64x4| {
                let a = x.cmp_lt(lo).blend(lo, x);
                a.cmp_gt(hi).blend(hi, a)
            };
            let yf = clamp(mfu * inv_m, k(0.0), k(1.0));
            let yb = clamp(mbu * inv_m, k(0.0), k(1.0) - yf);
            let y0 = k(1.0) - yf - yb;
            let e = en * inv_m - k(0.5) * uu * uu;
            let t = ld(temp);
            let rl = gas.lump_r();
            let r = y0 * k(rl[0]) + yf * k(rl[1]) + yb * k(rl[2]);
            // Y_F = 0 adds an exact zero: the scalar branch, without the branch.
            let h_abs = y0 * ld(hla) + yb * ld(hlb) + yf * ld(hlf);
            let du = h_abs - r * t - e;
            let t1 = t - du * ld(icv);
            let t1c = t1.cmp_gt(k(20.0)).blend(t1, k(20.0));
            store(temp, i, t1c);
            let big = (t1 - t).abs().cmp_gt(k(5.0)).move_mask();
            if big != 0 {
                let (t1a, ya, ea) = (t1.to_array(), [y0.to_array(), yf.to_array(), yb.to_array()], e.to_array());
                for lane in 0..4 {
                    if big & (1 << lane) != 0 {
                        let y = [ya[0][lane], ya[1][lane], ya[2][lane]];
                        let mut t1 = t1a[lane];
                        for _ in 0..8 {
                            let tt = t1.max(20.0);
                            let f = gas.u(&y, tt) - ea[lane];
                            let step = f / gas.cv(&y, tt);
                            t1 = tt - step;
                            if step.abs() < 1e-9 * tt {
                                break;
                            }
                        }
                        temp[i + lane] = t1.max(20.0);
                    }
                }
            }
        }
        for i in 0..quads {
            // Exact transfer: the energy the gas loses is the energy the wall gains (cell order).
            let q_w = qs[i] * vol[i];
            if q_w != 0.0 {
                pending[cell_node[i]] -= dt * q_w;
            }
        }
        for i in quads..n {
            let (rho, u, p) = (w0[i], w1[i], w2[i]);
            let v = vol[i];
            let fric_force = 2.0 * fric[i] * inv_d[i] * rho * u * u.abs() * v;
            let q_w = qs[i] * v; // W, into the gas
            let mut dm = dt * (f0[i] - f0[i + 1]);
            let mut dmom = dt * (f1[i] - f1[i + 1] + p * (area_face[i + 1] - area_face[i]) - fric_force);
            let mut de = dt * (f2[i] - f2[i + 1] + q_w);
            let mut dmf = dt * (f3[i] - f3[i + 1]);
            let mut dmb = dt * (f4[i] - f4[i + 1]);
            if lateral_active {
                let l = &lateral[i];
                dm += dt * l.mass;
                dmom += dt * l.momentum;
                de += dt * l.energy;
                dmf += dt * l.fuel;
                dmb += dt * l.burned;
            }
            mass[i] += dm;
            mom[i] += dmom;
            energy[i] += de;
            mass_fuel[i] += dmf;
            mass_burned[i] += dmb;
            // Exact transfer: the energy the gas loses is the energy the wall gains.
            if q_w != 0.0 {
                pending[cell_node[i]] -= dt * q_w;
            }

            let m = mass[i];
            let inv_m = 1.0 / m;
            let u = mom[i] * inv_m;
            let yf = (mass_fuel[i] * inv_m).clamp(0.0, 1.0);
            let yb = (mass_burned[i] * inv_m).clamp(0.0, 1.0 - yf);
            let y = [1.0 - yf - yb, yf, yb];
            let e = energy[i] * inv_m - 0.5 * u * u;
            let t = temp[i];
            // One Newton step on u(T) = e, with u = h − R·T. The slope c_v is the one of the cell at the
            // start of the step (before the composition changed by this update): it only sets the
            // convergence of the single warm-started step, not the fixed point.
            let r = gas.r(&y);
            // Mixture enthalpy from the lump enthalpies evaluated at this temperature by `primitives`.
            let mut h_abs = y[0] * hla[i] + y[2] * hlb[i];
            if yf != 0.0 {
                h_abs += yf * hlf[i];
            }
            let du = h_abs - r * t - e;
            let mut t1 = t - du * icv[i];
            // Large change (a cold charge sweeping through a hot cell, combustion): the single
            // warm-started step is no longer accurate; iterate a full Newton on the new composition.
            if (t1 - t).abs() > 5.0 {
                for _ in 0..8 {
                    let tt = t1.max(20.0);
                    let f = gas.u(&y, tt) - e;
                    let step = f / gas.cv(&y, tt);
                    t1 = tt - step;
                    if step.abs() < 1e-9 * tt {
                        break;
                    }
                }
            }
            temp[i] = t1.max(20.0);
        }
    }
}

/// Read-only inputs of [`predict_kernel`].
struct PredictIn<'a> {
    w: &'a [Vec<f64>; 5],
    sig: &'a [Vec<f64>; 5],
    #[allow(dead_code)]
    gam: &'a [f64],
    off: &'a [f64],
    inv_gm1: &'a [f64],
    lin: &'a [Vec<f64>; 6],
    r_lin: [f64; 3],
    fric: &'a [f64],
    area_ratio: &'a [f64],
    inv_d: &'a [f64],
}

/// Van Leer slopes of the five columns `w` into `sig`. A free function with `&mut` parameters so that the
/// compiler knows the outputs do not alias the inputs (no run-time alias checks, the loops vectorise).
#[inline(never)]
fn slopes_kernel(w: &[Vec<f64>; 5], sig: [&mut [f64]; 5]) {
    for (w, sig) in w.iter().zip(sig) {
        slopes_column(w, sig);
    }
}

/// Van Leer slopes of one column. The input and the output are separate slice parameters, which
/// the compiler knows do not overlap (`noalias`): the loop vectorises.
#[inline(never)]
fn slopes_column(w: &[f64], sig: &mut [f64]) {
    let n = sig.len();
    if n == 0 {
        return;
    }
    sig[0] = 0.0;
    sig[n - 1] = 0.0;
    if n < 3 || w.len() < n {
        return;
    }
    let m = n - 2;
    let (wm, wc, wp) = (&w[..m], &w[1..=m], &w[2..=m + 1]);
    for (((o, &a), &b), &c) in sig[1..=m].iter_mut().zip(wm).zip(wc).zip(wp) {
        *o = van_leer(a, b, c);
    }
}

/// Predictor of every cell (see [`Pipe::predict`]); branch-free body, outputs as `&mut` parameters.
#[inline(never)]
#[allow(clippy::many_single_char_names)]
fn predict_kernel(inp: &PredictIn, fac: f64, hdt: f64, el: [&mut [f64]; 6], er: [&mut [f64]; 6]) {
    let n = el[0].len();
    let [b0, b1, b2, b3, b4] = inp.w;
    let [g0, g1, g2, g3, g4] = inp.sig;
    let (b0, b1, b2, b3, b4) = (&b0[..n], &b1[..n], &b2[..n], &b3[..n], &b4[..n]);
    let (g0, g1, g2, g3, g4) = (&g0[..n], &g1[..n], &g2[..n], &g3[..n], &g4[..n]);
    let (off, igm, fric) = (&inp.off[..n], &inp.inv_gm1[..n], &inp.fric[..n]);
    let [la, lf, lb, ca, cf, cb] = inp.lin;
    let (la, lf, lb, ca, cf, cb) = (&la[..n], &lf[..n], &lb[..n], &ca[..n], &cf[..n], &cb[..n]);
    let rl = inp.r_lin;
    let (area_ratio, inv_d) = (&inp.area_ratio[..n], &inp.inv_d[..n]);
    let [l0, l1, l2, l3, l4, l5] = el;
    let [r0, r1, r2, r3, r4, r5] = er;
    // Every slice re-cut to exactly `n`: the compiler then drops the bounds checks and vectorises.
    let (l0, l1, l2, l3, l4, l5) = (&mut l0[..n], &mut l1[..n], &mut l2[..n], &mut l3[..n], &mut l4[..n], &mut l5[..n]);
    let (r0, r1, r2, r3, r4, r5) = (&mut r0[..n], &mut r1[..n], &mut r2[..n], &mut r3[..n], &mut r4[..n], &mut r5[..n]);
    // Four cells at a time (operation for operation the scalar body below), then the remainder.
    let quads = quads(n);
    for i in (0..quads).step_by(4) {
        use simd::{cons_flux_x4, load, store, to_prim_x4, EosX4};
        use wide::f64x4;
        let ld = |c: &[f64]| load(c, i);
        let base = [ld(b0), ld(b1), ld(b2), ld(b3), ld(b4)];
        let slope = [ld(g0), ld(g1), ld(g2), ld(g3), ld(g4)];
        let a = ld(off);
        let inv_gm1 = ld(igm);
        let eos = EosX4 { a: ld(la), da_f: ld(lf), da_b: ld(lb), cv: ld(ca), dcv_f: ld(cf), dcv_b: ld(cb), r: rl };
        let (mh, ph) = (f64x4::splat(-0.5), f64x4::splat(0.5));
        let vl: [f64x4; 5] = std::array::from_fn(|k| base[k] + mh * slope[k]);
        let vr: [f64x4; 5] = std::array::from_fn(|k| base[k] + ph * slope[k]);
        let (al, il, _) = eos.at(vl[3], vl[4]);
        let (ar, ir, _) = eos.at(vr[3], vr[4]);
        let (mut cl, fl) = cons_flux_x4(&vl, al, il);
        let (mut cr, fr) = cons_flux_x4(&vr, ar, ir);
        let (rho, u, p, yf, yb) = (base[0], base[1], base[2], base[3], base[4]);
        let frc = f64x4::splat(2.0) * ld(fric) * ld(inv_d) * rho * u * u.abs();
        let etot = rho * (a + ph * u * u) + p * inv_gm1;
        let arat = ld(area_ratio);
        let ru = rho * u * arat;
        let src = [-ru, -ru * u - frc, -u * (etot + p) * arat, -ru * yf, -ru * yb];
        let (fac4, hdt4) = (f64x4::splat(fac), f64x4::splat(hdt));
        for k in 0..5 {
            let du = fac4 * (fl[k] - fr[k]) + hdt4 * src[k];
            cl[k] += du;
            cr[k] += du;
        }
        let e = to_prim_x4(&cl, &vl, &eos);
        let f = to_prim_x4(&cr, &vr, &eos);
        for (col, v) in [&mut *l0, &mut *l1, &mut *l2, &mut *l3, &mut *l4, &mut *l5].into_iter().zip(e) {
            store(col, i, v);
        }
        for (col, v) in [&mut *r0, &mut *r1, &mut *r2, &mut *r3, &mut *r4, &mut *r5].into_iter().zip(f) {
            store(col, i, v);
        }
    }
    for i in quads..n {
        let base = [b0[i], b1[i], b2[i], b3[i], b4[i]];
        let slope = [g0[i], g1[i], g2[i], g3[i], g4[i]];
        let a = off[i];
        let inv_gm1 = igm[i];
        let eos = LinEos { a: la[i], da_f: lf[i], da_b: lb[i], cv: ca[i], dcv_f: cf[i], dcv_b: cb[i], r: rl };
        let vl: [f64; 5] = std::array::from_fn(|k| base[k] + -0.5 * slope[k]);
        let vr: [f64; 5] = std::array::from_fn(|k| base[k] + 0.5 * slope[k]);
        let (al, il, _) = eos.at(vl[3], vl[4]);
        let (ar, ir, _) = eos.at(vr[3], vr[4]);
        let (mut cl, fl) = cons_flux(&vl, al, il);
        let (mut cr, fr) = cons_flux(&vr, ar, ir);
        let (rho, u, p, yf, yb) = (base[0], base[1], base[2], base[3], base[4]);
        let frc = 2.0 * fric[i] * inv_d[i] * rho * u * u.abs();
        let etot = rho * (a + 0.5 * u * u) + p * inv_gm1;
        let ar = area_ratio[i];
        let ru = rho * u * ar;
        let src = [-ru, -ru * u - frc, -u * (etot + p) * ar, -ru * yf, -ru * yb];
        for k in 0..5 {
            let du = fac * (fl[k] - fr[k]) + hdt * src[k];
            cl[k] += du;
            cr[k] += du;
        }
        let e = to_prim(&cl, &vl, &eos);
        let f = to_prim(&cr, &vr, &eos);
        (l0[i], l1[i], l2[i], l3[i], l4[i], l5[i]) = (e[0], e[1], e[2], e[3], e[4], e[5]);
        (r0[i], r1[i], r2[i], r3[i], r4[i], r5[i]) = (f[0], f[1], f[2], f[3], f[4], f[5]);
    }
}

/// HLLC rates (times the face area) at the interior faces `1..n`: face `j + 1` joins the right edge state of
/// cell `j` (`er`) and the left edge state of cell `j + 1` (`el`).
#[inline(never)]
fn hllc_faces(er: &[Vec<f64>; 6], el: &[Vec<f64>; 6], lin: &[Vec<f64>; 6], r_lin: [f64; 3], area_face: &[f64], out: [&mut [f64]; 5]) {
    let m = out[0].len();
    let [a0, a1, a2, a3, a4, a5] = er;
    let [c0, c1, c2, c3, c4, c5] = el;
    let [la, lf, lb, ca, cf, cb] = lin;
    let [f0, f1, f2, f3, f4] = out;
    // Left edge states belong to cells 0..m, right edge states to cells 1..=m.
    hllc_loop(
        [&a0[..m], &a1[..m], &a2[..m], &a3[..m], &a4[..m], &a5[..m]].into(),
        [&c0[1..=m], &c1[1..=m], &c2[1..=m], &c3[1..=m], &c4[1..=m], &c5[1..=m]].into(),
        [&la[..m], &lf[..m], &lb[..m], &ca[..m], &cf[..m], &cb[..m]].into(),
        [&la[1..=m], &lf[1..=m], &lb[1..=m], &ca[1..=m], &cf[1..=m], &cb[1..=m]].into(),
        r_lin,
        &area_face[1..=m],
        f0,
        f1,
        f2,
        f3,
        f4,
    );
}

/// Six read-only columns of equal length.
struct Cols6<'a>([&'a [f64]; 6]);

impl<'a> From<[&'a [f64]; 6]> for Cols6<'a> {
    fn from(c: [&'a [f64]; 6]) -> Self {
        Cols6(c)
    }
}

/// Face loop of [`hllc_faces`]. Every output is its own `&mut` parameter, which the compiler knows
/// overlaps nothing else (`noalias`), so the branch-free body vectorises.
#[inline(never)]
#[allow(clippy::too_many_arguments)]
fn hllc_loop(l: Cols6, r: Cols6, el: Cols6, er: Cols6, r_lin: [f64; 3], af: &[f64], f0: &mut [f64], f1: &mut [f64], f2: &mut [f64], f3: &mut [f64], f4: &mut [f64]) {
    let m = af.len();
    let [a0, a1, a2, a3, a4, a5] = l.0.map(|c| &c[..m]);
    let [c0, c1, c2, c3, c4, c5] = r.0.map(|c| &c[..m]);
    let [la0, lf0, lb0, ca0, cf0, cb0] = el.0.map(|c| &c[..m]);
    let [la1, lf1, lb1, ca1, cf1, cb1] = er.0.map(|c| &c[..m]);
    let (f0, f1, f2, f3, f4) = (&mut f0[..m], &mut f1[..m], &mut f2[..m], &mut f3[..m], &mut f4[..m]);
    // Four faces at a time, then the remainder with the scalar code (identical results).
    let quads = quads(m);
    for j in (0..quads).step_by(4) {
        use simd::{lin_eos_at, load, store, PrimX4};
        let ld = |c: &[f64]| load(c, j);
        let (ol, il, gl) = lin_eos_at(ld(la0), ld(lf0), ld(lb0), ld(ca0), ld(cf0), ld(cb0), r_lin, ld(a3), ld(a4));
        let (or, ir, gr) = lin_eos_at(ld(la1), ld(lf1), ld(lb1), ld(ca1), ld(cf1), ld(cb1), r_lin, ld(c3), ld(c4));
        let one = wide::f64x4::splat(1.0);
        let l = PrimX4 { rho: ld(a0), u: ld(a1), p: ld(a2), yf: ld(a3), yb: ld(a4), gamma: one + gl, a: ol, inv_rho: ld(a5), inv_gm1: il };
        let r = PrimX4 { rho: ld(c0), u: ld(c1), p: ld(c2), yf: ld(c3), yb: ld(c4), gamma: one + gr, a: or, inv_rho: ld(c5), inv_gm1: ir };
        let f = simd::hllc_x4(&l, &r);
        let a = ld(af);
        store(f0, j, f[0] * a);
        store(f1, j, f[1] * a);
        store(f2, j, f[2] * a);
        store(f3, j, f[3] * a);
        store(f4, j, f[4] * a);
    }
    for j in quads..m {
        // Each edge state with the lump-linear EOS of its own cell and its own composition.
        let el = LinEos { a: la0[j], da_f: lf0[j], da_b: lb0[j], cv: ca0[j], dcv_f: cf0[j], dcv_b: cb0[j], r: r_lin };
        let er = LinEos { a: la1[j], da_f: lf1[j], da_b: lb1[j], cv: ca1[j], dcv_f: cf1[j], dcv_b: cb1[j], r: r_lin };
        let (ol, il, gl) = el.at(a3[j], a4[j]);
        let (or, ir, gr) = er.at(c3[j], c4[j]);
        let l = Prim { rho: a0[j], u: a1[j], p: a2[j], yf: a3[j], yb: a4[j], gamma: 1.0 + gl, a: ol, inv_rho: a5[j], inv_gm1: il };
        let r = Prim { rho: c0[j], u: c1[j], p: c2[j], yf: c3[j], yb: c4[j], gamma: 1.0 + gr, a: or, inv_rho: c5[j], inv_gm1: ir };
        let f = hllc(&l, &r);
        let a = af[j];
        f0[j] = f[0] * a;
        f1[j] = f[1] * a;
        f2[j] = f[2] * a;
        f3[j] = f[3] * a;
        f4[j] = f[4] * a;
    }
}

/// Conserved vector and physical flux of an edge state `[ρ, u, p, Y_F, Y_B]` with the frozen EOS.
#[inline(always)]
fn cons_flux(v: &[f64; 5], a: f64, inv_gm1: f64) -> ([f64; 5], [f64; 5]) {
    let m = v[0] * v[1];
    let e = v[0] * (a + 0.5 * v[1] * v[1]) + v[2] * inv_gm1;
    ([v[0], m, e, v[0] * v[3], v[0] * v[4]], [m, m * v[1] + v[2], v[1] * (e + v[2]), m * v[3], m * v[4]])
}

/// Lump-linear frozen equation of state of one cell (see the module documentation).
#[derive(Clone, Copy)]
struct LinEos {
    a: f64,
    da_f: f64,
    da_b: f64,
    cv: f64,
    dcv_f: f64,
    dcv_b: f64,
    r: [f64; 3],
}

impl LinEos {
    /// Energy offset `Σ Y_k a_k` (J/kg), `1/(γ−1) = Σ Y_k c_v,k / Σ Y_k R_k` and `γ − 1` of composition
    /// (Y_F, Y_B), with a single division.
    #[inline(always)]
    fn at(&self, yf: f64, yb: f64) -> (f64, f64, f64) {
        let a = self.a + yf * self.da_f + yb * self.da_b;
        let cv = self.cv + yf * self.dcv_f + yb * self.dcv_b;
        let r = self.r[0] + yf * self.r[1] + yb * self.r[2];
        let d = 1.0 / (cv * r);
        (a, cv * cv * d, r * r * d)
    }
}

/// Primitive state `[ρ, u, p, Y_F, Y_B, 1/ρ]` of an advanced conserved vector `c` with the cell's
/// lump-linear EOS; the unadvanced edge state `fallback` is used if the result is not physical
/// (non-positive or non-finite ρ or p).
#[inline(always)]
fn to_prim(c: &[f64; 5], fallback: &[f64; 5], eos: &LinEos) -> [f64; 6] {
    let rho = c[0];
    let inv_rho = 1.0 / rho;
    let u = c[1] * inv_rho;
    let (yf, yb) = (c[3] * inv_rho, c[4] * inv_rho);
    let (a, _, gm1) = eos.at(yf, yb);
    let p = (c[2] - rho * (a + 0.5 * u * u)) * gm1;
    if rho.is_nan() || rho <= 0.0 || p.is_nan() || p <= 0.0 || !p.is_finite() {
        return [fallback[0], fallback[1], fallback[2], fallback[3], fallback[4], 1.0 / fallback[0]];
    }
    [rho, u, p, yf, yb, inv_rho]
}

/// Van Leer limited slope from the three consecutive values `wm`, `w`, `wp` (zero at extrema).
#[inline]
fn van_leer(wm: f64, w: f64, wp: f64) -> f64 {
    let dl = w - wm;
    let dr = wp - w;
    // Branch-free (the division is always done, then selected): the slope loop vectorises. Where the
    // slope is kept, `dl·dr > 0` so the denominator is positive and the guard changes nothing.
    let q = (dl * dr.abs() + dl.abs() * dr) / (dl.abs() + dr.abs()).max(f64::MIN_POSITIVE);
    if dl * dr > 0.0 { q } else { 0.0 }
}

/// Face rates in the +x direction (the flux term of the cell update) from a boundary flux given in the
/// inward normal frame. Scalars (mass, energy, species) entering the pipe at the right end are −x
/// fluxes. The momentum entering the cell is `normal · momentum` (vector component), and the flux
/// through the face is its negative at the right end, so the momentum rate is `momentum` at both
/// ends: a closed end contributes `p·A` on both sides, which cancels for a uniform pressure.
fn boundary_rates(ff: &FaceFlux, normal: f64) -> [f64; 5] {
    [
        normal * ff.mass,
        ff.momentum,
        normal * ff.energy,
        normal * ff.species[FUEL],
        normal * ff.species[BURNED],
    ]
}

