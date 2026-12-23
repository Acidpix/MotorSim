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
//! temperature; one warm-started Newton step per time step inverts `GasModel::u`, and the MUSCL
//! reconstruction and wave speeds use γ and an energy offset frozen per cell over the step **[S]**.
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
mod walls;
#[cfg(test)]
mod tests;

use std::f64::consts::PI;

use crate::flow::face::{End, EndState, FaceFlux};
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
    /// Limited slopes of the same columns.
    sig: [Vec<f64>; 5],
    /// Frozen γ per cell.
    gam: Vec<f64>,
    /// Frozen energy offset per cell, J/kg.
    off: Vec<f64>,
    /// Specific heat at constant volume per cell at the start of the step, J/(kg·K) (Newton slope).
    cv: Vec<f64>,
    /// Fanning friction factor per cell (-).
    fric: Vec<f64>,
    /// Gas-side heat transfer coefficient per cell, W/(m²·K).
    h: Vec<f64>,
    /// Wall heat flow into the gas per unit volume, W/m³ (positive = into the gas).
    q: Vec<f64>,
    /// Predicted states at the left and right edge of each cell.
    wl: Vec<Prim>,
    wr: Vec<Prim>,
    /// Face rates (not per unit area): mass, momentum, energy, fuel, burned, in +x direction.
    flux: [Vec<f64>; 5],
}

/// Quasi-1D gas pipe. See the module documentation for the equations and the scheme.
#[derive(Clone)]
pub struct Pipe {
    gas: GasModel,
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
        let proto = Prim { rho: 1.0, u: 0.0, p: 1.0, yf: 0.0, yb: 0.0, gamma: 1.4, a: 0.0 };
        let scratch = Scratch {
            w: std::array::from_fn(|_| vec![0.0; n]),
            sig: std::array::from_fn(|_| vec![0.0; n]),
            gam: vec![1.4; n],
            off: vec![0.0; n],
            cv: vec![1.0; n],
            fric: vec![0.0; n],
            h: vec![0.0; n],
            q: vec![0.0; n],
            wl: vec![proto; n],
            wr: vec![proto; n],
            flux: std::array::from_fn(|_| vec![0.0; n + 1]),
        };
        let air_speed = match spec.wall.external {
            ExternalConvection::Forced { air_speed } => air_speed,
            ExternalConvection::Natural => 0.0,
        };
        Pipe {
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
        let mut smax = 0.0_f64;
        for i in 0..self.n_cells() {
            let (rho, u, p, t, y) = self.cell_values(i);
            let gam = self.gas.gamma(&y, t);
            smax = smax.max(u.abs() + (gam * p / rho).sqrt());
        }
        CFL * self.dx / smax
    }

    /// Advances the gas by `dt` (s). Boundary fluxes are the rates into the pipe at each end (see
    /// `flow::face`), held constant over the step. If `dt` exceeds the stable step, the step is split
    /// into equal sub-steps; the number of extra sub-steps is counted by [`Pipe::substeps`].
    pub fn step(&mut self, gas: &GasModel, dt: f64, left: &FaceFlux, right: &FaceFlux) {
        let smax = self.primitives(gas);
        let n_sub = ((dt * smax) / (CFL * self.dx) - 1e-9).ceil().max(1.0) as u64;
        let h = dt / n_sub as f64;
        self.substeps += n_sub - 1;
        for s in 0..n_sub {
            if s > 0 {
                self.primitives(gas);
            }
            self.slopes();
            self.predict(h);
            self.fluxes(left, right);
            self.update(gas, h);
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
        let need_friction = !matches!(self.friction, FrictionModel::Inviscid);
        let need_heat = !matches!(self.heat, WallHeatModel::Adiabatic);
        let need_transport = need_friction || matches!(self.heat, WallHeatModel::Colburn | WallHeatModel::CatonHeywood);
        let need_pr = matches!(self.heat, WallHeatModel::Colburn | WallHeatModel::CatonHeywood);
        let mut smax = 0.0_f64;
        for i in 0..n {
            let m = self.mass[i];
            let inv_m = 1.0 / m;
            let rho = m * self.inv_vol[i];
            let u = self.mom[i] * inv_m;
            let yf = (self.mass_fuel[i] * inv_m).clamp(0.0, 1.0);
            let yb = (self.mass_burned[i] * inv_m).clamp(0.0, 1.0 - yf);
            let y = [1.0 - yf - yb, yf, yb];
            let t = self.temp[i];
            let r = gas.r(&y);
            let cp = gas.cp(&y, t);
            let cv = cp - r;
            let gam = cp / cv;
            let off = gas.h(&y, t) - r * t - cv * t;
            let p = rho * r * t;
            let s = &mut self.scratch;
            s.w[0][i] = rho;
            s.w[1][i] = u;
            s.w[2][i] = p;
            s.w[3][i] = yf;
            s.w[4][i] = yb;
            s.gam[i] = gam;
            s.off[i] = off;
            s.cv[i] = cv;
            // p/ρ = R·T, so the sound speed needs no division.
            smax = smax.max(u.abs() + (gam * r * t).sqrt());

            // Wall friction and gas-side heat transfer (architecture §7.1, §6.4).
            if !need_transport {
                s.fric[i] = 0.0;
                s.h[i] = match self.heat {
                    WallHeatModel::Constant { h } => h,
                    _ => 0.0,
                };
            } else {
                let d = self.d[i];
                let speed = u.abs();
                let mu = closure::viscosity(t);
                let re = rho * speed * d / mu;
                let f = fanning_friction(&self.friction, re, d);
                // The Colburn analogy needs a friction factor even when the pipe is inviscid.
                let f_heat = match self.friction {
                    FrictionModel::Inviscid => closure::blasius(re),
                    _ => f,
                };
                let pr = if need_pr { closure::prandtl(cp, t) } else { 0.0 };
                let g = GasSide { rho, speed, d, re, cp, pr, k: closure::conductivity(t), f: f_heat, t_gas: t };
                let tw = self.walls.temp[self.walls.cell_node[i]];
                s.fric[i] = f;
                s.h[i] = gas_side_h(&self.heat, &g, tw);
            }
            if need_heat {
                let tw = self.walls.temp[self.walls.cell_node[i]];
                s.q[i] = s.h[i] * (tw - t) * 4.0 * self.inv_d[i];
            } else {
                s.q[i] = 0.0;
            }
        }
        smax
    }

    /// Van Leer limited slopes of the primitive columns (zero in the end cells).
    fn slopes(&mut self) {
        let n = self.n_cells();
        let s = &mut self.scratch;
        for k in 0..5 {
            let w = &s.w[k][..n];
            let sig = &mut s.sig[k][..n];
            sig[0] = 0.0;
            sig[n - 1] = 0.0;
            for i in 1..n.saturating_sub(1) {
                let dl = w[i] - w[i - 1];
                let dr = w[i + 1] - w[i];
                sig[i] = if dl * dr <= 0.0 {
                    0.0
                } else {
                    (dl * dr.abs() + dl.abs() * dr) / (dl.abs() + dr.abs())
                };
            }
        }
    }

    /// MUSCL-Hancock half-step predictor: edge states of every cell advanced by `dt/2` with the
    /// physical fluxes of the cell's own edge states and the cell sources (friction, pressure
    /// and area-taper terms, density form).
    fn predict(&mut self, dt: f64) {
        let n = self.n_cells();
        let hdt = 0.5 * dt;
        let fac = 0.5 * dt / self.dx;
        let s = &mut self.scratch;
        for i in 0..n {
            let base = [s.w[0][i], s.w[1][i], s.w[2][i], s.w[3][i], s.w[4][i]];
            let slope = [s.sig[0][i], s.sig[1][i], s.sig[2][i], s.sig[3][i], s.sig[4][i]];
            let g = s.gam[i];
            let a = s.off[i];
            let gm1 = g - 1.0;
            let inv_gm1 = 1.0 / gm1;
            let edge = |sgn: f64| {
                let h = 0.5 * sgn;
                [
                    base[0] + h * slope[0],
                    base[1] + h * slope[1],
                    base[2] + h * slope[2],
                    base[3] + h * slope[3],
                    base[4] + h * slope[4],
                ]
            };
            // Conserved vector and physical flux of an edge state.
            let cons_flux = |v: &[f64; 5]| {
                let m = v[0] * v[1];
                let e = v[0] * (a + 0.5 * v[1] * v[1]) + v[2] * inv_gm1;
                ([v[0], m, e, v[0] * v[3], v[0] * v[4]], [m, m * v[1] + v[2], v[1] * (e + v[2]), m * v[3], m * v[4]])
            };
            let vl = edge(-1.0);
            let vr = edge(1.0);
            let (mut cl, fl) = cons_flux(&vl);
            let (mut cr, fr) = cons_flux(&vr);
            let (rho, u, p, yf, yb) = (base[0], base[1], base[2], base[3], base[4]);
            let ar = self.area_ratio[i];
            let frc = 2.0 * s.fric[i] * self.inv_d[i] * rho * u * u.abs();
            let etot = rho * (a + 0.5 * u * u) + p * inv_gm1;
            let ru = rho * u * ar;
            let src = [-ru, -ru * u - frc, -u * (etot + p) * ar, -ru * yf, -ru * yb];
            for k in 0..5 {
                let du = fac * (fl[k] - fr[k]) + hdt * src[k];
                cl[k] += du;
                cr[k] += du;
            }
            let to_prim = |c: &[f64; 5], fallback: &[f64; 5]| {
                let rho = c[0];
                if rho.is_nan() || rho <= 0.0 {
                    return prim_of(fallback, g, a);
                }
                let u = c[1] / rho;
                let p = gm1 * (c[2] - rho * (a + 0.5 * u * u));
                if p.is_nan() || p <= 0.0 || !p.is_finite() {
                    return prim_of(fallback, g, a);
                }
                Prim { rho, u, p, yf: c[3] / rho, yb: c[4] / rho, gamma: g, a }
            };
            s.wl[i] = to_prim(&cl, &vl);
            s.wr[i] = to_prim(&cr, &vr);
        }
    }

    /// Face rates in +x direction: HLLC between predicted edge states inside the pipe, given
    /// boundary rates at the ends (left: as given; right: inward normal is −x, so all signs flip).
    fn fluxes(&mut self, left: &FaceFlux, right: &FaceFlux) {
        let n = self.n_cells();
        for k in 1..n {
            let f = hllc(&self.scratch.wr[k - 1], &self.scratch.wl[k]);
            for v in 0..5 {
                self.scratch.flux[v][k] = f[v] * self.area_face[k];
            }
        }
        let lb = boundary_rates(left, End::Left.normal());
        let rb = boundary_rates(right, End::Right.normal());
        for v in 0..5 {
            self.scratch.flux[v][0] = lb[v];
            self.scratch.flux[v][n] = rb[v];
        }
    }

    /// Conservative update of the cells over `dt` (fluxes, pressure and friction sources, wall heat),
    /// then the warm-started temperature inversion.
    fn update(&mut self, gas: &GasModel, dt: f64) {
        let n = self.n_cells();
        let s = &self.scratch;
        let (f0, f1, f2, f3, f4) = (&s.flux[0], &s.flux[1], &s.flux[2], &s.flux[3], &s.flux[4]);
        for i in 0..n {
            let rho = s.w[0][i];
            let u = s.w[1][i];
            let p = s.w[2][i];
            let v = self.vol[i];
            let fric_force = 2.0 * s.fric[i] * self.inv_d[i] * rho * u * u.abs() * v;
            let q_w = s.q[i] * v; // W, into the gas
            let dm = dt * (f0[i] - f0[i + 1]);
            let dmom = dt * (f1[i] - f1[i + 1] + p * (self.area_face[i + 1] - self.area_face[i]) - fric_force);
            let de = dt * (f2[i] - f2[i + 1] + q_w);
            let dmf = dt * (f3[i] - f3[i + 1]);
            let mut dmb = dt * (f4[i] - f4[i + 1]);
            let (mut dm, mut dmom, mut de, mut dmf) = (dm, dmom, de, dmf);
            if self.lateral_active {
                let l = &self.lateral[i];
                dm += dt * l.mass;
                dmom += dt * l.momentum;
                de += dt * l.energy;
                dmf += dt * l.fuel;
                dmb += dt * l.burned;
            }
            self.mass[i] += dm;
            self.mom[i] += dmom;
            self.energy[i] += de;
            self.mass_fuel[i] += dmf;
            self.mass_burned[i] += dmb;
            // Exact transfer: the energy the gas loses is the energy the wall gains.
            if q_w != 0.0 {
                let node = self.walls.cell_node[i];
                self.walls.pending[node] -= dt * q_w;
            }

            let m = self.mass[i];
            let inv_m = 1.0 / m;
            let u = self.mom[i] * inv_m;
            let yf = (self.mass_fuel[i] * inv_m).clamp(0.0, 1.0);
            let yb = (self.mass_burned[i] * inv_m).clamp(0.0, 1.0 - yf);
            let y = [1.0 - yf - yb, yf, yb];
            let e = self.energy[i] * inv_m - 0.5 * u * u;
            let t = self.temp[i];
            // One Newton step on u(T) = e, with u = h − R·T. The slope c_v is the one of the cell at the
            // start of the step (before the composition changed by this update): it only sets the
            // convergence of the single warm-started step, not the fixed point.
            let r = gas.r(&y);
            let du = gas.h(&y, t) - r * t - e;
            let t = t - du / s.cv[i];
            self.temp[i] = t.max(20.0);
        }
    }
}

/// Primitive state of a vector `[ρ, u, p, Y_F, Y_B]` with the given frozen EOS.
#[inline]
fn prim_of(v: &[f64; 5], gamma: f64, a: f64) -> Prim {
    Prim { rho: v[0], u: v[1], p: v[2], yf: v[3], yb: v[4], gamma, a }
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
