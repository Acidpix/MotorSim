//! Combustion of fuel–air mixture inside the ducts: intake backfire, exhaust afterfire
//! (architecture §23.4) [SE].
//!
//! Every pipe cell may hold a burnable mixture (fuel vapour and air together: a misfired charge, a
//! carburetted intake, unburned charge pushed out while still burning). Two ignition paths:
//! * **autoignition**: the Livengood–Wu integral `I = ∫ dt/τ(p, T, φ, X_O2)` (Livengood & Wu 1955)
//!   with the delay of [`super::autoignition`]. `I` is carried with the gas by first-order upwind
//!   transport **[S]**. A cell reaching `I = 1` burns its whole burnable content in the step (the heat
//!   release time after the delay is not resolved **[S]**) and starts two flame fronts;
//! * **flame fronts**: a front is a point moving at `u ± S_T`, with the turbulent burning velocity
//!   `S_T = S_L + u′` (Damköhler 1940, large-scale turbulence; Turns, *An Introduction to Combustion*,
//!   3rd ed., §12.6), `S_L` from Metghalchi & Keck with the dilution term of Rhodes & Keck
//!   ([`super::laminar_speed`], extrapolated above 700 K **[S]**) and `u′ = u_τ = |u|·√(f/2)` with the
//!   Blasius friction factor (turbulence intensity of the order of the friction velocity in the core
//!   of a pipe flow: Pope, *Turbulent Flows*, 2000, §7.3) [SE]. A front consumes the burnable mass it
//!   sweeps (`ρ A S_T` per unit time) and dies in a cell that is not flammable
//!   ([`super::flammability`]) or whose diluted laminar speed vanishes. Fronts are passed through
//!   junctions, throttles, orifices and filters; they light a 0D volume they reach; they die at open
//!   ends and valves **[S]**.
//!
//! Burning is a conversion of lumps at constant energy (as in the cylinder): the temperature and
//! pressure rise follow, and the pressure wave reaches the mouths as sound.

use super::autoignition::duct_ignition_delay_x4;
use super::flammability::is_flammable;
use super::laminar_speed::{laminar_flame_speed, laminar_flame_speed_raw, DilutionLaw};
use crate::flow::face::End;
use crate::network::Volume0D;
use crate::pipe::Pipe;
use crate::thermo::mixture::{fractions, GasModel, AIR, BURNED, FUEL};
use crate::thermo::transport::air_viscosity;

/// Effect of burned gas on a flame in a duct: law measured near atmospheric pressure and 350 to 550 K, as in a duct.
const DILUTION: DilutionLaw = DilutionLaw::RhodesKeck;
/// Burnable mass fraction below which a cell counts as holding no mixture (numerical floor) **[S]**.
const MIN_BURNABLE: f64 = 1e-5;
/// Temperature below which the autoignition integral is not advanced: the delay of the fit at 1 atm
/// is then longer than 10³ s, a contribution below 10⁻⁶ per millisecond **[S]**.
const T_MIN_AUTOIGNITION: f64 = 700.0;
/// Cells of the ignition integral handled at a time.
const LANES: usize = 4;
/// Most fronts kept in one pipe (the oldest are kept) **[S]**.
const MAX_FRONTS: usize = 16;

/// A flame front in a pipe: position from the left end (m) and propagation direction (+1 = towards
/// the right end).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Front {
    /// Position from the left end, m.
    pub x: f64,
    /// +1 or −1.
    pub dir: f64,
    /// Cell the front is in, and burned-lump mass it produced there (kg): the unburned gas ahead of
    /// the front is the cell content without those products (its dilution and flammability are not
    /// those of the cell mean) **[S]**.
    cell: usize,
    made: f64,
}

/// Combustion state of one pipe.
#[derive(Debug, Clone, Default)]
pub struct PipeFlame {
    /// Livengood–Wu integral of each cell (cell `i` at index `i + 1`, zeros around the pipe), and the work
    /// buffer of its update.
    ign: Vec<f64>,
    ign_new: Vec<f64>,
    ign_any: bool,
    /// Live fronts.
    pub fronts: Vec<Front>,
    /// Fronts that left the pipe during the last step: end and direction (outwards).
    pub exits: Vec<End>,
    /// Fuel burned in this pipe since construction, kg.
    pub burned_fuel: f64,
    /// Autoignitions since construction.
    pub autoignitions: u64,
}

/// Burnable fuel mass of a gas parcel of lump masses (air, fuel, burned), kg.
fn burnable(gas: &GasModel, air: f64, fuel: f64) -> f64 {
    fuel.min(air / gas.afr_st).max(0.0)
}

/// O₂ mole fraction of four compositions (mass fractions): moles per kg of each lump are proportional to
/// `Y_k R_k`, and the air lump is 0.21 O₂ by mole.
#[inline(always)]
fn o2_mole_fraction_x4(gas: &GasModel, ya: wide::f64x4, yf: wide::f64x4, yb: wide::f64x4) -> wide::f64x4 {
    let r = gas.lump_r().map(wide::f64x4::splat);
    wide::f64x4::splat(0.21) * ya * r[AIR] / (ya * r[AIR] + yf * r[FUEL] + yb * r[BURNED])
}

/// Turbulent burning velocity in a pipe cell (m/s): `S_L + u_τ`, with the floored laminar speed (the
/// dilution of the cell mean is partly numerical diffusion of the flame's own products, so it slows
/// the front but does not extinguish it **[S]**).
fn burning_velocity(gas: &GasModel, y: &[f64; 3], t: f64, p: f64, rho: f64, u: f64, d: f64) -> f64 {
    let s_l = laminar_flame_speed(&gas.fuel.flame, gas.phi(y), t, p, y[BURNED], DILUTION);
    let re = rho * u.abs() * d / air_viscosity(t);
    let u_tau = if re > 2300.0 { u.abs() * (0.5 * 0.0791 * re.powf(-0.25)).sqrt() } else { 0.0 };
    s_l + u_tau
}

impl PipeFlame {
    /// Adds a front at `end` of a pipe of length `length` (m), moving inwards (no duplicate within a
    /// cell of an existing front of the same direction).
    pub fn spawn_at_end(&mut self, end: End, length: f64, dx: f64) {
        let (x, dir) = match end {
            End::Left => (1e-6 * dx, 1.0),
            End::Right => (length - 1e-6 * dx, -1.0),
        };
        self.spawn(x, dir, dx);
    }

    fn spawn(&mut self, x: f64, dir: f64, dx: f64) {
        if self.fronts.len() >= MAX_FRONTS || self.fronts.iter().any(|f| f.dir == dir && (f.x - x).abs() < dx) {
            return;
        }
        self.fronts.push(Front { x, dir, cell: usize::MAX, made: 0.0 });
    }

    /// Advances the autoignition integral of every cell over `dt`, four cells at a time: first-order upwind
    /// transport, then accumulation in the flammable cells above [`T_MIN_AUTOIGNITION`]; zero in the cells
    /// without burnable mixture. Returns whether any cell holds a non-zero integral.
    fn advance_ignition(&mut self, pipe: &mut Pipe, gas: &GasModel, dt: f64, limits: (f64, f64)) -> bool {
        use wide::{f64x4, CmpGe, CmpGt, CmpLe};
        let k = f64x4::splat;
        let n = pipe.n_cells();
        let courant = k(dt / pipe.dx());
        let [u, p, yf, yb, t] = pipe.primitive_columns(gas);
        let at = |c: &[f64], i: usize| -> f64x4 { f64x4::new(c[i..i + LANES].try_into().expect("four cells")) };
        // The columns repeat the last cell in the unused lanes: they give no false positive.
        let candidate = |i: usize| {
            let (yf, yb) = (at(yf, i), at(yb, i));
            let ya = k(1.0) - yf - yb;
            // b > MIN with b = min(Y_F, Y_A/AFR).
            let burnable = yf.cmp_gt(k(MIN_BURNABLE)) & ya.cmp_gt(k(MIN_BURNABLE * gas.afr_st));
            // φ = Y_F/Y_A · AFR within the limits (Y_A > 0 where burnable).
            let fuel = yf * k(gas.afr_st);
            let flammable = fuel.cmp_ge(k(limits.0) * ya) & fuel.cmp_le(k(limits.1.min(1e300)) * ya);
            (burnable, burnable & flammable & at(t, i).cmp_ge(k(T_MIN_AUTOIGNITION)))
        };
        if !self.ign_any && !(0..n).step_by(LANES).any(|i| candidate(i).1.move_mask() != 0) {
            return false;
        }
        for i in (0..n).step_by(LANES) {
            let (burnable, hot) = candidate(i);
            let c = (at(u, i) * courant).max(k(-1.0)).min(k(1.0));
            let old = at(&self.ign, i + 1);
            let up = c.cmp_ge(k(0.0)).blend(at(&self.ign, i), at(&self.ign, i + 2));
            let mut v = old - c.abs() * (old - up);
            if hot.move_mask() != 0 {
                let safe = |x: f64x4| hot.blend(x, k(1.0));
                let (yf, yb) = (at(yf, i), at(yb, i));
                let ya = k(1.0) - yf - yb;
                let x_o2 = o2_mole_fraction_x4(gas, ya, yf, yb);
                let tau = duct_ignition_delay_x4(at(p, i), at(t, i), safe(yf / ya * k(gas.afr_st)), safe(x_o2));
                v = hot.blend(v + k(dt) / tau, v);
            }
            let v = burnable.blend(v, k(0.0)).to_array();
            self.ign_new[i + 1..i + 1 + LANES].copy_from_slice(&v);
        }
        // Nothing beyond the ends of the pipe.
        self.ign_new[n + 1..].fill(0.0);
        let any = self.ign_new[1..=n].iter().any(|v| *v > 0.0);
        std::mem::swap(&mut self.ign, &mut self.ign_new);
        self.ign_any = any;
        any
    }

    /// Advances the duct combustion of `pipe` over `dt` (s), after the pipe's gas step. `limits`: the
    /// flammable equivalence-ratio range. Leaves the fronts that left the pipe in `exits`.
    pub fn step(&mut self, pipe: &mut Pipe, gas: &GasModel, dt: f64, limits: (f64, f64)) {
        self.exits.clear();
        let n = pipe.n_cells();
        let dx = pipe.dx();
        let length = dx * n as f64;
        if self.ign.len() != n + 2 * LANES + 1 {
            self.ign = vec![0.0; n + 2 * LANES + 1];
            self.ign_new = self.ign.clone();
        }
        // Autoignition integral. In normal running nothing in the pipe is burnable, hot and flammable at
        // once (rich exhaust has no air, lean exhaust no fuel, the intake is cold): nothing to do then.
        let active = self.advance_ignition(pipe, gas, dt, limits);
        if !active && self.fronts.is_empty() {
            return;
        }
        let d = pipe.mean_diameter();
        let mut ignite: Vec<usize> = Vec::new();
        for i in 0..n {
            if self.ign[i + 1] >= 1.0 {
                self.ign[i + 1] = 0.0;
                ignite.push(i);
            }
        }
        for &i in &ignite {
            let [mass, _, _, mf, mb, _] = pipe.columns();
            let b = burnable(gas, mass[i] - mf[i] - mb[i], mf[i]);
            pipe.burn_cell(i, b);
            self.burned_fuel += b;
            self.autoignitions += 1;
            self.spawn(i as f64 * dx - 1e-6 * dx, -1.0, dx);
            self.spawn((i + 1) as f64 * dx + 1e-6 * dx, 1.0, dx);
        }

        // Flame fronts.
        let mut k = 0;
        while k < self.fronts.len() {
            let f = self.fronts[k];
            if f.x < 0.0 || f.x > length {
                // Spawned just outside by an autoignition in an end cell.
                if (f.x < 0.0 && f.dir < 0.0) || (f.x > length && f.dir > 0.0) {
                    self.exits.push(if f.x < 0.0 { End::Left } else { End::Right });
                }
                self.fronts.swap_remove(k);
                continue;
            }
            let i = ((f.x / dx) as usize).min(n - 1);
            let made = if i == f.cell { f.made } else { 0.0 };
            let [mass, mom, _, mf, mb, temp] = pipe.columns();
            let m = mass[i];
            let air = m - mf[i] - mb[i];
            let b = burnable(gas, air, mf[i]);
            // Unburned gas ahead of the front.
            let y = fractions(&[air, mf[i], (mb[i] - made).max(0.0)]);
            let t = temp[i];
            let rho = m / (pipe.cell_area(i) * dx);
            let u = mom[i] / m;
            let p = rho * gas.r(&y) * t;
            // The front consumed its cell, or the flow pushed it back into the gas it has burned: it moves
            // on to the next cell ahead.
            let behind = f.cell != usize::MAX && if f.dir > 0.0 { i <= f.cell } else { i >= f.cell };
            if b <= MIN_BURNABLE * m && behind {
                let x = if f.dir > 0.0 { (i + 1) as f64 * dx + 1e-6 * dx } else { i as f64 * dx - 1e-6 * dx };
                if x < 0.0 || x > length {
                    self.exits.push(if x < 0.0 { End::Left } else { End::Right });
                    self.fronts.swap_remove(k);
                    continue;
                }
                self.fronts[k] = Front { x, dir: f.dir, cell: usize::MAX, made: 0.0 };
                k += 1;
                continue;
            }
            let s_t = if b > MIN_BURNABLE * m && is_flammable(gas, &y, limits) { burning_velocity(gas, &y, t, p, rho, u, d) } else { 0.0 };
            if s_t <= 0.0 {
                self.fronts.swap_remove(k);
                continue;
            }
            // Distance to the far edge of the cell in the propagation direction.
            let edge = if f.dir > 0.0 { (i + 1) as f64 * dx - f.x } else { f.x - i as f64 * dx };
            let frac = (s_t * dt / edge.max(1e-9 * dx)).min(1.0);
            pipe.burn_cell(i, b * frac);
            self.burned_fuel += b * frac;
            self.fronts[k].cell = i;
            self.fronts[k].made = made + b * frac * (1.0 + gas.afr_st);
            let x = if frac >= 1.0 {
                // Cell consumed: the front enters the next cell.
                if f.dir > 0.0 { (i + 1) as f64 * dx + 1e-6 * dx } else { i as f64 * dx - 1e-6 * dx }
            } else {
                f.x + (u + f.dir * s_t) * dt
            };
            if x < 0.0 || x > length {
                if (x < 0.0 && f.dir < 0.0) || (x > length && f.dir > 0.0) {
                    self.exits.push(if x < 0.0 { End::Left } else { End::Right });
                }
                self.fronts.swap_remove(k);
                continue;
            }
            self.fronts[k].x = x;
            k += 1;
        }
        // Merge fronts of the same direction in the same cell.
        self.fronts.sort_by(|a, b| a.x.total_cmp(&b.x));
        self.fronts.dedup_by(|a, b| a.dir == b.dir && ((a.x / dx) as usize) == ((b.x / dx) as usize));
    }
}

/// Combustion state of one 0D volume: burning or not.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct VolumeFlame {
    /// A flame is burning in the volume.
    pub active: bool,
    /// Fuel burned in this volume since construction, kg.
    pub burned_fuel: f64,
}

impl VolumeFlame {
    /// Advances a burning volume over `dt` (s): it burns at `ρ S_L A` with the flame area `A = V^{2/3}`
    /// **[S]** (no turbulence) until the mixture is no longer flammable.
    pub fn step(&mut self, vol: &mut Volume0D, gas: &GasModel, dt: f64, limits: (f64, f64)) {
        if !self.active {
            return;
        }
        let m = vol.masses();
        let y = fractions(&m);
        let mt = m[0] + m[1] + m[2];
        let b = burnable(gas, m[0], m[1]);
        if b <= MIN_BURNABLE * mt || !is_flammable(gas, &y, limits) {
            self.active = false;
            return;
        }
        let t = vol.temperature();
        let v = vol.volume();
        let rho = mt / v;
        let p = rho * gas.r(&y) * t;
        let s_l = laminar_flame_speed_raw(&gas.fuel.flame, gas.phi(&y), t, p, y[BURNED], DILUTION);
        if s_l <= 0.0 {
            self.active = false;
            return;
        }
        let burn = (rho * s_l * v.powf(2.0 / 3.0) * dt * b / mt).min(b);
        vol.burn(gas, burn);
        self.burned_fuel += burn;
    }

    /// Whether a front reaching the volume lights it.
    pub fn can_ignite(vol: &Volume0D, gas: &GasModel, limits: (f64, f64)) -> bool {
        let m = vol.masses();
        let mt = m[0] + m[1] + m[2];
        burnable(gas, m[0], m[1]) > MIN_BURNABLE * mt && is_flammable(gas, &fractions(&m), limits)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pipe::{ExternalConvection, FrictionModel, PipeSpec, PipeWallSpec, WallHeatModel};
    use crate::thermal::materials::Material;
    use crate::thermo::mixture::FuelSpec;

    fn pipe(gas: &GasModel, t: f64, y: [f64; 3]) -> Pipe {
        let spec = PipeSpec {
            name: "p".into(),
            length: 0.5,
            d_left: 0.04,
            d_right: 0.04,
            dx_target: 0.01,
            friction: FrictionModel::Inviscid,
            heat: WallHeatModel::Adiabatic,
            wall: PipeWallSpec {
                material: Material::CarbonSteel,
                thickness: 1e-3,
                insulation: None,
                emissivity: 0.8,
                segment_length: 0.05,
                external: ExternalConvection::Natural,
                ambient_temperature: 300.0,
                initial_temperature: t,
            },
            external_wall: false,
        };
        Pipe::new(&spec, gas, 1e5, t, y)
    }

    #[test]
    fn front_burns_a_premixed_pipe_and_conserves_energy() {
        let gas = GasModel::new(FuelSpec::isooctane());
        let y = gas.fresh_mixture(1.0, 0.0);
        let mut p = pipe(&gas, 400.0, y);
        let e0 = p.energy();
        let m0 = p.mass();
        let mut fl = PipeFlame::default();
        let limits = super::super::flammability::phi_limits(&gas);
        fl.spawn_at_end(End::Left, 0.5, p.dx());
        let dt = 1e-5;
        let mut steps = 0;
        // Until the fronts are gone, then long enough for the compressed end gas to autoignite.
        let mut extra = 20_000;
        while (!fl.fronts.is_empty() || extra > 0) && steps < 200_000 {
            if fl.fronts.is_empty() {
                extra -= 1;
            }
            let ends = [p.end_state(End::Left), p.end_state(End::Right)];
            let (l, r) = (crate::network::closed_end(&ends[0]), crate::network::closed_end(&ends[1]));
            p.step(&gas, dt, &l, &r);
            fl.step(&mut p, &gas, dt, limits);
            steps += 1;
        }
        let fuel_left = p.species_mass()[1];
        assert!(fuel_left < 0.02 * m0 * y[1], "fuel left {fuel_left}");
        assert!(((p.energy() - e0) / e0).abs() < 1e-9, "energy drift");
        assert!(((p.mass() - m0) / m0).abs() < 1e-12);
        // Closed tube burned at constant volume: much hotter.
        assert!(p.cell(25).t > 2000.0, "T = {}", p.cell(25).t);
    }

    #[test]
    fn hot_mixture_autoignites_and_lean_does_not_burn() {
        let gas = GasModel::new(FuelSpec::isooctane());
        let limits = super::super::flammability::phi_limits(&gas);
        // Stoichiometric charge diluted 20 % by burned gas at 1300 K: τ of a few ms at 1 atm.
        let mut p = pipe(&gas, 1300.0, gas.fresh_mixture(1.0, 0.2));
        let mut fl = PipeFlame::default();
        let dt = 1e-5;
        for _ in 0..2000 {
            let ends = [p.end_state(End::Left), p.end_state(End::Right)];
            p.step(&gas, dt, &crate::network::closed_end(&ends[0]), &crate::network::closed_end(&ends[1]));
            fl.step(&mut p, &gas, dt, limits);
        }
        assert!(fl.autoignitions > 0 && fl.burned_fuel > 0.0);
        // Outside the lean limit: nothing burns, even with a front.
        let mut p = pipe(&gas, 1300.0, gas.fresh_mixture(0.5, 0.0));
        let mut fl = PipeFlame::default();
        fl.spawn_at_end(End::Left, 0.5, p.dx());
        for _ in 0..2000 {
            let ends = [p.end_state(End::Left), p.end_state(End::Right)];
            p.step(&gas, dt, &crate::network::closed_end(&ends[0]), &crate::network::closed_end(&ends[1]));
            fl.step(&mut p, &gas, dt, limits);
        }
        assert_eq!(fl.burned_fuel, 0.0);
        assert!(fl.fronts.is_empty());
    }
}
