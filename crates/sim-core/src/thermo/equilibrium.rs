//! Burned gas at chemical equilibrium: dissociation, and carbon monoxide and hydrogen of rich mixtures (architecture
//! §39.3).
//!
//! Above about 1700 K the products of complete combustion partly dissociate (CO, H₂, O₂, OH, O, H, NO). This stores
//! chemical energy at the peak temperature and gives most of it back during the expansion. Ten species, ideal gas:
//! CO₂, H₂O, N₂, O₂, CO, H₂, OH, O, H, NO. The composition follows from the conservation of C, H, O and N and from the
//! equilibrium constants of six formation reactions, `K_p = exp(−Δg°/RT)` with the same NASA polynomials as the rest
//! of the model (method of Olikara and Borman 1975, SAE 750468; Heywood 1988 §3.7.2).
//!
//! The solution depends on the temperature, the pressure and the equivalence ratio of the parcel only: it is
//! tabulated once per fuel as a **departure** from the frozen lumps (air, fuel vapour, stoichiometric products) and
//! interpolated linearly in `T`, `ln p` and `φ`.
//!
//! Below [`FREEZE`] the composition no longer changes: the reactions become slower than the expansion. The
//! temperature is the one at which the water–gas equilibrium constant is 3.5, the constant value that fits exhaust-gas
//! analyses over a wide range of mixtures (Spindt 1965; Heywood 1988 §4.9.1 gives 1738 K).

use super::mixture::{Composition, GasModel, AIR, BURNED, FUEL};
use super::species::{self, molar_mass, Nasa7, P_REF, R_UNIVERSAL};
use std::sync::{Arc, Mutex};

/// Temperature below which the composition is frozen, K.
pub const FREEZE: f64 = 1740.0;
/// Hottest table entry, K (validity limit of the polynomials).
const T_MAX: f64 = 3500.0;
const N_T: usize = 56;
/// Pressures of the table, Pa.
const P_RANGE: (f64, f64) = (0.3e5, 400e5);
const N_P: usize = 24;
/// Equivalence ratios of the table, closer around 1 where the oxygen disappears.
const PHI: [f64; 20] = [0.0, 0.2, 0.4, 0.55, 0.7, 0.8, 0.87, 0.92, 0.96, 0.985, 1.0, 1.015, 1.04, 1.08, 1.13, 1.2, 1.3, 1.45, 1.65, 2.0];

/// Species of the equilibrium: polynomial, molar mass, atoms (C, H, O, N).
const SPECIES: [(Nasa7, f64, [f64; 4]); 10] = [
    (species::CO2, molar_mass::CO2, [1.0, 0.0, 2.0, 0.0]),
    (species::H2O, molar_mass::H2O, [0.0, 2.0, 1.0, 0.0]),
    (species::N2, molar_mass::N2, [0.0, 0.0, 0.0, 2.0]),
    (species::O2, molar_mass::O2, [0.0, 0.0, 2.0, 0.0]),
    (species::CO, molar_mass::CO, [1.0, 0.0, 1.0, 0.0]),
    (species::H2, molar_mass::H2, [0.0, 2.0, 0.0, 0.0]),
    (species::OH, molar_mass::OH, [0.0, 1.0, 1.0, 0.0]),
    (species::O, species::atomic_mass::O, [0.0, 0.0, 1.0, 0.0]),
    (species::H, species::atomic_mass::H, [0.0, 1.0, 0.0, 0.0]),
    (species::NO, molar_mass::NO, [0.0, 0.0, 1.0, 1.0]),
];
/// Places of the main species in [`SPECIES`].
const N2: usize = 2;
const O2: usize = 3;
const CO: usize = 4;
const H2: usize = 5;
/// Every species as a product of powers of the four main ones (CO, H₂, O₂, N₂).
const POWERS: [[f64; 4]; 10] = [
    [1.0, 0.0, 0.5, 0.0],
    [0.0, 1.0, 0.5, 0.0],
    [0.0, 0.0, 0.0, 1.0],
    [0.0, 0.0, 1.0, 0.0],
    [1.0, 0.0, 0.0, 0.0],
    [0.0, 1.0, 0.0, 0.0],
    [0.0, 0.5, 0.5, 0.0],
    [0.0, 0.0, 0.5, 0.0],
    [0.0, 0.5, 0.0, 0.0],
    [0.0, 0.0, 0.5, 0.5],
];

/// Difference between the gas at equilibrium and the frozen lumps, per kilogram.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Departure {
    /// Internal energy, J/kg.
    pub u: f64,
    /// Its derivative with respect to the temperature, J/(kg·K).
    pub du_dt: f64,
    /// Specific gas constant, J/(kg·K).
    pub r: f64,
    /// Its derivative with respect to the temperature, J/(kg·K²).
    pub dr_dt: f64,
}

/// Departures of the burned gas of one fuel, tabulated in `φ`, `ln p` and `T`.
#[derive(Debug)]
pub struct EquilibriumTable {
    /// `(Δu, ΔR)` in the order φ, pressure, temperature (fastest).
    values: Vec<[f64; 2]>,
    /// Coldest temperature and step, K.
    t: (f64, f64),
    /// First `ln p` and inverse step.
    ln_p: (f64, f64),
}

impl EquilibriumTable {
    /// Table of the fuel of `gas`, computed once and shared.
    pub fn of(gas: &GasModel) -> Arc<Self> {
        type Entry = ([u64; 5], Arc<EquilibriumTable>);
        static CACHE: Mutex<Vec<Entry>> = Mutex::new(Vec::new());
        let f = &gas.fuel;
        let key = [f.c, f.h, f.o, f.lhv, f.h_fg].map(f64::to_bits);
        let mut cache = CACHE.lock().unwrap_or_else(|e| e.into_inner());
        if let Some((_, t)) = cache.iter().find(|(k, _)| *k == key) {
            return t.clone();
        }
        let table = Arc::new(Self::new(gas));
        cache.push((key, table.clone()));
        table
    }

    fn new(gas: &GasModel) -> Self {
        // The freezing temperature is a node of the table.
        let step = (T_MAX - FREEZE) / 44.0;
        let t0 = FREEZE - step * (N_T - 45) as f64;
        let (l0, l1) = (P_RANGE.0.ln(), P_RANGE.1.ln());
        let dl = (l1 - l0) / (N_P - 1) as f64;
        let mut values = Vec::with_capacity(PHI.len() * N_P * N_T);
        for phi in PHI {
            let y = lumps(gas, phi);
            let atoms = atoms(gas, &y);
            for j in 0..N_P {
                let p = (l0 + j as f64 * dl).exp();
                let mut z = None;
                let mut row = [[0.0; 2]; N_T];
                // From the hottest, where all species are present, to the coldest, each from the last solution.
                let mut n = [0.0; 10];
                for i in (0..N_T).rev() {
                    let t = t0 + i as f64 * step;
                    if t > FREEZE - 0.5 * step {
                        n = solve(t, p, &atoms, &mut z);
                    }
                    let u: f64 = n.iter().zip(&SPECIES).map(|(n, s)| n * (s.0.h_r(t) - t)).sum::<f64>() * R_UNIVERSAL;
                    let r = n.iter().sum::<f64>() * R_UNIVERSAL;
                    row[i] = [u - gas.u(&y, t), r - gas.r(&y)];
                }
                values.extend_from_slice(&row);
            }
        }
        Self { values, t: (t0, step), ln_p: (l0, 1.0 / dl) }
    }

    /// Departure at equivalence ratio `phi`, temperature `t` (K) and pressure `p` (Pa). Constant beyond the edges.
    pub fn departure(&self, phi: f64, t: f64, p: f64) -> Departure {
        let phi = phi.clamp(0.0, PHI[PHI.len() - 1]);
        let a = PHI[1..PHI.len() - 1].iter().take_while(|x| **x < phi).count();
        let wa = (phi - PHI[a]) / (PHI[a + 1] - PHI[a]);
        let x = ((p.ln() - self.ln_p.0) * self.ln_p.1).clamp(0.0, (N_P - 1) as f64);
        let b = (x as usize).min(N_P - 2);
        let wb = x - b as f64;
        let x = (t - self.t.0) / self.t.1;
        let inside = (0.0..=(N_T - 1) as f64).contains(&x);
        let x = x.clamp(0.0, (N_T - 1) as f64);
        let c = (x as usize).min(N_T - 2);
        let wc = x - c as f64;
        let at = |i: usize| {
            let v = |a: usize, b: usize| self.values[(a * N_P + b) * N_T + i];
            let (v00, v01, v10, v11) = (v(a, b), v(a, b + 1), v(a + 1, b), v(a + 1, b + 1));
            [0, 1].map(|k| (1.0 - wa) * ((1.0 - wb) * v00[k] + wb * v01[k]) + wa * ((1.0 - wb) * v10[k] + wb * v11[k]))
        };
        let (lo, hi) = (at(c), at(c + 1));
        let slope = if inside { 1.0 / self.t.1 } else { 0.0 };
        Departure { u: lo[0] + wc * (hi[0] - lo[0]), du_dt: slope * (hi[0] - lo[0]), r: lo[1] + wc * (hi[1] - lo[1]), dr_dt: slope * (hi[1] - lo[1]) }
    }
}

/// Lumps of the completely burned gas of a mixture of equivalence ratio `phi`.
fn lumps(gas: &GasModel, phi: f64) -> Composition {
    let mut m = gas.burn(&gas.fresh_mixture(phi, 0.0));
    let total = m[AIR] + m[FUEL] + m[BURNED];
    m.iter_mut().for_each(|x| *x /= total);
    m
}

/// Atoms C, H, O, N in one kilogram of lumps, kmol.
fn atoms(gas: &GasModel, y: &Composition) -> [f64; 4] {
    let f = &gas.fuel;
    let share = 1.0 / (1.0 + gas.afr_st);
    let fuel = (y[FUEL] + y[BURNED] * share) / f.molar_mass();
    let air = y[AIR] + y[BURNED] * (1.0 - share);
    let o2 = air / (molar_mass::O2 + species::AIR_N2_PER_O2 * molar_mass::N2);
    [fuel * f.c, fuel * f.h, fuel * f.o + 2.0 * o2, 2.0 * species::AIR_N2_PER_O2 * o2]
}

/// Equilibrium composition at `t` (K) and `p` (Pa) of one kilogram holding `atoms` (kmol of C, H, O, N): kmol of each
/// species. `start`: logarithms of the partial pressures of CO, H₂, O₂, N₂ (bar) and of the volume `n/p` of the last
/// solution.
fn solve(t: f64, p: f64, atoms: &[f64; 4], start: &mut Option<[f64; 5]>) -> [f64; 10] {
    // Gibbs energies over RT at 1 bar, then the constant of each species against the four main ones.
    let g: [f64; 10] = std::array::from_fn(|i| SPECIES[i].0.h_r(t) / t - SPECIES[i].0.s_r(t));
    let main = [CO, H2, O2, N2];
    let ln_k: [f64; 10] = std::array::from_fn(|i| (0..4).map(|k| POWERS[i][k] * g[main[k]]).sum::<f64>() - g[i]);
    let bar = p / P_REF;
    // Without fuel, a trace of it keeps the logarithms finite.
    let b = atoms.map(|x| x.max(1e-9));
    let mut z = start.unwrap_or_else(|| {
        let n = b[0] + 0.5 * b[1] + 0.5 * b[3] + 0.1 * b[2];
        [0.2 * b[0] / n * bar, 0.05 * b[1] / n * bar, 0.02 * bar, 0.5 * b[3] / n * bar, n / bar].map(f64::ln)
    });
    let pressures = |z: &[f64; 5]| -> [f64; 10] { std::array::from_fn(|i| (ln_k[i] + (0..4).map(|k| POWERS[i][k] * z[k]).sum::<f64>()).exp()) };
    for _ in 0..200 {
        let x = pressures(&z);
        // Residuals: atoms, then total pressure, all as logarithms.
        let mut m = [[0.0; 6]; 5];
        for j in 0..5 {
            let count = |i: usize| if j < 4 { SPECIES[i].2[j] } else { 1.0 };
            let sum: f64 = (0..10).map(|i| count(i) * x[i]).sum();
            for k in 0..4 {
                m[j][k] = (0..10).map(|i| count(i) * x[i] * POWERS[i][k]).sum::<f64>() / sum;
            }
            m[j][4] = if j < 4 { 1.0 } else { 0.0 };
            m[j][5] = if j < 4 { (b[j] / sum).ln() - z[4] } else { (bar / sum).ln() };
        }
        let d = gauss(m);
        let largest = d.iter().fold(0.0f64, |a, x| a.max(x.abs()));
        let scale = (2.0 / largest).min(1.0);
        for k in 0..5 {
            z[k] += scale * d[k];
        }
        if largest < 1e-11 {
            break;
        }
    }
    *start = Some(z);
    let volume = z[4].exp();
    pressures(&z).map(|x| x * volume)
}

/// Solution of the 5 × 5 system in the last column (elimination with partial pivoting).
fn gauss(mut m: [[f64; 6]; 5]) -> [f64; 5] {
    for i in 0..5 {
        let pivot = (i..5).max_by(|&a, &b| m[a][i].abs().total_cmp(&m[b][i].abs())).unwrap_or(i);
        m.swap(i, pivot);
        for j in i + 1..5 {
            let f = m[j][i] / m[i][i];
            for k in i..6 {
                m[j][k] -= f * m[i][k];
            }
        }
    }
    let mut x = [0.0; 5];
    for i in (0..5).rev() {
        x[i] = (m[i][5] - (i + 1..5).map(|k| m[i][k] * x[k]).sum::<f64>()) / m[i][i];
    }
    x
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::thermo::mixture::FuelSpec;

    fn gas() -> GasModel {
        GasModel::new(FuelSpec::isooctane())
    }

    fn equilibrium(phi: f64, t: f64, p: f64) -> [f64; 10] {
        let g = gas();
        let mut z = None;
        let mut n = [0.0; 10];
        // As in the table: from the hot side.
        for k in 0..=20 {
            n = solve(t + (3500.0 - t) * (1.0 - k as f64 / 20.0), p, &atoms(&g, &lumps(&g, phi)), &mut z);
        }
        n
    }

    #[test]
    fn atoms_and_pressure_are_conserved() {
        let g = gas();
        for phi in [0.0, 0.5, 0.9, 1.0, 1.1, 1.6] {
            let a = atoms(&g, &lumps(&g, phi));
            for (t, p) in [(1740.0, 2e5), (2400.0, 40e5), (3200.0, 1e5)] {
                let n = equilibrium(phi, t, p);
                for j in 0..4 {
                    let sum: f64 = (0..10).map(|i| n[i] * SPECIES[i].2[j]).sum();
                    assert!((sum - a[j]).abs() < 2e-9 + 1e-9 * a[j], "φ {phi}, {t} K, atom {j}: {sum} vs {}", a[j]);
                }
                let mass: f64 = (0..10).map(|i| n[i] * SPECIES[i].1).sum();
                assert!((mass - 1.0).abs() < 1e-6, "{mass}");
            }
        }
    }

    /// Equilibrium constants of the JANAF tables (Chase 1998), log₁₀ K_p at 2000 K and 3000 K, standard pressure
    /// 1 bar: CO + ½O₂ = CO₂ (2.884, 0.485), H₂ + ½O₂ = H₂O (3.540, 1.344), ½N₂ + ½O₂ = NO (−1.699, −0.913).
    #[test]
    fn constants_match_the_janaf_tables() {
        let ln_k = |i: usize, t: f64| {
            let g = |i: usize| SPECIES[i].0.h_r(t) / t - SPECIES[i].0.s_r(t);
            [CO, H2, O2, N2].iter().zip(POWERS[i]).map(|(&m, x)| x * g(m)).sum::<f64>() - g(i)
        };
        for (i, t, expected) in [(0, 2000.0, 2.884), (0, 3000.0, 0.485), (1, 2000.0, 3.540), (1, 3000.0, 1.344), (9, 2000.0, -1.699), (9, 3000.0, -0.913)] {
            let k = ln_k(i, t) / std::f64::consts::LN_10;
            // The polynomial of NO has a heat of formation 1 kJ/mol above the present value: 5 % on its constant.
            assert!((k - expected).abs() < 0.026, "species {i} at {t} K: {k} vs {expected}");
        }
    }

    /// Water–gas constant at the freezing temperature: 3.5 (Spindt 1965; Heywood 1988 §4.9.1).
    #[test]
    fn frozen_exhaust_gas_has_the_usual_water_gas_constant() {
        let n = equilibrium(1.15, FREEZE, 5e5);
        let k = n[1] * n[CO] / (n[0] * n[H2]);
        assert!((k - 3.5).abs() < 0.2, "{k}");
        // Rich exhaust gas: about 4 to 5 % of CO by volume at φ = 1.15 (Heywood 1988 fig. 4-20).
        let dry: f64 = n.iter().sum::<f64>() - n[1];
        assert!((0.035..0.06).contains(&(n[CO] / dry)), "{}", n[CO] / dry);
    }

    /// Adiabatic flame temperature of a stoichiometric isooctane–air mixture at 298 K and 1 atm, constant pressure:
    /// about 2275 K with dissociation (the usual tables give 2266 to 2302 K), some 100 K more without.
    #[test]
    fn dissociation_lowers_the_flame_temperature() {
        let g = gas();
        let table = EquilibriumTable::of(&g);
        let y = lumps(&g, 1.0);
        let h0 = g.h(&g.fresh_mixture(1.0, 0.0), 298.15);
        let frozen = g.t_from_h(&y, h0, 2300.0);
        let (mut lo, mut hi) = (1500.0, 3000.0);
        for _ in 0..60 {
            let t = 0.5 * (lo + hi);
            let d = table.departure(1.0, t, 101_325.0);
            if g.h(&y, t) + d.u + d.r * t > h0 { hi = t } else { lo = t }
        }
        assert!((lo - 2275.0).abs() < 30.0, "{lo}");
        assert!((80.0..200.0).contains(&(frozen - lo)), "{frozen} vs {lo}");
    }

    #[test]
    fn table_interpolates_the_solution() {
        let g = gas();
        let table = EquilibriumTable::of(&g);
        for (phi, t, p) in [(1.0, 2510.0, 33e5), (0.9, 2275.0, 12e5), (1.17, 2650.0, 55e5), (1.0, 1900.0, 5e5)] {
            let n = equilibrium(phi, t, p);
            let y = lumps(&g, phi);
            let u: f64 = n.iter().zip(&SPECIES).map(|(n, s)| n * (s.0.h_r(t) - t)).sum::<f64>() * R_UNIVERSAL;
            let d = table.departure(phi, t, p);
            // Within 2 kJ/kg, for 2800 kJ/kg released by the combustion.
            assert!((g.u(&y, t) + d.u - u).abs() < 2e3, "φ {phi} {t} K: {} vs {u}", g.u(&y, t) + d.u);
            assert!((g.r(&y) + d.r - n.iter().sum::<f64>() * R_UNIVERSAL).abs() < 0.1);
        }
        // Cold lean gas: complete combustion.
        let d = table.departure(0.9, 1500.0, 5e5);
        assert!(d.u.abs() < 6e3 && d.r.abs() < 0.1, "{d:?}");
    }
}
