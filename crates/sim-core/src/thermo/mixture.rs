//! Three-component gas model: fresh air, fuel vapour, stoichiometric burned gas (architecture §4.3).
//!
//! Every gas in the engine (cylinders, volumes, later pipes) is a mixture of three fixed-composition
//! "lumps":
//! * [`AIR`]: 0.21 O₂ + 0.79 N₂ by mole (argon counted as N₂) **[S]**;
//! * [`FUEL`]: fuel vapour CₓHᵧO_z;
//! * [`BURNED`]: complete stoichiometric products x CO₂ + y/2 H₂O + 3.76·a N₂ (a = x + y/4 − z/2).
//!
//! Lean or stoichiometric combustion is represented exactly (products = burned lump + excess air).
//! Rich combustion leaves the excess fuel unburned; CO/H₂ are not represented **[S]**. Dissociation is
//! neglected **[S]** (peak temperatures overestimated by ~100–200 K, Heywood 1988 §4.9).
//!
//! Enthalpies are absolute (formation enthalpies included), so combustion is a mere conversion of
//! lumps at constant total energy. The fuel's formation enthalpy is anchored on the preset's lower
//! heating value: the energy released by burning 1 kg of fuel at 298.15 K is exactly `lhv`.

use super::species::{self, molar_mass, FuelCpFit, Nasa7, R_UNIVERSAL, T_REF};

/// Index of the fresh-air lump.
pub const AIR: usize = 0;
/// Index of the fuel-vapour lump.
pub const FUEL: usize = 1;
/// Index of the stoichiometric burned-gas lump.
pub const BURNED: usize = 2;
/// Number of lumps.
pub const N_LUMPS: usize = 3;

/// Masses (kg) or mass fractions (-) of the three lumps, indexed by [`AIR`], [`FUEL`], [`BURNED`].
pub type Composition = [f64; N_LUMPS];

/// Fuel definition.
#[derive(Debug, Clone, PartialEq)]
pub struct FuelSpec {
    /// Display name.
    pub name: &'static str,
    /// Carbon atoms per molecule.
    pub c: f64,
    /// Hydrogen atoms per molecule.
    pub h: f64,
    /// Oxygen atoms per molecule.
    pub o: f64,
    /// Lower heating value, J/kg.
    pub lhv: f64,
    /// Vapour specific-heat fit.
    pub cp: FuelCpFit,
}

impl FuelSpec {
    /// Iso-octane C₈H₁₈ as gasoline surrogate. LHV = 44.3 MJ/kg (Heywood 1988, Table D.4, to verify).
    pub fn isooctane() -> Self {
        Self { name: "iso-octane", c: 8.0, h: 18.0, o: 0.0, lhv: 44.3e6, cp: species::ISOOCTANE_CP }
    }

    /// Molar mass, kg/kmol.
    pub fn molar_mass(&self) -> f64 {
        use species::atomic_mass as am;
        self.c * am::C + self.h * am::H + self.o * am::O
    }

    /// O₂ moles needed per mole of fuel for complete combustion: a = x + y/4 − z/2.
    pub fn o2_per_mole(&self) -> f64 {
        self.c + self.h / 4.0 - self.o / 2.0
    }
}

#[derive(Debug, Clone)]
struct NasaLump {
    poly: Nasa7,
    /// Specific gas constant, J/(kg·K).
    r: f64,
}

impl NasaLump {
    fn new(parts: &[(f64, Nasa7, f64)]) -> Self {
        let n: f64 = parts.iter().map(|p| p.0).sum();
        let m: f64 = parts.iter().map(|p| p.0 * p.2).sum::<f64>() / n;
        let poly = Nasa7::combine(&parts.iter().map(|p| (p.0 / n, p.1)).collect::<Vec<_>>());
        Self { poly, r: R_UNIVERSAL / m }
    }
}

/// Thermodynamic model of the three-lump gas for a given fuel.
#[derive(Debug, Clone)]
pub struct GasModel {
    air: NasaLump,
    burned: NasaLump,
    fuel_cp: FuelCpFit,
    fuel_r: f64,
    fuel_m: f64,
    /// Absolute molar enthalpy of fuel vapour at T_REF, J/kmol (anchored on the LHV).
    fuel_h_ref: f64,
    /// Fuel definition.
    pub fuel: FuelSpec,
    /// Stoichiometric air/fuel mass ratio.
    pub afr_st: f64,
}

impl GasModel {
    /// Builds the model for a fuel.
    pub fn new(fuel: FuelSpec) -> Self {
        let a = fuel.o2_per_mole();
        let air = NasaLump::new(&[
            (1.0, species::O2, molar_mass::O2),
            (species::AIR_N2_PER_O2, species::N2, molar_mass::N2),
        ]);
        let burned = NasaLump::new(&[
            (fuel.c, species::CO2, molar_mass::CO2),
            (fuel.h / 2.0, species::H2O, molar_mass::H2O),
            (species::AIR_N2_PER_O2 * a, species::N2, molar_mass::N2),
        ]);
        let fuel_m = fuel.molar_mass();
        let air_m = molar_mass::O2 + species::AIR_N2_PER_O2 * molar_mass::N2; // per kmol O2
        let afr_st = a * air_m / fuel_m;
        let h = |p: &Nasa7| p.h_r(T_REF) * R_UNIVERSAL;
        // LHV·M = h_fuel + a·h_O2 − x·h_CO2 − y/2·h_H2O  (all at T_REF, water as vapour)
        let fuel_h_ref = fuel.lhv * fuel_m + fuel.c * h(&species::CO2) + fuel.h / 2.0 * h(&species::H2O)
            - a * h(&species::O2);
        Self { air, burned, fuel_cp: fuel.cp, fuel_r: R_UNIVERSAL / fuel_m, fuel_m, fuel_h_ref, fuel, afr_st }
    }

    /// Specific gas constants of the lumps, J/(kg·K).
    #[inline]
    pub fn lump_r(&self) -> Composition {
        [self.air.r, self.fuel_r, self.burned.r]
    }

    /// Specific gas constant of a mixture of mass fractions `y`, J/(kg·K).
    #[inline]
    pub fn r(&self, y: &Composition) -> f64 {
        y[AIR] * self.air.r + y[FUEL] * self.fuel_r + y[BURNED] * self.burned.r
    }

    /// Specific heat at constant pressure, J/(kg·K).
    #[inline]
    pub fn cp(&self, y: &Composition, t: f64) -> f64 {
        y[AIR] * self.air.poly.cp_r(t) * self.air.r
            + y[FUEL] * self.fuel_cp.cp_molar(t) / self.fuel_m
            + y[BURNED] * self.burned.poly.cp_r(t) * self.burned.r
    }

    /// Specific heat at constant volume, J/(kg·K).
    #[inline]
    pub fn cv(&self, y: &Composition, t: f64) -> f64 {
        self.cp(y, t) - self.r(y)
    }

    /// Ratio of specific heats.
    #[inline]
    pub fn gamma(&self, y: &Composition, t: f64) -> f64 {
        let cp = self.cp(y, t);
        cp / (cp - self.r(y))
    }

    /// Absolute specific enthalpy (formation included), J/kg.
    #[inline]
    pub fn h(&self, y: &Composition, t: f64) -> f64 {
        y[AIR] * self.air.poly.h_r(t) * self.air.r
            + y[FUEL] * (self.fuel_h_ref + self.fuel_cp.dh_molar(t)) / self.fuel_m
            + y[BURNED] * self.burned.poly.h_r(t) * self.burned.r
    }

    /// Absolute specific internal energy u = h − R·T, J/kg.
    #[inline]
    pub fn u(&self, y: &Composition, t: f64) -> f64 {
        self.h(y, t) - self.r(y) * t
    }

    /// Specific standard-state entropy at the reference pressure, without mixing entropy, J/(kg·K).
    /// Only differences at frozen composition are meaningful (the fuel entropy offset is arbitrary).
    #[inline]
    pub fn s0(&self, y: &Composition, t: f64) -> f64 {
        y[AIR] * self.air.poly.s_r(t) * self.air.r
            + y[FUEL] * self.fuel_cp.ds_molar(t) / self.fuel_m
            + y[BURNED] * self.burned.poly.s_r(t) * self.burned.r
    }

    /// Temperature from specific internal energy (Newton iteration from `guess`).
    pub fn t_from_u(&self, y: &Composition, u: f64, guess: f64) -> f64 {
        self.invert(y, u, guess, |s, y, t| s.u(y, t), |s, y, t| s.cv(y, t))
    }

    /// Temperature from specific enthalpy (Newton iteration from `guess`).
    pub fn t_from_h(&self, y: &Composition, h: f64, guess: f64) -> f64 {
        self.invert(y, h, guess, |s, y, t| s.h(y, t), |s, y, t| s.cp(y, t))
    }

    fn invert(
        &self,
        y: &Composition,
        target: f64,
        guess: f64,
        f: impl Fn(&Self, &Composition, f64) -> f64,
        df: impl Fn(&Self, &Composition, f64) -> f64,
    ) -> f64 {
        let mut t = guess.clamp(150.0, 6000.0);
        for _ in 0..50 {
            let dt = (f(self, y, t) - target) / df(self, y, t);
            t = (t - dt).clamp(100.0, 8000.0);
            if dt.abs() < 1e-10 * t {
                break;
            }
        }
        t
    }

    /// Mass fractions of a fresh charge of equivalence ratio `phi` diluted by a mass fraction
    /// `residual` of stoichiometric burned gas.
    pub fn fresh_mixture(&self, phi: f64, residual: f64) -> Composition {
        let fuel_per_air = phi / self.afr_st;
        let fresh = 1.0 - residual;
        [fresh / (1.0 + fuel_per_air), fresh * fuel_per_air / (1.0 + fuel_per_air), residual]
    }

    /// Fuel/air equivalence ratio of the unburned part of a composition (∞ if there is no air).
    pub fn phi(&self, y: &Composition) -> f64 {
        if y[AIR] <= 0.0 { f64::INFINITY } else { y[FUEL] / y[AIR] * self.afr_st }
    }

    /// Complete combustion of a parcel (masses, kg): fuel burns with the available air.
    /// Total mass is conserved; energy is conserved by construction of the absolute enthalpies.
    pub fn burn(&self, m: &Composition) -> Composition {
        let fuel_burned = m[FUEL].min(m[AIR] / self.afr_st).max(0.0);
        [m[AIR] - fuel_burned * self.afr_st, m[FUEL] - fuel_burned, m[BURNED] + fuel_burned * (1.0 + self.afr_st)]
    }
}

/// Mass fractions from masses (all zero if the total is zero).
#[inline]
pub fn fractions(m: &Composition) -> Composition {
    let s = m[0] + m[1] + m[2];
    if s > 0.0 { [m[0] / s, m[1] / s, m[2] / s] } else { [0.0; 3] }
}

/// Total mass of a composition.
#[inline]
pub fn total(m: &Composition) -> f64 {
    m[0] + m[1] + m[2]
}

#[cfg(test)]
mod tests {
    use super::*;

    fn model() -> GasModel {
        GasModel::new(FuelSpec::isooctane())
    }

    #[test]
    fn stoichiometric_ratio() {
        // Heywood 1988 App. D: (A/F)s = 15.13 for iso-octane with real air (incl. argon); our argon-free air gives ~15.04.
        let g = model();
        assert!((g.afr_st - 15.1).abs() < 0.15, "{}", g.afr_st);
    }

    #[test]
    fn air_properties() {
        let g = model();
        let y = [1.0, 0.0, 0.0];
        assert!((g.r(&y) - 287.0).abs() < 2.0);
        assert!((g.gamma(&y, 300.0) - 1.400).abs() < 0.003);
        assert!((g.cp(&y, 300.0) - 1005.0).abs() < 10.0);
    }

    #[test]
    fn combustion_releases_lhv() {
        let g = model();
        let m = [g.afr_st, 1.0, 0.0];
        let y0 = fractions(&m);
        let p = g.burn(&m);
        let y1 = fractions(&p);
        let mt = total(&m);
        let dh = (g.h(&y0, T_REF) - g.h(&y1, T_REF)) * mt;
        assert!((dh - g.fuel.lhv).abs() / g.fuel.lhv < 1e-12);
        assert!((total(&p) - mt).abs() < 1e-12);
        assert!(p[FUEL].abs() < 1e-12 && p[AIR].abs() < 1e-9);
    }

    #[test]
    fn adiabatic_flame_temperature_is_plausible() {
        // Constant-pressure adiabatic flame temperature of stoichiometric iso-octane/air from 298 K is
        // ~2270 K with dissociation (Heywood fig. 3-x); without dissociation it is higher, ~2350-2400 K.
        let g = model();
        let y0 = g.fresh_mixture(1.0, 0.0);
        let y1 = fractions(&g.burn(&y0));
        let t = g.t_from_h(&y1, g.h(&y0, 298.15), 2000.0);
        assert!(t > 2250.0 && t < 2450.0, "{t}");
    }

    #[test]
    fn inversions() {
        let g = model();
        let y = [0.7, 0.05, 0.25];
        for t in [250.0, 800.0, 1500.0, 2800.0] {
            assert!((g.t_from_u(&y, g.u(&y, t), 1000.0) - t).abs() < 1e-6);
            assert!((g.t_from_h(&y, g.h(&y, t), 600.0) - t).abs() < 1e-6);
        }
    }

    #[test]
    fn fresh_mixture_phi() {
        let g = model();
        let y = g.fresh_mixture(0.9, 0.1);
        assert!((g.phi(&y) - 0.9).abs() < 1e-12);
        assert!((total(&y) - 1.0).abs() < 1e-12);
    }
}
