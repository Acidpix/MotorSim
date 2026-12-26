//! Three-component gas model: fresh air, fuel vapour, stoichiometric burned gas (architecture §4.3).
//!
//! Every gas in the engine (cylinders, volumes, later pipes) is a mixture of three fixed-composition
//! "lumps":
//! * [`AIR`]: 0.21 O₂ + 0.79 N₂ by mole (argon counted as N₂) **[S]**;
//! * [`FUEL`]: fuel vapour CₓHᵧO_z;
//! * [`BURNED`]: complete stoichiometric products x CO₂ + y/2 H₂O + 3.76·a N₂ (a = x + y/4 − z/2).
//!
//! Lean or stoichiometric complete combustion is represented exactly (products = burned lump + excess air).
//! Rich combustion leaves the excess fuel unburned. In the cylinder, after the flame, the departure of the real
//! products from these lumps (dissociation, CO and H₂ of rich mixtures) comes from [`super::equilibrium`].
//!
//! Enthalpies are absolute (formation enthalpies included), so combustion is a mere conversion of
//! lumps at constant total energy. The fuel-vapour formation enthalpy is anchored on the preset's
//! lower heating value of the *liquid* fuel plus its heat of vaporization: burning 1 kg of vapour at
//! 298.15 K releases exactly `lhv + h_fg`, and 1 kg of liquid fuel entering the gas at
//! [`GasModel::fuel_h_liquid`] releases exactly `lhv` once evaporated and burned.

use crate::tf;
use crate::combustion::laminar_speed::FlameSpeedFit;

use super::equilibrium::EquilibriumTable;
use super::species::{self, molar_mass, FuelCpFit, Nasa7, R_UNIVERSAL, T_REF};
use std::sync::Arc;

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
    /// Lower heating value of the liquid fuel at 298.15 K (water as vapour), J/kg.
    pub lhv: f64,
    /// Heat of vaporization at 298.15 K, J/kg.
    pub h_fg: f64,
    /// Liquid density, kg/m³.
    pub rho_liquid: f64,
    /// Liquid specific heat, J/(kg·K) (constant **[S]**).
    pub cp_liquid: f64,
    /// Vapour specific-heat fit.
    pub cp: FuelCpFit,
    /// Flammability limits in air, fuel mole fraction (lower, upper; upper `None` if unknown).
    pub flammability: (f64, Option<f64>),
    /// Laminar burning velocity in air.
    pub flame: FlameSpeedFit,
    /// Normal boiling point, K, when the vapour pressure limits how much of the fuel the intake air can evaporate
    /// (alcohols: see [`GasModel::fuel_h_delivered`]); `None`: the gas supplies all the heat of vaporization.
    pub boiling_point: Option<f64>,
    /// Research octane number given to an engine that receives this fuel (spark ignition only).
    pub octane: f64,
}

/// A fuel in a saved engine: its key and what a preset can change; its other properties stay those of the program.
#[derive(serde::Serialize, serde::Deserialize)]
struct SavedFuel {
    key: String,
    /// Lower heating value, J/kg.
    lhv: f64,
    /// Hydrogen atoms per molecule.
    h: f64,
}

impl serde::Serialize for FuelSpec {
    fn serialize<S: serde::Serializer>(&self, s: S) -> Result<S::Ok, S::Error> {
        SavedFuel { key: Self::KEYS[self.index()].into(), lhv: self.lhv, h: self.h }.serialize(s)
    }
}

impl<'de> serde::Deserialize<'de> for FuelSpec {
    fn deserialize<D: serde::Deserializer<'de>>(d: D) -> Result<Self, D::Error> {
        let SavedFuel { key, lhv, h } = SavedFuel::deserialize(d)?;
        let fuel = Self::by_key(&key).ok_or_else(|| serde::de::Error::custom(tf!("unknown fuel '{key}'")))?;
        Ok(Self { lhv, h, ..fuel })
    }
}

impl FuelSpec {
    /// Iso-octane (2,2,4-trimethylpentane) C₈H₁₈ as gasoline surrogate (NIST Chemistry WebBook,
    /// <https://webbook.nist.gov/cgi/cbook.cgi?ID=C540841>):
    /// * LHV of the liquid 44.3 MJ/kg (Heywood 1988, Table D.4), checked against NIST: liquid heat of
    ///   combustion ΔcH° = −5461.3 kJ/mol (Prosen & Rossini 1945), minus 9 mol of water condensation at
    ///   43.99 kJ/mol, over M = 114.23 kg/kmol, gives 44.34 MJ/kg;
    /// * heat of vaporization 35.1 kJ/mol at 298 K (NIST average of 7 values) = 307 kJ/kg;
    /// * liquid c_p 238.6 J/(mol·K) at 298 K (Osborne & Ginnings 1947, via NIST) = 2089 J/(kg·K);
    /// * liquid relative density 0.69 (ICSC 0496, International Chemical Safety Cards, 1999).
    pub fn isooctane() -> Self {
        Self {
            name: "iso-octane",
            c: 8.0,
            h: 18.0,
            o: 0.0,
            lhv: 44.3e6,
            h_fg: 35.1e6 / 114.23,
            rho_liquid: 690.0,
            cp_liquid: 238.6e3 / 114.23,
            cp: species::ISOOCTANE_CP,
            // ICSC 0496: 1.1 to 6.0 % by volume.
            flammability: (0.011, Some(0.060)),
            flame: FlameSpeedFit::ISOOCTANE,
            // Pump gasoline (EN 228: at least 95), which iso-octane stands for here, not iso-octane itself (100).
            boiling_point: None,
            octane: 95.0,
        }
    }

    /// n-Dodecane C₁₂H₂₆ as diesel surrogate (NIST Chemistry WebBook,
    /// <https://webbook.nist.gov/cgi/cbook.cgi?ID=C112403>):
    /// * LHV of the liquid: ΔcH°(liquid) = −8086.0 kJ/mol (Prosen & Rossini 1945) minus the condensation
    ///   of 13 mol of water at 43.99 kJ/mol, over M = 170.34 kg/kmol: 44.11 MJ/kg;
    /// * heat of vaporization 61 kJ/mol (NIST average of 12 values) = 358 kJ/kg;
    /// * liquid c_p 375.3 J/(mol·K) at 298 K (Kumaran, Benson et al. 1984, via NIST) = 2203 J/(kg·K);
    /// * relative density 0.749 at 20 °C (safety data sheets, e.g. ChemicalBook n-dodecane SDS);
    /// * lower flammability limit 0.6 % by volume (same SDS); no checked upper limit.
    pub fn ndodecane() -> Self {
        let m = 170.34;
        Self {
            name: "n-dodecane",
            c: 12.0,
            h: 26.0,
            o: 0.0,
            lhv: (8086.0e3 - 13.0 * 43.99e3) / (m * 1e-3),
            h_fg: 61.0e6 / m,
            rho_liquid: 749.0,
            cp_liquid: 375.3e3 / m,
            cp: species::NDODECANE_CP,
            flammability: (0.006, None),
            // No spark ignition: only the combustion in the ducts uses it **[S]**.
            flame: FlameSpeedFit::ISOOCTANE,
            boiling_point: None,
            octane: 95.0,
        }
    }

    /// Gasoline without alcohol, mean molecule C₈.₂₆H₁₅.₅ (Heywood 1988, Table D.4: lower heating value 44.0 MJ/kg, heat
    /// of vaporization 305 kJ/kg, liquid c_p 2.4 kJ/(kg·K), relative density 0.72–0.78). Explosive limits 1.4 to 7.6 %
    /// (NIOSH Pocket Guide, gasoline). A preset can replace the heating value and the hydrogen/carbon ratio by those of
    /// a fuel analysis (`mixture.lower_heating_value`, `mixture.hydrogen_to_carbon`).
    pub fn gasoline() -> Self {
        Self {
            name: "gasoline",
            c: 8.26,
            h: 15.5,
            o: 0.0,
            lhv: 44.0e6,
            h_fg: 305e3,
            rho_liquid: 745.0,
            cp_liquid: 2400.0,
            cp: species::GASOLINE_CP,
            flammability: (0.014, Some(0.076)),
            flame: FlameSpeedFit::GASOLINE,
            boiling_point: None,
            octane: 95.0,
        }
    }

    /// Ethanol C₂H₅OH, anhydrous (NIST Chemistry WebBook, <https://webbook.nist.gov/cgi/cbook.cgi?ID=C64175>):
    /// * ΔcH°(liquid) = −1367.6 kJ/mol (Chao & Rossini 1965) minus 3 mol of water at 43.99 kJ/mol: 26.82 MJ/kg;
    /// * heat of vaporization 42.3 kJ/mol (average of 12 values), liquid c_p 112.4 J/(mol·K);
    /// * relative density 0.79 and explosive limits 3.1 to 27.7 % (ICSC 0044, 2018);
    /// * octane number 109 (108.6 in the reviews; the standard test is not meant for pure alcohols, ASTM D2699-24a).
    pub fn ethanol() -> Self {
        let m = 46.069;
        Self {
            name: "ethanol",
            c: 2.0,
            h: 6.0,
            o: 1.0,
            lhv: (1367.6e6 - 3.0 * 43.99e6) / m,
            h_fg: 42.3e6 / m,
            rho_liquid: 790.0,
            cp_liquid: 112.4e3 / m,
            cp: species::ETHANOL_CP,
            flammability: (0.031, Some(0.277)),
            flame: FlameSpeedFit::Ethanol,
            // NIST: 351.5 K.
            boiling_point: Some(351.5),
            octane: 109.0,
        }
    }

    /// Methanol CH₃OH (NIST Chemistry WebBook, <https://webbook.nist.gov/cgi/cbook.cgi?ID=C67561>):
    /// * ΔcH°(liquid) = −725.7 kJ/mol (Chao & Rossini 1965) minus 2 mol of water: 19.90 MJ/kg;
    /// * heat of vaporization 37.6 kJ/mol (average of 11 values), liquid c_p 81.1 J/(mol·K);
    /// * relative density 0.79 and explosive limits 6 to 50 % (ICSC 0057, 2018);
    /// * octane number 112 (research; motor 88), measured by incipient knock (SAE 892038): the standard test gives
    ///   anomalous results on it.
    pub fn methanol() -> Self {
        let m = 32.042;
        Self {
            name: "methanol",
            c: 1.0,
            h: 4.0,
            o: 1.0,
            lhv: (725.7e6 - 2.0 * 43.99e6) / m,
            h_fg: 37.6e6 / m,
            rho_liquid: 790.0,
            cp_liquid: 81.1e3 / m,
            cp: species::METHANOL_CP,
            flammability: (0.06, Some(0.50)),
            flame: FlameSpeedFit::METHANOL,
            // NIST: 337.8 K.
            boiling_point: Some(337.8),
            octane: 112.0,
        }
    }

    /// Propane C₃H₈ for liquefied petroleum gas, injected liquid (NIST Chemistry WebBook,
    /// <https://webbook.nist.gov/cgi/cbook.cgi?ID=C74986>):
    /// * ΔcH°(gas) = −2219.2 kJ/mol (Pittam & Pilcher 1972) minus 4 mol of water and the heat of vaporization:
    ///   45.97 MJ/kg of liquid;
    /// * heat of vaporization 16.25 kJ/mol (Majer & Svoboda 1985), liquid c_p 119.6 J/(mol·K) (Goodwin 1978);
    /// * relative density 0.5 and explosive limits 2.1 to 9.5 % (ICSC 0319);
    /// * octane number 110 (sources from 109 to 112, to verify).
    pub fn propane() -> Self {
        let m = 44.097;
        Self {
            name: "propane",
            c: 3.0,
            h: 8.0,
            o: 0.0,
            lhv: (2219.2e6 - 4.0 * 43.99e6 - 16.25e6) / m,
            h_fg: 16.25e6 / m,
            rho_liquid: 500.0,
            cp_liquid: 119.6e3 / m,
            cp: species::PROPANE_CP,
            flammability: (0.021, Some(0.095)),
            flame: FlameSpeedFit::PROPANE,
            boiling_point: None,
            octane: 110.0,
        }
    }

    /// Keys of `mixture.fuel` in the presets, in the order of the settings.
    pub const KEYS: [&str; 6] = ["isooctane", "ethanol", "methanol", "propane", "ndodecane", "gasoline"];

    /// Fuel of a key of [`FuelSpec::KEYS`].
    pub fn by_key(key: &str) -> Option<Self> {
        Some(match key {
            "isooctane" => Self::isooctane(),
            "ethanol" => Self::ethanol(),
            "methanol" => Self::methanol(),
            "propane" => Self::propane(),
            "ndodecane" => Self::ndodecane(),
            "gasoline" => Self::gasoline(),
            _ => return None,
        })
    }

    /// Place of the fuel in [`FuelSpec::KEYS`].
    pub fn index(&self) -> usize {
        Self::KEYS.iter().position(|k| Self::by_key(k).is_some_and(|f| f.name == self.name)).unwrap_or(0)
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
    #[cfg_attr(not(test), allow(dead_code))] // folded into `fast.fuel`; kept as the reference for tests
    fuel_h_ref: f64,
    /// Fuel definition.
    pub fuel: FuelSpec,
    /// Stoichiometric air/fuel mass ratio.
    pub afr_st: f64,
    /// Precomputed mass-specific polynomials of the lumps (fast path of `cp`, `h`, `cp_h`).
    fast: FastTables,
    /// Chemical equilibrium of the products; `None`: complete combustion.
    equilibrium: Option<Arc<EquilibriumTable>>,
}

/// Products of the combustion at a temperature and a pressure.
#[derive(Debug, Clone, Copy)]
pub struct Products {
    /// Internal energy, J/kg.
    pub u: f64,
    /// Specific heat at constant volume along the equilibrium (composition following the temperature), J/(kg·K).
    pub cv: f64,
    /// Specific gas constant, J/(kg·K).
    pub r: f64,
    /// Its derivative with respect to the temperature, J/(kg·K²).
    pub dr_dt: f64,
    /// Part of `u` that the lumps do not hold, J/kg.
    pub du: f64,
}

/// Mass-specific (per kg) polynomial coefficients of one NASA range of the AIR or BURNED lump:
/// `cp = Σ cp[k] T^k` and `h = Σ h[k] T^k` (the NASA `a6` constant is `h[0]`); the coefficients already
/// include the specific gas constant and the 1/(k+1) factors.
#[derive(Debug, Clone, Copy)]
struct RangeTab {
    cp: [f64; 5],
    /// h = h[0] + h[1] T + h[2] T² + h[3] T³ + h[4] T⁴ + h[5] T⁵.
    h: [f64; 6],
}

impl RangeTab {
    fn new(a: &[f64; 7], r: f64) -> Self {
        Self {
            cp: [r * a[0], r * a[1], r * a[2], r * a[3], r * a[4]],
            h: [r * a[5], r * a[0], r * a[1] / 2.0, r * a[2] / 3.0, r * a[3] / 4.0, r * a[4] / 5.0],
        }
    }
}

/// Precomputed tables for the mixture `cp`/`h` fast path, per temperature range, for AIR and BURNED,
/// plus the fuel-vapour fit folded into constants.
#[derive(Debug, Clone)]
struct FastTables {
    t_mid: f64,
    /// `[range][lump]` with range 0 = low, 1 = high; lump 0 = air, 1 = burned.
    tab: [[RangeTab; 2]; 2],
    fuel: FuelTab,
}

/// Fuel vapour fit in mass-specific form: cp, and h = `h_c + hp(x) + cp_lo·min(T,t_min) + cp_hi·max(T−t_max, 0)`,
/// with `x = clamp(T)/1000`.
#[derive(Debug, Clone)]
struct FuelTab {
    t_min: f64,
    t_max: f64,
    /// Fit coefficients A1..A5.
    a: [f64; 5],
    /// Antiderivative coefficients A1, A2/2, A3/3, A4/4.
    ha: [f64; 4],
    /// cp scale: cal·1000 / M_fuel (J/(kg·K) per cal/(mol·K)).
    cp_k: f64,
    /// Primitive scale: 1000·cal·1000 / M_fuel (J/kg per fit unit).
    h_k: f64,
    /// cp at `t_min` and `t_max`, J/(kg·K).
    cp_lo: f64,
    cp_hi: f64,
    /// Constant part of h, J/kg: `(h_ref − hp(t0) − cp_lo·min(T_REF, t_min)·M)/M`.
    h_c: f64,
}

impl FuelTab {
    fn new(fit: &FuelCpFit, h_ref: f64, m: f64) -> Self {
        let cp_k = CAL_J * 1000.0 / m;
        let h_k = 1000.0 * cp_k;
        let mut tab = FuelTab { t_min: fit.t_min, t_max: fit.t_max, a: fit.a, ha: [fit.a[0], fit.a[1] / 2.0, fit.a[2] / 3.0, fit.a[3] / 4.0], cp_k, h_k, cp_lo: 0.0, cp_hi: 0.0, h_c: 0.0 };
        tab.cp_lo = fit.cp_molar(fit.t_min) / m;
        tab.cp_hi = fit.cp_molar(fit.t_max) / m;
        let t0 = T_REF.clamp(fit.t_min, fit.t_max);
        tab.h_c = h_ref / m - tab.hp(t0 / 1000.0) - tab.cp_lo * T_REF.min(fit.t_min);
        tab
    }

    /// Antiderivative in `x = T/1000`, J/kg.
    #[inline]
    fn hp(&self, x: f64) -> f64 {
        let a = &self.ha;
        self.h_k * (x * (a[0] + x * (a[1] + x * (a[2] + x * a[3]))) - self.a[4] / x)
    }

    #[inline]
    fn cp(&self, t: f64) -> f64 {
        let x = t.clamp(self.t_min, self.t_max) * 1e-3;
        let a = &self.a;
        (a[0] + x * (a[1] + x * (a[2] + x * a[3])) + a[4] / (x * x)) * self.cp_k
    }

    #[inline]
    fn h(&self, t: f64) -> f64 {
        let x = t.clamp(self.t_min, self.t_max) * 1e-3;
        let mut h = self.h_c + self.hp(x) + self.cp_lo * t.min(self.t_min);
        if t > self.t_max {
            h += self.cp_hi * (t - self.t_max);
        }
        h
    }
}

/// Specific heats and enthalpies of the AIR and BURNED lumps from their coefficients `cp(lump, power)` and
/// `h(lump, power)`.
#[inline(always)]
fn lump_poly_x4(t: wide::f64x4, cp: impl Fn(usize, usize) -> wide::f64x4, h: impl Fn(usize, usize) -> wide::f64x4) -> ([wide::f64x4; 2], [wide::f64x4; 2]) {
    let t2 = t * t;
    let t4 = t2 * t2;
    let t3 = t2 * t;
    let t5 = t4 * t;
    let cp = |l: usize| cp(l, 0) + t * cp(l, 1) + t2 * (cp(l, 2) + t * cp(l, 3)) + t4 * cp(l, 4);
    let h = |l: usize| h(l, 0) + t * h(l, 1) + t2 * h(l, 2) + t3 * h(l, 3) + t4 * h(l, 4) + t5 * h(l, 5);
    ([cp(0), cp(1)], [h(0), h(1)])
}

/// Thermochemical calorie, J (same as in `species`).
const CAL_J: f64 = 4.184;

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
        // (LHV + h_fg)·M = h_fuel,vap + a·h_O2 − x·h_CO2 − y/2·h_H2O  (all at T_REF, water as vapour)
        let fuel_h_ref = (fuel.lhv + fuel.h_fg) * fuel_m + fuel.c * h(&species::CO2) + fuel.h / 2.0 * h(&species::H2O)
            - a * h(&species::O2);
        let t_mid = air.poly.t_mid;
        assert!((burned.poly.t_mid - t_mid).abs() < 1e-9, "lumps must share t_mid");
        let range = |low: bool| {
            let c = |l: &NasaLump| RangeTab::new(if low { &l.poly.low } else { &l.poly.high }, l.r);
            [c(&air), c(&burned)]
        };
        let fast = FastTables { t_mid, tab: [range(true), range(false)], fuel: FuelTab::new(&fuel.cp, fuel_h_ref, fuel_m) };
        Self { air, burned, fuel_cp: fuel.cp, fuel_r: R_UNIVERSAL / fuel_m, fuel_m, fuel_h_ref, fuel, afr_st, fast, equilibrium: None }
    }

    /// Adds the chemical equilibrium of the products (see [`super::equilibrium`]).
    pub fn with_equilibrium(mut self) -> Self {
        self.equilibrium = Some(EquilibriumTable::of(&self));
        self
    }

    /// Whether the products are at chemical equilibrium.
    pub fn has_equilibrium(&self) -> bool {
        self.equilibrium.is_some()
    }

    /// Products of lumps `y` at `t` (K) and `p` (Pa).
    #[inline]
    pub fn products(&self, y: &Composition, t: f64, p: f64) -> Products {
        let (cp, h) = self.cp_h(y, t);
        let r = self.r(y);
        let d = match &self.equilibrium {
            Some(e) => {
                let burned_fuel = y[BURNED] / (1.0 + self.afr_st);
                let air = y[AIR] + y[BURNED] - burned_fuel;
                e.departure((y[FUEL] + burned_fuel) * self.afr_st / air.max(1e-12), t, p)
            }
            None => Default::default(),
        };
        Products { u: h - r * t + d.u, cv: cp - r + d.du_dt, r: r + d.r, dr_dt: d.dr_dt, du: d.u }
    }

    /// Enthalpy the fuel brings when it enters the gas, J/kg: liquid at `t_fuel`, plus the part of its heat of
    /// vaporization that the air, at `t_air`, cannot supply.
    ///
    /// The air cools by evaporating the fuel until the vapour of a stoichiometric charge at 1 atm is saturated
    /// (Clausius–Clapeyron from the boiling point). Gasoline stays above that point. The alcohols, with two to four
    /// times its heat of vaporization and twice the fuel, reach it after a few kelvins: the rest evaporates on the
    /// hot ports, valves and cylinder walls, whose heat loss is not counted **[S]**.
    pub fn fuel_h_delivered(&self, t_fuel: f64, t_air: f64) -> f64 {
        let h = self.fuel_h_liquid(t_fuel);
        let Some(tb) = self.fuel.boiling_point else { return h };
        // Vapour mole fraction of the stoichiometric charge.
        let x = 1.0 / (1.0 + self.fuel.o2_per_mole() * (1.0 + species::AIR_N2_PER_O2));
        let t_sat = 1.0 / (1.0 / tb - x.ln() * self.fuel_r / self.fuel.h_fg);
        let from_air = self.afr_st * self.cp(&[1.0, 0.0, 0.0], t_air) * (t_air - t_sat).max(0.0);
        h + (self.fuel.h_fg - from_air).max(0.0)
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
        let f = &self.fast;
        let tab = if t < f.t_mid { &f.tab[0] } else { &f.tab[1] };
        let t2 = t * t;
        let (ca, cb) = (&tab[0].cp, &tab[1].cp);
        let pa = ca[0] + t * ca[1] + t2 * (ca[2] + t * ca[3]) + t2 * t2 * ca[4];
        let pb = cb[0] + t * cb[1] + t2 * (cb[2] + t * cb[3]) + t2 * t2 * cb[4];
        let mut cp = y[AIR] * pa + y[BURNED] * pb;
        if y[FUEL] != 0.0 {
            cp += y[FUEL] * f.fuel.cp(t);
        }
        cp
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
        let f = &self.fast;
        let tab = if t < f.t_mid { &f.tab[0] } else { &f.tab[1] };
        let mut h = y[AIR] * h_poly(&tab[0].h, t) + y[BURNED] * h_poly(&tab[1].h, t);
        if y[FUEL] != 0.0 {
            h += y[FUEL] * f.fuel.h(t);
        }
        h
    }

    /// Specific heats and absolute enthalpies of the AIR and BURNED lumps at `t`: `([cp_air, cp_burned],
    /// [h_air, h_burned])`, J/(kg·K) and J/kg. Lets a caller that needs the mixture properties of several
    /// compositions at the same temperature evaluate the polynomials once.
    #[inline]
    pub fn lump_cp_h(&self, t: f64) -> ([f64; 2], [f64; 2]) {
        let f = &self.fast;
        let tab = if t < f.t_mid { &f.tab[0] } else { &f.tab[1] };
        let t2 = t * t;
        let t4 = t2 * t2;
        let t3 = t2 * t;
        let t5 = t4 * t;
        let cp = |c: &[f64; 5]| c[0] + t * c[1] + t2 * (c[2] + t * c[3]) + t4 * c[4];
        let h = |c: &[f64; 6]| c[0] + t * c[1] + t2 * c[2] + t3 * c[3] + t4 * c[4] + t5 * c[5];
        ([cp(&tab[0].cp), cp(&tab[1].cp)], [h(&tab[0].h), h(&tab[1].h)])
    }

    /// [`GasModel::lump_cp_h`] of four temperatures, operation for operation (bit-identical); lanes on
    /// both sides of the polynomial boundary take the coefficients of their own range.
    #[inline]
    pub fn lump_cp_h_x4(&self, t: wide::f64x4) -> ([wide::f64x4; 2], [wide::f64x4; 2]) {
        use wide::{f64x4, CmpLt};
        let f = &self.fast;
        let low = t.cmp_lt(f64x4::splat(f.t_mid));
        match low.move_mask() {
            0b1111 => lump_poly_x4(t, |l, k| f64x4::splat(f.tab[0][l].cp[k]), |l, k| f64x4::splat(f.tab[0][l].h[k])),
            0 => lump_poly_x4(t, |l, k| f64x4::splat(f.tab[1][l].cp[k]), |l, k| f64x4::splat(f.tab[1][l].h[k])),
            _ => {
                let mix = |a: f64, b: f64| low.blend(f64x4::splat(a), f64x4::splat(b));
                lump_poly_x4(t, |l, k| mix(f.tab[0][l].cp[k], f.tab[1][l].cp[k]), |l, k| mix(f.tab[0][l].h[k], f.tab[1][l].h[k]))
            }
        }
    }

    /// `(fuel_cp, fuel_h)` of four temperatures, operation for operation (bit-identical).
    #[inline]
    pub fn fuel_cp_h_x4(&self, t: wide::f64x4) -> (wide::f64x4, wide::f64x4) {
        use wide::{f64x4, CmpGt, CmpLt};
        let fu = &self.fast.fuel;
        let k = f64x4::splat;
        // f64::clamp: below the minimum → minimum, then above the maximum → maximum.
        let lo = t.cmp_lt(k(fu.t_min)).blend(k(fu.t_min), t);
        let tc = lo.cmp_gt(k(fu.t_max)).blend(k(fu.t_max), lo);
        let x = tc * k(1e-3);
        let a = &fu.a;
        let cp = (k(a[0]) + x * (k(a[1]) + x * (k(a[2]) + x * k(a[3]))) + k(a[4]) / (x * x)) * k(fu.cp_k);
        let ha = &fu.ha;
        let hp = k(fu.h_k) * (x * (k(ha[0]) + x * (k(ha[1]) + x * (k(ha[2]) + x * k(ha[3])))) - k(a[4]) / x);
        let tmin = t.cmp_lt(k(fu.t_min)).blend(t, k(fu.t_min));
        let h = k(fu.h_c) + hp + k(fu.cp_lo) * tmin;
        let above = t.cmp_gt(k(fu.t_max));
        let h = above.blend(h + k(fu.cp_hi) * (t - k(fu.t_max)), h);
        (cp, h)
    }

    /// Specific heat of the fuel vapour lump at `t`, J/(kg·K).
    #[inline]
    pub fn fuel_cp(&self, t: f64) -> f64 {
        self.fast.fuel.cp(t)
    }

    /// Absolute specific enthalpy of the fuel vapour lump at `t`, J/kg.
    #[inline]
    pub fn fuel_h(&self, t: f64) -> f64 {
        self.fast.fuel.h(t)
    }

    /// `(cp, h)` of the mixture at once (shared range selection and powers of `t`).
    #[inline]
    pub fn cp_h(&self, y: &Composition, t: f64) -> (f64, f64) {
        let f = &self.fast;
        let tab = if t < f.t_mid { &f.tab[0] } else { &f.tab[1] };
        let t2 = t * t;
        let t4 = t2 * t2;
        let (ca, cb) = (&tab[0].cp, &tab[1].cp);
        let pa = ca[0] + t * ca[1] + t2 * (ca[2] + t * ca[3]) + t4 * ca[4];
        let pb = cb[0] + t * cb[1] + t2 * (cb[2] + t * cb[3]) + t4 * cb[4];
        let t3 = t2 * t;
        let t5 = t4 * t;
        let (ha, hb) = (&tab[0].h, &tab[1].h);
        let qa = ha[0] + t * ha[1] + t2 * ha[2] + t3 * ha[3] + t4 * ha[4] + t5 * ha[5];
        let qb = hb[0] + t * hb[1] + t2 * hb[2] + t3 * hb[3] + t4 * hb[4] + t5 * hb[5];
        let mut cp = y[AIR] * pa + y[BURNED] * pb;
        let mut h = y[AIR] * qa + y[BURNED] * qb;
        if y[FUEL] != 0.0 {
            cp += y[FUEL] * f.fuel.cp(t);
            h += y[FUEL] * f.fuel.h(t);
        }
        (cp, h)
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

    /// Absolute specific enthalpy of liquid fuel at `t` (K), J/kg: the vapour enthalpy at 298.15 K minus
    /// the heat of vaporization, plus the liquid sensible heat (constant `c_p` **[S]**). Liquid fuel
    /// added to a gas at this enthalpy evaporates at once **[S]** and cools the gas by exactly the heat
    /// of vaporization.
    pub fn fuel_h_liquid(&self, t: f64) -> f64 {
        self.fuel_h(T_REF) - self.fuel.h_fg + self.fuel.cp_liquid * (t - T_REF)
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

/// `Σ c[k] T^k` for the six enthalpy coefficients (pairwise form, short dependency chains).
#[inline]
fn h_poly(c: &[f64; 6], t: f64) -> f64 {
    let t2 = t * t;
    (c[0] + t * c[1]) + t2 * ((c[2] + t * c[3]) + t2 * (c[4] + t * c[5]))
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
    fn ndodecane_properties() {
        let f = FuelSpec::ndodecane();
        assert!((f.lhv - 44.11e6).abs() < 0.01e6, "{}", f.lhv);
        assert!((f.molar_mass() - 170.34).abs() < 0.05);
        let g = GasModel::new(f);
        // Stoichiometric air/fuel ratio of C12H26: 18.5 mol O2 → 14.9.
        assert!((g.afr_st - 14.94).abs() < 0.05, "{}", g.afr_st);
    }

    #[test]
    fn alternative_fuels_match_their_references() {
        // Stoichiometric air/fuel ratios (Heywood 1988, Table D.4: 9.00, 6.47, 15.67) and vapour c_p at 500 K
        // (NIST: 95.78, 59.70, 112.59 J/(mol·K)).
        for (f, m, lhv, afr, cp) in [(FuelSpec::ethanol(), 46.07, 26.8e6, 9.0, 95.78), (FuelSpec::methanol(), 32.04, 19.9e6, 6.47, 59.70), (FuelSpec::propane(), 44.10, 46.0e6, 15.67, 112.59)] {
            assert!((f.molar_mass() - m).abs() < 0.01, "{}", f.name);
            assert!((f.lhv / lhv - 1.0).abs() < 0.005, "{}: {}", f.name, f.lhv);
            assert!((f.cp.cp_molar(500.0) / 1e3 / cp - 1.0).abs() < 0.004, "{}", f.name);
            let g = GasModel::new(f);
            assert!((g.afr_st / afr - 1.0).abs() < 0.01, "{}: {}", g.fuel.name, g.afr_st);
        }
        // Methanol vapour at 20 °C: 12.9 kPa (ICSC 0057), about the 12.3 % of a stoichiometric charge: the air cools by
        // a few kelvins only, instead of 180.
        let g = GasModel::new(FuelSpec::methanol());
        let kept = 1.0 - (g.fuel_h_delivered(298.15, 298.15) - g.fuel_h_liquid(298.15)) / g.fuel.h_fg;
        assert!((0.01..0.08).contains(&kept), "{kept}");
        for (i, k) in FuelSpec::KEYS.iter().enumerate() {
            assert_eq!(FuelSpec::by_key(k).unwrap().index(), i);
        }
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
        // Vapour fuel releases LHV + h_fg; liquid fuel (evaporated by the gas) releases the LHV.
        assert!((dh - g.fuel.lhv - g.fuel.h_fg).abs() / g.fuel.lhv < 1e-12);
        let dh_liquid = g.h(&[1.0, 0.0, 0.0], T_REF) * g.afr_st + g.fuel_h_liquid(T_REF) - g.h(&y1, T_REF) * mt;
        assert!((dh_liquid - g.fuel.lhv).abs() / g.fuel.lhv < 1e-12);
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
    fn fast_tables_match_reference_polynomials() {
        let g = model();
        let rel = |a: f64, b: f64| ((a - b) / b).abs();
        for y in [[1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.7, 0.05, 0.25], [0.2, 0.6, 0.2]] {
            for t in [150.0, 298.15, 500.0, 999.9, 1000.0, 1200.0, 1500.0, 1700.0, 2800.0, 4000.0] {
                let cp = y[AIR] * g.air.poly.cp_r(t) * g.air.r
                    + y[FUEL] * g.fuel_cp.cp_molar(t) / g.fuel_m
                    + y[BURNED] * g.burned.poly.cp_r(t) * g.burned.r;
                let h = y[AIR] * g.air.poly.h_r(t) * g.air.r
                    + y[FUEL] * (g.fuel_h_ref + g.fuel_cp.dh_molar(t)) / g.fuel_m
                    + y[BURNED] * g.burned.poly.h_r(t) * g.burned.r;
                assert!(rel(g.cp(&y, t), cp) < 1e-12, "cp {y:?} {t}");
                assert!(rel(g.h(&y, t), h) < 1e-12 || (g.h(&y, t) - h).abs() < 1e-6, "h {y:?} {t}");
                let (c2, h2) = g.cp_h(&y, t);
                assert!(rel(c2, cp) < 1e-12 && (h2 - h).abs() < 1e-9 * h.abs().max(1e5));
            }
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
