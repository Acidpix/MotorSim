//! Flammability limits of the fuel–air mixture [SE].
//!
//! A mixture whose unburned part lies outside the flammability limits cannot sustain a flame: at the
//! spark the charge is not lit (misfire, architecture §23.3), and a flame front in a duct dies when it
//! reaches such a mixture (§23.4).
//!
//! Limits of iso-octane in air at 25 °C and 1 atm: 1.1 to 6.0 % fuel by volume (ICSC 0496,
//! International Chemical Safety Cards, 2,2,4-trimethylpentane, 1999). They are converted to
//! equivalence ratios with the stoichiometric fuel mole fraction of the fuel (φ ≈ 0.66 and 3.8 for
//! iso-octane). The limits are held constant **[S]**: their widening with temperature and their
//! narrowing by inert diluent are not represented here (diluted mixtures are handled through the
//! dilution term of the laminar flame speed, see [`super::laminar_speed`]).

use crate::thermo::mixture::{Composition, GasModel, AIR, FUEL};
use crate::thermo::species::AIR_N2_PER_O2;

/// Lower flammability limit of iso-octane in air, fuel mole fraction (ICSC 0496: 1.1 vol %).
pub const ISOOCTANE_LFL: f64 = 0.011;
/// Upper flammability limit of iso-octane in air, fuel mole fraction (ICSC 0496: 6.0 vol %).
pub const ISOOCTANE_UFL: f64 = 0.060;

/// Equivalence ratio of a fuel–air mixture of fuel mole fraction `x_fuel`.
pub fn phi_of_mole_fraction(gas: &GasModel, x_fuel: f64) -> f64 {
    // Stoichiometric fuel/air mole ratio: 1 mol of fuel per a mol of O2, each with 3.76 mol of N2.
    let n_st = 1.0 / (gas.fuel.o2_per_mole() * (1.0 + AIR_N2_PER_O2));
    x_fuel / (1.0 - x_fuel) / n_st
}

/// Flammable range of equivalence ratio `(lean, rich)` of the fuel of `gas` in air (rich limit
/// infinite when the fuel has no checked upper limit).
pub fn phi_limits(gas: &GasModel) -> (f64, f64) {
    let (lfl, ufl) = gas.fuel.flammability;
    (phi_of_mole_fraction(gas, lfl), ufl.map(|u| phi_of_mole_fraction(gas, u)).unwrap_or(f64::INFINITY))
}

/// Whether the unburned fuel–air part of composition `y` is within `limits` (equivalence ratios).
/// A gas with no fuel or no air is not flammable.
pub fn is_flammable(gas: &GasModel, y: &Composition, limits: (f64, f64)) -> bool {
    if y[FUEL] <= 0.0 || y[AIR] <= 0.0 {
        return false;
    }
    let phi = gas.phi(y);
    phi >= limits.0 && phi <= limits.1
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::thermo::mixture::FuelSpec;

    #[test]
    fn isooctane_limits_in_equivalence_ratio() {
        let g = GasModel::new(FuelSpec::isooctane());
        let (lean, rich) = phi_limits(&g);
        // Stoichiometric iso-octane: 1 / (1 + 12.5·4.76) = 1.653 % by volume.
        assert!((phi_of_mole_fraction(&g, 1.0 / (1.0 + 12.5 * (1.0 + AIR_N2_PER_O2))) - 1.0).abs() < 1e-12);
        assert!((lean - 0.662).abs() < 0.005, "lean {lean}");
        assert!((rich - 3.80).abs() < 0.02, "rich {rich}");
        assert!(is_flammable(&g, &g.fresh_mixture(1.0, 0.1), (lean, rich)));
        assert!(!is_flammable(&g, &g.fresh_mixture(0.6, 0.0), (lean, rich)));
        assert!(!is_flammable(&g, &[0.0, 0.1, 0.9], (lean, rich)));
    }
}
