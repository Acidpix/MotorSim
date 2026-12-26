//! Thermal properties of the structural materials of the engine (SI).
//!
//! Source for the bulk properties: Incropera, DeWitt, Bergman, Lavine, *Fundamentals of Heat and
//! Mass Transfer*, 7th ed., Wiley 2011, Table A.1 (pure metals and alloys, property values at about
//! 300 K). Emissivities: Incropera 2011, Table A.11 and §12 (oxidised surfaces). The chosen alloys are
//! the closest tabulated representatives, not the exact grades used by manufacturers: every value is
//! approximate and marked **to verify** where the exact table entry was not checked.

use crate::units::{Density, SpecificHeat, ThermalConductivity};

/// Structural material of an engine component.
#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Material {
    /// Grey cast iron (liners, block). Representative of Incropera 2011 Table A.1 "cast iron".
    CastIron,
    /// Aluminium alloy (head, pistons). Representative of Incropera 2011 Table A.1 alloy 2024.
    AluminiumAlloy,
    /// Carbon steel (intake valves). Representative of Incropera 2011 Table A.1 AISI 1010.
    CarbonSteel,
    /// Austenitic stainless steel (exhaust valves). Representative of Incropera 2011 Table A.1 AISI 304.
    StainlessSteel,
}

impl Material {
    /// Density ρ in kg/m³.
    ///
    /// CastIron 7272, AluminiumAlloy 2770, CarbonSteel 7832, StainlessSteel 7900
    /// (Incropera 2011, Table A.1, ~300 K; values to verify against the table).
    pub fn density(self) -> Density {
        Density::new(match self {
            Material::CastIron => 7272.0,
            Material::AluminiumAlloy => 2770.0,
            Material::CarbonSteel => 7832.0,
            Material::StainlessSteel => 7900.0,
        })
    }

    /// Specific heat capacity c_p in J/(kg·K) at about 300 K.
    ///
    /// CastIron 420, AluminiumAlloy 875, CarbonSteel 434, StainlessSteel 477
    /// (Incropera 2011, Table A.1; to verify).
    pub fn specific_heat(self) -> SpecificHeat {
        SpecificHeat::new(match self {
            Material::CastIron => 420.0,
            Material::AluminiumAlloy => 875.0,
            Material::CarbonSteel => 434.0,
            Material::StainlessSteel => 477.0,
        })
    }

    /// Thermal conductivity k in W/(m·K) at about 300 K.
    ///
    /// CastIron 52, AluminiumAlloy 177, CarbonSteel 64, StainlessSteel 15
    /// (Incropera 2011, Table A.1; to verify). Conductivity of cast iron varies by roughly 10 %
    /// over the operating range, which is neglected [S].
    pub fn conductivity(self) -> ThermalConductivity {
        ThermalConductivity::new(match self {
            Material::CastIron => 52.0,
            Material::AluminiumAlloy => 177.0,
            Material::CarbonSteel => 64.0,
            Material::StainlessSteel => 15.0,
        })
    }

    /// Total hemispherical emissivity ε of an oxidised (typical in service) surface (-).
    ///
    /// CastIron 0.7, AluminiumAlloy 0.3 (oxidised, the bare polished value is much lower),
    /// CarbonSteel 0.8, StainlessSteel 0.3. Order-of-magnitude values from Incropera 2011,
    /// Table A.11 and §12.2; to verify against the table for the specific surface state.
    pub fn emissivity(self) -> f64 {
        match self {
            Material::CastIron => 0.7,
            Material::AluminiumAlloy => 0.3,
            Material::CarbonSteel => 0.8,
            Material::StainlessSteel => 0.3,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn properties_are_physical() {
        for m in [Material::CastIron, Material::AluminiumAlloy, Material::CarbonSteel, Material::StainlessSteel] {
            assert!(m.density().si() > 2000.0 && m.density().si() < 9000.0);
            assert!(m.specific_heat().si() > 300.0 && m.specific_heat().si() < 1000.0);
            assert!(m.conductivity().si() > 5.0 && m.conductivity().si() < 300.0);
            assert!(m.emissivity() > 0.0 && m.emissivity() <= 1.0);
        }
    }

    #[test]
    fn aluminium_conducts_better_than_cast_iron() {
        assert!(Material::AluminiumAlloy.conductivity().si() > Material::CastIron.conductivity().si());
    }
}
