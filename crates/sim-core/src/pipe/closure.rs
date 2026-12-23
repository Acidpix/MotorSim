//! Wall friction factors and gas-side heat transfer coefficients of the pipe (architecture §7.1).

use super::{FrictionModel, WallHeatModel};
use crate::thermal::convection::{colburn_h, dittus_boelter, nusselt_to_h};

/// Reynolds number below which the flow is treated as laminar **[S]** (pipe transition, Incropera 2011 §8.4).
pub(super) const RE_LAMINAR_LIMIT: f64 = 2300.0;

/// Blasius (1913) Fanning friction factor, `f = 0.0791 Re^−0.25` for turbulent flow, `16/Re` below
/// [`RE_LAMINAR_LIMIT`] (Winterbone and Pearson 2000, §2.4). Valid roughly for 4·10³ ≤ Re ≤ 10⁵ **[SE]**.
pub(super) fn blasius(re: f64) -> f64 {
    if re < RE_LAMINAR_LIMIT {
        16.0 / re.max(1.0)
    } else {
        0.0791 * re.powf(-0.25)
    }
}

/// Fanning friction factor of the selected model; zero for [`FrictionModel::Inviscid`].
/// Haaland (1983): `1/√f_D = −1.8 log10[(ε/D/3.7)^1.11 + 6.9/Re]`, Fanning `f = f_D/4` **[SE]**.
pub(super) fn fanning_friction(model: &FrictionModel, re: f64, d: f64) -> f64 {
    match *model {
        FrictionModel::Inviscid => 0.0,
        FrictionModel::Blasius => blasius(re),
        FrictionModel::Haaland { roughness } => {
            if re < RE_LAMINAR_LIMIT {
                16.0 / re.max(1.0)
            } else {
                let term = (roughness / d / 3.7).powf(1.11) + 6.9 / re;
                let x = -1.8 * term.log10();
                0.25 / (x * x)
            }
        }
    }
}

/// Local gas state needed by the gas-side heat transfer models.
pub(super) struct GasSide {
    /// Density, kg/m³.
    pub rho: f64,
    /// Speed magnitude, m/s.
    pub speed: f64,
    /// Local diameter, m.
    pub d: f64,
    /// Reynolds number based on `d` (-).
    pub re: f64,
    /// Specific heat at constant pressure, J/(kg·K).
    pub cp: f64,
    /// Prandtl number (-).
    pub pr: f64,
    /// Thermal conductivity of the gas, W/(m·K).
    pub k: f64,
    /// Fanning friction factor used by the Colburn analogy (-).
    pub f: f64,
    /// Gas temperature, K.
    pub t_gas: f64,
}

/// Gas-side convective coefficient h, W/(m²·K) (architecture §6.4, §7.1).
pub(super) fn gas_side_h(model: &WallHeatModel, g: &GasSide, t_wall: f64) -> f64 {
    match *model {
        WallHeatModel::Adiabatic => 0.0,
        WallHeatModel::Constant { h } => h,
        // Colburn analogy h = (f/2) ρ|u| c_p Pr^−2/3 (Colburn 1933) [SE]; the constants are those of
        // `thermal::convection::colburn_h`.
        WallHeatModel::Colburn => colburn_h(g.f, g.rho, g.speed, g.cp, g.pr),
        // STAND-IN [SE], to verify: the Caton and Heywood (1981, Int. J. Heat Mass Transfer 24) port
        // correlation could not be checked against the primary source; Dittus-Boelter (Incropera 2011,
        // eq. 8.60, heated/cooled exponent) is used instead, with the same Nu k/D conversion.
        WallHeatModel::CatonHeywood => {
            if g.re <= 0.0 {
                0.0
            } else {
                nusselt_to_h(dittus_boelter(g.re, g.pr, t_wall > g.t_gas), g.k, g.d)
            }
        }
    }
}
