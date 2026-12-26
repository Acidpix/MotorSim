//! Bargende (1991) in-cylinder heat transfer coefficient of spark-ignition engines, valves closed **[SE]**.
//!
//! `h = 253.5 V^−0.073 p^0.78 T_m^−0.477 w^0.78 Δ`, with `V` in m³, `p` in bar, `T_m = (T_g + T_w)/2` in K and the result
//! in W/(m²·K).
//!
//! - Gas velocity `w = ½ √(8k/3 + c²)`: turbulent kinetic energy `k` of the charge and speed `c` of the piston at that
//!   instant. Woschni has the pressure rise of the combustion instead, which stands for the turbulence it makes.
//! - Combustion term `Δ = B²`, where `B` is the heat flux of the two zones, each weighted by its share of the volume, over
//!   that of a gas at the mean temperature (see [`zone_factor`]).
//!
//! M. Bargende, "Ein Gleichungsansatz zur Berechnung der instationären Wandwärmeverluste im Hochdruckteil von Ottomotoren",
//! TU Darmstadt, 1991. The equations are those given by a TU Delft thesis ("Heat Transfer Model Exploration in Marine Lean
//! Burn Spark Ignition Engines", eqs. 3.9 to 3.15) and by the lectures of the University of Rostock (*Motorthermodynamik* 5).
//! Against the surface heat fluxes measured by Emmrich (thesis, University of Stuttgart, 2010, §7.4) with a homogeneous
//! combustion, the total heat is 3 % off with this law, 8 % with Hohenberg's and 12 % with Woschni's.
//!
//! Simplifications **[S]**: `k` is that of the in-cylinder model of this program (architecture §38), not that of the source; the
//! source adds 30 % of the area of the top land to that of the chamber, which is not done here.

use crate::engine::config::CombustionKind;

/// Laws of the wall heat transfer while the valves are closed.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub enum WallHeatLaw {
    /// [`h`], for spark ignition.
    #[default]
    Bargende,
    /// [`hohenberg`], identified on diesel engines and widely used for both.
    Hohenberg,
    /// [`super::woschni::Woschni`], for every engine; the only one used while a valve is open.
    Woschni,
}

impl WallHeatLaw {
    /// Every law, its key in a preset file, its name and year.
    pub const ALL: [(Self, &'static str, &'static str); 3] =
        [(Self::Bargende, "bargende", "Bargende 1991"), (Self::Woschni, "woschni", "Woschni 1967"), (Self::Hohenberg, "hohenberg", "Hohenberg 1979")];

    /// Default law of a type of combustion.
    pub fn of(combustion: CombustionKind) -> Self {
        if combustion == CombustionKind::Diesel { Self::Woschni } else { Self::Bargende }
    }
}

/// Heat flux of the two zones over that of a gas at the mean temperature `t_g` (K): `B = Σ (V_i/V) (T_i − T_w)/(T_g − T_w)`.
/// `burned`: share of the volume taken by the burned gas, at `t_b`; the rest is at `t_u`.
pub fn zone_factor(burned: f64, t_b: f64, t_u: f64, t_g: f64, t_w: f64) -> f64 {
    let mean = t_g - t_w;
    // Same temperature as the wall: no heat either way.
    if mean.abs() < 1.0 {
        return 1.0;
    }
    ((burned * (t_b - t_w) + (1.0 - burned) * (t_u - t_w)) / mean).clamp(1.0, 3.0)
}

/// Heat transfer coefficient without its combustion term, W/(m²·K). SI inputs: volume `v`, pressure `p`, gas and wall
/// temperatures `t_g` and `t_w`, turbulent kinetic energy `k` (m²/s²), speed of the piston at this instant `piston_speed`.
pub fn h(v: f64, p: f64, t_g: f64, t_w: f64, k: f64, piston_speed: f64) -> f64 {
    let w = 0.5 * (8.0 / 3.0 * k + piston_speed * piston_speed).sqrt();
    if w <= 0.0 {
        return 0.0;
    }
    253.5 * (-0.073 * v.ln() + 0.78 * (p * 1e-5 * w).ln() - 0.477 * (0.5 * (t_g + t_w)).ln()).exp()
}

/// Hohenberg (SAE 790825, 1979): `h = 130 V^−0.06 p^0.8 T_g^−0.4 (S̄p + 1.4)^0.8` with `V` in m³, `p` in bar, `T_g` in K and
/// the mean piston speed `S̄p` in m/s, W/(m²·K). SI inputs.
pub fn hohenberg(v: f64, p: f64, t_g: f64, mean_piston_speed: f64) -> f64 {
    130.0 * (-0.06 * v.ln() + 0.8 * (p * 1e-5 * (mean_piston_speed + 1.4)).ln() - 0.4 * t_g.ln()).exp()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Hand computation: 50 cm³, 40 bar, 2000 K on 450 K, k = 12 m²/s², piston at 3 m/s.
    #[test]
    fn hand_value() {
        let w = 0.5 * (32.0f64 + 9.0).sqrt();
        let expected = 253.5 * 50e-6f64.powf(-0.073) * 40f64.powf(0.78) * 1225f64.powf(-0.477) * w.powf(0.78);
        let got = h(50e-6, 40e5, 2000.0, 450.0, 12.0, 3.0);
        assert!((got / expected - 1.0).abs() < 1e-12);
        assert!((got - 773.0).abs() < 8.0, "{got}");
        assert_eq!(h(50e-6, 40e5, 2000.0, 450.0, 0.0, 0.0), 0.0);
        let expected = 130.0 * 50e-6f64.powf(-0.06) * 40f64.powf(0.8) * 2000f64.powf(-0.4) * 7.4f64.powf(0.8);
        assert!((hohenberg(50e-6, 40e5, 2000.0, 6.0) / expected - 1.0).abs() < 1e-12);
    }

    #[test]
    fn zones_transfer_more_than_a_mixed_gas() {
        assert_eq!(zone_factor(1.0, 1800.0, 900.0, 1800.0, 450.0), 1.0);
        assert_eq!(zone_factor(0.0, 1800.0, 900.0, 900.0, 450.0), 1.0);
        // 30 % of the mass burned: 55 % of the volume at 2300 K, the rest at 800 K, mean 1250 K.
        assert!((zone_factor(0.55, 2300.0, 800.0, 1250.0, 430.0) - 1.4573).abs() < 1e-3);
        assert_eq!(zone_factor(0.5, 2000.0, 700.0, 450.2, 450.0), 1.0);
    }
}
