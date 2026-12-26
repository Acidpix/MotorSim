//! Woschni (1967) in-cylinder heat transfer coefficient, SAE 670931, as given by Heywood,
//! *Internal Combustion Engine Fundamentals* (1988), eq. 12.19–12.20 **[SE]**.
//!
//! h = 3.26 B^−0.2 p^0.8 T^−0.55 w^0.8, with B in m, p in kPa, T in K, w in m/s (result W/(m²·K)).
//!
//! The characteristic gas velocity is
//! `w = C1 · S̄p + C2 · (V_d T_r)/(p_r V_r) · (p − p_mot)`, where `p_mot = p_r (V_r/V)^γ` is the
//! motored pressure from the reference state at intake valve closing (IVC). The C2 term is only used in
//! the combustion and expansion phase; it is the pressure rise due to combustion.
//!
//! Coefficients (Heywood 1988, §12.5; Woschni 1967):
//! - gas exchange: C1 = 6.18, C2 = 0;
//! - compression: C1 = 2.28, C2 = 0;
//! - combustion and expansion: C1 = 2.28, C2 = 3.24·10⁻³ m/(s·K).
//!
//! Simplifications **[S]**: single global `scale` factor, `w` clamped to ≥ 0 (w can become negative
//! when p < p_mot in the expansion), no squish or tumble contribution, and the same geometry-based
//! velocity for all surfaces of the chamber.

/// Phase of the cycle, selecting the coefficients of the gas-velocity correlation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WoschniPhase {
    /// Intake and exhaust valves open (blowdown and scavenging): C1 = `c1_gas_exchange`, no C2 term.
    GasExchange,
    /// Closed compression: C1 = `c1_closed`, no C2 term.
    Compression,
    /// Closed combustion and expansion: C1 = `c1_closed`, plus the C2 pressure-rise term.
    CombustionExpansion,
}

/// Reference state at intake valve closing, used for the motored pressure and the C2 term.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WoschniReference {
    /// Pressure at the reference state, Pa.
    pub p_r: f64,
    /// Temperature at the reference state, K.
    pub t_r: f64,
    /// Volume at the reference state, m³.
    pub v_r: f64,
    /// Polytropic exponent of the motored compression (-), typically 1.3 [S].
    pub gamma: f64,
}

/// Woschni heat transfer model. Default coefficients are those of Woschni (1967) as given by
/// Heywood (1988) eq. 12.20 (units: m/(s·K) for `c2_combustion`).
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Woschni {
    /// C1 during gas exchange (-). Default 6.18 [Heywood 1988, eq. 12.20].
    pub c1_gas_exchange: f64,
    /// C1 in the closed compression and in the closed combustion/expansion (-). Default 2.28
    /// [Heywood 1988, eq. 12.20].
    pub c1_closed: f64,
    /// C2 in the combustion and expansion phase, m/(s·K). Default 3.24·10⁻³ [Heywood 1988, eq. 12.20].
    pub c2_combustion: f64,
    /// Multiplicative calibration factor on h (-), default 1 [S].
    pub scale: f64,
}

impl Default for Woschni {
    fn default() -> Self {
        Self { c1_gas_exchange: 6.18, c1_closed: 2.28, c2_combustion: 3.24e-3, scale: 1.0 }
    }
}

impl Woschni {
    /// Heat transfer coefficient (W/(m²·K)).
    ///
    /// Inputs (SI, raw `f64`):
    /// - `bore` B (m); `p` in-cylinder pressure (Pa); `t` gas temperature (K);
    /// - `mean_piston_speed` S̄p (m/s); `phase` selects C1/C2;
    /// - `displacement` V_d (m³, swept volume of one cylinder); `volume` V (m³, instantaneous);
    /// - `reference` the IVC state (Pa, K, m³, γ). Without it the C2 term is taken as zero.
    // The argument list is fixed by the interface contract (architecture §4.7).
    #[allow(clippy::too_many_arguments)]
    pub fn h(
        &self,
        bore: f64,
        p: f64,
        t: f64,
        mean_piston_speed: f64,
        phase: WoschniPhase,
        displacement: f64,
        volume: f64,
        reference: Option<&WoschniReference>,
    ) -> f64 {
        self.h_swirl(bore, p, t, mean_piston_speed, 0.0, phase, displacement, volume, reference)
    }

    /// [`Woschni::h`] with the swirl term: C1 grows by 0.417 v_s/S̄p in the gas exchange and by 0.308 v_s/S̄p
    /// with the valves closed, `swirl_speed` v_s = B ω_s/2 (Heywood 1988, §12.4.3;
    /// same values in the reviews of the model).
    #[allow(clippy::too_many_arguments)]
    pub fn h_swirl(
        &self,
        bore: f64,
        p: f64,
        t: f64,
        mean_piston_speed: f64,
        swirl_speed: f64,
        phase: WoschniPhase,
        displacement: f64,
        volume: f64,
        reference: Option<&WoschniReference>,
    ) -> f64 {
        let sp = mean_piston_speed;
        let w = match phase {
            WoschniPhase::GasExchange => self.c1_gas_exchange * sp,
            WoschniPhase::Compression => self.c1_closed * sp,
            WoschniPhase::CombustionExpansion => {
                let c2_term = match reference {
                    Some(r) => {
                        let p_mot = motored_pressure(r, volume);
                        self.c2_combustion * displacement * r.t_r / (r.p_r * r.v_r) * (p - p_mot)
                    }
                    None => 0.0,
                };
                self.c1_closed * sp + c2_term
            }
        };
        let w = w + if phase == WoschniPhase::GasExchange { 0.417 } else { 0.308 } * swirl_speed;
        let w = w.max(0.0);
        let p_kpa = p * 1e-3;
        // h = 3.26 B^−0.2 p^0.8 T^−0.55 w^0.8, the powers merged into one exponential (w = 0 gives h = 0).
        self.scale * 3.26 * (0.8 * (p_kpa * w).ln() - 0.55 * t.ln() - 0.2 * bore.ln()).exp()
    }
}

/// Motored (no combustion) pressure at volume `v`: p_mot = p_r (V_r / V)^γ, Pa.
#[inline]
pub fn motored_pressure(reference: &WoschniReference, v: f64) -> f64 {
    reference.p_r * (reference.v_r / v).powf(reference.gamma)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Hand computation: B = 0.086 m, p = 300 kPa, T = 800 K, S̄p = 10 m/s, compression (C1 = 2.28):
    /// w = 22.8 m/s; h = 3.26 · 1.6336 · 95.87 · 0.02531 · 12.200 ≈ 157.6 W/(m²·K).
    #[test]
    fn compression_hand_value() {
        let h = Woschni::default().h(0.086, 3.0e5, 800.0, 10.0, WoschniPhase::Compression, 5e-4, 6e-4, None);
        assert!((h - 157.6).abs() / 157.6 < 5e-3, "h = {h}");
    }

    #[test]
    fn combustion_term_vanishes_on_motored_pressure() {
        let w = Woschni::default();
        let reference = WoschniReference { p_r: 1.0e5, t_r: 330.0, v_r: 6.0e-4, gamma: 1.3 };
        let v = 2.0e-4;
        let p_mot = motored_pressure(&reference, v);
        let closed = w.h(0.086, p_mot, 900.0, 8.0, WoschniPhase::Compression, 5e-4, v, None);
        let comb =
            w.h(0.086, p_mot, 900.0, 8.0, WoschniPhase::CombustionExpansion, 5e-4, v, Some(&reference));
        assert!((comb - closed).abs() < 1e-9, "{comb} vs {closed}");
    }

    #[test]
    fn combustion_pressure_rise_increases_h() {
        let w = Woschni::default();
        let reference = WoschniReference { p_r: 1.0e5, t_r: 330.0, v_r: 6.0e-4, gamma: 1.3 };
        let v = 2.0e-4;
        let p_mot = motored_pressure(&reference, v);
        let base = w.h(0.086, p_mot, 1500.0, 8.0, WoschniPhase::CombustionExpansion, 5e-4, v, Some(&reference));
        let high = w.h(0.086, 2.0 * p_mot, 1500.0, 8.0, WoschniPhase::CombustionExpansion, 5e-4, v, Some(&reference));
        assert!(high > base);
    }

    #[test]
    fn gas_exchange_uses_larger_c1() {
        let w = Woschni::default();
        let ge = w.h(0.086, 1.2e5, 400.0, 8.0, WoschniPhase::GasExchange, 5e-4, 6e-4, None);
        let cl = w.h(0.086, 1.2e5, 400.0, 8.0, WoschniPhase::Compression, 5e-4, 6e-4, None);
        assert!((ge / cl - (6.18 / 2.28_f64).powf(0.8)).abs() < 1e-9);
    }
}
