//! Compression-ignition combustion (architecture §12) [SE].
//!
//! * **Ignition delay** — Hardenberg & Hase (1979, SAE 790493), as printed in the ANSYS CFX-Solver
//!   Theory Guide (release 2025 R2, §7.16.3, eq. 7-108):
//!   `τ = (0.36 + 0.22 S̄p) / (6 N) · exp[E_A (1/(R̃ T) − 1/17190) + (21.2 / (p − 12.4))^0.63]` s, with
//!   S̄p in m/s, N in rpm, p in bar, T in K, R̃ = 8.3143 J/(mol·K) (the value used by Hardenberg & Hase)
//!   and `E_A = 618 840 / (CN + 25)` J/mol for the cetane number CN. The two terms of the exponent add
//!   (some transcriptions multiply them). Under changing conditions the delay ends when
//!   `∫ dt/τ = 1` from the start of injection (Livengood–Wu treatment) **[S]**. No ignition below
//!   12.4 bar.
//! * **Premixed burning** — the fuel injected during the delay is the premixed charge (the physical
//!   upper bound of the premixed fraction, used in place of Watson's correlation, whose constants could
//!   not be checked) and burns along a Wiebe law (`a = 5`, `m = 2`, Heywood 1988 §9.2.4) of duration
//!   `premixed_duration` from the start of combustion; that duration has no checked source
//!   (illustrative default 10° crank) **[SE]**.
//! * **Mixing-controlled burning** — the rest of the fuel burns at the rate of mixing over the chamber of Chmela and
//!   Orthaber (SAE 1999-01-0186): `ṁ_f = C (√k / ∛V) min(m_fuel, m_air / AFR_st)`, the form given by C. Li et al.,
//!   "A Zero-Dimensional Mixing Controlled Combustion Model…", Energies 12 (2019) 2000, eq. 25. The kinetic energy `k` is
//!   the sum of two parts, as in the VCATO model of Volvo (thesis, diva2:1026315, eqs. 3.14 to 3.17): the turbulence of the
//!   in-cylinder model, fed for the most part by the sprays, and the motion of the air, here that of the swirl
//!   (architecture §38). `C` has no universal value: see [`MIXING_CONSTANT`].
//!
//! The cylinder stays single-zone **[S]** (single-zone heat-release analysis, Heywood 1988 §14.4):
//! fuel burns with its stoichiometric air, as a conversion of lumps at constant total energy.

/// Universal gas constant as used by Hardenberg & Hase, J/(mol·K).
const R_HH: f64 = 8.3143;

/// Hardenberg & Hase ignition delay (s) at pressure `p` (Pa), temperature `t` (K), mean piston speed
/// `sp` (m/s), engine speed `rpm` and cetane number `cetane`. Infinite at or below 12.4 bar.
pub fn hardenberg_hase_delay(p: f64, t: f64, sp: f64, rpm: f64, cetane: f64) -> f64 {
    let p_bar = p / 1e5;
    if p_bar <= 12.4 || t <= 0.0 || rpm <= 0.0 {
        return f64::INFINITY;
    }
    let ea = 618_840.0 / (cetane + 25.0);
    let expo = ea * (1.0 / (R_HH * t) - 1.0 / 17_190.0) + (21.2 / (p_bar - 12.4)).powf(0.63);
    (0.36 + 0.22 * sp) / (6.0 * rpm) * expo.exp()
}

/// Constant of the mixing-controlled burning **[identified]** on the angle of half the heat release of a measured engine
/// (architecture §39): the ten points used, from 1250 to 4400 rpm, then stay within 1.5 deg of the measurement.
pub const MIXING_CONSTANT: f64 = 2.5;

/// Value for the engines saved before this law.
fn default_mixing() -> f64 {
    MIXING_CONSTANT
}

/// Parameters of the compression-ignition combustion model.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct DieselModel {
    /// Fuel cetane number.
    pub cetane: f64,
    /// Wiebe duration of the premixed burn, rad crank.
    pub premixed_duration: f64,
    /// Constant `C` of the mixing-controlled burning.
    #[serde(default = "default_mixing")]
    pub mixing: f64,
}

impl Default for DieselModel {
    fn default() -> Self {
        // Cetane number 51: minimum of the EN 590 diesel fuel specification.
        DieselModel { cetane: 51.0, premixed_duration: 10f64.to_radians(), mixing: MIXING_CONSTANT }
    }
}

/// Combustion state of one cylinder over one cycle.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct DieselState {
    /// The delay integral is running (fuel has been injected this cycle).
    pub delay_active: bool,
    /// Livengood–Wu integral of the ignition delay.
    pub delay: f64,
    /// Combustion has started.
    pub ignited: bool,
    /// Local crank angle of the start of combustion, rad.
    pub soc: f64,
    /// Premixed charge (fuel injected before ignition), kg.
    pub premixed: f64,
    /// Fuel commanded this cycle, kg.
    pub commanded: f64,
    /// Fuel injected this cycle, kg.
    pub injected: f64,
    /// Fuel burned this cycle, kg.
    pub burned: f64,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn delay_of_a_typical_operating_point() {
        // 900 K, 60 bar, 2000 rpm, S̄p = 5.7 m/s (86 mm stroke), CN 50: a fraction of a millisecond
        // to a millisecond, a few degrees to ~10° crank (typical DI delays).
        let tau = hardenberg_hase_delay(60e5, 900.0, 5.73, 2000.0, 50.0);
        let deg = tau * 6.0 * 2000.0;
        assert!(tau > 0.2e-3 && tau < 1.5e-3, "{tau}");
        assert!(deg > 3.0 && deg < 15.0, "{deg}");
        // Higher cetane number, hotter or denser charge: shorter delay.
        assert!(hardenberg_hase_delay(60e5, 900.0, 5.73, 2000.0, 60.0) < tau);
        assert!(hardenberg_hase_delay(60e5, 1000.0, 5.73, 2000.0, 50.0) < tau);
        assert!(hardenberg_hase_delay(80e5, 900.0, 5.73, 2000.0, 50.0) < tau);
        assert!(hardenberg_hase_delay(12e5, 900.0, 5.73, 2000.0, 50.0).is_infinite());
    }
}
