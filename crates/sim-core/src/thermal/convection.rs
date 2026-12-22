//! Convective and radiative heat transfer correlations (SI, raw `f64`).
//!
//! Sources: Incropera, DeWitt, Bergman, Lavine, *Fundamentals of Heat and Mass Transfer*, 7th ed.,
//! Wiley 2011 (abbreviated **Incropera 2011**). Equation and section numbers are given per function.

use std::f64::consts::PI;

/// Stefan-Boltzmann constant, W/(m²·K⁴), CODATA 2018 exact-value-based definition.
pub const STEFAN_BOLTZMANN: f64 = 5.670_374_419e-8;

/// Dittus-Boelter correlation for fully developed turbulent flow in a smooth tube.
///
/// Nu = 0.023 Re^0.8 Pr^n, with n = 0.4 when the fluid is heated (wall hotter than fluid) and
/// n = 0.3 when it is cooled (Incropera 2011, eq. 8.60). Valid for Re ≥ 10⁴, 0.6 ≤ Pr ≤ 160,
/// L/D ≥ 10; outside that range the result is only indicative. Returns the Nusselt number (-).
///
/// ```
/// use sim_core::thermal::convection::dittus_boelter;
/// // Re = 1e5, Pr = 0.7, heated: 0.023 * 1e4 * 0.7^0.4 = 199.4
/// assert!((dittus_boelter(1e5, 0.7, true) - 199.4).abs() < 0.1);
/// ```
#[inline]
pub fn dittus_boelter(re: f64, pr: f64, heating: bool) -> f64 {
    let n = if heating { 0.4 } else { 0.3 };
    0.023 * re.powf(0.8) * pr.powf(n)
}

/// Churchill and Chu (1975) correlation for natural convection from a horizontal cylinder,
/// all Rayleigh numbers up to 10¹²: Nu = {0.6 + 0.387 Ra^(1/6) / [1 + (0.559/Pr)^(9/16)]^(8/27)}².
/// Reference: S.W. Churchill and H.H.S. Chu, *Int. J. Heat Mass Transfer* 18 (1975), eq. (15).
/// `ra` is the Rayleigh number based on the outer diameter (-). Returns Nu (-).
#[inline]
pub fn churchill_chu_horizontal_cylinder(ra: f64, pr: f64) -> f64 {
    let denom = (1.0 + (0.559 / pr).powf(9.0 / 16.0)).powf(8.0 / 27.0);
    let inner = 0.6 + 0.387 * ra.powf(1.0 / 6.0) / denom;
    inner * inner
}

/// Churchill and Bernstein (1977) correlation for cross flow over a cylinder, valid for
/// Re·Pr > 0.2 (Incropera 2011, eq. 7.56):
/// Nu = 0.3 + 0.62 Re^(1/2) Pr^(1/3) / [1 + (0.4/Pr)^(2/3)]^(1/4) · [1 + (Re/282000)^(5/8)]^(4/5).
/// `re` is based on the outer diameter (-). Returns Nu (-).
#[inline]
pub fn churchill_bernstein(re: f64, pr: f64) -> f64 {
    let num = 0.62 * re.sqrt() * pr.powf(1.0 / 3.0);
    let den = (1.0 + (0.4 / pr).powf(2.0 / 3.0)).powf(0.25);
    let corr = (1.0 + (re / 282_000.0).powf(5.0 / 8.0)).powf(0.8);
    0.3 + num / den * corr
}

/// Convective coefficient from the Colburn analogy, h = ρ u c_p St, with St·Pr^(2/3) = f/2
/// (Fanning friction factor `fanning_f`; Incropera 2011, §8.4 and the Reynolds analogy).
/// Inputs in SI: density `rho` (kg/m³), velocity `u` (m/s), specific heat `cp` (J/(kg·K)).
/// Returns h in W/(m²·K). Valid for turbulent smooth-tube flow, a [S] simplification.
#[inline]
pub fn colburn_h(fanning_f: f64, rho: f64, u: f64, cp: f64, pr: f64) -> f64 {
    let st = 0.5 * fanning_f / pr.powf(2.0 / 3.0);
    rho * u * cp * st
}

/// Radiative heat transfer coefficient between a grey surface and a large enclosure,
/// h_r = ε σ (T_s² + T_amb²)(T_s + T_amb) (Incropera 2011, eq. 1.9 linearised about T_s).
/// Temperatures in K, returns W/(m²·K).
#[inline]
pub fn radiation_coefficient(emissivity: f64, t_surface: f64, t_ambient: f64) -> f64 {
    emissivity * STEFAN_BOLTZMANN * (t_surface * t_surface + t_ambient * t_ambient) * (t_surface + t_ambient)
}

/// Efficiency of a straight rectangular or pin fin with adiabatic tip, Incropera 2011, §3.6:
/// η = tanh(mL)/(mL), m = √(hP/(k A_c)).
///
/// `h` W/(m²·K), `perimeter` m, `k` W/(m·K), `cross_section` m², `length` m. Returns η (-).
/// Returns 1 in the limit mL → 0.
#[inline]
pub fn fin_efficiency(h: f64, perimeter: f64, k: f64, cross_section: f64, length: f64) -> f64 {
    let m = (h * perimeter / (k * cross_section)).sqrt();
    let ml = m * length;
    if ml < 1e-9 { 1.0 } else { ml.tanh() / ml }
}

/// Converts a Nusselt number to a coefficient: h = Nu k / L.
#[inline]
pub fn nusselt_to_h(nu: f64, conductivity: f64, length: f64) -> f64 {
    nu * conductivity / length
}

/// Area of a circular cross section, m² (helper for callers building fin or duct geometry).
#[inline]
pub fn circle_area(diameter: f64) -> f64 {
    0.25 * PI * diameter * diameter
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dittus_boelter_incropera_point() {
        // Re = 1e5, Pr = 0.7, heated: Nu = 0.023 * 1e4 * 0.7^0.4 = 199.4
        let nu = dittus_boelter(1e5, 0.7, true);
        assert!((nu - 199.4).abs() / 199.4 < 0.002, "nu = {nu}");
        // Cooled fluid uses n = 0.3; for Pr < 1 this gives a larger Nu than n = 0.4.
        assert!(dittus_boelter(1e5, 0.7, false) > nu);
    }

    #[test]
    fn churchill_chu_hand_value() {
        // Ra = 1e5, Pr = 0.7 (hand computation, see module notes): Nu ≈ 7.76
        let nu = churchill_chu_horizontal_cylinder(1e5, 0.7);
        assert!((nu - 7.763).abs() / 7.763 < 0.005, "nu = {nu}");
    }

    #[test]
    fn churchill_bernstein_hand_value() {
        // Re = 1e4, Pr = 0.7: Nu ≈ 53.3
        let nu = churchill_bernstein(1e4, 0.7);
        assert!((nu - 53.33).abs() / 53.33 < 0.003, "nu = {nu}");
    }

    #[test]
    fn colburn_hand_value() {
        // f = 0.01, rho = 1.2, u = 10, cp = 1005, Pr = 0.7: St = 0.005 / 0.7^(2/3) = 6.341e-3, h = 76.5
        let h = colburn_h(0.01, 1.2, 10.0, 1005.0, 0.7);
        assert!((h - 76.47).abs() / 76.47 < 0.002, "h = {h}");
    }

    #[test]
    fn radiation_coefficient_hand_value() {
        // eps = 0.8, Ts = 400 K, Tamb = 300 K: h = 0.8 σ (1.6e5 + 9e4)(700) = 7.94 W/(m²K)
        let h = radiation_coefficient(0.8, 400.0, 300.0);
        assert!((h - 7.9385).abs() < 2e-3, "h = {h}");
    }

    #[test]
    fn fin_efficiency_hand_value() {
        // h = 50, P = 0.4, k = 200, Ac = 1e-4, L = 0.05: m = 31.62, mL = 1.581, η = 0.581
        let eta = fin_efficiency(50.0, 0.4, 200.0, 1e-4, 0.05);
        assert!((eta - 0.5811).abs() < 1e-3, "eta = {eta}");
        assert!((fin_efficiency(50.0, 0.4, 200.0, 1e-4, 0.0) - 1.0).abs() < 1e-12);
    }
}
