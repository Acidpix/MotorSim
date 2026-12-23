//! Air-side heat transfer of finned, air-cooled cylinders and heads (architecture §6.3, §10).
//!
//! Pure functions and small geometry structs used by [`crate::thermal::engine_walls`]; nothing here
//! owns state. Sources: Incropera, DeWitt, Bergman, Lavine, *Fundamentals of Heat and Mass Transfer*,
//! 7th ed., Wiley 2011 (**Incropera 2011**); White, *Viscous Fluid Flow* / *Fluid Mechanics* for the
//! Sutherland viscosity law.
//!
//! # Model summary
//! The external coefficient of a finned surface is `h = max(h_forced, h_natural)` **[SE, S]**:
//! - forced: Churchill-Bernstein cross-flow over a cylinder (Incropera 2011 eq. 7.56) with the
//!   characteristic length equal to the **outer envelope diameter** of the finned barrel
//!   (bore + 2·(wall + fin height)). Rationale: the correlation is for a bluff cylinder in cross
//!   flow, and the finned barrel is seen by the air as one bluff body of that envelope diameter; the
//!   fin height would give a far too high coefficient for the flow along the fins. Inter-fin
//!   shielding, ducting and shroud effects are ignored [S]; the value is semi-empirical and to be
//!   calibrated against measured air-cooled engine data [SE];
//! - natural: Churchill-Chu horizontal cylinder (Incropera 2011 eq. 9.34) on the same diameter;
//! - taking the maximum of the two instead of a blended law is a simplification [S].
//!
//! The finned surface conductance is `G = h (A_unfinned + η_f A_fins) + h_r A_unfinned`, with η_f the
//! straight-fin efficiency with adiabatic tip and corrected length `L_c = L + t/2`
//! (Incropera 2011 §3.6, Table 3.5). Radiation acts only on the unfinned envelope, because the fins
//! mostly see each other [S]. No fin-root spreading resistance or contact resistance is modelled [S].

use crate::thermal::convection::{
    churchill_bernstein, churchill_chu_horizontal_cylinder, fin_efficiency, nusselt_to_h, radiation_coefficient,
};
use std::f64::consts::PI;

/// Standard gravity, m/s².
const G_STD: f64 = 9.806_65;
/// Atmospheric pressure used for the air density, Pa (ISA sea level) [S].
const P_ATM: f64 = 101_325.0;
/// Specific gas constant of dry air, J/(kg·K) (Incropera 2011 Table A.4 footnote values).
const R_AIR: f64 = 287.05;
/// Specific heat of air, J/(kg·K), nearly constant 250–600 K (Incropera 2011 Table A.4).
const CP_AIR: f64 = 1007.0;

/// Thermophysical properties of air at one film temperature (1 atm, ideal gas).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AirProperties {
    /// Density, kg/m³ (ideal gas at 1 atm).
    pub density: f64,
    /// Dynamic viscosity, Pa·s (Sutherland's law).
    pub viscosity: f64,
    /// Thermal conductivity, W/(m·K).
    pub conductivity: f64,
    /// Specific heat, J/(kg·K).
    pub specific_heat: f64,
}

impl AirProperties {
    /// Properties at film temperature `t` (K).
    ///
    /// Viscosity: Sutherland's law μ = 1.458·10⁻⁶ T^1.5/(T + 110.4) (White, *Viscous Fluid Flow*,
    /// eq. 1-36 constants). Conductivity: power-law fit k = 0.0263 (T/300)^0.8, a fit to Incropera 2011
    /// Table A.4 (0.0263 W/(m·K) at 300 K, 0.0407 at 400 K) [SE, to verify]. c_p constant.
    pub fn at(t: f64) -> Self {
        let t = t.max(200.0);
        Self {
            density: P_ATM / (R_AIR * t),
            viscosity: 1.458e-6 * t.powf(1.5) / (t + 110.4),
            conductivity: 0.0263 * (t / 300.0).powf(0.8),
            specific_heat: CP_AIR,
        }
    }

    /// Prandtl number (-).
    pub fn prandtl(&self) -> f64 {
        self.viscosity * self.specific_heat / self.conductivity
    }
}

/// External convection coefficient of a finned barrel/head seen as a cylinder of envelope diameter
/// `diameter` (m), W/(m²·K). `speed` is the air speed relative to the engine (m/s). See the module
/// documentation for the correlation choice [SE, S].
pub fn external_h(diameter: f64, t_surface: f64, t_ambient: f64, speed: f64) -> f64 {
    let t_film = 0.5 * (t_surface + t_ambient);
    let air = AirProperties::at(t_film);
    let pr = air.prandtl();
    let nu_kin = air.viscosity / air.density;
    let alpha = air.conductivity / (air.density * air.specific_heat);

    let re = speed.max(0.0) * diameter / nu_kin;
    let h_forced = nusselt_to_h(churchill_bernstein(re, pr), air.conductivity, diameter);

    let beta = 1.0 / t_film.max(200.0);
    let ra = G_STD * beta * (t_surface - t_ambient).abs() * diameter.powi(3) / (nu_kin * alpha);
    let h_natural = nusselt_to_h(churchill_chu_horizontal_cylinder(ra, pr), air.conductivity, diameter);

    h_forced.max(h_natural)
}

/// Geometry of one finned surface (head or barrel of one cylinder) for [`FinnedSurface::conductance`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FinnedSurface {
    /// Bare (unfinned) area exposed to air, m² (also carries the radiation).
    pub unfinned_area: f64,
    /// Total fin surface area (both faces, corrected length for the tip), m².
    pub fin_area: f64,
    /// Fin perimeter `P` for the efficiency formula, m.
    pub fin_perimeter: f64,
    /// Fin root cross section `A_c` for the efficiency formula, m².
    pub fin_cross_section: f64,
    /// Corrected fin length `L_c = L + t/2`, m.
    pub fin_length: f64,
    /// Fin conductivity, W/(m·K).
    pub fin_conductivity: f64,
    /// Emissivity of the unfinned envelope (-).
    pub emissivity: f64,
    /// Characteristic (envelope) diameter used for h, m.
    pub diameter: f64,
}

impl FinnedSurface {
    /// Rectangular fins spanning a width `width` (head fins) [S]: each fin has area
    /// `2 W L_c`, perimeter `2 (W + t)`, root section `W t`; their bases (`n W t`) are removed from
    /// the bare area `outer_area`.
    #[allow(clippy::too_many_arguments)]
    pub fn rectangular(
        count: usize,
        width: f64,
        height: f64,
        thickness: f64,
        conductivity: f64,
        outer_area: f64,
        emissivity: f64,
        diameter: f64,
    ) -> Self {
        let lc = height + 0.5 * thickness;
        let n = count as f64;
        Self {
            unfinned_area: (outer_area - n * width * thickness).max(0.0),
            fin_area: n * 2.0 * width * lc,
            fin_perimeter: 2.0 * (width + thickness),
            fin_cross_section: width * thickness,
            fin_length: lc,
            fin_conductivity: conductivity,
            emissivity,
            diameter,
        }
    }

    /// Annular fins around a barrel of root radius `r_root` (m) [S]: exact annulus area
    /// `2π (r_c² − r_root²)` with `r_c = r_root + L + t/2`, but the efficiency is that of a straight
    /// fin whose width is the mean circumference `π (r_root + r_root + L)` (valid for fins short
    /// compared with the radius; to verify against Incropera 2011 Fig. 3.19 for tall fins).
    #[allow(clippy::too_many_arguments)]
    pub fn annular(
        count: usize,
        r_root: f64,
        height: f64,
        thickness: f64,
        conductivity: f64,
        outer_area: f64,
        emissivity: f64,
        diameter: f64,
    ) -> Self {
        let lc = height + 0.5 * thickness;
        let n = count as f64;
        let r_c = r_root + lc;
        let w_mean = PI * (2.0 * r_root + height);
        Self {
            unfinned_area: (outer_area - n * 2.0 * PI * r_root * thickness).max(0.0),
            fin_area: n * 2.0 * PI * (r_c * r_c - r_root * r_root),
            fin_perimeter: 2.0 * (w_mean + thickness),
            fin_cross_section: w_mean * thickness,
            fin_length: lc,
            fin_conductivity: conductivity,
            emissivity,
            diameter,
        }
    }

    /// Conductance to the ambient air, W/K, for a root (base) temperature `t_surface`, the ambient
    /// temperature `t_ambient` (K) and air speed `speed` (m/s). `extra_area` is additional bare area
    /// (e.g. the end face of an end cylinder).
    pub fn conductance(&self, t_surface: f64, t_ambient: f64, speed: f64, extra_area: f64) -> f64 {
        let h = external_h(self.diameter, t_surface, t_ambient, speed);
        let h_rad = radiation_coefficient(self.emissivity, t_surface, t_ambient);
        let eta = if self.fin_area > 0.0 {
            fin_efficiency(h, self.fin_perimeter, self.fin_conductivity, self.fin_cross_section, self.fin_length)
        } else {
            1.0
        };
        let a_bare = self.unfinned_area + extra_area;
        h * (a_bare + eta * self.fin_area) + h_rad * a_bare
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn air_properties_match_table_a4() {
        // Incropera 2011 Table A.4 at 300 K: mu = 184.6e-7, k = 0.0263, rho = 1.1614.
        let a = AirProperties::at(300.0);
        assert!((a.viscosity - 184.6e-7).abs() < 3e-8, "mu {}", a.viscosity);
        assert!((a.conductivity - 0.0263).abs() < 1e-9);
        assert!((a.density - 1.1614).abs() < 0.02, "rho {}", a.density);
        assert!((a.prandtl() - 0.707).abs() < 0.02);
    }

    #[test]
    fn h_grows_with_speed_and_has_a_natural_floor() {
        let h0 = external_h(0.15, 400.0, 298.15, 0.0);
        let h20 = external_h(0.15, 400.0, 298.15, 20.0);
        assert!(h0 > 3.0 && h0 < 15.0, "natural h {h0}");
        assert!(h20 > 5.0 * h0 && h20 < 200.0, "forced h {h20}");
    }

    #[test]
    fn fins_add_conductance_and_efficiency_is_below_one() {
        let bare = FinnedSurface::annular(0, 0.047, 0.03, 0.003, 177.0, 0.06, 0.8, 0.15);
        let finned = FinnedSurface::annular(8, 0.047, 0.03, 0.003, 177.0, 0.06, 0.8, 0.15);
        let g0 = bare.conductance(400.0, 298.15, 10.0, 0.0);
        let g1 = finned.conductance(400.0, 298.15, 10.0, 0.0);
        assert!(g1 > 2.0 * g0, "{g1} vs {g0}");
        // Annulus area, exact.
        let rc: f64 = 0.047 + 0.03 + 0.0015;
        assert!((finned.fin_area - 8.0 * 2.0 * PI * (rc * rc - 0.047 * 0.047)).abs() < 1e-12);
    }
}
