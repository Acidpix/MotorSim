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
//! # Air-side model selection ([`AirSideModel`])
//! - [`AirSideModel::BluffCylinder`] (the original model, kept as an option): the formula above, for
//!   fins in the free stream without shroud (a bare motorcycle cylinder at road speed);
//! - [`AirSideModel::FinPassage`] **[SE]**: for shrouded/baffled engines (engine-driven blower, ducted
//!   air) the air is forced *through the passages between fins*, which are parallel-plate channels of
//!   gap `b = pitch - t` and hydraulic diameter `D_h = 2 b`. The channel velocity is the specified
//!   air speed (the speed "over the fins"); the Nusselt number is the larger of the laminar
//!   fully developed value for parallel plates at uniform temperature, Nu = 7.54 (Incropera 2011
//!   Table 8.1), and the turbulent Dittus-Boelter law for a heated fluid, Nu = 0.023 Re^0.8 Pr^0.4
//!   (Incropera 2011 eq. 8.60). Rationale: Biermann & Pinkel (NACA Report 488, 1934) measured
//!   finned-cylinder heat transfer in baffled flow, where the heat transfer is governed by the flow
//!   through the fin passages with a velocity exponent of about 0.7-0.8 on the passage velocity
//!   (h ~ V^0.7-0.8), far above bluff-body values; a duct law on the fin passage reproduces that
//!   scaling [SE, to verify the absolute level against the NACA data, which were not available to
//!   the author]. Entrance enhancement and fin-tip clearance are ignored [S].
//! - [`AirSideModel::Auto`] (default): `FinPassage` when the engine has a blower (shrouded), else
//!   `BluffCylinder`.
//!
//! The finned surface conductance is `G = h (A_unfinned + η_f A_fins) + h_r A_unfinned`, with η_f the
//! straight-fin efficiency with adiabatic tip and corrected length `L_c = L + t/2`
//! (Incropera 2011 §3.6, Table 3.5). Radiation acts only on the unfinned envelope, because the fins
//! mostly see each other [S]. No fin-root spreading resistance or contact resistance is modelled [S].

use crate::thermal::convection::{
    churchill_bernstein, dittus_boelter, churchill_chu_horizontal_cylinder, fin_efficiency, nusselt_to_h, radiation_coefficient,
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
    /// eq. 1-36 constants). Conductivity: Sutherland's law with the constants of the same book,
    /// k = 0.0241 (T/273)^1.5 (273 + 194)/(T + 194): within 1 % of the reference equation of Lemmon and Jacobsen
    /// (CoolProp 8.1) from 300 to 600 K. c_p constant.
    pub fn at(t: f64) -> Self {
        let t = t.max(200.0);
        Self {
            density: P_ATM / (R_AIR * t),
            viscosity: 1.458e-6 * t.powf(1.5) / (t + 110.4),
            conductivity: 0.0241 * (t / 273.0).powf(1.5) * 467.0 / (t + 194.0),
            specific_heat: CP_AIR,
        }
    }

    /// Prandtl number (-).
    pub fn prandtl(&self) -> f64 {
        self.viscosity * self.specific_heat / self.conductivity
    }
}

/// Selection of the forced-convection correlation of the finned surfaces (see the module docs).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum AirSideModel {
    /// `FinPassage` when the engine has a blower (shrouded), `BluffCylinder` otherwise.
    #[default]
    Auto,
    /// Churchill-Bernstein on the envelope diameter (free-stream fins, original model).
    BluffCylinder,
    /// Duct flow in the passages between fins (shrouded/baffled engines) [SE].
    FinPassage,
}

/// Laminar fully developed Nusselt number between parallel plates at uniform temperature,
/// Nu_Dh = 7.54 (Incropera 2011 Table 8.1; Shah & London 1978).
const NU_PARALLEL_PLATES: f64 = 7.54;

/// Minimum fin gap used when the nominal geometry would give a non-positive gap, m [S].
const MIN_FIN_GAP: f64 = 1.0e-3;

/// Convection coefficient in the passages between fins, W/(m^2.K) [SE]. `gap` is the clear space
/// between two fins (m), `pitch` the fin pitch (m), `speed` the approach air speed (m/s): the
/// velocity in the passage is `speed * pitch/gap` (continuity). See the module docs.
pub fn fin_passage_h(gap: f64, pitch: f64, t_surface: f64, t_ambient: f64, speed: f64) -> f64 {
    let gap = gap.max(MIN_FIN_GAP);
    let air = AirProperties::at(0.5 * (t_surface + t_ambient));
    let d_h = 2.0 * gap;
    let v_gap = speed.max(0.0) * pitch.max(gap) / gap;
    let re = air.density * v_gap * d_h / air.viscosity;
    let nu = NU_PARALLEL_PLATES.max(dittus_boelter(re, air.prandtl(), true));
    nusselt_to_h(nu, air.conductivity, d_h)
}

/// External convection coefficient of a finned barrel/head seen as a cylinder of envelope diameter
/// `diameter` (m), W/(m²·K). `speed` is the air speed relative to the engine (m/s). See the module
/// documentation for the correlation choice [SE, S].
pub fn external_h(diameter: f64, t_surface: f64, t_ambient: f64, speed: f64) -> f64 {
    external_h_with(diameter, 0.0, 0.0, false, t_surface, t_ambient, speed)
}

/// As [`external_h`], with the fin-passage forced law when `passage` is true: `gap`/`pitch` are the
/// fin gap and pitch (m). The natural-convection floor on the envelope diameter is kept.
pub fn external_h_with(
    diameter: f64,
    gap: f64,
    pitch: f64,
    passage: bool,
    t_surface: f64,
    t_ambient: f64,
    speed: f64,
) -> f64 {
    let t_film = 0.5 * (t_surface + t_ambient);
    let air = AirProperties::at(t_film);
    let pr = air.prandtl();
    let nu_kin = air.viscosity / air.density;
    let alpha = air.conductivity / (air.density * air.specific_heat);

    let re = speed.max(0.0) * diameter / nu_kin;
    let h_forced = if passage {
        fin_passage_h(gap, pitch, t_surface, t_ambient, speed)
    } else {
        nusselt_to_h(churchill_bernstein(re, pr), air.conductivity, diameter)
    };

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
    /// Clear gap between two fins, m (for the fin-passage law).
    pub fin_gap: f64,
    /// Fin pitch, m (for the fin-passage law).
    pub fin_pitch: f64,
    /// Use the fin-passage forced-convection law (see [`AirSideModel`]).
    pub passage: bool,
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
        stack_length: f64,
        passage: bool,
    ) -> Self {
        let lc = height + 0.5 * thickness;
        let n = count as f64;
        let pitch = stack_length / n.max(1.0);
        Self {
            fin_gap: (pitch - thickness).max(MIN_FIN_GAP),
            fin_pitch: pitch,
            passage,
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
        stack_length: f64,
        passage: bool,
    ) -> Self {
        let lc = height + 0.5 * thickness;
        let n = count as f64;
        let r_c = r_root + lc;
        let w_mean = PI * (2.0 * r_root + height);
        let pitch = stack_length / n.max(1.0);
        Self {
            fin_gap: (pitch - thickness).max(MIN_FIN_GAP),
            fin_pitch: pitch,
            passage,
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
        let h = external_h_with(self.diameter, self.fin_gap, self.fin_pitch, self.passage, t_surface, t_ambient, speed);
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
        assert!((a.conductivity - 0.0263).abs() < 1e-4);
        // 400 and 500 K: 0.0338 and 0.0407.
        assert!((AirProperties::at(400.0).conductivity / 0.0338 - 1.0).abs() < 0.015);
        assert!((AirProperties::at(500.0).conductivity / 0.0407 - 1.0).abs() < 0.015);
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
        let bare = FinnedSurface::annular(0, 0.047, 0.03, 0.003, 177.0, 0.06, 0.8, 0.15, 0.09, false);
        let finned = FinnedSurface::annular(8, 0.047, 0.03, 0.003, 177.0, 0.06, 0.8, 0.15, 0.09, false);
        let g0 = bare.conductance(400.0, 298.15, 10.0, 0.0);
        let g1 = finned.conductance(400.0, 298.15, 10.0, 0.0);
        assert!(g1 > 2.0 * g0, "{g1} vs {g0}");
        // Annulus area, exact.
        let rc: f64 = 0.047 + 0.03 + 0.0015;
        assert!((finned.fin_area - 8.0 * 2.0 * PI * (rc * rc - 0.047 * 0.047)).abs() < 1e-12);
    }

    #[test]
    fn fin_passage_h_scales_with_speed_and_matches_hand_calculation() {
        // Gap 5.5 mm, pitch 8 mm, 30 m/s approach, air at 350 K film: v_gap = 43.6 m/s,
        // Re_Dh = rho v D/mu = 1.0 * 43.6 * 0.011 / 2.08e-5 ~ 2.3e4, Nu = 0.023 Re^0.8 Pr^0.4 ~ 62,
        // h = Nu k / Dh ~ 62 * 0.0297 / 0.011 ~ 170 W/(m2 K).
        let h30 = fin_passage_h(0.0055, 0.008, 400.0, 298.15, 30.0);
        assert!(h30 > 120.0 && h30 < 230.0, "h30 = {h30}");
        let h15 = fin_passage_h(0.0055, 0.008, 400.0, 298.15, 15.0);
        let exponent = (h30 / h15).ln() / 2.0_f64.ln();
        assert!((exponent - 0.8).abs() < 0.05, "exponent {exponent}");
        // Laminar floor at very low speed: Nu = 7.54.
        let h0 = fin_passage_h(0.0055, 0.008, 400.0, 298.15, 0.1);
        assert!((h0 - 7.54 * AirProperties::at(349.0).conductivity / 0.011).abs() < 0.5);
        // Higher than the bluff-cylinder law at the same speed.
        assert!(h30 > external_h(0.17, 400.0, 298.15, 30.0));
    }
}
