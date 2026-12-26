//! Adjustable surface states: colour, roughness and metalness of every family of parts, glass and
//! section faces. The defaults are the reference materials of [`crate::scene::materials`]; anything
//! else is a matter of taste **[S]** and changes the picture only.

use crate::scene::{Material, materials as std_mat};
use serde::{Deserialize, Serialize};

/// Surface of a family of parts, given for its reference material: its cousins (polished, forged,
/// oxidised…) follow in proportion.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Surface {
    /// Reflectance of a metal, albedo of anything else, linear sRGB.
    pub colour: [f32; 3],
    /// Perceptual roughness (0 mirror, 1 matt).
    pub roughness: f32,
    /// 0 paint or plastic, 1 metal.
    pub metallic: f32,
}

impl Surface {
    /// Surface of a material.
    pub const fn of(m: Material) -> Surface {
        Surface { colour: m.base, roughness: m.roughness, metallic: m.metallic }
    }

    /// `m`, a cousin of the reference `from`, as this surface makes it.
    pub fn apply(&self, m: Material, from: Material) -> Material {
        if *self == Surface::of(from) {
            return m;
        }
        let base = std::array::from_fn(|i| (m.base[i] * self.colour[i] / from.base[i].max(1e-4)).clamp(0.0, 1.0));
        let roughness = (m.roughness * self.roughness / from.roughness.max(1e-3)).clamp(0.02, 1.0);
        Material { base, roughness, metallic: (m.metallic + self.metallic - from.metallic).clamp(0.0, 1.0), ..m }
    }
}

/// Clear parts.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Glass {
    /// Opacity seen face-on in the fast view.
    pub opacity: f32,
    /// Bright rim of the fast view.
    pub rim: f32,
    /// Refractive index of the traced views (1.0: no refraction, 1.5: crown glass).
    pub ior: f32,
    /// Transmitted colour of the traced views, per surface.
    pub tint: [f32; 3],
}

impl Default for Glass {
    fn default() -> Self {
        Glass { opacity: 0.10, rim: 0.6, ior: 1.5, tint: [0.96, 0.98, 1.0] }
    }
}

/// Every adjustable surface.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Surfaces {
    /// Block, head, plenums.
    pub castings: Surface,
    /// Pistons and machined parts.
    pub machined: Surface,
    /// Crank train, valves, screws.
    pub steel: Surface,
    /// Flywheel, bearings, turbine housing.
    pub iron: Surface,
    /// Camshaft covers.
    pub paint: Surface,
    /// Sump, airbox, hoses.
    pub plastic: Surface,
    /// Aluminium ducts of the intake.
    pub intake: Surface,
    /// Steel ducts of the exhaust (before their oxide tints).
    pub exhaust: Surface,
    /// Oil in the sump.
    pub oil: Surface,
    /// Clear ducts and X-ray housings.
    pub glass: Glass,
    /// Darkness of the hatching (0 none, 1 black).
    pub hatch: f32,
    /// Spacing of the hatching (1 normal).
    pub hatch_size: f32,
    /// Strength of the grain, scratches and machining marks (0 smooth, 1 normal).
    pub grain: f32,
}

/// Aluminium ducts.
pub(crate) const INTAKE: Material = Material::metal([0.913, 0.922, 0.924], 0.34);
/// Stainless exhaust.
pub(crate) const EXHAUST: Material = Material::metal([0.60, 0.58, 0.55], 0.24);

impl Default for Surfaces {
    fn default() -> Self {
        Surfaces {
            castings: Surface::of(std_mat::CAST_ALUMINIUM),
            machined: Surface::of(std_mat::ALUMINIUM),
            steel: Surface::of(std_mat::STEEL),
            iron: Surface::of(std_mat::CAST_IRON),
            paint: Surface::of(std_mat::COVER),
            plastic: Surface::of(std_mat::BLACK),
            intake: Surface::of(INTAKE),
            exhaust: Surface::of(EXHAUST),
            oil: Surface::of(std_mat::OIL),
            glass: Glass::default(),
            hatch: 0.55,
            hatch_size: 1.0,
            grain: 1.0,
        }
    }
}

/// The materials of a frame.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Palette3 {
    pub cast_aluminium: Material,
    pub aluminium: Material,
    pub steel: Material,
    pub polished_steel: Material,
    pub forged: Material,
    pub zinc: Material,
    pub cast_iron: Material,
    pub cover: Material,
    pub black: Material,
    pub oil: Material,
}

impl Surfaces {
    pub(crate) fn palette(&self) -> Palette3 {
        use std_mat::*;
        let steel = |m| self.steel.apply(m, STEEL);
        Palette3 {
            cast_aluminium: self.castings.apply(CAST_ALUMINIUM, CAST_ALUMINIUM),
            aluminium: self.machined.apply(ALUMINIUM, ALUMINIUM),
            steel: steel(STEEL),
            polished_steel: steel(POLISHED_STEEL),
            forged: steel(FORGED),
            zinc: steel(ZINC),
            cast_iron: self.iron.apply(CAST_IRON, CAST_IRON),
            cover: self.paint.apply(COVER, COVER),
            black: self.plastic.apply(BLACK, BLACK),
            oil: self.oil.apply(OIL, OIL),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn default_surfaces_are_the_reference_materials_and_cousins_follow() {
        let p = Surfaces::default().palette();
        assert_eq!((p.steel, p.zinc, p.cover), (std_mat::STEEL, std_mat::ZINC, std_mat::COVER));
        let mut s = Surfaces::default();
        s.steel.colour = [0.281, 0.565, 0.578];
        s.steel.roughness = 0.14;
        s.paint.colour = [0.0, 0.1, 0.4];
        let p = s.palette();
        assert!((p.zinc.base[0] - 0.33).abs() < 1e-3 && (p.zinc.roughness - 0.13).abs() < 1e-3);
        assert!((p.cover.base[2] - 0.4).abs() < 1e-5 && p.cover.base[0] == 0.0);
    }
}
