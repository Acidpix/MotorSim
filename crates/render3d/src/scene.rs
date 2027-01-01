//! The engine as a 3D scene, built from the simulation's geometry and posed from its snapshots.
//!
//! World frame: metres, x along the crankshaft, z up, crankshaft axis on the x axis (the frame of
//! the acoustic source positions). What the simulation defines is drawn to its true size and
//! position: bore, stroke, rod, pin offset, deck clearance, roof, valves (positions, diameters,
//! lifts), plugs, flame radius, pipe lengths and diameters, volumes. Everything the simulation
//! does not know (block, journals, webs, piston rings, springs, housings) has illustrative
//! proportions scaled on the bore **[S]**, the same ones as the 2D cross-section.

use crate::blackbody::emission_rgb;
use crate::gas::{self, GasFrame, GasOptions};
use crate::engine_parts::{self as ep, HeadPlan};
use crate::mesh::Mesh;
use crate::particles::{FlowFrame, FlowPaths, ParticleOptions};
use crate::parts::{self, Detail, Finish, Group, Source};
use crate::timing::Role;
use crate::timing_parts as tp;
use crate::chain as ch;
use crate::surfaces::{EXHAUST, INTAKE, Palette3, Surfaces};
use crate::route::{self, ElementKind, Layout, Obstacle, PortSite, Site};
use glam::{Mat4, Quat, Vec2, Vec3, Vec4};
use sim_core::engine::snapshot::{EngineGeometry, EngineSnapshot, RoofGeom};
use sim_core::thermal::materials::Material as WallMaterial;
use std::f32::consts::FRAC_PI_2;

/// Index of a mesh in [`EngineScene::meshes`].
pub type MeshId = u32;

/// Material flags.
pub mod flags {
    /// Clipped by the section plane; its back faces are drawn as the cut face.
    pub const CUT: u32 = 1;
    /// Open surface seen from both sides.
    pub const TWO_SIDED: u32 = 2;
    /// Housing shown as a ghost (X-ray view).
    pub const GHOST: u32 = 4;
    /// Inside wall of a duct: seen through the gas of its cells.
    pub const GAS: u32 = 8;
    /// Liquid: its cut face keeps its colour, without hatching.
    pub const LIQUID: u32 = 16;
    /// Coloured film: opaque to its `alpha` only.
    pub const FILM: u32 = 32;
    /// Electric arc: it lights through its own sampling, not when a scattered ray meets it.
    pub const ARC: u32 = 64;
    /// Bits of the surface finish ([`super::finish`]).
    pub const FINISH: u32 = 0xf00;
}

/// Surface finishes drawn by `surface.wgsl`, held in [`flags::FINISH`].
pub mod finish {
    /// Sand-cast aluminium.
    pub const CAST: u32 = 1 << 8;
    /// Cast iron.
    pub const IRON: u32 = 2 << 8;
    /// Turned or milled, about the z axis of the part.
    pub const TURNED: u32 = 3 << 8;
    /// Honed cylinder, about the z axis of the part.
    pub const HONED: u32 = 4 << 8;
    /// Moulded plastic.
    pub const PLASTIC: u32 = 5 << 8;
    /// Rubber.
    pub const RUBBER: u32 = 6 << 8;
    /// Wrinkle paint.
    pub const WRINKLE: u32 = 7 << 8;
    /// Forged, shot-peened.
    pub const PEENED: u32 = 8 << 8;
    /// Drawn or formed tube.
    pub const DRAWN: u32 = 9 << 8;
    /// Zinc plating.
    pub const ZINC: u32 = 10 << 8;
    /// Filter paper.
    pub const PAPER: u32 = 11 << 8;
    /// Face-milled, the cutter fed along the z axis of the part.
    pub const MILLED: u32 = 12 << 8;
}

/// Surface description shared by the raster view and the path tracer (metallic-roughness model;
/// colours are linear sRGB).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Material {
    /// Albedo (dielectric) or F0 reflectance (metal).
    pub base: [f32; 3],
    /// Opacity for the raster view (1 opaque).
    pub alpha: f32,
    /// 0 dielectric, 1 metal.
    pub metallic: f32,
    /// Perceptual roughness (GGX α = roughness²).
    pub roughness: f32,
    /// Emitted radiance, linear sRGB in cd/m² units.
    pub emission: [f32; 3],
    /// Refractive index of a clear dielectric (glass), 0 for an opaque surface.
    pub ior: f32,
    /// [`flags`].
    pub flags: u32,
}

impl Material {
    /// Metal of reflectance `f0` and roughness `r`.
    pub const fn metal(f0: [f32; 3], r: f32) -> Self {
        Material { base: f0, alpha: 1.0, metallic: 1.0, roughness: r, emission: [0.0; 3], ior: 0.0, flags: 0 }
    }
    /// Dielectric of albedo `a` and roughness `r`.
    pub const fn dielectric(a: [f32; 3], r: f32) -> Self {
        Material { base: a, alpha: 1.0, metallic: 0.0, roughness: r, emission: [0.0; 3], ior: 0.0, flags: 0 }
    }
    /// The same with the surface finish `f` of [`finish`].
    pub const fn finished(mut self, f: u32) -> Self {
        self.flags = self.flags & !flags::FINISH | f;
        self
    }
    fn glowing(mut self, t_k: f64, emissivity: f64, on: bool) -> Self {
        if on {
            self.emission = emission_rgb(t_k, emissivity);
        }
        self
    }
}

/// Reference materials. Metal F0 values are measured specular colours (N. Hoffman, "Background:
/// physics and math of shading", SIGGRAPH 2013 course, table of F0 in linear RGB); dielectric
/// albedos and roughnesses are typical surface states **[S]**.
pub mod materials {
    use super::{Material, finish};
    /// Cast aluminium alloy (block, head, piston): aluminium F0 (0.913, 0.922, 0.924), as-cast roughness.
    pub const CAST_ALUMINIUM: Material = Material::metal([0.913, 0.922, 0.924], 0.55).finished(finish::CAST);
    /// Machined aluminium (piston).
    pub const ALUMINIUM: Material = Material::metal([0.913, 0.922, 0.924], 0.32).finished(finish::TURNED);
    /// Forged / machined steel (crankshaft, rods, valves): iron F0 (0.562, 0.565, 0.578).
    pub const STEEL: Material = Material::metal([0.562, 0.565, 0.578], 0.28);
    /// Ground steel (journals, pins).
    pub const POLISHED_STEEL: Material = Material::metal([0.562, 0.565, 0.578], 0.12);
    /// Oxidised exhaust steel.
    pub const EXHAUST_STEEL: Material = Material::metal([0.30, 0.26, 0.23], 0.55);
    /// Black paint / plastic (sump, intake parts).
    pub const BLACK: Material = Material::dielectric([0.03, 0.03, 0.035], 0.55).finished(finish::PLASTIC);
    /// Rods machined from the solid: satin steel with its milling marks.
    pub const ROD: Material = Material::metal([0.562, 0.565, 0.578], 0.3).finished(finish::MILLED);
    /// Zinc-plated fasteners.
    pub const ZINC: Material = Material::metal([0.66, 0.66, 0.64], 0.26).finished(finish::ZINC);
    /// Wrinkle-finish red paint (camshaft covers).
    pub const COVER: Material = Material::dielectric([0.33, 0.012, 0.010], 0.48).finished(finish::WRINKLE);
    /// Alumina insulator of the spark plug.
    pub const CERAMIC: Material = Material::dielectric([0.80, 0.80, 0.78], 0.25);
    /// Sintered steel of the valve seats.
    pub const SEAT: Material = Material::metal([0.62, 0.52, 0.40], 0.30);
    /// Valve guides (copper alloy, F0 between copper and brass).
    pub const BRONZE: Material = Material::metal([0.80, 0.58, 0.36], 0.32);
    /// Chrome-silicon spring wire, shot-peened and oiled: darker and more satin than machined steel
    /// **[S]**.
    pub const SPRING_WIRE: Material = Material::metal([0.33, 0.34, 0.37], 0.36).finished(finish::PEENED);
    /// Cast shaft of the cams, phosphated: dark and satin **[S]**.
    pub const CAM_CORE: Material = Material::metal([0.20, 0.20, 0.21], 0.42).finished(finish::IRON);
    /// Fluorocarbon rubber of the valve stem seals **[S]**.
    pub const SEAL: Material = Material::dielectric([0.030, 0.060, 0.045], 0.45).finished(finish::RUBBER);
    /// Rubber of the timing belt **[S]**.
    pub const BELT: Material = Material::dielectric([0.020, 0.021, 0.024], 0.46).finished(finish::RUBBER);
    /// Nylon fabric on the teeth of the belt, paler and dull **[S]**.
    pub const BELT_FABRIC: Material = Material::dielectric([0.040, 0.041, 0.045], 0.75).finished(finish::RUBBER);
    /// Plates of the timing chain, blued by their heat treatment **[S]**.
    pub const CHAIN: Material = Material::metal([0.30, 0.31, 0.34], 0.34);
    /// Its copper-plated links, which time the engine **[S]**.
    pub const TIMED_LINK: Material = Material::metal([0.95, 0.64, 0.28], 0.30);
    /// Nylon of the blades that guide it **[S]**.
    pub const NYLON: Material = Material::dielectric([0.36, 0.22, 0.09], 0.42);
    /// White ink on the belt, white paint of the timing marks **[S]**.
    pub const PRINT: Material = Material::dielectric([0.72, 0.72, 0.69], 0.6);
    /// Sintered steel of the timing sprockets, steam-treated: sandy grey **[S]**.
    pub const SINTERED: Material = Material::metal([0.50, 0.47, 0.41], 0.52).finished(finish::PEENED);
    /// Seal of the bearing of the tensioner **[S]**.
    pub const TENSIONER_SEAL: Material = Material::dielectric([0.012, 0.075, 0.26], 0.42);
    /// Engine oil in the sump.
    pub const OIL: Material = Material::dielectric([0.30, 0.13, 0.015], 0.04);
    /// Cast iron (flywheel).
    pub const CAST_IRON: Material = Material::metal([0.45, 0.45, 0.46], 0.5).finished(finish::IRON);
}

/// Keeps only the part of a surface inside a cylinder (flames inside the bore).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Clip {
    /// Point on the axis (z = 0 of the clip range).
    pub origin: Vec3,
    /// Unit axis.
    pub axis: Vec3,
    /// Radius, m.
    pub radius: f32,
    /// Axial range from `origin`, m.
    pub z: [f32; 2],
}

/// One drawn object.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Instance {
    /// Mesh.
    pub mesh: MeshId,
    /// Object to world.
    pub transform: Mat4,
    /// Surface.
    pub material: Material,
    /// Optional clipping cylinder.
    pub clip: Option<Clip>,
    /// Range `(first, count)` of [`Frame::cells`] that colours the surface along its mesh
    /// coordinates, instead of the uniform base colour and emission.
    pub cells: Option<(u32, u32)>,
    /// Bore radius at both ends of a duct wall with [`flags::GAS`], m.
    pub bore: [f32; 2],
}

/// Number of meshes of a valve spring between closed and the largest lift: scaling one mesh would
/// flatten its wire.
const SPRING_POSES: MeshId = 12;

/// Surface of one pipe cell; neighbours are interpolated.
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, bytemuck::Pod, bytemuck::Zeroable)]
pub struct CellSurface {
    /// Albedo or F0 reflectance.
    pub base: [f32; 4],
    /// Emitted radiance.
    pub emission: [f32; 4],
    /// Black-body radiance of the gas, cd/m².
    pub glow: [f32; 4],
}

/// How the housings are shown.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default, serde::Serialize, serde::Deserialize)]
pub enum Section {
    /// Closed engine.
    Closed,
    /// Cut along the crankshaft (the half facing the camera removed).
    #[default]
    Longitudinal,
    /// Cut across the crankshaft through the cylinder shown in detail.
    Transverse,
    /// Cut by a horizontal plane.
    Horizontal,
    /// Cut by a plane of any direction.
    Free,
    /// Housings as ghosts (raster) or glass (path tracer).
    XRay,
}

impl Section {
    /// A plane removes a part of the engine.
    pub fn is_cut(self) -> bool {
        matches!(self, Section::Longitudinal | Section::Transverse | Section::Horizontal | Section::Free)
    }
}

/// Side of the section plane that is removed.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default, serde::Serialize, serde::Deserialize)]
pub enum CutSide {
    /// The side of the camera.
    Camera,
    /// The side the plane normal points to.
    #[default]
    Normal,
    /// The other side.
    Opposite,
}

/// Place of the section plane and what it cuts.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct SectionCut {
    /// Distance from the reference place along the plane normal, m.
    pub offset: f32,
    /// Direction of the normal of a free plane: azimuth from +x (front) to +y, degrees.
    pub yaw_deg: f32,
    /// Its elevation, degrees.
    pub pitch_deg: f32,
    /// Removed side.
    pub removed: CutSide,
    /// Cylinder a transverse plane goes through, 0-based (`None`: the one followed).
    pub cylinder: Option<usize>,
    /// Cut the housings.
    pub housings: bool,
    /// Cut the ducts. `None`: except by a longitudinal plane, which would remove a whole side.
    pub ducts: Option<bool>,
    /// Cut the turbochargers.
    pub turbo: bool,
    /// Cut the moving parts (pistons, rods, valves, crankshaft).
    pub moving: bool,
    /// Leave the moving parts of the removed side in the air (a longitudinal plane always does).
    pub keep_loose: bool,
    /// Hatched cut faces.
    pub hatch: bool,
    /// Ducts and turbochargers of clear glass, to see the gas run inside.
    pub clear_ducts: bool,
}

impl Default for SectionCut {
    fn default() -> Self {
        SectionCut { offset: 0.0, yaw_deg: 90.0, pitch_deg: 0.0, removed: CutSide::Normal, cylinder: None, housings: true, ducts: None, turbo: true, moving: false, keep_loose: false, hatch: true, clear_ducts: false }
    }
}

/// How gases and colours are shown.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default, serde::Serialize, serde::Deserialize)]
pub enum Look {
    /// What a camera would see: bare materials, the light of hot bodies at their simulated
    /// temperatures, the blue flame front and the fuel droplets. Air and burned gas are invisible.
    #[default]
    #[serde(alias = "Realistic", alias = "BlackBody")]
    Real,
    /// Data palette of the 2D views.
    Data,
}

/// Families of parts shown.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct Visible {
    /// Block, head, liners and sump.
    pub housings: bool,
    /// Cover of the timing drive, shown with the housings.
    pub timing_cover: bool,
    /// Pipes, volumes and their fittings.
    pub ducts: bool,
    /// Turbochargers.
    pub turbo: bool,
    /// Screws, clamps and weld beads.
    pub details: bool,
    /// Camshafts, valves and springs, and the belt that drives them.
    pub valve_gear: bool,
    /// Pistons, rods, crankshaft and wheels.
    pub crank: bool,
    /// Oil in the sump.
    pub oil: bool,
}

impl Default for Visible {
    fn default() -> Self {
        Visible { housings: true, timing_cover: true, ducts: true, turbo: true, details: true, valve_gear: true, crank: true, oil: true }
    }
}

/// Display options.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SceneOptions {
    /// Housing display.
    pub section: Section,
    /// Section plane.
    pub cut: SectionCut,
    /// Colours.
    pub look: Look,
    /// Flame and glow of the gases (not in the [`Look::Data`] colours).
    pub medium: GasOptions,
    /// Particles; in the [`Look::Data`] colours they take those of the gas around them.
    pub particles: ParticleOptions,
    /// Camera position (the section removes the half facing it).
    pub camera: Vec3,
    /// Colour the gas in the cylinders and pipes with the data palette.
    pub gas: bool,
    /// Colour the walls with the data palette from their simulated temperature.
    pub wall_colors: bool,
    /// Thermal emission of hot walls (black body at the simulated temperature).
    pub glow: bool,
    /// Draw the flame fronts.
    pub flame: bool,
    /// How long a spark stays in the eye, s of simulated time (see [`crate::spark::glow`]).
    pub spark_persistence: f64,
    /// Opacity of the data colours in clear ducts and cylinders.
    pub colour_opacity: f32,
    /// Surface states.
    pub surfaces: Surfaces,
    /// Families of parts shown.
    pub visible: Visible,
    /// Luminance of a white diffuse surface under the current lighting, cd/m², used to make the
    /// data colours of the flame visible whatever the exposure.
    pub reference_luminance: f32,
}

impl Default for SceneOptions {
    fn default() -> Self {
        SceneOptions { section: Section::Longitudinal, cut: SectionCut::default(), look: Look::Data, medium: GasOptions::default(), particles: ParticleOptions::default(), camera: Vec3::new(0.5, 1.0, 0.5), gas: true, wall_colors: false, glow: true, flame: true, spark_persistence: 0.0, colour_opacity: 0.35, surfaces: Surfaces::default(), visible: Visible::default(), reference_luminance: 100.0 }
    }
}

/// Data colours, supplied by the application so the 3D view matches the 2D views.
pub trait Palette {
    /// Colour of a gas state (linear sRGB, 0..1).
    fn gas(&self, p: f64, t: f64, y_burned: f64, y_fuel: f64) -> [f32; 3];
    /// Colour of a wall temperature (linear sRGB, 0..1).
    fn wall(&self, t: f64) -> [f32; 3];
}

/// Part shown alone by [`EngineScene::keep_part`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PartView {
    /// First head, with its seats and guides.
    Head,
    /// Valves of the first cylinder, with their springs.
    Valves,
    /// First piston, with its rings and pin.
    Piston,
    /// First connecting rod.
    Rod,
    /// Crankshaft, flywheel and pulley.
    Crank,
    /// First spark plug.
    Plug,
    /// Camshafts.
    Camshafts,
    /// Block, liners and bearing walls.
    Block,
    /// Timing drive without its cover.
    Timing,
}

/// A posed scene.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Frame {
    /// Objects.
    pub instances: Vec<Instance>,
    /// Surfaces of the pipe cells (see [`Instance::cells`]).
    pub cells: Vec<CellSurface>,
    /// Gases of the cylinders and their appearance.
    pub gas: GasFrame,
    /// Flow that carries the particles.
    pub flow: FlowFrame,
    /// Particles.
    pub particles: ParticleOptions,
    /// Section plane `(n, d)`: points with `n·p + d > 0` are removed from [`flags::CUT`] objects.
    pub plane: Option<Vec4>,
    /// Bright rim of the clear parts in the raster view.
    pub rim: f32,
    /// Colour transmitted by the clear parts in the traced views.
    pub glass: [f32; 3],
    /// Meshes that are the successive shapes of one part.
    pub pose_sets: Vec<std::ops::Range<MeshId>>,
}

/// Thickness of the piston under its bowl over the bore **[S]**.
const BOWL_FLOOR: f32 = 0.06;

/// Derived dimensions, m (f32).
#[derive(Debug, Clone, PartialEq)]
pub struct Dims {
    /// Bore.
    pub b: f32,
    /// Crank radius.
    pub r: f32,
    /// Rod length.
    pub l: f32,
    /// Pin offset (lateral position of the bore axis).
    pub e: f32,
    /// Pin axis to crown.
    pub pin_to_crown: f32,
    /// Pin axis to skirt bottom.
    pub skirt: f32,
    /// Deck plane height above the crank axis.
    pub deck: f32,
    /// Roof height above the deck at the bore axis.
    pub roof_h: f32,
    /// Bottom of the bores.
    pub bore_bottom: f32,
    /// Top of the head.
    pub head_top: f32,
    /// Distance between neighbouring throws (or a default for one cylinder).
    pub pitch: f32,
    /// Housing width.
    pub width: f32,
    /// Main journal radius.
    pub rj: f32,
    /// Crankpin radius.
    pub rp: f32,
    /// Web thickness.
    pub tw: f32,
    /// Crankpin length.
    pub pl: f32,
    /// Smallest distance between two throws along the crankshaft.
    pub near: f32,
    /// Counterweight radius.
    pub rc: f32,
    /// Axis tilt of each bank about x, rad.
    pub tilt: Vec<f32>,
}

impl Dims {
    pub(crate) fn new(g: &EngineGeometry) -> Dims {
        let fin = |x: f64, d: f64| if x.is_finite() && x > 0.0 { x as f32 } else { d as f32 };
        let b = fin(g.bore, 0.08).max(0.01);
        let r = fin(g.stroke, 0.08).max(0.004) / 2.0;
        let l = fin(g.rod_length, 0.15).max(1.2 * r);
        let e = if g.pin_offset.is_finite() { g.pin_offset as f32 } else { 0.0 };
        let dc = if g.deck_clearance.is_finite() { g.deck_clearance.max(0.0) as f32 } else { 0.001 };
        // Piston proportions of the 2D cross-section: pin to crown 0.30 B, total height 0.55 B [S]. A bowl raises the
        // crown until the small end of the rod turns under its floor.
        let bowl = g.bowl.map_or(0.0, |(_, depth)| depth as f32);
        let pin_to_crown = (0.30 * b).max(if bowl > 0.0 { bowl + BOWL_FLOOR * b + 0.19 * b } else { 0.0 });
        let skirt = 0.25 * b;
        let s_tdc = ((r + l).powi(2) - e * e).max(0.0).sqrt();
        let s_bdc = ((l - r).powi(2) - e * e).max(0.0).sqrt();
        let deck = s_tdc + pin_to_crown + dc;
        let roof_h = match g.roof {
            RoofGeom::Flat => 0.0,
            RoofGeom::PentRoof(..) => g.roof.pent(0.5 * b as f64).map_or(0.0, |p| p.top() as f32),
            RoofGeom::Hemispherical => 0.5 * b,
        };
        let mut axial: Vec<f32> = g.cylinders.iter().filter(|c| c.bank == 0).map(|c| c.axial as f32).collect();
        axial.sort_by(f32::total_cmp);
        let pitch = axial.windows(2).map(|w| w[1] - w[0]).filter(|d| *d > 1e-4).fold(f32::MAX, f32::min);
        let pitch = if pitch == f32::MAX { 1.25 * b } else { pitch.max(0.6 * b) };
        // Two rods side by side on neighbouring throws (V engines) leave less room along the crank.
        let mut all: Vec<f32> = g.cylinders.iter().map(|c| c.axial as f32).collect();
        all.sort_by(f32::total_cmp);
        let near = all.windows(2).map(|w| w[1] - w[0]).filter(|d| *d > 1e-4).fold(f32::MAX, f32::min);
        let narrow = (0.97 * near / (0.72 * b)).clamp(0.3, 1.0);
        let rj = 0.32 * b;
        let rp = (0.28 * b).min(0.9 * r + 0.15 * b);
        let rc = (r + 0.35 * b).min(0.95 * (l - r - skirt).max(r));
        let banks = g.cylinders.iter().map(|c| c.bank).max().unwrap_or(0) + 1;
        let ba = if g.bank_angle.is_finite() { g.bank_angle as f32 } else { 0.0 };
        let tilt = (0..banks).map(|k| if banks == 1 { 0.0 } else if k == 0 { -ba / 2.0 } else { ba / 2.0 }).collect();
        let mut dims = Dims {
            b,
            r,
            l,
            e,
            pin_to_crown,
            skirt,
            deck,
            roof_h,
            bore_bottom: s_bdc - 0.15 * b,
            head_top: deck + roof_h + 0.55 * b,
            pitch,
            width: 1.6 * b,
            rj,
            rp,
            tw: 0.16 * b * narrow,
            pl: 0.40 * b * narrow,
            near,
            rc,
            tilt,
        };
        crate::two_stroke::fit(g, &mut dims);
        dims
    }

    /// Height of the centre of a port flange of radius `r` above the crank axis.
    pub fn port_height(&self, r: f32) -> f32 {
        self.deck + (self.roof_h + 0.22 * self.b).max(r + 0.10 * self.b)
    }

    /// Length of the stem of a valve from its face to its tip.
    pub fn stem(&self, roof: RoofGeom, v: &sim_core::engine::snapshot::ValveGeom) -> f32 {
        let (x, y) = (v.x as f32, v.y as f32);
        let seat = self.deck + self.roof_at(roof, x, y);
        ((self.head_top - 0.05 * self.b - seat) / self.roof_axis(roof, x, y).z.max(0.3)).max(1.5 * v.head_diameter as f32)
    }

    /// Roof height above the deck at head-plane point (x, y).
    pub fn roof_at(&self, roof: RoofGeom, x: f32, y: f32) -> f32 {
        let rb = 0.5 * self.b;
        match roof {
            RoofGeom::Flat => 0.0,
            RoofGeom::PentRoof(..) => roof.pent(rb as f64).map_or(0.0, |p| p.height(x as f64) as f32),
            RoofGeom::Hemispherical => (rb * rb - x * x - y * y).max(0.0).sqrt(),
        }
    }

    /// Valve and plug axis (unit, head-plane frame, pointing out of the chamber) at (x, y).
    pub fn roof_axis(&self, roof: RoofGeom, x: f32, y: f32) -> Vec3 {
        match roof {
            RoofGeom::Flat => Vec3::Z,
            // On the ridge (central plug): along the bore.
            RoofGeom::PentRoof(..) => roof.pent(0.5 * self.b as f64).map_or(Vec3::Z, |p| {
                let off = x - p.ridge() as f32;
                if off.abs() < 0.01 * self.b { Vec3::Z } else { Vec3::new(off.signum() * p.slope(x as f64) as f32, 0.0, 1.0).normalize() }
            }),
            RoofGeom::Hemispherical => Vec3::new(x, y, self.roof_at(roof, x, y)).normalize_or(Vec3::Z),
        }
    }
}

/// Mesh ids of the fixed parts.
#[derive(Debug, Clone, Default, PartialEq)]
struct Ids {
    cylinder: MeshId,
    cylinder_lo: MeshId,
    sphere: MeshId,
    cuboid: MeshId,
    annulus: MeshId,
    torus: MeshId,
    piston: MeshId,
    /// Top of the piston, its rings, the coating of its skirt.
    crown: MeshId,
    rings: MeshId,
    coating: MeshId,
    rod: MeshId,
    /// Webs of a throw of the crankshaft, its ground journals.
    throw: MeshId,
    journals: MeshId,
    flywheel: MeshId,
    /// Spring of each valve.
    /// Springs, a set for each valve: first mesh of its poses, from closed to the largest lift.
    springs: Vec<MeshId>,
    /// Cup and stem seal under each spring.
    cups: Vec<(MeshId, MeshId)>,
    plug_metal: MeshId,
    plug_ceramic: MeshId,
    plug_tips: MeshId,
    /// First of the [`crate::spark::SHAPES`] shapes of the arc.
    arcs: MeshId,
    /// Steel parts and moulded body of an injector, fuel rail of each bank (world frame).
    injector: Option<(MeshId, MeshId)>,
    rails: Vec<MeshId>,
    bore: MeshId,
    /// Chamber walls of each head, in the frame of the bank.
    chambers: Vec<MeshId>,
    /// Block with its crankcase, bearing walls, sump, timing cover, screws, fins (world frame).
    block: MeshId,
    bulkheads: MeshId,
    sump: MeshId,
    front: MeshId,
    screws: MeshId,
    fins: Option<MeshId>,
    /// Per bank, in its frame.
    head: Vec<MeshId>,
    cover: Vec<MeshId>,
    trim: Vec<MeshId>,
    gasket: Vec<MeshId>,
    /// Camshaft of one cylinder, in the order of `HeadPlan::cams`.
    cams: Vec<MeshId>,
    /// Flanks of its lobes, in the same order.
    cam_flanks: Vec<MeshId>,
    /// Journals and cast shaft of every camshaft: those of the first bank, then those of the second.
    cam_shafts: Vec<(MeshId, MeshId)>,
    rod_bolts: MeshId,
    /// Bush of the small end of a rod, bearing shells of its big end.
    bush: MeshId,
    shells: MeshId,
    /// Piston pin (local: axis along y, centred), end of the crankshaft (unit cylinder).
    pin: MeshId,
    crank_end: MeshId,
    /// Sphere of the particles, in the traced views.
    bead: MeshId,
    pulley: MeshId,
    valves: Vec<MeshId>,
    /// Retainer and collets of each valve.
    keepers: Vec<MeshId>,
    /// Finger of each valve (its body, its ground parts) and hydraulic adjuster, in the frame of the finger.
    fingers: Vec<[MeshId; 3]>,
    /// Bucket of each valve, when they drive the valves in place of fingers.
    buckets: Vec<MeshId>,
    /// Seat insert and guide of each valve.
    seats: Vec<(MeshId, MeshId)>,
    /// Shaft between the lobes (unit cylinder).
    /// First of the [`ep::OIL_POSES`] shapes of the oil in the sump (world frame).
    oil: Option<MeshId>,
    timing: Option<TimingIds>,
    chain: Option<ChainIds>,
    /// Compressor and turbine wheels of every placed turbocharger, with its element index.
    wheels: Vec<(usize, MeshId, MeshId)>,
}

/// Meshes of the timing drive.
#[derive(Debug, Clone, Default, PartialEq)]
struct TimingIds {
    /// Of the main belt then of those between camshafts: first shape of the rubber, first of the fabric.
    belts: Vec<(MeshId, MeshId)>,
    /// Body, screws and paint of the sprockets of each belt, in the order of its wheels.
    sprockets: Vec<Vec<Option<[MeshId; 3]>>>,
    /// Drum and seal of the rollers.
    roller: (MeshId, MeshId),
    /// Print on the main belt: mesh, place at rest.
    marks: Vec<(MeshId, f32)>,
    /// End of a camshaft (unit cylinder).
    snout: MeshId,
    /// Back plate, mounts, seals, paint, screws of the cover (world frame).
    fixed: [MeshId; 5],
}

/// Meshes of the timing chains.
#[derive(Debug, Clone, Default, PartialEq)]
struct ChainIds {
    /// Inner and outer link of each chain.
    links: Vec<[MeshId; 2]>,
    /// Numbers of its coloured links.
    timed: Vec<Vec<usize>>,
    /// Body, screws and paint of the sprockets of each chain, in the order of its wheels.
    sprockets: Vec<Vec<Option<[MeshId; 3]>>>,
    /// End of a camshaft (unit cylinder).
    snout: MeshId,
    /// Faces and backs of the blades, their screws (world frame).
    blades: [MeshId; 3],
    /// Screws of the cover around the crankshaft (world frame).
    screws: MeshId,
    /// Front walls of the covers over the camshafts (world frame).
    covers: Vec<MeshId>,
}

impl ChainIds {
    fn link(&self, m: MeshId) -> bool {
        self.links.as_flattened().contains(&m)
    }
    fn sprocket(&self, m: MeshId) -> bool {
        self.sprockets.iter().flatten().flatten().any(|s| s.contains(&m))
    }
    /// Part of the drive, its walls and their screws left out.
    fn gear(&self, m: MeshId) -> bool {
        self.link(m) || self.sprocket(m) || self.snout == m || self.blades.contains(&m)
    }
}

impl TimingIds {
    fn belt(&self, m: MeshId) -> bool {
        self.belts.iter().any(|b| (b.0..b.0 + tp::BELT_POSES).contains(&m) || (b.1..b.1 + tp::BELT_POSES).contains(&m)) || self.marks.iter().any(|k| k.0 == m)
    }
    fn sprocket(&self, m: MeshId) -> bool {
        self.sprockets.iter().flatten().flatten().any(|s| s.contains(&m))
    }
    /// Part that turns or runs.
    fn moving(&self, m: MeshId) -> bool {
        self.belt(m) || self.sprocket(m) || self.snout == m || self.roller.0 == m || self.roller.1 == m
    }
}

/// A fixed duct part: one or several [`parts::Part`]s of the same surface.
#[derive(Debug, Clone)]
struct DuctPart {
    mesh: MeshId,
    finish: Finish,
    source: Source,
    inside: bool,
    volume: Option<usize>,
    in_head: bool,
    group: Group,
}

/// The engine scene: meshes built once per geometry, posed per snapshot.
#[derive(Debug, Clone)]
pub struct EngineScene {
    /// All meshes.
    pub meshes: Vec<Mesh>,
    /// Lighter versions of each mesh, for the views from afar.
    pub lighter: Vec<Vec<crate::lod::Lighter>>,
    /// Geometry the scene was built from.
    pub geometry: EngineGeometry,
    /// The engine as it was given, when its cylinders are drawn farther apart.
    source: Option<EngineGeometry>,
    /// Derived dimensions.
    pub dims: Dims,
    /// Placed duct system.
    pub layout: Layout,
    ids: Ids,
    ducts: Vec<DuctPart>,
    /// Crankshaft extent along x.
    crank_x: [f32; 2],
    /// Head and valve gear dimensions.
    plan: HeadPlan,
    /// Middle of the spark gaps of a head of side +1, from the centre of its deck.
    gaps: Vec<Vec3>,
    /// Stem length of each valve, m.
    stem: Vec<f32>,
    /// Closed spring height and largest lift of each valve, m.
    spring_len: Vec<(f32, f32)>,
    /// Each carburettor: its sizes, its place in the world and its parts (`None`: not placed).
    carburettors: Vec<Option<(crate::carburettor::Venturi, Mat4, Vec<DrawnPart>)>>,
    /// Reed blocks: cylinder, place, parts.
    reeds: Vec<(usize, Mat4, Vec<ReedPart>)>,
    /// Place of the injector of each cylinder, world frame.
    injectors: Vec<Option<ep::InjectorSite>>,
    /// Heads as closed solids.
    #[cfg(test)]
    solid_heads: Vec<Mesh>,
    /// Bounds of every mesh.
    boxes: Vec<(Vec3, Vec3)>,
}

/// What the cam of a valve runs on: the roller of its finger or the dome of its bucket. Its radius, and its centre
/// for a lift of the valve seen from the camshaft: towards the valve, and across (head side +1).
fn follower(g: &EngineGeometry, d: &Dims, plan: &HeadPlan, v: &sim_core::engine::snapshot::ValveGeom, cam: &ep::Cam) -> (f32, impl Fn(f32) -> Vec2) {
    // In the frame of the bank: the centre at rest, then as it moves.
    let (r, at): (f32, Box<dyn Fn(f32) -> Vec3>) = if plan.buckets {
        let (bucket, place) = ep::bucket_place(g, d, plan, 1.0, 0.0, v);
        (bucket.dome, Box::new(move |lift| place.transform_point3(Vec3::Z * (bucket.top - bucket.dome - lift))))
    } else {
        let (finger, place) = ep::finger_place(g, d, plan, 1.0, 0.0, v);
        (finger.r, Box::new(move |lift| { let c = finger.roller_at(lift); place.transform_point3(Vec3::new(c.x, 0.0, c.y)) }))
    };
    let (cam_at, dir) = (Vec2::new(cam.x, cam.z), -cam.axis);
    (r, move |lift| { let c = at(lift); let top = Vec2::new(c.x, c.z) - cam_at; Vec2::new(top.dot(dir), top.dot(dir.perp())) })
}

/// A part of the carburettor.
type DrawnPart = (MeshId, Material, crate::carburettor::Motion);
/// One part of a reed block: mesh, material and the reed segment it moves, if any.
type ReedPart = (MeshId, Material, Option<crate::reed::Segment>);

/// Axial places of the first and last cylinders of a bank (the first larger than the last: none).
fn bank_span(g: &EngineGeometry, bank: usize) -> (f32, f32) {
    g.cylinders.iter().filter(|c| c.bank == bank).fold((f32::MAX, f32::MIN), |(l, h), c| (l.min(c.axial as f32), h.max(c.axial as f32)))
}

/// Width of a cam lobe, m **[S]**.
pub(crate) fn lobe_width(v: &sim_core::engine::snapshot::ValveGeom) -> f32 {
    (0.32 * v.head_diameter as f32).min(0.011)
}

/// Rotation taking +z to `axis`.
fn z_to(axis: Vec3) -> Mat4 {
    Mat4::from_quat(Quat::from_rotation_arc(Vec3::Z, axis.normalize_or(Vec3::Z)))
}

/// Unit-cylinder transform from `a` to `b` with radius `r`.
fn segment(a: Vec3, b: Vec3, r: f32) -> Mat4 {
    let d = b - a;
    Mat4::from_translation(a) * z_to(d) * Mat4::from_scale(Vec3::new(r, r, d.length().max(1e-6)))
}

/// Convex hull (Andrew's monotone chain), counter-clockwise.
pub(crate) fn hull(mut pts: Vec<Vec2>) -> Vec<Vec2> {
    pts.sort_by(|a, b| a.x.total_cmp(&b.x).then(a.y.total_cmp(&b.y)));
    pts.dedup_by(|a, b| a.distance(*b) < 1e-7);
    if pts.len() < 3 {
        return pts;
    }
    let cross = |o: Vec2, a: Vec2, b: Vec2| (a - o).perp_dot(b - o);
    let mut lower: Vec<Vec2> = Vec::new();
    for &p in &pts {
        while lower.len() >= 2 && cross(lower[lower.len() - 2], lower[lower.len() - 1], p) <= 0.0 {
            lower.pop();
        }
        lower.push(p);
    }
    let mut upper: Vec<Vec2> = Vec::new();
    for &p in pts.iter().rev() {
        while upper.len() >= 2 && cross(upper[upper.len() - 2], upper[upper.len() - 1], p) <= 0.0 {
            upper.pop();
        }
        upper.push(p);
    }
    lower.pop();
    upper.pop();
    lower.extend(upper);
    lower
}

/// Piston dome on the crown (piston frame, crown plane at `z0`): the roof surface lowered by
/// `roof_h − dome` and clipped at the crown plane, as in sim-core `Chamber::dome_height`. A polar
/// height field over the crown disc of radius `rr`, plus a vertical wall at the rim where the dome
/// reaches the edge.
fn dome_cap(d: &Dims, roof: RoofGeom, dome: f32, rr: f32, z0: f32) -> Mesh {
    let lowered = d.roof_h - dome;
    let h = |x: f32, y: f32| (d.roof_at(roof, x, y) - lowered).max(0.0);
    let (rings, segs) = (36usize, 96usize);
    let mut m = Mesh::default();
    let e = 1e-4 * d.b;
    let normal = |x: f32, y: f32| {
        let hx = (h(x + e, y) - h(x - e, y)) / (2.0 * e);
        let hy = (h(x, y + e) - h(x, y - e)) / (2.0 * e);
        Vec3::new(-hx, -hy, 1.0).normalize()
    };
    // Centred on the ridge, which rays at right angles then follow; `edge`: end of a ray on the rim.
    let cx = roof.pent(0.5 * d.b as f64).map_or(0.0, |p| p.ridge() as f32).clamp(-0.9 * rr, 0.9 * rr);
    let edge = |a: f32| {
        let l = (rr * rr - (cx * a.sin()).powi(2)).max(0.0).sqrt() - cx * a.cos();
        (cx + l * a.cos(), l * a.sin())
    };
    // Top surface: centre vertex, then rings.
    let c = m.vertex(Vec3::new(cx, 0.0, z0 + h(cx, 0.0)), Vec3::Z);
    let mut idx = vec![vec![0u32; segs]; rings];
    for (i, row) in idx.iter_mut().enumerate() {
        let t = (i + 1) as f32 / rings as f32;
        for (j, v) in row.iter_mut().enumerate() {
            let a = j as f32 / segs as f32 * std::f32::consts::TAU;
            let (ex, ey) = edge(a);
            let (x, y) = (cx + (ex - cx) * t, ey * t);
            *v = m.vertex(Vec3::new(x, y, z0 + h(x, y) + 1e-5 * d.b), normal(x, y));
        }
    }
    for j in 0..segs {
        let k = (j + 1) % segs;
        m.tri(c, idx[0][j], idx[0][k]);
        for i in 0..rings - 1 {
            m.quad(idx[i][j], idx[i + 1][j], idx[i + 1][k], idx[i][k]);
        }
    }
    // Rim wall where the dome meets the edge of the crown.
    for j in 0..segs {
        let k = (j + 1) % segs;
        let (a0, a1) = (j as f32 / segs as f32 * std::f32::consts::TAU, k as f32 / segs as f32 * std::f32::consts::TAU);
        let ((x0, y0), (x1, y1)) = (edge(a0), edge(a1));
        let (h0, h1) = (h(x0, y0), h(x1, y1));
        if h0 <= 0.0 && h1 <= 0.0 {
            continue;
        }
        let (n0, n1) = (Vec3::new(x0, y0, 0.0) / rr, Vec3::new(x1, y1, 0.0) / rr);
        let b0 = m.vertex(Vec3::new(x0, y0, z0), n0);
        let b1 = m.vertex(Vec3::new(x1, y1, z0), n1);
        let t1 = m.vertex(Vec3::new(x1, y1, z0 + h1), n1);
        let t0 = m.vertex(Vec3::new(x0, y0, z0 + h0), n0);
        m.quad(b0, b1, t1, t0);
    }
    m
}

impl EngineScene {
    /// The engine it was built for, the cylinders of which may be drawn farther apart.
    pub fn built_for(&self) -> &EngineGeometry {
        self.source.as_ref().unwrap_or(&self.geometry)
    }

    /// Outer surfaces of the ducts and vessels.
    #[cfg(test)]
    pub(crate) fn duct_surfaces(&self) -> impl Iterator<Item = &Mesh> {
        self.ducts.iter().filter(|d| !d.inside).map(|d| &self.meshes[d.mesh as usize])
    }

    /// Builds the meshes and the duct layout for `geometry`.
    pub fn new(geometry: &EngineGeometry) -> EngineScene {
        EngineScene::with_detail(geometry, Detail(1.0))
    }

    /// Same with a mesh fineness.
    pub fn with_detail(geometry: &EngineGeometry, detail: Detail) -> EngineScene {
        let source = geometry;
        let spread = crate::two_stroke::spread(geometry);
        let geometry = spread.as_ref().unwrap_or(geometry);
        let ported = geometry.two_stroke.is_some();
        let mut d = Dims::new(geometry);
        let plan = ep::fit_head(geometry, &mut d);
        let mut meshes: Vec<Mesh> = Vec::new();
        let mut add = |m: Mesh| -> MeshId {
            meshes.push(m);
            (meshes.len() - 1) as MeshId
        };
        let b = d.b;
        let mut ids = Ids {
            cylinder: add(Mesh::cylinder(64)),
            cylinder_lo: add(Mesh::cylinder(20)),
            crank_end: add(Mesh::cylinder(72)),
            sphere: add(Mesh::sphere(48, 24)),
            cuboid: add(Mesh::cuboid()),
            annulus: add(Mesh::annulus(0.78, 48)),
            torus: add(Mesh::torus(1.0, 0.45, 48, 16)),
            ..Ids::default()
        };

        // Piston (local: z along the bore axis, z = 0 on the pin axis) with three ring grooves.
        let rr = 0.5 * b * 0.996;
        let g = 0.018 * b;
        let (pc, sk) = (d.pin_to_crown, d.skirt);
        // Two plain rings on a two-stroke.
        let grooves = if ported { vec![pc - 0.075 * b, pc - 0.135 * b] } else { vec![pc - 0.085 * b, pc - 0.135 * b, pc - 0.185 * b] };
        let gw = 0.022 * b;
        let _ = sk;
        // Crown and ring belt; the skirt hangs below.
        let lowest = grooves[grooves.len() - 1];
        let belt = lowest - 0.03 * b;
        // Hollow under the crown, where the small end of the rod turns.
        let bowl = geometry.bowl.map(|(r, depth)| ((r as f32).min(rr - 0.08 * b), depth as f32));
        let (ri, cav) = (0.37 * b, pc - bowl.map_or(0.09 * b, |(_, depth)| depth + BOWL_FLOOR * b));
        let mut prof = vec![(0.0, cav), (ri - 0.04 * b, cav), (ri, cav - 0.04 * b), (ri, belt), (rr, belt), (rr, lowest)];
        for (i, &gz) in grooves.iter().rev().enumerate() {
            prof.extend_from_slice(&[(rr - g, gz), (rr - g, gz + gw), (rr, gz + gw)]);
            let next = if i + 1 < grooves.len() { grooves[grooves.len() - 2 - i] } else { pc - 0.012 * b };
            prof.push((rr, next));
        }
        prof.push((rr - 0.012 * b, pc));
        // The face the flame marks, apart from the rest.
        let mut face = vec![(rr - 0.012 * b, pc)];
        match bowl {
            Some((r, depth)) => face.extend_from_slice(&[(r, pc), (r, pc - depth), (0.0, pc - depth)]),
            None => face.push((0.0, pc)),
        }
        let mut piston = Mesh::lathe_soft(&prof, 144, 0.004 * b);
        let mut crown = Mesh::lathe_soft(&face, 144, 0.02 * b);
        let q = detail.0.clamp(0.4, 2.0);
        piston.append(&if ported { crate::two_stroke::piston_skirt(geometry, &d, rr, belt, cav, 0.11 * b, q) } else { ep::piston_skirt(&d, rr, belt, cav, 0.11 * b, q) });
        let dome = (geometry.dome_height as f32).clamp(0.0, d.roof_h);
        if dome.is_finite() && dome > 0.0 {
            crown.append(&dome_cap(&d, geometry.roof, dome, rr - 0.012 * b, pc));
        }
        ids.piston = add(piston);
        ids.crown = add(crown);
        ids.rings = add(if let [top, second, oil] = grooves[..] { ep::piston_rings(b, rr, [top, second, oil], gw, g) } else { crate::two_stroke::rings(b, rr, &grooves, gw, g) });
        ids.coating = add(if ported { Mesh::default() } else { ep::skirt_coating(rr - ep::SKIRT_STEP * b + 0.0001, 0.03 * b - d.skirt, belt - 0.05 * b) });

        // Connecting rod (local: small end at the origin, big end at −l on z, pin axis along y).
        let pin_r = 0.11 * b;
        let (rod, rod_bolts, bush, shells) = if ported {
            let (rod, small, big) = crate::two_stroke::rod(&d, pin_r, q);
            (rod, Mesh::default(), small, big)
        } else {
            ep::rod(&d, pin_r, q)
        };
        ids.pin = add(ep::piston_pin(b, pin_r));
        ids.rod = add(rod);
        ids.rod_bolts = add(rod_bolts);
        ids.bush = add(bush);
        ids.shells = add(shells);
        ids.bead = add(Mesh::sphere(12, 6));

        // Crank throw (local: x along the crankshaft, crankpin at +z, distance r).
        let (tw, pl) = (d.tw, d.pl);
        let half = (0.5 * d.pitch.max(pl + 2.0 * tw + 0.1 * b)).min(0.5 * d.near);
        let (webs, journals) = if ported { crate::two_stroke::throw(&d, half, q) } else { ep::throw(&d, half, q) };
        ids.throw = add(webs);
        ids.journals = add(journals);

        let (fly, pulley) = if ported { (crate::two_stroke::pinion(&d), Mesh::default()) } else { ep::wheels(&d) };
        ids.flywheel = add(fly);
        ids.pulley = add(pulley);

        // Valves: head with seat face and tulip, stem, retainer (local: face at z = 0, stem along +z).
        let mut stem = Vec::new();
        let (mut spring_len, mut springs_of) = (Vec::new(), Vec::new());
        for v in &geometry.valves {
            let dh = (v.head_diameter as f32).max(0.004);
            let ds = (v.stem_diameter as f32).clamp(0.002, 0.5 * dh);
            let len = d.stem(geometry.roof, v);
            let (valve, keeper) = ep::valve(dh, ds, len);
            ids.valves.push(add(valve));
            ids.keepers.push(add(keeper));
            if plan.buckets {
                let base = plan.cams.iter().find(|c| c.exhaust == v.exhaust).map_or(0.01, |c| c.base);
                ids.buckets.push(add(ep::bucket(geometry, v, base).mesh()));
            } else {
                let finger = crate::finger::Finger::new(dh, lobe_width(v));
                let (body, ground) = finger.mesh();
                ids.fingers.push([add(body), add(ground), add(finger.adjuster())]);
            }
            let (_, l0) = ep::spring_place(len, dh);
            // The guide comes with the ports, that it must not enter.
            ids.seats.push((add(ep::seat(geometry, v)), add(Mesh::default())));
            stem.push(len);
            let height = ep::spring_height(dh, l0);
            let lift = geometry.lift_curves[usize::from(v.exhaust)].iter().fold(0.0, |m: f64, &x| m.max(x)) as f32;
            let lift = if lift > 0.0 { lift } else { 0.28 * dh }.min(0.6 * height);
            let shape = ep::Spring::new(dh, height, lift);
            // The valves of a kind share their meshes.
            let same = springs_of.iter().position(|s| *s == (shape, height, lift));
            springs_of.push((shape, height, lift));
            ids.springs.push(match same {
                Some(k) => ids.springs[k],
                None => (0..SPRING_POSES).map(|k| add(shape.mesh(height - lift * k as f32 / (SPRING_POSES - 1) as f32))).min().unwrap_or(0),
            });
            let (cup, seal) = ep::spring_cup(dh, 0.5 * ds);
            ids.cups.push((add(cup), add(seal)));
            spring_len.push((height, lift));
        }

        // Spark plug (local: tip at the origin, axis +z).
        let (metal, ceramic, tips) = ep::spark_plug(ep::plug_size(geometry, &d, &plan));
        ids.plug_metal = add(metal);
        ids.plug_ceramic = add(ceramic);
        ids.plug_tips = add(tips);
        ids.arcs = crate::spark::shapes().into_iter().map(&mut add).min().unwrap_or(0);
        // Middle of the gaps, from the centre of the deck.
        let gaps = geometry.plugs.iter().map(|p| { let (tip, u) = ep::plug_frame(geometry, &d, &plan, 1.0, 0.0, p); tip - u * ep::GAP_DEPTH - Vec3::new(d.e, 0.0, d.deck) }).collect();

        // Bore liner (local: bore axis, deck at z = 0).
        let (bz, ro) = (d.bore_bottom - d.deck, 0.5 * b + ep::LINER);
        // A two-stroke has its port windows through it.
        ids.bore = add(if ported {
            crate::two_stroke::liner(geometry, &d)
        } else {
            Mesh::lathe(&[(0.5 * b, bz), (ro, bz), (ro, 0.0), (0.5 * b, 0.0), (0.5 * b, bz)], 96)
        });

        // Housings: planned here, built once the ports are routed through the head.
        let ax_all: Vec<f32> = geometry.cylinders.iter().map(|c| c.axial as f32).collect();
        let (amin, amax) = ax_all.iter().fold((f32::MAX, f32::MIN), |(a, z), &x| (a.min(x), z.max(x)));
        let (amin, amax) = if amin > amax { (0.0, 0.0) } else { (amin, amax) };
        let half = (0.5 * d.pitch.max(pl + 2.0 * tw + 0.1 * b)).max(0.64 * b);
        let crank_x = [amin - half, amax + half];
        // The shafts, from one end of each bank to the other inside the cover.
        for bank in 0..d.tilt.len() {
            let span = bank_span(geometry, bank);
            let reach = ep::end_bearing(&d) + 0.045 * b;
            for c in plan.cams.iter().filter(|_| span.0 <= span.1) {
                let mut ax: Vec<f32> = geometry.cylinders.iter().filter(|c| c.bank == bank).map(|c| c.axial as f32).collect();
                ax.sort_by(f32::total_cmp);
                let from = span.0 - reach;
                let mut at = vec![span.0 - ep::end_bearing(&d) - from, span.1 + ep::end_bearing(&d) - from];
                at.extend(ax.windows(2).map(|w| 0.5 * (w[0] + w[1]) - from));
                let (journals, core) = ep::cam_shaft(c.base, span.1 - span.0 + 2.0 * reach, &at, 0.043 * b);
                ids.cam_shafts.push((add(journals), add(core)));
            }
        }
        // One set of lobes per side and cylinder (axis z = −y of the bank frame), on a shaft drawn
        // apart.
        // The heads of the right bank of a V are mirrored: a second set.
        for side in [1.0f32, -1.0].into_iter().take(d.tilt.len().min(2)) {
            for c in &plan.cams {
                let (mut m, mut flanks) = (Mesh::default(), Mesh::default());
                for v in geometry.valves.iter().filter(|v| v.exhaust == c.exhaust) {
                    let w = lobe_width(v);
                    let (radius, centre) = follower(geometry, &d, &plan, v, c);
                    let at = Mat4::from_translation(Vec3::Z * -(v.y as f32));
                    let (track, sides) = ep::lobe(|lift| centre(lift) * Vec2::new(1.0, side), radius, &geometry.lift_curves[usize::from(c.exhaust)], w, c.base);
                    m.append(&track.transformed(at));
                    flanks.append(&sides.transformed(at));
                }
                ids.cams.push(add(m));
                ids.cam_flanks.push(add(flanks));
            }
        }

        // Timing drive: belts, sprockets and rollers; its fixed parts come with the castings.
        ids.timing = plan.drive.as_ref().map(|t| {
            let l = tp::Layers::new(t);
            let mut out = TimingIds { snout: add(Mesh::cylinder(64)), ..Default::default() };
            let edges = |i: usize| if i == 0 { l.belt } else { l.link };
            for (i, belt) in t.belts().enumerate() {
                let w = edges(i)[1] - edges(i)[0];
                // Poses of the same belt in a row, for the traced views.
                let (rubber, fabric): (Vec<_>, Vec<_>) = std::thread::scope(|s| {
                    let tasks: Vec<_> = (0..tp::BELT_POSES).map(|k| s.spawn(move || tp::belt_mesh(belt, belt.pitch * k as f32 / tp::BELT_POSES as f32, w))).collect();
                    tasks.into_iter().map(|t| t.join().unwrap_or_default()).unzip()
                });
                out.belts.push((rubber.into_iter().map(&mut add).min().unwrap_or(0), fabric.into_iter().map(&mut add).min().unwrap_or(0)));
                let marks: Vec<f32> = (0..belt.wheels.len()).map(|n| tp::mark_angle(belt, n)).collect();
                out.sprockets.push(belt.wheels.iter().zip(marks).map(|(wheel, mark)| {
                    let over = 0.001 * t.k;
                    let s = match wheel.role {
                        Role::Crank => tp::crank_sprocket(wheel, belt.pitch, w + 2.0 * over, tp::nose(t), t.k, mark),
                        Role::Cam { cam, .. } => tp::cam_sprocket(wheel, belt.pitch, w + 2.0 * over, tp::shaft_radius(&plan, cam), t.k, (i == 0).then_some(mark)),
                        _ => return None,
                    };
                    Some([add(s.body), add(s.screw), add(s.paint)])
                }).collect());
            }
            if let Some(w) = t.belt.wheels.iter().find(|w| w.teeth == 0) {
                let s = tp::roller(w.r - crate::timing::BACK * t.belt.pitch, l.belt[1] - l.belt[0] + 0.003 * t.k, t.k);
                out.roller = (add(s.drum), add(s.seal));
            }
            let print = tp::print(t, l.belt[1] - l.belt[0]);
            let shapes: Vec<MeshId> = print.shapes.into_iter().map(&mut add).collect();
            out.marks = print.marks.iter().map(|m| (shapes[m.shape], m.at)).collect();
            out
        });

        ids.chain = plan.chain.as_ref().map(|t| {
            let mut out = ChainIds { snout: add(Mesh::cylinder(64)), ..Default::default() };
            for l in &t.loops {
                let p = &l.path;
                out.links.push(ch::links(p.pitch).map(&mut add));
                out.timed.push(ch::timed(l));
                out.sprockets.push(p.wheels.iter().enumerate().map(|(n, w)| {
                    let shaft = match w.role {
                        Role::Crank => t.nose(),
                        Role::Cam { cam, .. } => tp::shaft_radius(&plan, cam),
                        _ => return None,
                    };
                    let s = ch::sprocket(w, p.pitch, shaft, t.k, tp::mark_angle(p, n));
                    Some([add(s.body), add(s.screw), add(s.paint)])
                }).collect());
            }
            out
        });

        let mut scene = EngineScene {
            meshes,
            lighter: Vec::new(),
            geometry: geometry.clone(),
            source: spread.is_some().then(|| source.clone()),
            dims: d,
            layout: Layout::default(),
            ids,
            ducts: Vec::new(),
            crank_x,
            plan,
            gaps,
            stem,
            spring_len,
            injectors: Vec::new(),
            carburettors: Vec::new(),
            reeds: Vec::new(),
            #[cfg(test)]
            solid_heads: Vec::new(),
            boxes: Vec::new(),
        };

        // Ducts: ports leave the head side at mid-height of the head, outwards.
        let mut layout = {
            let s = &scene;
            let port = |c: usize, exhaust: bool| -> PortSite {
                let (frame, side) = s.cylinder_frame(c);
                let d = &s.dims;
                let r = s.geometry.links.iter().find_map(|l| match l {
                    sim_core::engine::snapshot::LinkGeom::Valves { cylinder, exhaust: ex, port } if *cylinder == c && *ex == exhaust => s.geometry.pipes.get(port.0).map(|p| 0.5 * p.d_left.max(p.d_right) as f32),
                    _ => None,
                }).unwrap_or(0.2 * d.b);
                let (seat, axis, flange, out) = ep::port_ends(&s.geometry, d, &s.plan, side, exhaust, r);
                PortSite {
                    seat: (frame.transform_point3(seat), frame.transform_vector3(axis).normalize()),
                    flange: (frame.transform_point3(flange), frame.transform_vector3(out)),
                }
            };
            let obstacles = ep::envelopes(&s.geometry, &s.dims, &s.plan, s.crank_x).into_iter().chain(ep::rail_boxes(&s.geometry, &s.dims, &s.plan).into_iter().map(|(lo, hi)| (Mat4::IDENTITY, lo, hi))).map(|(inv, lo, hi)| Obstacle { inv, lo, hi }).collect();
            let site = Site { port: &port, obstacles, bounds: s.core_bounds() };
            route::layout(&s.geometry, &site)
        };
        crate::carburettor::stand_in_line(&mut layout, geometry);
        crate::two_stroke::straighten_intake(&mut layout, geometry);
        // Castings, with the ports the layout ran through the heads.
        let (mut ports, mut port_pipes) = (Vec::new(), Vec::new());
        for l in &scene.geometry.links {
            if let sim_core::engine::snapshot::LinkGeom::Valves { cylinder, exhaust, port: (p, right) } = l
                && let Some(Some(pipe)) = layout.pipes.get(*p)
                && pipe.head_port
            {
                let bank = scene.geometry.cylinders.get(*cylinder).map_or(0, |c| c.bank).min(scene.dims.tilt.len() - 1);
                let mut line: Vec<(Vec3, f32)> = pipe.path.iter().copied().zip(pipe.s.iter().copied()).collect();
                // The last point may come twice: the port would lose its direction there.
                line.dedup_by(|a, b| a.0 == b.0);
                if *right {
                    line.reverse();
                }
                let (path, s) = line.into_iter().unzip();
                let axial = scene.geometry.cylinders.get(*cylinder).map_or(0.0, |c| c.axial as f32);
                port_pipes.push(*p);
                ports.push(ep::Port { bank, axial, exhaust: *exhaust, path, s, r: 0.5 * pipe.d[0].max(pipe.d[1]), n_cells: scene.geometry.pipes[*p].n_cells.max(1) });
            }
        }
        scene.place_injectors(&layout);
        let mut surfaces: Vec<Mesh>;
        {
            let e = ep::build(&scene.geometry, &scene.dims, &scene.plan, scene.crank_x, &ports, detail);
            for ((v, &foot), &(_, guide)) in scene.geometry.valves.iter().zip(&e.guide_feet).zip(&scene.ids.seats) {
                let dh = v.head_diameter as f32;
                let spring = ep::spring_place(scene.dims.stem(scene.geometry.roof, v), dh).0;
                scene.meshes[guide as usize] = ep::guide(v, foot, spring + 0.05 * dh);
            }
            let meshes = &mut scene.meshes;
            let mut add = |m: Mesh| -> MeshId {
                meshes.push(m);
                (meshes.len() - 1) as MeshId
            };
            let ids = &mut scene.ids;
            ids.block = add(e.block);
            ids.bulkheads = add(e.bulkheads);
            ids.sump = add(e.sump);
            ids.front = add(e.front);
            if let (Some(t), Some(f)) = (&mut ids.timing, e.timing) {
                t.fixed = [f.plate, f.mounts, f.seals, f.paint, f.screws].map(&mut add);
            }
            if let (Some(t), Some(f)) = (&mut ids.chain, e.chain) {
                t.blades = [f.faces, f.backs, f.mounts].map(&mut add);
                t.screws = add(f.screws);
                t.covers = e.front_covers.into_iter().map(&mut add).collect();
            }
            // A two-stroke has its oil in the fuel.
            ids.oil = (!ported).then(|| ep::oil_poses(&scene.dims, ep::sump_x(&scene.dims, &scene.plan, scene.crank_x), 0.72).into_iter().map(&mut add).min().unwrap_or(0));
            ids.screws = add(e.screws);
            ids.fins = (!e.fins.positions.is_empty()).then(|| add(e.fins));
            surfaces = e.ports;
            #[cfg(test)]
            {
                scene.solid_heads = e.solid_heads;
            }
            ids.chambers = e.chambers.into_iter().map(&mut add).collect();
            ids.head = e.heads.into_iter().map(&mut add).collect();
            ids.cover = e.covers.into_iter().map(&mut add).collect();
            ids.trim = e.trims.into_iter().map(&mut add).collect();
            ids.gasket = e.gaskets.into_iter().map(&mut add).collect();
        }
        // Parts of the same surface share a mesh, so that hundreds of screws cost one draw.
        let mut merged: Vec<(DuctPart, Mesh)> = Vec::new();
        // A carburettor is drawn whole, in place of the two pipes of its venturi.
        scene.place_carburettors(&layout);
        scene.place_reeds(&layout);
        let mut bare = layout.clone();
        for (k, placed) in scene.geometry.carburettors.iter().zip(&scene.carburettors) {
            if placed.is_some() {
                bare.pipes[k.inlet.0] = None;
                bare.pipes[k.outlet.0] = None;
            }
        }
        for mut p in parts::build(&scene.geometry, &bare, detail) {
            // A port is the surface of the casting itself.
            if let Source::Pipe(i) = p.source
                && p.in_head
                && let Some(k) = port_pipes.iter().position(|&q| q == i)
                && !surfaces[k].positions.is_empty()
            {
                p.mesh = std::mem::take(&mut surfaces[k]);
            }
            if p.mesh.positions.is_empty() {
                continue;
            }
            let same = |q: &DuctPart| q.finish == p.finish && q.source == p.source && q.inside == p.inside && q.volume == p.volume && q.in_head == p.in_head && q.group == p.group;
            match merged.iter_mut().find(|(q, _)| same(q)) {
                Some((_, m)) => m.append(&p.mesh),
                None => merged.push((DuctPart { mesh: 0, finish: p.finish, source: p.source, inside: p.inside, volume: p.volume, in_head: p.in_head, group: p.group }, p.mesh)),
            }
        }
        for (mut p, m) in merged {
            scene.meshes.push(m);
            p.mesh = (scene.meshes.len() - 1) as MeshId;
            scene.ducts.push(p);
        }
        for (i, e) in layout.elements.iter().enumerate() {
            if let ElementKind::Turbo { turbo, .. } = e.kind
                && let Some(g) = scene.geometry.turbos.get(turbo)
            {
                let d = [0, 1, 2, 3].map(|k: usize| e.ports[k].d);
                scene.meshes.push(parts::compressor_wheel(g, d));
                scene.meshes.push(parts::turbine_wheel(g));
                let n = scene.meshes.len() as MeshId;
                scene.ids.wheels.push((i, n - 2, n - 1));
            }
        }
        scene.layout = layout;
        scene.boxes = scene.meshes.iter().map(Mesh::bounds).collect();
        scene.lighter = crate::lod::all(&scene.meshes);
        scene
    }

    /// Finds where the carburettors stand and adds their meshes.
    fn place_carburettors(&mut self, layout: &Layout) {
        self.carburettors = self.geometry.carburettors.clone().into_iter().map(|k| self.place_carburettor(layout, k)).collect();
    }

    fn place_carburettor(&mut self, layout: &Layout, k: sim_core::engine::snapshot::CarburettorGeom) -> Option<(crate::carburettor::Venturi, Mat4, Vec<DrawnPart>)> {
        let ends = |(p, right): (usize, bool)| -> Option<(Vec3, Vec3, [f32; 2], f32)> {
            let (r, g) = (layout.pipes.get(p)?.as_ref()?, self.geometry.pipes.get(p)?);
            let (first, last) = (*r.path.first()?, *r.path.last()?);
            Some(if right { (last, first, [r.d[1], r.d[0]], g.length as f32) } else { (first, last, r.d, g.length as f32) })
        };
        let (a, b) = (ends(k.inlet)?, ends(k.outlet)?);
        let v = crate::carburettor::Venturi { d: [a.2[1], a.2[0], b.2[1]], length: [a.3, b.3], jet: k.main_jet as f32 };
        let along = (b.1 - a.1).normalize_or(Vec3::Y);
        let up = (Vec3::Z - along * along.z).try_normalize().unwrap_or_else(|| along.any_orthonormal_vector());
        let frame = Mat4::from_cols(along.cross(up).extend(0.0), along.extend(0.0), up.extend(0.0), a.0.extend(1.0));
        let parts = v
            .parts()
            .into_iter()
            .map(|p| {
                self.meshes.push(p.mesh);
                ((self.meshes.len() - 1) as MeshId, p.material, p.motion)
            })
            .collect();
        Some((v, frame, parts))
    }

    /// Stands a reed block where each intake duct of a two-stroke meets its cylinder.
    fn place_reeds(&mut self, layout: &Layout) {
        let Some(reed) = self.geometry.reed else { return };
        let ends: Vec<(usize, usize, bool)> = self.geometry.links.iter().filter_map(|l| match l {
            sim_core::engine::snapshot::LinkGeom::Valves { cylinder, exhaust: false, port: (p, right) } => Some((*cylinder, *p, *right)),
            _ => None,
        }).collect();
        for (c, p, right) in ends {
            let Some(Some(pipe)) = layout.pipes.get(p) else { continue };
            let (Some(&first), Some(&last)) = (pipe.path.first(), pipe.path.last()) else { continue };
            let end = if right { last } else { first };
            // Towards the barrel, on the slope of its face.
            let (frame, side) = self.cylinder_frame(c);
            let (_, _, _, out) = crate::two_stroke::port_ends(&self.geometry, &self.dims, side, false);
            let along = frame.transform_vector3(-out).normalize_or(Vec3::X);
            let up = frame.transform_vector3(Vec3::Z);
            let up = (up - along * up.dot(along)).normalize_or(Vec3::Z);
            let place = Mat4::from_cols(along.cross(up).extend(0.0), along.extend(0.0), up.extend(0.0), end.extend(1.0));
            let parts = crate::reed::parts(&reed)
                .into_iter()
                .map(|p| {
                    self.meshes.push(p.mesh);
                    ((self.meshes.len() - 1) as MeshId, p.material, p.segment)
                })
                .collect();
            self.reeds.push((c, place, parts));
        }
    }

    /// Sphere of radius 1 that draws a particle in the traced views (see [`crate::beads`]).
    pub fn bead(&self) -> MeshId {
        self.ids.bead
    }

    /// Sizes of the first carburettor and its place in the world (see [`crate::carburettor`] for its frame).
    pub fn carburettor(&self) -> Option<(crate::carburettor::Venturi, Mat4)> {
        self.carburettors.iter().flatten().next().map(|c| (c.0, c.1))
    }

    /// Finds where the injectors stand and adds their meshes.
    fn place_injectors(&mut self, layout: &Layout) {
        use sim_core::engine::snapshot::{InjectorPlace, LinkGeom};
        let Some(place) = self.geometry.injector.map(|i| i.place) else { return };
        // The single injector of them all, on its duct: each cylinder has that one.
        let single = self.geometry.single_point().filter(|_| matches!(place, InjectorPlace::Port(_))).and_then(|(p, at)| {
            let pipe = layout.pipes.get(p)?.as_ref()?;
            // From the end nearest the valves outwards.
            let path: Vec<_> = pipe.path.iter().rev().copied().collect();
            ep::port_injector(&path, 0.5 * pipe.d[0].max(pipe.d[1]), at as f32, glam::Vec3::Z)
        });
        self.injectors = (0..self.geometry.cylinders.len())
            .map(|c| {
                if single.is_some() {
                    return single;
                }
                let (frame, side) = self.cylinder_frame(c);
                let site = match place {
                    InjectorPlace::Chamber(_) => {
                        let i = ep::chamber_injector(&self.geometry, &self.dims, &self.plan, side, 0.0)?;
                        ep::InjectorSite { tip: frame.transform_point3(i.tip), axis: frame.transform_vector3(i.axis), ..i }
                    }
                    InjectorPlace::Port(at) => {
                        let (p, right) = self.geometry.links.iter().find_map(|l| match l {
                            LinkGeom::Valves { cylinder, exhaust: false, port } if *cylinder == c => Some(*port),
                            _ => None,
                        })?;
                        let pipe = layout.pipes.get(p)?.as_ref()?;
                        let mut path = pipe.path.clone();
                        if right {
                            path.reverse();
                        }
                        ep::port_injector(&path, 0.5 * pipe.d[0].max(pipe.d[1]), at as f32, frame.transform_vector3(Vec3::Z))?
                    }
                };
                Some(site)
            })
            .collect();
        let Some(first) = self.injectors.iter().flatten().next() else { return };
        let (steel, body) = ep::injector(first);
        let n = self.meshes.len() as MeshId;
        self.meshes.extend([steel, body]);
        self.ids.injector = Some((n, n + 1));
        for bank in (0..self.dims.tilt.len()).filter(|_| single.is_none()) {
            let at: Vec<_> = self.injectors.iter().zip(&self.geometry.cylinders).filter(|(_, c)| c.bank == bank).filter_map(|(i, _)| *i).collect();
            if !at.is_empty() {
                self.ids.rails.push(self.meshes.len() as MeshId);
                self.meshes.push(ep::fuel_rail(&at, self.dims.pitch));
            }
        }
    }

    /// Frame of cylinder `c` (columns: lateral, −crank axis, bore axis; origin on the crank axis
    /// at the cylinder's axial position) and the side sign of its head layout (+1: exhaust
    /// towards the frame's +x; −1 for the right bank of a V, so exhausts face outwards).
    pub fn cylinder_frame(&self, c: usize) -> (Mat4, f32) {
        let cg = self.geometry.cylinders.get(c);
        let bank = cg.map(|c| c.bank).unwrap_or(0).min(self.dims.tilt.len().saturating_sub(1));
        let tau = self.dims.tilt.get(bank).copied().unwrap_or(0.0);
        let axial = cg.map(|c| c.axial as f32).unwrap_or(0.0);
        (bank_frame(tau, axial), if tau > 1e-6 { -1.0 } else { 1.0 })
    }

    /// World bounds of the engine itself (housings, crankshaft, sump), for framing.
    pub fn core_bounds(&self) -> (Vec3, Vec3) {
        self.bounds_of(false)
    }

    /// World bounds of the static parts (housings, crank, ducts).
    pub fn bounds(&self) -> (Vec3, Vec3) {
        self.bounds_of(true)
    }

    fn bounds_of(&self, ducts: bool) -> (Vec3, Vec3) {
        let mut lo = Vec3::splat(f32::MAX);
        let mut hi = Vec3::splat(f32::MIN);
        let mut grow = |m: &Mesh, t: Mat4| {
            let (a, b) = m.bounds();
            for k in 0..8 {
                let p = Vec3::new(if k & 1 == 0 { a.x } else { b.x }, if k & 2 == 0 { a.y } else { b.y }, if k & 4 == 0 { a.z } else { b.z });
                let q = t.transform_point3(p);
                lo = lo.min(q);
                hi = hi.max(q);
            }
        };
        for (inv, a, b) in ep::envelopes(&self.geometry, &self.dims, &self.plan, self.crank_x) {
            let m = Mesh { positions: vec![a, b], normals: vec![Vec3::Z; 2], ..Mesh::default() };
            grow(&m, inv.inverse());
        }
        if ducts {
            for p in &self.ducts {
                grow(&self.meshes[p.mesh as usize], Mat4::IDENTITY);
            }
        }
        if lo.x > hi.x {
            return (Vec3::splat(-0.2), Vec3::splat(0.2));
        }
        (lo, hi)
    }

    /// Place of the tensioner of the timing belt, on the front of the crankcase.
    pub fn tensioner(&self) -> Option<Vec3> {
        let w = self.plan.drive.as_ref()?.push()?.0;
        Some(Vec3::new(self.crank_x[1], w.c.x, w.c.y))
    }

    /// Place of the injector of cylinder `c` in the world.
    pub fn injector_site(&self, c: usize) -> Option<ep::InjectorSite> {
        *self.injectors.get(c)?
    }

    /// Fixed places of the gas flow, for the particles.
    pub fn flow_paths(&self) -> FlowPaths {
        let chamber = ep::chamber_injector(&self.geometry, &self.dims, &self.plan, 1.0, 0.0).map(|i| {
            // The droplets are born in the gas, just under the roof.
            let tip = i.tip - Vec3::new(self.dims.e, 0.0, self.dims.deck);
            let roof = self.dims.roof_at(self.geometry.roof, tip.x, tip.y);
            ep::InjectorSite { tip: tip.with_z(tip.z.min(roof - 0.0015)), ..i }
        });
        let jets: Vec<Option<Vec3>> = self.carburettors.iter().map(|c| c.as_ref().map(|(v, frame, _)| frame.transform_point3(Vec3::Z * v.outlet()))).collect();
        FlowPaths::new(&self.geometry, &self.dims, &self.layout).with_injectors(&self.geometry, &self.injectors, chamber).with_carburettors(&self.geometry, &jets)
    }

    /// Unit normal of the section and the place it goes through before the offset.
    pub fn section_reference(&self, section: Section, cut: &SectionCut, focus: usize) -> (Vec3, Vec3) {
        let centre = Vec3::new(0.5 * (self.crank_x[0] + self.crank_x[1]), 0.0, 0.5 * self.dims.deck);
        match section {
            Section::Transverse => {
                let c = cut.cylinder.unwrap_or(focus).min(self.geometry.cylinders.len().saturating_sub(1));
                (Vec3::X, Vec3::new(self.geometry.cylinders.get(c).map(|c| c.axial as f32).unwrap_or(0.0), 0.0, centre.z))
            }
            Section::Horizontal => (Vec3::Z, centre.with_z(self.dims.deck - 0.35 * self.dims.b)),
            Section::Free => {
                let (y, p) = (cut.yaw_deg.to_radians(), cut.pitch_deg.to_radians());
                (Vec3::new(p.cos() * y.cos(), p.cos() * y.sin(), p.sin()), centre)
            }
            _ => (Vec3::Y, centre),
        }
    }

    /// Section plane `(n, d)`; the side `n·p + d > 0` is removed.
    pub fn section_plane(&self, opt: &SceneOptions, focus: usize) -> Vec4 {
        let (n, p) = self.section_reference(opt.section, &opt.cut, focus);
        let p = p + n * opt.cut.offset;
        let towards = match opt.cut.removed {
            CutSide::Camera => (opt.camera - p).dot(n) >= 0.0,
            CutSide::Normal => true,
            CutSide::Opposite => false,
        };
        let n = if towards { n } else { -n };
        n.extend(-n.dot(p))
    }

    /// Wall temperature by name in the snapshot (first match).
    fn wall(snap: &EngineSnapshot, name: &str) -> Option<f64> {
        snap.walls.iter().find(|(n, _)| *n == name).map(|(_, t)| *t)
    }

    /// Keeps of `frame` what the start-up film shows: piston with its rings and pin, rod, valves,
    /// springs with their cups, and camshafts.
    pub fn keep_moving_train(&self, frame: &mut Frame) {
        let ids = &self.ids;
        let parts = [ids.piston, ids.crown, ids.rings, ids.coating, ids.pin, ids.rod, ids.rod_bolts, ids.bush, ids.shells];
        let shaft = |m: MeshId| ids.cam_flanks.contains(&m) || ids.cam_shafts.iter().any(|s| s.0 == m || s.1 == m);
        let spring = |m: MeshId| ids.springs.iter().any(|&s| (s..s + SPRING_POSES).contains(&m));
        frame.instances.retain(|i| parts.contains(&i.mesh) || shaft(i.mesh) || ids.valves.contains(&i.mesh) || ids.keepers.contains(&i.mesh) || ids.fingers.as_flattened().contains(&i.mesh) || ids.buckets.contains(&i.mesh) || ids.cams.contains(&i.mesh) || spring(i.mesh) || ids.cups.iter().any(|c| c.0 == i.mesh));
    }

    /// Keeps of `frame` one part of the first cylinder (or of the whole engine), for close views.
    pub fn keep_part(&self, frame: &mut Frame, part: PartView) {
        let ids = &self.ids;
        let any = |l: &[MeshId], m: MeshId| l.contains(&m);
        let spring = |m: MeshId| ids.springs.iter().any(|&s| (s..s + SPRING_POSES).contains(&m)) || ids.cups.iter().any(|c| c.0 == m || c.1 == m);
        let mut seen = Vec::new();
        // The cylinders come in order; their springs may share a mesh.
        let mut springs = 0;
        frame.instances.retain(|i| {
            let m = i.mesh;
            let first = !seen.contains(&m);
            seen.push(m);
            springs += usize::from(spring(m));
            match part {
                PartView::Head => first && (any(&ids.head[..1], m) || any(&ids.trim[..1], m) || any(&ids.chambers[..1], m) || self.ducts.iter().any(|d| d.mesh == m && d.in_head)) || ids.seats.iter().any(|s| s.0 == m || s.1 == m),
                PartView::Valves => first && (any(&ids.valves, m) || any(&ids.keepers, m) || any(ids.fingers.as_flattened(), m) || any(&ids.buckets, m)) || spring(m) && springs <= 3 * ids.valves.len(),
                PartView::Piston => first && [ids.piston, ids.crown, ids.rings, ids.coating, ids.pin].contains(&m),
                PartView::Rod => first && [ids.rod, ids.rod_bolts, ids.bush, ids.shells].contains(&m),
                PartView::Crank => [ids.throw, ids.journals, ids.crank_end, ids.flywheel, ids.pulley].contains(&m),
                PartView::Plug => first && [ids.plug_metal, ids.plug_ceramic, ids.plug_tips].contains(&m),
                PartView::Camshafts => any(&ids.cams, m) || any(&ids.cam_flanks, m) || ids.cam_shafts.iter().any(|s| s.0 == m || s.1 == m),
                PartView::Timing => ids.timing.as_ref().is_some_and(|t| t.moving(m) || t.fixed[..4].contains(&m)) || ids.chain.as_ref().is_some_and(|t| t.gear(m)) || ids.crank_end == m && i.transform.w_axis.x > self.crank_x[1],
                PartView::Block => [ids.block, ids.bulkheads, ids.bore, ids.screws].contains(&m),
            }
        });
    }

    /// Poses every object for `snap`.
    pub fn frame(&self, snap: &EngineSnapshot, opt: &SceneOptions, pal: &dyn Palette) -> Frame {
        use materials::{CHAIN, NYLON, TIMED_LINK, BELT, BELT_FABRIC, BRONZE, CAM_CORE, CERAMIC, PRINT, SEAL, SEAT, SINTERED, SPRING_WIRE, TENSIONER_SEAL};
        let su = &opt.surfaces;
        let mt = &su.palette();
        let d = &self.dims;
        let ids = &self.ids;
        let b = d.b;
        let is_cut = opt.section.is_cut();
        let data = opt.look == Look::Data;
        let mut out: Vec<Instance> = Vec::new();
        let mut push = |mesh: MeshId, transform: Mat4, material: Material| out.push(Instance { mesh, transform, material, clip: None, cells: None, bore: [0.0; 2] });

        // Wall temperatures (the snapshot carries the cylinder shown in detail; the others are
        // drawn with the same values [S]).
        let wall_mat = |base: Material, t: Option<f64>, emissivity: f64| -> Material {
            let mut m = base;
            if let Some(t) = t.filter(|t| t.is_finite()) {
                if opt.wall_colors && data {
                    m = Material::dielectric(pal.wall(t), 0.6);
                }
                m = m.glowing(t, emissivity, opt.glow);
            }
            m
        };
        let liner_t = {
            let v: Vec<f64> = snap.walls.iter().filter(|(n, _)| *n == "liner").map(|(_, t)| *t).collect();
            (!v.is_empty()).then(|| v.iter().sum::<f64>() / v.len() as f64)
        };
        let valve_t: Vec<f64> = snap.walls.iter().filter(|(n, _)| *n == "valve").map(|(_, t)| *t).collect();
        let housing_flags = match opt.section {
            Section::XRay => flags::GHOST,
            sec if sec.is_cut() && opt.cut.housings => flags::CUT,
            _ => 0,
        };
        let ghost = |mut m: Material| {
            m.flags |= housing_flags;
            if housing_flags & flags::GHOST != 0 {
                (m.alpha, m.ior) = (1.6 * su.glass.opacity, su.glass.ior);
            }
            m
        };

        // Housings.
        let housings = opt.visible.housings;
        for (bank, &tau) in d.tilt.iter().enumerate().filter(|_| housings) {
            let f = bank_frame(tau, 0.0);
            let head_t = Self::wall(snap, "head_bulk");
            push(ids.head[bank], f, ghost(wall_mat(mt.cast_aluminium, head_t, WallMaterial::AluminiumAlloy.emissivity())));
            push(ids.chambers[bank], f, ghost(wall_mat(burned(mt.cast_aluminium), Self::wall(snap, "head_face"), WallMaterial::AluminiumAlloy.emissivity())));
            push(ids.cover[bank], f, ghost(mt.cover));
            push(ids.trim[bank], f, ghost(mt.zinc));
            push(ids.gasket[bank], f, ghost(Material::metal([0.30, 0.31, 0.33], 0.4)));
        }
        if housings {
            let block_t = Self::wall(snap, "block");
            push(ids.block, Mat4::IDENTITY, ghost(wall_mat(mt.cast_aluminium, block_t, WallMaterial::AluminiumAlloy.emissivity())));
            push(ids.bulkheads, Mat4::IDENTITY, ghost(mt.cast_iron));
            push(ids.sump, Mat4::IDENTITY, ghost(mt.black));
            if let Some(m) = ids.oil.filter(|_| opt.visible.oil) {
                let mut oil = mt.oil;
                oil.flags |= flags::LIQUID | housing_flags & flags::CUT;
                push(m + ep::oil_pose(snap.omega, snap.time), Mat4::IDENTITY, oil);
            }
            if opt.visible.timing_cover || !self.plan.driven() {
                push(ids.front, Mat4::IDENTITY, ghost(mt.cast_aluminium));
            }
            if let Some(t) = ids.chain.as_ref().filter(|_| opt.visible.timing_cover) {
                push(t.screws, Mat4::IDENTITY, ghost(mt.zinc));
                for &m in &t.covers {
                    push(m, Mat4::IDENTITY, ghost(mt.cover));
                }
            }
            if let Some(t) = &ids.timing {
                push(t.fixed[0], Mat4::IDENTITY, ghost(mt.cast_aluminium));
                push(t.fixed[2], Mat4::IDENTITY, ghost(SEAL));
                push(t.fixed[3], Mat4::IDENTITY, ghost(PRINT));
                if opt.visible.timing_cover {
                    push(t.fixed[4], Mat4::IDENTITY, ghost(mt.zinc));
                }
            }
            push(ids.screws, Mat4::IDENTITY, ghost(mt.zinc));
            if let Some(m) = ids.fins {
                push(m, Mat4::IDENTITY, ghost(wall_mat(mt.cast_aluminium, Self::wall(snap, "liner"), WallMaterial::AluminiumAlloy.emissivity())));
            }
        }

        // Crankshaft: throws, then flywheel at the rear (−x) and a pulley at the front.
        let mut psi0 = 0.0;
        for (c, cyl) in self.geometry.cylinders.iter().enumerate() {
            let (frame, side) = self.cylinder_frame(c);
            let s = snap.cylinders.get(c);
            let phi = s.map(|s| s.angle_atdc_deg as f32).filter(|a| a.is_finite()).unwrap_or(0.0).to_radians();
            let tau = d.tilt.get(cyl.bank).copied().unwrap_or(0.0);
            let psi = tau - phi;
            if c == 0 {
                psi0 = psi;
            }
            let turned = Mat4::from_translation(Vec3::new(cyl.axial as f32, 0.0, 0.0)) * Mat4::from_rotation_x(psi);
            push(ids.throw, turned, forged(mt.steel));
            push(ids.journals, turned, mt.polished_steel);

            // Exact slider-crank in the cylinder frame (the simulation's kinematics, §4.1).
            let crankpin = Vec3::new(d.r * phi.sin(), 0.0, d.r * phi.cos());
            let lat = crankpin.x - d.e;
            let pin = Vec3::new(d.e, 0.0, crankpin.z + (d.l * d.l - lat * lat).max(0.0).sqrt());
            let v = crankpin - pin;
            let beta = (-v.x).atan2(-v.z);
            push(ids.rod, frame * Mat4::from_translation(pin) * Mat4::from_rotation_y(beta), mt.rod);
            push(ids.rod_bolts, frame * Mat4::from_translation(pin) * Mat4::from_rotation_y(beta), mt.steel);
            push(ids.bush, frame * Mat4::from_translation(pin) * Mat4::from_rotation_y(beta), BRONZE);
            push(ids.shells, frame * Mat4::from_translation(pin) * Mat4::from_rotation_y(beta), Material::metal([0.70, 0.69, 0.66], 0.30));
            let piston_t = Self::wall(snap, "piston");
            // The dome faces its roof: half a turn where the head is mirrored.
            let turn = Mat4::from_rotation_z(if side < 0.0 { std::f32::consts::PI } else { 0.0 });
            push(ids.piston, frame * Mat4::from_translation(pin) * turn, wall_mat(mt.aluminium, piston_t, WallMaterial::AluminiumAlloy.emissivity()));
            push(ids.crown, frame * Mat4::from_translation(pin) * turn, wall_mat(burned(mt.aluminium), piston_t, WallMaterial::AluminiumAlloy.emissivity()));
            push(ids.rings, frame * Mat4::from_translation(pin), Material::metal([0.36, 0.36, 0.38], 0.30));
            let mut coating = Material::dielectric([0.050, 0.050, 0.056], 0.42);
            if opt.wall_colors && data {
                coating = wall_mat(coating, piston_t, WallMaterial::AluminiumAlloy.emissivity());
            }
            push(ids.coating, frame * Mat4::from_translation(pin), coating);
            push(ids.pin, frame * Mat4::from_translation(pin), mt.polished_steel);

            // Liner.
            let bore_axis = frame * Mat4::from_translation(Vec3::new(d.e, 0.0, d.deck));
            if housings {
                let turn = Mat4::from_rotation_z(if side < 0.0 && self.geometry.valves.is_empty() { std::f32::consts::PI } else { 0.0 });
                push(ids.bore, bore_axis * turn, ghost(wall_mat(Material::metal([0.45, 0.45, 0.46], 0.35).finished(finish::HONED), liner_t, WallMaterial::CastIron.emissivity())));
            }

            // Valves with their seats and guides, springs.
            for (i, vg) in self.geometry.valves.iter().enumerate() {
                let (x, y) = (side * vg.x as f32, vg.y as f32);
                let ax_h = d.roof_axis(self.geometry.roof, vg.x as f32, y);
                let ax = Vec3::new(side * ax_h.x, ax_h.y, ax_h.z);
                let seat = Vec3::new(d.e + x, y, d.deck + d.roof_at(self.geometry.roof, vg.x as f32, y));
                let lift = s.and_then(|s| s.valve_lifts.get(i)).map(|&h| h as f32).filter(|h| h.is_finite()).unwrap_or(0.0).max(0.0);
                let base = frame * Mat4::from_translation(seat) * z_to(ax);
                let t = valve_t.get(i).copied();
                let open = base * Mat4::from_translation(Vec3::new(0.0, 0.0, -lift));
                push(ids.valves[i], open, wall_mat(valve_steel(mt.steel, vg.exhaust), t, WallMaterial::CarbonSteel.emissivity()));
                push(ids.keepers[i], open, mt.steel);
                if let Some(&bucket) = ids.buckets.get(i) {
                    let (_, place) = ep::bucket_place(&self.geometry, d, &self.plan, side, 0.0, vg);
                    push(bucket, frame * Mat4::from_translation(-ax * lift) * place, mt.polished_steel);
                }
                if let Some(&[body, ground, adjuster]) = ids.fingers.get(i) {
                    let (finger, place) = ep::finger_place(&self.geometry, d, &self.plan, side, 0.0, vg);
                    let place = frame * place;
                    // The finger works in the plane across its camshaft.
                    let swung = place * finger.pose(lift * Vec2::new(ax_h.x, ax_h.z).length());
                    push(body, swung, forged(mt.steel));
                    push(ground, swung, mt.polished_steel);
                    push(adjuster, place, mt.steel);
                }
                if housings {
                    let (ring, guide) = ids.seats[i];
                    push(ring, base, ghost(wall_mat(SEAT, t, WallMaterial::CarbonSteel.emissivity())));
                    push(guide, base, ghost(BRONZE));
                }
                let dh = vg.head_diameter as f32;
                let (len, (height, top)) = (self.stem[i], self.spring_len[i]);
                let foot = ep::spring_place(len, dh);
                let seat = base * Mat4::from_translation(Vec3::Z * foot.0);
                push(ids.cups[i].0, seat, mt.steel);
                push(ids.cups[i].1, seat, SEAL);
                // The nearest pose, stretched by what is left (a few percent).
                let pose = (lift / top * (SPRING_POSES - 1) as f32).round().min((SPRING_POSES - 1) as f32);
                let drawn = height - top * pose / (SPRING_POSES - 1) as f32;
                let turn = Mat4::from_rotation_z(2.4 * (i as f32 + 1.0) + 1.1 * ax_h.y);
                push(ids.springs[i] + pose as MeshId, seat * Mat4::from_translation(Vec3::Z * (foot.1 - height)) * Mat4::from_scale(Vec3::new(1.0, 1.0, ((height - lift) / drawn).max(0.2))) * turn, SPRING_WIRE);
            }
            // Camshafts: the lobe point of the current angle faces the roller.
            let set = if side < 0.0 { self.plan.cams.len() } else { 0 };
            for (k, (cam, &mesh)) in self.plan.cams.iter().zip(&ids.cams[set.min(ids.cams.len())..]).enumerate() {
                let at = Vec3::new(d.e + side * (cam.x - d.e), 0.0, cam.z);
                let dir = Vec2::new(-side * cam.axis.x, -cam.axis.y);
                let pose = frame * ep::cam_pose(at, dir, 0.5 * phi);
                push(mesh, pose, mt.polished_steel);
                push(ids.cam_flanks[set + k], pose, mt.steel.finished(finish::TURNED));
            }
            // Plugs.
            for p in &self.geometry.plugs {
                let (tip, ax) = ep::plug_frame(&self.geometry, d, &self.plan, side, 0.0, p);
                let t = frame * Mat4::from_translation(tip) * z_to(ax);
                // Nickel-plated shell.
                push(ids.plug_metal, t, Material { base: std::array::from_fn(|k| mt.steel.base[k] * [1.12, 1.08, 1.0][k]), ..mt.steel });
                push(ids.plug_ceramic, t, CERAMIC);
                push(ids.plug_tips, t, mt.polished_steel);
            }
            if let (Some((steel, body)), Some(Some(i))) = (ids.injector, self.injectors.get(c)) {
                let t = Mat4::from_translation(i.tip) * z_to(i.axis);
                push(steel, t, mt.polished_steel);
                push(body, t, mt.black);
            }
        }

        for &m in ids.rails.iter().filter(|_| opt.visible.details) {
            push(m, Mat4::IDENTITY, mt.zinc);
        }

        // Camshafts, from one end of the bank to the other inside the cover.
        for (bank, &tau) in d.tilt.iter().enumerate() {
            let span = bank_span(&self.geometry, bank);
            if span.0 > span.1 {
                continue;
            }
            let side = if tau > 1e-6 { -1.0 } else { 1.0 };
            let reach = ep::end_bearing(d) + 0.045 * b;
            for (cam, &(journals, core)) in self.plan.cams.iter().zip(&ids.cam_shafts[(bank * self.plan.cams.len()).min(ids.cam_shafts.len())..]) {
                let at = |a: f32| Vec3::new(d.e + side * (cam.x - d.e), -a, cam.z);
                let (from, to) = (at(span.0 - reach), at(span.1 + reach));
                let pose = bank_frame(tau, 0.0) * Mat4::from_translation(from) * z_to(to - from);
                push(journals, pose, mt.polished_steel);
                push(core, pose, CAM_CORE);
            }
        }

        let ax0 = self.crank_x[0];
        push(ids.flywheel, Mat4::from_translation(Vec3::new(ax0 - 0.0015, 0.0, 0.0)) * Mat4::from_rotation_x(psi0) * Mat4::from_rotation_y(-FRAC_PI_2), mt.cast_iron.finished(finish::TURNED));
        let front = self.crank_x[1] + ep::front_depth(d, &self.plan);
        // Ends of the crankshaft, beyond the first and last throws.
        let throws = self.geometry.cylinders.iter().fold((f32::MAX, f32::MIN), |(l, h), c| (l.min(c.axial as f32), h.max(c.axial as f32)));
        if throws.0 <= throws.1 {
            let web = 0.5 * d.pl + d.tw;
            // Stepped down for the sprocket of the timing belt.
            let (end, turn) = (front + 0.1 * b, Mat4::from_rotation_x(psi0));
            let step = self.plan.drive.as_ref().map(|t| (self.crank_x[1] + tp::Layers::new(t).plate + 0.0012 * t.k, tp::nose(t)));
            let step = step.or(self.plan.chain.as_ref().map(|t| (self.crank_x[1] + t.layers().plate, t.nose())));
            push(ids.crank_end, turn * segment(Vec3::X * (throws.1 + 0.98 * web), Vec3::X * step.map_or(end, |s| s.0), ep::crank_end(d)), mt.steel);
            if let Some((x, r)) = step {
                push(ids.crank_end, turn * segment(Vec3::X * (x - 0.001), Vec3::X * end, r), mt.steel);
            }
            push(ids.crank_end, segment(Vec3::X * (ax0 - 0.0015), Vec3::X * (throws.0 - 0.98 * web), 0.99 * d.rj), mt.steel);
        }
        push(ids.pulley, Mat4::from_translation(Vec3::X * (front + 0.05 * b)) * Mat4::from_rotation_x(psi0) * Mat4::from_rotation_y(FRAC_PI_2), Material::dielectric([0.025, 0.025, 0.027], 0.35).finished(finish::PLASTIC));

        // Timing drive. The belt runs with the crankshaft from its place at the firing dead centre of the first cylinder,
        // over the whole time simulated: its print comes back to the same sprocket teeth only after many turns.
        let phi = snap.cylinders.first().map_or(0.0, |s| s.angle_atdc_deg.to_radians());
        let cycle = 4.0 * std::f64::consts::PI;
        let turned = phi + cycle * ((snap.theta - phi) / cycle).round();
        let turned = if turned.is_finite() { turned } else { 0.0 };
        if let (Some(t), Some(m)) = (&self.plan.drive, &ids.timing) {
            let l = tp::Layers::new(t);
            for (i, belt) in t.belts().enumerate() {
                let (edges, w) = (if i == 0 { l.belt } else { l.link }, &belt.wheels[0]);
                let x = self.crank_x[1] + edges[0];
                // Camshafts turn at half speed.
                let run = turned * w.r as f64 * if i == 0 { 1.0 } else { 0.5 };
                let on = |length: f32| run.rem_euclid(length as f64) as f32;
                let step = belt.length / belt.teeth().max(1) as f32;
                let pose = (on(step) / step * tp::BELT_POSES as f32).round() as MeshId % tp::BELT_POSES;
                let at = Mat4::from_translation(Vec3::X * x);
                push(m.belts[i].0 + pose, at, BELT);
                push(m.belts[i].1 + pose, at, BELT_FABRIC);
                for (n, (w, s)) in belt.wheels.iter().zip(&m.sprockets[i]).enumerate() {
                    let angle = belt.phase(n) + w.way() * on(std::f32::consts::TAU * w.r) / w.r;
                    if let Some([body, screw, paint]) = *s {
                        let place = tp::wheel_pose(x - 0.001 * t.k, w.c, angle);
                        push(body, place, if w.role == Role::Crank { mt.steel.finished(finish::PEENED) } else { SINTERED });
                        push(screw, place, mt.zinc);
                        if i == 0 {
                            push(paint, place, PRINT);
                        }
                    } else {
                        let place = tp::wheel_pose(x - 0.0015 * t.k, w.c, angle);
                        push(m.roller.0, place, if w.role == Role::Tensioner { mt.steel.finished(finish::TURNED) } else { mt.aluminium });
                        push(m.roller.1, place, if w.role == Role::Tensioner { TENSIONER_SEAL } else { SEAL });
                    }
                    // End of the camshaft, inside the hub; the one that is not on the main belt stops at the small one.
                    if let Role::Cam { bank, cam } = w.role
                        && (i == 0 || !t.belt.wheels.iter().any(|o| o.role == w.role))
                    {
                        let from = bank_span(&self.geometry, bank).1 + ep::end_bearing(d) + 0.04 * b;
                        let c = Vec3::new(0.0, w.c.x, w.c.y);
                        let r = tp::shaft_radius(&self.plan, cam);
                        push(m.snout, segment(c + Vec3::X * from, c + Vec3::X * (x + 0.5 * (edges[1] - edges[0])), r), mt.polished_steel);
                    }
                }
                if i == 0 {
                    for &(mesh, s) in &m.marks {
                        push(mesh, tp::mark_pose(belt, s + on(belt.length), x, edges[1] - edges[0]), PRINT);
                    }
                }
            }
            push(m.fixed[1], Mat4::IDENTITY, mt.zinc);
        }
        // Timing chains: every link is a rigid part, from pin to pin.
        if let (Some(t), Some(m)) = (&self.plan.chain, &ids.chain) {
            for (i, l) in t.loops.iter().enumerate() {
                let (path, x) = (&l.path, self.crank_x[1] + t.x(l));
                let run = turned * path.wheels[0].r as f64 * if l.between { 0.5 } else { 1.0 };
                let on = |length: f32| run.rem_euclid(length as f64) as f32;
                let n = path.teeth();
                for j in 0..n {
                    let steel = if m.timed[i].contains(&j) { TIMED_LINK } else { CHAIN };
                    push(m.links[i][(j + 1) % 2], ch::link_pose(path, j as f32 * path.length / n as f32 + on(path.length), x), steel);
                }
                for (n, (w, s)) in path.wheels.iter().zip(&m.sprockets[i]).enumerate() {
                    let Some([body, screw, paint]) = *s else { continue };
                    let angle = path.phase(n) + w.way() * on(std::f32::consts::TAU * w.r) / w.r;
                    let place = tp::wheel_pose(x - 0.5 * ch::width(path.pitch), w.c, angle);
                    push(body, place, if w.role == Role::Crank { mt.steel.finished(finish::PEENED) } else { SINTERED });
                    push(paint, place, PRINT);
                    // The camshaft ends inside the hub of its outermost sprocket.
                    let last = !t.loops.iter().any(|o| o.plane > l.plane && o.path.wheels.iter().any(|q| q.role == w.role));
                    if last || w.role == Role::Crank {
                        push(screw, place, mt.zinc);
                    }
                    if let Role::Cam { bank, cam } = w.role && last {
                        let from = bank_span(&self.geometry, bank).1 + ep::end_bearing(d) + 0.04 * b;
                        let c = Vec3::new(0.0, w.c.x, w.c.y);
                        push(m.snout, segment(c + Vec3::X * from, c + Vec3::X * x, tp::shaft_radius(&self.plan, cam)), mt.polished_steel);
                    }
                }
            }
            push(m.blades[0], Mat4::IDENTITY, NYLON);
            push(m.blades[1], Mat4::IDENTITY, mt.cast_aluminium);
            push(m.blades[2], Mat4::IDENTITY, mt.zinc);
        }

        // Families of moving parts: hidden, or cut with the rest on demand (they keep whole by
        // default: they are what a section is for).
        let crank = [ids.throw, ids.journals, ids.rod, ids.rod_bolts, ids.bush, ids.shells, ids.piston, ids.crown, ids.rings, ids.coating, ids.pin, ids.crank_end, ids.flywheel, ids.pulley];
        let spring = |m: MeshId| ids.springs.iter().any(|&s| (s..s + SPRING_POSES).contains(&m));
        let shaft = |m: MeshId| ids.cam_shafts.iter().any(|s| s.0 == m || s.1 == m);
        let gear = |m: MeshId| ids.valves.contains(&m) || ids.keepers.contains(&m) || ids.fingers.as_flattened().contains(&m) || ids.buckets.contains(&m) || ids.cams.contains(&m) || spring(m) || ids.cups.iter().any(|c| c.0 == m || c.1 == m) || ids.cam_flanks.contains(&m) || shaft(m) || ids.timing.as_ref().is_some_and(|t| t.moving(m) || t.fixed[1] == m) || ids.chain.as_ref().is_some_and(|t| t.gear(m));
        let pistons: Vec<Mat4> = out.iter().filter(|i| i.mesh == ids.piston).map(|i| i.transform).collect();
        out.retain(|i| (opt.visible.crank || !crank.contains(&i.mesh)) && (opt.visible.valve_gear || !gear(i.mesh)));
        if is_cut && opt.cut.housings && opt.section != Section::Longitudinal && !opt.cut.keep_loose {
            // The camshafts run along the whole bank.
            for i in out.iter_mut().filter(|i| shaft(i.mesh)) {
                i.material.flags |= flags::CUT;
            }
        }
        if is_cut && opt.cut.moving {
            for i in out.iter_mut().filter(|i| crank.contains(&i.mesh) || gear(i.mesh) && !spring(i.mesh)) {
                i.material.flags |= flags::CUT;
            }
        }

        // Ducts. A cut across the engine opens them too; a cut along it would remove the whole side
        // that carries them, so they stay whole there.
        let mut cells: Vec<CellSurface> = Vec::new();
        let ducts_cut = is_cut && opt.cut.ducts.unwrap_or(opt.section != Section::Longitudinal);
        let flag = |on: bool| if on { flags::CUT } else { 0 };
        let (cut, cut_turbo) = (flag(ducts_cut), flag(ducts_cut && opt.cut.turbo));
        let wall_at = |pi: usize, f: f32| -> Option<f64> {
            let w = snap.pipe_walls.get(pi).filter(|w| !w.is_empty())?;
            Some(w[((f * w.len() as f32) as usize).min(w.len() - 1)])
        };
        // Data colours of the gas show where the ducts are open; from outside they are metal.
        let clear = opt.cut.clear_ducts || opt.section == Section::XRay;
        let gas_inside = data && opt.gas && (ducts_cut || clear);
        let shown = |g: Group| match g {
            Group::Ducts => opt.visible.ducts,
            Group::Turbo => opt.visible.turbo,
            Group::Details => opt.visible.details && opt.visible.ducts,
        };
        for p in self.ducts.iter().filter(|p| if p.in_head { opt.visible.housings } else { shown(p.group) }) {
            let base = finish_material(p.finish, su, mt);
            let wall = |t: Option<f64>, emissivity: f64| {
                let mut m = base;
                if let Some(t) = t && matches!(p.finish, Finish::Wall(WallMaterial::StainlessSteel | WallMaterial::CarbonSteel) | Finish::Weld) {
                    m.base = temper_colour(base.base, t);
                }
                wall_mat(m, t, emissivity)
            };
            let mut mat;
            let mut range = None;
            let mut bore = [0.0; 2];
            let veiled = !data && p.inside;
            match p.source {
                Source::Pipe(pi) => {
                    let pg = &self.geometry.pipes[pi];
                    let n = pg.n_cells.max(1);
                    let first = cells.len() as u32;
                    mat = wall(wall_at(pi, 0.5), pg.emissivity);
                    let gas = if gas_inside && p.inside { snap.pipes.get(pi).filter(|g| !g.is_empty()) } else { None };
                    if gas.is_some() {
                        mat.metallic = 0.0;
                        mat.roughness = 0.6;
                    }
                    for k in 0..n {
                        let f = (k as f32 + 0.5) / n as f32;
                        let mut c = wall(wall_at(pi, f), pg.emissivity);
                        if let Some(g) = gas {
                            let g = g[(k * g.len() / n).min(g.len() - 1)];
                            c.base = pal.gas(g.p, g.t, g.y_burned, g.y_fuel);
                        }
                        let mut s = CellSurface { base: [c.base[0], c.base[1], c.base[2], 1.0], emission: [c.emission[0], c.emission[1], c.emission[2], 0.0], glow: [0.0; 4] };
                        if veiled && let Some(g) = snap.pipes.get(pi).filter(|g| !g.is_empty()) {
                            let g = g[(k * g.len() / n).min(g.len() - 1)];
                            gas::cell_glow(&mut s, g.t, g.y_burned, &opt.medium);
                        }
                        cells.push(s);
                    }
                    if veiled {
                        mat.flags |= flags::GAS;
                        bore = [0.5 * pg.d_left as f32, 0.5 * pg.d_right as f32];
                    }
                    range = Some((first, n as u32));
                }
                Source::PipeEnd(pi, right) => mat = wall(wall_at(pi, if right { 1.0 } else { 0.0 }), self.geometry.pipes[pi].emissivity),
                Source::None => mat = base,
            }
            if let Some(v) = p.volume
                && gas_inside
                && let Some(&(pr, t)) = snap.volumes.get(v)
            {
                let ex = matches!(p.source, Source::PipeEnd(q, _) if self.geometry.pipes[q].exhaust);
                mat = Material::dielectric(pal.gas(pr, t, if ex { 1.0 } else { 0.0 }, 0.0), 0.6);
            }
            if let Some(v) = p.volume
                && veiled
                && let Some(&(_, t)) = snap.volumes.get(v)
            {
                let ex = matches!(p.source, Source::PipeEnd(q, _) if self.geometry.pipes[q].exhaust);
                let mut s = CellSurface { base: [mat.base[0], mat.base[1], mat.base[2], 1.0], emission: [mat.emission[0], mat.emission[1], mat.emission[2], 0.0], glow: [0.0; 4] };
                gas::cell_glow(&mut s, t, if ex { 1.0 } else { 0.0 }, &opt.medium);
                let half = self.layout.elements.iter().find(|e| matches!(e.kind, ElementKind::Vessel { volume: Some(w), .. } | ElementKind::Silencer { volume: w } if w == v)).map_or(0.05, |e| e.half.min_element());
                range = Some((cells.len() as u32, 1));
                cells.push(s);
                mat.flags |= flags::GAS;
                bore = [half; 2];
            }
            if p.in_head {
                // The port is a surface of the head solid.
                mat = ghost(mat);
            } else {
                mat.flags |= if p.group == Group::Turbo { cut_turbo } else { cut };
                let coloured = gas_inside && p.inside && (range.is_some() || p.volume.is_some());
                if clear && coloured {
                    mat.flags |= flags::FILM;
                    mat.alpha = opt.colour_opacity.clamp(0.0, 1.0);
                } else if clear {
                    mat.flags |= flags::GHOST;
                    (mat.alpha, mat.ior) = (if p.inside { 0.3 } else { 1.0 } * su.glass.opacity, su.glass.ior);
                }
            }
            out.push(Instance { mesh: p.mesh, transform: Mat4::IDENTITY, material: mat, clip: None, cells: range, bore });
        }
        // Shared meshes drawn inside the ducts.
        let mut on_ducts: Vec<(MeshId, Mat4)> = Vec::new();
        for el in &self.layout.elements {
            if el.kind == ElementKind::Throttle && opt.visible.ducts {
                // Butterfly on its spindle.
                let rr = el.half.x;
                let a = (snap.throttle.clamp(0.0, 1.0) as f32) * FRAC_PI_2;
                let plate = Mat4::from_rotation_x(a) * Mat4::from_translation(Vec3::new(0.0, 0.0, -0.001)) * Mat4::from_scale(Vec3::new(0.985 * rr, 0.985 * rr, 0.002));
                for (mesh, t, m) in [(ids.cylinder, plate, mt.polished_steel), (ids.cylinder_lo, segment(Vec3::new(-rr - 0.012, 0.0, 0.0), Vec3::new(rr + 0.017, 0.0, 0.0), 0.0042), mt.steel)] {
                    on_ducts.push((mesh, el.frame * t));
                    out.push(Instance { mesh, transform: el.frame * t, material: m, clip: None, cells: None, bore: [0.0; 2] });
                }
            }
        }
        for (venturi, frame, parts) in self.carburettors.iter().flatten().filter(|_| opt.visible.ducts) {
            for &(mesh, material, motion) in parts {
                let transform = *frame * venturi.pose(motion, snap.throttle as f32);
                let mut m = material;
                let opens = m.flags & flags::CUT != 0;
                m.flags &= !flags::CUT;
                if opens && clear && m.flags & flags::LIQUID == 0 && motion == crate::carburettor::Motion::Fixed && m.metallic > 0.5 && m.base[2] > 0.5 {
                    // Its castings are of glass with the ducts.
                    m.flags |= flags::GHOST;
                    (m.alpha, m.ior) = (su.glass.opacity, su.glass.ior);
                }
                if opens {
                    m.flags |= cut;
                } else {
                    on_ducts.push((mesh, transform));
                }
                out.push(Instance { mesh, transform, material: m, clip: None, cells: None, bore: [0.0; 2] });
            }
        }
        for (c, place, parts) in self.reeds.iter().filter(|_| opt.visible.ducts) {
            let lift = snap.cylinders.get(*c).map_or(0.0, |s| s.reed_lift as f32);
            let lift = if lift.is_finite() { lift } else { 0.0 };
            for &(mesh, material, segment) in parts {
                let transform = segment.map_or(*place, |s| *place * s.pose(lift));
                let mut m = material;
                let opens = m.flags & flags::CUT != 0;
                m.flags &= !flags::CUT;
                if opens {
                    m.flags |= cut;
                } else {
                    on_ducts.push((mesh, transform));
                }
                out.push(Instance { mesh, transform, material: m, clip: None, cells: None, bore: [0.0; 2] });
            }
        }
        for &(e, compressor, turbine) in ids.wheels.iter().filter(|_| opt.visible.turbo) {
            let el = &self.layout.elements[e];
            let ElementKind::Turbo { turbo, .. } = el.kind else { continue };
            let speed = snap.turbos.get(turbo).map(|t| t.0).unwrap_or(0.0);
            let spin = el.frame * Mat4::from_rotation_z(((speed * snap.time) % std::f64::consts::TAU) as f32);
            let hot = match self.ducts.iter().find(|p| p.group == Group::Turbo && p.finish == Finish::CastIron && p.source != Source::None).map(|p| p.source) {
                Some(Source::PipeEnd(pi, right)) => wall_at(pi, if right { 1.0 } else { 0.0 }),
                _ => None,
            };
            for (mesh, m) in [(compressor, mt.aluminium), (turbine, wall_mat(mt.steel, hot, WallMaterial::StainlessSteel.emissivity()))] {
                out.push(Instance { mesh, transform: spin, material: m, clip: None, cells: None, bore: [0.0; 2] });
            }
        }

        let plane = is_cut.then(|| self.section_plane(opt, snap.focus));
        // Part of an object is on the kept side of the plane.
        let reaches = |p: Vec4, mesh: MeshId, t: &Mat4| {
            let (a, b) = self.boxes[mesh as usize];
            let half = (b - a) * 0.5;
            let n = p.truncate();
            let reach = (0..3).map(|k| (t.col(k).truncate() * half[k]).dot(n).abs()).sum::<f32>();
            n.dot(t.transform_point3((a + b) * 0.5)) + p.w < reach
        };
        // The moving parts that stand wholly in the removed part go with it.
        let engine = opt.cut.housings && opt.section != Section::Longitudinal && !opt.cut.keep_loose;

        // Gas in the cylinders and flame fronts (translucent, raster only). It goes with the pistons: whole,
        // cut or absent as they are.
        let mut transparent: Vec<Instance> = Vec::new();
        let mut gases = GasFrame::default();
        for (c, s) in snap.cylinders.iter().enumerate() {
            if c >= self.geometry.cylinders.len() {
                break;
            }
            let (frame, side) = self.cylinder_frame(c);
            // Crown = pin height at TDC − distance from TDC + pin-to-crown height.
            let crown = ((d.r + d.l).powi(2) - d.e * d.e).max(0.0).sqrt() - (s.piston_from_tdc as f32).max(0.0) + d.pin_to_crown;
            let crown = if crown.is_finite() { crown } else { d.deck - 0.01 };
            let hidden = engine && !opt.cut.moving && plane.is_some_and(|p| pistons.get(c).is_some_and(|t| !reaches(p, ids.piston, t)));
            gases.push(&self.geometry, d, &self.gaps, s, frame, side, crown, hidden);
            let glow = if opt.flame && (data || opt.medium.combustion) { crate::spark::glow(&s.sparks, snap.time, opt.spark_persistence) } else { Default::default() };
            if glow.level > 0.0 && !hidden {
                let at = frame * Mat4::from_translation(Vec3::new(d.e, 0.0, d.deck));
                // The halo grows with the flame kernel, and is never smaller than a few pixels.
                let far = at.transform_point3(Vec3::Z * d.roof_h).distance(opt.camera);
                let kernel = if s.burning && s.flame_radius.is_finite() { 0.8 * s.flame_radius.clamp(0.0, 0.004) as f32 } else { 0.0 };
                gases.light_plugs(glow.level, glow.age, 0.0009f32.max(kernel).max(0.0032 * far));
                for (k, p) in self.geometry.plugs.iter().enumerate() {
                    let (tip, ax) = ep::plug_frame(&self.geometry, d, &self.plan, side, 0.0, p);
                    let (shape, pose) = crate::spark::arc(&glow, c, k);
                    let l = 70.0 * glow.level * opt.reference_luminance;
                    let mut m = Material::dielectric([0.0; 3], 1.0);
                    m.emission = [0.9 * l, 0.85 * l, 1.2 * l];
                    m.alpha = 0.99;
                    m.flags = flags::ARC;
                    transparent.push(Instance { mesh: ids.arcs + shape as MeshId, transform: frame * Mat4::from_translation(tip - ax * ep::GAP_DEPTH) * z_to(ax) * pose, material: m, clip: None, cells: None, bore: [0.0; 2] });
                }
            }
            if hidden {
                continue;
            }
            if opt.gas && data {
                let t = if s.burning { s.t_burned * s.burned_fraction + s.t_unburned * (1.0 - s.burned_fraction) } else { s.t_unburned };
                let mut m = Material::dielectric(pal.gas(s.p, t, s.burned_fraction, 0.0), 0.8);
                m.alpha = opt.colour_opacity.clamp(0.0, 1.0);
                let h = (d.deck - crown).max(1e-5);
                transparent.push(Instance {
                    mesh: ids.cylinder,
                    transform: frame * Mat4::from_translation(Vec3::new(d.e, 0.0, crown + 1e-4)) * Mat4::from_scale(Vec3::new(0.5 * b * 0.99, 0.5 * b * 0.99, h - 2e-4)),
                    material: m,
                    clip: None,
                    cells: None,
                    bore: [0.0; 2],
                });
                if let Some((r, depth)) = self.geometry.bowl {
                    let (r, depth) = (0.99 * r as f32, depth as f32);
                    transparent.push(Instance {
                        mesh: ids.cylinder,
                        transform: frame * Mat4::from_translation(Vec3::new(d.e, 0.0, crown - depth + 1e-4)) * Mat4::from_scale(Vec3::new(r, r, depth - 1e-4)),
                        material: m,
                        clip: None,
                        cells: None,
                        bore: [0.0; 2],
                    });
                }
            }
            let rf = s.flame_radius as f32;
            if opt.flame && data && s.burning && rf.is_finite() && rf > 0.0 {
                for p in &self.gaps {
                    let tip = Vec3::new(d.e + side * p.x, p.y, d.deck + p.z);
                    let mut m = Material::dielectric([1.0, 0.55, 0.15], 0.9);
                    // Data colour: not a physical flame luminance [S].
                    m.emission = [opt.reference_luminance * 0.8, opt.reference_luminance * 0.35, opt.reference_luminance * 0.08];
                    m.alpha = 0.5;
                    let origin = frame.transform_point3(Vec3::new(d.e, 0.0, crown));
                    transparent.push(Instance {
                        mesh: ids.sphere,
                        transform: frame * Mat4::from_translation(tip) * Mat4::from_scale(Vec3::splat(rf)),
                        material: m,
                        clip: Some(Clip { origin, axis: frame.transform_vector3(Vec3::Z).normalize(), radius: 0.5 * b, z: [0.0, d.deck + d.roof_h - crown] }),
                        cells: None,
                        bore: [0.0; 2],
                    });
                }
            }
        }
        // Turbulence turns over with the crankshaft, so it freezes with the simulation.
        gases.set_options(&opt.medium, !data, opt.reference_luminance, (snap.theta.rem_euclid(1000.0 * std::f64::consts::TAU) / std::f64::consts::TAU) as f32 * 4.0, is_cut && opt.cut.moving, [if opt.cut.hatch { su.hatch.clamp(0.0, 1.0) } else { 0.0 }, su.hatch_size.max(0.1), if data { 0.0 } else { su.grain.clamp(0.0, 3.0) }]);

        // What stands whole in the removed part would float in the air: throttle plates and wheels
        // of open ducts, and the moving parts unless they are asked for.
        if let Some(p) = plane {
            let loose = |m: MeshId| crank.contains(&m) || gear(m);
            out.retain(|i| {
                if i.material.flags & flags::CUT != 0 || !(if loose(i.mesh) && !on_ducts.contains(&(i.mesh, i.transform)) { engine } else { ducts_cut }) {
                    return true;
                }
                reaches(p, i.mesh, &i.transform)
            });
        }
        out.extend(transparent);
        let mut particles = opt.particles;
        particles.ducts &= opt.visible.ducts;
        let mut flow = if particles.on { FlowFrame::new(&self.geometry, snap) } else { FlowFrame::default() };
        if particles.on && data {
            flow.colour(&self.geometry, snap, pal);
        }
        Frame { instances: out, cells, gas: gases, flow, particles, plane, rim: su.glass.rim, glass: su.glass.tint, pose_sets: self.ids.springs.iter().map(|&s| s..s + SPRING_POSES).chain(self.ids.oil.map(|s| s..s + ep::OIL_POSES)).chain(self.ids.timing.iter().flat_map(|t| &t.belts).flat_map(|b| [b.0, b.1]).map(|s| s..s + tp::BELT_POSES)).collect() }
    }
}

/// Frame of a bank tilted by `tau` about x (columns: lateral ê, −x, bore axis d; origin at
/// `axial` on the crank axis).
pub fn bank_frame(tau: f32, axial: f32) -> Mat4 {
    let e = Vec3::new(0.0, tau.cos(), tau.sin());
    let d = Vec3::new(0.0, -tau.sin(), tau.cos());
    Mat4::from_cols(e.extend(0.0), Vec4::new(-1.0, 0.0, 0.0, 0.0), d.extend(0.0), Vec4::new(axial, 0.0, 0.0, 1.0))
}

/// Clean surface of a finish. Metals: measured F0 (see [`materials`]); the rest is typical **[S]**.
fn finish_material(f: Finish, su: &Surfaces, mt: &Palette3) -> Material {
    use materials::*;
    let (m, grain) = match f {
        Finish::Wall(WallMaterial::CastIron) | Finish::CastIron => (su.iron.apply(Material::metal([0.34, 0.32, 0.31], 0.58), CAST_IRON), finish::IRON),
        Finish::Wall(WallMaterial::AluminiumAlloy) => (su.intake.apply(INTAKE, INTAKE), finish::DRAWN),
        Finish::Wall(WallMaterial::CarbonSteel) => (su.exhaust.apply(Material::metal([0.50, 0.50, 0.51], 0.36), EXHAUST), finish::DRAWN),
        Finish::Wall(WallMaterial::StainlessSteel) => (su.exhaust.apply(EXHAUST, EXHAUST), finish::DRAWN),
        Finish::Plastic => (su.plastic.apply(Material::dielectric([0.022, 0.022, 0.024], 0.42), BLACK), finish::PLASTIC),
        Finish::Rubber => (Material::dielectric([0.012, 0.020, 0.055], 0.38), finish::RUBBER),
        Finish::CastAluminium => (mt.cast_aluminium, finish::CAST),
        // The duct meshes are in world coordinates: no turning marks about an axis of theirs.
        Finish::Machined => (mt.aluminium, finish::DRAWN),
        Finish::Bolt => (mt.zinc, finish::ZINC),
        Finish::Weld => (su.exhaust.apply(Material::metal([0.46, 0.45, 0.44], 0.32), EXHAUST), finish::IRON),
        Finish::Paper => (Material::dielectric([0.42, 0.10, 0.06], 0.85), finish::PAPER),
    };
    m.finished(grain)
}

/// Forged and shot-peened steel left as it is: darker and rougher than its machined parts **[S]**.
fn forged(m: Material) -> Material {
    Material { base: m.base.map(|c| 0.72 * c), roughness: (m.roughness + 0.14).min(1.0), ..m }.finished(finish::PEENED)
}

/// Aluminium that the flame has tanned: chamber walls, piston crown **[S]**.
fn burned(m: Material) -> Material {
    Material { base: std::array::from_fn(|k| m.base[k] * [0.60, 0.55, 0.49][k]), roughness: m.roughness.max(0.42), ..m }.finished(finish::PEENED)
}

/// Steel of a valve: ground martensitic steel at the intake; at the exhaust, austenitic steel browned by the burned
/// gas and rougher **[S]**.
fn valve_steel(steel: Material, exhaust: bool) -> Material {
    let (tint, rough) = if exhaust { ([0.80, 0.69, 0.60], 0.08) } else { ([1.06, 1.06, 1.06], -0.05) };
    Material { base: std::array::from_fn(|k| (steel.base[k] * tint[k]).min(1.0)), roughness: (steel.roughness + rough).clamp(0.05, 1.0), ..steel }.finished(finish::TURNED)
}

/// Reflectance of steel with the oxide film of its temperature: the tempering colours (straw at
/// 220 °C, purple at 280 °C, blue at 300 °C, grey above 350 °C: metallurgy handbooks), then the
/// dull brown-grey scale of long service. The tints themselves are matched by eye **[S]**.
fn temper_colour(clean: [f32; 3], t_k: f64) -> [f32; 3] {
    const TABLE: [(f64, [f32; 3]); 8] = [
        (440.0, [1.0, 1.0, 1.0]),
        (495.0, [1.02, 0.90, 0.62]),
        (530.0, [0.88, 0.62, 0.36]),
        (555.0, [0.58, 0.36, 0.52]),
        (580.0, [0.34, 0.42, 0.78]),
        (630.0, [0.50, 0.60, 0.72]),
        (720.0, [0.62, 0.58, 0.54]),
        (900.0, [0.46, 0.40, 0.36]),
    ];
    let k = TABLE.partition_point(|x| x.0 <= t_k);
    let f = if k == 0 {
        TABLE[0].1
    } else if k == TABLE.len() {
        TABLE[k - 1].1
    } else {
        let ((a, x), (b, y)) = (TABLE[k - 1], TABLE[k]);
        let u = ((t_k - a) / (b - a)) as f32;
        std::array::from_fn(|i| x[i] + (y[i] - x[i]) * u)
    };
    std::array::from_fn(|i| clean[i] * (1.0 + 0.55 * (f[i] - 1.0)))
}

#[cfg(test)]
pub(crate) mod tests {
    use sim_core::engine::config::{CamDrive, ValveDrive};
    use super::*;
    use sim_core::engine::snapshot::{CellSample, CylinderGeom, CylinderSample, LinkGeom, PipeGeom, ValveGeom};

    struct Grey;
    impl Palette for Grey {
        fn gas(&self, _: f64, t: f64, _: f64, _: f64) -> [f32; 3] {
            [(t / 3000.0) as f32; 3]
        }
        fn wall(&self, t: f64) -> [f32; 3] {
            [(t / 1200.0) as f32; 3]
        }
    }

    pub(crate) fn geometry(roof: RoofGeom, n_cyl: usize, bank_angle: f64) -> EngineGeometry {
        let pipe = |name: &str, exhaust| PipeGeom { name: name.into(), exhaust, length: 0.4, d_left: 0.03, d_right: 0.035, n_cells: 10, emissivity: 0.8, ..Default::default() };
        let mut valves = Vec::new();
        for (ex, x) in [(false, -0.016), (true, 0.016)] {
            for y in [-0.012, 0.012] {
                valves.push(ValveGeom { exhaust: ex, x, y, head_diameter: 0.022, stem_diameter: 0.006 });
            }
        }
        EngineGeometry {
            injector_sites: Vec::new(),
            bore: 0.08,
            dome_height: 0.0,
            valve_drive: Default::default(),
            cam_drive: Default::default(),
            silencers: vec![],
            stroke: 0.086,
            rod_length: 0.14,
            pin_offset: 0.0005,
            deck_clearance: 0.0008,
            roof,
            valves,
            plugs: vec![[0.0, 0.0]],
            pipes: vec![pipe("runner", false), pipe("header", true)],
            volumes: Vec::new(),
            links: vec![
                LinkGeom::Valves { cylinder: 0, exhaust: false, port: (0, true) },
                LinkGeom::Open { port: (0, false) },
                LinkGeom::Valves { cylinder: 0, exhaust: true, port: (1, false) },
                LinkGeom::Open { port: (1, true) },
            ],
            cylinders: (0..n_cyl)
                .map(|i| CylinderGeom { firing_angle: i as f64, bank: if bank_angle > 0.0 { i % 2 } else { 0 }, axial: 0.09 * (i / if bank_angle > 0.0 { 2 } else { 1 }) as f64 })
                .collect(),
            bank_angle,
            cycle_angle: 4.0 * std::f64::consts::PI,
            valve_events_deg: [-10.0, 220.0, -250.0, 20.0],
            ..Default::default()
        }
    }

    pub(crate) fn snapshot(g: &EngineGeometry, angle: f64) -> EngineSnapshot {
        let cyl = |i: usize| CylinderSample {
            angle_atdc_deg: angle + 180.0 * i as f64,
            piston_from_tdc: 0.01,
            valve_lifts: vec![0.004; g.valves.len()],
            p: 40e5,
            t_unburned: 800.0,
            t_burned: 2400.0,
            burning: true,
            burned_fraction: 0.4,
            flame_radius: 0.02,
            density: 8.0,
            y_fuel: 0.06,
            y_burned: 0.4,
            volume: 5e-5,
            ..Default::default()
        };
        EngineSnapshot {
            cylinders: (0..g.cylinders.len()).map(cyl).collect(),
            walls: vec![("head_face", 520.0), ("liner", 420.0), ("piston", 560.0), ("valve", 600.0), ("valve", 610.0), ("valve", 980.0), ("valve", 990.0), ("block", 380.0)],
            pipes: vec![vec![CellSample { p: 1e5, t: 320.0, ..Default::default() }; 10], vec![CellSample { p: 1.2e5, t: 1100.0, y_burned: 1.0, ..Default::default() }; 10]],
            pipe_walls: vec![vec![330.0; 4], vec![1050.0; 4]],
            throttle: 0.5,
            ..Default::default()
        }
    }

    #[test]
    fn every_roof_and_arrangement_builds_and_poses() {
        for roof in [RoofGeom::Flat, RoofGeom::PentRoof(0.35, 0.35), RoofGeom::PentRoof(0.2, 0.4), RoofGeom::Hemispherical] {
            for (n, ba) in [(1, 0.0), (4, 0.0), (4, std::f64::consts::FRAC_PI_2), (2, std::f64::consts::PI)] {
                let g = geometry(roof, n, ba);
                let s = EngineScene::new(&g);
                for sec in [Section::Closed, Section::Longitudinal, Section::Transverse, Section::XRay] {
                    for a in [0.0, 90.0, 270.0, f64::NAN] {
                        let f = s.frame(&snapshot(&g, a), &SceneOptions { section: sec, ..SceneOptions::default() }, &Grey);
                        assert!(f.instances.iter().all(|i| (i.mesh as usize) < s.meshes.len()));
                        assert!(f.instances.iter().all(|i| i.transform.is_finite()), "{roof:?} {n} {ba} {sec:?} {a}");
                    }
                }
                let (lo, hi) = s.bounds();
                assert!(lo.is_finite() && hi.is_finite() && hi.z > lo.z);
            }
        }
    }

    /// Every vertex has a finite place and a unit normal, whatever the size and the arrangement: a zero normal turns into
    /// invalid light in the traced views.
    #[test]
    fn meshes_are_sound_at_every_size() {
        for (bore, stroke, n, bank) in [(0.030, 0.026, 1, 0.0), (0.054, 0.0545, 2, 0.0), (0.150, 0.200, 3, 0.0), (0.100, 0.060, 12, 1.05), (0.070, 0.110, 8, std::f64::consts::FRAC_PI_2)] {
            let mut g = geometry(RoofGeom::PentRoof(0.3, 0.3), n, bank);
            let k = bore / g.bore;
            (g.bore, g.stroke, g.rod_length) = (bore, stroke, 1.7 * stroke);
            for v in &mut g.valves {
                (v.x, v.y, v.head_diameter, v.stem_diameter) = (v.x * k, v.y * k, v.head_diameter * k, v.stem_diameter * k);
            }
            g.cylinders.iter_mut().for_each(|c| c.axial *= k);
            let s = EngineScene::new(&g);
            for (i, m) in s.meshes.iter().enumerate() {
                let bad = m.positions.iter().zip(&m.normals).filter(|(p, q)| !p.is_finite() || (q.length() - 1.0).abs() > 1e-2).count();
                assert_eq!(bad, 0, "bore {bore}: {bad} vertices of {} of {}", m.positions.len(), s.name_of(i as MeshId));
            }
        }
    }

    #[test]
    fn silencer_shell_encloses_its_core_with_the_simulated_volume() {
        use sim_core::engine::snapshot::SilencerGeom;
        let mut g = geometry(RoofGeom::Flat, 1, 0.0);
        let pipe = g.pipes.iter().position(|p| p.exhaust).unwrap();
        g.volumes.push(("shell".into(), 5e-3));
        g.silencers = vec![SilencerGeom { pipe, shell: Some(g.volumes.len() - 1), range: (0.03, 0.37) }];
        let s = EngineScene::new(&g);
        let can = s.ducts.iter().find(|p| p.volume == Some(g.volumes.len() - 1) && p.inside).expect("shell");
        let m = &s.meshes[can.mesh as usize];
        // The inside of the can is open around the core: divergence theorem about its centre with
        // the core cylinder (radius of the 35 mm pipe and its wall) taken out.
        let c = m.positions.iter().sum::<Vec3>() / m.positions.len() as f32;
        let shell: f32 = m.indices.chunks(3).map(|t| { let [a, b, d] = [t[0], t[1], t[2]].map(|i| m.positions[i as usize] - c); a.dot(b.cross(d)) / 6.0 }).sum::<f32>().abs();
        let core = 0.0175 + 0.0015;
        // The cone from the centre to the open core surface: a third of area times radius.
        let hole = std::f32::consts::PI * core * core * 0.34 * 2.0 / 3.0;
        assert!(((shell - hole) / 5e-3 - 1.0).abs() < 0.02, "volume {}", shell - hole);
    }

    /// Uneven valve angles in a V: on both banks the valves stand square to the roof of the casting, and
    /// the dome of the piston has its ridge under that of the roof.
    #[test]
    fn uneven_roof_is_mirrored_on_the_second_bank() {
        let mut g = geometry(RoofGeom::PentRoof(0.2, 0.4), 4, std::f64::consts::FRAC_PI_2);
        g.dome_height = 0.004;
        let s = EngineScene::new(&g);
        let d = &s.dims;
        let ridge = g.roof.pent(0.5 * g.bore).unwrap().ridge() as f32;
        assert!(ridge > 0.0);
        let f = s.frame(&snapshot(&g, 0.0), &SceneOptions::default(), &Grey);
        let pistons: Vec<_> = f.instances.iter().filter(|i| i.mesh == s.ids.crown).collect();
        assert_eq!(pistons.len(), 4);
        let mut sides = Vec::new();
        for (c, piston) in pistons.iter().enumerate() {
            let (frame, side) = s.cylinder_frame(c);
            sides.push(side);
            let to_bank = frame.inverse() * piston.transform;
            let m = &s.meshes[s.ids.crown as usize];
            let top = m.positions.iter().map(|&p| to_bank.transform_point3(p)).max_by(|a, b| a.z.total_cmp(&b.z)).unwrap();
            assert!((top.x - d.e - side * ridge).abs() < 1e-3 * d.b, "cylinder {c}: dome ridge at {}", top.x - d.e);
            // Chamber cut out of the casting: its surface passes through the seats of both sides.
            let cut = crate::engine_parts::chamber(&g, d, Vec3::new(d.e, 0.0, d.deck), side).unwrap();
            for v in &g.valves {
                let p = Vec3::new(d.e + side * v.x as f32, v.y as f32, d.deck + d.roof_at(g.roof, v.x as f32, v.y as f32));
                assert!(cut.distance(p).abs() < 1e-6, "cylinder {c}: seat {} off the roof", cut.distance(p));
            }
        }
        assert!(sides.contains(&1.0) && sides.contains(&-1.0));
    }

    #[test]
    fn piston_dome_follows_the_roof_without_crossing_it() {
        for roof in [RoofGeom::PentRoof(0.35, 0.35), RoofGeom::PentRoof(0.2, 0.4), RoofGeom::Hemispherical] {
            for frac in [0.5f64, 1.0] {
                let mut g = geometry(roof, 1, 0.0);
                let flat = EngineScene::new(&g);
                let d = flat.dims.clone();
                g.dome_height = frac * d.roof_h as f64;
                let s = EngineScene::new(&g);
                let m = &s.meshes[s.ids.crown as usize];
                let top = m.positions.iter().map(|p| p.z).fold(f32::MIN, f32::max);
                let dome = g.dome_height as f32;
                assert!((top - (d.pin_to_crown + dome)).abs() < 1e-3 * d.b, "{roof:?} {frac}: top {top}");
                // At TDC the gap over every dome point is the deck gap plus the lowering, never less.
                for p in &m.positions {
                    if p.z > d.pin_to_crown + 1e-6 {
                        let allowed = d.pin_to_crown + d.roof_at(roof, p.x, p.y) - (d.roof_h - dome);
                        assert!(p.z <= allowed + 1e-4 * d.b, "{roof:?} {frac}: {p:?} above {allowed}");
                    }
                }
                assert!(m.positions.len() > flat.meshes[flat.ids.crown as usize].positions.len());
            }
        }
    }

    #[test]
    fn rod_length_is_rigid_and_piston_follows_the_simulation() {
        let g = geometry(RoofGeom::Flat, 1, 0.0);
        let s = EngineScene::new(&g);
        let d = &s.dims;
        for deg in (0..720).step_by(15) {
            let phi = (deg as f32).to_radians();
            let crankpin = Vec3::new(d.r * phi.sin(), 0.0, d.r * phi.cos());
            let lat = crankpin.x - d.e;
            let pin = Vec3::new(d.e, 0.0, crankpin.z + (d.l * d.l - lat * lat).sqrt());
            assert!((pin.distance(crankpin) - d.l).abs() < 1e-6);
            // Same slider-crank as sim-core (§4.1): distance from TDC.
            let len = sim_core::units::Length::new;
            let kin = sim_core::kinematics::SliderCrank::new(len(g.bore), len(g.stroke), len(g.rod_length), len(g.pin_offset), 10.0).unwrap();
            let s_tdc = ((d.r + d.l).powi(2) - d.e * d.e).sqrt();
            let ours = s_tdc - pin.z;
            let theirs = kin.distance_from_tdc(phi as f64) as f32;
            assert!((ours - theirs).abs() < 2e-6, "{deg}: {ours} vs {theirs}");
        }
    }

    #[test]
    fn cams_touch_their_followers_and_castings_keep_the_moving_parts_clear() {
        for drive in [ValveDrive::Finger, ValveDrive::Bucket] {
        let path = format!("{}/../../presets/inline4_4t_si.toml", env!("CARGO_MANIFEST_DIR"));
        let mut config = sim_core::engine::EngineConfig::load(&path).unwrap();
        config.valve_drive = drive;
        let e = sim_core::engine::Engine::new(config, 300.0).unwrap();
        let g = e.geometry();
        let s = EngineScene::new(&g);
        let d = &s.dims;
        for (cam, &mesh) in s.plan.cams.iter().zip(&s.ids.cams) {
            let curve = &g.lift_curves[usize::from(cam.exhaust)];
            for phi in (0..72).map(|k| 10.0 * k as f32) {
                let lift = curve[(phi / 720.0 * curve.len() as f32) as usize] as f32;
                let dir = Vec2::new(-cam.axis.x, -cam.axis.y);
                let m = ep::cam_pose(Vec3::ZERO, dir, 0.5 * phi.to_radians());
                // Every roller touches its lobe and does not enter it.
                for v in g.valves.iter().filter(|v| v.exhaust == cam.exhaust) {
                    let (r, centre) = follower(&g, d, &s.plan, v, cam);
                    let c = dir.rotate(centre(lift));
                    let lobe = s.meshes[mesh as usize].positions.iter().filter(|p| (p.z + v.y as f32).abs() < 0.009);
                    let gap = lobe.map(|&p| m.transform_vector3(p)).map(|p| Vec2::new(p.x, p.z).distance(c)).fold(f32::MAX, f32::min);
                    assert!((gap - r).abs() < 6e-4, "{phi}: gap {}", gap - r);
                }
            }
        }
        // The castings leave the bores and the crank circle free.
        for &p in &s.meshes[s.ids.block as usize].positions {
            for c in &g.cylinders {
                let axial = (p.x - c.axial as f32).abs();
                if axial < 0.49 * d.b && p.z > d.bore_bottom && p.z < d.deck {
                    assert!(Vec2::new(axial, p.y - d.e).length() > 0.5 * d.b, "casting inside a bore at {p}");
                }
                if axial < 0.5 * d.pl + d.tw {
                    assert!(p.truncate().with_x(p.y).with_y(p.z).length() > d.rc, "casting inside the crank circle at {p}");
                }
            }
        }
        }
    }

    /// Index of the triangles of a mesh, in its own frame, for winding numbers.
    struct Shape {
        tris: Vec<[Vec3; 3]>,
        nodes: Vec<crate::bvh::Node>,
        order: Vec<u32>,
        verts: Vec<Vec3>,
        lo: Vec3,
        hi: Vec3,
        /// Cells of the box: all of a cell that no triangle touches is on one side. 0 not known yet, 1 outside, 2 inside,
        /// 3 touched by the surface.
        cells: Vec<std::sync::atomic::AtomicU8>,
    }

    /// Cells of a [`Shape`] along each axis.
    const CELLS: usize = 80;

    /// A shape at its place: name, box in the world.
    struct Placed {
        name: String,
        shape: std::sync::Arc<Shape>,
        to_world: Mat4,
        to_part: Mat4,
        lo: Vec3,
        hi: Vec3,
        moves: bool,
    }

    impl Placed {
        fn new(name: String, shape: std::sync::Arc<Shape>, t: Mat4, moves: bool) -> Placed {
            let (c, h) = ((shape.lo + shape.hi) * 0.5, (shape.hi - shape.lo) * 0.5);
            let (c, h) = (t.transform_point3(c), t.x_axis.truncate().abs() * h.x + t.y_axis.truncate().abs() * h.y + t.z_axis.truncate().abs() * h.z);
            Placed { name, shape, to_world: t, to_part: t.inverse(), lo: c - h, hi: c + h, moves }
        }
    }

    impl Shape {
        fn new(m: &Mesh) -> Shape {
            let tris: Vec<[Vec3; 3]> = m.indices.chunks(3).map(|i| [0, 1, 2].map(|k| m.positions[i[k] as usize])).collect();
            let boxes: Vec<_> = tris.iter().map(|t| t.iter().fold(crate::bvh::Aabb::EMPTY, |b, &v| b.grow(v))).collect();
            let (nodes, order) = crate::bvh::build(&boxes, 4);
            let (lo, hi) = m.bounds();
            Shape { tris, nodes, order, verts: m.positions.clone(), lo, hi, cells: (0..CELLS * CELLS * CELLS).map(|_| Default::default()).collect() }
        }

        /// Whether `o`, a point of the box, is inside.
        fn inside(&self, o: Vec3) -> bool {
            use std::sync::atomic::Ordering::Relaxed;
            let size = ((self.hi - self.lo) / CELLS as f32).max(Vec3::splat(1e-9));
            let c = ((o - self.lo) / size).as_uvec3().min(glam::UVec3::splat(CELLS as u32 - 1));
            let cell = &self.cells[c.x as usize + CELLS * (c.y as usize + CELLS * c.z as usize)];
            match cell.load(Relaxed) {
                1 => return false,
                2 => return true,
                3 => return self.wound(o),
                _ => {}
            }
            let (lo, hi) = (self.lo + (c.as_vec3() - 0.01) * size, self.lo + (c.as_vec3() + 1.01) * size);
            let mut stack = vec![0u32];
            while let Some(k) = stack.pop() {
                let b = &self.nodes[k as usize];
                if Vec3::from(b.min).cmpgt(hi).any() || Vec3::from(b.max).cmplt(lo).any() {
                    continue;
                }
                if b.count == 0 {
                    stack.extend([b.a, b.a + 1]);
                } else if self.order[b.a as usize..(b.a + b.count) as usize].iter().any(|&i| { let [p, q, r] = self.tris[i as usize]; p.min(q).min(r).cmple(hi).all() && p.max(q).max(r).cmpge(lo).all() }) {
                    cell.store(3, Relaxed);
                    return self.wound(o);
                }
            }
            let inside = self.wound(o);
            cell.store(if inside { 2 } else { 1 }, Relaxed);
            inside
        }

        /// Signed crossings along a skew line above 0 on three of them: inside a solid of outward faces.
        fn wound(&self, o: Vec3) -> bool {
            [Vec3::new(0.3713, 0.5571, 0.7429), Vec3::new(-0.6113, 0.2371, -0.7551), Vec3::new(0.1213, -0.9071, 0.2129)].into_iter().all(|d| self.crossings(o, d.normalize()) > 0)
        }

        fn crossings(&self, o: Vec3, dir: Vec3) -> i32 {
            let inv = dir.recip();
            let mut n = 0;
            let mut stack = vec![0u32];
            while let Some(k) = stack.pop() {
                let b = &self.nodes[k as usize];
                let (a, c) = ((Vec3::from(b.min) - o) * inv, (Vec3::from(b.max) - o) * inv);
                let (t0, t1) = (a.min(c).max_element().max(0.0), a.max(c).min_element());
                if t0 > t1 {
                    continue;
                }
                if b.count == 0 {
                    stack.extend([b.a, b.a + 1]);
                    continue;
                }
                for &i in &self.order[b.a as usize..(b.a + b.count) as usize] {
                    let [p, q, r] = self.tris[i as usize];
                    let (e1, e2) = (q - p, r - p);
                    let h = dir.cross(e2);
                    let det = e1.dot(h);
                    if det.abs() < 1e-16 {
                        continue;
                    }
                    let s = (o - p) / det;
                    let (u, w) = (s.dot(h), s.cross(e1));
                    let v = dir.dot(w);
                    let t = e2.dot(w);
                    if u >= 0.0 && v >= 0.0 && u + v <= 1.0 && t > 0.0 {
                        n += if det < 0.0 { 1 } else { -1 };
                    }
                }
            }
            n
        }

        /// Distance to the surface, m, searched up to `max`.
        fn depth(&self, p: Vec3, max: f32) -> f32 {
            let mut best = max;
            let mut stack = vec![0u32];
            while let Some(k) = stack.pop() {
                let b = &self.nodes[k as usize];
                let c = p.clamp(Vec3::from(b.min), Vec3::from(b.max));
                if c.distance(p) >= best {
                    continue;
                }
                if b.count == 0 {
                    stack.extend([b.a, b.a + 1]);
                    continue;
                }
                for &i in &self.order[b.a as usize..(b.a + b.count) as usize] {
                    best = best.min(to_triangle(p, self.tris[i as usize]));
                }
            }
            best
        }
    }

    #[test]
    fn oil_rests_flat_and_waves_inside_the_pan() {
        let e = sim_core::engine::Engine::new(sim_core::engine::EngineConfig::load(format!("{}/../../presets/inline4_4t_si.toml", env!("CARGO_MANIFEST_DIR"))).unwrap(), 300.0).unwrap();
        let s = EngineScene::new(&e.geometry());
        let first = s.ids.oil.unwrap() as usize;
        let poses = &s.meshes[first..first + ep::OIL_POSES as usize];
        let (lo, hi) = poses[0].bounds();
        assert_eq!(ep::oil_pose(0.0, 1.3), 0);
        assert_ne!(ep::oil_pose(100.0, 0.0), ep::oil_pose(100.0, 0.5));
        assert_eq!(ep::oil_pose(600.0, 0.1), ep::oil_pose(600.0, 2.1));
        assert!(ep::oil_pose(600.0, 1.99) < ep::OIL_POSES);
        let flange = ep::flange_z(&s.dims);
        for m in &poses[1..] {
            assert_eq!(m.positions.len(), poses[0].positions.len());
            let (a, b) = m.bounds();
            assert!(a.abs_diff_eq(lo, 1e-6) && b.truncate().abs_diff_eq(hi.truncate(), 1e-6));
            assert!(b.z > hi.z && b.z < flange, "{} {} {flange}", hi.z, b.z);
        }
        // At rest the surface is flat; the waves move it.
        let top = |m: &Mesh| m.positions.iter().zip(&m.normals).filter(|(p, n)| n.z > 0.9 && p.z > hi.z - 1e-3).count();
        assert!(top(&poses[0]) > 100);
        assert_ne!(poses[1].positions, poses[2].positions);
    }

    /// Distance to a triangle (C. Ericson, "Real-Time Collision Detection", §5.1.5).
    fn to_triangle(p: Vec3, [a, b, c]: [Vec3; 3]) -> f32 {
        let edge = |a: Vec3, b: Vec3| { let e = b - a; (a + e * ((p - a).dot(e) / e.length_squared().max(1e-20)).clamp(0.0, 1.0)).distance(p) };
        let n = (b - a).cross(c - a);
        let inside = [(a, b), (b, c), (c, a)].iter().all(|&(u, v)| (v - u).cross(p - u).dot(n) >= 0.0);
        if inside && n.length_squared() > 1e-24 { (p - a).dot(n.normalize()).abs() } else { edge(a, b).min(edge(b, c)).min(edge(c, a)) }
    }

    impl EngineScene {
        fn name_of(&self, m: MeshId) -> String {
            let i = &self.ids;
            let one = [("piston", i.piston), ("rings", i.rings), ("crown", i.crown), ("coating", i.coating), ("rod", i.rod), ("throw", i.throw), ("journals", i.journals), ("flywheel", i.flywheel), ("plug", i.plug_metal), ("plug", i.plug_tips), ("ceramic", i.plug_ceramic), ("liner", i.bore), ("block", i.block), ("bulkheads", i.bulkheads), ("sump", i.sump), ("front", i.front), ("screws", i.screws), ("rod_bolts", i.rod_bolts), ("shells", i.bush), ("shells", i.shells), ("pulley", i.pulley), ("pin", i.pin), ("crank_end", i.crank_end), ("shaft", i.cylinder_lo), ("cylinder", i.cylinder)];
            if let Some((n, _)) = one.iter().find(|x| x.1 == m) {
                return n.to_string();
            }
            if i.injector.is_some_and(|(a, b)| a == m || b == m) {
                return "injector".into();
            }
            for (n, l) in [("rail", &i.rails), ("head", &i.head), ("cover", &i.cover), ("trim", &i.trim), ("gasket", &i.gasket), ("cam", &i.cams), ("valve", &i.valves), ("keeper", &i.keepers), ("ceiling", &i.chambers)] {
                if l.contains(&m) {
                    return n.to_string();
                }
            }
            if let Some(f) = i.fingers.iter().find(|f| f.contains(&m)) {
                return if f[2] == m { "adjuster" } else { "finger" }.into();
            }
            if i.buckets.contains(&m) {
                return "bucket".into();
            }
            if i.springs.iter().any(|&s| (s..s + SPRING_POSES).contains(&m)) || i.cups.iter().any(|c| c.0 == m || c.1 == m) {
                return "spring".into();
            }
            if (i.arcs..i.arcs + crate::spark::SHAPES as MeshId).contains(&m) {
                return "ceiling".into();
            }
            if i.oil.is_some_and(|s| (s..s + ep::OIL_POSES).contains(&m)) {
                return "oil".into();
            }
            if i.seats.iter().any(|s| s.0 == m) {
                return "seat".into();
            }
            if i.seats.iter().any(|s| s.1 == m) {
                return "guide".into();
            }
            if i.cam_flanks.contains(&m) || i.cam_shafts.iter().any(|s| s.0 == m || s.1 == m) {
                return "cam".into();
            }
            if let Some(t) = &i.timing {
                let known = [(t.belt(m), "belt"), (t.sprockets[0][0].is_some_and(|s| s.contains(&m)), "crank_sprocket"), (t.sprocket(m), "sprocket"), (t.snout == m, "cam"), (t.roller.0 == m || t.roller.1 == m, "roller"), (t.fixed[1] == m, "mount"), (t.fixed[4] == m, "screws"), (t.fixed.contains(&m), "backplate")];
                if let Some(k) = known.iter().find(|k| k.0) {
                    return k.1.into();
                }
            }
            if let Some(t) = &i.chain {
                let known = [(t.link(m), "chain"), (t.sprockets.iter().flat_map(|l| l.first().copied().flatten()).any(|s| s.contains(&m)) && !t.sprockets.iter().flat_map(|l| &l[1..]).flatten().any(|s| s.contains(&m)), "crank_sprocket"), (t.sprocket(m), "sprocket"), (t.snout == m, "cam"), (t.blades.contains(&m), "blade"), (t.screws == m, "screws"), (t.covers.contains(&m), "front")];
                if let Some(k) = known.iter().find(|k| k.0) {
                    return k.1.into();
                }
            }
            if i.fins == Some(m) {
                return "fins".into();
            }
            if i.wheels.iter().any(|w| w.1 == m || w.2 == m) {
                return "wheel".into();
            }
            self.ducts.iter().find(|d| d.mesh == m).map_or("?".into(), |d| {
                let what = match d.source {
                    Source::Pipe(p) => self.geometry.pipes[p].name.clone(),
                    Source::PipeEnd(p, r) => format!("end({} {r})", self.geometry.pipes[p].name),
                    Source::None => String::new(),
                };
                format!("{:?}/{:?} {what} {}{}{}", d.group, d.finish, if d.inside { "INSIDE" } else { "" }, if d.in_head { "INHEAD" } else { "" }, d.volume.map_or(String::new(), |v| format!("vol {}", self.geometry.volumes[v].0)))
            })
        }
    }

    /// Two parts that enter one another: names, depth (m), number of vertices, place, crank angle (deg).
    type Contact = ((String, String), f32, usize, Vec3, f32);

    /// Contacts of the parts of a preset at `poses` instants of a cycle. Pipes are not counted where they are joined to something.
    fn contacts(name: &str, poses: usize) -> Vec<Contact> {
        // `<preset>+bucket`: the same engine driven by buckets.
        // `<preset>+belt`, `+chain`: with that timing drive.
        let (name, cams) = name.strip_suffix("+belt").map(|n| (n, Some(CamDrive::Belt))).or(name.strip_suffix("+chain").map(|n| (n, Some(CamDrive::Chain)))).unwrap_or((name, None));
        let (name, drive) = name.strip_suffix("+bucket").map_or((name, ValveDrive::Finger), |n| (n, ValveDrive::Bucket));
        // The measured engines have their folder.
        let file = if name.starts_with("epa") { format!("validation/{name}/engine") } else { format!("presets/{name}") };
        let path = format!("{}/../../{file}.toml", env!("CARGO_MANIFEST_DIR"));
        let mut config = sim_core::engine::EngineConfig::load(&path).unwrap();
        config.valve_drive = drive;
        config.cam_drive = cams.or(config.cam_drive);
        let mut e = sim_core::engine::Engine::new(config, 300.0).unwrap();
        let g = e.geometry();
        let s = EngineScene::new(&g);
        let mut snaps = vec![e.snapshot()];
        for k in 1..poses {
            while e.theta() < g.cycle_angle * k as f64 / poses as f64 {
                e.step().unwrap();
            }
            snaps.push(e.snapshot());
        }
        let shapes: std::sync::Mutex<std::collections::HashMap<MeshId, std::sync::Arc<Shape>>> = Default::default();
        let next = std::sync::atomic::AtomicUsize::new(0);
        let mut worst: std::collections::BTreeMap<(String, String), (f32, usize, Vec3, f32)> = Default::default();
        // One task per pose.
        let found: Vec<_> = std::thread::scope(|sc| {
            let tasks: Vec<_> = (0..4).map(|_| sc.spawn(|| {
                let mut v = Vec::new();
                loop {
                    let k = next.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                    let Some(snap) = snaps.get(k) else { return v };
                    let f = s.frame(snap, &SceneOptions { section: Section::Closed, look: Look::Real, ..SceneOptions::default() }, &Grey);
                    let objs: Vec<Placed> = f.instances.iter().map(|i| {
                        // The chamber and the ports are parts of the surface of the head.
                        let head = s.ids.head.iter().position(|&h| h == i.mesh).map(|k| &s.solid_heads[k]);
                        let known = shapes.lock().unwrap().get(&i.mesh).cloned();
                        let shape = known.unwrap_or_else(|| {
                            // The crown closes the piston.
                            let whole = (i.mesh == s.ids.piston).then(|| { let mut m = s.meshes[s.ids.piston as usize].clone(); m.append(&s.meshes[s.ids.crown as usize]); m });
                            let whole = whole.or((i.mesh == s.ids.throw).then(|| { let mut m = s.meshes[s.ids.throw as usize].clone(); m.append(&s.meshes[s.ids.journals as usize]); m }));
                            let new = std::sync::Arc::new(Shape::new(whole.as_ref().or(head).unwrap_or(&s.meshes[i.mesh as usize])));
                            shapes.lock().unwrap().insert(i.mesh, new.clone());
                            new
                        });
                        let name = s.name_of(i.mesh);
                        let moves = name == "wheel" || MOVING.contains(&name.as_str());
                        Placed::new(name, shape, i.transform, moves)
                    }).collect();
                    // Pipes enter what they are joined to.
                    let ends: Vec<Vec<(Vec3, f32)>> = f.instances.iter().map(|i| match s.ducts.iter().find(|d| d.mesh == i.mesh).map(|d| d.source) {
                        Some(Source::Pipe(p)) => s.layout.pipes[p].iter().flat_map(|r| [(r.path[0], 1.3 * r.d[0]), (*r.path.last().unwrap(), 1.3 * r.d[1])]).collect(),
                        _ => Vec::new(),
                    }).collect();
                    let joint = |k: usize, p: Vec3| ends[k].iter().any(|e| e.0.distance(p) < e.1);
                    for (a, oa) in objs.iter().enumerate() {
                        for (b, ob) in objs.iter().enumerate() {
                            // Fixed parts once.
                            if a == b || ["ceiling", "crown"].contains(&oa.name.as_str()) || ["ceiling", "crown"].contains(&ob.name.as_str()) || oa.name.contains("INSIDE") || ob.name.contains("INSIDE") || oa.hi.cmplt(ob.lo).any() || ob.hi.cmplt(oa.lo).any() || k > 0 && !oa.moves && !ob.moves {
                                continue;
                            }
                            let step = (oa.shape.verts.len() / 6000).max(1);
                            let (mut n, mut deep, mut at) = (0, 0.0f32, Vec3::ZERO);
                            let to_b = ob.to_part * oa.to_world;
                            for &q in oa.shape.verts.iter().step_by(step) {
                                let p = to_b.transform_point3(q);
                                if p.cmplt(ob.shape.lo).any() || p.cmpgt(ob.shape.hi).any() || !ob.shape.inside(p) {
                                    continue;
                                }
                                let world = oa.to_world.transform_point3(q);
                                if joint(a, world) || joint(b, world) {
                                    continue;
                                }
                                let d = ob.shape.depth(p, 0.05);
                                if d > 0.0005 {
                                    n += 1;
                                    if d > deep { (deep, at) = (d, world) }
                                }
                            }
                            if n > 2 { v.push((oa.name.clone(), ob.name.clone(), deep, n, at, snap.theta.to_degrees() as f32)) }
                        }
                    }
                }
            })).collect();
            tasks.into_iter().flat_map(|t| t.join().unwrap()).collect()
        });
        for (a, b, deep, n, at, angle) in found {
            let w = worst.entry((a, b)).or_insert((0.0, 0, at, 0.0));
            if deep > w.0 { *w = (deep, n, at, angle) }
        }
        let mut v: Vec<_> = worst.into_iter().collect();
        v.sort_by(|a, b| b.1.0.total_cmp(&a.1.0));
        v.into_iter().map(|(k, (d, n, at, angle))| (k, d, n, at, angle)).collect()
    }

    /// `AUDIT=<preset> cargo test … audit -- --ignored --nocapture`.
    #[test]
    #[ignore = "report"]
    fn audit() {
        for ((a, b), d, n, at, angle) in contacts(&std::env::var("AUDIT").unwrap(), POSES) {
            println!("{:5.1} mm {n:5} pts  {a}  IN  {b}   at {:.0?}, {angle:.0} deg", d * 1000.0, at * 1000.0);
        }
    }

    /// Moving parts of the engine.
    const MOVING: [&str; 23] = ["belt", "chain", "crank_sprocket", "sprocket", "roller", "bucket", "finger", "piston", "coating", "rings", "pin", "rod", "rod_bolts", "shells", "throw", "journals", "crank_end", "flywheel", "pulley", "valve", "keeper", "cam", "spring"];

    /// Parts that touch by design: the crankshaft goes through its cover, the belt runs on its wheels, which turn on
    /// their mounts.
    const JOINED: [(&str, &str); 8] = [("chain", "sprocket"), ("chain", "crank_sprocket"), ("chain", "blade"), ("crank_end", "front"), ("belt", "sprocket"), ("belt", "crank_sprocket"), ("belt", "roller"), ("roller", "mount")];

    /// Instants of a cycle at which the contacts are looked for: every 10° of the two turns.
    const POSES: usize = 72;

    /// Nothing runs through anything else: ducts and vessels keep clear of the engine and of one
    /// another, and the moving parts of what stands around them.
    fn check_contacts(name: &str) {
        // Bodies made of several meshes.
        let body = |n: &str| match n {
            "throw" | "journals" | "crank_end" | "pulley" | "flywheel" | "crank_sprocket" => "crankshaft",
            "rod" | "rod_bolts" | "shells" => "rod",
            "piston" | "crown" | "coating" | "rings" => "piston",
            "valve" | "keeper" | "spring" | "bucket" => "valve",
            "wheel" => "turbo",
            "cam" | "sprocket" => "camshaft",
            _ => "",
        };
        // The crankshaft goes through the seal of its cover, a wheel turns inside its housing.
        let joined = |a: &str, b: &str| a == b || !body(a).is_empty() && body(a) == body(b) || [(a, b), (b, a)].iter().any(|p| JOINED.contains(p)) || a == "wheel" || b == "wheel";
        let moving = |n: &str| MOVING.contains(&n);
        let feed = |n: &str| n == "injector" || n == "rail";
        let duct = |n: &str| n.starts_with("Ducts/Wall") || n.starts_with("Ducts/Plastic") || n.starts_with("Ducts/CastAluminium end");
        let housing = |n: &str| duct(n) || ["block", "head", "cover", "sump", "front", "backplate"].contains(&n);
        let bad: Vec<String> = contacts(name, POSES)
            .into_iter()
            .filter(|((a, b), d, ..)| {
                // Half the wall of a thin tube is the deepest a point can be in it: a moving part may not enter anything.
                let limit = if moving(a) || moving(b) {
                    if joined(a, b) { return false }
                    0.0005
                } else if feed(a) && !feed(b) || feed(b) && !feed(a) {
                    0.002
                } else if duct(a) && housing(b) && !(a.contains("silencer") && b.contains("silencer")) {
                    // Flanges and saddles press a little into what they are bolted to.
                    0.0075
                } else {
                    return false;
                };
                *d > limit
            })
            .map(|((a, b), d, n, at, angle)| format!("{a} in {b}: {:.1} mm, {n} points at {at:.3}, {angle:.0}°", d * 1000.0))
            .collect();
        assert!(bad.is_empty(), "{name}:\n{}", bad.join("\n"));
    }

    /// Injectors under the intake ports of four valves and of two. (The measured six-cylinder diesel is left out: the
    /// place found for its four valves leaves no way between its cams.)
    #[test]
    fn nothing_collides_around_direct_injectors() {
        for name in ["epa_inline4_2.0l_di", "epa_v6_4.3l_di"] {
            check_contacts(name);
        }
    }

    /// Bucket tappets: the layouts of the head (one and two camshafts far apart, a V, four and two valves).
    #[test]
    fn nothing_collides_with_bucket_tappets() {
        for name in ["inline4_4t_si", "v6_4t_si", "single_cylinder_4t_diesel"] {
            check_contacts(&format!("{name}+bucket"));
        }
    }

    /// The timing drive that an engine does not have by default.
    #[test]
    fn nothing_collides_with_a_chain_on_a_four() {
        check_contacts("inline4_4t_si+chain");
    }

    #[test]
    fn nothing_collides_with_a_chain_on_a_v6() {
        check_contacts("v6_4t_si+chain");
    }

    #[test]
    fn nothing_collides_with_a_belt_on_small_engines() {
        for name in ["single_cylinder_4t_si_2v+belt", "v2_4t_si+belt"] {
            check_contacts(name);
        }
    }

    macro_rules! clear_presets {
        ($($test:ident $name:ident),*) => { $(#[test] fn $test() { check_contacts(stringify!($name)); })* };
    }
    clear_presets!(nothing_collides_in_the_inline_twin inline2_4t_si, nothing_collides_in_the_triple inline3_4t_si, nothing_collides_in_the_inline_six inline6_4t_si, nothing_collides_in_the_v_twin v2_4t_si, nothing_collides_in_the_v6 v6_4t_si, nothing_collides_in_the_flat_twin flat2_4t_si, nothing_collides_in_the_flat_four flat4_4t_si, nothing_collides_in_the_turbo_four inline4_4t_si_turbo, nothing_collides_in_the_four inline4_4t_si, nothing_collides_in_the_v8 v8_4t_si, nothing_collides_in_the_v12 v12_4t_si, nothing_collides_in_the_diesel single_cylinder_4t_diesel, nothing_collides_in_the_two_stroke single_cylinder_2t_125_gp, nothing_collides_in_the_two_valve_single single_cylinder_4t_si_2v);

    #[test]
    fn a_section_leaves_nothing_in_the_air_and_keeps_the_particles() {
        let g = geometry(RoofGeom::PentRoof(0.35, 0.35), 4, 0.0);
        let s = EngineScene::new(&g);
        let opt = SceneOptions { section: Section::Transverse, look: Look::Real, cut: SectionCut { cylinder: Some(1), ..SectionCut::default() }, ..SceneOptions::default() };
        let f = s.frame(&snapshot(&g, 40.0), &opt, &Grey);
        let pistons = |f: &Frame| f.instances.iter().filter(|i| i.mesh == s.ids.piston).count();
        // Cylinders 3 and 4 stand wholly on the removed side.
        assert_eq!(pistons(&f), 2);
        assert!(!f.particles.cut && f.plane.is_some());
        let keep = SceneOptions { cut: SectionCut { keep_loose: true, ..opt.cut }, ..opt };
        assert_eq!(pistons(&s.frame(&snapshot(&g, 40.0), &keep, &Grey)), 4);
        // The side does not depend on the camera unless asked.
        let behind = SceneOptions { camera: Vec3::new(-2.0, -1.0, 0.5), ..opt };
        assert_eq!(s.section_plane(&behind, 0), s.section_plane(&opt, 0));
    }

    #[test]
    fn hot_exhaust_glows_and_cold_parts_do_not() {
        let g = geometry(RoofGeom::PentRoof(0.3, 0.3), 1, 0.0);
        let s = EngineScene::new(&g);
        let f = s.frame(&snapshot(&g, 10.0), &SceneOptions { gas: false, ..SceneOptions::default() }, &Grey);
        let glow = |pipe: usize| {
            let d = s.ducts.iter().find(|p| p.source == Source::Pipe(pipe) && !p.inside).unwrap();
            let (first, n) = f.instances.iter().find(|i| i.mesh == d.mesh).unwrap().cells.unwrap();
            f.cells[first as usize..(first + n) as usize].iter().map(|c| c.emission[0]).fold(0.0, f32::max)
        };
        assert!(glow(1) > 0.0);
        assert_eq!(glow(0), 0.0);
    }
}
