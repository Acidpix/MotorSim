//! The engine as a 3D scene, built from the simulation's geometry and posed from its snapshots.
//!
//! World frame: metres, x along the crankshaft, z up, crankshaft axis on the x axis (the frame of
//! the acoustic source positions). What the simulation defines is drawn to its true size and
//! position: bore, stroke, rod, pin offset, deck clearance, roof, valves (positions, diameters,
//! lifts), plugs, flame radius, pipe lengths and diameters, volumes. Everything the simulation
//! does not know (block, journals, webs, piston rings, springs, housings) has illustrative
//! proportions scaled on the bore **[S]**, the same ones as the 2D cross-section.

use crate::blackbody::emission_rgb;
use crate::mesh::Mesh;
use crate::parts::{self, Detail, Finish, Group, Source};
use crate::route::{self, ElementKind, Layout, Obstacle, PortSite, Site};
use glam::{Mat4, Quat, Vec2, Vec3, Vec4};
use sim_core::engine::snapshot::{EngineGeometry, EngineSnapshot, RoofGeom};
use sim_core::thermal::materials::Material as WallMaterial;
use std::f32::consts::{FRAC_PI_2, PI, TAU};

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
    use super::Material;
    /// Cast aluminium alloy (block, head, piston): aluminium F0 (0.913, 0.922, 0.924), as-cast roughness.
    pub const CAST_ALUMINIUM: Material = Material::metal([0.913, 0.922, 0.924], 0.55);
    /// Machined aluminium (piston).
    pub const ALUMINIUM: Material = Material::metal([0.913, 0.922, 0.924], 0.32);
    /// Forged / machined steel (crankshaft, rods, valves): iron F0 (0.562, 0.565, 0.578).
    pub const STEEL: Material = Material::metal([0.562, 0.565, 0.578], 0.28);
    /// Ground steel (journals, pins).
    pub const POLISHED_STEEL: Material = Material::metal([0.562, 0.565, 0.578], 0.12);
    /// Oxidised exhaust steel.
    pub const EXHAUST_STEEL: Material = Material::metal([0.30, 0.26, 0.23], 0.55);
    /// Black paint / plastic (sump, intake parts).
    pub const BLACK: Material = Material::dielectric([0.03, 0.03, 0.035], 0.55);
    /// Alumina insulator of the spark plug.
    pub const CERAMIC: Material = Material::dielectric([0.80, 0.80, 0.78], 0.25);
    /// Cast iron (flywheel).
    pub const CAST_IRON: Material = Material::metal([0.45, 0.45, 0.46], 0.5);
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
}

/// Surface of one pipe cell; neighbours are interpolated.
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, bytemuck::Pod, bytemuck::Zeroable)]
pub struct CellSurface {
    /// Albedo or F0 reflectance.
    pub base: [f32; 4],
    /// Emitted radiance.
    pub emission: [f32; 4],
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
    /// Housings as ghosts (raster) or glass (path tracer).
    XRay,
}

/// Families of parts shown.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct Visible {
    /// Block, head, liners and sump.
    pub housings: bool,
    /// Pipes, volumes and their fittings.
    pub ducts: bool,
    /// Turbochargers.
    pub turbo: bool,
    /// Screws, clamps and weld beads.
    pub details: bool,
}

impl Default for Visible {
    fn default() -> Self {
        Visible { housings: true, ducts: true, turbo: true, details: true }
    }
}

/// Display options.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SceneOptions {
    /// Housing display.
    pub section: Section,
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
    /// Families of parts shown.
    pub visible: Visible,
    /// Luminance of a white diffuse surface under the current lighting, cd/m², used to make the
    /// data colours of the flame visible whatever the exposure.
    pub reference_luminance: f32,
}

impl Default for SceneOptions {
    fn default() -> Self {
        SceneOptions { section: Section::Longitudinal, camera: Vec3::new(0.5, 1.0, 0.5), gas: true, wall_colors: false, glow: true, flame: true, visible: Visible::default(), reference_luminance: 100.0 }
    }
}

/// Data colours, supplied by the application so the 3D view matches the 2D views.
pub trait Palette {
    /// Colour of a gas state (linear sRGB, 0..1).
    fn gas(&self, p: f64, t: f64, y_burned: f64, y_fuel: f64) -> [f32; 3];
    /// Colour of a wall temperature (linear sRGB, 0..1).
    fn wall(&self, t: f64) -> [f32; 3];
}

/// A posed scene.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Frame {
    /// Objects.
    pub instances: Vec<Instance>,
    /// Surfaces of the pipe cells (see [`Instance::cells`]).
    pub cells: Vec<CellSurface>,
    /// Section plane `(n, d)`: points with `n·p + d > 0` are removed from [`flags::CUT`] objects.
    pub plane: Option<Vec4>,
}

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
    /// Counterweight radius.
    pub rc: f32,
    /// Axis tilt of each bank about x, rad.
    pub tilt: Vec<f32>,
}

impl Dims {
    fn new(g: &EngineGeometry) -> Dims {
        let fin = |x: f64, d: f64| if x.is_finite() && x > 0.0 { x as f32 } else { d as f32 };
        let b = fin(g.bore, 0.08).max(0.01);
        let r = fin(g.stroke, 0.08).max(0.004) / 2.0;
        let l = fin(g.rod_length, 0.15).max(1.2 * r);
        let e = if g.pin_offset.is_finite() { g.pin_offset as f32 } else { 0.0 };
        let dc = if g.deck_clearance.is_finite() { g.deck_clearance.max(0.0) as f32 } else { 0.001 };
        // Piston proportions of the 2D cross-section: pin to crown 0.30 B, total height 0.55 B [S].
        let pin_to_crown = 0.30 * b;
        let skirt = 0.25 * b;
        let s_tdc = ((r + l).powi(2) - e * e).max(0.0).sqrt();
        let s_bdc = ((l - r).powi(2) - e * e).max(0.0).sqrt();
        let deck = s_tdc + pin_to_crown + dc;
        let roof_h = match g.roof {
            RoofGeom::Flat => 0.0,
            RoofGeom::PentRoof(a) => 0.5 * b * (if a.is_finite() { a as f32 } else { 0.3 }).clamp(0.0, 1.2).tan(),
            RoofGeom::Hemispherical => 0.5 * b,
        };
        let mut axial: Vec<f32> = g.cylinders.iter().filter(|c| c.bank == 0).map(|c| c.axial as f32).collect();
        axial.sort_by(f32::total_cmp);
        let pitch = axial.windows(2).map(|w| w[1] - w[0]).filter(|d| *d > 1e-4).fold(f32::MAX, f32::min);
        let pitch = if pitch == f32::MAX { 1.25 * b } else { pitch.max(0.6 * b) };
        let rj = 0.32 * b;
        let rp = (0.28 * b).min(0.9 * r + 0.15 * b);
        let rc = (r + 0.35 * b).min(0.95 * (l - r - skirt).max(r));
        let banks = g.cylinders.iter().map(|c| c.bank).max().unwrap_or(0) + 1;
        let ba = if g.bank_angle.is_finite() { g.bank_angle as f32 } else { 0.0 };
        let tilt = (0..banks).map(|k| if banks == 1 { 0.0 } else if k == 0 { -ba / 2.0 } else { ba / 2.0 }).collect();
        Dims {
            b,
            r,
            l,
            e,
            pin_to_crown,
            skirt,
            deck,
            roof_h,
            bore_bottom: s_bdc + pin_to_crown - 0.45 * b,
            head_top: deck + roof_h + 0.55 * b,
            pitch,
            width: 1.6 * b,
            rj,
            rp,
            tw: 0.16 * b,
            pl: 0.40 * b,
            rc,
            tilt,
        }
    }

    /// Roof height above the deck at head-plane point (x, y).
    pub fn roof_at(&self, roof: RoofGeom, x: f32, y: f32) -> f32 {
        let rb = 0.5 * self.b;
        match roof {
            RoofGeom::Flat => 0.0,
            RoofGeom::PentRoof(_) => (rb - x.abs()).max(0.0) * if rb > 0.0 { self.roof_h / rb } else { 0.0 },
            RoofGeom::Hemispherical => (rb * rb - x * x - y * y).max(0.0).sqrt(),
        }
    }

    /// Valve and plug axis (unit, head-plane frame, pointing out of the chamber) at (x, y).
    pub fn roof_axis(&self, roof: RoofGeom, x: f32, y: f32) -> Vec3 {
        match roof {
            RoofGeom::Flat => Vec3::Z,
            RoofGeom::PentRoof(_) => {
                let t = self.roof_h / (0.5 * self.b).max(1e-6);
                Vec3::new(x.signum() * t, 0.0, 1.0).normalize()
            }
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
    rings: MeshId,
    rod: MeshId,
    throw: MeshId,
    flywheel: MeshId,
    spring: MeshId,
    plug_metal: MeshId,
    plug_ceramic: MeshId,
    bore: MeshId,
    ceiling: MeshId,
    block: Vec<MeshId>,
    head: Vec<MeshId>,
    sump: MeshId,
    valves: Vec<MeshId>,
    /// Compressor and turbine wheels of every placed turbocharger, with its element index.
    wheels: Vec<(usize, MeshId, MeshId)>,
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
    /// Geometry the scene was built from.
    pub geometry: EngineGeometry,
    /// Derived dimensions.
    pub dims: Dims,
    /// Placed duct system.
    pub layout: Layout,
    ids: Ids,
    ducts: Vec<DuctPart>,
    /// Crankshaft extent along x.
    crank_x: [f32; 2],
    /// Stem length of each valve, m.
    stem: Vec<f32>,
    /// Closed spring length of each valve, m.
    spring_len: Vec<f32>,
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
fn hull(mut pts: Vec<Vec2>) -> Vec<Vec2> {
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
    // Top surface: centre vertex, then rings.
    let c = m.vertex(Vec3::new(0.0, 0.0, z0 + h(0.0, 0.0)), Vec3::Z);
    let mut idx = vec![vec![0u32; segs]; rings];
    for (i, row) in idx.iter_mut().enumerate() {
        let r = rr * (i + 1) as f32 / rings as f32;
        for (j, v) in row.iter_mut().enumerate() {
            let a = j as f32 / segs as f32 * std::f32::consts::TAU;
            let (x, y) = (r * a.cos(), r * a.sin());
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
        let (x0, y0, x1, y1) = (rr * a0.cos(), rr * a0.sin(), rr * a1.cos(), rr * a1.sin());
        let (h0, h1) = (h(x0, y0), h(x1, y1));
        if h0 <= 0.0 && h1 <= 0.0 {
            continue;
        }
        let (n0, n1) = (Vec3::new(a0.cos(), a0.sin(), 0.0), Vec3::new(a1.cos(), a1.sin(), 0.0));
        let b0 = m.vertex(Vec3::new(x0, y0, z0), n0);
        let b1 = m.vertex(Vec3::new(x1, y1, z0), n1);
        let t1 = m.vertex(Vec3::new(x1, y1, z0 + h1), n1);
        let t0 = m.vertex(Vec3::new(x0, y0, z0 + h0), n0);
        m.quad(b0, b1, t1, t0);
    }
    m
}

impl EngineScene {
    /// Builds the meshes and the duct layout for `geometry`.
    pub fn new(geometry: &EngineGeometry) -> EngineScene {
        EngineScene::with_detail(geometry, Detail(1.0))
    }

    /// Same with a mesh fineness.
    pub fn with_detail(geometry: &EngineGeometry, detail: Detail) -> EngineScene {
        let d = Dims::new(geometry);
        let mut meshes: Vec<Mesh> = Vec::new();
        let mut add = |m: Mesh| -> MeshId {
            meshes.push(m);
            (meshes.len() - 1) as MeshId
        };
        let b = d.b;
        let mut ids = Ids {
            cylinder: add(Mesh::cylinder(64)),
            cylinder_lo: add(Mesh::cylinder(20)),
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
        let grooves = [0.215 * b, 0.165 * b, 0.115 * b];
        let gw = 0.022 * b;
        let mut prof = vec![(0.0, -sk), (rr - 0.01 * b, -sk), (rr, -sk + 0.02 * b), (rr, grooves[2])];
        for (i, &gz) in grooves.iter().rev().enumerate() {
            prof.extend_from_slice(&[(rr - g, gz), (rr - g, gz + gw), (rr, gz + gw)]);
            let next = if i + 1 < grooves.len() { grooves[grooves.len() - 2 - i] } else { pc - 0.012 * b };
            prof.push((rr, next));
        }
        prof.extend_from_slice(&[(rr - 0.012 * b, pc), (0.0, pc)]);
        let mut piston = Mesh::lathe(&prof, 72);
        let dome = (geometry.dome_height as f32).clamp(0.0, d.roof_h);
        if dome.is_finite() && dome > 0.0 {
            piston.append(&dome_cap(&d, geometry.roof, dome, rr - 0.012 * b, pc));
        }
        ids.piston = add(piston);
        let mut rings = Mesh::default();
        for &gz in &grooves {
            rings.append(&Mesh::lathe(&[(rr - g * 0.9, gz + 0.002 * b), (rr * 1.001, gz + 0.002 * b), (rr * 1.001, gz + gw - 0.002 * b), (rr - g * 0.9, gz + gw - 0.002 * b), (rr - g * 0.9, gz + 0.002 * b)], 72));
        }
        ids.rings = add(rings);

        // Connecting rod (local: small end at the origin, big end at −l on z, pin axis along y).
        let (l, rp) = (d.l, d.rp);
        let pin_r = 0.11 * b;
        let small_out = pin_r + 0.07 * b;
        let big_out = rp + 0.08 * b;
        let w_small = 0.26 * b;
        let w_big = 0.30 * b;
        let eye = |r_in: f32, r_out: f32, w: f32, z: f32| -> Mesh {
            Mesh::annulus(r_in / r_out, 40).transformed(
                Mat4::from_translation(Vec3::new(0.0, -w / 2.0, z)) * Mat4::from_rotation_x(-FRAC_PI_2) * Mat4::from_scale(Vec3::new(r_out, r_out, w)),
            )
        };
        let mut rod = eye(pin_r, small_out, w_small, 0.0);
        rod.append(&eye(rp, big_out, w_big, -l));
        let beam = [Vec2::new(-0.075 * b, -l + big_out * 0.8), Vec2::new(0.075 * b, -l + big_out * 0.8), Vec2::new(0.05 * b, -small_out * 0.8), Vec2::new(-0.05 * b, -small_out * 0.8)];
        // Outline in the x-z plane, extruded along y.
        let swap = Mat4::from_cols(Vec4::X, Vec4::Z, Vec4::Y, Vec4::W);
        rod.append(&Mesh::extrude(&beam, -0.09 * b, 0.09 * b).transformed(swap));
        ids.rod = add(rod);

        // Crank throw (local: x along the crankshaft, crankpin at +z, distance r).
        let (r, tw, pl, rj, rc) = (d.r, d.tw, d.pl, d.rj, d.rc);
        let mut web_pts = Vec::new();
        for k in 0..32 {
            let a = TAU * k as f32 / 32.0;
            web_pts.push(Vec2::new(0.0, r) + Vec2::from_angle(a) * (rp + 0.07 * b));
            web_pts.push(Vec2::from_angle(a) * (rj + 0.08 * b));
        }
        for k in 0..=16 {
            let a = PI * (1.12 + 0.76 * k as f32 / 16.0);
            web_pts.push(Vec2::from_angle(a) * rc);
        }
        let web = hull(web_pts);
        // Outline in the y-z plane, extruded along x: (a, b, c) -> (c, a, b).
        let cyc = Mat4::from_cols(Vec4::Y, Vec4::Z, Vec4::X, Vec4::W);
        let mut throw = Mesh::default();
        throw.append(&Mesh::extrude(&web, -pl / 2.0 - tw, -pl / 2.0).transformed(cyc));
        throw.append(&Mesh::extrude(&web, pl / 2.0, pl / 2.0 + tw).transformed(cyc));
        let along_x = |r_: f32, x0: f32, x1: f32, z: f32| Mesh::cylinder(40).transformed(segment(Vec3::new(x0, 0.0, z), Vec3::new(x1, 0.0, z), r_));
        throw.append(&along_x(rp, -pl / 2.0, pl / 2.0, r));
        let half = 0.5 * d.pitch.max(pl + 2.0 * tw + 0.1 * b);
        throw.append(&along_x(rj, pl / 2.0 + tw, half, 0.0));
        throw.append(&along_x(rj, -half, -pl / 2.0 - tw, 0.0));
        ids.throw = add(throw);

        // Flywheel: cast-iron disc with a hub (local axis +z) and six bolt heads to show rotation.
        let rf = r + 0.9 * b;
        let mut fly = Mesh::lathe(&[(0.0, 0.0), (rf, 0.0), (rf, 0.22 * b), (rf * 0.72, 0.22 * b), (rf * 0.66, 0.12 * b), (rj * 1.3, 0.12 * b), (rj * 1.3, 0.3 * b), (0.0, 0.3 * b)], 96);
        for k in 0..6 {
            let a = TAU * k as f32 / 6.0;
            let c = Vec2::from_angle(a) * rj * 1.7;
            fly.append(&Mesh::cylinder(16).transformed(Mat4::from_translation(Vec3::new(c.x, c.y, 0.3 * b)) * Mat4::from_scale(Vec3::new(0.06 * b, 0.06 * b, 0.05 * b))));
        }
        fly.append(&Mesh::cuboid().transformed(Mat4::from_translation(Vec3::new(rf * 0.86, 0.0, 0.22 * b)) * Mat4::from_scale(Vec3::new(rf * 0.2, 0.05 * b, 0.02 * b))));
        ids.flywheel = add(fly);

        // Valves: head with seat face and tulip, stem, retainer (local: face at z = 0, stem along +z).
        let mut stem = Vec::new();
        let mut spring_len = Vec::new();
        for v in &geometry.valves {
            let dh = (v.head_diameter as f32).max(0.004);
            let ds = (v.stem_diameter as f32).clamp(0.002, 0.5 * dh);
            let (x, y) = (v.x as f32, v.y as f32);
            let ax = d.roof_axis(geometry.roof, x, y);
            let seat_z = d.deck + d.roof_at(geometry.roof, x, y);
            let len = ((d.head_top - 0.05 * b - seat_z) / ax.z.max(0.3)).max(1.5 * dh);
            let (rh, rs) = (dh / 2.0, ds / 2.0);
            let mut prof = vec![(0.0, 0.0), (rh, 0.0), (rh, 0.05 * dh), (rh - 0.06 * dh, 0.11 * dh)];
            for k in 1..=6 {
                // Tulip fillet from the seat to the stem.
                let f = k as f32 / 6.0;
                let a = f * FRAC_PI_2;
                let rad = 0.3 * dh;
                prof.push((rs + rad * (1.0 - a.sin()) + (rh - 0.06 * dh - rs - rad).max(0.0) * (1.0 - f), 0.11 * dh + rad * (1.0 - a.cos())));
            }
            prof.extend_from_slice(&[(rs, len), (0.0, len)]);
            let mut m = Mesh::lathe(&prof, 48);
            let ret = len - 0.08 * dh;
            m.append(&Mesh::lathe(&[(rs, ret - 0.05 * dh), (0.36 * dh, ret - 0.02 * dh), (0.36 * dh, ret), (rs, ret)], 32));
            ids.valves.push(add(m));
            stem.push(len);
            spring_len.push((0.9 * dh).min(0.45 * len));
        }
        ids.spring = add(Mesh::helix(1.0, 0.13, 6.0, 24, 10));

        // Spark plug, M14×1.25 proportions (ISO 28741 thread; 20.8 mm hex) [S] (local: tip at the
        // origin, axis +z).
        ids.plug_metal = add({
            let mut m = Mesh::lathe(&[(0.0, -0.0015), (0.0009, -0.0015), (0.0009, 0.0), (0.007, 0.0), (0.007, 0.019), (0.0104, 0.019), (0.0104, 0.031), (0.0075, 0.031), (0.0, 0.031)], 6);
            m.append(&Mesh::lathe(&[(0.0, 0.066), (0.0035, 0.066), (0.0035, 0.074), (0.0, 0.074)], 16));
            m
        });
        ids.plug_ceramic = add(Mesh::lathe_smooth(&[(0.0, 0.031), (0.0062, 0.031), (0.0062, 0.040), (0.0050, 0.045), (0.0050, 0.066), (0.0, 0.066)], 32));

        // Bore liner (inner surface) and chamber ceiling (local: bore axis, deck at z = 0).
        ids.bore = add(Mesh::tube_inward(72).transformed(Mat4::from_translation(Vec3::new(0.0, 0.0, d.bore_bottom - d.deck)) * Mat4::from_scale(Vec3::new(0.5 * b, 0.5 * b, d.deck - d.bore_bottom))));
        ids.ceiling = add(ceiling(&d, geometry.roof));

        // Housings, one block and one head per bank (local: bank frame).
        let rb = 0.5 * b;
        for (bank, _) in d.tilt.iter().enumerate() {
            let axial: Vec<f32> = geometry.cylinders.iter().filter(|c| c.bank == bank).map(|c| c.axial as f32).collect();
            let (amin, amax) = axial.iter().fold((f32::MAX, f32::MIN), |(a, z), &x| (a.min(x), z.max(x)));
            let (amin, amax) = if amin > amax { (0.0, 0.0) } else { (amin, amax) };
            let m = (0.5 * d.pitch).max(rb + 0.14 * b);
            // Bank local y' = −axial.
            let (y0, y1) = (-amax - m, -amin + m);
            let (x0, x1) = (d.e - d.width / 2.0, d.e + d.width / 2.0);
            let sides = |z0: f32, z1: f32| -> Mesh {
                let mut s = Mesh::default();
                let corners = [Vec2::new(x0, y0), Vec2::new(x1, y0), Vec2::new(x1, y1), Vec2::new(x0, y1)];
                for i in 0..4 {
                    let (a, c) = (corners[i], corners[(i + 1) % 4]);
                    let e = c - a;
                    let n = Vec3::new(e.y, -e.x, 0.0);
                    let v = [a.extend(z0), c.extend(z0), c.extend(z1), a.extend(z1)].map(|p| s.vertex(p, n));
                    s.quad(v[0], v[1], v[2], v[3]);
                }
                s
            };
            let mut block = sides(d.bore_bottom, d.deck);
            // Bottom plate with the bores open; built with the axial coordinate on the plate's x.
            let holes: Vec<(Vec2, f32)> = axial.iter().map(|&a| (Vec2::new(-a, d.e), rb)).collect();
            let plate = Mesh::plate_with_holes(Vec2::new(y0, x0), Vec2::new(y1, x1), &holes, d.bore_bottom, false, 64);
            block.append(&plate.transformed(Mat4::from_cols(Vec4::Y, Vec4::X, Vec4::Z, Vec4::W)));
            ids.block.push(add(block));
            let mut head = sides(d.deck, d.head_top);
            let v = [Vec2::new(x0, y0), Vec2::new(x1, y0), Vec2::new(x1, y1), Vec2::new(x0, y1)].map(|p| head.vertex(p.extend(d.head_top), Vec3::Z));
            head.quad(v[0], v[1], v[2], v[3]);
            ids.head.push(add(head));
        }

        // Sump: hollow closed box below the crank.
        let ax_all: Vec<f32> = geometry.cylinders.iter().map(|c| c.axial as f32).collect();
        let (amin, amax) = ax_all.iter().fold((f32::MAX, f32::MIN), |(a, z), &x| (a.min(x), z.max(x)));
        let (amin, amax) = if amin > amax { (0.0, 0.0) } else { (amin, amax) };
        let half = 0.5 * d.pitch.max(pl + 2.0 * tw + 0.1 * b);
        let crank_x = [amin - half, amax + half];
        let sy = (d.width / 2.0).max(rc + 0.2 * b);
        let ztop = -(rc + 0.12 * b);
        let (lo, hi) = (Vec3::new(crank_x[0] - 0.05 * b, -sy, ztop - 0.7 * b), Vec3::new(crank_x[1] + 0.05 * b, sy, ztop));
        let t = 0.05 * b;
        let mut sump = Mesh::block(lo, hi);
        sump.append(&Mesh::block(lo + Vec3::splat(t), hi - Vec3::splat(t)).flipped());
        ids.sump = add(sump);

        let mut scene = EngineScene {
            meshes,
            geometry: geometry.clone(),
            dims: d,
            layout: Layout::default(),
            ids,
            ducts: Vec::new(),
            crank_x,
            stem,
            spring_len,
        };

        // Ducts: ports leave the head side at mid-height of the head, outwards.
        let layout = {
            let s = &scene;
            let port = |c: usize, exhaust: bool| -> PortSite {
                let (frame, side) = s.cylinder_frame(c);
                let d = &s.dims;
                let w = 0.5 * d.width;
                let lat = if exhaust { side } else { -side };
                let v: Vec<_> = s.geometry.valves.iter().filter(|v| v.exhaust == exhaust).collect();
                let n = v.len().max(1) as f32;
                let (x, y) = (v.iter().map(|v| v.x as f32).sum::<f32>() / n, v.iter().map(|v| v.y as f32).sum::<f32>() / n);
                // Piston-ported engines breathe through the barrel, not through the head.
                let (seat, axis, z) = if v.is_empty() {
                    let z = d.deck - 0.45 * d.r * 2.0;
                    (Vec3::new(d.e + lat * 0.5 * d.b, 0.0, z), Vec3::new(lat, 0.0, 0.0), z)
                } else {
                    let ax = d.roof_axis(s.geometry.roof, x, y);
                    (Vec3::new(d.e + side * x, y, d.deck + d.roof_at(s.geometry.roof, x, y)), Vec3::new(side * ax.x, ax.y, ax.z), d.deck + d.roof_h + 0.22 * d.b)
                };
                let out = Vec3::new(lat, 0.0, 0.0);
                PortSite {
                    seat: (frame.transform_point3(seat), frame.transform_vector3(axis).normalize()),
                    flange: (frame.transform_point3(Vec3::new(d.e + lat * w, y, z)), frame.transform_vector3(out)),
                }
            };
            let mut obstacles = Vec::new();
            for (bank, &tau) in s.dims.tilt.iter().enumerate() {
                let inv = bank_frame(tau, 0.0).inverse();
                for m in [s.ids.block[bank], s.ids.head[bank]] {
                    let (lo, hi) = s.meshes[m as usize].bounds();
                    obstacles.push(Obstacle { inv, lo, hi });
                }
            }
            // Crankcase and sump, flywheel, front pulley.
            let (lo, hi) = s.meshes[s.ids.sump as usize].bounds();
            obstacles.push(Obstacle { inv: Mat4::IDENTITY, lo, hi: hi.with_z(s.dims.bore_bottom.max(hi.z)) });
            let rf = s.dims.r + 0.9 * s.dims.b;
            obstacles.push(Obstacle { inv: Mat4::IDENTITY, lo: Vec3::new(s.crank_x[0] - 0.35 * s.dims.b, -rf, -rf), hi: Vec3::new(s.crank_x[0], rf, rf) });
            let site = Site { port: &port, obstacles, bounds: s.core_bounds() };
            route::layout(&s.geometry, &site)
        };
        // Parts of the same surface share a mesh, so that hundreds of screws cost one draw.
        let mut merged: Vec<(DuctPart, Mesh)> = Vec::new();
        for p in parts::build(&scene.geometry, &layout, detail) {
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
        scene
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
        for (bank, &tau) in self.dims.tilt.iter().enumerate() {
            grow(&self.meshes[self.ids.block[bank] as usize], bank_frame(tau, 0.0));
            grow(&self.meshes[self.ids.head[bank] as usize], bank_frame(tau, 0.0));
        }
        grow(&self.meshes[self.ids.sump as usize], Mat4::IDENTITY);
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

    /// Wall temperature by name in the snapshot (first match).
    fn wall(snap: &EngineSnapshot, name: &str) -> Option<f64> {
        snap.walls.iter().find(|(n, _)| *n == name).map(|(_, t)| *t)
    }

    /// Poses every object for `snap`.
    pub fn frame(&self, snap: &EngineSnapshot, opt: &SceneOptions, pal: &dyn Palette) -> Frame {
        use materials::*;
        let d = &self.dims;
        let ids = &self.ids;
        let b = d.b;
        let mut out: Vec<Instance> = Vec::new();
        let mut push = |mesh: MeshId, transform: Mat4, material: Material| out.push(Instance { mesh, transform, material, clip: None, cells: None });

        // Wall temperatures (the snapshot carries the cylinder shown in detail; the others are
        // drawn with the same values [S]).
        let wall_mat = |base: Material, t: Option<f64>, emissivity: f64| -> Material {
            let mut m = base;
            if let Some(t) = t.filter(|t| t.is_finite()) {
                if opt.wall_colors {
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
            Section::Closed => 0,
            Section::Longitudinal | Section::Transverse => flags::CUT,
            Section::XRay => flags::GHOST,
        };
        let ghost = |mut m: Material| {
            m.flags |= housing_flags;
            if housing_flags & flags::GHOST != 0 {
                m.alpha = 0.16;
            }
            m
        };

        // Housings.
        let housings = opt.visible.housings;
        for (bank, &tau) in d.tilt.iter().enumerate().filter(|_| housings) {
            let f = bank_frame(tau, 0.0);
            push(ids.block[bank], f, ghost(wall_mat(CAST_ALUMINIUM, Self::wall(snap, "block"), WallMaterial::AluminiumAlloy.emissivity())));
            push(ids.head[bank], f, ghost(wall_mat(CAST_ALUMINIUM, Self::wall(snap, "head_bulk"), WallMaterial::AluminiumAlloy.emissivity())));
        }
        if housings {
            push(ids.sump, Mat4::IDENTITY, ghost(BLACK));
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
            push(ids.throw, Mat4::from_translation(Vec3::new(cyl.axial as f32, 0.0, 0.0)) * Mat4::from_rotation_x(psi), STEEL);

            // Exact slider-crank in the cylinder frame (the simulation's kinematics, §4.1).
            let crankpin = Vec3::new(d.r * phi.sin(), 0.0, d.r * phi.cos());
            let lat = crankpin.x - d.e;
            let pin = Vec3::new(d.e, 0.0, crankpin.z + (d.l * d.l - lat * lat).max(0.0).sqrt());
            let v = crankpin - pin;
            let beta = (-v.x).atan2(-v.z);
            push(ids.rod, frame * Mat4::from_translation(pin) * Mat4::from_rotation_y(beta), STEEL);
            let piston_t = Self::wall(snap, "piston");
            push(ids.piston, frame * Mat4::from_translation(pin), wall_mat(ALUMINIUM, piston_t, WallMaterial::AluminiumAlloy.emissivity()));
            push(ids.rings, frame * Mat4::from_translation(pin), Material::metal([0.4, 0.4, 0.42], 0.35));
            push(ids.cylinder_lo, frame * segment(pin - Vec3::new(0.0, 0.22 * b, 0.0), pin + Vec3::new(0.0, 0.22 * b, 0.0), 0.11 * b), POLISHED_STEEL);

            // Liner and chamber ceiling.
            let bore_axis = frame * Mat4::from_translation(Vec3::new(d.e, 0.0, d.deck));
            if housings {
                push(ids.bore, bore_axis, ghost(wall_mat(Material::metal([0.45, 0.45, 0.46], 0.35), liner_t, WallMaterial::CastIron.emissivity())));
            }
            let mirror = Mat4::from_scale(Vec3::new(side, 1.0, 1.0));
            if housings {
                push(ids.ceiling, bore_axis * mirror, ghost(wall_mat(CAST_ALUMINIUM, Self::wall(snap, "head_face"), WallMaterial::AluminiumAlloy.emissivity())));
            }

            // Valves, springs.
            for (i, vg) in self.geometry.valves.iter().enumerate() {
                let (x, y) = (side * vg.x as f32, vg.y as f32);
                let ax_h = d.roof_axis(self.geometry.roof, vg.x as f32, y);
                let ax = Vec3::new(side * ax_h.x, ax_h.y, ax_h.z);
                let seat = Vec3::new(d.e + x, y, d.deck + d.roof_at(self.geometry.roof, vg.x as f32, y));
                let lift = s.and_then(|s| s.valve_lifts.get(i)).map(|&h| h as f32).filter(|h| h.is_finite()).unwrap_or(0.0).max(0.0);
                let base = frame * Mat4::from_translation(seat) * z_to(ax);
                let t = valve_t.get(i).copied();
                push(ids.valves[i], base * Mat4::from_translation(Vec3::new(0.0, 0.0, -lift)), wall_mat(STEEL, t, WallMaterial::CarbonSteel.emissivity()));
                let dh = vg.head_diameter as f32;
                let (len, l0) = (self.stem[i], self.spring_len[i]);
                let z_base = len - 0.08 * dh - l0;
                let rcoil = 0.36 * dh;
                push(ids.spring, base * Mat4::from_translation(Vec3::new(0.0, 0.0, z_base)) * Mat4::from_scale(Vec3::new(rcoil, rcoil, (l0 - lift).max(0.2 * l0))), Material::metal([0.25, 0.25, 0.27], 0.4));
            }
            // Plugs.
            for p in &self.geometry.plugs {
                let (x, y) = (side * p[0] as f32, p[1] as f32);
                let ax_h = d.roof_axis(self.geometry.roof, p[0] as f32, y);
                let ax = Vec3::new(side * ax_h.x, ax_h.y, ax_h.z);
                let tip = Vec3::new(d.e + x, y, d.deck + d.roof_at(self.geometry.roof, p[0] as f32, y));
                let t = frame * Mat4::from_translation(tip) * z_to(ax);
                push(ids.plug_metal, t, STEEL);
                push(ids.plug_ceramic, t, CERAMIC);
            }
        }

        let ax0 = self.crank_x[0];
        push(ids.flywheel, Mat4::from_translation(Vec3::new(ax0, 0.0, 0.0)) * Mat4::from_rotation_x(psi0) * Mat4::from_rotation_y(-FRAC_PI_2), CAST_IRON);
        push(ids.cylinder, Mat4::from_translation(Vec3::new(self.crank_x[1], 0.0, 0.0)) * Mat4::from_rotation_x(psi0) * segment(Vec3::ZERO, Vec3::new(0.25 * b, 0.0, 0.0), 0.45 * b), BLACK);

        // Ducts. A cut across the engine opens them too; a cut along it would remove the whole side
        // that carries them, so they stay whole there.
        let mut cells: Vec<CellSurface> = Vec::new();
        let cut = if opt.section == Section::Transverse { flags::CUT } else { 0 };
        let wall_at = |pi: usize, f: f32| -> Option<f64> {
            let w = snap.pipe_walls.get(pi).filter(|w| !w.is_empty())?;
            Some(w[((f * w.len() as f32) as usize).min(w.len() - 1)])
        };
        // Data colours of the gas show where the ducts are open; from outside they are metal.
        let gas_inside = opt.gas && matches!(opt.section, Section::Transverse | Section::XRay);
        let shown = |g: Group| match g {
            Group::Ducts => opt.visible.ducts,
            Group::Turbo => opt.visible.turbo,
            Group::Details => opt.visible.details && opt.visible.ducts,
        };
        for p in self.ducts.iter().filter(|p| shown(p.group) && (!p.in_head || opt.visible.housings)) {
            let base = finish_material(p.finish);
            let wall = |t: Option<f64>, emissivity: f64| {
                let mut m = base;
                if let Some(t) = t && matches!(p.finish, Finish::Wall(WallMaterial::StainlessSteel | WallMaterial::CarbonSteel) | Finish::Weld) {
                    m.base = temper_colour(base.base, t);
                }
                wall_mat(m, t, emissivity)
            };
            let mut mat;
            let mut range = None;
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
                        cells.push(CellSurface { base: [c.base[0], c.base[1], c.base[2], 1.0], emission: [c.emission[0], c.emission[1], c.emission[2], 0.0] });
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
            if p.in_head {
                // The port is a surface of the head solid.
                mat = ghost(mat);
            } else {
                mat.flags |= cut;
            }
            out.push(Instance { mesh: p.mesh, transform: Mat4::IDENTITY, material: mat, clip: None, cells: range });
        }
        for el in &self.layout.elements {
            if el.kind == ElementKind::Throttle && opt.visible.ducts {
                // Butterfly on its spindle.
                let rr = el.half.x;
                let a = (snap.throttle.clamp(0.0, 1.0) as f32) * FRAC_PI_2;
                let plate = Mat4::from_rotation_x(a) * Mat4::from_translation(Vec3::new(0.0, 0.0, -0.001)) * Mat4::from_scale(Vec3::new(0.985 * rr, 0.985 * rr, 0.002));
                for (mesh, t, m) in [(ids.cylinder, plate, POLISHED_STEEL), (ids.cylinder_lo, segment(Vec3::new(-rr - 0.012, 0.0, 0.0), Vec3::new(rr + 0.017, 0.0, 0.0), 0.0042), STEEL)] {
                    out.push(Instance { mesh, transform: el.frame * t, material: m, clip: None, cells: None });
                }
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
            for (mesh, m) in [(compressor, ALUMINIUM), (turbine, wall_mat(STEEL, hot, WallMaterial::StainlessSteel.emissivity()))] {
                out.push(Instance { mesh, transform: spin, material: m, clip: None, cells: None });
            }
        }

        // Gas in the cylinders and flame fronts (translucent, raster only).
        let mut transparent: Vec<Instance> = Vec::new();
        for (c, s) in snap.cylinders.iter().enumerate() {
            if c >= self.geometry.cylinders.len() {
                break;
            }
            let (frame, side) = self.cylinder_frame(c);
            // Crown = pin height at TDC − distance from TDC + pin-to-crown height.
            let crown = ((d.r + d.l).powi(2) - d.e * d.e).max(0.0).sqrt() - (s.piston_from_tdc as f32).max(0.0) + d.pin_to_crown;
            let crown = if crown.is_finite() { crown } else { d.deck - 0.01 };
            if opt.gas {
                let t = if s.burning { s.t_burned * s.burned_fraction + s.t_unburned * (1.0 - s.burned_fraction) } else { s.t_unburned };
                let mut m = Material::dielectric(pal.gas(s.p, t, s.burned_fraction, 0.0), 0.8);
                m.alpha = 0.45;
                let h = (d.deck - crown).max(1e-5);
                transparent.push(Instance {
                    mesh: ids.cylinder,
                    transform: frame * Mat4::from_translation(Vec3::new(d.e, 0.0, crown + 1e-4)) * Mat4::from_scale(Vec3::new(0.5 * b * 0.99, 0.5 * b * 0.99, h - 2e-4)),
                    material: m,
                    clip: None,
                    cells: None,
                });
            }
            let rf = s.flame_radius as f32;
            if opt.flame && s.burning && rf.is_finite() && rf > 0.0 {
                for p in &self.geometry.plugs {
                    let (x, y) = (side * p[0] as f32, p[1] as f32);
                    let tip = Vec3::new(d.e + x, y, d.deck + d.roof_at(self.geometry.roof, p[0] as f32, y));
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
                    });
                }
            }
        }
        out.extend(transparent);

        let plane = match opt.section {
            Section::Longitudinal => {
                let n = Vec3::new(0.0, if opt.camera.y >= 0.0 { 1.0 } else { -1.0 }, 0.0);
                Some(n.extend(0.0))
            }
            Section::Transverse => {
                let a = self.geometry.cylinders.get(snap.focus).map(|c| c.axial as f32).unwrap_or(0.0);
                let s = if opt.camera.x >= a { 1.0 } else { -1.0 };
                Some(Vec4::new(s, 0.0, 0.0, -s * a))
            }
            _ => None,
        };
        Frame { instances: out, cells, plane }
    }
}

/// Frame of a bank tilted by `tau` about x (columns: lateral ê, −x, bore axis d; origin at
/// `axial` on the crank axis).
pub fn bank_frame(tau: f32, axial: f32) -> Mat4 {
    let e = Vec3::new(0.0, tau.cos(), tau.sin());
    let d = Vec3::new(0.0, -tau.sin(), tau.cos());
    Mat4::from_cols(e.extend(0.0), Vec4::new(-1.0, 0.0, 0.0, 0.0), d.extend(0.0), Vec4::new(axial, 0.0, 0.0, 1.0))
}

/// Chamber ceiling facing the cylinder (local: bore axis z, deck at z = 0).
fn ceiling(d: &Dims, roof: RoofGeom) -> Mesh {
    let rb = 0.5 * d.b;
    match roof {
        RoofGeom::Flat => Mesh::lathe(&[(0.0, 0.0), (rb, 0.0)], 72).flipped(),
        RoofGeom::Hemispherical => {
            let prof: Vec<(f32, f32)> = (0..=24).map(|i| {
                let a = FRAC_PI_2 * i as f32 / 24.0;
                (rb * a.cos(), rb * a.sin())
            }).collect();
            // Outer sphere profile goes up from the rim: normals point away from the centre; the
            // ceiling must face the chamber.
            Mesh::lathe_smooth(&prof, 72).flipped()
        }
        RoofGeom::PentRoof(_) => {
            let mut m = Mesh::default();
            let n = 36;
            for side in [-1.0f32, 1.0] {
                // Half disc on this side, lifted to the roof plane, facing down into the chamber.
                let mut pts = vec![Vec2::new(0.0, -rb), Vec2::new(0.0, rb)];
                for k in 0..=n {
                    let a = FRAC_PI_2 - PI * k as f32 / n as f32;
                    pts.push(Vec2::new(side * rb * a.cos(), rb * a.sin()));
                }
                if side < 0.0 {
                    pts.reverse();
                }
                let poly: Vec<Vec3> = pts.iter().map(|p| Vec3::new(p.x, p.y, d.roof_at(roof, p.x, p.y))).collect();
                let nrm = -d.roof_axis(roof, side * rb * 0.5, 0.0);
                let v: Vec<u32> = poly.iter().map(|&p| m.vertex(p, nrm)).collect();
                for i in 1..v.len() - 1 {
                    let (a, b, c) = (poly[0], poly[i], poly[i + 1]);
                    if (b - a).cross(c - a).dot(nrm) >= 0.0 { m.tri(v[0], v[i], v[i + 1]) } else { m.tri(v[0], v[i + 1], v[i]) }
                }
            }
            // Wall between the deck circle and the roof edge, facing the axis.
            let k = 96;
            for i in 0..k {
                let (a0, a1) = (TAU * i as f32 / k as f32, TAU * (i + 1) as f32 / k as f32);
                let (p0, p1) = (Vec2::from_angle(a0) * rb, Vec2::from_angle(a1) * rb);
                let (h0, h1) = (d.roof_at(roof, p0.x, p0.y), d.roof_at(roof, p1.x, p1.y));
                if h0 + h1 < 1e-7 {
                    continue;
                }
                let n0 = -p0.extend(0.0).normalize();
                let n1 = -p1.extend(0.0).normalize();
                let v = [m.vertex(p0.extend(0.0), n0), m.vertex(p1.extend(0.0), n1), m.vertex(p1.extend(h1), n1), m.vertex(p0.extend(h0), n0)];
                // Seen from the axis the angle increases to the left: reverse the outward order.
                m.quad(v[0], v[3], v[2], v[1]);
            }
            m
        }
    }
}

/// Clean surface of a finish. Metals: measured F0 (see [`materials`]); the rest is typical **[S]**.
fn finish_material(f: Finish) -> Material {
    use materials::*;
    match f {
        Finish::Wall(WallMaterial::CastIron) | Finish::CastIron => Material::metal([0.34, 0.32, 0.31], 0.58),
        Finish::Wall(WallMaterial::AluminiumAlloy) => Material::metal([0.913, 0.922, 0.924], 0.34),
        Finish::Wall(WallMaterial::CarbonSteel) => Material::metal([0.50, 0.50, 0.51], 0.36),
        Finish::Wall(WallMaterial::StainlessSteel) => Material::metal([0.60, 0.58, 0.55], 0.24),
        Finish::Plastic => Material::dielectric([0.022, 0.022, 0.024], 0.42),
        Finish::Rubber => Material::dielectric([0.012, 0.020, 0.055], 0.38),
        Finish::CastAluminium => CAST_ALUMINIUM,
        Finish::Machined => ALUMINIUM,
        Finish::Bolt => Material::metal([0.66, 0.66, 0.64], 0.26),
        Finish::Weld => Material::metal([0.46, 0.45, 0.44], 0.32),
        Finish::Paper => Material::dielectric([0.42, 0.10, 0.06], 0.85),
    }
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
            bore: 0.08,
            dome_height: 0.0,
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
        for roof in [RoofGeom::Flat, RoofGeom::PentRoof(0.35), RoofGeom::Hemispherical] {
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

    #[test]
    fn piston_dome_follows_the_roof_without_crossing_it() {
        for roof in [RoofGeom::PentRoof(0.35), RoofGeom::Hemispherical] {
            for frac in [0.5f64, 1.0] {
                let mut g = geometry(roof, 1, 0.0);
                let flat = EngineScene::new(&g);
                let d = flat.dims.clone();
                g.dome_height = frac * d.roof_h as f64;
                let s = EngineScene::new(&g);
                let m = &s.meshes[s.ids.piston as usize];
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
                assert!(m.positions.len() > flat.meshes[flat.ids.piston as usize].positions.len());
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
    fn hot_exhaust_glows_and_cold_parts_do_not() {
        let g = geometry(RoofGeom::PentRoof(0.3), 1, 0.0);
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
