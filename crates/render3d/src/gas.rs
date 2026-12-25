//! Gas state handed to the shaders: what fills every cylinder and duct at an instant.

use crate::blackbody::emission_rgb;
use crate::scene::{CellSurface, Dims};
use glam::{Mat4, Vec3};
use serde::{Deserialize, Serialize};
use sim_core::engine::snapshot::{CylinderSample, EngineGeometry, RoofGeom};

/// Most cylinders drawn with gas (the size of the shader's array).
pub const MAX_CYLINDERS: usize = 32;

/// Appearance of the gases.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct GasOptions {
    /// Fresh charge.
    pub fresh: bool,
    /// Flame and glowing burned gas.
    pub combustion: bool,
    /// Burned gas after the combustion and in the exhaust.
    pub exhaust: bool,
    /// Opacity of the veils (1 normal) **[S]**.
    pub opacity: f32,
    /// Brightness of the flame front (1 normal) **[S]**.
    pub flame: f32,
    /// Wrinkling of the flame front (0 smooth sphere, 1 normal) **[S]**.
    pub wrinkle: f32,
    /// Emissivity of the burned gas per metre (soot) **[S]**.
    pub soot: f32,
    /// Steps of the march through a cylinder.
    pub steps: u32,
    /// The section plane cuts the gas of the cylinders too.
    pub cut: bool,
}

impl Default for GasOptions {
    fn default() -> Self {
        GasOptions { fresh: true, combustion: true, exhaust: true, opacity: 1.0, flame: 1.0, wrinkle: 1.0, soot: 0.004, steps: 28, cut: true }
    }
}

#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, bytemuck::Pod, bytemuck::Zeroable)]
pub(crate) struct CylGas {
    w: [[f32; 4]; 3],
    dims: [f32; 4],
    comp: [f32; 4],
    state: [f32; 4],
    glow_b: [f32; 4],
    glow_u: [f32; 4],
    plugs: [[f32; 4]; 4],
}

/// Gases of a frame (uniform buffer of `gas.wgsl`).
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, bytemuck::Pod, bytemuck::Zeroable)]
pub struct GasFrame {
    pub(crate) a: [f32; 4],
    pub(crate) b: [f32; 4],
    pub(crate) c: [f32; 4],
    pub(crate) d: [f32; 4],
    pub(crate) cyl: [CylGas; MAX_CYLINDERS],
}

impl Default for GasFrame {
    fn default() -> Self {
        bytemuck::Zeroable::zeroed()
    }
}

impl GasFrame {
    /// Number of cylinders with gas.
    pub fn cylinders(&self) -> u32 {
        self.c[1] as u32
    }

    /// Sets the options. `hatch`: darkness and spacing of the section hatching. `natural`: veils and flame colours (otherwise black-body light only);
    /// `phase`: turbulence time, a small multiple of the crank revolutions.
    pub(crate) fn set_options(&mut self, o: &GasOptions, natural: bool, ambient: f32, phase: f32, cut: bool, hatch: [f32; 2]) {
        let f = |b: bool| f32::from(b);
        self.a = [f(o.fresh), f(o.combustion), f(o.exhaust), o.opacity.max(0.0)];
        self.b = [o.flame.max(0.0), o.wrinkle.max(0.0), o.soot.max(0.0), ambient];
        self.c = [o.steps.clamp(4, 128) as f32, self.c[1], f(natural), phase];
        self.d = [f(cut), hatch[0], hatch[1], 0.0];
    }

    /// Adds a cylinder. `frame`: its frame (lateral, −crank axis, bore axis; origin on the
    /// crankshaft), `side`: sign of its head layout, `crown`: crown height in that frame.
    pub(crate) fn push(&mut self, g: &EngineGeometry, d: &Dims, s: &CylinderSample, frame: Mat4, side: f32, crown: f32) {
        let k = self.c[1] as usize;
        if k >= MAX_CYLINDERS {
            return;
        }
        let local = frame * Mat4::from_translation(Vec3::new(d.e, 0.0, d.deck)) * Mat4::from_scale(Vec3::new(side, 1.0, 1.0));
        let m = local.inverse().to_cols_array_2d();
        let row = |i: usize| [m[0][i], m[1][i], m[2][i], m[3][i]];
        let kind = match g.roof {
            RoofGeom::Flat => 0.0,
            RoofGeom::PentRoof(..) => 1.0,
            RoofGeom::Hemispherical => 2.0,
        };
        let glow = |t: f64| if t.is_finite() { let e = emission_rgb(t, 1.0); [e[0], e[1], e[2], t as f32] } else { [0.0; 4] };
        let mut plugs = [[0.0; 4]; 4];
        for (q, p) in plugs.iter_mut().zip(&g.plugs) {
            let (x, y) = (p[0] as f32, p[1] as f32);
            *q = [x, y, d.roof_at(g.roof, x, y) - 0.002, 0.0];
        }
        // Place of the ridge of a pent roof, in the free number of the first plug.
        plugs[0][3] = g.roof.pent(0.5 * d.b as f64 * 0.998).map_or(0.0, |p| p.ridge() as f32);
        let fin = |x: f64| if x.is_finite() { x as f32 } else { 0.0 };
        self.cyl[k] = CylGas {
            w: [row(0), row(1), row(2)],
            dims: [0.5 * d.b * 0.998, crown - d.deck, d.roof_h, kind],
            comp: [(fin(s.density) / 1.2).clamp(0.0, 60.0), fin(s.y_fuel), fin(s.y_burned).clamp(0.0, 1.0), fin(s.flame_radius)],
            state: [f32::from(s.burning), fin(s.burned_fraction), f32::from(g.diesel), g.plugs.len().min(4) as f32],
            glow_b: glow(if s.burning { s.t_burned } else { s.t_unburned }),
            glow_u: glow(s.t_unburned),
            plugs,
        };
        self.c[1] = (k + 1) as f32;
    }
}

/// Veil of the gas of a duct cell: tint and extinction per metre, and black-body radiance.
pub(crate) fn cell_veil(c: &mut CellSurface, p: f64, t: f64, y_burned: f64, y_fuel: f64, o: &GasOptions) {
    let rho = if t > 1.0 { (p / (287.0 * t) / 1.2) as f32 } else { 0.0 };
    let (yb, yf) = (y_burned.clamp(0.0, 1.0) as f32, y_fuel.max(0.0) as f32);
    let fresh = if o.fresh { rho * (1.0 - yb) * (0.30 + 14.0 * yf) } else { 0.0 };
    // Exhaust: seen by its vapour and particles, not by its (low) density.
    let burnt = if o.exhaust { yb * (1.2 + 0.6 * rho) } else { 0.0 };
    let s = fresh + burnt;
    let mix = |a: f32, b: f32| if s > 0.0 { (a * fresh + b * burnt) / s } else { 0.0 };
    c.gas = [mix(0.42, 0.60), mix(0.66, 0.52), mix(1.0, 0.45), 2.2 * s];
    if o.exhaust && yb > 0.0 && t.is_finite() {
        let e = emission_rgb(t, 1.0);
        c.glow = [e[0] * yb, e[1] * yb, e[2] * yb, 0.0];
    }
}
