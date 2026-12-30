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
    /// Flame and glowing burned gas.
    pub combustion: bool,
    /// Glow of the burned gas in the exhaust ducts.
    pub exhaust: bool,
    /// Brightness of the flame front (1 normal) **[S]**.
    pub flame: f32,
    /// Wrinkling of the flame front (0 smooth sphere, 1 normal) **[S]**.
    pub wrinkle: f32,
    /// Emissivity of the burned gas per metre (soot) **[S]**.
    pub soot: f32,
    /// Steps of the march through a cylinder.
    pub steps: u32,
}

impl Default for GasOptions {
    fn default() -> Self {
        GasOptions { combustion: true, exhaust: true, flame: 1.0, wrinkle: 1.0, soot: 0.004, steps: 28 }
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
    spark: [f32; 4],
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

    /// Sets the options. `cut`: the section plane cuts the gas. `drawn`: darkness and spacing of the section hatching, strength of the surface finishes (0 smooth). `real`: flame and
    /// black-body light (otherwise the gas emits nothing: data colours are drawn instead);
    /// `phase`: turbulence time, a small multiple of the crank revolutions.
    pub(crate) fn set_options(&mut self, o: &GasOptions, real: bool, ambient: f32, phase: f32, cut: bool, drawn: [f32; 3]) {
        let f = |b: bool| f32::from(b);
        self.a = [0.0, f(o.combustion), self.a[2], 0.0];
        self.b = [o.flame.max(0.0), o.wrinkle.max(0.0), if real { o.soot.max(0.0) } else { 0.0 }, ambient];
        self.c = [o.steps.clamp(4, 128) as f32, self.c[1], f(real), phase];
        self.d = [f(cut), drawn[0], drawn[1], drawn[2]];
    }

    /// Adds a cylinder. `frame`: its frame (lateral, −crank axis, bore axis; origin on the
    /// crankshaft), `gaps`: spark gaps of a head of side +1 from the centre of its deck, `side`: sign of its head layout, `crown`: crown height in that frame,
    /// `hidden`: the piston is not drawn, on the removed side of a section.
    #[expect(clippy::too_many_arguments, reason = "the pose of one cylinder")]
    pub(crate) fn push(&mut self, g: &EngineGeometry, d: &Dims, gaps: &[Vec3], s: &CylinderSample, frame: Mat4, side: f32, crown: f32, hidden: bool) {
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
        for (q, p) in plugs.iter_mut().zip(gaps) {
            *q = [p.x, p.y, p.z, 0.0];
        }
        // Place of the ridge of a pent roof, in the free number of the first plug.
        plugs[0][3] = g.roof.pent(0.5 * d.b as f64 * 0.998).map_or(0.0, |p| p.ridge() as f32);
        if let Some((r, depth)) = g.bowl {
            (plugs[1][3], plugs[2][3]) = (r as f32, depth as f32);
        }
        plugs[3][3] = f32::from(hidden);
        let fin = |x: f64| if x.is_finite() { x as f32 } else { 0.0 };
        self.cyl[k] = CylGas {
            w: [row(0), row(1), row(2)],
            dims: [0.5 * d.b * 0.998, crown - d.deck, d.roof_h, kind],
            comp: [(fin(s.density) / 1.2).clamp(0.0, 60.0), fin(s.y_fuel), fin(s.y_burned).clamp(0.0, 1.0), fin(s.flame_radius)],
            state: [f32::from(s.burning), fin(s.burned_fraction), f32::from(g.diesel), g.plugs.len().min(4) as f32],
            glow_b: glow(if s.burning { s.t_burned } else { s.t_unburned }),
            glow_u: glow(s.t_unburned),
            plugs,
            spark: [0.0, 0.0, 0.0, 1.0],
        };
        self.c[1] = (k + 1) as f32;
    }

    /// Lights the plugs of the cylinder added last: brightness, blue of the flame kernel (0 to 1) and radius of the halo.
    pub(crate) fn light_plugs(&mut self, level: f32, blue: f32, halo: f32) {
        if let Some(c) = (self.c[1] as usize).checked_sub(1).and_then(|k| self.cyl.get_mut(k)) {
            // The flame is born in the arc: it takes over as the discharge weakens.
            c.spark = [level, blue, halo, (blue * blue * (3.0 - 2.0 * blue)).max(0.02)];
            self.a[2] = 1.0;
        }
    }
}

/// Black-body radiance of the burned gas of a duct cell.
pub(crate) fn cell_glow(c: &mut CellSurface, t: f64, y_burned: f64, o: &GasOptions) {
    let yb = y_burned.clamp(0.0, 1.0) as f32;
    if o.exhaust && yb > 0.0 && t.is_finite() {
        let e = emission_rgb(t, 1.0);
        c.glow = [e[0] * yb, e[1] * yb, e[2] * yb, 0.0];
    }
}
