//! Fuel system parts shared by the 2D views: the slide carburettor, injectors and the drops they throw.
//!
//! The carburettor has the sizes of the 3D one ([`render3d::carburettor`]), seen from the side.

use eframe::egui::{Color32, Painter, Pos2, Shape, Stroke, Vec2};
use render3d::carburettor::{BARREL, NOZZLE, Venturi, WALL};
use sim_core::engine::snapshot::EngineGeometry;

use super::geom2d::fill_poly;

/// Liquid fuel.
pub const PETROL: Color32 = Color32::from_rgb(235, 178, 40);
const CASTING: Color32 = Color32::from_rgb(120, 124, 136);
const EDGE: Color32 = Color32::from_rgb(172, 176, 190);
const HOLLOW: Color32 = Color32::from_rgb(38, 40, 46);
const BRASS: Color32 = Color32::from_rgb(214, 168, 80);
const CHROME: Color32 = Color32::from_rgb(196, 198, 208);
/// Half length of the drawn body along the air, m.
pub const HALF_LENGTH: f32 = 0.040;
/// Highest and lowest points over and under the axis of the bore, cable included, m.
pub const HEIGHT: (f32, f32) = (0.096, 0.072);

/// The venturi of the carburettor of an engine.
pub fn venturi(geom: &EngineGeometry) -> Option<Venturi> {
    let k = geom.carburettor?;
    let (a, b) = (geom.pipes.get(k.inlet.0)?, geom.pipes.get(k.outlet.0)?);
    let ends = |right: bool, l: f64, r: f64| if right { (r as f32, l as f32) } else { (l as f32, r as f32) };
    let (throat, inlet) = ends(k.inlet.1, a.d_left, a.d_right);
    let (_, outlet) = ends(k.outlet.1, b.d_left, b.d_right);
    let v = Venturi { d: [inlet, throat, outlet], length: [a.length as f32, b.length as f32], jet: k.main_jet as f32 };
    (v.d.iter().chain(&v.length).all(|x| x.is_finite() && *x > 0.001)).then_some(v)
}

/// What the carburettor does now.
#[derive(Debug, Clone, Copy)]
pub struct CarburettorState {
    /// Throttle command, 0..1: height of the slide.
    pub opening: f32,
    /// Fuel that leaves the jets over that of a full cylinder, 1/s.
    pub flow: f32,
    /// Simulated time, s.
    pub time: f64,
    /// Gas colour before and after the throat.
    pub gas: [Color32; 2],
}

/// Draws the carburettor in section along the air, that goes towards +x. `at` maps metres (throat at the origin, y up)
/// to the screen and must scale both axes alike.
pub fn carburettor(painter: &Painter, v: &Venturi, s: &CarburettorState, at: &dyn Fn(f32, f32) -> Pos2) {
    let px = at(1.0, 0.0).x - at(0.0, 0.0).x;
    let edge = Stroke::new(1.0_f32, EDGE);
    let poly = |pts: &[[f32; 2]], fill: Color32, stroke: Stroke| fill_poly(painter, pts.iter().map(|p| at(p[0], p[1])).collect(), fill, stroke);
    let rect = |x0: f32, y0: f32, x1: f32, y1: f32, fill: Color32, stroke: Stroke| poly(&[[x0, y0], [x1, y0], [x1, y1], [x0, y1]], fill, stroke);
    let [ri, rt, ro] = v.d.map(|d| 0.5 * d);
    let (deck, level, jet, top) = (v.deck(), v.level(), v.jet_height(), v.outlet());
    let floor = deck - 0.046;
    let (l, t) = (0.034f32, 0.0025);
    // Radii of the bore at the ends of the drawn body.
    let ra = rt + (ri - rt) * (HALF_LENGTH / v.length[0]).min(1.0);
    let rb = rt + (ro - rt) * (HALF_LENGTH / v.length[1]).min(1.0);
    let (a, b) = (-HALF_LENGTH, HALF_LENGTH);
    let rs = rt + 0.001;

    // Bore and the casting around it.
    poly(&[[a, ra], [0.0, rt], [0.0, -rt], [a, -ra]], s.gas[0], Stroke::NONE);
    poly(&[[0.0, rt], [b, rb], [b, -rb], [0.0, -rt]], s.gas[1], Stroke::NONE);
    for side in [1.0f32, -1.0] {
        for (x0, r0, x1, r1) in [(a, ra, 0.0, rt), (0.0, rt, b, rb)] {
            poly(&[[x0, side * r0], [x1, side * r1], [x1, side * (r1 + WALL)], [x0, side * (r0 + WALL)]], CASTING, edge);
        }
    }
    // Neck down to the bowl, with the well of the main jet and the passage of the needle jet.
    rect(-0.016, deck, 0.016, -rt, CASTING, edge);
    rect(-0.0062, jet - 0.004, 0.0062, deck, CASTING, edge);
    rect(-0.0031, jet - 0.004, 0.0031, -rt, HOLLOW, Stroke::NONE);
    // Barrel of the slide.
    rect(-rs - 0.0035, rt, rs + 0.0035, BARREL, CASTING, edge);
    rect(-rs, rt - 0.0005, rs, BARREL, HOLLOW, Stroke::NONE);

    // Float bowl, its fuel and the floats on either side of the well.
    rect(-l + t, floor + t, l - t, level, PETROL.gamma_multiply(0.75), Stroke::NONE);
    rect(-0.0062, jet - 0.004, 0.0062, level, CASTING, edge);
    for (x0, y0, x1, y1) in [(-l, floor, -l + t, deck), (l - t, floor, l, deck), (-l, floor, l, floor + t), (-l - 0.003, deck - 0.004, -0.016, deck), (0.016, deck - 0.004, l + 0.003, deck)] {
        rect(x0, y0, x1, y1, CASTING, edge);
    }
    for side in [-1.0f32, 1.0] {
        rect(side * 0.011, level - 0.007, side * 0.026, level + 0.005, Color32::from_rgb(30, 30, 34), edge);
    }

    // Fuel in the passage and the needle jet, the jets in brass.
    rect(-NOZZLE, jet, NOZZLE, top, PETROL, Stroke::NONE);
    for side in [-1.0f32, 1.0] {
        rect(side * NOZZLE, jet + 0.004, side * 0.003, top - 0.002, BRASS, Stroke::NONE);
        rect(side * (0.5 * v.jet).max(0.0005), jet - 0.003, side * 0.003, jet + 0.004, BRASS, Stroke::NONE);
    }

    // Slide with its cut-away on the air side, needle, spring and cable.
    let drop = (1.0 - s.opening.clamp(0.0, 1.0)) * (v.d[1] - 0.002);
    let (foot, cup) = (rt + 0.0002 - drop, rs - 0.0002);
    let height = 0.034;
    poly(&[[-cup, foot + 0.004], [cup, foot], [cup, foot + 0.005], [-cup, foot + 0.005]], CHROME, Stroke::NONE);
    for side in [-1.0f32, 1.0] {
        rect(side * cup, foot + 0.004, side * (cup - 0.0025), foot + height, CHROME, Stroke::NONE);
    }
    let tip = top - 0.004 - drop;
    poly(&[[-0.0006, tip], [0.0006, tip], [0.0012, tip + 0.020], [-0.0012, tip + 0.020]], BRASS, Stroke::NONE);
    rect(-0.0012, tip + 0.020, 0.0012, foot + 0.009, BRASS, Stroke::NONE);
    rect(-0.0028, foot + 0.0055, 0.0028, foot + 0.0075, BRASS, Stroke::NONE);
    let (low, high) = (foot + 0.0075, BARREL);
    let spring: Vec<Pos2> = (0..=14).map(|i| at(if i == 0 || i == 14 { 0.0 } else if i % 2 == 0 { 0.0095 } else { -0.0095 }, low + (high - low) * i as f32 / 14.0)).collect();
    painter.add(Shape::line(spring, Stroke::new((0.0014 * px).max(1.0), Color32::from_rgb(150, 154, 165))));
    painter.line_segment([at(0.0, foot + 0.0075), at(0.0, BARREL + 0.030)], Stroke::new((0.0012 * px).max(1.0), CHROME));
    rect(-rs - 0.006, BARREL, rs + 0.006, BARREL + 0.0045, Color32::from_rgb(34, 34, 38), edge);
    rect(-0.0045, BARREL + 0.0045, 0.0045, BARREL + 0.017, Color32::from_rgb(34, 34, 38), edge);

    // Drops torn from the needle jet by the air.
    if s.flow > 1e-3 {
        let n = (s.flow.sqrt() * 9.0).ceil().clamp(3.0, 60.0) as usize;
        let rise = (rt + drop.min(rt)).min(2.0 * rt - drop).max(0.004);
        drops(painter, at(0.0, top), at(b, top + rise * 0.6) - at(0.0, top), 0.25, n, s.time, (0.0009 * px).max(1.0));
    }
}

/// `n` drops of fuel flying from `from` along `way`, in a fan of half width `half` over its length.
pub fn drops(painter: &Painter, from: Pos2, way: Vec2, half: f32, n: usize, time: f64, radius: f32) {
    let side = Vec2::new(-way.y, way.x);
    let clock = (time * 7.0).rem_euclid(1.0) as f32;
    for i in 0..n {
        let f = (i as f32 * 0.618 + clock).fract();
        let w = (i as f32 * 12.9898).sin() * half * f;
        painter.circle_filled(from + way * f + side * w, radius * (0.6 + 0.6 * f), PETROL);
    }
}

/// An injector seen from the side, its nozzle at `tip`, `back` the unit vector from there to its connector.
pub fn injector(painter: &Painter, tip: Pos2, back: Vec2, length: f32) {
    let n = Vec2::new(-back.y, back.x);
    let seg = |s0: f32, s1: f32, w: f32, fill: Color32| {
        let p = |s: f32, w: f32| tip + back * (s * length) + n * (w * length);
        fill_poly(painter, vec![p(s0, -w), p(s0, w), p(s1, w), p(s1, -w)], fill, Stroke::new(1.0_f32, EDGE));
    };
    seg(0.0, 0.18, 0.05, CHROME);
    seg(0.18, 0.72, 0.13, Color32::from_rgb(150, 154, 165));
    seg(0.72, 1.0, 0.10, Color32::from_rgb(34, 34, 38));
}
