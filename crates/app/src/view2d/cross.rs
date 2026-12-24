//! Cross-section of the cylinder through the valves.

use eframe::egui::{self, Align2, Color32, FontId, Pos2, Rect, Sense, Stroke, Vec2};

use sim_core::engine::snapshot::{EngineGeometry, EngineSnapshot, RoofGeom};

use super::colors::{gas_color, lerp_color, wall_color};
use super::geom2d::{circle_points, clip_convex, fill_poly, finite, stroke_name_in, view_size};
use super::{ColorBy, ViewOptions};

fn wall_vals(snap: &EngineSnapshot, name: &str) -> Vec<f64> {
    snap.walls.iter().filter(|(n, _)| *n == name).map(|(_, t)| *t).collect()
}

fn wall1(snap: &EngineSnapshot, name: &str) -> Option<f64> {
    snap.walls.iter().find(|(n, _)| *n == name).map(|(_, t)| *t)
}

pub fn draw(ui: &mut egui::Ui, geom: &EngineGeometry, snap: &EngineSnapshot, opts: &ViewOptions) {
    let b = finite(geom.bore, 0.08).max(0.01);
    let stroke_len = finite(geom.stroke, 0.08).max(0.005);
    let r = stroke_len / 2.0;
    let rod = finite(geom.rod_length, 0.14).max(r * 1.05);
    let dc = finite(geom.deck_clearance, 0.001).max(0.0);
    let pin_to_crown = 0.3 * b;
    let piston_h = 0.55 * b;
    let crown_tdc = r + rod + pin_to_crown;
    let deck = crown_tdc + dc;
    let roof_h = match geom.roof {
        RoofGeom::Flat => 0.0,
        RoofGeom::PentRoof(a) => (b / 2.0) * finite(a, 0.3).clamp(0.0, 1.2).tan(),
        RoofGeom::Hemispherical => b / 2.0,
    };
    let head_top = deck + roof_h + 0.35 * b;
    let y_min = -1.3 * r;
    let half_w = (1.1 * b).max(1.3 * r);
    let (w_world, h_world) = (2.0 * half_w, head_top - y_min);

    let size = view_size(ui, (h_world / w_world) as f32);
    let (resp, painter) = ui.allocate_painter(size, Sense::hover());
    let rect = resp.rect;
    let s = ((rect.width() as f64 / w_world).min(rect.height() as f64 / h_world)).max(1e-6);
    let origin = Pos2::new(rect.center().x, rect.top() + ((head_top) * s) as f32 + ((rect.height() as f64 - h_world * s) / 2.0) as f32);
    let p = |x: f64, y: f64| Pos2::new(origin.x + (x * s) as f32, origin.y - (y * s) as f32);
    let px = |m: f64| (m * s) as f32;

    let roof_y = |x: f64| -> f64 {
        let ax = x.abs().min(b / 2.0);
        match geom.roof {
            RoofGeom::Flat => deck,
            RoofGeom::PentRoof(a) => deck + (b / 2.0 - ax) * finite(a, 0.3).clamp(0.0, 1.2).tan(),
            RoofGeom::Hemispherical => deck + ((b / 2.0).powi(2) - ax * ax).max(0.0).sqrt(),
        }
    };

    let wall_on = opts.wall_temperatures;
    let wc = |name: &str, default: Color32| -> Color32 {
        if wall_on { wall1(snap, name).map(wall_color).unwrap_or(default) } else { default }
    };
    painter.rect_filled(rect, 0.0, Color32::from_rgb(24, 26, 30));

    let from_tdc = finite(snap.piston_from_tdc, 0.0).clamp(0.0, stroke_len * 1.05);
    let crown_y = (crown_tdc - from_tdc).min(deck);

    // Liner walls, split by "liner" nodes (top first).
    let liners = wall_vals(snap, "liner");
    let liner_bottom = crown_tdc - stroke_len - 0.1 * b;
    let wall_t = 0.1 * b;
    let nl = liners.len().max(1);
    for i in 0..nl {
        let y_top = deck - (deck - liner_bottom) * i as f64 / nl as f64;
        let y_bot = deck - (deck - liner_bottom) * (i + 1) as f64 / nl as f64;
        let col = if wall_on && !liners.is_empty() { wall_color(liners[i]) } else { Color32::from_rgb(110, 112, 122) };
        for sgn in [-1.0, 1.0] {
            let (x0, x1) = (sgn * b / 2.0, sgn * (b / 2.0 + wall_t));
            painter.rect_filled(Rect::from_two_pos(p(x0, y_top), p(x1, y_bot)), 0.0, col);
        }
    }

    // Head block.
    let head_col = if wall_on { wall1(snap, "head_bulk").map(wall_color).unwrap_or(Color32::from_rgb(95, 98, 108)) } else { Color32::from_rgb(95, 98, 108) };
    let head_half = b / 2.0 + wall_t;
    painter.rect_filled(Rect::from_two_pos(p(-head_half, head_top), p(head_half, deck)), 0.0, head_col);

    // Ports and valves geometry.
    let first = |exhaust: bool| geom.valves.iter().enumerate().find(|(_, v)| v.exhaust == exhaust);
    let port_x = b / 2.0 + wall_t;
    let tilt = match geom.roof {
        RoofGeom::PentRoof(a) => finite(a, 0.3).clamp(0.0, 1.2),
        _ => 0.0,
    };
    struct VPlace {
        idx: usize,
        sx: f64,
        n: Vec2,
        t: Vec2,
        dh: f64,
        stem: f64,
        exhaust: bool,
    }
    let mut vplaces = Vec::new();
    for exhaust in [false, true] {
        if let Some((idx, v)) = first(exhaust) {
            let mut ax = finite(v.x, 0.0).abs();
            if ax < 0.1 * b {
                ax = 0.25 * b;
            }
            ax = ax.min(0.4 * b);
            let sgn = if exhaust { 1.0 } else { -1.0 };
            let sx = sgn * ax;
            let n = Vec2::new((sgn * tilt.sin()) as f32, tilt.cos() as f32);
            let t = Vec2::new(n.y, -n.x);
            vplaces.push(VPlace { idx, sx, n, t, dh: finite(v.head_diameter, 0.3 * b).clamp(0.1 * b, 0.45 * b), stem: finite(v.stem_diameter, 0.006), exhaust });
        }
    }
    for vp in &vplaces {
        let sgn = if vp.exhaust { 1.0 } else { -1.0 };
        let sy = roof_y(vp.sx);
        let h = vp.dh / 2.0 * 0.9;
        let y_lo = deck + roof_h * 0.35 + 0.1 * b;
        let y_hi = y_lo + 0.17 * b;
        let x_out = sgn * port_x;
        let col = if vp.exhaust { wc("exhaust_port", Color32::from_rgb(95, 50, 45)) } else { wc("intake_port", Color32::from_rgb(40, 65, 100)) };
        let pts = vec![p(vp.sx - h, sy), p(vp.sx + h, sy), p(x_out, y_hi), p(x_out, y_lo)];
        fill_poly(&painter, if vp.exhaust { vec![pts[1], pts[0], pts[3], pts[2]] } else { pts }, col, Stroke::NONE);
        // Stub leaving the head.
        painter.rect_filled(Rect::from_two_pos(p(x_out, y_hi), p(sgn * 0.95 * b, y_lo)), 0.0, col);
    }

    // Chamber gas.
    let n_roof = 40;
    let mut chamber: Vec<Pos2> = (0..=n_roof).map(|i| {
        let x = -b / 2.0 + b * i as f64 / n_roof as f64;
        p(x, roof_y(x))
    }).collect();
    chamber.push(p(b / 2.0, crown_y));
    chamber.push(p(-b / 2.0, crown_y));
    let frac_b = finite(snap.burned_fraction, 0.0).clamp(0.0, 1.0);
    let (p_gas, t_u, t_b) = (finite(snap.p, 1e5), finite(snap.t_unburned, 300.0), finite(snap.t_burned, 300.0));
    let unburned_col = match opts.color_by {
        ColorBy::Composition => gas_color(opts.color_by, p_gas, t_u, if snap.burning { 0.0 } else { frac_b }, 0.0, None),
        _ => gas_color(opts.color_by, p_gas, t_u, 0.0, 0.0, None),
    };
    fill_poly(&painter, chamber.clone(), unburned_col, Stroke::NONE);
    if snap.burning {
        let burned_col = gas_color(opts.color_by, p_gas, t_b, 1.0, 0.0, None);
        let fr = finite(snap.flame_radius, 0.0).max(0.0);
        if fr > 0.0 {
            for pl in &geom.plugs {
                let x = finite(pl[0], 0.0).clamp(-b / 2.0, b / 2.0);
                let disc = circle_points(p(x, roof_y(x)), px(fr).max(1.0), 40);
                fill_poly(&painter, clip_convex(&disc, &chamber), burned_col, Stroke::new(1.0_f32, Color32::from_rgb(255, 230, 150)));
            }
        }
    }

    // Head face along the roof.
    let face_col = wc("head_face", Color32::from_rgb(130, 133, 145));
    let roof_line: Vec<Pos2> = (0..=n_roof).map(|i| {
        let x = -b / 2.0 + b * i as f64 / n_roof as f64;
        p(x, roof_y(x))
    }).collect();
    painter.add(egui::Shape::line(roof_line, Stroke::new(px(0.03 * b).max(2.0), face_col)));

    // Piston.
    let pist_col = wc("piston", Color32::from_rgb(170, 172, 182));
    let half_p = b / 2.0 * 0.985;
    painter.rect_filled(Rect::from_two_pos(p(-half_p, crown_y), p(half_p, crown_y - piston_h)), 2.0, pist_col);
    for k in 0..3 {
        let y = crown_y - (0.04 + 0.05 * k as f64) * b;
        painter.line_segment([p(-half_p, y), p(half_p, y)], Stroke::new(px(0.012 * b).max(1.0), Color32::from_rgb(40, 40, 46)));
    }

    // Crank, rod.
    let phi = finite(snap.angle_atdc_deg, 0.0).to_radians();
    let pin = (r * phi.sin(), r * phi.cos());
    let wrist = (0.0, crown_y - pin_to_crown);
    painter.circle_filled(p(0.0, 0.0), px(r * 1.18), Color32::from_rgb(60, 62, 70));
    painter.circle_stroke(p(0.0, 0.0), px(r * 1.18), Stroke::new(1.5_f32, Color32::GRAY));
    painter.line_segment([p(0.0, 0.0), p(pin.0, pin.1)], Stroke::new(px(0.07 * b).max(3.0), Color32::from_rgb(150, 150, 160)));
    painter.line_segment([p(pin.0, pin.1), p(wrist.0, wrist.1)], Stroke::new(px(0.05 * b).max(3.0), Color32::from_rgb(190, 190, 200)));
    painter.circle_filled(p(pin.0, pin.1), px(0.045 * b).max(3.0), Color32::from_rgb(220, 200, 90));
    painter.circle_filled(p(wrist.0, wrist.1), px(0.03 * b).max(2.0), Color32::from_rgb(220, 220, 230));
    painter.circle_filled(p(0.0, 0.0), px(0.04 * b).max(3.0), Color32::from_rgb(220, 220, 230));

    // Valves.
    let valve_walls = wall_vals(snap, "valve");
    for vp in &vplaces {
        let lift = snap.valve_lifts.get(vp.idx).copied().map(|l| finite(l, 0.0).max(0.0)).unwrap_or(0.0).min(0.3 * b);
        let seat = (vp.sx, roof_y(vp.sx));
        let nv = vp.n;
        let head_c = (seat.0 - nv.x as f64 * lift, seat.1 - nv.y as f64 * lift);
        let tv = vp.t;
        let half = vp.dh / 2.0;
        let thick = 0.04 * b;
        let hc = p(head_c.0, head_c.1);
        let (tx, ty, nx, ny) = (tv.x, tv.y, nv.x, nv.y);
        let off = |a: f64, nb: f64| p(head_c.0 + a * half * tx as f64 + nb * thick * nx as f64, head_c.1 + a * half * ty as f64 + nb * thick * ny as f64);
        let base = if vp.exhaust { Color32::from_rgb(210, 70, 60) } else { Color32::from_rgb(70, 120, 220) };
        let bright = if vp.exhaust { Color32::from_rgb(255, 150, 120) } else { Color32::from_rgb(140, 190, 255) };
        let mut col = lerp_color(base, bright, lift / (0.3 * vp.dh).max(1e-6));
        if wall_on && let Some(&t) = valve_walls.get(vp.idx) {
            col = wall_color(t);
        }
        let stem_end = (head_c.0 + nv.x as f64 * (0.45 * b + roof_h), head_c.1 + nv.y as f64 * (0.45 * b + roof_h));
        painter.line_segment([hc, p(stem_end.0, stem_end.1)], Stroke::new(px(vp.stem).max(2.0), col));
        fill_poly(&painter, vec![off(-1.0, 0.0), off(1.0, 0.0), off(0.6, 1.0), off(-0.6, 1.0)], col, Stroke::new(1.0_f32, Color32::BLACK));
    }

    // Spark plugs.
    let spark_now = snap.ignition && {
        let a = finite(snap.angle_atdc_deg, 0.0);
        let adv = finite(snap.advance_deg, 0.0);
        a >= -adv && a <= -adv + 8.0
    };
    for pl in &geom.plugs {
        let x = finite(pl[0], 0.0).clamp(-b / 2.0, b / 2.0);
        let y = roof_y(x);
        painter.line_segment([p(x, y + 0.01 * b), p(x, y + 0.3 * b)], Stroke::new(px(0.06 * b).max(3.0), Color32::from_rgb(235, 235, 225)));
        painter.line_segment([p(x, y), p(x, y - 0.03 * b)], Stroke::new(px(0.015 * b).max(1.5), Color32::from_rgb(230, 230, 230)));
        if spark_now {
            painter.circle_filled(p(x, y - 0.03 * b), px(0.03 * b).max(3.0), Color32::from_rgb(255, 240, 90));
        }
    }

    let txt = format!("{:+.0}° ATDC · {} · p = {:.2} bar", finite(snap.angle_atdc_deg, 0.0), stroke_name_in(snap.angle_atdc_deg, geom.cycle_angle.to_degrees()), finite(snap.p, 0.0) / 1e5);
    painter.text(rect.left_top() + Vec2::new(6.0, 4.0), Align2::LEFT_TOP, txt, FontId::proportional(13.0), Color32::from_rgb(230, 230, 230));
}
