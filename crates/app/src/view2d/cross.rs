//! Cross-section of the cylinder through the valves.

use sim_core::tf;
use eframe::egui::{self, Align2, Color32, Pos2, Rect, Sense, Stroke, Vec2};

use sim_core::engine::snapshot::{EngineGeometry, EngineSnapshot, InjectorPlace, RoofGeom};

use super::colors::{gas_color, lerp_color, wall_color};
use super::fuel_parts::{self, CarburettorState};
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
        RoofGeom::PentRoof(..) => geom.roof.pent(b / 2.0).map_or(0.0, |p| p.top()),
        RoofGeom::Hemispherical => b / 2.0,
    };
    // The head is a block of `block_top`; the cams and what feeds the intake stand above and beside it.
    let block_top = deck + roof_h + 0.35 * b;
    let port_low = deck + roof_h * 0.35 + 0.1 * b;
    let port_high = port_low + 0.17 * b;
    let port_mid = 0.5 * (port_low + port_high);
    // The carburettor is drawn a little smaller than the engine, on a short duct.
    // The one that feeds the cylinder shown.
    let fed = geom.carburettors.iter().enumerate().find(|(_, k)| k.cylinders >> snap.focus.min(63) & 1 == 1);
    let carb = fed.and_then(|(_, k)| fuel_parts::venturi(geom, k));
    let carb_scale = 0.75;
    let carb_x = -(0.95 * b + 0.15 * b + (carb_scale * fuel_parts::HALF_LENGTH) as f64);
    // Port injector: distance from the intake valve.
    // A single injector stands up the duct, well clear of the port of this cylinder.
    let port_injector = match geom.injector.map(|i| i.place) {
        Some(InjectorPlace::Port(_)) if geom.single_point().is_some() => Some(1.7 * b),
        Some(InjectorPlace::Port(at)) => Some(finite(at, 0.05).clamp(0.3 * b, 2.0 * b)),
        _ => None,
    };
    let cam_base = 0.09 * b;
    let lift_max = geom.lift_curves.iter().flatten().fold(0.0f64, |m, l| m.max(finite(*l, 0.0))).min(0.3 * b);
    let cam_top = if geom.valves.is_empty() { 0.0 } else { deck + roof_h + 0.45 * b + 2.0 * cam_base + lift_max + 0.04 * b };
    let mut head_top = block_top.max(cam_top);
    if carb.is_some() {
        head_top = head_top.max(port_mid + (carb_scale * fuel_parts::HEIGHT.0) as f64);
    }
    let y_min = -(1.3 * r + 0.16 * b); // crankcase circle around the counterweight
    let half_w = (1.1 * b).max(1.3 * r);
    // Where the intake duct ends on the left, and the left edge of the drawing.
    let intake_end = port_injector.map_or(0.95 * b, |at| (at + 0.45 * b).max(0.95 * b));
    let left = match carb {
        Some(_) => half_w.max(-carb_x + (carb_scale * fuel_parts::HALF_LENGTH) as f64 + 0.05 * b),
        None => half_w.max(intake_end + 0.1 * b),
    };
    let (w_world, h_world) = (left + half_w, head_top - y_min);

    let size = view_size(ui, (h_world / w_world) as f32);
    let (resp, painter) = ui.allocate_painter(size, Sense::hover());
    let rect = resp.rect;
    // A strip stays free at the top for the line of text.
    let strip = 20.0;
    let room = rect.height() as f64 - strip;
    let s = ((rect.width() as f64 / w_world).min(room / h_world)).max(1e-6);
    let origin = Pos2::new(rect.center().x + (0.5 * (left - half_w) * s) as f32, rect.top() + (strip + head_top * s + (room - h_world * s) / 2.0) as f32);
    let p = |x: f64, y: f64| Pos2::new(origin.x + (x * s) as f32, origin.y - (y * s) as f32);
    let px = |m: f64| (m * s) as f32;

    let roof_y = |x: f64| -> f64 {
        let ax = x.abs().min(b / 2.0);
        match geom.roof {
            RoofGeom::Flat => deck,
            RoofGeom::PentRoof(..) => deck + geom.roof.pent(b / 2.0).map_or(0.0, |p| p.height(x)),
            RoofGeom::Hemispherical => deck + ((b / 2.0).powi(2) - ax * ax).max(0.0).sqrt(),
        }
    };

    let wall_on = opts.wall_temperatures;
    let wc = |name: &str, default: Color32| -> Color32 {
        if wall_on { wall1(snap, name).map(wall_color).unwrap_or(default) } else { default }
    };
    painter.rect_filled(rect, 8.0, crate::theme::data::CANVAS);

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
        let col = if wall_on && !liners.is_empty() { wall_color(liners[i]) } else { crate::theme::data::LINER };
        for sgn in [-1.0, 1.0] {
            let (x0, x1) = (sgn * b / 2.0, sgn * (b / 2.0 + wall_t));
            painter.rect_filled(Rect::from_two_pos(p(x0, y_top), p(x1, y_bot)), 0.0, col);
        }
    }

    // Head block.
    let head_col = if wall_on { wall1(snap, "head_bulk").map(wall_color).unwrap_or(crate::theme::data::HEAD_METAL) } else { crate::theme::data::HEAD_METAL };
    let head_half = b / 2.0 + wall_t;
    painter.rect_filled(Rect::from_two_pos(p(-head_half, block_top), p(head_half, deck)), 0.0, head_col);

    // Ports and valves geometry.
    let first = |exhaust: bool| geom.valves.iter().enumerate().find(|(_, v)| v.exhaust == exhaust);
    let port_x = b / 2.0 + wall_t;
    let tilt = |exhaust: bool| geom.roof.pent(b / 2.0).map_or(0.0, |p| if exhaust { p.exhaust_slope } else { p.intake_slope }.atan());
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
            let tilt = tilt(exhaust);
            let n = Vec2::new((sgn * tilt.sin()) as f32, tilt.cos() as f32);
            let t = Vec2::new(n.y, -n.x);
            vplaces.push(VPlace { idx, sx, n, t, dh: finite(v.head_diameter, 0.3 * b).clamp(0.1 * b, 0.45 * b), stem: finite(v.stem_diameter, 0.006), exhaust });
        }
    }
    for vp in &vplaces {
        let sgn = if vp.exhaust { 1.0 } else { -1.0 };
        let sy = roof_y(vp.sx);
        let h = vp.dh / 2.0 * 0.9;
        let (y_lo, y_hi) = (port_low, port_high);
        let x_out = sgn * port_x;
        let col = if vp.exhaust { wc("exhaust_port", crate::theme::data::EXHAUST_PORT) } else { wc("intake_port", crate::theme::data::INTAKE_PORT) };
        let pts = vec![p(vp.sx - h, sy), p(vp.sx + h, sy), p(x_out, y_hi), p(x_out, y_lo)];
        fill_poly(&painter, if vp.exhaust { vec![pts[1], pts[0], pts[3], pts[2]] } else { pts }, col, Stroke::NONE);
        // Stub leaving the head.
        let end = if vp.exhaust { 0.95 * b } else { intake_end };
        painter.rect_filled(Rect::from_two_pos(p(x_out, y_hi), p(sgn * end, y_lo)), 0.0, col);
    }

    // Slide carburettor on the intake, with the duct that joins it to the port.
    if let (Some(v), Some((i, k))) = (carb, fed) {
        let gas = |pipe: usize| {
            let cells = snap.pipes.get(pipe).filter(|c| !c.is_empty());
            cells.map_or(crate::theme::data::INTAKE_PORT, |c| {
                let n = c.len() as f64;
                let mean = |f: &dyn Fn(&sim_core::engine::snapshot::CellSample) -> f64| c.iter().map(f).sum::<f64>() / n;
                gas_color(opts.color_by, mean(&|x| x.p), mean(&|x| x.t), mean(&|x| x.y_burned), mean(&|x| x.y_fuel), Some(50_000.0))
            })
        };
        let state = CarburettorState {
            opening: finite(snap.throttle, 1.0) as f32,
            flow: finite(snap.jet_flows.get(i).copied().unwrap_or(0.0) / k.full_mass.max(1e-9), 0.0).max(0.0) as f32,
            time: finite(snap.time, 0.0),
            gas: [gas(k.inlet.0), gas(k.outlet.0)],
        };
        let at = |x: f32, y: f32| p(carb_x + (x * carb_scale) as f64, port_mid + (y * carb_scale) as f64);
        let out = v.d[1] + (v.d[2] - v.d[1]) * (fuel_parts::HALF_LENGTH / v.length[1]).min(1.0);
        let h = (0.5 * out * carb_scale) as f64;
        let x = carb_x + (fuel_parts::HALF_LENGTH * carb_scale) as f64;
        fill_poly(&painter, vec![p(x, port_mid + h), p(-0.95 * b, port_high), p(-0.95 * b, port_low), p(x, port_mid - h)], state.gas[1], Stroke::new(1.0_f32, crate::theme::data::PORT_WALL));
        fuel_parts::carburettor(&painter, &v, &state, &at);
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
                fill_poly(&painter, clip_convex(&disc, &chamber), burned_col, Stroke::new(1.0_f32, crate::theme::data::FLAME_EDGE));
            }
        }
    }

    // Head face along the roof.
    let face_col = wc("head_face", crate::theme::data::HEAD_FACE);
    let roof_line: Vec<Pos2> = (0..=n_roof).map(|i| {
        let x = -b / 2.0 + b * i as f64 / n_roof as f64;
        p(x, roof_y(x))
    }).collect();
    painter.add(egui::Shape::line(roof_line, Stroke::new(px(0.03 * b).max(2.0), face_col)));

    // Piston, with its dome: the roof surface lowered by `roof_h − dome` and clipped at the crown
    // plane (sim-core `Chamber::dome_height`), drawn over the gas as a convex cap.
    let pist_col = wc("piston", crate::theme::data::PISTON);
    let half_p = b / 2.0 * 0.985;
    painter.rect_filled(Rect::from_two_pos(p(-half_p, crown_y), p(half_p, crown_y - piston_h)), 2.0, pist_col);
    let dome = finite(geom.dome_height, 0.0).clamp(0.0, roof_h);
    if dome > 0.0 {
        let lowered = roof_h - dome;
        let n = 48;
        let mut cap: Vec<Pos2> = (0..=n)
            .map(|i| {
                let x = -half_p + 2.0 * half_p * i as f64 / n as f64;
                p(x, crown_y + ((roof_y(x) - deck) - lowered).max(0.0))
            })
            .collect();
        cap.push(p(half_p, crown_y));
        cap.push(p(-half_p, crown_y));
        fill_poly(&painter, cap.clone(), pist_col, Stroke::NONE);
        painter.add(egui::Shape::line(cap[..=n].to_vec(), Stroke::new(1.0_f32, crate::theme::data::PISTON_EDGE)));
    }
    for k in 0..3 {
        let y = crown_y - (0.04 + 0.05 * k as f64) * b;
        painter.line_segment([p(-half_p, y), p(half_p, y)], Stroke::new(px(0.012 * b).max(1.0), crate::theme::data::PISTON_GROOVE));
    }

    // Crankshaft and connecting rod.
    let phi = finite(snap.angle_atdc_deg, 0.0).to_radians();
    let pin = (r * phi.sin(), r * phi.cos());
    let wrist = (0.0, crown_y - pin_to_crown);
    let skirt_bdc = crown_tdc - stroke_len - piston_h;
    let crank_col = crate::theme::data::CRANK;
    let crank_edge = Stroke::new(1.0_f32, crate::theme::data::CRANK_EDGE);
    painter.circle_stroke(p(0.0, 0.0), px(r * 1.3 + 0.12 * b), Stroke::new(1.0_f32, crate::theme::data::CRANK_PATH));
    // Counterweight: sector opposite the crankpin, clear of the piston skirt at BDC.
    let r_cw = (1.25 * r + 0.05 * b).min(0.92 * skirt_bdc.max(0.5 * r)).max(0.6 * r);
    let back = phi + std::f64::consts::PI;
    let span = 1.15;
    let mut cw = vec![p(0.0, 0.0)];
    for i in 0..=24 {
        let a = back - span + 2.0 * span * i as f64 / 24.0;
        cw.push(p(r_cw * a.sin(), r_cw * a.cos()));
    }
    fill_poly(&painter, cw.clone(), crank_col, Stroke::NONE);
    painter.add(egui::Shape::closed_line(cw, crank_edge));
    // Web: hull of the journal and crankpin bosses.
    let mut web: Vec<(f64, f64)> = Vec::new();
    for i in 0..32 {
        let a = i as f64 / 32.0 * std::f64::consts::TAU;
        web.push((0.21 * b * a.cos(), 0.21 * b * a.sin()));
        web.push((pin.0 + 0.17 * b * a.cos(), pin.1 + 0.17 * b * a.sin()));
    }
    let hull: Vec<Pos2> = convex_hull(web).into_iter().map(|(x, y)| p(x, y)).collect();
    fill_poly(&painter, hull.clone(), crank_col, Stroke::NONE);
    painter.add(egui::Shape::closed_line(hull, crank_edge));
    painter.circle(p(0.0, 0.0), px(0.12 * b).max(3.0), crate::theme::data::CRANK_BOSS, crank_edge);
    // Rod: tapered I-beam shank between the big-end and small-end eyes.
    let rod_col = crate::theme::data::ROD;
    let rod_edge = Stroke::new(1.0_f32, crate::theme::data::ROD_EDGE);
    let (dx, dy) = (wrist.0 - pin.0, wrist.1 - pin.1);
    let len = (dx * dx + dy * dy).sqrt().max(1e-9);
    let (ux, uy) = (dx / len, dy / len);
    let (nx, ny) = (-uy, ux);
    let at = |s: f64, w: f64| p(pin.0 + ux * s + nx * w, pin.1 + uy * s + ny * w);
    let (r_big, r_small) = (0.2 * b, 0.11 * b);
    let shank = vec![at(r_big * 0.6, -0.085 * b), at(r_big * 0.6, 0.085 * b), at(len - r_small * 0.6, 0.05 * b), at(len - r_small * 0.6, -0.05 * b)];
    fill_poly(&painter, shank.clone(), rod_col, Stroke::NONE);
    painter.add(egui::Shape::closed_line(shank, rod_edge));
    let web_in = vec![at(r_big * 1.05, -0.04 * b), at(r_big * 1.05, 0.04 * b), at(len - r_small * 1.2, 0.022 * b), at(len - r_small * 1.2, -0.022 * b)];
    fill_poly(&painter, web_in, crate::theme::data::ROD_WEB, Stroke::NONE);
    painter.circle(p(pin.0, pin.1), px(r_big), rod_col, rod_edge);
    painter.circle(p(wrist.0, wrist.1), px(r_small), rod_col, rod_edge);
    // Big-end cap split line and its two bolts.
    painter.line_segment([at(0.0, -r_big), at(0.0, r_big)], Stroke::new(1.2_f32, crate::theme::data::ROD_LINE));
    for w in [-0.15 * b, 0.15 * b] {
        let bolt = vec![at(-0.1 * b, w - 0.018 * b), at(-0.1 * b, w + 0.018 * b), at(0.1 * b, w + 0.018 * b), at(0.1 * b, w - 0.018 * b)];
        fill_poly(&painter, bolt, crate::theme::data::BOLT, Stroke::NONE);
    }
    // Crankpin and gudgeon pin.
    painter.circle(p(pin.0, pin.1), px(0.11 * b).max(3.0), crate::theme::data::PIN, Stroke::new(1.0_f32, crate::theme::data::PIN_EDGE));
    painter.circle(p(wrist.0, wrist.1), px(0.06 * b).max(2.0), crate::theme::data::WRIST_PIN, Stroke::new(1.0_f32, crate::theme::data::WRIST_EDGE));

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
        let base = if vp.exhaust { crate::theme::data::EXHAUST_VALVE } else { crate::theme::data::INTAKE_VALVE };
        let bright = if vp.exhaust { crate::theme::data::EXHAUST_VALVE_OPEN } else { crate::theme::data::INTAKE_VALVE_OPEN };
        let mut col = lerp_color(base, bright, lift / (0.3 * vp.dh).max(1e-6));
        if wall_on && let Some(&t) = valve_walls.get(vp.idx) {
            col = wall_color(t);
        }
        let stem_end = (head_c.0 + nv.x as f64 * (0.45 * b + roof_h), head_c.1 + nv.y as f64 * (0.45 * b + roof_h));
        painter.line_segment([hc, p(stem_end.0, stem_end.1)], Stroke::new(px(vp.stem).max(2.0), col));
        fill_poly(&painter, vec![off(-1.0, 0.0), off(1.0, 0.0), off(0.6, 1.0), off(-0.6, 1.0)], col, Stroke::new(1.0_f32, crate::theme::data::BLACK));
        // Spring under its retainer, and the cam that pushes the stem.
        let up = |d: f64, a: f64| p(seat.0 + nx as f64 * d + tx as f64 * a, seat.1 + ny as f64 * d + ty as f64 * a);
        let length = 0.45 * b + roof_h;
        let (low, high) = (0.55 * length, length - lift - 0.05 * b);
        let coil: Vec<Pos2> = (0..=12).map(|i| up(low + (high - low) * i as f64 / 12.0, if i % 2 == 0 { 0.07 * b } else { -0.07 * b })).collect();
        painter.add(egui::Shape::line(coil, Stroke::new(1.5_f32, crate::theme::data::SPRING)));
        painter.line_segment([up(length - lift - 0.05 * b, -0.09 * b), up(length - lift - 0.05 * b, 0.09 * b)], Stroke::new(px(0.025 * b).max(2.0), crate::theme::data::PISTON));
        let curve = &geom.lift_curves[vp.exhaust as usize];
        if !curve.is_empty() {
            let cycle = finite(geom.cycle_angle, 4.0 * std::f64::consts::PI).to_degrees().max(1.0);
            let now = (finite(snap.angle_atdc_deg, 0.0) / cycle).rem_euclid(1.0);
            // The cam turns once a cycle: the point under the stem at the angle `q` from it meets it `q` of a turn later.
            let lobe: Vec<(f64, f64)> = (0..96)
                .map(|i| {
                    let q = i as f64 / 96.0;
                    let l = curve[(((now + q) % 1.0) * curve.len() as f64) as usize % curve.len()];
                    let (sin, cos) = (q * std::f64::consts::TAU).sin_cos();
                    let r = cam_base + finite(l, 0.0).clamp(0.0, 0.3 * b);
                    (length + cam_base - r * cos, r * sin)
                })
                .collect();
            let hull: Vec<Pos2> = convex_hull(lobe).into_iter().map(|(d, a)| up(d, a)).collect();
            fill_poly(&painter, hull, crate::theme::data::CRANK_EDGE, Stroke::new(1.0_f32, crate::theme::data::ROD_EDGE));
            painter.circle(up(length + cam_base, 0.0), px(0.4 * cam_base).max(2.0), crate::theme::data::ROD_LINE, Stroke::new(1.0_f32, crate::theme::data::BOLT));
        }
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
        painter.line_segment([p(x, y + 0.01 * b), p(x, y + 0.3 * b)], Stroke::new(px(0.06 * b).max(3.0), crate::theme::data::PLUG_PORCELAIN));
        painter.line_segment([p(x, y), p(x, y - 0.03 * b)], Stroke::new(px(0.015 * b).max(1.5), crate::theme::data::ELECTRODE));
        if spark_now {
            painter.circle_filled(p(x, y - 0.03 * b), px(0.03 * b).max(3.0), crate::theme::data::SPARK);
        }
    }

    // Injector, with its spray while it is open.
    let open = snap.injecting(snap.focus);
    let time = finite(snap.time, 0.0);
    let drop = px(0.012 * b).max(1.2);
    match geom.injector.map(|i| i.place) {
        Some(InjectorPlace::Chamber(at)) => {
            let x = finite(at[0], 0.0).clamp(-b / 2.0, b / 2.0);
            let y = roof_y(x);
            // Lying under a port near the edge of the bore, upright elsewhere.
            let lying = x.abs() > 0.3 * b;
            let back = if lying { Vec2::new(x.signum() as f32 * 0.96, -0.28) } else { Vec2::new(0.0, -1.0) };
            fuel_parts::injector(&painter, p(x, y), back, px(0.45 * b));
            if open {
                let a = if lying { -x.signum() * 0.9 } else { 0.0 };
                let jets: &[f64] = if geom.diesel { &[-1.0, -0.5, 0.5, 1.0] } else { &[0.0] };
                let half = if geom.diesel { 0.08 } else { 0.35 };
                for k in jets {
                    let q = a + k * 1.1;
                    fuel_parts::drops(&painter, p(x, y), Vec2::new(q.sin() as f32, q.cos() as f32) * px(0.4 * b), half, 40, time, drop);
                }
            }
        }
        Some(InjectorPlace::Port(_)) => {
            if let (Some(at), Some(vp)) = (port_injector, vplaces.iter().find(|v| !v.exhaust)) {
                let tip = p(vp.sx - at, port_high);
                fuel_parts::injector(&painter, tip, Vec2::new(-0.42, -0.91), px(0.45 * b));
                if open {
                    fuel_parts::drops(&painter, tip, p(vp.sx, roof_y(vp.sx)) - tip, 0.12, 50, time, drop);
                }
            }
        }
        None => {}
    }

    let txt = tf!("{:+.0}° ATDC · {} · p = {:.2} bar", finite(snap.angle_atdc_deg, 0.0), stroke_name_in(snap.angle_atdc_deg, geom.cycle_angle.to_degrees()), finite(snap.p, 0.0) / 1e5);
    painter.text(rect.left_top() + Vec2::new(6.0, 4.0), Align2::LEFT_TOP, txt, crate::theme::font(13.0), crate::theme::data::ELECTRODE);
}

/// Convex hull of a point set (monotone chain), counter-clockwise.
fn convex_hull(mut pts: Vec<(f64, f64)>) -> Vec<(f64, f64)> {
    pts.retain(|p| p.0.is_finite() && p.1.is_finite());
    pts.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.total_cmp(&b.1)));
    if pts.len() < 3 {
        return pts;
    }
    let cross = |o: (f64, f64), a: (f64, f64), b: (f64, f64)| (a.0 - o.0) * (b.1 - o.1) - (a.1 - o.1) * (b.0 - o.0);
    let mut lower: Vec<(f64, f64)> = Vec::new();
    for &p in &pts {
        while lower.len() >= 2 && cross(lower[lower.len() - 2], lower[lower.len() - 1], p) <= 0.0 {
            lower.pop();
        }
        lower.push(p);
    }
    let mut upper: Vec<(f64, f64)> = Vec::new();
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
