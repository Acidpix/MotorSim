//! Circular 720-degree valve-timing diagram.

use sim_core::{t, tf};
use eframe::egui::{self, Align2, Color32, Pos2, Sense, Stroke, Vec2};

use sim_core::engine::snapshot::{EngineGeometry, EngineSnapshot};

use super::geom2d::{arc_points, finite, is_open, norm_cycle_deg, stroke_name_in, view_size};

pub fn draw(ui: &mut egui::Ui, geom: &EngineGeometry, snap: &EngineSnapshot) {
    let size = view_size(ui, 1.0);
    // A small wheel has no room for text inside the arcs: the readout goes under it.
    let height = size.y.min(ui.available_height().max(60.0));
    let compact = size.x.min(height) < 240.0;
    let below = if compact { 18.0 } else { 0.0 };
    let side = size.x.min(height - below).min(420.0);
    let (resp, painter) = ui.allocate_painter(Vec2::new(if compact { size.x.max(side) } else { side }, side + below), Sense::hover());
    let rect = egui::Rect::from_min_size(Pos2::new(resp.rect.center().x - side * 0.5, resp.rect.min.y), Vec2::splat(side));
    painter.rect_filled(resp.rect, 8.0, crate::theme::data::CANVAS);
    let c = rect.center();
    let big = side * 0.5 - 18.0;
    let ev = geom.valve_events_deg.map(|a| finite(a, 0.0));
    let ang = |phase: f64| -> f32 { -std::f32::consts::FRAC_PI_2 + (norm_cycle_deg(phase) as f32 / 720.0) * std::f32::consts::TAU };
    painter.circle_stroke(c, big, Stroke::new(1.0_f32, crate::theme::data::WHEEL_RIM));

    let arc = |r: f32, open: f64, close: f64, col: Color32, w: f32| {
        let span = (close - open).rem_euclid(720.0);
        let n = ((span / 4.0).ceil() as usize).max(1);
        let a0 = ang(open);
        let a1 = a0 + (span as f32 / 720.0) * std::f32::consts::TAU;
        painter.add(egui::Shape::line(arc_points(c, r, a0, a1, n), Stroke::new(w, col)));
    };
    let (r_in, r_ex, r_ov) = (big * 0.86, big * 0.70, big * 0.54);
    arc(r_in, ev[0], ev[1], crate::theme::data::WHEEL_INTAKE, 9.0);
    arc(r_ex, ev[2], ev[3], crate::theme::data::WHEEL_EXHAUST, 9.0);

    // Overlap: runs of 1-degree samples where both are open.
    let mut start: Option<usize> = None;
    for d in 0..=720usize {
        let both = d < 720 && is_open(d as f64, ev[0], ev[1]) && is_open(d as f64, ev[2], ev[3]);
        match (both, start) {
            (true, None) => start = Some(d),
            (false, Some(s0)) => {
                arc(r_ov, s0 as f64, d as f64, crate::theme::data::OVERLAP, 7.0);
                start = None;
            }
            _ => {}
        }
    }

    // TDC / BDC marks and labels, just inside the inner arc; the readout stays clear of them at any size.
    let r_label = r_ov - 12.0;
    for (deg, label) in [(0.0, t!("firing TDC")), (180.0, t!("BDC")), (360.0, t!("TDC")), (540.0, t!("BDC"))] {
        let a = ang(deg);
        let (dir_x, dir_y) = (a.cos(), a.sin());
        painter.line_segment([Pos2::new(c.x + dir_x * (big - 6.0), c.y + dir_y * (big - 6.0)), Pos2::new(c.x + dir_x * (big + 5.0), c.y + dir_y * (big + 5.0))], Stroke::new(2.0_f32, crate::theme::data::MARK));
        let pos = Pos2::new(c.x + dir_x * r_label, c.y + dir_y * r_label);
        // Too close to the centre to be read apart: the marks alone.
        if r_label >= 26.0 {
            painter.text(pos, Align2::CENTER_CENTER, label, crate::theme::font(9.0), crate::theme::data::WHEEL_LABEL);
        }
    }

    // Injections of the last cycle: from the opening to the closing of the injector, at the present speed.
    if geom.injector.is_some() && let Some(cyl) = snap.cylinders.get(snap.focus) {
        let speed = finite(snap.omega, 0.0).abs().to_degrees();
        let now = finite(snap.angle_atdc_deg, 0.0);
        let amber = crate::theme::data::PETROL;
        painter.text(rect.left_bottom() + Vec2::new(6.0, -4.0), Align2::LEFT_BOTTOM, t!("injection"), crate::theme::font(10.0), amber);
        for s in cyl.sprays.iter().rev().filter(|s| s.mass > 0.0) {
            let (since, until) = (speed * (snap.time - s.start), speed * (snap.time - s.end).max(0.0));
            if !(since.is_finite() && since < 720.0) {
                continue;
            }
            // At least a degree, to be seen.
            let from = now - since;
            arc(big, from, from + (since - until).max(1.0), amber, 5.0);
        }
    }

    // Spark.
    if !geom.diesel {
        let adv = finite(snap.advance_deg, 0.0);
        let a = ang(720.0 - adv);
        let sp = Pos2::new(c.x + a.cos() * big, c.y + a.sin() * big);
        painter.circle_filled(sp, 5.0, crate::theme::data::SPARK);
        painter.text(sp + Vec2::new(a.cos(), a.sin()) * 12.0, Align2::CENTER_CENTER, t!("spark"), crate::theme::font(9.0), crate::theme::data::SPARK);
    }

    // Needle.
    let na = ang(finite(snap.angle_atdc_deg, 0.0));
    painter.line_segment([c, Pos2::new(c.x + na.cos() * big, c.y + na.sin() * big)], Stroke::new(2.5_f32, crate::theme::data::MARK));
    painter.circle_filled(c, 4.0, crate::theme::data::MARK);

    let stroke = stroke_name_in(snap.angle_atdc_deg, geom.cycle_angle.to_degrees());
    let angle = finite(snap.angle_atdc_deg, 0.0);
    if compact {
        let line = format!("{stroke} · {angle:+.0}°");
        painter.text(Pos2::new(c.x, rect.max.y + 7.0), Align2::CENTER_CENTER, line, crate::theme::font(11.0), crate::theme::data::WHEEL_TITLE);
    } else {
        let at = c + Vec2::new(0.0, r_label - 13.0);
        painter.text(at - Vec2::new(0.0, 15.0), Align2::CENTER_CENTER, stroke, crate::theme::font(13.0), crate::theme::data::WHEEL_TITLE);
        painter.text(at, Align2::CENTER_CENTER, tf!("{:+.0}° ATDC", angle), crate::theme::font(11.0), crate::theme::data::WHEEL_ANGLE);
    }
}
