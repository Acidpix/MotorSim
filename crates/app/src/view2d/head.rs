//! Head seen from below: valves, plugs and flame fronts.

use sim_core::t;
use eframe::egui::{self, Align2, Color32, FontId, Pos2, Sense, Stroke, Vec2};

use sim_core::engine::snapshot::{EngineGeometry, EngineSnapshot};

use super::colors::{gas_color, lerp_color};
use super::geom2d::{circle_points, clip_convex, fill_poly, finite, view_size};
use super::ColorBy;

pub fn draw(ui: &mut egui::Ui, geom: &EngineGeometry, snap: &EngineSnapshot) {
    let b = finite(geom.bore, 0.08).max(0.01);
    let size = view_size(ui, 1.0);
    let side = size.x.min(size.y);
    let (resp, painter) = ui.allocate_painter(Vec2::splat(side), Sense::hover());
    let rect = resp.rect;
    let s = (rect.width() as f64 / (b * 1.3)).max(1e-6);
    let c = rect.center();
    let p = |x: f64, y: f64| Pos2::new(c.x + (x * s) as f32, c.y - (y * s) as f32);
    let px = |m: f64| (m * s) as f32;
    painter.rect_filled(rect, 8.0, Color32::from_rgb(24, 26, 30));

    let bore = circle_points(c, px(b / 2.0), 96);
    fill_poly(&painter, bore.clone(), Color32::from_rgb(58, 60, 68), Stroke::new(2.0_f32, Color32::GRAY));

    for (i, v) in geom.valves.iter().enumerate() {
        let lift = snap.valve_lifts.get(i).copied().map(|l| finite(l, 0.0).max(0.0)).unwrap_or(0.0);
        let dh = finite(v.head_diameter, 0.3 * b).max(0.0);
        let (base, bright) = if v.exhaust { (Color32::from_rgb(120, 40, 36), Color32::from_rgb(255, 120, 90)) } else { (Color32::from_rgb(36, 60, 130), Color32::from_rgb(110, 180, 255)) };
        let col = lerp_color(base, bright, lift / (0.3 * dh).max(1e-6));
        let ctr = p(finite(v.x, 0.0), finite(v.y, 0.0));
        painter.circle_filled(ctr, px(dh / 2.0).max(1.0), col);
        painter.circle_stroke(ctr, px(dh / 2.0).max(1.0), Stroke::new(1.5_f32, Color32::from_rgb(20, 20, 24)));
        painter.circle_filled(ctr, px(finite(v.stem_diameter, 0.006) / 2.0).max(1.0), Color32::from_rgb(30, 30, 34));
        if lift > 1e-5 {
            painter.text(ctr + Vec2::new(0.0, px(dh / 2.0) + 2.0), Align2::CENTER_TOP, format!("{:.1} mm", lift * 1e3), FontId::proportional(10.0), Color32::from_rgb(235, 235, 235));
        }
    }

    for pl in &geom.plugs {
        let ctr = p(finite(pl[0], 0.0), finite(pl[1], 0.0));
        let r = px(0.045 * b).max(3.0);
        painter.circle_filled(ctr, r, Color32::from_rgb(20, 20, 22));
        painter.circle_stroke(ctr, r, Stroke::new(1.5_f32, Color32::from_rgb(220, 220, 210)));
        painter.line_segment([ctr - Vec2::new(r * 0.6, 0.0), ctr + Vec2::new(r * 0.6, 0.0)], Stroke::new(1.0_f32, Color32::from_rgb(220, 220, 210)));
    }

    if let Some(sim_core::engine::snapshot::InjectorPlace::Chamber(at)) = geom.injector.map(|i| i.place) {
        let ctr = p(finite(at[0], 0.0), finite(at[1], 0.0));
        let r = px(0.045 * b).max(3.0);
        let fuel = Color32::from_rgb(255, 190, 60);
        painter.circle_filled(ctr, r, if snap.injecting(snap.focus) { fuel } else { Color32::from_rgb(20, 20, 22) });
        painter.circle_stroke(ctr, r, Stroke::new(1.5_f32, fuel));
    }

    let fr = finite(snap.flame_radius, 0.0);
    if snap.burning && fr > 0.0 {
        let col = gas_color(ColorBy::Temperature, finite(snap.p, 1e5), finite(snap.t_burned, 2000.0), 1.0, 0.0, None).gamma_multiply(0.75);
        for pl in &geom.plugs {
            let disc = circle_points(p(finite(pl[0], 0.0), finite(pl[1], 0.0)), px(fr).max(1.0), 48);
            fill_poly(&painter, clip_convex(&disc, &bore), col, Stroke::new(1.5_f32, Color32::from_rgb(255, 235, 160)));
        }
    }
    painter.text(rect.left_center() + Vec2::new(4.0, 0.0), Align2::LEFT_CENTER, t!("INT"), FontId::proportional(11.0), Color32::from_rgb(110, 180, 255));
    painter.text(rect.right_center() - Vec2::new(4.0, 0.0), Align2::RIGHT_CENTER, t!("EXH"), FontId::proportional(11.0), Color32::from_rgb(255, 120, 90));
}
