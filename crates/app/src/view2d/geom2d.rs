//! Small 2D and angle helpers shared by the views.

use sim_core::t;
use eframe::egui::{self, Color32, Pos2, Shape, Stroke};

/// Replace non-finite values by `default`.
pub fn finite(x: f64, default: f64) -> f64 {
    if x.is_finite() { x } else { default }
}

/// Normalise an angle in degrees to the 720-degree cycle `[0, 720)`, 0 being the firing TDC.
pub fn norm_cycle_deg(a: f64) -> f64 {
    if !a.is_finite() {
        return 0.0;
    }
    a.rem_euclid(720.0)
}

/// Whether a valve opening at `open` and closing at `close` (degrees, any range) is open at `phase`.
pub fn is_open(phase: f64, open: f64, close: f64) -> bool {
    let span = (close - open).rem_euclid(720.0);
    (phase - open).rem_euclid(720.0) < span
}

/// Stroke name (French) from the crank angle relative to firing TDC and the cycle length (720° or
/// 360°).
pub fn stroke_name_in(angle_atdc_deg: f64, cycle_deg: f64) -> &'static str {
    if cycle_deg < 500.0 {
        // Two-stroke: down stroke = expansion then exhaust and scavenging, up stroke = compression.
        return match angle_atdc_deg.rem_euclid(360.0) {
            a if a < 90.0 => t!("Combustion-détente", "Combustion-expansion"),
            a if a < 180.0 => t!("Échappement-balayage", "Exhaust-scavenging"),
            a if a < 270.0 => t!("Balayage-compression", "Scavenging-compression"),
            _ => "Compression",
        };
    }
    stroke_name(angle_atdc_deg)
}

/// Stroke name (French) from the crank angle relative to firing TDC (four-stroke).
pub fn stroke_name(angle_atdc_deg: f64) -> &'static str {
    match norm_cycle_deg(angle_atdc_deg) {
        a if a < 180.0 => t!("Combustion-détente", "Combustion-expansion"),
        a if a < 360.0 => t!("Échappement", "Exhaust"),
        a if a < 540.0 => t!("Admission", "Intake"),
        _ => "Compression",
    }
}

/// Points of a circle.
pub fn circle_points(c: Pos2, r: f32, n: usize) -> Vec<Pos2> {
    let n = n.max(3);
    (0..n)
        .map(|i| {
            let a = i as f32 / n as f32 * std::f32::consts::TAU;
            Pos2::new(c.x + r * a.cos(), c.y + r * a.sin())
        })
        .collect()
}

fn signed_area(p: &[Pos2]) -> f32 {
    let mut s = 0.0;
    for i in 0..p.len() {
        let a = p[i];
        let b = p[(i + 1) % p.len()];
        s += a.x * b.y - b.x * a.y;
    }
    0.5 * s
}

/// Sutherland-Hodgman clipping of `subject` by the convex polygon `clip` (any winding).
pub fn clip_convex(subject: &[Pos2], clip: &[Pos2]) -> Vec<Pos2> {
    if clip.len() < 3 || subject.len() < 3 {
        return Vec::new();
    }
    let sign = if signed_area(clip) >= 0.0 { 1.0 } else { -1.0 };
    let mut out: Vec<Pos2> = subject.to_vec();
    for i in 0..clip.len() {
        let a = clip[i];
        let b = clip[(i + 1) % clip.len()];
        let side = |p: Pos2| sign * ((b.x - a.x) * (p.y - a.y) - (b.y - a.y) * (p.x - a.x));
        let input = std::mem::take(&mut out);
        for j in 0..input.len() {
            let cur = input[j];
            let prev = input[(j + input.len() - 1) % input.len()];
            let (sc, sp) = (side(cur), side(prev));
            if sc >= 0.0 {
                if sp < 0.0 {
                    out.push(cross_point(prev, cur, sp, sc));
                }
                out.push(cur);
            } else if sp >= 0.0 {
                out.push(cross_point(prev, cur, sp, sc));
            }
        }
        if out.is_empty() {
            break;
        }
    }
    out
}

fn cross_point(p: Pos2, q: Pos2, sp: f32, sq: f32) -> Pos2 {
    let d = sp - sq;
    let t = if d.abs() < 1e-12 { 0.0 } else { sp / d };
    Pos2::new(p.x + (q.x - p.x) * t, p.y + (q.y - p.y) * t)
}

/// Filled convex polygon, whatever the winding; ignored when degenerate.
pub fn fill_poly(painter: &egui::Painter, pts: Vec<Pos2>, fill: Color32, stroke: Stroke) {
    if pts.len() < 3 || pts.iter().any(|p| !p.x.is_finite() || !p.y.is_finite()) {
        return;
    }
    let mut pts = pts;
    if signed_area(&pts) < 0.0 {
        pts.reverse();
    }
    painter.add(Shape::convex_polygon(pts, fill, stroke));
}

/// Points of an arc (screen angles in radians, y down), `n` segments.
pub fn arc_points(c: Pos2, r: f32, a0: f32, a1: f32, n: usize) -> Vec<Pos2> {
    (0..=n.max(1))
        .map(|i| {
            let a = a0 + (a1 - a0) * i as f32 / n.max(1) as f32;
            Pos2::new(c.x + r * a.cos(), c.y + r * a.sin())
        })
        .collect()
}

/// Rectangle size for a view: full available width, height from `aspect` (h/w), limited by the
/// available height when it is finite and reasonable.
pub fn view_size(ui: &egui::Ui, aspect: f32) -> egui::Vec2 {
    let w = ui.available_width();
    let w = if w.is_finite() && w > 40.0 { w } else { 400.0 };
    let mut h = w * aspect.max(0.05);
    let ah = ui.available_height();
    if ah.is_finite() && ah > 120.0 && h > ah {
        h = ah;
    }
    egui::vec2(w, h.max(60.0))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn angle_normalisation() {
        assert_eq!(norm_cycle_deg(-10.0), 710.0);
        assert_eq!(norm_cycle_deg(720.0), 0.0);
        assert_eq!(norm_cycle_deg(1450.0), 10.0);
        assert_eq!(norm_cycle_deg(f64::NAN), 0.0);
    }

    #[test]
    fn valve_open_windows_wrap() {
        // opens at -20 (700), closes at 200 : open across TDC
        assert!(is_open(0.0, -20.0, 200.0));
        assert!(is_open(699.5 + 0.6, -20.0, 200.0));
        assert!(!is_open(300.0, -20.0, 200.0));
        assert!(is_open(100.0, 700.0, 920.0));
    }

    #[test]
    fn strokes() {
        let _french = crate::tests::LANGUAGE.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
        assert_eq!(stroke_name(90.0), "Combustion-détente");
        assert_eq!(stroke_name(270.0), "Échappement");
        assert_eq!(stroke_name(-270.0), "Admission");
        assert_eq!(stroke_name(-90.0), "Compression");
    }

    #[test]
    fn clipping() {
        let sq = [Pos2::new(0.0, 0.0), Pos2::new(10.0, 0.0), Pos2::new(10.0, 10.0), Pos2::new(0.0, 10.0)];
        let big = circle_points(Pos2::new(5.0, 5.0), 100.0, 16);
        let r = clip_convex(&big, &sq);
        assert!((signed_area(&r).abs() - 100.0).abs() < 1.0);
        let far = circle_points(Pos2::new(500.0, 500.0), 1.0, 8);
        assert!(clip_convex(&far, &sq).is_empty());
        // reversed winding gives the same result
        let rev: Vec<Pos2> = sq.iter().rev().copied().collect();
        assert!((signed_area(&clip_convex(&big, &rev)).abs() - 100.0).abs() < 1.0);
        assert!(clip_convex(&[], &sq).is_empty());
    }
}
