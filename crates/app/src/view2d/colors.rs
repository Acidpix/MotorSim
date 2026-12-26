//! Colour maps used by the 2D views. All maps are NaN-safe (a non-finite input gives the first stop).

use eframe::egui::Color32;

/// Linear interpolation between two colours (`t` clamped to 0..1, NaN gives `a`).
pub fn lerp_color(a: Color32, b: Color32, t: f64) -> Color32 {
    let t = if t.is_finite() { t.clamp(0.0, 1.0) as f32 } else { 0.0 };
    let m = |x: u8, y: u8| (x as f32 + (y as f32 - x as f32) * t).round().clamp(0.0, 255.0) as u8;
    Color32::from_rgb(m(a.r(), b.r()), m(a.g(), b.g()), m(a.b(), b.b()))
}

/// Piecewise-linear gradient over `(position, rgb)` stops sorted by position.
pub fn gradient(stops: &[(f64, [u8; 3])], x: f64) -> Color32 {
    let c = |s: [u8; 3]| Color32::from_rgb(s[0], s[1], s[2]);
    let Some(first) = stops.first() else { return Color32::GRAY };
    if !x.is_finite() || x <= first.0 {
        return c(first.1);
    }
    for w in stops.windows(2) {
        if x <= w[1].0 {
            let span = (w[1].0 - w[0].0).max(1e-12);
            return lerp_color(c(w[0].1), c(w[1].1), (x - w[0].0) / span);
        }
    }
    c(stops[stops.len() - 1].1)
}

/// Gas temperature map: 250 K blue to 2800 K white-yellow.
pub fn temperature_color(t_k: f64) -> Color32 {
    gradient(
        &[
            (250.0, [30, 50, 200]),
            (500.0, [30, 170, 220]),
            (900.0, [60, 200, 90]),
            (1400.0, [240, 210, 40]),
            (2000.0, [240, 100, 30]),
            (2800.0, [255, 250, 190]),
        ],
        t_k,
    )
}

/// Pressure map on a log scale between 0.2 and 80 bar.
pub fn pressure_color(p_pa: f64) -> Color32 {
    let bar = p_pa / 1e5;
    let x = if bar.is_finite() && bar > 0.0 { ((bar / 0.2).ln() / (80.0_f64 / 0.2).ln()).clamp(0.0, 1.0) } else { 0.0 };
    gradient(&[(0.0, [40, 30, 110]), (0.25, [40, 130, 200]), (0.5, [70, 200, 120]), (0.75, [250, 220, 60]), (1.0, [230, 50, 40])], x)
}

/// Diverging pressure map relative to 1 atm: blue below, light grey at atmospheric, red above.
pub fn pressure_diverging(p_pa: f64, half_range_pa: f64) -> Color32 {
    let x = if p_pa.is_finite() && half_range_pa > 0.0 { ((p_pa - 101_325.0) / half_range_pa).clamp(-1.0, 1.0) } else { 0.0 };
    gradient(&[(-1.0, [20, 50, 220]), (-0.4, [90, 150, 240]), (0.0, [225, 225, 225]), (0.4, [245, 140, 90]), (1.0, [200, 20, 20])], x)
}

/// Ends of the wall temperature map: 20 to 900 °C, from a cold engine to the exhaust at full load.
pub const WALL_RANGE_K: (f64, f64) = (293.15, 1173.15);

/// Wall temperature map over [`WALL_RANGE_K`].
pub fn wall_color(t_k: f64) -> Color32 {
    gradient(&[(WALL_RANGE_K.0, [50, 80, 200]), (450.0, [60, 170, 170]), (600.0, [100, 200, 90]), (850.0, [240, 200, 50]), (WALL_RANGE_K.1, [230, 50, 40])], t_k)
}

/// Gas composition: fresh air blue, fuel vapour tints it orange, burned gas red-brown.
pub fn composition_color(y_burned: f64, y_fuel: f64) -> Color32 {
    let fresh = Color32::from_rgb(140, 195, 235);
    let fuel = Color32::from_rgb(240, 200, 60);
    let burned = Color32::from_rgb(200, 60, 45);
    let base = lerp_color(fresh, fuel, y_fuel * 8.0);
    lerp_color(base, burned, y_burned)
}

/// Gas colour for the selected mode; `diverging_half_range` switches the pressure map to the
/// diverging one around 1 atm (used for ducts).
pub fn gas_color(mode: super::ColorBy, p: f64, t: f64, y_burned: f64, y_fuel: f64, diverging_half_range: Option<f64>) -> Color32 {
    match mode {
        super::ColorBy::Temperature => temperature_color(t),
        super::ColorBy::Pressure => match diverging_half_range {
            Some(r) => pressure_diverging(p, r),
            None => pressure_color(p),
        },
        super::ColorBy::Composition => composition_color(y_burned, y_fuel),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn temperature_endpoints_and_nan() {
        assert_eq!(temperature_color(100.0), Color32::from_rgb(30, 50, 200));
        assert_eq!(temperature_color(250.0), Color32::from_rgb(30, 50, 200));
        assert_eq!(temperature_color(5000.0), Color32::from_rgb(255, 250, 190));
        assert_eq!(temperature_color(f64::NAN), Color32::from_rgb(30, 50, 200));
        let mid = temperature_color(1400.0);
        assert_eq!(mid, Color32::from_rgb(240, 210, 40));
    }

    #[test]
    fn pressure_log_scale() {
        assert_eq!(pressure_color(0.2e5), Color32::from_rgb(40, 30, 110));
        assert_eq!(pressure_color(80e5), Color32::from_rgb(230, 50, 40));
        assert_eq!(pressure_color(-1.0), Color32::from_rgb(40, 30, 110));
        // geometric middle (4 bar) is the middle stop
        assert_eq!(pressure_color(4e5), Color32::from_rgb(70, 200, 120));
        assert_eq!(pressure_color(f64::NAN), Color32::from_rgb(40, 30, 110));
    }

    #[test]
    fn diverging_is_neutral_at_atm() {
        assert_eq!(pressure_diverging(101_325.0, 50_000.0), Color32::from_rgb(225, 225, 225));
        let lo = pressure_diverging(0.0, 50_000.0);
        let hi = pressure_diverging(300_000.0, 50_000.0);
        assert!(lo.b() > lo.r());
        assert!(hi.r() > hi.b());
        assert_eq!(pressure_diverging(f64::NAN, 1.0), Color32::from_rgb(225, 225, 225));
    }

    #[test]
    fn wall_and_composition() {
        assert_eq!(wall_color(WALL_RANGE_K.0), Color32::from_rgb(50, 80, 200));
        assert_eq!(wall_color(2000.0), Color32::from_rgb(230, 50, 40));
        assert_eq!(composition_color(1.0, 0.0), Color32::from_rgb(200, 60, 45));
        assert_eq!(composition_color(0.0, 0.0), Color32::from_rgb(140, 195, 235));
        let _ = composition_color(f64::NAN, f64::NAN);
    }

    #[test]
    fn lerp_clamps() {
        let a = Color32::from_rgb(0, 0, 0);
        let b = Color32::from_rgb(200, 100, 50);
        assert_eq!(lerp_color(a, b, 2.0), b);
        assert_eq!(lerp_color(a, b, -1.0), a);
        assert_eq!(lerp_color(a, b, 0.5), Color32::from_rgb(100, 50, 25));
    }
}
