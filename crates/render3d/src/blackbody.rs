//! Thermal emission of hot surfaces: Planck's law integrated against the CIE 1931 colour-matching
//! functions, giving linear sRGB in absolute luminance units (the Y of the result is the
//! luminance in cd/m²). Every colour the renderers produce uses these units, so a glowing exhaust
//! is as bright relative to the lighting as it would be in reality.

use std::sync::OnceLock;

/// Planck constant, J·s (SI 2019 exact value).
const H: f64 = 6.626_070_15e-34;
/// Speed of light, m/s (exact).
const C: f64 = 299_792_458.0;
/// Boltzmann constant, J/K (SI 2019 exact value).
const KB: f64 = 1.380_649e-23;
/// Maximum luminous efficacy of radiation, lm/W (CIE; definition of the candela, 683 lm/W at
/// 540 THz).
const KM: f64 = 683.0;

/// Piecewise Gaussian of Wyman, Sloan and Shirley (2013).
fn g(l: f64, mu: f64, s1: f64, s2: f64) -> f64 {
    let s = if l < mu { s1 } else { s2 };
    (-0.5 * ((l - mu) / s).powi(2)).exp()
}

/// CIE 1931 2° colour-matching functions at wavelength `l` (nm), multi-lobe fit of C. Wyman,
/// P.-P. Sloan, P. Shirley, "Simple analytic approximations to the CIE XYZ color matching
/// functions", JCGT 2(2), 2013 (equation 2; error below the spread between CIE tables).
pub fn cie_xyz(l: f64) -> [f64; 3] {
    let x = 1.056 * g(l, 599.8, 37.9, 31.0) + 0.362 * g(l, 442.0, 16.0, 26.7) - 0.065 * g(l, 501.1, 20.4, 26.2);
    let y = 0.821 * g(l, 568.8, 46.9, 40.5) + 0.286 * g(l, 530.9, 16.3, 31.1);
    let z = 1.217 * g(l, 437.0, 11.8, 36.0) + 0.681 * g(l, 459.0, 26.0, 13.8);
    [x, y, z]
}

/// Spectral radiance of a black body (Planck), W·sr⁻¹·m⁻³, wavelength in m.
pub fn planck(lambda_m: f64, t_k: f64) -> f64 {
    let a = H * C / (lambda_m * KB * t_k);
    if a > 700.0 {
        return 0.0;
    }
    2.0 * H * C * C / lambda_m.powi(5) / a.exp_m1()
}

/// Tristimulus XYZ of a black body at `t_k`, photometric units (Y in cd/m²).
pub fn blackbody_xyz(t_k: f64) -> [f64; 3] {
    let mut s = [0.0; 3];
    // 360–830 nm, the range of the CIE tables, in 1 nm steps.
    for l in 360..=830 {
        let l = l as f64;
        let e = planck(l * 1e-9, t_k) * 1e-9; // per nm
        let c = cie_xyz(l);
        for k in 0..3 {
            s[k] += KM * e * c[k];
        }
    }
    s
}

/// CIE XYZ to linear sRGB (IEC 61966-2-1:1999, D65 white).
pub fn xyz_to_linear_srgb(xyz: [f64; 3]) -> [f64; 3] {
    let [x, y, z] = xyz;
    [
        3.2406 * x - 1.5372 * y - 0.4986 * z,
        -0.9689 * x + 1.8758 * y + 0.0415 * z,
        0.0557 * x - 0.2040 * y + 1.0570 * z,
    ]
}

/// Table range and step, K.
const T_MIN: f64 = 500.0;
const T_MAX: f64 = 4000.0;
const T_STEP: f64 = 10.0;

fn table() -> &'static [[f32; 3]] {
    static TABLE: OnceLock<Vec<[f32; 3]>> = OnceLock::new();
    TABLE.get_or_init(|| {
        let n = ((T_MAX - T_MIN) / T_STEP) as usize + 1;
        (0..n)
            .map(|i| {
                let rgb = xyz_to_linear_srgb(blackbody_xyz(T_MIN + i as f64 * T_STEP));
                // Out-of-gamut (negative) components clipped [S]: a deep-red black body lies outside
                // the sRGB gamut.
                rgb.map(|v| v.max(0.0) as f32)
            })
            .collect()
    })
}

/// Emitted radiance of a grey surface of emissivity `emissivity` at `t_k`, as linear sRGB whose Y
/// is the luminance in cd/m² (grey-body assumption: emissivity independent of wavelength [S]).
/// Below 500 K the visible emission is negligible (under 10⁻¹² cd/m²) and zero is returned.
pub fn emission_rgb(t_k: f64, emissivity: f64) -> [f32; 3] {
    if !t_k.is_finite() || t_k < T_MIN || emissivity.is_nan() || emissivity <= 0.0 {
        return [0.0; 3];
    }
    let tab = table();
    let x = ((t_k.min(T_MAX) - T_MIN) / T_STEP).max(0.0);
    let i = (x as usize).min(tab.len() - 2);
    let f = (x - i as f64) as f32;
    let (a, b) = (tab[i], tab[i + 1]);
    // The radiance varies over many decades: interpolate the logarithm.
    let lerp = |u: f32, v: f32| if u > 0.0 && v > 0.0 { (u.ln() * (1.0 - f) + v.ln() * f).exp() } else { u * (1.0 - f) + v * f };
    let e = emissivity.clamp(0.0, 1.0) as f32;
    [lerp(a[0], b[0]) * e, lerp(a[1], b[1]) * e, lerp(a[2], b[2]) * e]
}

/// Luminance (cd/m²) of linear sRGB in the renderer units.
pub fn luminance(rgb: [f32; 3]) -> f32 {
    0.2126 * rgb[0] + 0.7152 * rgb[1] + 0.0722 * rgb[2]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn platinum_point_luminance_matches_the_old_candela() {
        // Until 1979 the candela was defined as 1/60 of the luminance of 1 cm² of a black body at
        // the freezing point of platinum (2045 K on the scale of the time): 6.0e5 cd/m².
        let y = blackbody_xyz(2045.0)[1];
        assert!((y / 6.0e5 - 1.0).abs() < 0.06, "{y}");
    }

    #[test]
    fn colour_matching_functions_peak_where_the_cie_tables_do() {
        // ȳ peaks at 555 nm with value 1.0 (CIE 1931 tables).
        let (mut best, mut at) = (0.0, 0.0);
        for l in 400..700 {
            let y = cie_xyz(l as f64)[1];
            if y > best {
                best = y;
                at = l as f64;
            }
        }
        assert!((at - 555.0).abs() <= 4.0 && (best - 1.0).abs() < 0.03, "{at} {best}");
    }

    #[test]
    fn hot_metal_glows_red_then_white() {
        let r = emission_rgb(900.0, 1.0);
        assert!(r[0] > 0.0 && r[0] > 5.0 * r[1], "{r:?}");
        let w = emission_rgb(3000.0, 1.0);
        assert!(w[2] > 0.1 * w[0], "{w:?}");
        // Monotonic in temperature, proportional to emissivity, nothing at engine-cold temperatures.
        assert!(luminance(emission_rgb(1000.0, 1.0)) > luminance(emission_rgb(900.0, 1.0)));
        let h = emission_rgb(1000.0, 0.5);
        assert!((luminance(h) * 2.0 / luminance(emission_rgb(1000.0, 1.0)) - 1.0).abs() < 1e-5);
        assert_eq!(emission_rgb(400.0, 1.0), [0.0; 3]);
        assert_eq!(emission_rgb(f64::NAN, 1.0), [0.0; 3]);
    }

    #[test]
    fn table_interpolation_tracks_the_integral() {
        for t in [812.0, 1234.0, 1777.0] {
            let exact = blackbody_xyz(t)[1];
            let rgb = emission_rgb(t, 1.0);
            assert!((luminance(rgb) as f64 / exact - 1.0).abs() < 0.03, "{t}: {} vs {exact}", luminance(rgb));
        }
    }
}
