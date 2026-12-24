//! Autoignition delay of iso-octane/air at duct conditions (about 1 atm, 900–1500 K) [SE].
//!
//! The knock correlation of Douaud and Eyzat ([`super::knock`]) was fitted to end-gas conditions
//! (tens of atmospheres, 700–1000 K); the exhaust and intake ducts are near 1 atm. No published
//! correlation for that range was found, so this one is a least-squares fit, made for this project,
//! of the shock-tube measurements of the Stanford Fundamental Kinetics Database (Davidson, Hanson et
//! al., <https://stacks.stanford.edu/file/druid:kb621cw6967/FKDUSTM%20Full%20Database.pdf>), iso-octane
//! sets of:
//! * Davidson, Oehlschlaeger, Herbon, Hanson, Proc. Combust. Inst. 29 (2002) 1295 and Oehlschlaeger
//!   et al., Int. J. Chem. Kinet. 36 (2004) 67 (argon, 1.1–8.2 atm, 1177–2009 K, φ 0.25–2);
//! * Davidson, Gauthier, Hanson, Proc. Combust. Inst. 30 (2005) 1175 (air, 15–59 atm);
//! * Vasu, Davidson, Hanson, ISSW25 (2005) (air, φ = 0.25, 21–51 atm);
//! * Li, Campos, Davidson, Hanson, Fuel 118 (2014) 398 (argon, 4 % O₂, 1.4–3.1 atm).
//!
//! Points at or above 1000 K (160 of 167): `τ = A p^a φ^b X_O2^c exp(T_a/T)`, p in atm, with
//! `A = 9.292e-10 s`, `a = −0.853`, `b = 0.247`, `c = −0.523`, `T_a = 17 361 K`. Scatter of ln τ about
//! the fit: 0.47 rms (a factor 1.6), at most 1.42. Range of the data: 1000–2009 K, 1.1–59 atm,
//! φ 0.25–2, O₂ mole fraction 0.125–21 %. Below 1000 K the fit is extrapolated (two-stage ignition and
//! the negative-temperature-coefficient region are not represented **[S]**). The fit script and its
//! data are in `docs/data/isooctane_ignition_fit.py`.

/// Standard atmosphere, Pa.
const P_STD: f64 = 101_325.0;
/// Pre-exponential factor, s.
const A: f64 = 9.292e-10;
/// Pressure exponent.
const P_EXP: f64 = -0.853;
/// Equivalence-ratio exponent.
const PHI_EXP: f64 = 0.247;
/// O₂ mole-fraction exponent.
const O2_EXP: f64 = -0.523;
/// Activation temperature, K.
const T_ACT: f64 = 17_361.0;

/// Autoignition delay (s) of iso-octane/air/diluent at pressure `p` (Pa), temperature `t` (K),
/// equivalence ratio `phi` and O₂ mole fraction `x_o2`. Infinite without fuel or oxygen.
pub fn duct_ignition_delay(p: f64, t: f64, phi: f64, x_o2: f64) -> f64 {
    if phi <= 0.0 || x_o2 <= 0.0 || p <= 0.0 || t <= 0.0 {
        return f64::INFINITY;
    }
    A * (p / P_STD).powf(P_EXP) * phi.powf(PHI_EXP) * x_o2.powf(O2_EXP) * (T_ACT / t).exp()
}

/// [`duct_ignition_delay`] of four states with `phi`, `x_o2`, `p` and `t` positive, the powers merged into
/// one exponential.
#[inline]
pub fn duct_ignition_delay_x4(p: wide::f64x4, t: wide::f64x4, phi: wide::f64x4, x_o2: wide::f64x4) -> wide::f64x4 {
    let k = wide::f64x4::splat;
    let e = k(P_EXP) * (p * k(1.0 / P_STD)).ln() + k(PHI_EXP) * phi.ln() + k(O2_EXP) * x_o2.ln() + k(T_ACT) / t;
    k(A) * e.exp()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reproduces_measured_points_within_the_scatter() {
        // Davidson et al. 2002, argon: 1467 K, 1.44 atm, φ = 1, 1.25 % O₂, 1454 µs.
        let t = duct_ignition_delay(1.44 * P_STD, 1467.0, 1.0, 0.0125);
        assert!((t / 1454e-6).ln().abs() < 0.6, "{t}");
        // Vasu et al. 2005, air: 1144 K, 45.5 atm, φ = 0.25, 294 µs.
        let t = duct_ignition_delay(45.5 * P_STD, 1144.0, 0.25, 0.209);
        assert!((t / 294e-6).ln().abs() < 0.6, "{t}");
    }

    #[test]
    fn four_delays_match_the_scalar_formula() {
        use wide::f64x4;
        let k = f64x4::splat;
        for (p, t, phi, x) in [(1e5, 700.0, 1.0, 1e-3), (2.5e5, 1100.0, 0.7, 0.2), (8e4, 2300.0, 3.5, 1e-6)] {
            let (a, b) = (duct_ignition_delay_x4(k(p), k(t), k(phi), k(x)).to_array(), duct_ignition_delay(p, t, phi, x));
            assert!(a.iter().all(|a| (a / b - 1.0).abs() < 1e-11), "{a:?} {b}");
        }
    }

    #[test]
    fn delay_falls_with_temperature_and_rises_without_oxygen() {
        let a = duct_ignition_delay(P_STD, 1000.0, 1.0, 0.21);
        let b = duct_ignition_delay(P_STD, 1200.0, 1.0, 0.21);
        assert!(b < a / 10.0);
        assert!(duct_ignition_delay(P_STD, 1200.0, 1.0, 0.05) > b);
        assert!(duct_ignition_delay(P_STD, 1200.0, 1.0, 0.0).is_infinite());
    }
}
