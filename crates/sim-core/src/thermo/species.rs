//! Species thermodynamic data.
//!
//! * N₂, O₂, CO₂, H₂O: NASA 7-coefficient polynomials as distributed with GRI-Mech 3.0
//!   (G.P. Smith et al., `thermo30.dat`, 1999), which follow the format of McBride, Zehe & Gordon,
//!   NASA TP-2002-211556. Enthalpies are **absolute** (include the enthalpy of formation at 298.15 K).
//! * Fuel vapours: Heywood 1988, Table D.4 curve fits (cal/(mol·K), t = T/1000 K), used only for the
//!   *sensible* part; the enthalpy of formation is anchored on the lower heating value given in the
//!   preset (see [`crate::thermo::mixture`]), so the energy released by combustion is exactly the LHV.

/// Universal gas constant, J/(kmol·K) (CODATA 2018, exact since the 2019 SI redefinition).
pub const R_UNIVERSAL: f64 = 8_314.462_618;
/// Reference temperature of standard formation enthalpies, K.
pub const T_REF: f64 = 298.15;
/// Reference pressure of standard entropies, Pa (1 bar, NASA convention).
pub const P_REF: f64 = 1.0e5;

/// Standard atomic weights, kg/kmol (IUPAC 2021 conventional values).
pub mod atomic_mass {
    /// Carbon.
    pub const C: f64 = 12.011;
    /// Hydrogen.
    pub const H: f64 = 1.008;
    /// Oxygen.
    pub const O: f64 = 15.999;
    /// Nitrogen.
    pub const N: f64 = 14.007;
}

/// A NASA 7-coefficient polynomial pair (dimensionless, molar basis).
///
/// cp/R = a1 + a2 T + a3 T² + a4 T³ + a5 T⁴ ; h/(RT) = a1 + a2 T/2 + … + a5 T⁴/5 + a6/T ;
/// s°/R = a1 ln T + a2 T + a3 T²/2 + a4 T³/3 + a5 T⁴/4 + a7.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Nasa7 {
    /// Temperature separating the low and high ranges, K.
    pub t_mid: f64,
    /// Coefficients valid below `t_mid`.
    pub low: [f64; 7],
    /// Coefficients valid above `t_mid`.
    pub high: [f64; 7],
}

impl Nasa7 {
    /// Linear combination Σ wᵢ·polyᵢ (all polynomials must share `t_mid`). Mole-weighted sums give
    /// the molar polynomial of a fixed-composition mixture.
    pub fn combine(parts: &[(f64, Nasa7)]) -> Nasa7 {
        let t_mid = parts[0].1.t_mid;
        let mut low = [0.0; 7];
        let mut high = [0.0; 7];
        for (w, p) in parts {
            assert!((p.t_mid - t_mid).abs() < 1e-9, "NASA polynomials must share t_mid to be combined");
            for k in 0..7 {
                low[k] += w * p.low[k];
                high[k] += w * p.high[k];
            }
        }
        Nasa7 { t_mid, low, high }
    }

    #[inline]
    fn coeffs(&self, t: f64) -> &[f64; 7] {
        if t < self.t_mid { &self.low } else { &self.high }
    }

    /// cp/R.
    #[inline]
    pub fn cp_r(&self, t: f64) -> f64 {
        let a = self.coeffs(t);
        a[0] + t * (a[1] + t * (a[2] + t * (a[3] + t * a[4])))
    }

    /// h/R (K), absolute.
    #[inline]
    pub fn h_r(&self, t: f64) -> f64 {
        let a = self.coeffs(t);
        t * (a[0] + t * (a[1] / 2.0 + t * (a[2] / 3.0 + t * (a[3] / 4.0 + t * a[4] / 5.0)))) + a[5]
    }

    /// s°/R at the reference pressure.
    #[inline]
    pub fn s_r(&self, t: f64) -> f64 {
        let a = self.coeffs(t);
        a[0] * t.ln() + t * (a[1] + t * (a[2] / 2.0 + t * (a[3] / 3.0 + t * a[4] / 4.0))) + a[6]
    }
}

/// Molecular nitrogen, GRI-Mech 3.0 (300–1000–5000 K).
pub const N2: Nasa7 = Nasa7 {
    t_mid: 1000.0,
    low: [3.298677, 1.4082404e-3, -3.963222e-6, 5.641515e-9, -2.444854e-12, -1020.8999, 3.950372],
    high: [2.92664, 1.4879768e-3, -5.68476e-7, 1.0097038e-10, -6.753351e-15, -922.7977, 5.980528],
};
/// Molecular oxygen, GRI-Mech 3.0 (200–1000–3500 K).
pub const O2: Nasa7 = Nasa7 {
    t_mid: 1000.0,
    low: [3.78245636, -2.99673416e-3, 9.84730201e-6, -9.68129509e-9, 3.24372837e-12, -1063.94356, 3.65767573],
    high: [3.28253784, 1.48308754e-3, -7.57966669e-7, 2.09470555e-10, -2.16717794e-14, -1088.45772, 5.45323129],
};
/// Carbon dioxide, GRI-Mech 3.0 (200–1000–3500 K).
pub const CO2: Nasa7 = Nasa7 {
    t_mid: 1000.0,
    low: [2.35677352, 8.98459677e-3, -7.12356269e-6, 2.45919022e-9, -1.43699548e-13, -48371.9697, 9.90105222],
    high: [3.85746029, 4.41437026e-3, -2.21481404e-6, 5.23490188e-10, -4.72084164e-14, -48759.166, 2.27163806],
};
/// Water vapour, GRI-Mech 3.0 (200–1000–3500 K).
pub const H2O: Nasa7 = Nasa7 {
    t_mid: 1000.0,
    low: [4.19864056, -2.0364341e-3, 6.52040211e-6, -5.48797062e-9, 1.77197817e-12, -30293.7267, -0.849032208],
    high: [3.03399249, 2.17691804e-3, -1.64072518e-7, -9.7041987e-11, 1.68200992e-14, -30004.2971, 4.9667701],
};

/// Carbon monoxide, GRI-Mech 3.0 (200–1000–3500 K).
pub const CO: Nasa7 = Nasa7 {
    t_mid: 1000.0,
    low: [3.57953347, -6.1035368e-4, 1.01681433e-6, 9.07005884e-10, -9.04424499e-13, -14344.086, 3.50840928],
    high: [2.71518561, 2.06252743e-3, -9.98825771e-7, 2.30053008e-10, -2.03647716e-14, -14151.8724, 7.81868772],
};
/// Hydrogen, GRI-Mech 3.0 (200–1000–3500 K).
pub const H2: Nasa7 = Nasa7 {
    t_mid: 1000.0,
    low: [2.34433112, 7.98052075e-3, -1.9478151e-5, 2.01572094e-8, -7.37611761e-12, -917.935173, 0.683010238],
    high: [3.3372792, -4.94024731e-5, 4.99456778e-7, -1.79566394e-10, 2.00255376e-14, -950.158922, -3.20502331],
};
/// Hydroxyl, GRI-Mech 3.0 (200–1000–3500 K).
pub const OH: Nasa7 = Nasa7 {
    t_mid: 1000.0,
    low: [3.99201543, -2.40131752e-3, 4.61793841e-6, -3.88113333e-9, 1.3641147e-12, 3615.08056, -0.103925458],
    high: [3.09288767, 5.48429716e-4, 1.26505228e-7, -8.79461556e-11, 1.17412376e-14, 3858.657, 4.4766961],
};
/// Atomic oxygen, GRI-Mech 3.0 (200–1000–3500 K).
pub const O: Nasa7 = Nasa7 {
    t_mid: 1000.0,
    low: [3.1682671, -3.27931884e-3, 6.64306396e-6, -6.12806624e-9, 2.11265971e-12, 29122.2592, 2.05193346],
    high: [2.56942078, -8.59741137e-5, 4.19484589e-8, -1.00177799e-11, 1.22833691e-15, 29217.5791, 4.78433864],
};
/// Atomic hydrogen, GRI-Mech 3.0 (200–1000–3500 K).
pub const H: Nasa7 = Nasa7 {
    t_mid: 1000.0,
    low: [2.5, 7.05332819e-13, -1.99591964e-15, 2.30081632e-18, -9.27732332e-22, 25473.6599, -0.446682853],
    high: [2.50000001, -2.30842973e-11, 1.61561948e-14, -4.73515235e-18, 4.98197357e-22, 25473.6599, -0.446682914],
};
/// Nitric oxide, GRI-Mech 3.0 (200–1000–6000 K).
pub const NO: Nasa7 = Nasa7 {
    t_mid: 1000.0,
    low: [4.2184763, -4.638976e-3, 1.1041022e-5, -9.3361354e-9, 2.803577e-12, 9844.623, 2.2808464],
    high: [3.2606056, 1.1911043e-3, -4.2917048e-7, 6.9457669e-11, -4.0336099e-15, 9920.9746, 6.3693027],
};

/// Molar masses, kg/kmol, from [`atomic_mass`].
pub mod molar_mass {
    use super::atomic_mass::*;
    /// N₂.
    pub const N2: f64 = 2.0 * N;
    /// O₂.
    pub const O2: f64 = 2.0 * O;
    /// CO₂.
    pub const CO2: f64 = C + 2.0 * O;
    /// H₂O.
    pub const H2O: f64 = 2.0 * H + O;
    /// CO.
    pub const CO: f64 = C + O;
    /// H₂.
    pub const H2: f64 = 2.0 * H;
    /// OH.
    pub const OH: f64 = O + H;
    /// NO.
    pub const NO: f64 = N + O;
}

/// Molar ratio N₂/O₂ in air: 0.79/0.21, argon counted as nitrogen **[S]** (Heywood 1988, §3.3).
pub const AIR_N2_PER_O2: f64 = 0.79 / 0.21;

/// Heywood-type fuel-vapour specific heat fit: c̃p [cal/(mol·K)] = A1 + A2 t + A3 t² + A4 t³ + A5/t²,
/// t = T/1000 K (Heywood 1988, Table D.4). Outside `[t_min, t_max]` cp is held constant **[S]**.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FuelCpFit {
    /// A1..A5.
    pub a: [f64; 5],
    /// Lower validity bound, K.
    pub t_min: f64,
    /// Upper validity bound, K.
    pub t_max: f64,
}

/// Thermochemical calorie, J (exact by definition).
const CAL: f64 = 4.184;

impl FuelCpFit {
    /// Molar cp, J/(kmol·K).
    pub fn cp_molar(&self, t: f64) -> f64 {
        let t = t.clamp(self.t_min, self.t_max) / 1000.0;
        let a = &self.a;
        (a[0] + t * (a[1] + t * (a[2] + t * a[3])) + a[4] / (t * t)) * CAL * 1000.0
    }

    /// Antiderivative of the molar cp in T within the fit range, J/kmol (arbitrary constant).
    fn h_prim(&self, t: f64) -> f64 {
        let x = t / 1000.0;
        let a = &self.a;
        // ∫cp dT = 1000 ∫cp dt
        1000.0 * (a[0] * x + a[1] * x * x / 2.0 + a[2] * x.powi(3) / 3.0 + a[3] * x.powi(4) / 4.0 - a[4] / x) * CAL * 1000.0
    }

    /// Sensible molar enthalpy h(T) − h(T_REF), J/kmol, with constant-cp extension outside the range.
    pub fn dh_molar(&self, t: f64) -> f64 {
        let tc = t.clamp(self.t_min, self.t_max);
        let t0 = T_REF.clamp(self.t_min, self.t_max);
        let mut h = self.h_prim(tc) - self.h_prim(t0);
        h += self.cp_molar(self.t_min) * ((t.min(self.t_min)) - T_REF.min(self.t_min));
        if t > self.t_max {
            h += self.cp_molar(self.t_max) * (t - self.t_max);
        }
        h
    }

    /// ∫ cp/T dT from T_REF to T, J/(kmol·K), with constant-cp extension outside the range.
    pub fn ds_molar(&self, t: f64) -> f64 {
        let prim = |x: f64| {
            let x = x / 1000.0;
            let a = &self.a;
            (a[0] * x.ln() + a[1] * x + a[2] * x * x / 2.0 + a[3] * x.powi(3) / 3.0 - a[4] / (2.0 * x * x)) * CAL * 1000.0
        };
        let tc = t.clamp(self.t_min, self.t_max);
        let t0 = T_REF.clamp(self.t_min, self.t_max);
        let mut s = prim(tc) - prim(t0);
        s += self.cp_molar(self.t_min) * (t.min(self.t_min) / T_REF.min(self.t_min)).ln();
        if t > self.t_max {
            s += self.cp_molar(self.t_max) * (t / self.t_max).ln();
        }
        s
    }
}

/// Iso-octane (C₈H₁₈) vapour, Heywood 1988 Table D.4 (values to verify against the table;
/// checked here against c̃p(298 K) ≈ 188.6 J/(mol·K), NIST WebBook ≈ 188.9 J/(mol·K)).
pub const ISOOCTANE_CP: FuelCpFit = FuelCpFit {
    a: [-0.55313, 181.62, -97.787, 20.402, -0.03095],
    t_min: 300.0,  // Heywood Table D.4 validity range 300–1500 K (to verify)
    t_max: 1500.0,
};

/// Ethanol vapour: least-squares fit of the Heywood form to the ideal-gas table of the NIST Chemistry WebBook
/// (Thermodynamics Research Center, 1997), 13 points from 300 to 1500 K; largest deviation 0.25 %.
pub const ETHANOL_CP: FuelCpFit = FuelCpFit { a: [0.07224, 60.3348, -33.68258, 7.38667, 0.02732], t_min: 300.0, t_max: 1500.0 };

/// Methanol vapour: same fit and source as [`ETHANOL_CP`]; largest deviation 0.14 %.
pub const METHANOL_CP: FuelCpFit = FuelCpFit { a: [-0.70611, 37.50973, -19.57985, 4.04234, 0.14937], t_min: 300.0, t_max: 1500.0 };

/// Propane vapour: same fit, NIST Chemistry WebBook table of Chao 1973; largest deviation 0.19 %.
pub const PROPANE_CP: FuelCpFit = FuelCpFit { a: [-1.95171, 75.08601, -39.62025, 8.21026, 0.03896], t_min: 300.0, t_max: 1500.0 };

/// Gasoline vapour C₈.₂₆H₁₅.₅ (Heywood 1988, Table D.4; coefficients to verify against the table).
pub const GASOLINE_CP: FuelCpFit = FuelCpFit { a: [-24.078, 256.63, -201.68, 64.750, 0.5808], t_min: 300.0, t_max: 1500.0 };

/// n-Dodecane (C₁₂H₂₆) vapour, diesel surrogate: least-squares fit of the Heywood form to the NASA
/// polynomials of the Goos–Burcat–Ruscic thermochemical database (Burcat & Ruscic, ANL-05/20; entry
/// "N-C12H26 DODECANE", TRC data to 1000 K, Wilhoit extrapolation) over 300–1500 K; largest deviation
/// 1.3 % (fit script in the architecture notes, §31).
pub const NDODECANE_CP: FuelCpFit = FuelCpFit {
    a: [-23.89593, 351.38159, -236.26967, 59.48105, 0.36951],
    t_min: 300.0,
    t_max: 1500.0,
};

#[cfg(test)]
mod tests {
    use super::*;

    fn cp_molar(p: &Nasa7, t: f64) -> f64 {
        p.cp_r(t) * R_UNIVERSAL / 1000.0 // J/(mol·K)
    }

    #[test]
    fn cp_at_298_matches_janaf() {
        // JANAF tables (Chase 1998), cp at 298.15 K in J/(mol·K).
        for (p, cp) in [(&N2, 29.124), (&O2, 29.376), (&CO2, 37.135), (&H2O, 33.588)] {
            assert!((cp_molar(p, 298.15) - cp).abs() < 0.1, "{cp}");
        }
    }

    #[test]
    fn formation_enthalpies() {
        // JANAF: Δh_f(298.15 K) CO2 = −393.522 kJ/mol, H2O(g) = −241.826 kJ/mol, N2/O2 = 0.
        let h = |p: &Nasa7| p.h_r(298.15) * R_UNIVERSAL / 1e6; // kJ/mol
        assert!((h(&CO2) + 393.522).abs() < 0.1);
        assert!((h(&H2O) + 241.826).abs() < 0.1);
        assert!(h(&N2).abs() < 0.1 && h(&O2).abs() < 0.1);
    }

    #[test]
    fn continuity_at_t_mid() {
        for p in [&N2, &O2, &CO2, &H2O] {
            let (a, b) = (p.cp_r(999.999_999), p.cp_r(1000.0));
            assert!((a - b).abs() < 2e-3 * a);
            let (a, b) = (p.h_r(999.999_999), p.h_r(1000.0));
            assert!((a - b).abs() < 2e-3 * a.abs().max(1000.0));
        }
    }

    #[test]
    fn ndodecane_fit_matches_burcat() {
        // Burcat NASA low-range polynomial at 298.15 K and 500 K (cp/R) → 278.3 and 424.7 J/(mol·K).
        let lo = [2.13264480E+01, -3.86394002E-02, 3.99476113E-04, -5.06681097E-07, 2.00697878E-10];
        let cp = |t: f64| R_UNIVERSAL / 1000.0 * (lo[0] + t * (lo[1] + t * (lo[2] + t * (lo[3] + t * lo[4]))));
        for t in [300.0, 500.0, 800.0] {
            let fit = NDODECANE_CP.cp_molar(t) / 1000.0;
            assert!((fit / cp(t) - 1.0).abs() < 0.0135, "{t}: {fit} vs {}", cp(t));
        }
    }

    #[test]
    fn isooctane_fit() {
        assert!((ISOOCTANE_CP.cp_molar(298.15) / 1000.0 - 188.6).abs() < 2.0);
        // Enthalpy is the integral of cp (numerical check).
        let (t1, t2) = (400.0, 900.0);
        let n = 2000;
        let num: f64 = (0..n)
            .map(|i| ISOOCTANE_CP.cp_molar(t1 + (i as f64 + 0.5) * (t2 - t1) / n as f64))
            .sum::<f64>()
            * (t2 - t1)
            / n as f64;
        let ana = ISOOCTANE_CP.dh_molar(t2) - ISOOCTANE_CP.dh_molar(t1);
        assert!((num - ana).abs() / ana < 1e-6);
    }
}
