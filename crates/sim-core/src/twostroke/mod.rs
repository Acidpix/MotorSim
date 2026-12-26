//! Two-stroke engine components (architecture §11): piston-controlled ports, crankcase pump, reed
//! valve, scavenging model, exhaust power valve.
//!
//! Main source: G.P. Blair, *The Basic Design of Two-Stroke Engines*, SAE, 1990 (cited below as
//! "Blair 1990" with its section, equation or figure).

use std::f64::consts::PI;

use crate::kinematics::SliderCrank;

/// Role of a port in the cylinder wall.
#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum PortKind {
    /// Exhaust port: opened by the piston crown on its way down.
    Exhaust,
    /// Transfer (scavenge) port, crankcase to cylinder: opened by the piston crown.
    Transfer,
    /// Piston-controlled inlet port, intake duct to crankcase: opened by the piston skirt on its
    /// way up.
    Intake,
}

/// A group of identical rectangular ports with rounded corners (Blair 1990, §5.1.1 and Fig. 5.1).
///
/// Positions are distances of the piston crown below TDC (`x_p`, m). Crown-controlled ports
/// (exhaust, transfer) are uncovered from their top edge when `x_p > open_at`; the skirt-controlled
/// inlet port is uncovered from its bottom edge when `x_p < open_at`. The upsweep angle of transfer
/// ports is folded into the effective width, as Blair does (§5.1.1).
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Port {
    /// Role.
    pub kind: PortKind,
    /// Number of identical ports.
    pub count: usize,
    /// Effective width of each port, m.
    pub width: f64,
    /// Full height of each port, m.
    pub height: f64,
    /// Piston position (below TDC) at which the port starts to open, m.
    pub open_at: f64,
    /// Radius of the corners on the edge uncovered first (top for crown-controlled ports), m.
    pub r_lead: f64,
    /// Radius of the corners on the other edge, m.
    pub r_trail: f64,
    /// Discharge coefficient [SE].
    pub cd: f64,
}

/// Area missing from a rectangle corner of radius `r` between the distances `w0` and `w1` from the
/// centre line of the corner circle (`0 ≤ w0 ≤ w1 ≤ r`): `∫ (r − √(r² − w²)) dw`.
fn corner_missing(r: f64, w0: f64, w1: f64) -> f64 {
    if r <= 0.0 || w1 <= w0 {
        return 0.0;
    }
    let g = |w: f64| {
        let w = w.clamp(0.0, r);
        r * w - 0.5 * w * (r * r - w * w).max(0.0).sqrt() - 0.5 * r * r * (w / r).clamp(-1.0, 1.0).asin()
    };
    g(w1) - g(w0)
}

/// Uncovered area of one rectangular port of width `b` and height `h_full` with corner radii
/// `r_lead` (on the edge uncovered first) and `r_trail`, when a height `h` is uncovered.
pub fn rounded_port_area(b: f64, h_full: f64, r_lead: f64, r_trail: f64, h: f64) -> f64 {
    let h = h.clamp(0.0, h_full);
    if h <= 0.0 {
        return 0.0;
    }
    let rl = r_lead.clamp(0.0, 0.5 * b.min(h_full));
    let rt = r_trail.clamp(0.0, 0.5 * b.min(h_full));
    // Leading corners: at depth z below the leading edge, the width lost per corner is
    // r − √(r² − (r − z)²) for z < r (w = r − z).
    let lead = corner_missing(rl, (rl - h).max(0.0), rl);
    // Trailing corners: for z > h_full − rt, w = z − (h_full − rt).
    let trail = corner_missing(rt, 0.0, (h - (h_full - rt)).max(0.0));
    (b * h - 2.0 * (lead + trail)).max(0.0)
}

impl Port {
    /// Builds a port group that opens at crank angle `opens` (rad after TDC) and, unless `height` is
    /// given, is fully open at BDC (crown-controlled) or at TDC (inlet), as in Blair's data (Fig. 5.3).
    #[allow(clippy::too_many_arguments)]
    pub fn from_timing(kin: &SliderCrank, kind: PortKind, count: usize, width: f64, opens: f64, height: Option<f64>, r_lead: f64, r_trail: f64, cd: f64) -> Self {
        let open_at = kin.distance_from_tdc(opens);
        let stroke = kin.stroke.si();
        let full = match kind {
            PortKind::Intake => open_at,
            _ => stroke - open_at,
        };
        Port { kind, count, width, height: height.unwrap_or(full).max(1e-6), open_at, r_lead, r_trail, cd }
    }

    /// Geometric uncovered area of all the ports of the group at the piston position `x_p` (m below
    /// TDC), with the opening edge moved by `edge_shift` (m, positive = later opening; power valve).
    pub fn area(&self, x_p: f64, edge_shift: f64) -> f64 {
        let h = match self.kind {
            PortKind::Intake => self.open_at - x_p,
            _ => x_p - (self.open_at + edge_shift),
        };
        let h_full = match self.kind {
            PortKind::Intake => self.height,
            _ => self.height - edge_shift,
        };
        if h <= 0.0 || h_full <= 0.0 {
            return 0.0;
        }
        self.count as f64 * rounded_port_area(self.width, h_full, self.r_lead, self.r_trail, h)
    }

    /// Effective area `C_D A`, m².
    pub fn effective_area(&self, x_p: f64, edge_shift: f64) -> f64 {
        self.cd * self.area(x_p, edge_shift)
    }
}

/// Crankcase pump volume (architecture §11): `V_cc = V_cc,min + A_p (stroke − x_p)`, with
/// `V_cc,min = V_d / (CCR − 1)` from the crankcase compression ratio CCR.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Crankcase {
    /// Volume at BDC (smallest), m³.
    pub v_min: f64,
}

impl Crankcase {
    /// From the crankcase compression ratio `(V_cc,min + V_d) / V_cc,min`.
    pub fn from_ratio(kin: &SliderCrank, ccr: f64) -> Self {
        Crankcase { v_min: kin.displacement() / (ccr.max(1.01) - 1.0) }
    }

    /// Volume at the local crank angle `theta`, m³.
    pub fn volume(&self, kin: &SliderCrank, theta: f64) -> f64 {
        self.v_min + kin.piston_area() * (kin.stroke.si() - kin.distance_from_tdc(theta))
    }

    /// dV/dθ, m³/rad (the negative of the cylinder's).
    pub fn dvolume_dtheta(&self, kin: &SliderCrank, theta: f64) -> f64 {
        -kin.dvolume_dtheta(theta)
    }
}

/// Reed valve block (Blair 1990, §6.3; Fleck, Blair & Houston, SAE 871654, 1987) [SE].
///
/// Each petal is a uniform cantilever of free length `length`, width `width` and thickness
/// `thickness` loaded by the pressure difference across it. It is reduced to its tip lift `y`, one
/// degree of freedom with the first bending mode: the stiffness of a uniformly loaded cantilever
/// `k = 8 E I / L³` (tip deflection `P W L⁴ / (8 E I)`, Blair 1990 eq. 6.3.10) and the first natural
/// frequency `f₁ = (1.758/π) √(E I / (m′ L⁴))` (Blair 1990 eq. 6.3.7, quoting Fleck et al.), which sets
/// the modal mass `m = k / (2π f₁)²` **[S]**. Lift limited by the seat (0) and the stop plate
/// (`max_lift_ratio · length`, Blair recommends 0.3), with inelastic impacts **[S]**. Flow area
/// past the petal: tip gap times the open perimeter `y (W + L)` (the two sides open as triangles)
/// **[S]**, in series with the reed port area.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Reed {
    /// Number of petals.
    pub petals: usize,
    /// Petal width, m.
    pub width: f64,
    /// Petal free length, m.
    pub length: f64,
    /// Petal thickness, m.
    pub thickness: f64,
    /// Young's modulus, Pa.
    pub young: f64,
    /// Petal density, kg/m³.
    pub density: f64,
    /// Total reed port area (projected in the flow direction), m².
    pub port_area: f64,
    /// Tip lift limit / free length.
    pub max_lift_ratio: f64,
    /// Modal damping ratio [SE].
    pub damping: f64,
    /// Discharge coefficient [SE].
    pub cd: f64,
}

/// State of a reed petal: tip lift (m) and velocity (m/s).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct ReedState {
    /// Tip lift, m.
    pub y: f64,
    /// Tip velocity, m/s.
    pub v: f64,
}

impl Reed {
    /// Second moment of area of a petal, m⁴ (Blair 1990 eq. 6.3.5).
    pub fn second_moment(&self) -> f64 {
        self.width * self.thickness.powi(3) / 12.0
    }

    /// First natural frequency, Hz (Blair 1990 eq. 6.3.7).
    pub fn natural_frequency(&self) -> f64 {
        let m_per_len = self.width * self.thickness * self.density;
        1.758 / PI * (self.young * self.second_moment() / (m_per_len * self.length.powi(4))).sqrt()
    }

    /// Tip stiffness for a uniform pressure load, N/m.
    pub fn stiffness(&self) -> f64 {
        8.0 * self.young * self.second_moment() / self.length.powi(3)
    }

    /// Advances the tip of one petal over `dt` (s) under the pressure difference `dp` (Pa, positive
    /// opening: intake side above crankcase). Semi-implicit Euler (stable far beyond the steps used).
    pub fn step(&self, s: &mut ReedState, dp: f64, dt: f64) {
        let k = self.stiffness();
        let w = 2.0 * PI * self.natural_frequency();
        let m = k / (w * w);
        let c = 2.0 * self.damping * m * w;
        let f = dp * self.width * self.length;
        // Implicit in the stiffness and damping terms.
        let v = (s.v + dt * (f - k * s.y) / m) / (1.0 + dt * (c + dt * k) / m);
        let mut y = s.y + dt * v;
        let mut v = v;
        let y_max = self.max_lift_ratio * self.length;
        if y <= 0.0 {
            y = 0.0;
            v = v.max(0.0);
        } else if y >= y_max {
            y = y_max;
            v = v.min(0.0);
        }
        *s = ReedState { y, v };
    }

    /// Effective flow area `C_D A` at the tip lift `y`, m²: petal curtain in series with the reed
    /// ports.
    pub fn effective_area(&self, y: f64) -> f64 {
        let curtain = self.petals as f64 * y.max(0.0) * (self.width + self.length);
        self.cd * crate::fuel::series_area(curtain, self.port_area)
    }
}

/// Scavenging model: composition of the gas leaving through the exhaust port during the scavenge
/// process.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum Scavenging {
    /// Perfect mixing (Hopkinson 1914; Blair 1990 §3.1.2): the exhaust takes the cylinder mixture.
    PerfectMixing,
    /// Blair's measured characteristic `SE = 1 − exp(M·SR + C)` (Blair 1990 eq. 3.3.4, Fig. 3.14,
    /// isothermal single-cycle rig at QUB). With volume scavenge ratio SR, the purity of the gas
    /// leaving the cylinder is `Π = 1 − dSE/dSR = 1 + M (1 − SE)`, clamped to [0, 1] [SE].
    Blair {
        /// Slope M of ln(1 − SE) against SR.
        m: f64,
        /// Intercept C.
        c: f64,
    },
}

impl Scavenging {
    /// Blair's cylinders (Blair 1990, Fig. 3.14): UNIFLOW (ported uniflow, very good), SCRE (3-port
    /// loop, good), YAM1 (5-port loop, quite good), YAM6 (5-port loop, bad), CD (classic cross,
    /// normal), QUBCR (QUB cross with radial ports).
    pub fn blair_cylinder(name: &str) -> Option<Self> {
        let (m, c) = match name {
            "UNIFLOW" => (-1.7827, 0.2094),
            "SCRE" => (-1.6709, 0.1899),
            "YAM1" => (-1.6993, 0.3053),
            "YAM6" => (-1.3516, 0.1435),
            "CD" => (-1.0104, -0.117),
            "QUBCR" => (-1.6325, 0.1397),
            _ => return None,
        };
        Some(Scavenging::Blair { m, c })
    }

    /// Purity (fresh-charge fraction) of the gas leaving the cylinder at the volume scavenge ratio
    /// `sr`, or `None` for perfect mixing (the cylinder mixture leaves).
    pub fn exhaust_purity(&self, sr: f64) -> Option<f64> {
        match *self {
            Scavenging::PerfectMixing => None,
            Scavenging::Blair { m, c } => {
                let se = (1.0 - (m * sr + c).exp()).clamp(0.0, 1.0);
                Some((1.0 + m * (1.0 - se)).clamp(0.0, 1.0))
            }
        }
    }
}

/// Exhaust power valve: lowers the top edge of the exhaust port by `max_drop` (m) at low speed and
/// retracts linearly between `from_speed` and `to_speed` (rad/s) **[S]** (schedule of an electronic
/// controller; the valve dynamics are not modelled).
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct PowerValve {
    /// Drop of the effective port edge when closed, m.
    pub max_drop: f64,
    /// Speed below which the valve is closed, rad/s.
    pub from_speed: f64,
    /// Speed above which it is fully open, rad/s.
    pub to_speed: f64,
}

impl PowerValve {
    /// Edge shift (m) at the speed `omega` (rad/s).
    pub fn edge_shift(&self, omega: f64) -> f64 {
        let x = ((omega.abs() - self.from_speed) / (self.to_speed - self.from_speed).max(1e-9)).clamp(0.0, 1.0);
        self.max_drop * (1.0 - x)
    }
}

/// Two-stroke description of an engine.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct TwoStroke {
    /// Ports in the cylinder wall.
    pub ports: Vec<Port>,
    /// Crankcase pump.
    pub crankcase: Crankcase,
    /// Reed valve between the intake duct and the crankcase (none: piston-controlled inlet port).
    pub reed: Option<Reed>,
    /// Scavenging model.
    pub scavenging: Scavenging,
    /// Exhaust power valve.
    pub power_valve: Option<PowerValve>,
}

impl TwoStroke {
    /// Effective area of the ports of `kind` at piston position `x_p` and speed `omega`, m².
    pub fn port_area(&self, kind: PortKind, x_p: f64, omega: f64) -> f64 {
        let shift = match (kind, &self.power_valve) {
            (PortKind::Exhaust, Some(pv)) => pv.edge_shift(omega),
            _ => 0.0,
        };
        self.ports.iter().filter(|p| p.kind == kind).map(|p| p.effective_area(x_p, shift)).sum()
    }

    /// Crank angle (rad after TDC, in (π, 2π)) at which the exhaust ports close: the trapping point.
    pub fn exhaust_closing(&self, kin: &SliderCrank) -> f64 {
        let open_at = self.ports.iter().filter(|p| p.kind == PortKind::Exhaust).map(|p| p.open_at).fold(f64::INFINITY, f64::min);
        2.0 * PI - angle_at_distance(kin, open_at)
    }

    /// Crank angle (rad after TDC, in (0, π)) at which the transfer ports open.
    pub fn transfer_opening(&self, kin: &SliderCrank) -> f64 {
        let open_at = self.ports.iter().filter(|p| p.kind == PortKind::Transfer).map(|p| p.open_at).fold(f64::INFINITY, f64::min);
        angle_at_distance(kin, open_at)
    }
}

/// Crank angle in [0, π] at which the piston is `x` below TDC (bisection on the exact kinematics;
/// the distance grows monotonically on the down stroke for a centred pin).
pub fn angle_at_distance(kin: &SliderCrank, x: f64) -> f64 {
    let (mut lo, mut hi) = (0.0, PI);
    for _ in 0..60 {
        let mid = 0.5 * (lo + hi);
        if kin.distance_from_tdc(mid) < x {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    0.5 * (lo + hi)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::units::Length;

    fn kin() -> SliderCrank {
        // Blair 1990, Fig. 5.3, "125GP": bore 54, stroke 54, rod 105 mm.
        SliderCrank::new(Length::new(0.054), Length::new(0.054), Length::new(0.105), Length::new(0.0), 13.8).unwrap()
    }

    #[test]
    fn rounded_port_area_limits() {
        // Sharp corners: plain rectangle.
        assert!((rounded_port_area(0.04, 0.02, 0.0, 0.0, 0.01) - 4e-4).abs() < 1e-15);
        // Fully open with radius r on all four corners: b h − 4 r²(1 − π/4).
        let (b, h, r) = (0.041, 0.0278, 0.012);
        let full = rounded_port_area(b, h, r, r, h);
        assert!((full - (b * h - 4.0 * r * r * (1.0 - PI / 4.0))).abs() < 1e-12);
        // Monotonic and continuous.
        let mut prev = 0.0;
        for i in 0..=1000 {
            let a = rounded_port_area(b, h, r, r, h * i as f64 / 1000.0);
            assert!(a >= prev - 1e-15);
            assert!(a - prev < 2e-6);
            prev = a;
        }
    }

    #[test]
    fn blair_125gp_port_timing() {
        let k = kin();
        // Exhaust opens 81° ATDC, fully open at BDC: height 27.8 mm (from the exact kinematics).
        let ex = Port::from_timing(&k, PortKind::Exhaust, 1, 0.041, 81f64.to_radians(), None, 0.012, 0.012, 0.75);
        assert!((ex.height - 0.02778).abs() < 2e-4, "{}", ex.height);
        assert_eq!(ex.area(k.distance_from_tdc(80f64.to_radians()), 0.0), 0.0);
        assert!(ex.area(k.distance_from_tdc(82f64.to_radians()), 0.0) > 0.0);
        let ts = TwoStroke {
            ports: vec![ex, Port::from_timing(&k, PortKind::Transfer, 4, 0.015, 114f64.to_radians(), None, 0.003, 0.003, 0.75)],
            crankcase: Crankcase::from_ratio(&k, 1.5),
            reed: None,
            scavenging: Scavenging::PerfectMixing,
            power_valve: None,
        };
        assert!((ts.exhaust_closing(&k).to_degrees() - 279.0).abs() < 1e-6);
        assert!((ts.transfer_opening(&k).to_degrees() - 114.0).abs() < 1e-6);
        // Inlet (skirt) opens 98° BTDC, fully open at TDC.
        let inl = Port::from_timing(&k, PortKind::Intake, 1, 0.035, 262f64.to_radians(), None, 0.010, 0.010, 0.75);
        assert_eq!(inl.area(k.distance_from_tdc(250f64.to_radians()), 0.0), 0.0);
        assert!(inl.area(k.distance_from_tdc(0.0), 0.0) > 0.03 * 0.03);
        // Crankcase: CCR 1.5 → V_min = 2 V_d.
        let cc = Crankcase::from_ratio(&k, 1.5);
        assert!((cc.volume(&k, PI) - 2.0 * k.displacement()).abs() < 1e-12);
        assert!((cc.volume(&k, 0.0) - 3.0 * k.displacement()).abs() < 1e-12);
    }

    #[test]
    fn power_valve_lowers_the_exhaust_edge_at_low_speed() {
        let k = kin();
        let ex = Port::from_timing(&k, PortKind::Exhaust, 1, 0.041, 81f64.to_radians(), None, 0.012, 0.012, 0.75);
        let pv = PowerValve { max_drop: 0.004, from_speed: 600.0, to_speed: 1000.0 };
        let ts = TwoStroke { ports: vec![ex], crankcase: Crankcase::from_ratio(&k, 1.5), reed: None, scavenging: Scavenging::PerfectMixing, power_valve: Some(pv) };
        let x = k.distance_from_tdc(90f64.to_radians());
        assert!(ts.port_area(PortKind::Exhaust, x, 300.0) < ts.port_area(PortKind::Exhaust, x, 1200.0));
        assert_eq!(pv.edge_shift(1200.0), 0.0);
        assert_eq!(pv.edge_shift(300.0), 0.004);
    }

    #[test]
    fn blair_reed_example_matches_his_natural_frequencies() {
        // Blair 1990, Fig. 6.18: 125 Grand Prix, carbon-fibre petals 0.60 × 23 × 38 mm,
        // E = 20.8 GPa, 1380 kg/m³ → 261 Hz; steel 0.25 mm, 207 GPa, 7850 kg/m³ → 144 Hz;
        // chainsaw steel 0.20 × 22 × 30 mm → 185 Hz.
        let r = |t: f64, w: f64, l: f64, e: f64, rho: f64| Reed {
            petals: 1,
            width: w,
            length: l,
            thickness: t,
            young: e,
            density: rho,
            port_area: 1e-3,
            max_lift_ratio: 0.3,
            damping: 0.05,
            cd: 0.75,
        };
        assert!((r(0.6e-3, 0.023, 0.038, 20.8e9, 1380.0).natural_frequency() - 261.0).abs() < 2.0);
        assert!((r(0.25e-3, 0.023, 0.038, 207e9, 7850.0).natural_frequency() - 144.0).abs() < 2.0);
        assert!((r(0.20e-3, 0.022, 0.030, 207e9, 7850.0).natural_frequency() - 185.0).abs() < 2.0);
        // Static lift under a constant pressure difference converges to P W L⁴/(8 E I).
        let reed = r(0.6e-3, 0.023, 0.038, 20.8e9, 1380.0);
        let mut s = ReedState::default();
        for _ in 0..200_000 {
            reed.step(&mut s, 2000.0, 1e-5);
        }
        let expect = 2000.0 * 0.023 * 0.038f64.powi(4) / (8.0 * 20.8e9 * reed.second_moment());
        assert!((s.y - expect).abs() < 1e-3 * expect, "{} vs {expect}", s.y);
    }

    #[test]
    fn blair_scavenging_purity() {
        let s = Scavenging::blair_cylinder("SCRE").unwrap();
        // Pure exhaust gas out at first (displacement), purity rising towards 1.
        assert_eq!(s.exhaust_purity(0.0), Some(0.0));
        let p1 = s.exhaust_purity(0.8).unwrap();
        let p2 = s.exhaust_purity(1.4).unwrap();
        assert!(p1 > 0.0 && p2 > p1 && p2 < 1.0);
        assert_eq!(Scavenging::PerfectMixing.exhaust_purity(0.5), None);
        assert!(Scavenging::blair_cylinder("nope").is_none());
    }
}
