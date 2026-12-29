//! Cylinder-head layout: valve and spark-plug positions in the head plane (architecture §4.4).
//!
//! Coordinates are in metres in the head plane, origin on the bore axis. Intake valves sit on the
//! `x < 0` side, exhaust valves on the `x > 0` side. Spark-plug holes are free in the head.
//!
//! Feasibility: every valve head and plug hole lies inside the bore with at least `min_bridge`
//! of material to the bore edge, and every pair of items (heads or plug holes) keeps at least
//! `min_bridge` between their outlines. The clearance of a pair is the centre distance minus the
//! two radii; the clearance to the bore is `B/2 − |p| − r`.
//!
//! The default layout is found by a seeded, deterministic penalty search (hill climbing with
//! restarts): the energy is the sum of squared clearance deficits below `min_bridge + 1 mm`
//! (a small margin so that layouts are not squeezed against the limit), plus side-of-bore
//! penalties and a weak pull of the plugs towards the centre. Given the same spec, the result is
//! always the same.

use crate::{t, tf};
use crate::kinematics::quantity_name;
use crate::flow::valve::{Valve, ValveKind};
use crate::units::{Angle, Length, Mass};

/// Millimetre in metres.
const MM: f64 = 1e-3;
/// Seat width of the default valves **[S]**: typical 1.5–2.5 mm on 45° seats (value to verify
/// against the valve-seat design of the target engine).
const SEAT_WIDTH_MM: f64 = 2.0;
/// Stem diameter as a fraction of head diameter **[S]**: about 0.2 for 28–35 mm heads
/// (value to verify against a valve data sheet).
const STEM_TO_HEAD_RATIO: f64 = 0.2;
/// Default spark-plug tip protrusion into the chamber **[S]** (value to verify against plug data).
const PLUG_PROTRUSION_MM: f64 = 2.0;
/// Margin above `min_bridge` aimed at by the search, in mm.
const TARGET_MARGIN_MM: f64 = 1.0;
/// Weight of the plug-centre pull in the search energy (m⁻², search only).
const PLUG_CENTRE_WEIGHT: f64 = 1e-4;
/// Number of hill-climbing restarts in the default-layout search.
const RESTARTS: usize = 4;
/// Hill-climbing iterations per restart.
const ITERATIONS: usize = 6_000;
/// Fixed seed of the deterministic search.
const SEED: u64 = 0x9E37_79B9_7F4A_7C15;

/// Spark plug in the head: hole position, tip protrusion and firing-advance offset.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct SparkPlug {
    /// Position of the plug axis in the head plane (x), origin on the bore axis.
    pub x: Length,
    /// Position of the plug axis in the head plane (y).
    pub y: Length,
    /// Tip protrusion into the combustion chamber.
    pub protrusion: Length,
    /// Ignition-advance offset of this plug relative to the common advance.
    pub advance_offset: Angle,
}

/// Direct injector in the head: nozzle position in the head plane (same convention as the plugs).
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct HeadInjector {
    /// Position of the nozzle axis in the head plane (x), origin on the bore axis.
    pub x: Length,
    /// Position of the nozzle axis in the head plane (y).
    pub y: Length,
}

/// Valves, spark plugs and direct injector of one cylinder head.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct HeadLayout {
    /// Bore diameter.
    pub bore: Length,
    /// All valves, intake and exhaust.
    pub valves: Vec<Valve>,
    /// Spark plugs (empty for compression ignition).
    pub plugs: Vec<SparkPlug>,
    /// Diameter of each plug hole.
    pub plug_hole_diameter: Length,
    /// Direct injector; `None` unless the fuel is injected into the cylinder. Older saved engines
    /// have none.
    #[serde(default)]
    pub injector: Option<HeadInjector>,
}

/// Diameter of the nozzle hole of a direct injector, m **[S]** (typical nozzle body of 6 to 8 mm;
/// value to verify against an injector data sheet).
pub const INJECTOR_NOSE: f64 = 8e-3;

/// Requirements for a default layout.
#[derive(Debug, Clone, PartialEq)]
pub struct LayoutSpec {
    /// Bore diameter.
    pub bore: Length,
    /// Number of intake valves, 1..=5.
    pub n_intake: usize,
    /// Number of exhaust valves, 1..=4.
    pub n_exhaust: usize,
    /// Number of spark plugs, 0..=4 (0 = compression ignition).
    pub n_plugs: usize,
    /// Intake valve head diameter.
    pub intake_diameter: Length,
    /// Exhaust valve head diameter.
    pub exhaust_diameter: Length,
    /// Intake valve mass.
    pub intake_valve_mass: Mass,
    /// Exhaust valve mass.
    pub exhaust_valve_mass: Mass,
    /// Plug hole diameter.
    pub plug_hole_diameter: Length,
    /// Minimum material bridge between heads, plug holes and the bore edge.
    pub min_bridge: Length,
}

/// Errors of layout construction and validation. Messages name the offending items and the
/// missing clearance in millimetres.
#[derive(Debug, thiserror::Error)]
pub enum LayoutError {
    /// A count is outside its allowed range.
    #[error("{}", tf!("{what} count {value} is outside the allowed range {min}..={max}", what = quantity_name(.what), value = .value, min = .min, max = .max))]
    CountOutOfRange {
        /// Name of the counted item.
        what: &'static str,
        /// Requested count.
        value: usize,
        /// Smallest allowed count.
        min: usize,
        /// Largest allowed count.
        max: usize,
    },
    /// A dimension is not a finite, non-negative (or, for sizes, strictly positive) value.
    #[error("{}", tf!("invalid {name}: {value} m", name = quantity_name(.name), value = .value))]
    InvalidDimension {
        /// Name of the dimension.
        name: &'static str,
        /// Offending value in metres.
        value: f64,
    },
    /// A valve head or plug hole reaches out of the bore (or into the bridge margin).
    #[error("{}", tf!("{item} is not inside the bore: missing {missing_mm:.2} mm of clearance to the bore edge (required bridge {min_bridge_mm:.2} mm)", item = .item, missing_mm = .missing_mm, min_bridge_mm = .min_bridge_mm))]
    OutsideBore {
        /// Name of the offending item.
        item: String,
        /// Missing clearance in mm.
        missing_mm: f64,
        /// Required bridge in mm.
        min_bridge_mm: f64,
    },
    /// Two items are closer than the required bridge.
    #[error("{}", tf!("{a} and {b} are too close: missing {missing_mm:.2} mm of bridge (required {min_bridge_mm:.2} mm)", a = .a, b = .b, missing_mm = .missing_mm, min_bridge_mm = .min_bridge_mm))]
    Overlap {
        /// First item.
        a: String,
        /// Second item.
        b: String,
        /// Missing bridge in mm.
        missing_mm: f64,
        /// Required bridge in mm.
        min_bridge_mm: f64,
    },
    /// No feasible default layout was found for the requested items.
    #[error("{}", tf!("cannot place {description} in a {bore_mm:.1} mm bore: {worst} lacks {missing_mm:.2} mm of clearance (required bridge {min_bridge_mm:.2} mm)", description = .description, bore_mm = .bore_mm, worst = .worst, missing_mm = .missing_mm, min_bridge_mm = .min_bridge_mm))]
    Infeasible {
        /// Description of the requested items.
        description: String,
        /// Bore diameter in mm.
        bore_mm: f64,
        /// Worst pair or item, by name.
        worst: String,
        /// Missing clearance in mm, for the worst pair or item.
        missing_mm: f64,
        /// Required bridge in mm.
        min_bridge_mm: f64,
    },
}

/// Role of an item in the head plane.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Role {
    Intake,
    Exhaust,
    Plug,
    Injector,
}

impl Role {
    fn label(self) -> &'static str {
        match self {
            Role::Intake => t!("intake valve"),
            Role::Exhaust => t!("exhaust valve"),
            Role::Plug => t!("spark plug hole"),
            Role::Injector => t!("injector hole"),
        }
    }
}

/// A circular outline in the head plane (SI metres): valve head or plug hole.
#[derive(Debug, Clone, Copy)]
struct Item {
    role: Role,
    /// Index within its role, starting at 0.
    ordinal: usize,
    x: f64,
    y: f64,
    radius: f64,
}

impl Item {
    fn name(&self) -> String {
        format!("{} {}", self.role.label(), self.ordinal + 1)
    }
}

/// Clearance of an item to the bore edge, in metres.
fn bore_clearance(bore_r: f64, it: &Item) -> f64 {
    bore_r - it.x.hypot(it.y) - it.radius
}

/// Clearance between two items, in metres.
fn pair_clearance(a: &Item, b: &Item) -> f64 {
    (a.x - b.x).hypot(a.y - b.y) - a.radius - b.radius
}

/// The worst clearance of a set of items: the item (and partner, for a pair) that lacks the most.
struct Worst {
    a: String,
    b: Option<String>,
    clearance: f64,
}

/// Smallest clearance over the bore edge and all pairs; `None` for an empty set.
fn worst(items: &[Item], bore_r: f64) -> Option<Worst> {
    let mut best: Option<Worst> = None;
    let mut consider = |w: Worst| {
        if best.as_ref().is_none_or(|b| w.clearance < b.clearance) {
            best = Some(w);
        }
    };
    for (i, it) in items.iter().enumerate() {
        consider(Worst {
            a: it.name(),
            b: None,
            clearance: bore_clearance(bore_r, it),
        });
        for other in &items[i + 1..] {
            consider(Worst {
                a: it.name(),
                b: Some(other.name()),
                clearance: pair_clearance(it, other),
            });
        }
    }
    best
}

/// Items of a layout: valves (intake then exhaust, in list order), plug holes, then the injector
/// nozzle when there is one.
fn items_of(layout: &HeadLayout) -> Vec<Item> {
    let mut items = Vec::with_capacity(layout.valves.len() + layout.plugs.len() + 1);
    let (mut ni, mut ne) = (0usize, 0usize);
    for v in &layout.valves {
        let (role, ordinal) = match v.kind {
            ValveKind::Intake => {
                ni += 1;
                (Role::Intake, ni - 1)
            }
            ValveKind::Exhaust => {
                ne += 1;
                (Role::Exhaust, ne - 1)
            }
        };
        items.push(Item {
            role,
            ordinal,
            x: v.x.si(),
            y: v.y.si(),
            radius: 0.5 * v.head_diameter.si(),
        });
    }
    for (k, p) in layout.plugs.iter().enumerate() {
        items.push(Item {
            role: Role::Plug,
            ordinal: k,
            x: p.x.si(),
            y: p.y.si(),
            radius: 0.5 * layout.plug_hole_diameter.si(),
        });
    }
    if let Some(inj) = layout.injector {
        items.push(Item { role: Role::Injector, ordinal: 0, x: inj.x.si(), y: inj.y.si(), radius: 0.5 * INJECTOR_NOSE });
    }
    items
}

/// Reports the worst item (or pair) of `w` when it lacks `min_bridge` (metres).
fn violation(w: Option<Worst>, min_bridge: f64) -> Result<(), LayoutError> {
    let Some(w) = w else { return Ok(()) };
    if w.clearance >= min_bridge {
        return Ok(());
    }
    let missing_mm = (min_bridge - w.clearance) / MM;
    let min_bridge_mm = min_bridge / MM;
    Err(match w.b {
        None => LayoutError::OutsideBore { item: w.a, missing_mm, min_bridge_mm },
        Some(b) => LayoutError::Overlap { a: w.a, b, missing_mm, min_bridge_mm },
    })
}

/// Candidate position of the injector in [`HeadLayout::place_injector`].
#[derive(Clone, Copy)]
struct Candidate {
    feasible: bool,
    clearance: f64,
    /// Distance to the target point (the axis for diesel, the intake edge for petrol), m.
    distance: f64,
    y: f64,
}

impl Candidate {
    /// Sort key, smaller is better. Feasible: closest to the target. Otherwise: greatest
    /// clearance, then closest to the target. Ties: smallest |y|, then y >= 0.
    fn key(&self) -> [f64; 5] {
        let sign = if self.y < 0.0 { 1.0 } else { 0.0 };
        if self.feasible {
            [0.0, self.distance, 0.0, self.y.abs(), sign]
        } else {
            [1.0, -self.clearance, self.distance, self.y.abs(), sign]
        }
    }

    fn beats(&self, other: &Candidate) -> bool {
        let (a, b) = (self.key(), other.key());
        for k in 0..a.len() {
            if a[k] < b[k] {
                return true;
            }
            if a[k] > b[k] {
                return false;
            }
        }
        false
    }
}

impl HeadLayout {
    /// Checks that every valve head and plug hole lies inside the bore with at least `min_bridge`
    /// to the bore edge, and that every pair keeps at least `min_bridge` between outlines.
    /// Returns the first violation found in the worst-clearance order.
    /// The injector is left out here (see [`HeadLayout::validate_injector`]): an injector placed
    /// loosely must not stop a layout from loading or from taking unrelated edits.
    pub fn validate(&self, min_bridge: Length) -> Result<(), LayoutError> {
        let items: Vec<Item> = items_of(self).into_iter().filter(|it| it.role != Role::Injector).collect();
        violation(worst(&items, 0.5 * self.bore.si()), min_bridge.si())
    }

    /// Point of the head plane nearest to `target` (m) where the hole of plug `k` keeps every bridge of
    /// [`HeadLayout::validate`] and `clears` holds: `target` itself when it fits there, `None` when no place does.
    pub fn nearest_plug_place(&self, k: usize, target: [f64; 2], min_bridge: Length, clears: impl Fn(f64, f64) -> bool) -> Option<[f64; 2]> {
        let others: Vec<Item> = items_of(self).into_iter().filter(|it| it.role != Role::Injector && !(it.role == Role::Plug && it.ordinal == k)).collect();
        self.nearest_place(0.5 * self.plug_hole_diameter.si(), &others, target, min_bridge, clears)
    }

    /// Like [`HeadLayout::nearest_plug_place`], for the injector nozzle and the bridges of
    /// [`HeadLayout::validate_injector`].
    pub fn nearest_injector_place(&self, target: [f64; 2], min_bridge: Length) -> Option<[f64; 2]> {
        let others: Vec<Item> = items_of(self).into_iter().filter(|it| it.role != Role::Injector).collect();
        self.nearest_place(0.5 * INJECTOR_NOSE, &others, target, min_bridge, |_, _| true)
    }

    /// Point nearest to `target` where a hole of `radius` keeps its bridges to the bore and to `others`.
    fn nearest_place(&self, radius: f64, others: &[Item], target: [f64; 2], min_bridge: Length, clears: impl Fn(f64, f64) -> bool) -> Option<[f64; 2]> {
        let (bore_r, mb) = (0.5 * self.bore.si(), min_bridge.si());
        let fits = |p: [f64; 2]| {
            let me = Item { role: Role::Plug, ordinal: 0, x: p[0], y: p[1], radius };
            bore_clearance(bore_r, &me) >= mb && others.iter().all(|o| pair_clearance(&me, o) >= mb) && clears(p[0], p[1])
        };
        if fits(target) {
            return Some(target);
        }
        let distance = |p: [f64; 2]| (p[0] - target[0]).hypot(p[1] - target[1]);
        let mut best: Option<[f64; 2]> = None;
        let mut consider = |p: [f64; 2]| {
            if best.is_none_or(|b| distance(p) < distance(b)) && fits(p) {
                best = Some(p);
            }
        };
        // The forbidden places are bounded by circles: the nearest free point is the foot of the target on one
        // of them, or where two cross. 10 nm on the free side, so that rounding does not put it back inside.
        const EPS: f64 = 1e-8;
        let mut circles = vec![([0.0, 0.0], bore_r - radius - mb - EPS)];
        circles.extend(others.iter().map(|o| ([o.x, o.y], o.radius + radius + mb + EPS)));
        for (i, &(c, r)) in circles.iter().enumerate() {
            let a = (target[1] - c[1]).atan2(target[0] - c[0]);
            consider([c[0] + r * a.cos(), c[1] + r * a.sin()]);
            for &(c2, r2) in &circles[i + 1..] {
                let (dx, dy) = (c2[0] - c[0], c2[1] - c[1]);
                let d = dx.hypot(dy);
                if d <= 0.0 || d > r + r2 || d < (r - r2).abs() {
                    continue;
                }
                let along = (d * d + r * r - r2 * r2) / (2.0 * d);
                let off = (r * r - along * along).max(0.0).sqrt();
                for side in [-off, off] {
                    consider([c[0] + (along * dx - side * dy) / d, c[1] + (along * dy + side * dx) / d]);
                }
            }
        }
        // What `clears` forbids is not a circle: a 0.5 mm grid finds the free places it leaves.
        let step = 0.5 * MM;
        let n = (bore_r / step).ceil() as i64;
        for i in -n..=n {
            for j in -n..=n {
                consider([i as f64 * step, j as f64 * step]);
            }
        }
        // Then as far towards the target as the place stays free.
        let mut free = best?;
        let mut taken = target;
        for _ in 0..30 {
            let mid = [0.5 * (free[0] + taken[0]), 0.5 * (free[1] + taken[1])];
            if fits(mid) {
                free = mid;
            } else {
                taken = mid;
            }
        }
        Some(free)
    }

    /// Checks the injector alone against the bore edge, the valves and the plugs. Passes when
    /// there is no injector.
    pub fn validate_injector(&self, min_bridge: Length) -> Result<(), LayoutError> {
        let Some(inj) = self.injector else { return Ok(()) };
        let bore_r = 0.5 * self.bore.si();
        let me = Item { role: Role::Injector, ordinal: 0, x: inj.x.si(), y: inj.y.si(), radius: 0.5 * INJECTOR_NOSE };
        let mut w = Worst { a: me.name(), b: None, clearance: bore_clearance(bore_r, &me) };
        for o in items_of(self).iter().filter(|it| it.role != Role::Injector) {
            let c = pair_clearance(&me, o);
            if c < w.clearance {
                w = Worst { a: me.name(), b: Some(o.name()), clearance: c };
            }
        }
        violation(Some(w), min_bridge.si())
    }

    /// Places the injector at the best point of a 0.5 mm grid over the bore, valves and plugs
    /// fixed. Diesel (`central`): the feasible point closest to the axis. Petrol: the feasible
    /// point closest to the intake edge `(-R, 0)`. Feasible: clearance of at least `min_bridge`
    /// to the bore edge, the valves and the plugs. When no point is feasible, the point of
    /// greatest clearance. Never fails; deterministic.
    pub fn place_injector(&mut self, central: bool, min_bridge: Length) {
        let bore_r = 0.5 * self.bore.si();
        let mb = min_bridge.si();
        let others: Vec<Item> = items_of(self).into_iter().filter(|it| it.role != Role::Injector).collect();
        let radius = 0.5 * INJECTOR_NOSE;
        let (tx, ty) = if central { (0.0, 0.0) } else { (-bore_r, 0.0) };
        let step = 0.5 * MM;
        let n = (bore_r / step).ceil() as i64;
        let mut best: Option<(Candidate, f64, f64)> = None;
        for i in -n..=n {
            for j in -n..=n {
                let (x, y) = (i as f64 * step, j as f64 * step);
                if x.hypot(y) > bore_r {
                    continue;
                }
                let p = Item { role: Role::Injector, ordinal: 0, x, y, radius };
                let clearance = others.iter().fold(bore_clearance(bore_r, &p), |c, o| c.min(pair_clearance(&p, o)));
                let cand = Candidate { feasible: clearance >= mb, clearance, distance: (x - tx).hypot(y - ty), y };
                if best.as_ref().is_none_or(|b| cand.beats(&b.0)) {
                    best = Some((cand, x, y));
                }
            }
        }
        // The grid always holds the axis point, so a best point exists; the fallback is never used.
        let (x, y) = best.map_or((0.0, 0.0), |b| (b.1, b.2));
        self.injector = Some(HeadInjector { x: Length::new(x), y: Length::new(y) });
    }

    /// Intake valves, in list order.
    pub fn intake_valves(&self) -> impl Iterator<Item = &Valve> {
        self.valves.iter().filter(|v| v.kind == ValveKind::Intake)
    }

    /// Exhaust valves, in list order.
    pub fn exhaust_valves(&self) -> impl Iterator<Item = &Valve> {
        self.valves.iter().filter(|v| v.kind == ValveKind::Exhaust)
    }
}

/// Small deterministic pseudo-random generator (64-bit LCG, Knuth MMIX constants).
struct Lcg(u64);

impl Lcg {
    /// Uniform value in `[0, 1)`.
    fn unit(&mut self) -> f64 {
        self.0 = self
            .0
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1_442_695_040_888_963_407);
        (self.0 >> 11) as f64 / (1u64 << 53) as f64
    }
}

/// Side-of-bore constraint: intake on `x ≤ 0`, exhaust on `x ≥ 0`.
fn side_violation(it: &Item) -> f64 {
    match it.role {
        Role::Intake => it.x.max(0.0),
        Role::Exhaust => (-it.x).max(0.0),
        Role::Plug | Role::Injector => 0.0,
    }
}

/// Search energy: squared clearance deficits below `target`, side violations, and a weak pull of
/// the plugs towards the centre. Zero deficit and side violation means a layout with margin.
fn energy(items: &[Item], bore_r: f64, target: f64) -> f64 {
    let mut e = 0.0;
    for (i, it) in items.iter().enumerate() {
        let deficit = (target - bore_clearance(bore_r, it)).max(0.0);
        e += deficit * deficit;
        let side = side_violation(it);
        e += side * side;
        if it.role == Role::Plug {
            e += PLUG_CENTRE_WEIGHT * (it.x * it.x + it.y * it.y);
        }
        for other in &items[i + 1..] {
            let deficit = (target - pair_clearance(it, other)).max(0.0);
            e += deficit * deficit;
        }
    }
    e
}

/// True when every clearance reaches `target` and no side constraint is violated.
fn meets_target(items: &[Item], bore_r: f64, target: f64) -> bool {
    items.iter().enumerate().all(|(i, it)| {
        bore_clearance(bore_r, it) >= target
            && side_violation(it) == 0.0
            && items[i + 1..].iter().all(|o| pair_clearance(it, o) >= target)
    })
}

/// Places the two plugs of a twin-plug layout point-symmetric about the bore axis.
fn mirror_plugs(items: &mut [Item]) {
    let n = items.len();
    let (x, y) = (items[n - 2].x, items[n - 2].y);
    items[n - 1].x = -x;
    items[n - 1].y = -y;
}

/// Deterministic penalty search for the positions of `items`, with restarts. When `twin_plugs`
/// is set, the last two items are constrained to be point-symmetric about the bore axis.
fn optimise(items: &[Item], bore_r: f64, target: f64, twin_plugs: bool) -> Vec<Item> {
    let mut rng = Lcg(SEED);
    let n = items.len();
    let (step0, step1) = (bore_r * 0.25, bore_r * 0.0005);
    let mut best: Option<(Vec<Item>, f64)> = None;
    for _ in 0..RESTARTS {
        let mut cur = items.to_vec();
        for it in cur.iter_mut() {
            random_position(it, bore_r, &mut rng);
        }
        if twin_plugs {
            mirror_plugs(&mut cur);
        }
        let mut e = energy(&cur, bore_r, target);
        for k in 0..ITERATIONS {
            if meets_target(&cur, bore_r, target) {
                break;
            }
            let frac = k as f64 / ITERATIONS as f64;
            let step = step0 * (step1 / step0).powf(frac);
            let i = ((rng.unit() * n as f64) as usize).min(n - 1);
            if twin_plugs && i == n - 1 {
                continue;
            }
            let mut cand = cur.clone();
            cand[i].x += (2.0 * rng.unit() - 1.0) * step;
            cand[i].y += (2.0 * rng.unit() - 1.0) * step;
            if twin_plugs {
                mirror_plugs(&mut cand);
            }
            let ec = energy(&cand, bore_r, target);
            if ec <= e {
                cur = cand;
                e = ec;
            }
        }
        if best.as_ref().is_none_or(|b| e < b.1) {
            best = Some((cur, e));
        }
    }
    best.map(|b| b.0).unwrap_or_else(|| items.to_vec())
}

/// Random start inside the bore on the item's allowed side.
fn random_position(it: &mut Item, bore_r: f64, rng: &mut Lcg) {
    for _ in 0..200 {
        let x = (2.0 * rng.unit() - 1.0) * bore_r;
        let y = (2.0 * rng.unit() - 1.0) * bore_r;
        it.x = x;
        it.y = y;
        if x.hypot(y) < bore_r && side_violation(it) == 0.0 {
            return;
        }
    }
}

/// Builds the default layout for `spec`: a deterministic search for valve and plug positions
/// maximising clearance (see the module docs), then validation against `spec.min_bridge`.
///
/// Errors when a count is outside its bounds (intake 1..=5, exhaust 1..=4, plugs 0..=4), when a
/// dimension is invalid, or when no layout reaches `min_bridge` (the error names the worst pair
/// and the missing clearance in mm).
pub fn default_layout(spec: &LayoutSpec) -> Result<HeadLayout, LayoutError> {
    check_count("intake valves", spec.n_intake, 1, 5)?;
    check_count("exhaust valves", spec.n_exhaust, 1, 4)?;
    check_count("spark plugs", spec.n_plugs, 0, 4)?;
    for (name, v) in [
        ("bore", spec.bore.si()),
        ("intake diameter", spec.intake_diameter.si()),
        ("exhaust diameter", spec.exhaust_diameter.si()),
    ] {
        if !(v.is_finite() && v > 0.0) {
            return Err(LayoutError::InvalidDimension { name, value: v });
        }
    }
    let mb = spec.min_bridge.si();
    if !(mb.is_finite() && mb >= 0.0) {
        return Err(LayoutError::InvalidDimension {
            name: "min bridge",
            value: mb,
        });
    }
    if spec.n_plugs > 0 && !(spec.plug_hole_diameter.si().is_finite() && spec.plug_hole_diameter.si() > 0.0) {
        return Err(LayoutError::InvalidDimension {
            name: "plug hole diameter",
            value: spec.plug_hole_diameter.si(),
        });
    }

    let bore_r = 0.5 * spec.bore.si();
    let mut items = Vec::new();
    for k in 0..spec.n_intake {
        items.push(item(Role::Intake, k, 0.5 * spec.intake_diameter.si()));
    }
    for k in 0..spec.n_exhaust {
        items.push(item(Role::Exhaust, k, 0.5 * spec.exhaust_diameter.si()));
    }
    for k in 0..spec.n_plugs {
        items.push(item(Role::Plug, k, 0.5 * spec.plug_hole_diameter.si()));
    }

    let target = mb + TARGET_MARGIN_MM * MM;
    let placed = optimise(&items, bore_r, target, spec.n_plugs == 2);

    if let Some(w) = worst(&placed, bore_r) {
        if w.clearance < mb {
            let missing_mm = (mb - w.clearance) / MM;
            let worst_name = match w.b {
                None => tf!("{} (to the bore edge)", w.a),
                Some(b) => tf!("{} and {}", w.a, b),
            };
            return Err(LayoutError::Infeasible {
                description: describe(spec),
                bore_mm: spec.bore.mm(),
                worst: worst_name,
                missing_mm,
                min_bridge_mm: mb / MM,
            });
        }
    }

    let seat = Length::from_mm(SEAT_WIDTH_MM);
    let mut valves = Vec::with_capacity(spec.n_intake + spec.n_exhaust);
    let mut plugs = Vec::with_capacity(spec.n_plugs);
    for it in &placed {
        match it.role {
            Role::Intake | Role::Exhaust => {
                let (kind, head, mass) = if it.role == Role::Intake {
                    (ValveKind::Intake, spec.intake_diameter, spec.intake_valve_mass)
                } else {
                    (ValveKind::Exhaust, spec.exhaust_diameter, spec.exhaust_valve_mass)
                };
                valves.push(Valve {
                    kind,
                    head_diameter: head,
                    seat_width: seat,
                    stem_diameter: head * STEM_TO_HEAD_RATIO,
                    mass,
                    x: Length::new(it.x),
                    y: Length::new(it.y),
                    lift_scale: 1.0,
                    phase_offset: Angle::ZERO,
                });
            }
            Role::Plug => plugs.push(SparkPlug {
                x: Length::new(it.x),
                y: Length::new(it.y),
                protrusion: Length::from_mm(PLUG_PROTRUSION_MM),
                advance_offset: Angle::ZERO,
            }),
            // Never searched here: the injector is placed by `place_injector`.
            Role::Injector => {}
        }
    }
    let layout = HeadLayout {
        bore: spec.bore,
        valves,
        plugs,
        plug_hole_diameter: spec.plug_hole_diameter,
        injector: None,
    };
    layout.validate(spec.min_bridge)?;
    Ok(layout)
}

fn item(role: Role, ordinal: usize, radius: f64) -> Item {
    Item {
        role,
        ordinal,
        x: 0.0,
        y: 0.0,
        radius,
    }
}

fn check_count(what: &'static str, value: usize, min: usize, max: usize) -> Result<(), LayoutError> {
    if value < min || value > max {
        Err(LayoutError::CountOutOfRange {
            what,
            value,
            min,
            max,
        })
    } else {
        Ok(())
    }
}

/// Human-readable description of the requested items, for error messages.
fn describe(spec: &LayoutSpec) -> String {
    tf!("{} intake valve(s) of {:.1} mm, {} exhaust valve(s) of {:.1} mm and {} plug hole(s) of {:.1} mm",
        spec.n_intake,
        spec.intake_diameter.mm(),
        spec.n_exhaust,
        spec.exhaust_diameter.mm(),
        spec.n_plugs,
        spec.plug_hole_diameter.mm()
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    fn spec(bore: f64, ni: usize, ne: usize, np: usize, di: f64, de: f64, dp: f64) -> LayoutSpec {
        LayoutSpec {
            bore: Length::from_mm(bore),
            n_intake: ni,
            n_exhaust: ne,
            n_plugs: np,
            intake_diameter: Length::from_mm(di),
            exhaust_diameter: Length::from_mm(de),
            intake_valve_mass: Mass::from_g(60.0),
            exhaust_valve_mass: Mass::from_g(70.0),
            plug_hole_diameter: Length::from_mm(dp),
            min_bridge: Length::from_mm(3.0),
        }
    }

    fn assert_passes(s: &LayoutSpec) -> HeadLayout {
        let layout = default_layout(s).unwrap_or_else(|e| panic!("layout failed: {e}"));
        layout.validate(s.min_bridge).unwrap();
        assert_eq!(layout.intake_valves().count(), s.n_intake);
        assert_eq!(layout.exhaust_valves().count(), s.n_exhaust);
        assert_eq!(layout.plugs.len(), s.n_plugs);
        for v in layout.intake_valves() {
            assert!(v.x.si() < 0.0, "intake valve on the wrong side");
        }
        for v in layout.exhaust_valves() {
            assert!(v.x.si() > 0.0, "exhaust valve on the wrong side");
        }
        layout
    }

    #[test]
    fn classic_86mm_four_valve_with_one_plug() {
        let s = spec(86.0, 2, 2, 1, 33.0, 28.0, 12.0);
        assert_passes(&s);
    }

    #[test]
    fn two_valve_and_three_valve_layouts() {
        assert_passes(&spec(86.0, 1, 1, 1, 33.0, 28.0, 12.0));
        assert_passes(&spec(86.0, 2, 1, 1, 33.0, 28.0, 12.0));
    }

    #[test]
    fn five_valve_layout() {
        assert_passes(&spec(86.0, 3, 2, 1, 22.0, 20.0, 12.0));
    }

    #[test]
    fn twin_plug_layout_is_point_symmetric() {
        let s = spec(90.0, 2, 2, 2, 30.0, 26.0, 10.0);
        let layout = assert_passes(&s);
        let (a, b) = (&layout.plugs[0], &layout.plugs[1]);
        assert!((a.x.si() + b.x.si()).abs() < 1e-12);
        assert!((a.y.si() + b.y.si()).abs() < 1e-12);
    }

    #[test]
    fn four_valves_of_40mm_in_80mm_bore_fail_with_clear_message() {
        let s = spec(80.0, 2, 2, 0, 40.0, 40.0, 12.0);
        let err = default_layout(&s).unwrap_err();
        let msg = err.to_string();
        assert!(matches!(err, LayoutError::Infeasible { .. }), "{msg}");
        assert!(msg.contains("80.0 mm bore"), "{msg}");
        assert!(msg.contains("lacks") && msg.contains("mm of clearance"), "{msg}");
        assert!(msg.contains("intake valve"), "{msg}");
    }

    #[test]
    fn count_bounds_are_enforced() {
        assert!(matches!(
            default_layout(&spec(86.0, 6, 1, 1, 33.0, 28.0, 12.0)),
            Err(LayoutError::CountOutOfRange { what: "intake valves", .. })
        ));
        assert!(matches!(
            default_layout(&spec(86.0, 2, 5, 1, 33.0, 28.0, 12.0)),
            Err(LayoutError::CountOutOfRange { what: "exhaust valves", .. })
        ));
        assert!(matches!(
            default_layout(&spec(86.0, 2, 2, 5, 33.0, 28.0, 12.0)),
            Err(LayoutError::CountOutOfRange { what: "spark plugs", .. })
        ));
        // Zero plugs (compression ignition) is allowed.
        assert_passes(&spec(86.0, 2, 2, 0, 33.0, 28.0, 12.0));
    }

    #[test]
    fn injector_placement_follows_its_rule() {
        let s = spec(86.0, 2, 2, 1, 33.0, 28.0, 12.0);
        let base = assert_passes(&s);
        let mb = s.min_bridge;
        // Diesel: the feasible point closest to the axis, and it validates.
        let mut diesel = base.clone();
        diesel.place_injector(true, mb);
        diesel.validate_injector(mb).unwrap();
        // The same layout gives the same place.
        let mut again = base.clone();
        again.place_injector(true, mb);
        assert_eq!(diesel.injector, again.injector, "deterministic");
        // Petrol: close to the intake edge, and it validates.
        let mut petrol = base.clone();
        petrol.place_injector(false, mb);
        petrol.validate_injector(mb).unwrap();
        // Closest to the intake edge (-R, 0) among the feasible points: the axis point is not, at
        // any rate, a closer candidate than the one chosen.
        let r = 0.5 * s.bore.si();
        let dist_edge = |l: &HeadLayout| {
            let i = l.injector.unwrap();
            (i.x.si() + r).hypot(i.y.si())
        };
        assert!(dist_edge(&petrol) <= dist_edge(&diesel) + 1e-12, "the petrol place is nearer the intake edge");
        // Validation refuses an injector on a valve centre, and the plain validation ignores it.
        let mut bad = base.clone();
        bad.injector = Some(HeadInjector { x: base.valves[0].x, y: base.valves[0].y });
        assert!(bad.validate_injector(mb).is_err());
        bad.validate(mb).unwrap();
        // No injector: nothing to check.
        assert!(base.validate_injector(mb).is_ok());
    }

    #[test]
    fn validation_catches_overlap_and_outside_bore() {
        let s = spec(86.0, 2, 2, 1, 33.0, 28.0, 12.0);
        let mut layout = assert_passes(&s);
        // Move one intake valve on top of the other: overlap.
        layout.valves[1].x = layout.valves[0].x;
        layout.valves[1].y = layout.valves[0].y;
        let err = layout.validate(s.min_bridge).unwrap_err();
        assert!(matches!(err, LayoutError::Overlap { .. }), "{err}");
        assert!(err.to_string().contains("too close"), "{err}");

        // Push an exhaust valve out of the bore.
        let mut layout = assert_passes(&s);
        layout.valves[2].x = Length::from_mm(60.0);
        let err = layout.validate(s.min_bridge).unwrap_err();
        assert!(matches!(err, LayoutError::OutsideBore { .. }), "{err}");
        assert!(err.to_string().contains("not inside the bore"), "{err}");
    }
}
