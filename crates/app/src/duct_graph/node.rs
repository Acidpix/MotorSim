//! How a node looks: a box with its kind, its name, a small drawing and its main dimensions.

use eframe::egui::{self, Align2, Color32, Pos2, Rect, Shape, Stroke, StrokeKind, Vec2, pos2, vec2};
use egui_phosphor::regular as ic;
use sim_core::engine::ducts::draft::{ALL_CYLINDERS, DuctDraft, FREE, NodeRef, Part, link_name};
use sim_core::engine::ducts::{DuctLink, DuctSystem, PerforateTarget};
use sim_core::flow::face::End;
use sim_core::flow::valve::ValveKind;
use sim_core::{t, tf};

use crate::theme::{self, accent, accent2, edge, font, mix, muted, popup, strong, text, warn};

/// From the drawing to the screen.
#[derive(Clone, Copy)]
pub(super) struct Lens {
    /// Screen point of the origin of the drawing.
    pub(super) origin: Pos2,
    pub(super) zoom: f32,
}

impl Lens {
    pub(super) fn to(self, p: Pos2) -> Pos2 {
        self.origin + p.to_vec2() * self.zoom
    }

    pub(super) fn from(self, p: Pos2) -> Pos2 {
        ((p - self.origin) / self.zoom).to_pos2()
    }
}

/// Size of a node on the drawing.
pub(super) fn size(d: &DuctDraft, n: NodeRef) -> Vec2 {
    match n {
        NodeRef::Pipe(_) => vec2(130.0, 84.0),
        NodeRef::Volume(_) => vec2(112.0, 88.0),
        NodeRef::Cylinder(_) => vec2(92.0, 84.0),
        NodeRef::Injector(_) => vec2(92.0, 40.0),
        NodeRef::Link(i) if d.carburettor(i).is_some() => vec2(132.0, 92.0),
        NodeRef::Link(i) => match &d.net().links[i] {
            DuctLink::Junction { .. } => vec2(26.0, 26.0),
            DuctLink::Open { .. } | DuctLink::Closed { .. } => vec2(84.0, 64.0),
            DuctLink::Valve { .. } => vec2(132.0, 84.0),
            _ => vec2(104.0, 84.0),
        },
    }
}

/// Whether a node is a mere dot.
pub(super) fn is_dot(d: &DuctDraft, n: NodeRef) -> bool {
    matches!(n, NodeRef::Link(i) if matches!(d.net().links[i], DuctLink::Junction { .. }))
}

/// Sides of a node where a wire can be plugged.
pub(super) fn sides(d: &DuctDraft, n: NodeRef) -> &'static [End] {
    match n {
        NodeRef::Link(i) => match &d.net().links[i] {
            // Until it is wired it can be an inlet or an outlet.
            DuctLink::Open { port, .. } if port.pipe == FREE => &[End::Left, End::Right],
            // It faces the pipe.
            DuctLink::Open { port, .. } => if port.end == End::Right { &[End::Left] } else { &[End::Right] },
            _ => &[End::Left, End::Right],
        },
        NodeRef::Injector(_) => &[End::Right],
        _ => &[End::Left, End::Right],
    }
}

/// Kind of a node, as printed on it.
pub(super) fn kind(d: &DuctDraft, n: NodeRef) -> &'static str {
    match n {
        NodeRef::Pipe(i) if d.silencer(i).is_some() => t!("Silencer"),
        NodeRef::Pipe(i) if d.net().pipes[i].head_port.is_some() => t!("Head port"),
        NodeRef::Pipe(_) => t!("Tube"),
        NodeRef::Volume(_) => t!("Chamber"),
        NodeRef::Injector(ALL_CYLINDERS) => t!("Single injector"),
        NodeRef::Injector(_) => t!("Injector"),
        NodeRef::Link(i) if d.carburettor(i).is_some() => t!("Carburettor"),
        NodeRef::Link(i) => link_name(&d.net().links[i]),
        NodeRef::Cylinder(_) => t!("Cylinder"),
    }
}

/// Name of a node; elements without one of their own have none.
pub(super) fn name(d: &DuctDraft, n: NodeRef) -> String {
    match n {
        NodeRef::Pipe(i) => d.net().pipes[i].name.clone(),
        NodeRef::Volume(v) => d.net().volumes[v].name.clone(),
        NodeRef::Injector(ALL_CYLINDERS) => String::new(),
        NodeRef::Cylinder(c) | NodeRef::Injector(c) => (c + 1).to_string(),
        NodeRef::Link(i) => match &d.net().links[i] {
            DuctLink::Compressor { turbo, .. } | DuctLink::Turbine { turbo, .. } => d.net().turbos[*turbo].name.clone(),
            _ => String::new(),
        },
    }
}

/// Name and icon of a kind of node in the menus.
pub(super) fn part(p: Part) -> (&'static str, &'static str) {
    match p {
        Part::Tube => (t!("Tube"), ic::RECTANGLE),
        Part::Chamber => (t!("Chamber (plenum, air box)"), ic::CUBE),
        Part::Junction => (t!("Junction"), ic::GIT_MERGE),
        Part::Restriction => (t!("Restriction"), ic::ARROWS_IN_LINE_HORIZONTAL),
        Part::Mouth => (t!("Inlet or outlet to the air"), ic::WIND),
        Part::Plug => (t!("Plug (duct end)"), ic::PROHIBIT),
        Part::Throttle => (t!("Throttle"), ic::GAUGE),
        Part::Filter => (t!("Air filter"), ic::FUNNEL),
        Part::Compressor => (t!("Compressor"), ic::FAN),
        Part::BlowOff => (t!("Blow-off valve"), ic::ARROW_LINE_UP),
        Part::Silencer => (t!("Silencer"), ic::SPEAKER_SLASH),
        Part::Turbine => (t!("Turbine"), ic::FAN),
        Part::Carburettor => (t!("Carburettor"), ic::GAS_PUMP),
        Part::Injector => (t!("Port injector"), ic::SYRINGE),
        Part::SingleInjector => (t!("Single injector (all cylinders)"), ic::SYRINGE),
        Part::Wastegate => (t!("Wastegate"), ic::ARROW_BEND_RIGHT_UP),
    }
}

/// Ink of a side of the engine.
pub(super) fn side_ink(side: Option<ValveKind>) -> Color32 {
    match side {
        Some(ValveKind::Intake) => accent2(),
        Some(ValveKind::Exhaust) => mix(theme::bad(), muted(), 0.25),
        None => muted(),
    }
}

/// Ink of the fuel.
pub(super) fn fuel_ink() -> Color32 {
    theme::good()
}

/// Main dimensions, as printed on the node.
fn dimensions(d: &DuctDraft, n: NodeRef) -> String {
    let mm = |v: f64| format!("{:.0}", v * 1e3);
    let net = d.net();
    match n {
        NodeRef::Pipe(i) => {
            let p = &net.pipes[i];
            let bore = if (p.d_left - p.d_right).abs() < 5e-4 { mm(p.d_left) } else { format!("{}→{}", mm(p.d_left), mm(p.d_right)) };
            format!("{} mm   Ø {bore}", mm(p.length))
        }
        NodeRef::Volume(v) => format!("{:.2} L", net.volumes[v].volume * 1e3),
        NodeRef::Cylinder(_) | NodeRef::Injector(_) => String::new(),
        NodeRef::Link(i) if d.carburettor(i).is_some() => {
            let venturi = d.carburettor(i).map_or(0.0, |c| net.pipes[c[0]].d_right);
            let bore = if let DuctLink::Throttle { bore, .. } = &net.links[i] { *bore } else { 0.0 };
            format!("Ø {} / {} mm", mm(bore), mm(venturi))
        }
        NodeRef::Link(i) => match &net.links[i] {
            DuctLink::Throttle { bore, .. } => format!("Ø {} mm", mm(*bore)),
            DuctLink::Orifice { diameter, .. } | DuctLink::Valve { diameter, .. } => format!("Ø {} mm", mm(*diameter)),
            DuctLink::Filter { filter, .. } => format!("{:.0} cm²", filter.area * 1e4),
            DuctLink::Compressor { turbo, .. } => format!("Ø {} mm", mm(net.turbos[*turbo].compressor.tip_diameter)),
            DuctLink::Turbine { turbo, .. } => format!("Ø {} mm", mm(net.turbos[*turbo].turbine.tip_diameter)),
            _ => String::new(),
        },
    }
}

/// State of a node on the drawing.
#[derive(Clone, Copy, Default)]
pub(super) struct Look {
    pub(super) selected: bool,
    pub(super) hovered: bool,
    pub(super) problem: bool,
    /// It cannot take the wire being drawn.
    pub(super) faded: bool,
}

/// Draws a node in the screen rectangle `r`.
pub(super) fn draw(p: &egui::Painter, d: &DuctDraft, n: NodeRef, side: Option<ValveKind>, r: Rect, zoom: f32, look: Look) {
    let fade = |c: Color32| if look.faded { mix(popup(), c, 0.3) } else { c };
    let fuel = matches!(n, NodeRef::Injector(_)) || matches!(n, NodeRef::Link(i) if d.carburettor(i).is_some());
    let ink = fade(if fuel { fuel_ink() } else { side_ink(side) });
    let border = if look.selected {
        Stroke::new(2.0_f32, accent())
    } else if look.problem {
        Stroke::new(1.6_f32, warn())
    } else {
        Stroke::new(1.0_f32, fade(if look.hovered { text() } else { edge() }))
    };
    if is_dot(d, n) {
        p.circle(r.center(), 0.5 * r.width(), popup(), border);
        p.circle_filled(r.center(), 0.22 * r.width(), ink);
        return;
    }
    let round = 9.0 * zoom;
    p.rect(r, round, popup(), border, StrokeKind::Inside);
    let title = 18.0 * zoom;
    // Too small to read: the drawing alone.
    let readable = zoom > 0.42;
    let body = if readable { Rect::from_min_max(r.min + vec2(0.0, title + 2.0 * zoom), r.max - vec2(0.0, 18.0 * zoom)) } else { r.shrink(4.0 * zoom) };
    if readable {
        let clip = p.with_clip_rect(r.shrink(2.0).intersect(p.clip_rect()));
        // Sizes by halves: each new one is drawn into the texture of the fonts.
        let pt = |v: f32| (v * zoom * 2.0).round().max(8.0) * 0.5;
        let at = r.min + vec2(10.0 * zoom, 0.5 * title + 2.0 * zoom);
        if matches!(n, NodeRef::Injector(_)) {
            clip.text(r.center(), Align2::CENTER_CENTER, format!("{} {}", kind(d, n), name(d, n)), strong(pt(11.0)), ink);
            return;
        }
        // The drawing tells pipes and volumes: their name is enough.
        let label = match n {
            NodeRef::Pipe(_) | NodeRef::Volume(_) => name(d, n),
            _ => format!("{} {}", kind(d, n), name(d, n)),
        };
        clip.text(at, Align2::LEFT_CENTER, label, strong(pt(11.0)), ink);
        clip.text(pos2(r.center().x, r.max.y - 10.0 * zoom), Align2::CENTER_CENTER, dimensions(d, n), font(pt(11.0)), fade(muted()));
    }
    drawing(p, d, n, body, zoom, fade(theme::soft()));
}

/// The drawing of an element, gas from left to right.
fn drawing(p: &egui::Painter, d: &DuctDraft, n: NodeRef, r: Rect, zoom: f32, ink: Color32) {
    let s = Stroke::new((1.4 * zoom).max(0.8), ink);
    let c = r.center();
    let z = |x: f32, y: f32| c + vec2(x, y) * zoom;
    let line = |a: Pos2, b: Pos2| {
        p.line_segment([a, b], s);
    };
    let net = d.net();
    // The way of the gas, on both sides of an element.
    let duct = |half: f32, from: f32, to: f32| {
        line(z(from, -half), z(to, -half));
        line(z(from, half), z(to, half));
    };
    match n {
        NodeRef::Pipe(i) => {
            let q = &net.pipes[i];
            // Length by its square root against 1 m, diameters against 100 mm.
            let w = 14.0 + 44.0 * (q.length as f32).sqrt().min(1.2);
            let h = |v: f64| (3.0 + v as f32 / 0.1 * 14.0).min(19.0);
            let (hl, hr) = (h(q.d_left), h(q.d_right));
            if let Some(f) = d.silencer(i) {
                let at = |x: f64| w * (2.0 * (x / q.length.max(1e-3)) as f32 - 1.0);
                let shell = Rect::from_two_pos(z(at(f.range.0), -hl - 6.0), z(at(f.range.1), hl + 6.0));
                p.rect(shell, 5.0 * zoom, ink.gamma_multiply(if f.perforate.absorbent.is_some() { 0.18 } else { 0.05 }), s, StrokeKind::Inside);
                if matches!(f.target, PerforateTarget::Pipe(_)) {
                    line(shell.left_center(), shell.right_center());
                }
            }
            let quad = vec![z(-w, -hl), z(w, -hr), z(w, hr), z(-w, hl)];
            p.add(Shape::convex_polygon(quad, ink.gamma_multiply(0.12), s));
        }
        NodeRef::Volume(v) => {
            let side = ((net.volumes[v].volume as f32 * 1e3).cbrt() * 14.0).clamp(12.0, 36.0);
            p.rect(Rect::from_center_size(c, vec2(side * 1.9, side) * zoom), 6.0 * zoom, ink.gamma_multiply(0.12), s, StrokeKind::Inside);
        }
        NodeRef::Cylinder(_) => {
            // Barrel, piston, and the two valves.
            p.rect_stroke(Rect::from_two_pos(z(-17.0, -18.0), z(17.0, 20.0)), 3.0 * zoom, s, StrokeKind::Inside);
            p.rect_filled(Rect::from_two_pos(z(-15.0, 2.0), z(15.0, 12.0)), 2.0 * zoom, ink.gamma_multiply(0.5));
            for (x, side) in [(-8.0, ValveKind::Intake), (8.0, ValveKind::Exhaust)] {
                let s = Stroke::new((2.4 * zoom).max(1.0), side_ink(Some(side)));
                p.line_segment([z(x - 5.0, -13.0), z(x + 5.0, -13.0)], s);
                p.line_segment([z(x, -13.0), z(x, -20.0)], s);
            }
        }
        NodeRef::Injector(_) => {
            line(z(0.0, -8.0), z(0.0, 8.0));
        }
        NodeRef::Link(i) if d.carburettor(i).is_some() => {
            // The venturi, its jet and the bowl under it, then the slide.
            for up in [-1.0, 1.0] {
                p.add(Shape::line([(-48.0, 14.0), (-34.0, 13.0), (-14.0, 7.0), (4.0, 13.0), (48.0, 14.0)].map(|(x, y)| z(x, up * y)).to_vec(), s));
            }
            let fuel = Stroke::new((1.8 * zoom).max(1.0), fuel_ink());
            p.rect_stroke(Rect::from_two_pos(z(-24.0, 15.0), z(-4.0, 24.0)), 2.0 * zoom, fuel, StrokeKind::Inside);
            p.line_segment([z(-14.0, 16.0), z(-14.0, 1.0)], fuel);
            p.line_segment([z(19.0, 12.0), z(33.0, -12.0)], Stroke::new((2.6 * zoom).max(1.0), ink));
            p.circle_filled(z(26.0, 0.0), 2.6 * zoom, ink);
        }
        NodeRef::Link(i) => match &net.links[i] {
            DuctLink::Throttle { .. } => {
                duct(13.0, -30.0, 30.0);
                p.line_segment([z(-7.0, 11.0), z(7.0, -11.0)], Stroke::new((2.6 * zoom).max(1.0), ink));
                p.circle_filled(c, 2.6 * zoom, ink);
            }
            DuctLink::Filter { .. } => {
                duct(13.0, -30.0, 30.0);
                p.add(Shape::line((0..=8).map(|k| z(if k % 2 == 0 { -5.0 } else { 5.0 }, -13.0 + 26.0 * k as f32 / 8.0)).collect(), s));
            }
            DuctLink::Orifice { .. } => {
                duct(13.0, -30.0, 30.0);
                line(z(0.0, -13.0), z(0.0, -4.0));
                line(z(0.0, 4.0), z(0.0, 13.0));
            }
            l @ (DuctLink::Compressor { .. } | DuctLink::Turbine { .. }) => {
                p.circle_stroke(c, 17.0 * zoom, s);
                let turn = if matches!(l, DuctLink::Turbine { .. }) { -0.9f32 } else { 0.9 };
                for k in 0..7 {
                    let a = k as f32 * std::f32::consts::TAU / 7.0;
                    line(z(4.0 * a.cos(), 4.0 * a.sin()), z(14.0 * (a + turn).cos(), 14.0 * (a + turn).sin()));
                }
            }
            DuctLink::Valve { .. } => {
                duct(9.0, -30.0, 30.0);
                p.add(Shape::convex_polygon(vec![z(0.0, -14.0), z(12.0, 0.0), z(0.0, 14.0), z(-12.0, 0.0)], popup(), s));
                // The spring that keeps it shut.
                p.add(Shape::line((0..=5).map(|k| z(if k % 2 == 0 { -3.0 } else { 3.0 }, -7.0 + 14.0 * k as f32 / 5.0)).collect(), s));
            }
            DuctLink::Open { port, .. } => {
                let dir = if port.pipe != FREE && port.end == End::Right { 1.0 } else { -1.0 };
                for k in 1..=3 {
                    let r = 6.0 * k as f32;
                    p.add(Shape::line((-3..=3).map(|i| i as f32 / 3.0 * 0.8).map(|a| z(dir * (r * a.cos() - 8.0), r * a.sin())).collect(), s));
                }
            }
            DuctLink::Closed { .. } => {
                p.line_segment([z(0.0, -11.0), z(0.0, 11.0)], Stroke::new((4.0 * zoom).max(1.5), ink));
            }
            _ => {}
        },
    }
}

/// How a node is named in a sentence or a list.
pub(super) fn title(d: &DuctDraft, n: NodeRef) -> String {
    let (kind, name) = (kind(d, n), name(d, n));
    if name.is_empty() {
        // Named after a neighbour.
        if let NodeRef::Link(i) = n
            && let Some(q) = DuctSystem::link_ports(&d.net().links[i]).iter().find_map(|p| d.net().pipes.get(p.pipe))
        {
            return tf!("{kind} ({})", q.name);
        }
        return kind.into();
    }
    format!("{kind} {name}")
}
