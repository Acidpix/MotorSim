//! Duct network coloured by the gas state of every cell: intake on the left, one row per cylinder in
//! the middle, exhaust on the right. Each element stands in the column of its distance from the
//! valves; elements that serve several cylinders are centred on the rows they serve.

use sim_core::{t, tf};
use std::collections::HashMap;

use eframe::egui::{self, Align2, Color32, Mesh, Pos2, Rect, Sense, Shape, Stroke, pos2, vec2};

use sim_core::engine::snapshot::{EngineGeometry, EngineSnapshot, InjectorPlace, LinkGeom};

use super::colors::{composition_color, gas_color, lerp_color, pressure_diverging, temperature_color, wall_color};
use super::fuel_parts::{self, CarburettorState};
use super::geom2d::finite;
use super::{ColorBy, ViewOptions};
use crate::theme;

type Port = (usize, bool);

const HALF_RANGE_PA: f64 = 50_000.0;
/// Above this number of cylinders the view opens on one cylinder only.
const ALL_UP_TO: usize = 8;

const BACK: Color32 = crate::theme::data::CANVAS;
const EDGE: Color32 = crate::theme::data::DUCT_EDGE;
const NAME: Color32 = crate::theme::data::DUCT_NAME;
const INTAKE: Color32 = crate::theme::data::INTAKE;
const EXHAUST: Color32 = crate::theme::data::EXHAUST;

/// An element of the network.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
enum Node {
    Pipe(usize),
    Volume(usize),
    /// Two-port element: index of its link.
    Link(usize),
}

/// A placed element.
#[derive(Debug, Clone)]
struct Placed {
    node: Node,
    exhaust: bool,
    /// Column, 0 next to the cylinders.
    rank: usize,
    /// Centre, in rows.
    row: f32,
    /// First and last row served (indices in the shown cylinders).
    span: (f32, f32),
    /// For a pipe: its right end is the one towards the cylinder.
    near_right: bool,
}

/// The whole placement: elements, connections (towards the cylinder first), number of rows.
#[derive(Debug, Default)]
struct Net {
    placed: Vec<Placed>,
    joins: Vec<(usize, usize)>,
    rows: usize,
}

fn link_ports(l: &LinkGeom) -> Vec<Port> {
    match l {
        LinkGeom::Valves { port, .. } | LinkGeom::Open { port } | LinkGeom::Closed { port } | LinkGeom::Volume { port, .. } => vec![*port],
        LinkGeom::Junction { ports } => ports.clone(),
        LinkGeom::Throttle { a, b } | LinkGeom::Orifice { a, b } | LinkGeom::Filter { a, b } | LinkGeom::Turbo { a, b, .. } => vec![*a, *b],
    }
}

/// Connections between elements: (node, pipe end used if it is a pipe) pairs.
fn edges(geom: &EngineGeometry) -> Vec<(Node, bool, Node, bool)> {
    let mut out = Vec::new();
    for (k, l) in geom.links.iter().enumerate() {
        match l {
            LinkGeom::Junction { ports } => {
                for (i, a) in ports.iter().enumerate() {
                    for b in &ports[i + 1..] {
                        out.push((Node::Pipe(a.0), a.1, Node::Pipe(b.0), b.1));
                    }
                }
            }
            LinkGeom::Volume { volume, port } => out.push((Node::Pipe(port.0), port.1, Node::Volume(*volume), false)),
            LinkGeom::Throttle { a, b } | LinkGeom::Orifice { a, b } | LinkGeom::Filter { a, b } | LinkGeom::Turbo { a, b, .. } => {
                out.push((Node::Pipe(a.0), a.1, Node::Link(k), false));
                out.push((Node::Pipe(b.0), b.1, Node::Link(k), true));
            }
            LinkGeom::Valves { .. } | LinkGeom::Open { .. } | LinkGeom::Closed { .. } => {}
        }
    }
    out
}

/// Places the network of the cylinders `shown` (rows in that order).
fn place(geom: &EngineGeometry, shown: &[usize]) -> Net {
    let edges = edges(geom);
    let mut adj: HashMap<Node, Vec<(Node, bool)>> = HashMap::new();
    for &(a, ea, b, eb) in &edges {
        adj.entry(a).or_default().push((b, eb));
        adj.entry(b).or_default().push((a, ea));
    }
    // Breadth-first from the valves of every cylinder, whatever is shown, so that the owners are known.
    struct Info {
        exhaust: bool,
        rank: usize,
        near_right: bool,
        cylinders: Vec<usize>,
    }
    let mut info: HashMap<Node, Info> = HashMap::new();
    let mut order: Vec<Node> = Vec::new();
    for l in &geom.links {
        if let LinkGeom::Valves { exhaust, port, cylinder, .. } = l {
            let n = Node::Pipe(port.0);
            info.entry(n).or_insert_with(|| {
                order.push(n);
                Info { exhaust: *exhaust, rank: 0, near_right: port.1, cylinders: Vec::new() }
            }).cylinders.push(*cylinder);
        }
    }
    let mut at = 0;
    while at < order.len() {
        let n = order[at];
        at += 1;
        let (exhaust, rank, cyl) = (info[&n].exhaust, info[&n].rank, info[&n].cylinders.clone());
        for &(m, end) in adj.get(&n).into_iter().flatten() {
            let i = info.entry(m).or_insert_with(|| {
                order.push(m);
                Info { exhaust, rank: rank + 1, near_right: end, cylinders: Vec::new() }
            });
            // Elements are visited by increasing rank: the cylinders of `n` are complete here.
            if i.rank == rank + 1 {
                for c in &cyl {
                    if !i.cylinders.contains(c) {
                        i.cylinders.push(*c);
                    }
                }
            }
        }
    }
    let row_of = |c: usize| shown.iter().position(|s| *s == c).map(|r| r as f32);
    let mut placed: Vec<Placed> = Vec::new();
    for n in &order {
        let i = &info[n];
        let rows: Vec<f32> = i.cylinders.iter().filter_map(|c| row_of(*c)).collect();
        if rows.is_empty() {
            continue; // serves hidden cylinders only
        }
        let (lo, hi) = rows.iter().fold((f32::MAX, f32::MIN), |(a, b), r| (a.min(*r), b.max(*r)));
        let row = rows.iter().sum::<f32>() / rows.len() as f32;
        placed.push(Placed { node: *n, exhaust: i.exhaust, rank: i.rank, row, span: (lo, hi), near_right: i.near_right });
    }
    // Rows: as many as cylinders, or as the fullest column needs.
    let mut columns: HashMap<(bool, usize), Vec<usize>> = HashMap::new();
    for (k, p) in placed.iter().enumerate() {
        columns.entry((p.exhaust, p.rank)).or_default().push(k);
    }
    let rows = columns.values().map(Vec::len).max().unwrap_or(1).max(shown.len());
    let shift = (rows - shown.len()) as f32 * 0.5;
    for p in &mut placed {
        p.row += shift;
        p.span = (p.span.0 + shift, p.span.1 + shift);
    }
    // One row at least between neighbours of a column, close to the wanted rows.
    for list in columns.values_mut() {
        list.sort_by(|a, b| placed[*a].row.total_cmp(&placed[*b].row).then(placed[*a].node.cmp(&placed[*b].node)));
        let want: Vec<f32> = list.iter().map(|k| placed[*k].row).collect();
        let mut y = want.clone();
        for i in 1..y.len() {
            y[i] = y[i].max(y[i - 1] + 1.0);
        }
        // Recentre each run of touching elements on its wanted rows.
        let mut i = 0;
        while i < y.len() {
            let mut j = i + 1;
            while j < y.len() && y[j] - y[j - 1] < 1.0 + 1e-4 {
                j += 1;
            }
            let d = (i..j).map(|k| want[k] - y[k]).sum::<f32>() / (j - i) as f32;
            let lowest = if i == 0 { 0.0 } else { y[i - 1] + 1.0 };
            let d = d.max(lowest - y[i]);
            y[i..j].iter_mut().for_each(|v| *v += d);
            i = j;
        }
        let over = (y[y.len() - 1] - (rows - 1) as f32).max(0.0);
        y.iter_mut().for_each(|v| *v -= over);
        for (k, v) in list.iter().zip(y) {
            placed[*k].row = v;
        }
    }
    let index: HashMap<Node, usize> = placed.iter().enumerate().map(|(k, p)| (p.node, k)).collect();
    let mut joins: Vec<(usize, usize)> = Vec::new();
    for (a, _, b, _) in &edges {
        if let (Some(&i), Some(&j)) = (index.get(a), index.get(b)) {
            let e = if placed[i].rank <= placed[j].rank { (i, j) } else { (j, i) };
            if i != j && !joins.contains(&e) {
                joins.push(e);
            }
        }
    }
    Net { placed, joins, rows }
}

/// Share of a column's width wanted by an element.
fn weight(geom: &EngineGeometry, n: Node) -> f32 {
    match n {
        Node::Pipe(i) => 0.5 + 1.6 * (finite(geom.pipes[i].length, 0.1).max(0.01) as f32).sqrt(),
        Node::Volume(_) => 0.8,
        Node::Link(k) => if matches!(geom.links[k], LinkGeom::Turbo { .. }) { 0.75 } else { 0.4 },
    }
}

/// Draws the network into the available space. Returns the cylinder clicked, if any.
pub fn draw(ui: &mut egui::Ui, geom: &EngineGeometry, snap: &EngineSnapshot, opts: &ViewOptions) -> Option<usize> {
    let avail = ui.available_size();
    let w = if avail.x.is_finite() { avail.x.max(200.0) } else { 600.0 };
    let n_cyl = geom.cylinders.len().max(1);
    let h = if avail.y.is_finite() && avail.y < 3000.0 { avail.y.max(100.0) } else { (60.0 + 46.0 * n_cyl as f32).min(700.0) };
    let (resp, painter) = ui.allocate_painter(vec2(w, h), Sense::hover());
    let rect = resp.rect;
    painter.rect_filled(rect, 8.0, BACK);
    let mut clicked = None;

    // Every cylinder, or the one shown in detail.
    let all_id = egui::Id::unique(("ducts_all", n_cyl));
    let mut all = ui.data(|d| d.get_temp::<bool>(all_id)).unwrap_or(n_cyl <= ALL_UP_TO);
    if n_cyl > 1 {
        let mut x = rect.center().x - 70.0;
        for (label, value) in [(t!("All"), true), (t!("Displayed cylinder"), false)] {
            let on = all == value;
            let g = painter.layout_no_wrap(label.into(), crate::theme::font(11.0), Color32::PLACEHOLDER);
            let r = Rect::from_min_size(pos2(x, rect.min.y + 4.0), g.size() + vec2(14.0, 4.0));
            let b = ui.interact(r, resp.id.with(label), Sense::click()).on_hover_cursor(egui::CursorIcon::PointingHand);
            if on || b.hovered() {
                painter.rect_filled(r, 6.0, if on { theme::accent().gamma_multiply(0.35) } else { crate::theme::data::DUCT_PART });
            }
            painter.galley_with_override_text_color(r.min + vec2(7.0, 2.0), g, if on { crate::theme::data::MARK } else { NAME });
            if b.clicked() {
                all = value;
                ui.data_mut(|d| d.insert_temp(all_id, value));
            }
            x = r.max.x + 4.0;
        }
    }
    let focus = snap.focus.min(n_cyl - 1);
    // Rows grouped by bank, in cylinder order.
    let mut shown: Vec<usize> = if all { (0..n_cyl).collect() } else { vec![focus] };
    shown.sort_by_key(|c| (geom.cylinders.get(*c).map_or(0, |g| g.bank), *c));
    let net = place(geom, &shown);

    // Space: title row, network, legend.
    let area = Rect::from_min_max(rect.min + vec2(12.0, 24.0), rect.max - vec2(12.0, 26.0));
    let row_h = area.height() / net.rows as f32;
    let y_of = |row: f32| area.min.y + (row + 0.5) * row_h;
    let cyl_w = 30.0f32;
    let cx = {
        // The middle moves so that both sides use the width for their number of columns.
        let need = |ex: bool| -> f32 { col_weights(geom, &net, ex).iter().sum::<f32>().max(0.5) };
        let (l, r) = (need(false), need(true));
        area.min.x + cyl_w / 2.0 + (area.width() - cyl_w) * (l / (l + r)).clamp(0.25, 0.75)
    };
    // Column edges on each side: near and far x.
    let mut cols: [Vec<(f32, f32)>; 2] = [Vec::new(), Vec::new()];
    for ex in [false, true] {
        let ws = col_weights(geom, &net, ex);
        let total: f32 = ws.iter().sum();
        let room = if ex { area.max.x - cx } else { cx - area.min.x } - cyl_w / 2.0 - 20.0;
        let gap = (room / (ws.len() as f32 + 1.0) * 0.22).clamp(3.0, 18.0);
        let k = (room - gap * ws.len() as f32) / total.max(1e-3);
        let dir = if ex { 1.0 } else { -1.0 };
        let mut x = cx + dir * cyl_w / 2.0;
        for wt in ws {
            let a = x + dir * gap;
            x = a + dir * wt * k;
            cols[ex as usize].push((a, x));
        }
    }
    let dmax = geom.pipes.iter().flat_map(|p| [p.d_left, p.d_right]).filter(|d| d.is_finite()).fold(0.01, f64::max);
    let max_thick = (row_h * 0.6).clamp(3.0, 34.0);
    let thick = |d: f64| ((finite(d, dmax) / dmax) as f32 * max_thick).max(2.0);
    let vmax = geom.volumes.iter().map(|v| v.1).fold(1e-9, f64::max);
    let vol_color = |v: usize| match snap.volumes.get(v) {
        Some(&(p, t)) => gas_color(opts.color_by, p, t, 0.0, 0.0, Some(HALF_RANGE_PA)),
        None => crate::theme::data::DUCT_EMPTY,
    };
    let cell = |p: usize, k: usize| snap.pipes.get(p).and_then(|v| v.get(k)).map_or(crate::theme::data::DUCT_EMPTY, |c| gas_color(opts.color_by, c.p, c.t, c.y_burned, c.y_fuel, Some(HALF_RANGE_PA)));

    // A plenum faces every row it feeds: intake volume with several runners towards the cylinders.
    let plenum: Vec<bool> = net
        .placed
        .iter()
        .enumerate()
        .map(|(k, p)| !p.exhaust && matches!(p.node, Node::Volume(_)) && net.joins.iter().filter(|j| j.1 == k && net.placed[j.0].rank < p.rank).count() > 1)
        .collect();
    // Box of every element.
    let boxes: Vec<Rect> = net
        .placed
        .iter()
        .zip(&plenum)
        .map(|(p, tall)| {
            let (a, b) = cols[p.exhaust as usize][p.rank];
            let y = y_of(p.row);
            let (half_h, width) = match p.node {
                // Pipes of one column keep their relative lengths.
                Node::Pipe(i) => {
                    let most = net.placed.iter().filter(|q| q.exhaust == p.exhaust && q.rank == p.rank).map(|q| weight(geom, q.node)).fold(1e-3, f32::max);
                    let g = &geom.pipes[i];
                    (0.5 * thick(g.d_left.max(g.d_right)), (b - a).abs() * weight(geom, p.node) / most)
                }
                Node::Volume(v) => {
                    let vol = geom.volumes.get(v).map_or(1e-3, |x| x.1);
                    let tall = if *tall { 0.5 * (p.span.1 - p.span.0) * row_h } else { 0.0 };
                    let size = (row_h * 0.42).min(8.0 + 30.0 * (vol / vmax).cbrt() as f32).max(3.0);
                    (tall + size, (b - a).abs().min(16.0 + 40.0 * (vol / vmax).cbrt() as f32))
                }
                Node::Link(k) => (if matches!(geom.links[k], LinkGeom::Turbo { .. }) { (row_h * 0.46).min(22.0) } else { 0.5 * max_thick + 2.0 }, (b - a).abs()),
            };
            let far = a + (b - a).signum() * width;
            Rect::from_two_pos(pos2(a, y - half_h), pos2(far, y + half_h))
        })
        .collect();
    // Volumes that span rows are centred on them.
    let boxes: Vec<Rect> = net.placed.iter().zip(boxes).zip(&plenum).map(|((p, r), tall)| {
        if *tall { Rect::from_center_size(pos2(r.center().x, y_of(0.5 * (p.span.0 + p.span.1))), r.size()) } else { r }
    }).collect();

    // Diameter and colour of an element where a connection meets it.
    let port = |k: usize, towards_cylinder: bool, y: f32| -> (Pos2, f32, Color32) {
        let (p, r) = (&net.placed[k], boxes[k]);
        let left = p.exhaust == towards_cylinder;
        let x = if left { r.min.x } else { r.max.x };
        match p.node {
            Node::Pipe(i) => {
                let g = &geom.pipes[i];
                let right_end = p.near_right == towards_cylinder;
                let d = if right_end { g.d_right } else { g.d_left };
                (pos2(x, r.center().y), 0.5 * thick(d), cell(i, if right_end { g.n_cells.max(1) - 1 } else { 0 }))
            }
            Node::Volume(v) => (pos2(x, y.clamp(r.min.y + 2.0, (r.max.y - 2.0).max(r.min.y + 2.0))), f32::INFINITY, vol_color(v)),
            Node::Link(_) => (pos2(x, r.center().y), f32::INFINITY, Color32::TRANSPARENT),
        }
    };
    // Connections: bands of gas from element to element.
    for &(a, b) in &net.joins {
        let (ra, rb) = (net.placed[a].rank, net.placed[b].rank);
        if ra == rb {
            // Same distance on both sides (loop): thin line at the far edge.
            let (pa, _, _) = port(a, false, boxes[b].center().y);
            let (pb, _, _) = port(b, false, boxes[a].center().y);
            let out = if net.placed[a].exhaust { 8.0 } else { -8.0 };
            painter.add(Shape::line(vec![pa, pa + vec2(out, 0.0), pb + vec2(out, 0.0), pb], Stroke::new(1.5_f32, EDGE)));
            continue;
        }
        let (pa, ha, ca) = port(a, false, boxes[b].center().y);
        let (pb, hb, cb) = port(b, true, pa.y);
        let pa = if ha.is_infinite() { port(a, false, pb.y).0 } else { pa };
        let (ha, hb) = match (ha.is_finite(), hb.is_finite()) {
            (true, true) => (ha, hb),
            (true, false) => (ha, ha),
            (false, true) => (hb, hb),
            _ => (2.0, 2.0),
        };
        let ca = if ca == Color32::TRANSPARENT { cb } else { ca };
        let cb = if cb == Color32::TRANSPARENT { ca } else { cb };
        band(&painter, pa, ha, ca, pb, hb, cb);
    }
    // Ports of the head to the cylinders.
    for (k, p) in net.placed.iter().enumerate().filter(|(_, p)| p.rank == 0) {
        let (at, half, col) = port(k, true, 0.0);
        let dir = if p.exhaust { 1.0 } else { -1.0 };
        band(&painter, pos2(cx + dir * cyl_w / 2.0, at.y), half * 0.8, col, at, half, col);
    }
    // A carburettor stands over the joint of its two pipes; its slide is the throttle.
    let placed_pipe = |i: usize| net.placed.iter().position(|p| p.node == Node::Pipe(i));
    let carbs: Vec<_> = geom.carburettors.iter().enumerate().filter_map(|(i, k)| Some((i, *k, fuel_parts::venturi(geom, k)?, placed_pipe(k.inlet.0)?, placed_pipe(k.outlet.0)?))).collect();
    // Elements.
    for (p, r) in net.placed.iter().zip(&boxes) {
        let r = *r;
        let mut tip: Option<String> = None;
        let mut name: Option<&str> = None;
        match p.node {
            Node::Pipe(i) => {
                let g = &geom.pipes[i];
                // The left end of the pipe is on the left of the drawing on the exhaust side when it
                // faces the cylinder, and the other way round.
                let left_first = p.exhaust != p.near_right;
                let (d0, d1) = if left_first { (g.d_left, g.d_right) } else { (g.d_right, g.d_left) };
                let n = g.n_cells.max(1);
                let y = r.center().y;
                if let Some(s) = geom.silencers.iter().find(|s| s.pipe == i) {
                    // Silencer: shell around the perforated part of its core.
                    let l = finite(g.length, 0.1).max(1e-3);
                    let (f0, f1) = ((s.range.0 / l) as f32, (s.range.1 / l) as f32);
                    let (f0, f1) = if left_first { (f0, f1) } else { (1.0 - f1, 1.0 - f0) };
                    let half = (r.height() * 1.15).min(row_h * 0.5);
                    let shell = Rect::from_min_max(pos2(r.min.x + f0 * r.width(), y - half), pos2(r.min.x + f1 * r.width(), y + half));
                    let col = s.shell.map_or(crate::theme::data::DUCT_SHELL, vol_color);
                    painter.rect(shell, 5.0, col.gamma_multiply(0.55), Stroke::new(1.2_f32, EDGE), egui::StrokeKind::Inside);
                }
                let mut m = Mesh::default();
                let walls = snap.pipe_walls.get(i).filter(|v| !v.is_empty());
                for c in 0..n {
                    let (f0, f1) = (c as f32 / n as f32, (c + 1) as f32 / n as f32);
                    let k = if left_first { c } else { n - 1 - c };
                    let half = |f: f32| 0.5 * thick(d0 + (d1 - d0) * f as f64);
                    let (x0, x1) = (r.min.x + r.width() * f0, r.min.x + r.width() * f1);
                    quad(&mut m, [pos2(x0, y - half(f0)), pos2(x1, y - half(f1)), pos2(x1, y + half(f1)), pos2(x0, y + half(f0))], cell(i, k), cell(i, k));
                    let edge = match walls.filter(|_| opts.wall_temperatures) {
                        Some(w) => Stroke::new(2.5_f32, wall_color(w[(k * w.len() / n).min(w.len() - 1)])),
                        None => Stroke::new(1.0_f32, EDGE),
                    };
                    for s in [-1.0f32, 1.0] {
                        painter.line_segment([pos2(x0, y + s * half(f0)), pos2(x1, y + s * half(f1))], edge);
                    }
                }
                painter.add(Shape::mesh(m));
                if geom.silencers.iter().any(|s| s.pipe == i) {
                    let half = 0.5 * thick(d0.min(d1));
                    for s in [-1.0, 1.0] {
                        painter.extend(Shape::dotted_line(&[pos2(r.min.x + 4.0, y + s * half), pos2(r.max.x - 4.0, y + s * half)], crate::theme::data::MARK, 5.0, 1.0));
                    }
                }
                let state = snap.pipes.get(i).filter(|c| !c.is_empty()).map(|c| {
                    let n = c.len() as f64;
                    (c.iter().map(|x| x.p).sum::<f64>() / n, c.iter().map(|x| x.t).sum::<f64>() / n)
                });
                tip = Some(tf!("{}: {:.0} mm × Ø {:.0} mm{}", g.name, g.length * 1e3, g.d_left.max(g.d_right) * 1e3, describe(state)));
                if !carbs.iter().any(|x| [x.1.inlet.0, x.1.outlet.0].contains(&i)) {
                    name = Some(&g.name);
                }
            }
            Node::Volume(v) => {
                painter.rect(r, 5.0, vol_color(v), Stroke::new(1.2_f32, EDGE), egui::StrokeKind::Inside);
                if let Some((n, vol)) = geom.volumes.get(v) {
                    tip = Some(tf!("{n}: {:.2} L{}", vol * 1e3, describe(snap.volumes.get(v).copied())));
                    name = Some(n);
                }
            }
            Node::Link(k) => {
                let c = r.center();
                match &geom.links[k] {
                    LinkGeom::Throttle { a, b } if carbs.iter().any(|x| [a.0, b.0].contains(&x.1.outlet.0)) => {
                        // Plain duct: the throttle is the slide of the carburettor.
                        let end = |port: Port| {
                            let g = &geom.pipes[port.0];
                            (0.5 * thick(if port.1 { g.d_right } else { g.d_left }), cell(port.0, if port.1 { g.n_cells.max(1) - 1 } else { 0 }))
                        };
                        let ((ha, ca), (hb, cb)) = (end(*b), end(*a));
                        band(&painter, pos2(r.min.x, c.y), ha, ca, pos2(r.max.x, c.y), hb, cb);
                    }
                    LinkGeom::Throttle { .. } => {
                        let open = finite(snap.throttle, 1.0).clamp(0.0, 1.0) as f32;
                        painter.rect(Rect::from_center_size(c, vec2(r.width(), r.height())), 2.0, crate::theme::data::DUCT_PART, Stroke::new(1.0_f32, EDGE), egui::StrokeKind::Inside);
                        let a = open * std::f32::consts::FRAC_PI_2;
                        let d = vec2(a.sin(), -a.cos()) * (0.5 * r.height() - 1.5);
                        painter.line_segment([c - d, c + d], Stroke::new(2.5_f32, crate::theme::data::PETROL));
                        tip = Some(tf!("Throttle open at {:.0} %", open * 100.0));
                    }
                    LinkGeom::Filter { .. } => {
                        painter.rect(r, 2.0, crate::theme::data::DUCT_PART, Stroke::new(1.0_f32, EDGE), egui::StrokeKind::Inside);
                        let n = 4;
                        let zig: Vec<Pos2> = (0..=2 * n).map(|i| pos2(if i % 2 == 0 { r.min.x + 2.0 } else { r.max.x - 2.0 }, r.min.y + r.height() * i as f32 / (2 * n) as f32)).collect();
                        painter.add(Shape::line(zig, Stroke::new(1.3_f32, crate::theme::data::FILTER_PLEAT)));
                        tip = Some(t!("Air filter").into());
                    }
                    LinkGeom::Turbo { turbine, turbo, .. } => {
                        let rad = 0.5 * r.height().min(r.width());
                        painter.circle(c, rad, crate::theme::data::DUCT_PART, Stroke::new(1.5_f32, EDGE));
                        let speed = snap.turbos.get(*turbo).map_or(0.0, |t| t.0);
                        // Slowed down a hundred times: at real speed the wheel would only flicker.
                        let a0 = ((speed * 0.01 * snap.time) % std::f64::consts::TAU) as f32;
                        for i in 0..6 {
                            let a = a0 + i as f32 * std::f32::consts::TAU / 6.0;
                            painter.line_segment([c, c + vec2(a.cos(), a.sin()) * rad * 0.8], Stroke::new(1.5_f32, if *turbine { EXHAUST } else { INTAKE }));
                        }
                        tip = Some(tf!("{}: {:.0} rpm", if *turbine { t!("Turbine") } else { t!("Compressor") }, speed * 60.0 / std::f64::consts::TAU));
                    }
                    _ => {
                        for s in [-1.0f32, 1.0] {
                            painter.line_segment([pos2(c.x, c.y + s * r.height() * 0.5), pos2(c.x, c.y + s * r.height() * 0.14)], Stroke::new(3.0_f32, crate::theme::data::DUCT_ROD));
                        }
                        tip = Some(t!("Restriction or valve").into());
                    }
                }
            }
        }
        if let Some(n) = name {
            // Under the element, when it fits in its column and row.
            let (a, b) = cols[p.exhaust as usize][p.rank];
            let g = painter.layout_no_wrap(n.into(), crate::theme::font(10.0), NAME);
            let tall = r.height() > row_h;
            if row_h > 30.0 && g.size().x < (b - a).abs() + 14.0 && !tall {
                painter.galley(pos2(r.center().x - g.size().x / 2.0, r.max.y + 1.0), g, NAME);
            }
        }
        if let Some(t) = tip {
            ui.interact(r.expand2(vec2(0.0, 3.0)), resp.id.with(p.node_key()), Sense::hover()).on_hover_text(t);
        }
        // Open and closed ends.
        if let Node::Pipe(i) = p.node {
            let far = !p.near_right;
            for l in geom.links.iter().filter(|l| link_ports(l).contains(&(i, far))) {
                let dir = if p.exhaust { 1.0f32 } else { -1.0 };
                let x = if p.exhaust { r.max.x } else { r.min.x };
                match l {
                    LinkGeom::Open { .. } => waves(&painter, pos2(x + dir * 3.0, r.center().y), dir, (row_h * 0.3).clamp(5.0, 13.0)),
                    LinkGeom::Closed { .. } => {
                        painter.line_segment([pos2(x, r.min.y - 1.0), pos2(x, r.max.y + 1.0)], Stroke::new(3.0_f32, crate::theme::data::DUCT_ROD));
                    }
                    _ => {}
                }
            }
        }
    }
    for &(i, k, v, a, b) in &carbs {
        let at_throat = pos2(0.5 * (boxes[a].max.x + boxes[b].min.x), boxes[b].center().y);
        // As wide as the pipes are thick, unless that does not fit in its row.
        let scale = (thick(v.d[1] as f64) / v.d[1]).min(0.45 * row_h / fuel_parts::HEIGHT.1).max(0.1);
        let at = |x: f32, y: f32| at_throat + vec2(x, -y) * scale;
        let n = |i: usize| geom.pipes[i].n_cells.max(1);
        let flow = snap.jet_flows.get(i).copied().unwrap_or(0.0);
        let state = CarburettorState {
            opening: finite(snap.throttle, 1.0) as f32,
            flow: finite(flow / k.full_mass.max(1e-9), 0.0).max(0.0) as f32,
            time: finite(snap.time, 0.0),
            gas: [cell(k.inlet.0, if k.inlet.1 { n(k.inlet.0) - 1 } else { 0 }), cell(k.outlet.0, if k.outlet.1 { n(k.outlet.0) - 1 } else { 0 })],
        };
        fuel_parts::carburettor(&painter, &v, &state, &at);
        let area = Rect::from_two_pos(at(-fuel_parts::HALF_LENGTH, fuel_parts::HEIGHT.0), at(fuel_parts::HALF_LENGTH, -fuel_parts::HEIGHT.1));
        painter.text(pos2(area.center().x, area.max.y + 1.0), Align2::CENTER_TOP, t!("carburettor"), crate::theme::font(10.0), NAME);
        ui.interact(area, resp.id.with(("carburettor", i)), Sense::hover()).on_hover_text(tf!("Slide carburettor\nslide open at {:.0} % · main jet {:.2} mm · fuel {:.2} g/s", state.opening.clamp(0.0, 1.0) * 100.0, k.main_jet * 1e3, finite(flow, 0.0) * 1e3));
    }
    // Injectors: on the intake pipe of each cylinder, or in its chamber (drawn with the cylinder below).
    if let Some(InjectorPlace::Port(_)) = geom.injector.map(|i| i.place) {
        // A single injector is drawn once, and sprays whenever a cylinder asks for fuel.
        let single = geom.single_point().is_some();
        for (cylinder, &(pipe, at)) in geom.injector_sites.iter().enumerate().take(if single { 1 } else { usize::MAX }) {
            if !single && !shown.contains(&cylinder) {
                continue;
            }
            let Some(k) = placed_pipe(pipe) else { continue };
            let r = boxes[k];
            let f = (finite(at, 0.05) / geom.pipes[pipe].length.max(1e-3)).clamp(0.05, 0.95) as f32;
            let tip = pos2(r.max.x - f * r.width(), r.min.y);
            let size = (row_h * 0.3).clamp(10.0, 34.0);
            fuel_parts::injector(&painter, tip, vec2(-0.42, -0.91), size);
            if if single { (0..n_cyl).any(|c| snap.injecting(c)) } else { snap.injecting(cylinder) } {
                fuel_parts::drops(&painter, tip, vec2(0.7 * size, 0.9 * r.height()), 0.25, 24, finite(snap.time, 0.0), 1.4);
            }
        }
    }
    // Cylinders, one per row; a click shows it in detail in the other views.
    let shift = (net.rows - shown.len()) as f32 * 0.5;
    for (row, &c) in shown.iter().enumerate() {
        let ch = (row_h * 0.84).min(74.0);
        let r = Rect::from_center_size(pos2(cx, y_of(row as f32 + shift)), vec2(cyl_w, ch));
        let on = n_cyl > 1 && c == focus;
        painter.rect_filled(r, 4.0, crate::theme::data::DUCT_CYLINDER);
        if let Some(s) = snap.cylinders.get(c) {
            // Gas above the piston, piston at its height.
            let x = (finite(s.piston_from_tdc, 0.0) / finite(geom.stroke, 0.08).max(1e-3)).clamp(0.0, 1.0) as f32;
            let ph = (ch * 0.22).max(2.0);
            let top = r.min.y + 2.0 + x * (ch - ph - 5.0);
            let t = if s.burning { s.t_burned * s.burned_fraction + s.t_unburned * (1.0 - s.burned_fraction) } else { s.t_unburned };
            painter.rect_filled(Rect::from_min_max(r.min + vec2(2.0, 1.5), pos2(r.max.x - 2.0, top)), 2.0, gas_color(opts.color_by, s.p, t, s.burned_fraction, 0.0, None));
            painter.rect_filled(Rect::from_min_size(pos2(r.min.x + 2.0, top), vec2(cyl_w - 4.0, ph)), 1.0, crate::theme::data::DUCT_PISTON);
        }
        if matches!(geom.injector.map(|i| i.place), Some(InjectorPlace::Chamber(_))) {
            let tip = pos2(r.center().x, r.min.y + 1.5);
            fuel_parts::injector(&painter, tip, vec2(0.0, -1.0), (ch * 0.22).clamp(7.0, 16.0));
            if snap.injecting(c) {
                fuel_parts::drops(&painter, tip, vec2(0.0, ch * 0.3), 0.6, 16, finite(snap.time, 0.0), 1.2);
            }
        }
        painter.rect_stroke(r, 4.0, Stroke::new(if on { 2.0 } else { 1.0_f32 }, if on { theme::accent() } else { EDGE }), egui::StrokeKind::Outside);
        if ch > 13.0 {
            let at = r.center();
            for (d, col) in [(vec2(1.0, 1.0), crate::theme::data::SHADE_STRONG), (vec2(0.0, 0.0), crate::theme::data::MARK)] {
                painter.text(at + d, Align2::CENTER_CENTER, c + 1, crate::theme::font(12.0), col);
            }
        }
        if n_cyl > 1 && ui.interact(r, resp.id.with(("cyl", c)), Sense::click()).on_hover_text(tf!("Cylinder {}: click to show it in detail", c + 1)).clicked() {
            clicked = Some(c);
        }
    }
    painter.text(rect.min + vec2(8.0, 6.0), Align2::LEFT_TOP, t!("INTAKE"), crate::theme::font(10.0), INTAKE);
    painter.text(pos2(rect.max.x - 8.0, rect.min.y + 6.0), Align2::RIGHT_TOP, t!("EXHAUST"), crate::theme::font(10.0), EXHAUST);
    if geom.pipes.is_empty() {
        painter.text(pos2(cx, rect.max.y - 40.0), Align2::CENTER_CENTER, t!("Engine without ducts: valves connected to reservoirs."), crate::theme::font(12.0), NAME);
    }
    colour_legend(&painter, pos2(rect.min.x + 10.0, rect.max.y - 13.0), opts.color_by);
    clicked
}

impl Placed {
    /// Stable key of the element for the hover areas.
    fn node_key(&self) -> (u8, usize) {
        match self.node {
            Node::Pipe(i) => (0, i),
            Node::Volume(i) => (1, i),
            Node::Link(i) => (2, i),
        }
    }
}

fn col_weights(geom: &EngineGeometry, net: &Net, exhaust: bool) -> Vec<f32> {
    let n = net.placed.iter().filter(|p| p.exhaust == exhaust).map(|p| p.rank + 1).max().unwrap_or(0);
    let mut v = vec![0.0f32; n];
    for p in net.placed.iter().filter(|p| p.exhaust == exhaust) {
        v[p.rank] = v[p.rank].max(weight(geom, p.node));
    }
    v
}

fn describe(state: Option<(f64, f64)>) -> String {
    state.map_or(String::new(), |(p, t)| tf!("\n{:.2} bar · {:.0} °C on average", p / 1e5, t - 273.15))
}

fn quad(m: &mut Mesh, p: [Pos2; 4], left: Color32, right: Color32) {
    let i = m.vertices.len() as u32;
    for (q, c) in p.iter().zip([left, right, right, left]) {
        m.colored_vertex(*q, c);
    }
    m.add_triangle(i, i + 1, i + 2);
    m.add_triangle(i, i + 2, i + 3);
}

/// Smooth band from `a` (half height `ha`) to `b`.
fn band(painter: &egui::Painter, a: Pos2, ha: f32, ca: Color32, b: Pos2, hb: f32, cb: Color32) {
    let n = if (a.y - b.y).abs() < 0.5 { 1 } else { 14 };
    let at = |f: f32| {
        let s = f * f * (3.0 - 2.0 * f);
        (a.x + (b.x - a.x) * f, a.y + (b.y - a.y) * s, ha + (hb - ha) * f)
    };
    let mut m = Mesh::default();
    let (mut top, mut low) = (Vec::with_capacity(n + 1), Vec::with_capacity(n + 1));
    for i in 0..=n {
        let f = i as f32 / n as f32;
        let (x, y, h) = at(f);
        let c = lerp_color(ca, cb, f as f64);
        m.colored_vertex(pos2(x, y - h), c);
        m.colored_vertex(pos2(x, y + h), c);
        top.push(pos2(x, y - h));
        low.push(pos2(x, y + h));
        if i > 0 {
            let k = 2 * i as u32;
            m.add_triangle(k - 2, k - 1, k);
            m.add_triangle(k - 1, k, k + 1);
        }
    }
    painter.add(Shape::mesh(m));
    for l in [top, low] {
        painter.add(Shape::line(l, Stroke::new(1.0_f32, EDGE)));
    }
}

/// Sound leaving an open end.
fn waves(painter: &egui::Painter, pos: Pos2, dir: f32, size: f32) {
    for k in 1..=3 {
        let r = size * k as f32 / 3.0;
        let pts: Vec<Pos2> = (-4..=4).map(|i| i as f32 / 4.0 * 0.7).map(|a| pos2(pos.x + dir * r * a.cos(), pos.y + r * a.sin())).collect();
        painter.add(Shape::line(pts, Stroke::new(1.4_f32, crate::theme::data::PRESSURE_TRACE)));
    }
}

/// Scale of the gas colours, its left end at `at` (vertical centre).
pub fn colour_legend(painter: &egui::Painter, at: Pos2, color_by: ColorBy) {
    let (lo, hi, unit, lo_s, hi_s) = match color_by {
        ColorBy::Temperature => (250.0, 2800.0, t!("gas temperature (K)"), "250".to_string(), "2800".to_string()),
        ColorBy::Pressure => (-HALF_RANGE_PA, HALF_RANGE_PA, t!("difference from 1 atm (kPa)"), format!("{:.0}", -HALF_RANGE_PA / 1e3), format!("+{:.0}", HALF_RANGE_PA / 1e3)),
        ColorBy::Composition => (0.0, 1.0, "composition", t!("fresh").to_string(), t!("burned").to_string()),
    };
    scale(painter, at, (&lo_s, &hi_s), unit, |t| {
        let v = lo + (hi - lo) * t;
        match color_by {
            ColorBy::Temperature => temperature_color(v),
            ColorBy::Pressure => pressure_diverging(101_325.0 + v, HALF_RANGE_PA),
            ColorBy::Composition => lerp_color(composition_color(0.0, 0.0), composition_color(1.0, 0.0), t),
        }
    });
}

/// Scale of the colours of the part temperatures, its left end at `at`.
pub fn wall_legend(painter: &egui::Painter, at: Pos2) {
    let (lo, hi) = super::colors::WALL_RANGE_K;
    let c = |k: f64| format!("{:.0}", k - 273.15);
    scale(painter, at, (&c(lo), &c(hi)), t!("temperature of the parts (°C)"), |t| wall_color(lo + (hi - lo) * t));
}

/// A bar of colours from `colour(0)` to `colour(1)` between its two values, then its unit.
fn scale(painter: &egui::Painter, at: Pos2, (lo_s, hi_s): (&str, &str), unit: &str, colour: impl Fn(f64) -> Color32) {
    let y = at.y;
    let txt = crate::theme::data::DUCT_ROD;
    let r = painter.text(at, Align2::LEFT_CENTER, lo_s, crate::theme::font(10.0), txt);
    let bar = Rect::from_min_size(pos2(r.max.x + 6.0, y - 4.0), vec2(130.0, 8.0));
    let steps = 40;
    let mut m = Mesh::default();
    for i in 0..steps {
        let col = |k: usize| colour(k as f64 / steps as f64);
        let x = |k: usize| bar.min.x + bar.width() * k as f32 / steps as f32;
        quad(&mut m, [pos2(x(i), bar.min.y), pos2(x(i + 1), bar.min.y), pos2(x(i + 1), bar.max.y), pos2(x(i), bar.max.y)], col(i), col(i + 1));
    }
    painter.add(Shape::mesh(m));
    let r = painter.text(pos2(bar.max.x + 6.0, y), Align2::LEFT_CENTER, hi_s, crate::theme::font(10.0), txt);
    painter.text(pos2(r.max.x + 10.0, y), Align2::LEFT_CENTER, unit, crate::theme::font(10.0), NAME);
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_pipe_of_every_preset_has_its_own_place() {
        let dir = concat!(env!("CARGO_MANIFEST_DIR"), "/../../presets");
        for e in std::fs::read_dir(dir).unwrap() {
            let path = e.unwrap().path();
            if path.extension().is_none_or(|x| x != "toml") {
                continue;
            }
            let cfg = crate::host::load_config(&path.to_string_lossy()).unwrap();
            let geom = crate::host::build_model(&cfg).unwrap().geometry();
            let n = geom.cylinders.len();
            let net = place(&geom, &(0..n).collect::<Vec<_>>());
            let pipes = net.placed.iter().filter(|p| matches!(p.node, Node::Pipe(_))).count();
            assert_eq!(pipes, geom.pipes.len(), "{}: pipes placed", path.display());
            for (i, a) in net.placed.iter().enumerate() {
                assert!(a.row >= -1e-3 && a.row <= net.rows as f32 - 1.0 + 1e-3, "{}: {a:?} outside", path.display());
                for b in &net.placed[i + 1..] {
                    let same = a.exhaust == b.exhaust && a.rank == b.rank;
                    assert!(!same || (a.row - b.row).abs() > 0.999, "{}: {a:?} over {b:?}", path.display());
                }
            }
            // One cylinder: its own ports, not the others'.
            if n > 1 {
                let one = place(&geom, &[1]);
                let heads = one.placed.iter().filter(|p| p.rank == 0).count();
                assert_eq!(heads, 2, "{}", path.display());
                assert!(one.placed.len() < net.placed.len());
            }
        }
    }
}
