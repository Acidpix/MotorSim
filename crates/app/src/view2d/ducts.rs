//! Schematic layout of the duct graph, coloured by the gas state of every cell.

use eframe::egui::{self, Align2, Color32, FontId, Pos2, Rect, Sense, Stroke, Vec2};

use sim_core::engine::snapshot::{EngineGeometry, EngineSnapshot, LinkGeom};

use super::colors::{gas_color, lerp_color, pressure_diverging, temperature_color, wall_color};
use super::geom2d::{fill_poly, finite};
use super::{ColorBy, ViewOptions};

type Port = (usize, bool);

/// Virtual length (m) given to throttle / orifice elements and volume boxes.
const ELEM_LEN: f64 = 0.06;
const BOX_LEN: f64 = 0.10;
const ROW_STEP: f32 = 64.0;
const HALF_RANGE_PA: f64 = 50_000.0;

#[derive(Debug, Clone, Copy, PartialEq)]
enum Elem {
    Throttle,
    Orifice,
    Volume(usize),
}

#[derive(Debug, Clone, Copy)]
enum Item {
    Pipe { idx: usize, near_right: bool, u0: f64, row: f32 },
    Elem { kind: Elem, u0: f64, row: f32, d: f64 },
    Open { u: f64, row: f32, d: f64 },
    Closed { u: f64, row: f32, d: f64 },
}

#[derive(Default)]
struct Layout {
    items: Vec<Item>,
    visited: Vec<bool>,
    u_max: f64,
}

fn links_at(geom: &EngineGeometry, port: Port) -> Vec<&LinkGeom> {
    geom.links
        .iter()
        .filter(|l| match l {
            LinkGeom::Valves { port: p, .. } | LinkGeom::Open { port: p } | LinkGeom::Closed { port: p } | LinkGeom::Volume { port: p, .. } => *p == port,
            LinkGeom::Junction { ports } => ports.contains(&port),
            LinkGeom::Throttle { a, b } | LinkGeom::Orifice { a, b } | LinkGeom::Filter { a, b } | LinkGeom::Turbo { a, b, .. } => *a == port || *b == port,
        })
        .collect()
}

fn branch_offset(k: usize) -> f32 {
    if k == 0 { 0.0 } else { k.div_ceil(2) as f32 * ROW_STEP * if k % 2 == 1 { -1.0 } else { 1.0 } }
}

impl Layout {
    fn place(&mut self, geom: &EngineGeometry, pipe: usize, near_right: bool, u0: f64, row: f32, depth: usize) {
        if pipe >= geom.pipes.len() || self.visited[pipe] || depth > 24 {
            return;
        }
        self.visited[pipe] = true;
        let pg = &geom.pipes[pipe];
        let len = finite(pg.length, 0.1).max(0.01);
        let u1 = u0 + len;
        self.u_max = self.u_max.max(u1);
        self.items.push(Item::Pipe { idx: pipe, near_right, u0, row });
        let far: Port = (pipe, !near_right);
        let d_far = if far.1 { pg.d_right } else { pg.d_left };
        let mut branch = 0usize;
        for l in links_at(geom, far) {
            match l {
                LinkGeom::Open { .. } => self.items.push(Item::Open { u: u1, row, d: d_far }),
                LinkGeom::Closed { .. } => self.items.push(Item::Closed { u: u1, row, d: d_far }),
                LinkGeom::Valves { .. } => {}
                LinkGeom::Junction { ports } => {
                    for &(pp, e) in ports.iter().filter(|q| **q != far) {
                        // The end connected to the junction is the near end of the next pipe.
                        self.place(geom, pp, e, u1, row + branch_offset(branch), depth + 1);
                        branch += 1;
                    }
                }
                LinkGeom::Throttle { a, b } | LinkGeom::Orifice { a, b } | LinkGeom::Filter { a, b } | LinkGeom::Turbo { a, b, .. } => {
                    let kind = if matches!(l, LinkGeom::Throttle { .. }) { Elem::Throttle } else { Elem::Orifice };
                    let other = if *a == far { *b } else { *a };
                    self.items.push(Item::Elem { kind, u0: u1, row, d: d_far });
                    self.u_max = self.u_max.max(u1 + ELEM_LEN);
                    self.place(geom, other.0, other.1, u1 + ELEM_LEN, row, depth + 1);
                }
                LinkGeom::Volume { volume, .. } => {
                    self.items.push(Item::Elem { kind: Elem::Volume(*volume), u0: u1, row, d: d_far });
                    self.u_max = self.u_max.max(u1 + BOX_LEN);
                    for l2 in &geom.links {
                        if let LinkGeom::Volume { volume: v2, port: p2 } = l2
                            && v2 == volume
                            && *p2 != far
                        {
                            self.place(geom, p2.0, p2.1, u1 + BOX_LEN, row + branch_offset(branch), depth + 1);
                            branch += 1;
                        }
                    }
                }
            }
        }
    }
}

fn build_layout(geom: &EngineGeometry, exhaust: bool) -> Layout {
    let mut lay = Layout { visited: vec![false; geom.pipes.len()], ..Default::default() };
    for l in &geom.links {
        if let LinkGeom::Valves { exhaust: e, port, .. } = l
            && *e == exhaust
        {
            lay.place(geom, port.0, port.1, 0.0, 0.0, 0);
        }
    }
    lay
}

fn sound_icon(painter: &egui::Painter, pos: Pos2, dir: f32, size: f32, col: Color32) {
    for k in 1..=3 {
        let r = size * k as f32 / 3.0;
        let pts: Vec<Pos2> = (-4..=4).map(|i| {
            let a = i as f32 / 4.0 * 0.7;
            let ang = if dir > 0.0 { a } else { std::f32::consts::PI + a };
            Pos2::new(pos.x + r * ang.cos(), pos.y + r * ang.sin())
        }).collect();
        painter.add(egui::Shape::line(pts, Stroke::new(1.5_f32, col)));
    }
}

pub fn draw(ui: &mut egui::Ui, geom: &EngineGeometry, snap: &EngineSnapshot, opts: &ViewOptions) {
    let w = ui.available_width();
    let w = if w.is_finite() && w > 120.0 { w } else { 500.0 };
    let lays = [build_layout(geom, false), build_layout(geom, true)];
    // Pipes not reachable from the valves: stacked as isolated bands.
    let mut orphans: [Vec<usize>; 2] = [Vec::new(), Vec::new()];
    for (i, pg) in geom.pipes.iter().enumerate() {
        let side = pg.exhaust as usize;
        if !lays[0].visited.get(i).copied().unwrap_or(false) && !lays[1].visited.get(i).copied().unwrap_or(false) {
            orphans[side].push(i);
        }
    }
    let dmax = geom.pipes.iter().flat_map(|p| [p.d_left, p.d_right]).filter(|d| d.is_finite()).fold(0.01_f64, f64::max);
    let max_thick = (w / 14.0).clamp(14.0, 40.0);
    let thick = |d: f64| ((finite(d, dmax) / dmax) as f32 * max_thick).clamp(4.0, max_thick);

    let mut row_min = 0.0_f32;
    let mut row_max = 0.0_f32;
    for lay in &lays {
        for it in &lay.items {
            if let Item::Pipe { row, .. } = it {
                row_min = row_min.min(*row);
                row_max = row_max.max(*row);
            }
        }
    }
    let orphan_rows = orphans.iter().map(|o| o.len()).max().unwrap_or(0) as f32;
    let orphan_base = row_max;
    row_max += orphan_rows * ROW_STEP;
    let margin = max_thick + 14.0;
    let legend_h = 44.0;
    let height = ((row_max - row_min) + 2.0 * margin + legend_h + 20.0).max(180.0);
    let (resp, painter) = ui.allocate_painter(Vec2::new(w, height), Sense::hover());
    let rect = resp.rect;
    painter.rect_filled(rect, 0.0, Color32::from_rgb(24, 26, 30));
    let icon_half = 22.0_f32;
    let cx = rect.center().x;
    let cy = rect.top() + margin + 10.0 - row_min;
    let budget = (w * 0.5 - icon_half - 40.0).max(20.0);
    let u_max = lays.iter().map(|l| l.u_max).fold(0.0_f64, f64::max).max(orphans.iter().flatten().map(|&i| geom.pipes[i].length).fold(0.0, f64::max)).max(0.05);
    let sc = budget as f64 / u_max;

    // Cylinder icon.
    let icon = Rect::from_center_size(Pos2::new(cx, cy), Vec2::new(icon_half * 2.0, 60.0));
    painter.rect_filled(icon, 3.0, Color32::from_rgb(70, 72, 82));
    painter.rect_stroke(icon, 3.0, Stroke::new(1.5_f32, Color32::GRAY), egui::StrokeKind::Inside);
    let piston_y = icon.top() + 20.0 + 36.0 * (finite(snap.piston_from_tdc, 0.0) / finite(geom.stroke, 0.08).max(1e-3)).clamp(0.0, 1.0) as f32;
    painter.rect_filled(Rect::from_min_max(Pos2::new(icon.left() + 4.0, piston_y - 8.0), Pos2::new(icon.right() - 4.0, piston_y)), 1.0, Color32::from_rgb(180, 182, 192));

    let sample = |p: usize, k: usize| snap.pipes.get(p).and_then(|v| v.get(k)).copied();
    let color_of = |p: usize, k: usize| match sample(p, k) {
        Some(c) => gas_color(opts.color_by, c.p, c.t, c.y_burned, c.y_fuel, Some(HALF_RANGE_PA)),
        None => Color32::from_rgb(70, 70, 76),
    };

    let draw_pipe = |side_dir: f32, idx: usize, near_right: bool, u0: f64, row: f32| {
        let pg = &geom.pipes[idx];
        let len = finite(pg.length, 0.1).max(0.01);
        let n = pg.n_cells.max(1);
        let (d_near, d_far) = if near_right { (pg.d_right, pg.d_left) } else { (pg.d_left, pg.d_right) };
        let xs = |u: f64| cx + side_dir * (icon_half + (u * sc) as f32);
        let y = cy + row;
        let walls = snap.pipe_walls.get(idx).filter(|v| !v.is_empty());
        for i in 0..n {
            let (f0, f1) = (i as f64 / n as f64, (i + 1) as f64 / n as f64);
            let th0 = thick(d_near + (d_far - d_near) * f0) / 2.0;
            let th1 = thick(d_near + (d_far - d_near) * f1) / 2.0;
            let (x0, x1) = (xs(u0 + len * f0), xs(u0 + len * f1));
            let k = if near_right { n - 1 - i } else { i };
            let col = color_of(idx, k);
            fill_poly(&painter, vec![Pos2::new(x0, y - th0), Pos2::new(x1, y - th1), Pos2::new(x1, y + th1), Pos2::new(x0, y + th0)], col, Stroke::new(0.5_f32, col));
            if opts.wall_temperatures && let Some(wv) = walls {
                let t = wv[(k * wv.len() / n).min(wv.len() - 1)];
                let sc_ = Stroke::new(2.5_f32, wall_color(t));
                painter.line_segment([Pos2::new(x0, y - th0), Pos2::new(x1, y - th1)], sc_);
                painter.line_segment([Pos2::new(x0, y + th0), Pos2::new(x1, y + th1)], sc_);
            }
        }
        painter.text(Pos2::new(xs(u0 + len * 0.5), y + thick(d_near.max(d_far)) / 2.0 + 2.0), Align2::CENTER_TOP, &pg.name, FontId::proportional(9.0), Color32::from_rgb(150, 150, 160));
    };

    for (side, lay) in lays.iter().enumerate() {
        let dir = if side == 0 { -1.0 } else { 1.0 };
        let xs = |u: f64| cx + dir * (icon_half + (u * sc) as f32);
        // Link from the icon to the first pipe is implicit (the first pipe starts at the icon).
        for it in &lay.items {
            match *it {
                Item::Pipe { idx, near_right, u0, row } => draw_pipe(dir, idx, near_right, u0, row),
                Item::Elem { kind, u0, row, d } => {
                    let y = cy + row;
                    let th = thick(d);
                    match kind {
                        Elem::Throttle => {
                            let xm = xs(u0 + ELEM_LEN / 2.0);
                            painter.rect_filled(Rect::from_center_size(Pos2::new(xm, y), Vec2::new((ELEM_LEN * sc) as f32, th)), 0.0, Color32::from_rgb(60, 60, 66));
                            let open = finite(snap.throttle, 1.0).clamp(0.0, 1.0) as f32;
                            let a = (1.0 - open) * std::f32::consts::FRAC_PI_2;
                            let h = th * 0.5;
                            painter.line_segment([Pos2::new(xm - a.cos() * h, y - a.sin() * h), Pos2::new(xm + a.cos() * h, y + a.sin() * h)], Stroke::new(3.0_f32, Color32::from_rgb(240, 200, 60)));
                            painter.text(Pos2::new(xm, y - th / 2.0 - 2.0), Align2::CENTER_BOTTOM, format!("{:.0} %", open * 100.0), FontId::proportional(9.0), Color32::from_rgb(240, 200, 60));
                        }
                        Elem::Orifice => {
                            let xm = xs(u0 + ELEM_LEN / 2.0);
                            for sgn in [-1.0_f32, 1.0] {
                                painter.line_segment([Pos2::new(xm, y + sgn * th * 0.5), Pos2::new(xm, y + sgn * th * 0.17)], Stroke::new(3.0_f32, Color32::from_rgb(200, 200, 210)));
                            }
                        }
                        Elem::Volume(v) => {
                            let (xa, xb) = (xs(u0), xs(u0 + BOX_LEN));
                            let vol = geom.volumes.get(v).map(|x| x.1).unwrap_or(1e-3).max(1e-9);
                            let vmax = geom.volumes.iter().map(|x| x.1).fold(1e-9_f64, f64::max);
                            let hh = (30.0 + 50.0 * (vol / vmax).cbrt() as f32).min(110.0);
                            let col = match snap.volumes.get(v) {
                                Some(&(p, t)) => gas_color(opts.color_by, p, t, 0.0, 0.0, Some(HALF_RANGE_PA)),
                                None => Color32::from_rgb(70, 70, 76),
                            };
                            let r = Rect::from_two_pos(Pos2::new(xa, y - hh / 2.0), Pos2::new(xb, y + hh / 2.0));
                            painter.rect_filled(r, 3.0, col);
                            painter.rect_stroke(r, 3.0, Stroke::new(1.5_f32, Color32::from_rgb(200, 200, 210)), egui::StrokeKind::Inside);
                            if let Some((name, _)) = geom.volumes.get(v) {
                                painter.text(Pos2::new((xa + xb) / 2.0, y + hh / 2.0 + 2.0), Align2::CENTER_TOP, name, FontId::proportional(9.0), Color32::from_rgb(150, 150, 160));
                            }
                        }
                    }
                }
                Item::Open { u, row, d } => {
                    let _ = d;
                    sound_icon(&painter, Pos2::new(xs(u) + dir * 4.0, cy + row), dir, 16.0, Color32::from_rgb(240, 240, 120));
                }
                Item::Closed { u, row, d } => {
                    let th = thick(d);
                    painter.line_segment([Pos2::new(xs(u), cy + row - th / 2.0), Pos2::new(xs(u), cy + row + th / 2.0)], Stroke::new(4.0_f32, Color32::from_rgb(200, 200, 210)));
                }
            }
        }
        for (k, &idx) in orphans[side].iter().enumerate() {
            let near_right = false;
            draw_pipe(dir, idx, near_right, 0.0, orphan_base + (k as f32 + 1.0) * ROW_STEP);
        }
    }

    // Legend.
    let bar = Rect::from_min_size(Pos2::new(rect.left() + 12.0, rect.bottom() - 30.0), Vec2::new((w - 24.0).min(260.0), 10.0));
    let steps = 48;
    let (lo, hi, unit, lo_s, hi_s) = match opts.color_by {
        ColorBy::Temperature => (250.0, 2800.0, "T (K)", "250".to_string(), "2800".to_string()),
        ColorBy::Pressure => (-HALF_RANGE_PA, HALF_RANGE_PA, "p − 1 atm (kPa)", format!("{:.0}", -HALF_RANGE_PA / 1e3), format!("+{:.0}", HALF_RANGE_PA / 1e3)),
        ColorBy::Composition => (0.0, 1.0, "frais → gaz brûlés", "frais".to_string(), "brûlé".to_string()),
    };
    for i in 0..steps {
        let t = (i as f64 + 0.5) / steps as f64;
        let v = lo + (hi - lo) * t;
        let col = match opts.color_by {
            ColorBy::Temperature => temperature_color(v),
            ColorBy::Pressure => pressure_diverging(101_325.0 + v, HALF_RANGE_PA),
            ColorBy::Composition => lerp_color(super::colors::composition_color(0.0, 0.0), super::colors::composition_color(1.0, 0.0), t),
        };
        let x0 = bar.left() + bar.width() * i as f32 / steps as f32;
        painter.rect_filled(Rect::from_min_max(Pos2::new(x0, bar.top()), Pos2::new(x0 + bar.width() / steps as f32 + 0.5, bar.bottom())), 0.0, col);
    }
    let txt_col = Color32::from_rgb(200, 200, 210);
    painter.text(Pos2::new(bar.left(), bar.bottom() + 2.0), Align2::LEFT_TOP, lo_s, FontId::proportional(10.0), txt_col);
    painter.text(Pos2::new(bar.right(), bar.bottom() + 2.0), Align2::RIGHT_TOP, hi_s, FontId::proportional(10.0), txt_col);
    painter.text(Pos2::new(bar.center().x, bar.bottom() + 2.0), Align2::CENTER_TOP, unit, FontId::proportional(10.0), txt_col);
    painter.text(Pos2::new(rect.left() + 6.0, rect.top() + 4.0), Align2::LEFT_TOP, "ADMISSION", FontId::proportional(10.0), Color32::from_rgb(110, 180, 255));
    painter.text(Pos2::new(rect.right() - 6.0, rect.top() + 4.0), Align2::RIGHT_TOP, "ÉCHAPPEMENT", FontId::proportional(10.0), Color32::from_rgb(255, 120, 90));
}
