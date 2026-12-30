//! Places of the nodes: a whole network laid out from the cylinders outwards, or room for a few new nodes among
//! those already placed, which never move.

use std::collections::HashMap;

use eframe::egui::{Pos2, Rect, Vec2, pos2, vec2};
use sim_core::engine::ducts::draft::{DuctDraft, Places};
use sim_core::flow::face::End;

use super::node::size;

/// Space between two columns and between two rows.
pub(super) const GAP: Vec2 = vec2(40.0, 22.0);

fn point(p: [f32; 2]) -> Pos2 {
    pos2(p[0], p[1])
}

/// The places of every node of `d`: those of `known`, and new ones for the others.
pub(super) fn complete(d: &DuctDraft, known: &Places) -> Places {
    let sizes: HashMap<String, Vec2> = d.nodes().into_iter().map(|n| (d.key(n), size(d, n))).collect();
    let placed = sizes.keys().filter(|k| known.contains_key(*k)).count();
    if placed * 2 < sizes.len() {
        return whole(d, &sizes);
    }
    let mut out: Places = known.iter().filter(|(k, _)| sizes.contains_key(*k)).map(|(k, p)| (k.clone(), *p)).collect();
    let wires = d.wires();
    // Beside what they are wired to; those that wait for one another take their turn.
    let mut left: Vec<String> = d.nodes().into_iter().map(|n| d.key(n)).filter(|k| !out.contains_key(k)).collect();
    while !left.is_empty() {
        let near = |k: &String, out: &Places| -> Vec<Pos2> {
            wires
                .iter()
                .filter_map(|w| if w.a.node == *k { Some(&w.b.node) } else if w.b.node == *k { Some(&w.a.node) } else { None })
                .filter_map(|n| out.get(n).copied().map(point))
                .collect()
        };
        let i = (0..left.len()).max_by_key(|&i| (near(&left[i], &out).len(), std::cmp::Reverse(i))).unwrap_or(0);
        let k = left.remove(i);
        let around = near(&k, &out);
        let at = if k.starts_with("i:") && !around.is_empty() {
            around[0] - vec2(0.0, 76.0)
        } else if around.is_empty() { Pos2::ZERO } else { (around.iter().fold(Vec2::ZERO, |s, p| s + p.to_vec2()) / around.len() as f32).to_pos2() };
        let p = free_spot(d, &out, at, sizes[&k]);
        out.insert(k, p.into());
    }
    out
}

/// The nearest place to `at`, above or below it, where a node of `size` covers no other.
pub(super) fn free_spot(d: &DuctDraft, places: &Places, at: Pos2, size_: Vec2) -> Pos2 {
    let taken: Vec<Rect> = d.nodes().into_iter().filter_map(|n| Some(Rect::from_center_size(point(*places.get(&d.key(n))?), size(d, n)).expand(8.0))).collect();
    (0..200)
        .map(|i| at + vec2(0.0, 22.0 * ((i + 1) / 2) as f32 * if i % 2 == 1 { 1.0 } else { -1.0 }))
        .find(|p| !taken.iter().any(|r| r.intersects(Rect::from_center_size(*p, size_))))
        .unwrap_or(at)
}

/// The whole network: intake on the left, cylinders in the middle, exhaust on the right, each node on the side of its
/// neighbour that its wire leaves by; loose pieces below.
fn whole(d: &DuctDraft, sizes: &HashMap<String, Vec2>) -> Places {
    // Injectors stand above their tubes, once those are placed.
    let (injectors, keys): (Vec<String>, Vec<String>) = d.nodes().into_iter().map(|n| d.key(n)).partition(|k| k.starts_with("i:"));
    let lift = if injectors.is_empty() { 0.0 } else { 40.0 + 0.5 * GAP.y };
    let index: HashMap<&str, usize> = keys.iter().enumerate().map(|(i, k)| (k.as_str(), i)).collect();
    // Neighbours, each with the way to it: −1 to the left, 1 to the right.
    let mut near: Vec<Vec<(usize, i32)>> = vec![Vec::new(); keys.len()];
    let way = |s: End| if s == End::Left { -1 } else { 1 };
    for w in d.wires() {
        let (Some(&a), Some(&b)) = (index.get(w.a.node.as_str()), index.get(w.b.node.as_str())) else { continue };
        near[a].push((b, way(w.a.side)));
        near[b].push((a, way(w.b.side)));
    }
    let mut rank: Vec<Option<i32>> = vec![None; keys.len()];
    let mut depth = vec![0usize; keys.len()];
    let spread = |rank: &mut Vec<Option<i32>>, depth: &mut Vec<usize>, mut front: Vec<usize>| {
        let mut i = 0;
        while i < front.len() {
            let n = front[i];
            for &(m, way) in &near[n] {
                if rank[m].is_none() {
                    rank[m] = Some(rank[n].unwrap_or(0) + way);
                    depth[m] = depth[n] + 1;
                    front.push(m);
                }
            }
            i += 1;
        }
        front
    };
    let cylinders: Vec<usize> = (0..keys.len()).filter(|&i| keys[i].starts_with("c:")).collect();
    cylinders.iter().for_each(|&c| rank[c] = Some(0));
    let order = spread(&mut rank, &mut depth, cylinders.clone());
    let mut out = Places::new();
    // Widths of the columns, then their middles.
    let (lo, hi) = (rank.iter().flatten().min().copied().unwrap_or(0), rank.iter().flatten().max().copied().unwrap_or(0));
    let width = |r: i32| (0..keys.len()).filter(|&i| rank[i] == Some(r)).map(|i| sizes[&keys[i]].x).fold(0.0f32, f32::max);
    let mut x: HashMap<i32, f32> = HashMap::from([(0, 0.0)]);
    for r in 1..=hi {
        x.insert(r, x[&(r - 1)] + 0.5 * (width(r - 1) + width(r)) + GAP.x);
    }
    for r in (lo..0).rev() {
        x.insert(r, x[&(r + 1)] - 0.5 * (width(r + 1) + width(r)) - GAP.x);
    }
    // Heights: level with what leads to each node. Those of one column at the same distance share the room.
    // Rows of cylinders leave room for the injectors.
    let height = |i: usize| sizes[&keys[i]].y + if keys[i].starts_with("c:") { lift } else { 0.0 };
    let mut y = vec![0.0f32; keys.len()];
    for far in 0..=order.iter().map(|&i| depth[i]).max().unwrap_or(0) {
        for r in lo..=hi {
            let mut here: Vec<(f32, usize)> = order
                .iter()
                .copied()
                .filter(|&i| depth[i] == far && rank[i] == Some(r))
                .enumerate()
                .map(|(k, i)| {
                    let before: Vec<f32> = near[i].iter().filter(|m| rank[m.0].is_some() && depth[m.0] + 1 == far).map(|m| y[m.0]).collect();
                    (if before.is_empty() { k as f32 } else { before.iter().sum::<f32>() / before.len() as f32 }, i)
                })
                .collect();
            here.sort_by(|a, b| a.0.total_cmp(&b.0));
            let (mut bottom, mut shift) = (f32::NEG_INFINITY, 0.0);
            for (want, i) in &here {
                y[*i] = want.max(bottom + 0.5 * height(*i));
                bottom = y[*i] + 0.5 * height(*i) + GAP.y;
                shift += y[*i] - want;
            }
            let shift = shift / here.len().max(1) as f32;
            here.iter().for_each(|(_, i)| y[*i] -= shift);
        }
    }
    // A branch that comes back over a column goes under or over those already there.
    for r in lo..=hi {
        let mut taken: Vec<(f32, f32)> = Vec::new();
        for i in order.iter().copied().filter(|&i| rank[i] == Some(r)) {
            let half = 0.5 * height(i);
            let free = |y: f32| taken.iter().all(|t| y + half + GAP.y <= t.0 + 0.5 || y - half - GAP.y >= t.1 - 0.5);
            let at = (0..400).map(|k| y[i] + 11.0 * ((k + 1) / 2) as f32 * if k % 2 == 1 { 1.0 } else { -1.0 }).find(|&y| free(y)).unwrap_or(y[i]);
            y[i] = at;
            taken.push((at - half, at + half));
        }
    }
    for &i in &order {
        out.insert(keys[i].clone(), [x[&rank[i].unwrap_or(0)], y[i]]);
    }
    // What all the cylinders share is a long file: folded above them on the intake, below on the exhaust, it leaves the
    // drawing about as high as it is wide. Kept in place: up to where the cylinders have come together.
    let count = |r: i32| rank.iter().filter(|q| **q == Some(r)).count();
    let several = cylinders.len().clamp(2, 3);
    let trunk = |end: i32| {
        let side = end.signum();
        let last = (1..=end.abs()).rev().find(|&r| count(side * r) >= several).unwrap_or(0);
        let few = count(end).max(1);
        side * (last + 1..=end.abs()).take(5).find(|&r| count(side * r) <= few).unwrap_or(last).max(1)
    };
    let kept = (if lo < 0 { trunk(lo) } else { 0 }, if hi > 0 { trunk(hi) } else { 0 });
    let inside = |r: i32| (kept.0..=kept.1).contains(&r);
    let main: Vec<usize> = (0..keys.len()).filter(|&i| rank[i].is_some_and(inside)).collect();
    let edge = |f: fn(f32, f32) -> f32, v: &dyn Fn(usize) -> f32| main.iter().map(|&i| v(i)).reduce(f).unwrap_or(0.0);
    let (left, right) = (edge(f32::min, &|i| x[&rank[i].unwrap_or(0)] - 0.5 * sizes[&keys[i]].x), edge(f32::max, &|i| x[&rank[i].unwrap_or(0)] + 0.5 * sizes[&keys[i]].x));
    let (top, bottom) = (edge(f32::min, &|i| y[i] - 0.5 * sizes[&keys[i]].y), edge(f32::max, &|i| y[i] + 0.5 * sizes[&keys[i]].y));
    for side in [-1, 1] {
        let columns: Vec<i32> = if side < 0 { (lo..kept.0).collect() } else { (kept.1 + 1..=hi).collect() };
        // As many lines as the width asks for, read like a text.
        let mut lines: Vec<Vec<i32>> = vec![Vec::new()];
        let mut used = 0.0;
        for r in columns {
            if used + width(r) > (right - left).max(900.0) {
                lines.push(Vec::new());
                used = 0.0;
            }
            used += width(r) + GAP.x;
            lines.last_mut().expect("one line").push(r);
        }
        let of = |r: i32| (0..keys.len()).filter(|&i| rank[i] == Some(r)).collect::<Vec<usize>>();
        let extent = |line: &[i32]| {
            let mid = |r: i32| of(r).into_iter().map(|i| y[i]).sum::<f32>() / count(r) as f32;
            line.iter().flat_map(|&r| of(r).into_iter().map(move |i| (r, i))).map(|(r, i)| (y[i] - mid(r)).abs() + 0.5 * sizes[&keys[i]].y).fold(0.0f32, f32::max)
        };
        let space = 2.0 * GAP.y;
        let mut at = if side < 0 { top - lift - lines.iter().map(|l| 2.0 * extent(l) + space).sum::<f32>() } else { bottom + space };
        for line in &lines {
            let half = extent(line);
            let long = line.iter().map(|&r| width(r) + GAP.x).sum::<f32>() - GAP.x;
            let mut cx = if side < 0 { left } else { (right - long).max(left) };
            for &r in line {
                let mid = of(r).into_iter().map(|i| y[i]).sum::<f32>() / count(r) as f32;
                for i in of(r) {
                    out.insert(keys[i].clone(), [cx + 0.5 * width(r), at + half + y[i] - mid]);
                }
                cx += width(r) + GAP.x;
            }
            at += 2.0 * half + space;
        }
    }
    // Loose pieces, in rows underneath.
    let mut row = out.values().map(|p| p[1]).fold(0.0f32, f32::max) + 160.0;
    for i in 0..keys.len() {
        if out.contains_key(&keys[i]) {
            continue;
        }
        let mut loose: Vec<Option<i32>> = vec![None; keys.len()];
        loose[i] = Some(0);
        let mut at = left;
        for n in spread(&mut loose, &mut vec![0; keys.len()], vec![i]) {
            out.insert(keys[n].clone(), [at, row]);
            at += sizes[&keys[n]].x + GAP.x;
        }
        row += 130.0;
    }
    let wires = d.wires();
    for k in injectors {
        let tube = wires.iter().find(|w| w.a.node == k).and_then(|w| Some(point(*out.get(&w.b.node)?) - vec2(0.0, 0.5 * sizes[&w.b.node].y)));
        let at = tube.map_or(pos2(left, row), |p| p - vec2(0.0, 0.5 * sizes[&k].y + 14.0));
        let p = free_spot(d, &out, at, sizes[&k]);
        out.insert(k, p.into());
    }
    out
}
