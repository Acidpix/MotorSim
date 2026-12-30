//! Electric arc of the spark plugs: how bright it is at an instant, and its shapes.
//!
//! The simulation gives the instant of each spark. Its duration, its shape and its light are illustrative **[S]**: an
//! inductive ignition discharges in a breakdown flash, then an arc and a glow of about a millisecond
//! (J. B. Heywood, "Internal combustion engine fundamentals", 1988, §9.5.1).

use crate::engine_parts::HALF_GAP;
use crate::mesh::Mesh;
use glam::{Mat4, Vec3};
use sim_core::engine::sim::Spark;
use std::f32::consts::TAU;

/// Duration of the discharge, s of simulated time **[S]**.
pub const DURATION: f64 = 1.2e-3;
/// How long the eye keeps a spark in an animated view, s of real time **[S]**: at full speed a discharge is shorter
/// than an image and would show by chance only.
pub const PERSISTENCE: f64 = 0.06;
/// Number of shapes of the arc.
pub const SHAPES: usize = 16;
/// Time after which the arc jumps to another path, s: the flow blows it out and it strikes again **[S]**.
const RESTRIKE: f64 = 0.3e-3;

/// What shows of the sparks of a cylinder at an instant.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Glow {
    /// Brightness, about 1 for a fresh spark, 0 without one.
    pub level: f32,
    /// Age of the last spark over the duration of a discharge, 0 to 1: the light turns from white to the blue of the
    /// flame kernel.
    pub age: f32,
    /// Number of the last spark.
    pub number: u32,
    /// Path of the arc since the spark, 0 first.
    pub strike: u32,
}

/// Brightness of a discharge at its age `a`, s: the breakdown flash, then the arc that weakens.
fn discharge(a: f64) -> f64 {
    if (0.0..DURATION).contains(&a) { (-a / 8e-5).exp() + 0.55 * (1.0 - a / DURATION).sqrt() } else { 0.0 }
}

/// Glow at the simulated time `time` of the last `sparks` (oldest first). `persistence`: how long a spark stays in the
/// eye, s of simulated time (0: only the discharge itself).
///
/// With persistence, a lone spark is a flash that fades. As sparks come closer than the eye separates, their glow
/// tends to a steady one, dimmer: it does not flicker at high speed.
pub fn glow(sparks: &[Spark], time: f64, persistence: f64) -> Glow {
    let past = || sparks.iter().filter(|s| s.number > 0 && s.time <= time + 1e-9);
    let Some(last) = past().max_by_key(|s| s.number) else { return Glow::default() };
    let age = (time - last.time).max(0.0);
    let tau = persistence.max(0.0);
    let mut level = discharge(age);
    if tau > 0.0 {
        let n = past().count();
        let first = past().map(|s| s.time).fold(f64::MAX, f64::min);
        // Sum of the fading images, which a regular train of sparks keeps between q and 1.
        let kept: f64 = past().map(|s| (-(time - s.time).max(0.0) / tau).exp()).sum();
        let steady = if n > 1 {
            let period = ((last.time - first) / (n - 1) as f64).max(1e-6);
            let q = (-period / tau).exp();
            kept * (1.0 - q) / (1.0 - q.powi(n as i32)) * period / (period + tau)
        } else {
            kept
        };
        // At full speed the discharge itself, caught or missed from one image to the next, no longer counts.
        level = (level * (1.0 - tau / (4.0 * DURATION)).max(0.0)).max(steady.min(1.0));
    }
    if level < 0.01 {
        return Glow::default();
    }
    Glow { level: level as f32, age: (age / DURATION).min(1.0) as f32, number: last.number, strike: ((age / RESTRIKE) as u32).min(3) }
}

/// Number in 0..1 drawn from `seed` (the `k`-th one).
fn draw(seed: u32, k: u32) -> f32 {
    let mut h = seed.wrapping_mul(0x9E37_79B9) ^ k.wrapping_mul(0x85EB_CA6B);
    h = (h ^ (h >> 16)).wrapping_mul(0x7FEB_352D);
    h = (h ^ (h >> 15)).wrapping_mul(0x846C_A68B);
    (h ^ (h >> 16)) as f32 / u32::MAX as f32
}

/// Shape of the arc of plug `plug` of cylinder `cylinder` and its pose about the middle of the gap (axis z along the
/// plug): drawn from the number of the spark, so that each differs and a replayed instant shows the same.
pub fn arc(g: &Glow, cylinder: usize, plug: usize) -> (usize, Mat4) {
    let seed = g.number.wrapping_mul(64).wrapping_add(8 * cylinder as u32 + plug as u32).wrapping_mul(8).wrapping_add(g.strike);
    let shape = ((draw(seed, 0) * SHAPES as f32) as usize).min(SHAPES - 1);
    // The flow bends the arc more and more.
    let wide = (0.75 + 0.7 * draw(seed, 1)) * (1.0 + 0.9 * g.age);
    let flip = if draw(seed, 2) < 0.5 { Mat4::from_rotation_x(std::f32::consts::PI) } else { Mat4::IDENTITY };
    (shape, Mat4::from_rotation_z(TAU * draw(seed, 3)) * flip * Mat4::from_scale(Vec3::new(wide, wide, 1.0)))
}

/// The shapes of the arc: broken lines between the electrodes, bowed to one side, with a stray branch on some.
pub fn shapes() -> Vec<Mesh> {
    (0..SHAPES as u32)
        .map(|k| {
            let mut next = 10;
            let mut rand = |a: f32| { next += 1; a * (2.0 * draw(k + 1, next) - 1.0) };
            let end = |r: &mut dyn FnMut(f32) -> f32, z: f32| Vec3::new(r(0.00022), r(0.00022), z);
            // Halved again and again, each new point set aside (midpoint displacement).
            let bow = Vec3::X * (0.00016 + rand(0.00010).abs());
            let mut line = vec![end(&mut rand, -HALF_GAP), bow, end(&mut rand, HALF_GAP)];
            let mut size = 0.00011;
            for _ in 0..3 {
                let mut finer = vec![line[0]];
                for w in line.windows(2) {
                    let mid = (w[0] + w[1]) * 0.5 + Vec3::new(rand(size), rand(size), rand(0.35 * size));
                    finer.extend([mid, w[1]]);
                }
                line = finer;
                size *= 0.55;
            }
            let n = line.len() - 1;
            let mut m = Mesh::sweep(&line, |i| 0.000045 + 0.000020 * (std::f32::consts::PI * i as f32 / n as f32).sin(), 7);
            if k % 3 == 0 {
                // A branch that dies in the gas.
                let from = line[n / 3];
                let to = from + Vec3::new(rand(0.0003), rand(0.0003), rand(0.00015));
                let mid = (from + to) * 0.5 + Vec3::new(rand(0.00008), rand(0.00008), 0.0);
                m.append(&Mesh::sweep(&[from, mid, to], |i| 0.000028 - 0.000009 * i as f32, 6));
            }
            m
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn train(period: f64, n: u32) -> Vec<Spark> {
        (n.saturating_sub(4)..n).map(|k| Spark { number: k + 1, time: period * k as f64, angle_deg: -20.0, lit: true }).collect()
    }

    #[test]
    fn a_spark_is_brief_and_begins_with_a_flash() {
        let s = train(0.1, 1);
        assert_eq!(glow(&s, -0.001, 0.0), Glow::default());
        assert!(glow(&s, 0.0, 0.0).level > 1.4);
        assert!(glow(&s, 0.5 * DURATION, 0.0).level < 0.6);
        assert_eq!(glow(&s, 1.01 * DURATION, 0.0), Glow::default());
    }

    /// Images 1/60 s apart: apart at idle, the flashes melt into a steady glow at high speed.
    #[test]
    fn sparks_flash_at_idle_and_glow_at_high_speed() {
        // Largest change between two images, and lowest and highest level.
        let seen = |rpm: f64| {
            let period = 120.0 / rpm;
            let levels: Vec<f32> = (0..200).map(|i| { let t = 5.0 + i as f64 / 60.0; glow(&train(period, (t / period) as u32 + 1), t, PERSISTENCE).level }).collect();
            let step = levels.windows(2).map(|w| (w[1] - w[0]).abs()).fold(0.0, f32::max);
            let (lo, hi) = levels.iter().fold((f32::MAX, 0.0f32), |(a, b), &l| (a.min(l), b.max(l)));
            (step, lo, hi)
        };
        let (idle, fast) = (seen(800.0), seen(7000.0));
        assert!(idle.2 > 0.5 && idle.1 < 0.15 * idle.2, "{idle:?}");
        assert!(fast.0 < 0.08 && fast.1 > 0.05, "{fast:?}");
    }

    #[test]
    fn every_spark_has_its_own_arc() {
        let shapes = shapes();
        for m in &shapes {
            let (lo, hi) = m.bounds();
            assert!(lo.z > -1.6 * HALF_GAP && hi.z < 1.6 * HALF_GAP && lo.truncate().abs().max_element() < 0.001 && hi.truncate().abs().max_element() < 0.001);
            assert!(m.normals.iter().all(|n| (n.length() - 1.0).abs() < 1e-3));
        }
        let at = |number| arc(&Glow { level: 1.0, age: 0.2, number, strike: 0 }, 2, 0);
        assert_eq!(at(7), at(7));
        for n in 1..200 {
            assert_ne!(at(n), at(n + 1));
        }
    }
}
