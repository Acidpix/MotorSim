//! Editing the duct network element by element (architecture §40).

use sim_core::engine::ducts::edit::{Ending, Joint};
use sim_core::engine::ducts::{DuctLink, DuctSystem, PortRef};
use sim_core::engine::{Engine, EngineConfig, conversion};
use sim_core::flow::face::End;

const PRESETS: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../../presets");

fn presets() -> Vec<EngineConfig> {
    let files = std::fs::read_dir(PRESETS).unwrap().map(|f| f.unwrap().path()).filter(|p| p.extension().is_some_and(|x| x == "toml"));
    files.map(|p| EngineConfig::load(p).unwrap()).filter(|c| c.ducts.is_some()).collect()
}

/// The network whatever the order of its links and of the ports of its junctions.
fn shape(d: &DuctSystem) -> (Vec<String>, Vec<String>, Vec<String>) {
    let name = |p: &PortRef| format!("{}:{:?}", d.pipes[p.pipe].name, p.end);
    let mut links: Vec<String> = d
        .links
        .iter()
        .map(|l| {
            let mut ports: Vec<String> = DuctSystem::link_ports(l).iter().map(name).collect();
            ports.sort();
            let extra = match l {
                DuctLink::Volume { volume, .. } => d.volumes[*volume].name.clone(),
                _ => String::new(),
            };
            format!("{:?} {extra} {}", std::mem::discriminant(l), ports.join("+"))
        })
        .collect();
    links.sort();
    let mut pipes: Vec<String> = d.pipes.iter().map(|p| format!("{p:?}")).collect();
    pipes.sort();
    (pipes, d.volumes.iter().map(|v| v.name.clone()).collect(), links)
}

/// Every pipe end that meets one other pipe end.
fn joints(d: &DuctSystem) -> Vec<(PortRef, Joint)> {
    (0..d.pipes.len()).flat_map(|pipe| [End::Left, End::Right].map(|end| PortRef { pipe, end })).filter_map(|p| d.joint_at(p).map(|j| (p, j.0))).collect()
}

fn runs(c: &EngineConfig, d: DuctSystem) {
    let mut c = c.clone();
    c.set_ducts(d).unwrap();
    let mut e = Engine::new(c, 300.0).unwrap();
    for _ in 0..3000 {
        e.step().unwrap();
    }
    assert!(e.snapshot().pipes.iter().flatten().all(|x| x.p.is_finite() && x.p > 1e4 && x.p < 2e7));
}

/// Each element is added to every plain joint, then removed: the network comes back.
#[test]
fn elements_are_added_and_removed_without_trace() {
    for c in presets() {
        let (d0, n) = (c.ducts.clone().unwrap(), c.cylinders.len());
        for (p, joint) in joints(&d0) {
            if joint != Joint::Plain {
                continue;
            }
            for to in [Joint::Throttle, Joint::Filter, Joint::Restriction, Joint::Chamber] {
                let mut d = d0.clone();
                if matches!(to, Joint::Throttle | Joint::Filter) && d.is_exhaust(p.pipe) {
                    assert!(d.set_joint(p, to, n).is_err());
                    assert_eq!(d, d0, "a refused change changes nothing");
                    continue;
                }
                d.set_joint(p, to, n).unwrap_or_else(|e| panic!("{} {to:?}: {e}", c.name));
                assert_eq!(d.joint_at(p).map(|j| j.0), Some(to), "{}", c.name);
                d.set_joint(p, Joint::Plain, n).unwrap();
                assert_eq!(shape(&d), shape(&d0), "{} {to:?}", c.name);
            }
        }
    }
}

#[test]
fn tubes_are_added_and_removed() {
    for c in presets() {
        let (d0, n) = (c.ducts.clone().unwrap(), c.cylinders.len());
        let ends: Vec<PortRef> = (0..d0.pipes.len()).flat_map(|pipe| [End::Left, End::Right].map(|end| PortRef { pipe, end })).collect();
        let mut added = 0;
        for p in ends {
            let mut d = d0.clone();
            if matches!(d.links[d.link_of(p).unwrap()], DuctLink::Valves { .. }) {
                assert!(d.insert_tube(p, n).is_err());
                continue;
            }
            let k = d.insert_tube(p, n).unwrap_or_else(|e| panic!("{}: {e}", c.name));
            d.remove_tube(k, n).unwrap();
            assert_eq!(shape(&d), shape(&d0), "{}", c.name);
            added += 1;
        }
        assert!(added > 0);
    }
}

#[test]
fn an_edited_network_runs_and_every_cylinder_can_be_edited_at_once() {
    for name in ["inline4_4t_si", "v8_4t_si", "inline4_4t_si_turbo", "single_cylinder_4t_si_ducts"] {
        let c = EngineConfig::load(format!("{PRESETS}/{name}.toml")).unwrap();
        let (mut d, n) = (c.ducts.clone().unwrap(), c.cylinders.len());
        // A restriction at the entry of every runner, then a branch and a chamber.
        let port = d.pipes.iter().position(|p| p.head_port.is_some() && !d.is_exhaust(d.pipes.iter().position(|q| q.name == p.name).unwrap())).unwrap();
        let entry = [End::Left, End::Right].map(|end| PortRef { pipe: port, end }).into_iter().find(|p| d.joint_at(*p).is_some());
        if let Some(entry) = entry {
            let before = d.links.iter().filter(|l| matches!(l, DuctLink::Orifice { .. })).count();
            d.for_each_cylinder(entry, true, n, |d, p| d.set_joint(p, Joint::Restriction, n)).unwrap();
            assert_eq!(d.links.iter().filter(|l| matches!(l, DuctLink::Orifice { .. })).count(), before + n, "{name}");
        }
        let (p, _) = joints(&d).into_iter().find(|j| j.1 == Joint::Plain && !d.is_exhaust(j.0.pipe)).unwrap_or_else(|| joints(&d)[0]);
        let pipes = d.pipes.len();
        d.add_branch(p, Ending::Plug, n).unwrap();
        assert_eq!(d.pipes.len(), pipes + 1);
        let end = PortRef { pipe: pipes, end: End::Right };
        d.set_ending(end, Ending::Mouth, n).unwrap();
        d.set_ending(end, Ending::Plug, n).unwrap();
        runs(&c, d);
    }
}

#[test]
fn edits_that_would_break_the_engine_are_refused() {
    let c = EngineConfig::load(format!("{PRESETS}/inline4_4t_si.toml")).unwrap();
    let (d0, n) = (c.ducts.clone().unwrap(), 4);
    let mut d = d0.clone();
    let at = |d: &DuctSystem, name: &str| d.pipes.iter().position(|p| p.name == name).unwrap();
    // The port of the head, and the pipe that alone feeds a cylinder.
    let port = at(&d, "intake_port1");
    assert!(d.remove_tube(port, n).unwrap_err().to_string().contains("intake_port1"));
    // Moving a runner away would leave the port of its cylinder free.
    let joint = [End::Left, End::Right].map(|end| PortRef { pipe: port, end }).into_iter().find(|p| d.joint_at(*p).is_some()).unwrap();
    let other = [End::Left, End::Right].map(|end| PortRef { pipe: at(&d, "intake_port2"), end }).into_iter().find(|p| d.joint_at(*p).is_some()).unwrap();
    assert!(d.reconnect(joint, other, n).is_err());
    assert_eq!(d, d0);
}

fn throttles(c: &EngineConfig) -> usize {
    c.ducts.as_ref().unwrap().links.iter().filter(|l| matches!(l, DuctLink::Throttle { .. })).count()
}

/// Wide open at 3000 rpm: mean indicated pressure of the last cycle, bar.
fn full_load(c: &EngineConfig) -> f64 {
    let omega = 3000.0 * std::f64::consts::TAU / 60.0;
    let mut c = c.clone();
    c.throttle = 1.0;
    let mut e = Engine::new(c, omega).unwrap();
    e.load = sim_core::load::Load::ImposedSpeed { omega };
    e.warm_up(6).unwrap();
    e.last_cycle.as_ref().unwrap().imep / 1e5
}

#[test]
fn throttles_go_to_each_cylinder_and_back() {
    for name in ["inline4_4t_si", "v8_4t_si", "inline4_4t_si_turbo", "inline2_4t_si"] {
        let c0 = EngineConfig::load(format!("{PRESETS}/{name}.toml")).unwrap();
        let (n, before) = (c0.cylinders.len(), throttles(&c0));
        let mut c = c0.clone();
        conversion::set_throttle_layout(&mut c, true).unwrap_or_else(|e| panic!("{name}: {e}"));
        assert_eq!(throttles(&c), n, "{name}");
        // Written from the upstream side.
        let d = c.ducts.as_ref().unwrap();
        for l in &d.links {
            if let DuctLink::Throttle { a, b, .. } = l {
                assert!(d.from_intake_valves(a.pipe) > d.from_intake_valves(b.pipe), "{name}: {a:?} {b:?}");
            }
        }
        // Same air through the released throttles.
        let area = |c: &EngineConfig| conversion::throttle_area(c.ducts.as_ref().unwrap(), c.idle_throttle);
        assert!((area(&c) / area(&c0) - 1.0).abs() < 0.02, "{name}: idle area {}", area(&c) / area(&c0));
        let each = full_load(&c);
        conversion::set_throttle_layout(&mut c, false).unwrap_or_else(|e| panic!("{name} back: {e}"));
        assert_eq!(throttles(&c), before, "{name}");
        let (first, back) = (full_load(&c0), full_load(&c));
        println!("{name}: imep {first:.2} bar, {each:.2} with a throttle per cylinder, {back:.2} back");
        assert!((each / first - 1.0).abs() < 0.2 && (back / first - 1.0).abs() < 0.05, "{name}: {first} {each} {back}");
    }
}

/// Cold start on the starter and idle on the stop screw, with a throttle per cylinder.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn starts_and_idles_with_a_throttle_per_cylinder() {
    let rpm = std::f64::consts::TAU / 60.0;
    let idle = |per_cylinder: bool| {
        let mut c = EngineConfig::load(format!("{PRESETS}/inline4_4t_si.toml")).unwrap();
        if per_cylinder {
            conversion::set_throttle_layout(&mut c, true).unwrap();
        }
        c.throttle = 0.0;
        let mut e = Engine::new(c, 0.0).unwrap();
        e.load = sim_core::load::Load::Free;
        e.starter.engaged = true;
        for _ in 0..(3.0 / e.dt()) as usize {
            e.step().unwrap();
            if e.omega() > 1000.0 * rpm {
                e.starter.engaged = false;
            }
        }
        e.omega() / rpm
    };
    let (single, each) = (idle(false), idle(true));
    println!("idle {single:.0} rpm, {each:.0} with a throttle per cylinder");
    assert!(each > 600.0 && each < 2500.0, "{each}");
}

/// Turbochargers are fitted where the gas comes together and taken off without trace.
#[test]
fn turbochargers_are_added_and_removed() {
    for (name, count) in [("inline4_4t_si", 1), ("v8_4t_si", 2), ("single_cylinder_4t_si_ducts", 1), ("v6_4t_si", 2), ("flat4_4t_si", 2), ("single_cylinder_4t_diesel", 1), ("inline6_4t_si", 1)] {
        let c0 = EngineConfig::load(format!("{PRESETS}/{name}.toml")).unwrap();
        let mut c = c0.clone();
        if let Err(e) = conversion::add_turbos(&mut c, count) {
            panic!("{name} x{count}: {e}");
        }
        let d = c.ducts.as_ref().unwrap();
        assert_eq!(d.turbos.len(), count, "{name}");
        let (without, with) = (shape(c0.ducts.as_ref().unwrap()), d.clone());
        conversion::remove_turbos(&mut c).unwrap_or_else(|e| panic!("{name} x{count} removed: {e}"));
        assert_eq!(shape(c.ducts.as_ref().unwrap()), without, "{name} x{count}");
        runs(&c0, with);
    }
    let mut c = EngineConfig::load(format!("{PRESETS}/inline4_4t_si.toml")).unwrap();
    assert!(conversion::add_turbos(&mut c, 2).is_err(), "one bank only");
    let mut v8 = EngineConfig::load(format!("{PRESETS}/v8_4t_si.toml")).unwrap();
    assert!(conversion::add_turbos(&mut v8, 1).is_err(), "two separate exhaust lines");
    let mut c = EngineConfig::load(format!("{PRESETS}/inline4_4t_si_turbo.toml")).unwrap();
    conversion::remove_turbos(&mut c).unwrap();
    assert!(c.ducts.as_ref().unwrap().turbos.is_empty());
    runs(&c.clone(), c.ducts.clone().unwrap());
}

/// An added turbocharger boosts the engine up to what its wastegate allows.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn an_added_turbocharger_boosts() {
    for (name, count) in [("inline4_4t_si", 1), ("v8_4t_si", 2)] {
        let c0 = EngineConfig::load(format!("{PRESETS}/{name}.toml")).unwrap();
        let mut c = c0.clone();
        conversion::add_turbos(&mut c, count).unwrap();
        let omega = 4000.0 * std::f64::consts::TAU / 60.0;
        let run = |c: &EngineConfig| {
            let mut c = c.clone();
            c.throttle = 1.0;
            // Knock would end the comparison: the compression ratio is that of the atmospheric engine.
            c.knock = false;
            let mut e = Engine::new(c, omega).unwrap();
            e.load = sim_core::load::Load::ImposedSpeed { omega };
            e.warm_up(30).unwrap();
            let boost = e.ducts.as_ref().map_or(0.0, |d| d.sys.turbos.iter().zip(&d.turbos).map(|(_, t)| t.pressure_ratio).fold(0.0, f64::max));
            (e.last_cycle.as_ref().unwrap().imep / 1e5, boost)
        };
        let (natural, charged) = (run(&c0), run(&c));
        println!("{name} x{count}: imep {:.1} bar, {:.1} turbocharged (pressure ratio {:.2})", natural.0, charged.0, charged.1);
        assert!(charged.0 > 1.2 * natural.0 && charged.1 > 1.25 && charged.1 < 2.4, "{name}: {natural:?} {charged:?}");
    }
}

/// An engine with reservoirs gets ducts, and runs with them.
#[test]
fn ducts_are_created_for_an_engine_without() {
    let base = EngineConfig::load(format!("{PRESETS}/single_cylinder_4t_si.toml")).or_else(|_| EngineConfig::load(format!("{PRESETS}/reference/single_cylinder_4t_si.toml"))).unwrap();
    assert!(base.ducts.is_none());
    let mut four = base.clone();
    conversion::set_cylinders(&mut four, 4, sim_core::engine::config::Arrangement::Inline).unwrap();
    for c0 in [base, four] {
        let mut c = c0.clone();
        conversion::create_ducts(&mut c).unwrap();
        let d = c.ducts.clone().unwrap();
        d.validate(c.cylinders.len()).unwrap();
        assert!(conversion::create_ducts(&mut c).is_err());
        runs(&c0, d);
        let imep = full_load(&c);
        println!("{} cylinders: imep {imep:.1} bar with the created ducts", c.cylinders.len());
        assert!(imep > 7.0 && imep < 16.0, "{imep}");
    }
}
