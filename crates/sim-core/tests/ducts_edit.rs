//! Editing the duct network element by element (architecture §40).

use sim_core::engine::ducts::edit::{Ending, Joint};
use sim_core::engine::ducts::{DuctLink, DuctSystem, PortRef};
use sim_core::engine::{Engine, EngineConfig};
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
