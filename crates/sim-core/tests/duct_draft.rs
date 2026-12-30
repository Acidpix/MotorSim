//! The network of the node editor (architecture §40.8).

use std::collections::BTreeMap;

use sim_core::engine::config::EngineConfig;
use sim_core::engine::conversion::{adopt_ducts, duct_kit, try_ducts};
use sim_core::engine::ducts::draft::{DuctDraft, Kit, NodeRef, Part, Socket, Wire};
use sim_core::engine::ducts::{DuctLink, DuctSystem};
use sim_core::engine::{Engine, plan};
use sim_core::flow::face::End;
use sim_core::flow::valve::ValveKind;

const PRESETS: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../../presets");

fn load(name: &str) -> EngineConfig {
    EngineConfig::load(format!("{PRESETS}/{name}.toml")).unwrap()
}

fn all() -> Vec<EngineConfig> {
    let files = std::fs::read_dir(PRESETS).unwrap().map(|f| f.unwrap().path()).filter(|p| p.extension().is_some_and(|x| x == "toml"));
    files.map(|p| EngineConfig::load(p).unwrap()).filter(|c| c.ducts.is_some()).collect()
}

fn draft(c: &EngineConfig) -> DuctDraft {
    DuctDraft::from_ducts(c.ducts.as_ref().unwrap(), &c.duct_places)
}

fn at(node: &str, side: End) -> Socket {
    Socket { node: node.into(), side }
}

fn runs(c: &EngineConfig, what: &str) {
    let mut e = Engine::new(c.clone(), 300.0).unwrap_or_else(|e| panic!("{what}: {e}"));
    for _ in 0..3000 {
        e.step().unwrap_or_else(|e| panic!("{what}: {e}"));
    }
}

fn wire_at(d: &DuctDraft, s: &Socket) -> Option<Wire> {
    d.wires().into_iter().find(|w| w.a == *s || w.b == *s)
}

/// A network that was not edited comes back as it was, and has no problem.
#[test]
fn a_network_left_alone_is_unchanged() {
    for c in all() {
        let d = draft(&c);
        assert!(d.is_sound());
        assert_eq!(d.problems(c.cylinders.len()), vec![], "{}", c.name);
        // Every wire leads to nodes that are drawn.
        let keys: Vec<String> = d.nodes().into_iter().map(|n| d.key(n)).collect();
        for w in d.wires() {
            assert!(keys.contains(&w.a.node) && keys.contains(&w.b.node), "{}: {w:?}", c.name);
        }
        assert!(keys.iter().all(|k| d.node(k).map(|n| d.key(n)).as_ref() == Some(k)));
        let mut padded = d.clone();
        padded.absorb(d.padded());
        assert_eq!(padded, d);
        let (net, renamed) = d.finish();
        assert_eq!(&net, c.ducts.as_ref().unwrap(), "{}", c.name);
        assert!(renamed.is_empty());
    }
}

/// A tube is removed whatever stands beside it, another is put in its place by hand, and the engine runs.
#[test]
fn a_runner_is_replaced_by_hand() {
    let mut c = load("inline4_4t_si");
    let (n, kit) = (4, duct_kit(&c));
    let mut d = draft(&c);
    let (left, right) = (wire_at(&d, &at("p:runner1", End::Left)).unwrap(), wire_at(&d, &at("p:runner1", End::Right)).unwrap());
    let beyond = |w: &Wire| if w.a.node == "p:runner1" { w.b.clone() } else { w.a.clone() };
    d.remove(&["p:runner1".into()], &kit).unwrap();
    assert!(d.node("p:runner1").is_none());
    assert!(!d.problems(n).is_empty());
    let tube = d.add(Part::Tube, &kit).unwrap();
    d.connect(&beyond(&left), &at(&tube, End::Left), &kit).unwrap();
    d.connect(&at(&tube, End::Right), &beyond(&right), &kit).unwrap();
    assert_eq!(d.problems(n), vec![]);
    adopt_ducts(&mut c, d.finish().0).unwrap();
    runs(&c, "replaced runner");
}

/// Two runners are unplugged from their ports and crossed.
#[test]
fn two_runners_are_crossed() {
    let mut c = load("inline4_4t_si");
    let kit = duct_kit(&c);
    let mut d = draft(&c);
    let far = |d: &DuctDraft, k: &str| {
        let w = wire_at(d, &at(k, End::Right)).unwrap();
        if w.a.node == k { w.b } else { w.a }
    };
    let (one, two) = (far(&d, "p:runner1"), far(&d, "p:runner2"));
    for k in ["p:runner1", "p:runner2"] {
        d.disconnect(&at(k, End::Right), &kit).unwrap();
    }
    assert!(d.problems(4).iter().any(|p| p.node == "p:runner1"));
    d.connect(&at("p:runner1", End::Right), &two, &kit).unwrap();
    d.connect(&at("p:runner2", End::Right), &one, &kit).unwrap();
    assert_eq!(d.problems(4), vec![]);
    assert_eq!(far(&d, "p:runner1"), two);
    adopt_ducts(&mut c, d.finish().0).unwrap();
    runs(&c, "crossed runners");
}

/// From the empty plan to a throttle and a plenum, one node at a time.
#[test]
fn an_intake_is_built_by_hand() {
    let base = load("inline4_4t_si");
    let mut c = plan::DuctPlan { extent: plan::Extent::Intake, layout: plan::Layout::Open, dims: Vec::new() }.build(&base).unwrap();
    let kit = duct_kit(&c);
    let mut d = draft(&c);
    let mouths: Vec<String> = d.nodes().into_iter().map(|n| d.key(n)).filter(|k| matches!(d.node(k), Some(NodeRef::Link(i)) if matches!(&d.net().links[i], DuctLink::Open { track, .. } if track == "intake"))).collect();
    assert_eq!(mouths.len(), 4);
    let tubes: Vec<Socket> = mouths.iter().map(|m| d.wires().into_iter().find(|w| w.b.node == *m).unwrap().a).collect();
    d.remove(&mouths, &kit).unwrap();
    let plenum = d.add(Part::Chamber, &kit).unwrap();
    for t in &tubes {
        d.connect(t, &at(&plenum, End::Right), &kit).unwrap();
    }
    let throttle = d.add(Part::Throttle, &kit).unwrap();
    let inlet = d.add(Part::Mouth, &kit).unwrap();
    // Neither pair has a pipe between them: one is put there.
    let pipes = d.net().pipes.len();
    d.connect(&at(&throttle, End::Right), &at(&plenum, End::Left), &kit).unwrap();
    d.connect(&at(&inlet, End::Right), &at(&throttle, End::Left), &kit).unwrap();
    assert_eq!(d.net().pipes.len(), pipes + 2);
    assert_eq!(d.problems(4), vec![]);
    let (net, _) = d.finish();
    let DuctLink::Throttle { a, b, .. } = net.links.iter().find(|l| matches!(l, DuctLink::Throttle { .. })).unwrap() else { unreachable!() };
    assert_eq!((a.end, b.end), (End::Right, End::Left), "drawn in the way of the gas");
    adopt_ducts(&mut c, net).unwrap();
    runs(&c, "intake by hand");
}

/// A turbocharger wired by hand: wastegate and maps follow.
#[test]
fn a_turbocharger_is_fitted_by_hand() {
    let mut c = load("inline4_4t_si");
    let kit = duct_kit(&c);
    let mut d = draft(&c);
    let intake = wire_at(&d, &at("p:throttle_body", End::Left)).unwrap();
    let compressor = d.insert(&intake, Part::Compressor, &kit).unwrap();
    assert!(d.problems(4).iter().any(|p| p.node == compressor), "no turbine yet: {:?}", d.problems(4));
    let exhaust = wire_at(&d, &at("p:front_pipe", End::Left)).unwrap();
    let turbine = d.insert(&exhaust, Part::Turbine, &kit).unwrap();
    assert_eq!(d.net().turbos.len(), 1);
    assert_eq!(d.problems(4), vec![]);
    let (before, flow) = (c.ecu.clone(), c.fuel_system.injector.static_flow);
    let mut without = c.clone();
    adopt_ducts(&mut without, d.clone().finish().0).unwrap();
    runs(&without, "turbocharger without a wastegate");
    // Its wastegate, around the turbine.
    let gate = d.add(Part::Wastegate, &kit).unwrap();
    let beside = |d: &DuctDraft, side| d.wires().into_iter().find(|w| w.b == at(&turbine, side)).unwrap().a;
    let (up, down) = (beside(&d, End::Left), beside(&d, End::Right));
    d.connect(&up, &at(&gate, End::Left), &kit).unwrap();
    d.connect(&at(&gate, End::Right), &down, &kit).unwrap();
    assert_eq!(d.problems(4), vec![]);
    assert!(adopt_ducts(&mut c, d.finish().0).unwrap());
    assert!(c.ecu != before && c.fuel_system.injector.static_flow > flow);
    runs(&c, "turbocharger by hand");
}

/// What cannot be joined is refused with a reason, and `connect` agrees with `can_connect`.
#[test]
fn wrong_connections_are_refused() {
    for name in ["inline4_4t_si", "inline4_4t_si_turbo", "single_cylinder_4t_si_carb"] {
        let c = load(name);
        let kit = duct_kit(&c);
        let mut base = draft(&c);
        let mut parts = Vec::new();
        for part in Part::ALL {
            match base.add(part, &kit) {
                Ok(k) => parts.push((part, k)),
                Err(e) => assert!(!e.is_empty() && kit.turbo.is_err()),
            }
        }
        let port = |kind| {
            let d = c.ducts.as_ref().unwrap();
            let p = d.pipes.iter().find(|p| d.is_exhaust(d.pipes.iter().position(|q| q.name == p.name).unwrap()) == (kind == ValveKind::Exhaust) && p.head_port.is_none()).unwrap();
            format!("p:{}", p.name)
        };
        for (part, key) in &parts {
            assert!(base.can_connect(&at(key, End::Left), &at(key, End::Right), &kit).is_err(), "{part:?} on itself");
            assert!(base.can_connect(&at(key, End::Left), &at("c:0", End::Left), &kit).is_err(), "{part:?} on the valves");
            for kind in [ValveKind::Intake, ValveKind::Exhaust] {
                for side in [End::Left, End::Right] {
                    let (a, b) = (at(key, side), at(&port(kind), End::Left));
                    let can = base.can_connect(&a, &b, &kit);
                    if part.side().is_some_and(|s| s != kind) {
                        assert!(can.is_err(), "{name}: {part:?} on {kind:?}");
                    } else if kit.kept.is_empty() {
                        assert!(can.is_ok(), "{name}: {part:?} on {kind:?}: {can:?}");
                    }
                    assert_eq!(base.clone().connect(&a, &b, &kit).is_ok(), can.is_ok(), "{name}: {part:?} on {kind:?}");
                }
            }
        }
        let (i, e) = (port(ValveKind::Intake), port(ValveKind::Exhaust));
        assert!(base.can_connect(&at(&i, End::Left), &at(&e, End::Right), &kit).is_err());
        for k in ["c:0"].into_iter().map(String::from).chain(kit.kept.iter().map(|n| format!("p:{n}"))) {
            assert!(base.remove(std::slice::from_ref(&k), &kit).is_err(), "{k}");
        }
    }
}

/// « All cylinders » finds the counterparts, and only them.
#[test]
fn counterparts_of_the_other_cylinders() {
    let c = load("inline4_4t_si");
    let d = draft(&c);
    assert_eq!(d.siblings("p:runner1", 4), ["p:runner1", "p:runner2", "p:runner3", "p:runner4"]);
    assert_eq!(d.siblings("p:throttle_body", 4), ["p:throttle_body"]);
    let kit = duct_kit(&c);
    let mut d = d;
    d.remove(&d.siblings("p:runner1", 4), &kit).unwrap();
    assert!((1..=4).all(|k| d.node(&format!("p:runner{k}")).is_none()));
}

/// Copies keep the wires between them; a silencer keeps its shell.
#[test]
fn nodes_are_copied_with_their_wires() {
    let c = load("inline4_4t_si");
    let kit = duct_kit(&c);
    let mut d = draft(&c);
    let core = c.ducts.as_ref().unwrap().perforates[0].pipe;
    let name = format!("p:{}", c.ducts.as_ref().unwrap().pipes[core].name);
    let next = wire_at(&d, &at(&name, End::Right)).unwrap();
    let beyond = if next.a.node == name { next.b.node } else { next.a.node };
    let (wires, silencers) = (d.wires().len(), d.net().perforates.len());
    let copies = d.duplicate(&[name.clone(), beyond], &kit).unwrap();
    assert_eq!((d.wires().len(), d.net().perforates.len()), (wires + 1, silencers + 1));
    d.remove(&copies.into_iter().map(|c| c.1).collect::<Vec<_>>(), &kit).unwrap();
    assert_eq!(&d.finish().0, c.ducts.as_ref().unwrap());
}

/// An unfinished drawing is saved with the engine, which still opens with its last whole network.
#[test]
fn an_unfinished_drawing_is_saved() {
    let mut c = load("inline4_4t_si_turbo");
    let kit = duct_kit(&c);
    let mut d = draft(&c);
    for part in Part::ALL {
        d.add(part, &kit).unwrap();
    }
    d.disconnect(&at("p:runner1", End::Left), &kit).unwrap();
    c.duct_places = BTreeMap::from([("p:runner1".to_string(), [12.5, -3.0])]);
    c.duct_draft = Some(Box::new(d));
    let back = EngineConfig::from_toml(&c.to_saved().unwrap()).unwrap();
    assert_eq!(back.duct_draft, c.duct_draft);
    assert_eq!(back.duct_places, c.duct_places);
    assert_eq!(back.ducts, c.ducts);
    // Files made before the editor have neither.
    let plain = load("inline4_4t_si").to_saved().unwrap();
    assert!(!plain.contains("duct_draft") && !plain.contains("duct_places"));
}

/// Edits at random: never a panic, and what has no problem is an engine that runs.
#[test]
fn random_edits_never_break_the_network() {
    let mut seed = 0x9E37_79B9_7F4A_7C15u64;
    let mut pick = move |n: usize| {
        seed ^= seed << 13;
        seed ^= seed >> 7;
        seed ^= seed << 17;
        (seed % n.max(1) as u64) as usize
    };
    let (mut whole, mut beyond) = (0, 0);
    for c in all().into_iter().filter(|c| c.cylinders.len() <= 4) {
        let kit: Kit = duct_kit(&c);
        let n = c.cylinders.len();
        for round in 0..30 {
            let mut d = draft(&c);
            for step in 0..14 {
                let keys: Vec<String> = d.nodes().into_iter().map(|n| d.key(n)).collect();
                let key = keys[pick(keys.len())].clone();
                let side = |k: usize| if k == 0 { End::Left } else { End::Right };
                let wires = d.wires();
                match pick(7) {
                    0 => drop(d.add(Part::ALL[pick(13)], &kit)),
                    1 => drop(d.remove(&d.siblings(&key, n), &kit)),
                    2 => d.detach(&[key], &kit),
                    3 => drop(d.duplicate(&[key], &kit)),
                    4 if !wires.is_empty() => drop(d.insert(&wires[pick(wires.len())], Part::ALL[pick(13)], &kit)),
                    5 => d.set_silencer(&key, pick(2) == 0),
                    _ => {
                        let (a, b) = (at(&key, side(pick(2))), at(&keys[pick(keys.len())], side(pick(2))));
                        let can = d.can_connect(&a, &b, &kit).is_ok();
                        assert_eq!(d.connect(&a, &b, &kit).is_ok(), can, "{} {round}.{step}: {a:?} {b:?}", c.name);
                    }
                }
                assert!(d.is_sound(), "{} {round}.{step}", c.name);
                let used: usize = d.net().links.iter().map(|l| DuctSystem::link_ports(l).len()).sum();
                assert!(used < 10_000);
                if d.problems(n).is_empty() && d.net() != c.ducts.as_ref().unwrap() {
                    let mut e = c.clone();
                    match adopt_ducts(&mut e, d.clone().finish().0) {
                        Ok(_) if step % 4 == 0 => {
                            // Some wirings are beyond the solver: said, not suffered.
                            match try_ducts(&e) {
                                Ok(()) => whole += 1,
                                Err(e) => {
                                    println!("{} {round}.{step}: {e}", c.name);
                                    beyond += 1;
                                }
                            }
                        }
                        Ok(_) => {}
                        Err(e) => assert!(!kit.kept.is_empty(), "{} {round}.{step}: {e}", c.name),
                    }
                }
            }
        }
    }
    println!("{whole} edited engines run, {beyond} beyond the solver");
    assert!(whole > 10 && beyond * 8 < whole, "{whole} {beyond}");
}

/// A wide tube around the baffle of a tuned pipe, onto its narrow tailpipe: whole, but beyond the solver. It is
/// refused before it reaches the running engine.
#[test]
fn a_network_beyond_the_solver_is_refused() {
    let mut c = load("single_cylinder_2t_125_gp");
    assert_eq!(try_ducts(&c), Ok(()));
    let kit = duct_kit(&c);
    let mut d = draft(&c);
    d.connect(&at("p:diffuser1", End::Right), &at("p:tailpipe", End::Left), &kit).unwrap();
    assert_eq!(d.problems(1), vec![]);
    adopt_ducts(&mut c, d.finish().0).unwrap();
    println!("{:?}", try_ducts(&c));
    assert!(try_ducts(&c).is_err());
}
