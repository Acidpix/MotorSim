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
    DuctDraft::of_engine(c).unwrap()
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
    adopt_ducts(&mut c, d).unwrap();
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
    adopt_ducts(&mut c, d).unwrap();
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
    let net = d.net();
    let DuctLink::Throttle { a, b, .. } = net.links.iter().find(|l| matches!(l, DuctLink::Throttle { .. })).unwrap() else { unreachable!() };
    assert_eq!((a.end, b.end), (End::Right, End::Left), "drawn in the way of the gas");
    adopt_ducts(&mut c, d).unwrap();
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
    adopt_ducts(&mut without, d.clone()).unwrap();
    runs(&without, "turbocharger without a wastegate");
    // Its wastegate, around the turbine.
    let gate = d.add(Part::Wastegate, &kit).unwrap();
    let beside = |d: &DuctDraft, side| d.wires().into_iter().find(|w| w.b == at(&turbine, side)).unwrap().a;
    let (up, down) = (beside(&d, End::Left), beside(&d, End::Right));
    d.connect(&up, &at(&gate, End::Left), &kit).unwrap();
    d.connect(&at(&gate, End::Right), &down, &kit).unwrap();
    assert_eq!(d.problems(4), vec![]);
    assert!(adopt_ducts(&mut c, d).unwrap().redone);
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
                Err(e) => assert!(!e.is_empty() && base.part_refusal(part, &kit).as_ref() == Some(&e), "{part:?}"),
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
        assert!(kit.kept.is_empty(), "every carburettor of the presets is one node");
        assert!(base.remove(&["c:0".into()], &kit).is_err());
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
    // All but the carburettor, which does not go with a turbocharger, and a fifth injector.
    for part in Part::ALL {
        assert_eq!(d.part_refusal(part, &kit).is_some(), d.add(part, &kit).is_err());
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
                    0 => drop(d.add(Part::ALL[pick(15)], &kit)),
                    1 => drop(d.remove(&d.siblings(&key, n), &kit)),
                    2 => d.detach(&[key], &kit),
                    3 => drop(d.duplicate(&[key], &kit)),
                    4 if !wires.is_empty() => drop(d.insert(&wires[pick(wires.len())], Part::ALL[pick(15)], &kit)),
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
                    match adopt_ducts(&mut e, d.clone()) {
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
                        Err(e) => panic!("{} {round}.{step}: {e}", c.name),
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
    adopt_ducts(&mut c, d).unwrap();
    println!("{:?}", try_ducts(&c));
    assert!(try_ducts(&c).is_err());
}

/// Equivalence ratio of each cylinder, wide open at 3000 rpm after some cycles.
fn richness(c: &EngineConfig) -> f64 {
    let mut c = c.clone();
    c.throttle = 1.0;
    let mut b = sim_core::engine::dyno::Bench::new(&c, 3000.0 * std::f64::consts::TAU / 60.0).unwrap();
    let r = b.settle().unwrap().0;
    let afr = sim_core::thermo::mixture::GasModel::new(c.fuel.clone()).afr_st;
    let phi = r.fuel_mass / r.air_mass * afr;
    println!("torque {:.0} N.m, phi {phi:.2}", r.torque);
    assert!(r.torque > 100.0, "{}", r.torque);
    phi
}

/// The carburettor of the preset is one node, wired like any element.
#[test]
fn a_carburettor_is_one_node() {
    let c = load("single_cylinder_4t_si_carb");
    let kit = duct_kit(&c);
    let mut d = draft(&c);
    let [(link, _)] = d.carburettors()[..] else { panic!("one carburettor") };
    let key = d.key(NodeRef::Link(link));
    assert!(d.node("p:carb_inlet").is_none() && d.node("p:carb_outlet").is_none());
    let of: Vec<Wire> = d.wires().into_iter().filter(|w| w.a.node == key || w.b.node == key).collect();
    assert_eq!(of.len(), 2, "{of:?}");
    // Unplugged at its inlet and plugged again: the same engine, its jets untouched.
    let up = of.iter().find(|w| w.a == at(&key, End::Left) || w.b == at(&key, End::Left)).unwrap().clone();
    d.disconnect(&at(&key, End::Left), &kit).unwrap();
    assert!(d.problems(1).iter().any(|p| p.node == key), "{:?}", d.problems(1));
    d.connect(&up.a, &up.b, &kit).unwrap();
    assert_eq!(d.problems(1), vec![]);
    let mut same = c.clone();
    adopt_ducts(&mut same, d.clone()).unwrap();
    assert_eq!(same.fuel_system, c.fuel_system);
    // Without it, no fuel.
    d.remove(&[key], &kit).unwrap();
    assert!(d.net().pipes.iter().all(|p| !p.name.starts_with("carb_")) && d.carburettors().is_empty());
    assert!(d.part_refusal(Part::Compressor, &kit).is_none());
}

/// Injectors come off, a carburettor goes on: the engine becomes a carburettor engine, and back.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn fuel_systems_are_swapped_by_hand() {
    use sim_core::fuel::FuelSystemKind;
    let mut c = load("inline4_4t_si");
    let kit = duct_kit(&c);
    let mut d = draft(&c);
    assert_eq!(d.injector_pipes(4).len(), 4);
    let injectors: Vec<String> = (0..4).map(|k| format!("i:{k}")).collect();
    assert_eq!(d.siblings("i:0", 4), injectors);
    d.remove(&injectors, &kit).unwrap();
    assert_eq!(d.problems(4).len(), 1, "no fuel: {:?}", d.problems(4));
    let before = wire_at(&d, &at("p:throttle_body", End::Left)).unwrap();
    d.insert(&before, Part::Carburettor, &kit).unwrap();
    // The former throttle is still after it.
    let throttle = d.nodes().into_iter().find(|n| matches!(n, NodeRef::Link(i) if matches!(d.net().links[*i], DuctLink::Throttle { .. }) && d.carburettor(*i).is_none())).map(|n| d.key(n)).unwrap();
    assert!(d.problems(4).len() == 1 && d.problems(4)[0].text.contains("throttle"), "{:?}", d.problems(4));
    d.remove(&[throttle], &kit).unwrap();
    d.connect(&at("p:throttle_body", End::Right), &at("p:plenum_inlet", End::Left), &kit).unwrap();
    assert_eq!(d.problems(4), vec![]);
    assert!(d.part_refusal(Part::Turbine, &kit).is_some(), "no turbocharger with it");
    assert!(adopt_ducts(&mut c, d).unwrap().redone);
    let FuelSystemKind::Carburettor(list) = &c.fuel_system.kind else { panic!("{:?}", c.fuel_system.kind) };
    assert_eq!(list.len(), 1);
    let phi = richness(&c);
    assert!((0.85..1.25).contains(&phi), "jetted for the engine: {phi}");
    // Back to injectors: the carburettor and them, then them alone.
    let mut d = draft(&c);
    let key = d.key(NodeRef::Link(d.carburettors()[0].0));
    for _ in 0..4 {
        d.add(Part::Injector, &kit).unwrap();
    }
    assert!(d.add(Part::Injector, &kit).is_err());
    assert_eq!(d.problems(4).len(), 1, "both: {:?}", d.problems(4));
    let (up, down) = {
        let w: Vec<Wire> = d.wires().into_iter().filter(|w| w.a.node == key || w.b.node == key).collect();
        let far = |side| w.iter().find_map(|w| if w.a == at(&key, side) { Some(w.b.clone()) } else if w.b == at(&key, side) { Some(w.a.clone()) } else { None }).unwrap();
        (far(End::Left), far(End::Right))
    };
    d.remove(&[key], &kit).unwrap();
    d.connect(&up, &down, &kit).unwrap();
    assert_eq!(d.problems(4), vec![]);
    adopt_ducts(&mut c, d).unwrap();
    assert!(matches!(c.fuel_system.kind, FuelSystemKind::PortInjection) && c.fuel_system.injector_pipes.is_empty());
    let phi = richness(&c);
    assert!((0.85..1.25).contains(&phi), "{phi}");
}

/// An injector sprays where it is plugged: farther up, the fuel comes later and the mixture stays right.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn injectors_move_along_the_intake() {
    let c = load("inline4_4t_si");
    let kit = duct_kit(&c);
    let on = |pipe: &dyn Fn(usize) -> String| {
        let mut d = draft(&c);
        for k in 0..4 {
            // Refused when it is there already.
            let _ = d.connect(&at(&format!("i:{k}"), End::Right), &at(&pipe(k), End::Left), &kit);
        }
        d
    };
    // The runner of another cylinder does not do.
    assert_eq!(on(&|k| format!("p:runner{}", (k + 1) % 4 + 1)).problems(4).len(), 4);
    for (what, d) in [("runners", on(&|k| format!("p:runner{}", k + 1))), ("ahead of the throttle", on(&|_| "p:clean_duct".into()))] {
        assert_eq!(d.problems(4), vec![], "{what}");
        let mut e = c.clone();
        adopt_ducts(&mut e, d).unwrap();
        assert_eq!(e.fuel_system.injector_pipes.len(), 4);
        let back = EngineConfig::from_toml(&e.to_saved().unwrap()).unwrap();
        assert_eq!(back.fuel_system, e.fuel_system);
        // The drawing says where they are.
        assert_eq!(draft(&back).injector_pipes(4)[1].1, e.fuel_system.injector_pipes[1]);
        let g = Engine::new(e.clone(), 300.0).unwrap().geometry();
        assert_eq!(e.ducts.as_ref().unwrap().pipes[g.injector_sites[1].0].name, e.fuel_system.injector_pipes[1]);
        let phi = richness(&e);
        assert!((0.85..1.25).contains(&phi), "{what}: {phi}");
    }
    // The port again: nothing left of the change.
    let mut e = c.clone();
    adopt_ducts(&mut e, on(&|k| format!("p:intake_port{}", k + 1))).unwrap();
    assert_eq!(e.fuel_system, c.fuel_system);
}

/// One injector on a common tube feeds all the cylinders, after the throttle or ahead of it.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn a_single_injector_feeds_all_the_cylinders() {
    let c = load("inline4_4t_si");
    let kit = duct_kit(&c);
    let mut d = draft(&c);
    assert!(d.add(Part::SingleInjector, &kit).is_err(), "not beside those of the cylinders");
    d.remove(&d.siblings("i:0", 4), &kit).unwrap();
    let key = d.add(Part::SingleInjector, &kit).unwrap();
    assert!(d.add(Part::Injector, &kit).is_err());
    assert_eq!(d.problems(4), vec![]);
    assert_eq!(d.injector_pipes(4)[3].1, "throttle_body", "ahead of the throttle");
    // The tube of one cylinder does not do.
    let mut own = d.clone();
    own.connect(&at(&key, End::Right), &at("p:runner2", End::Left), &kit).unwrap();
    assert_eq!(own.problems(4).len(), 1);
    for tube in ["throttle_body", "plenum_inlet"] {
        let mut d = d.clone();
        let _ = d.connect(&at(&key, End::Right), &at(&format!("p:{tube}"), End::Left), &kit);
        let mut e = c.clone();
        adopt_ducts(&mut e, d).unwrap();
        assert_eq!(e.fuel_system.injector_pipes, vec![tube.to_string(); 4]);
        // Drawn again as one.
        let back = draft(&e);
        assert!(back.node(&key).is_some() && back.node("i:0").is_none());
        let phi = richness(&e);
        assert!((0.85..1.25).contains(&phi), "{tube}: {phi}");
    }
    // The wizard's plan.
    let planned = plan::DuctPlan { extent: plan::Extent::All, layout: plan::Layout::SinglePoint, dims: Vec::new() }.build(&c).unwrap();
    assert!(draft(&planned).node(&key).is_some());
    let phi = richness(&planned);
    assert!((0.85..1.25).contains(&phi), "plan: {phi}");
}

/// A carburettor inserted on the runner of each cylinder, after the throttle is taken out.
#[test]
#[cfg_attr(debug_assertions, ignore)]
fn a_carburettor_for_each_cylinder_is_put_by_hand() {
    use sim_core::fuel::FuelSystemKind;
    let mut c = load("inline4_4t_si");
    let kit = duct_kit(&c);
    let mut d = draft(&c);
    d.remove(&d.siblings("i:0", 4), &kit).unwrap();
    let throttle = d.nodes().into_iter().find(|n| matches!(n, NodeRef::Link(i) if matches!(d.net().links[*i], DuctLink::Throttle { .. }))).map(|n| d.key(n)).unwrap();
    d.remove(&[throttle], &kit).unwrap();
    d.connect(&at("p:throttle_body", End::Right), &at("p:plenum_inlet", End::Left), &kit).unwrap();
    let wire = wire_at(&d, &at("p:runner1", End::Right)).unwrap();
    let peers = d.peer_wires(&wire, 4);
    assert_eq!(peers.len(), 4);
    for w in &peers {
        d.insert(w, Part::Carburettor, &kit).unwrap();
    }
    assert_eq!(d.problems(4), vec![]);
    adopt_ducts(&mut c, d).unwrap();
    let FuelSystemKind::Carburettor(list) = &c.fuel_system.kind else { panic!("{:?}", c.fuel_system.kind) };
    assert_eq!(list.len(), 4);
    let phi = richness(&c);
    assert!((0.8..1.3).contains(&phi), "{phi}");
}
