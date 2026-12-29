//! Engines saved by the application (`EngineConfig::to_saved`).

use sim_core::engine::{Engine, EngineConfig};
use sim_core::params;

const PRESETS: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../../presets");
const SAMPLE: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/saved_engine.toml");

fn modified() -> EngineConfig {
    let mut c = EngineConfig::load(format!("{PRESETS}/inline4_4t_si_turbo.toml")).unwrap();
    for (id, v) in [("geometry.bore", 0.0875), ("engine.cylinders", 3.0), ("ignition.rev_limit", 750.0)] {
        if params::get(&c, id).is_some() {
            params::set(&mut c, id, v).unwrap();
        }
    }
    c.name = "Mon moteur « d'été »".into();
    c
}

/// Every field comes back, to the last bit, on every preset and on a changed engine.
#[test]
fn a_saved_engine_comes_back_identical() {
    let files = std::fs::read_dir(PRESETS).unwrap().map(|f| f.unwrap().path()).filter(|p| p.extension().is_some_and(|x| x == "toml"));
    let mut all: Vec<EngineConfig> = files.map(|p| EngineConfig::load(p).unwrap()).collect();
    all.push(modified());
    // Fuel with properties of its own.
    all.push(EngineConfig::load(concat!(env!("CARGO_MANIFEST_DIR"), "/../../validation/epa_inline4_2.0l_di/engine.toml")).unwrap());
    assert!(all.len() >= 17);
    for c in all {
        let back = EngineConfig::from_toml(&c.to_saved().unwrap()).unwrap_or_else(|e| panic!("{}: {e}", c.name));
        assert_eq!(format!("{back:?}"), format!("{c:?}"));
    }
}

/// An engine saved by an earlier version still opens and runs. If this fails after adding a field to the
/// configuration, give the field a `#[serde(default)]`; do not rewrite the file.
#[test]
fn engines_of_earlier_versions_still_open() {
    let c = EngineConfig::load(SAMPLE).unwrap();
    assert_eq!((c.cylinders.len(), c.name.as_str()), (3, "Mon moteur « d'été »"));
    let mut e = Engine::new(c, 300.0).unwrap();
    for _ in 0..2000 {
        e.step().unwrap();
    }
}

/// Writes the sample of the test above: once, for the version that introduced it.
#[test]
#[ignore]
fn write_sample() {
    std::fs::create_dir_all(std::path::Path::new(SAMPLE).parent().unwrap()).unwrap();
    std::fs::write(SAMPLE, modified().to_saved().unwrap()).unwrap();
}
