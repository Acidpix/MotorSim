//! Fixed output gain of each engine (non-physical, sound only; the tracks stay in Pa).
//!
//! The level of an engine at full load is computed once for each listening point
//! ([`sim_audio::loudness::full_load_levels`]): shipped with the program for its own engines (`levels.toml`),
//! computed in the background and cached in the settings folder for the others. It does not follow an engine
//! being modified (a louder exhaust is heard louder) until that engine is saved or opened again.

use crate::host::{self, Listener};
use sim_audio::loudness::{full_load_levels, gain_for};
use sim_core::engine::EngineConfig;
use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::sync::mpsc::{Receiver, channel};

/// Levels (LUFS re 1 Pa) of one engine, in the order of [`Listener::ALL`].
type PerListener = [f64; 4];
type Table = BTreeMap<String, PerListener>;

/// Levels of the shipped engines, by file name.
const SHIPPED: &str = include_str!("levels.toml");

fn shipped() -> Table {
    toml::from_str(SHIPPED).expect("levels.toml")
}

/// Level assumed for an engine not measured yet: the median of the shipped engines.
fn estimate() -> PerListener {
    let table = shipped();
    std::array::from_fn(|i| {
        let mut v: Vec<f64> = table.values().map(|l| l[i]).collect();
        v.sort_by(f64::total_cmp);
        v.get(v.len() / 2).copied().unwrap_or(20.0)
    })
}

/// Measures an engine (some seconds of computation, on one thread so as to leave the running engine alone).
pub fn measure(cfg: &EngineConfig) -> Result<PerListener, String> {
    let cfg = EngineConfig { threads: 1, ..cfg.clone() };
    let levels = full_load_levels(&cfg, |layout| Listener::ALL.iter().map(|l| host::acoustic_options(layout, &cfg, *l)).collect())?;
    levels.try_into().map_err(|_| "listening points".into())
}

/// Key of an engine that is not shipped: FNV-1a of its whole definition.
fn key(cfg: &EngineConfig) -> Option<String> {
    let text = cfg.to_saved().ok()?;
    // The first line names the version of the program.
    let body = text.split_once('\n')?.1;
    // A two-stroke also has its exhaust walls heard: levels measured before that are measured again.
    let voice: &[u8] = if cfg.two_stroke.is_some() { b"shell" } else { b"" };
    Some(format!("{:016x}", body.bytes().chain(voice.iter().copied()).fold(0xcbf2_9ce4_8422_2325_u64, |h, b| (h ^ u64::from(b)).wrapping_mul(0x0000_0100_0000_01b3))))
}

fn cache_file() -> Option<PathBuf> {
    crate::layout::config_dir().filter(|_| !cfg!(test)).map(|d| d.join("levels.toml"))
}

fn cached() -> Table {
    cache_file().and_then(|f| std::fs::read_to_string(f).ok()).and_then(|t| toml::from_str(&t).ok()).unwrap_or_default()
}

fn keep(key: String, levels: PerListener) {
    let Some(file) = cache_file() else { return };
    let mut table = cached();
    table.insert(key, levels);
    // A lost cache is only measured again.
    if let (Some(dir), Ok(text)) = (file.parent(), toml::to_string(&table)) {
        let _ = std::fs::create_dir_all(dir).and_then(|()| std::fs::write(&file, text));
    }
}

fn shipped_level(path: &Path) -> Option<PerListener> {
    let canonical = |p: &Path| p.canonicalize().ok();
    let mine = canonical(path.parent()?)? == canonical(&host::presets_dir())?;
    shipped().get(path.file_stem()?.to_str()?).copied().filter(|_| mine)
}

/// Level of the engine in use.
pub struct Levels {
    levels: PerListener,
    job: Option<Receiver<PerListener>>,
}

impl Default for Levels {
    fn default() -> Self {
        Self { levels: estimate(), job: None }
    }
}

impl Levels {
    /// Takes the level of the engine of the file `path`. Unknown engine: it is measured in the background when
    /// `compute`; until then the level stays what it was (`fresh` false, the same engine saved) or is estimated.
    pub fn find(&mut self, path: &Path, fresh: bool, compute: bool) {
        self.job = None;
        if fresh {
            self.levels = estimate();
        }
        if let Some(l) = shipped_level(path) {
            self.levels = l;
            return;
        }
        let Ok(cfg) = host::load_config(&path.to_string_lossy()) else { return };
        let Some(key) = key(&cfg) else { return };
        if let Some(l) = cached().get(&key) {
            self.levels = *l;
        } else if compute {
            let (tx, rx) = channel();
            self.job = Some(rx);
            std::thread::spawn(move || {
                if let Ok(levels) = measure(&cfg) {
                    keep(key, levels);
                    let _ = tx.send(levels);
                }
            });
        }
    }

    /// Takes the result of the measurement; whether the level changed.
    pub fn poll(&mut self) -> bool {
        use std::sync::mpsc::TryRecvError;
        match self.job.as_ref().map(Receiver::try_recv) {
            Some(Ok(levels)) => {
                (self.levels, self.job) = (levels, None);
                true
            }
            Some(Err(TryRecvError::Disconnected)) => {
                self.job = None;
                true
            }
            _ => false,
        }
    }

    /// Whether a measurement is under way.
    pub fn measuring(&self) -> bool {
        self.job.is_some()
    }

    /// Output gain at the listening point, full scale per Pa.
    pub fn gain(&self, listener: Listener) -> f32 {
        let i = Listener::ALL.iter().position(|l| *l == listener).unwrap_or(0);
        gain_for(self.levels[i])
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn presets() -> Vec<PathBuf> {
        let mut v: Vec<_> = std::fs::read_dir(host::presets_dir()).unwrap().map(|f| f.unwrap().path()).collect();
        v.sort();
        v
    }

    #[test]
    fn every_shipped_engine_has_its_level() {
        for p in presets() {
            assert!(shipped_level(&p).is_some(), "{}: run `cargo test --release -p app write_shipped_levels -- --ignored`", p.display());
        }
        assert_eq!(shipped().len(), presets().len());
    }

    /// Writes `levels.toml`; to run after a change of the sound or of a shipped engine.
    #[test]
    #[ignore = "measures every shipped engine"]
    fn write_shipped_levels() {
        let lines = std::thread::scope(|scope| {
            let jobs: Vec<_> = presets()
                .into_iter()
                .map(|p| scope.spawn(move || {
                    let cfg = host::load_config(&p.to_string_lossy()).unwrap();
                    let l = measure(&cfg).unwrap();
                    format!("{} = [{:.1}, {:.1}, {:.1}, {:.1}]\n", p.file_stem().unwrap().to_string_lossy(), l[0], l[1], l[2], l[3])
                }))
                .collect();
            jobs.into_iter().map(|j| j.join().unwrap()).collect::<String>()
        });
        let head = "# Full-load level of each shipped engine, LUFS re 1 Pa: rider, trackside, behind the exhaust, near the intake.\n# Written by the test `write_shipped_levels`.\n";
        std::fs::write(concat!(env!("CARGO_MANIFEST_DIR"), "/src/levels.toml"), format!("{head}{lines}")).unwrap();
    }
}
