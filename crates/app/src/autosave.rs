//! Automatic saving of the engines of the user: each change of an engine opened from their folder is written
//! to its file, once it has settled, and before another engine takes its place. Undo takes it back.

use std::path::PathBuf;

use sim_core::engine::config::EngineConfig;

use crate::App;

/// Time between two looks at the engine, s: a change is written when two in a row find it the same.
const PERIOD: f64 = 0.5;

/// The file the running engine is kept in.
pub(crate) struct Watched {
    path: PathBuf,
    /// The engine as it is in the file.
    saved: String,
    /// A change seen at the last look and not written yet.
    seen: Option<String>,
    next_look: f64,
}

/// What of an engine is worth writing when it changes: neither the position of the throttle, which is the
/// driver's, nor what the control unit learns by itself as the engine runs. Both are written with the rest.
fn fingerprint(cfg: &EngineConfig) -> String {
    let mut c = cfg.clone();
    c.throttle = 0.0;
    c.ecu.learned = c.ecu.ve.clone();
    format!("{c:?}")
}

impl App {
    /// The running engine is what the file `path` holds: its changes go there if it is one of the user's.
    pub(crate) fn watch_engine(&mut self, path: &str) {
        self.autosave = self.library.owns(std::path::Path::new(path)).then(|| Watched { path: path.into(), saved: fingerprint(&self.cfg), seen: None, next_look: 0.0 });
    }

    /// Writes the changes that have settled; `now` in seconds, `busy` while a gesture is going on.
    pub(crate) fn tick_autosave(&mut self, now: f64, busy: bool) {
        let Some(w) = &mut self.autosave else { return };
        if now < w.next_look {
            return;
        }
        w.next_look = now + PERIOD;
        let found = self.unsaved().filter(|_| !busy);
        let Some(w) = &mut self.autosave else { return };
        if found.is_some() && w.seen == found {
            self.autosave_now();
        } else {
            w.seen = found;
        }
    }

    /// Writes the changes at once: another engine is about to take the place of this one, or the program ends.
    pub(crate) fn autosave_now(&mut self) {
        let Some(found) = self.unsaved() else { return };
        let Some(path) = self.autosave.as_ref().map(|w| w.path.clone()) else { return };
        let name = self.cfg.name.clone();
        match self.write_engine(&name, &path) {
            Ok(()) => self.library.rewritten(&path, self.ctx.as_ref()),
            // Said once: tried again at the next change.
            Err(e) => self.banner = Some(e),
        }
        if let Some(w) = &mut self.autosave {
            (w.saved, w.seen) = (found, None);
        }
    }

    /// The engine as it is now, if its file is to be written.
    fn unsaved(&self) -> Option<String> {
        let w = self.autosave.as_ref().filter(|_| self.prefs.auto_save.0)?;
        // A refused change is not kept, nor are ducts the solver has not been tried with; and a file
        // deleted meanwhile stays deleted.
        let untried = self.cfg.ducts.as_ref().is_some_and(|d| d.links != self.tried_ducts);
        if self.is_computing() || self.settings_error.is_some() || untried || !w.path.is_file() {
            return None;
        }
        Some(fingerprint(&self.cfg)).filter(|f| *f != w.saved)
    }
}
