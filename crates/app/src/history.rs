//! Undo and redo of the changes of the engine (architecture §40).
//!
//! Whole configurations are kept. The throttle position is the driver's and stays; so do the maps of the control
//! unit, which have their own undo, except when the undone change made them.

use std::time::{Duration, Instant};

use sim_audio::model::ModelCommand;
use sim_core::engine::config::EngineConfig;
use sim_core::params::{self, ApplyKind};

use crate::App;

/// Most changes kept.
const DEPTH: usize = 100;
/// Changes of the same settings closer together than this are one gesture.
const GESTURE: Duration = Duration::from_millis(800);

struct Step {
    /// The engine on the other side of the change.
    cfg: EngineConfig,
    /// The change made the maps of the control unit too.
    maps: bool,
}

#[derive(Default)]
pub(crate) struct History {
    undo: Vec<Step>,
    redo: Vec<Step>,
    last: Option<(String, Instant)>,
}

impl History {
    pub(crate) fn can_undo(&self) -> bool {
        !self.undo.is_empty()
    }

    pub(crate) fn can_redo(&self) -> bool {
        !self.redo.is_empty()
    }

    /// The next change starts a step, whatever it touches.
    pub(crate) fn break_gesture(&mut self) {
        self.last = None;
    }

    /// Notes a change from `before` to `after`. `what` names the settings touched: the successive values of a drag
    /// are one step.
    pub(crate) fn record(&mut self, before: EngineConfig, after: &EngineConfig, what: &str) {
        let now = Instant::now();
        let same_gesture = self.last.as_ref().is_some_and(|(w, at)| w == what && now - *at < GESTURE);
        self.last = Some((what.to_string(), now));
        self.redo.clear();
        let top = self.undo.last();
        // A drag on a drawing applies every value to where it started.
        if same_gesture || top.is_some_and(|s| format!("{:?}", s.cfg) == format!("{before:?}")) {
            return;
        }
        let maps = before.ecu != after.ecu;
        self.undo.push(Step { cfg: before, maps });
        if self.undo.len() > DEPTH {
            self.undo.remove(0);
        }
    }
}

impl App {
    /// Goes back to the engine before the last change, or forward again (`redo`).
    pub(crate) fn step_history(&mut self, redo: bool) {
        let from = if redo { &mut self.history_cfg.redo } else { &mut self.history_cfg.undo };
        let Some(step) = from.pop() else { return };
        self.history_cfg.last = None;
        let old = self.cfg.clone();
        let mut new = step.cfg;
        new.throttle = old.throttle;
        if !step.maps {
            new.ecu = old.ecu.clone();
        }
        let back = Step { cfg: old.clone(), maps: step.maps };
        if redo { self.history_cfg.undo.push(back) } else { self.history_cfg.redo.push(back) }
        self.cfg = new;
        self.settings_error = None;
        // Settings the running engine takes at once are sent to it; anything else waits for « Apply ».
        let mut same = old;
        for s in params::registry(&self.cfg).iter().filter(|s| s.apply == ApplyKind::Hot) {
            let v = params::get(&self.cfg, &s.id);
            if let Some(v) = v.filter(|_| params::get(&same, &s.id) != v) {
                self.send(ModelCommand::Param(s.id.clone(), v));
                if s.id == "ignition.advance" {
                    self.send(ModelCommand::Advance(v));
                }
                let _ = params::set(&mut same, &s.id, v);
            }
        }
        if step.maps {
            self.send(ModelCommand::Ecu(Box::new(self.cfg.ecu.clone())));
            same.ecu = self.cfg.ecu.clone();
        }
        // The drawing of the ducts is nothing to the engine.
        (same.duct_places, same.duct_draft) = (self.cfg.duct_places.clone(), self.cfg.duct_draft.clone());
        self.sync_cams();
        if format!("{same:?}") != format!("{:?}", self.cfg) {
            self.rebuild_pending = true;
        }
    }

    /// Ctrl+Z, Ctrl+Y and Ctrl+Shift+Z, except while a text is typed and where the maps have their own.
    pub(crate) fn history_keys(&mut self, ctx: &eframe::egui::Context) {
        use eframe::egui::{Key, Modifiers};
        if self.workspace == crate::Workspace::Ecu || ctx.egui_wants_keyboard_input() {
            return;
        }
        // Shift first: a shortcut without it would take the key too.
        let redo = ctx.input_mut(|i| i.consume_key(Modifiers::COMMAND | Modifiers::SHIFT, Key::Z) || i.consume_key(Modifiers::COMMAND, Key::Y));
        let undo = ctx.input_mut(|i| i.consume_key(Modifiers::COMMAND, Key::Z));
        if redo {
            self.step_history(true);
        } else if undo {
            self.step_history(false);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn changes_are_undone_and_redone() {
        let cfg = crate::host::load_config(concat!(env!("CARGO_MANIFEST_DIR"), "/../../presets/inline4_4t_si.toml")).unwrap();
        let mut app = App::new(cfg, false);
        let bore = params::get(&app.cfg, "geometry.bore").unwrap();
        // A drag: one step, whatever the number of values.
        app.apply_param("geometry.bore", bore + 1e-3);
        app.apply_param("geometry.bore", bore + 2e-3);
        app.apply_param("controls.idle_throttle", 0.1);
        assert!(app.history_cfg.can_undo() && !app.history_cfg.can_redo());
        app.step_history(false);
        app.step_history(false);
        assert_eq!(params::get(&app.cfg, "geometry.bore"), Some(bore));
        assert!(!app.history_cfg.can_undo());
        app.step_history(true);
        assert_eq!(params::get(&app.cfg, "geometry.bore"), Some(bore + 2e-3));
        // The throttle is not a change of the engine.
        app.step_history(false);
        app.apply_param("controls.throttle", 0.3);
        assert!(!app.history_cfg.can_undo() && app.history_cfg.can_redo());
    }
}
