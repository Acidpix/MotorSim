//! Keyboard and gamepad control with user-defined bindings (architecture §25.1).
//!
//! Actions: progressive throttle (up / down at adjustable rates, or full while held), starter,
//! ignition, time control, mute. Keyboard keys are rebindable ("press a key"); the gamepad
//! (crate `gilrs`) drives the throttle with an analog trigger (dead zone and response curve) and the
//! other actions with buttons. The profile is saved as TOML in the user configuration folder.

use sim_core::t;
use std::collections::BTreeMap;

use eframe::egui::{self, Key};
use serde::{Deserialize, Serialize};

/// A bindable action.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub enum Action {
    /// Open the throttle progressively while held.
    ThrottleUp,
    /// Close the throttle progressively while held.
    ThrottleDown,
    /// Full throttle while held.
    ThrottleFull,
    /// Starter while held.
    Starter,
    /// Ignition on / off.
    Ignition,
    /// Pause / real time.
    Pause,
    /// Slow motion on / off.
    Slow,
    /// Step one crank degree.
    StepDegree,
    /// Step one cycle.
    StepCycle,
    /// Back to the start of the cycle.
    CycleStart,
    /// Mute all tracks / restore.
    MuteAll,
    /// Next gear of the vehicle.
    GearUp,
    /// Previous gear of the vehicle.
    GearDown,
}

impl Action {
    /// In display order.
    pub const ALL: [Action; 13] = [
        Action::ThrottleUp,
        Action::ThrottleDown,
        Action::ThrottleFull,
        Action::Starter,
        Action::Ignition,
        Action::Pause,
        Action::Slow,
        Action::StepDegree,
        Action::StepCycle,
        Action::CycleStart,
        Action::MuteAll,
        Action::GearUp,
        Action::GearDown,
    ];

    /// Label.
    pub fn label(self) -> &'static str {
        match self {
            Action::ThrottleUp => t!("Papillon : ouvrir", "Throttle: open"),
            Action::ThrottleDown => t!("Papillon : fermer", "Throttle: close"),
            Action::ThrottleFull => t!("Papillon à fond (maintenu)", "Full throttle (held)"),
            Action::Starter => t!("Démarreur (maintenu)", "Starter (held)"),
            Action::Ignition => t!("Contact", "Ignition"),
            Action::Pause => t!("Pause / temps réel", "Pause / real time"),
            Action::Slow => t!("Ralenti", "Slow motion"),
            Action::StepDegree => t!("Pas d'un degré", "Step by one degree"),
            Action::StepCycle => t!("Pas d'un cycle", "Step by one cycle"),
            Action::CycleStart => t!("Début du cycle", "Start of the cycle"),
            Action::MuteAll => t!("Couper le son", "Mute"),
            Action::GearUp => t!("Rapport supérieur", "Gear up"),
            Action::GearDown => t!("Rapport inférieur", "Gear down"),
        }
    }
}

/// Gamepad buttons that can be bound (names of `gilrs::Button`).
pub const PAD_BUTTONS: [&str; 10] = [
    "South",
    "East",
    "North",
    "West",
    "LeftTrigger",
    "RightTrigger",
    "Start",
    "Select",
    "DPadUp",
    "DPadDown",
];

/// Input profile.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Bindings {
    /// Keyboard key of each action (egui key name).
    pub keys: BTreeMap<Action, String>,
    /// Gamepad button of each action (gilrs button name).
    pub pad: BTreeMap<Action, String>,
    /// Throttle opening rate while the key is held, per second.
    pub rise_per_s: f64,
    /// Throttle closing rate while the key is held, per second.
    pub fall_per_s: f64,
    /// Release the throttle back to zero when no throttle key is held.
    pub auto_return: bool,
    /// Gamepad trigger axis for the throttle (gilrs axis name).
    pub pad_axis: String,
    /// Dead zone of the trigger, 0..1.
    pub dead_zone: f64,
    /// Response exponent of the trigger (1 = linear, > 1 = finer near idle).
    pub curve: f64,
}

impl Default for Bindings {
    fn default() -> Self {
        let keys = [
            (Action::ThrottleUp, "ArrowUp"),
            (Action::ThrottleDown, "ArrowDown"),
            (Action::ThrottleFull, "W"),
            (Action::Starter, "S"),
            (Action::Ignition, "I"),
            (Action::Pause, "Space"),
            (Action::Slow, "L"),
            (Action::StepDegree, "Period"),
            (Action::StepCycle, "N"),
            (Action::CycleStart, "Home"),
            (Action::MuteAll, "M"),
            (Action::GearUp, "PageUp"),
            (Action::GearDown, "PageDown"),
        ]
        .into_iter()
        .map(|(a, k)| (a, k.to_string()))
        .collect();
        let pad = [
            (Action::Starter, "South"),
            (Action::Ignition, "North"),
            (Action::Pause, "Start"),
            (Action::StepCycle, "East"),
            (Action::GearUp, "RightTrigger"),
            (Action::GearDown, "LeftTrigger"),
        ]
        .into_iter()
        .map(|(a, k)| (a, k.to_string()))
        .collect();
        Bindings {
            keys,
            pad,
            rise_per_s: 1.5,
            fall_per_s: 2.5,
            auto_return: false,
            pad_axis: "RightZ".into(),
            dead_zone: 0.05,
            curve: 1.6,
        }
    }
}

impl Bindings {
    fn path() -> Option<std::path::PathBuf> {
        crate::layout::config_dir().map(|d| d.join("controls.toml"))
    }

    /// Loads the saved profile or the defaults.
    pub fn load() -> Self {
        let mut b: Self = Self::path()
            .and_then(|p| std::fs::read_to_string(p).ok())
            .and_then(|s| toml::from_str(&s).ok())
            .unwrap_or_default();
        // Profiles saved before the vehicle: default gear controls, where they are free.
        let def = Self::default();
        for a in [Action::GearUp, Action::GearDown] {
            for (mine, def) in [(&mut b.keys, &def.keys), (&mut b.pad, &def.pad)] {
                if !mine.contains_key(&a) && !mine.values().any(|k| *k == def[&a]) {
                    mine.insert(a, def[&a].clone());
                }
            }
        }
        b
    }

    /// Saves the profile.
    pub fn save(&self) -> Result<(), String> {
        let p = Self::path().ok_or(t!("aucun dossier de configuration", "no configuration folder"))?;
        if let Some(d) = p.parent() {
            std::fs::create_dir_all(d).map_err(|e| e.to_string())?;
        }
        std::fs::write(p, toml::to_string_pretty(self).map_err(|e| e.to_string())?)
            .map_err(|e| e.to_string())
    }

    /// Key of an action.
    pub fn key(&self, a: Action) -> Option<Key> {
        self.keys.get(&a).and_then(|n| Key::from_name(n))
    }

    /// Axis value (0..1) shaped by the dead zone and the response curve; a stick pulled down (negative)
    /// does not open the throttle.
    pub fn shape_trigger(&self, raw: f64) -> f64 {
        let x = ((raw - self.dead_zone) / (1.0 - self.dead_zone).max(1e-6)).clamp(0.0, 1.0);
        x.powf(self.curve.max(0.1))
    }
}

/// What the input layer asks the application to do this frame.
#[derive(Debug, Default, Clone, PartialEq)]
pub struct Commands {
    /// New throttle opening, if it changed.
    pub throttle: Option<f64>,
    /// Starter held (Some on change).
    pub starter: Option<bool>,
    /// One-shot actions pressed this frame.
    pub pressed: Vec<Action>,
}

/// Live input state.
pub struct InputState {
    /// Profile.
    pub bindings: Bindings,
    /// Action waiting for a key (binding screen) and whether it is a gamepad binding.
    pub capture: Option<(Action, bool)>,
    gilrs: Option<gilrs::Gilrs>,
    /// Name of the connected gamepad, if any.
    pub pad_name: Option<String>,
    /// Raw position of the throttle axis (0 at rest, 1 fully pressed or pushed up).
    pub pad_raw: f64,
    /// Pad last used, when several are connected.
    active_pad: Option<gilrs::GamepadId>,
    /// The pad axis currently holds the throttle open.
    pad_driving: bool,
    starter_held: bool,
    pad_buttons: Vec<String>,
}

/// Position of the throttle axis `name` of a pad.
fn read_pad_axis(pad: &gilrs::Gamepad<'_>, name: &str) -> f64 {
    use gilrs::{Axis, Button};
    // Most pads (all XInput ones) report the triggers as button values instead of axes.
    let (axis, button) = match name {
        "LeftZ" => (Axis::LeftZ, Some(Button::LeftTrigger2)),
        "LeftStickY" => (Axis::LeftStickY, None),
        "RightStickY" => (Axis::RightStickY, None),
        _ => (Axis::RightZ, Some(Button::RightTrigger2)),
    };
    button
        .and_then(|b| pad.button_data(b).map(|d| d.value()))
        .or_else(|| pad.axis_data(axis).map(|d| d.value()))
        .unwrap_or(0.0) as f64
}

/// Throttle after the pad axis (`v`, shaped, 0..1): the throttle follows the axis and closes when it
/// is released; an axis at rest leaves the slider and the keyboard alone. A held opening key can
/// only open further.
fn pad_throttle(thr: f64, v: f64, driving: &mut bool, key_opening: bool) -> f64 {
    let was_driving = std::mem::replace(driving, v > 0.0);
    if key_opening {
        thr.max(v)
    } else if v > 0.0 || was_driving {
        v
    } else {
        thr
    }
}

impl InputState {
    /// Loads the profile and opens the gamepad library (absent pads are fine).
    pub fn new() -> Self {
        InputState {
            bindings: Bindings::load(),
            capture: None,
            gilrs: gilrs::Gilrs::new().ok(),
            pad_name: None,
            pad_raw: 0.0,
            active_pad: None,
            pad_driving: false,
            starter_held: false,
            pad_buttons: Vec::new(),
        }
    }

    /// Reads keyboard and gamepad for this frame (`dt` seconds since the last), given the current
    /// throttle; ignores the keyboard while a text field has focus.
    pub fn update(&mut self, ctx: &egui::Context, dt: f64, throttle: f64) -> Commands {
        let mut out = Commands::default();
        let b = self.bindings.clone();
        // Binding capture: the next key (or button) goes to the waiting action.
        if let Some((action, pad)) = self.capture {
            if !pad {
                let key = ctx.input(|i| {
                    i.events.iter().find_map(|e| {
                        if let egui::Event::Key {
                            key, pressed: true, ..
                        } = e
                        {
                            Some(*key)
                        } else {
                            None
                        }
                    })
                });
                if let Some(k) = key {
                    if k != Key::Escape {
                        self.bindings.keys.insert(action, k.name().to_string());
                    }
                    self.capture = None;
                }
            }
        }
        let typing = ctx.egui_wants_keyboard_input();
        let mut thr = throttle;
        let mut starter = self.starter_held;
        let mut key_opening = false;
        if !typing && self.capture.is_none() {
            ctx.input(|i| {
                let down = |a: Action| b.key(a).is_some_and(|k| i.key_down(k));
                let pressed = |a: Action| b.key(a).is_some_and(|k| i.key_pressed(k));
                let (up, dn, full) = (
                    down(Action::ThrottleUp),
                    down(Action::ThrottleDown),
                    down(Action::ThrottleFull),
                );
                key_opening = full || up;
                if full {
                    thr = 1.0;
                } else if up {
                    thr += b.rise_per_s * dt;
                } else if dn || b.auto_return {
                    // Released keys return the throttle at the same rate as the "close" key.
                    thr -= b.fall_per_s * dt;
                }
                starter = down(Action::Starter);
                for a in [
                    Action::Ignition,
                    Action::Pause,
                    Action::Slow,
                    Action::StepDegree,
                    Action::StepCycle,
                    Action::CycleStart,
                    Action::MuteAll,
                ] {
                    if pressed(a) {
                        out.pressed.push(a);
                    }
                }
            });
        }
        // Gamepad.
        if let Some(g) = &mut self.gilrs {
            while let Some(ev) = g.next_event() {
                match ev.event {
                    gilrs::EventType::ButtonPressed(..) => self.active_pad = Some(ev.id),
                    // Large moves only: a drifting stick must not take over.
                    gilrs::EventType::AxisChanged(_, v, _) | gilrs::EventType::ButtonChanged(_, v, _)
                        if v.abs() > 0.5 =>
                    {
                        self.active_pad = Some(ev.id)
                    }
                    gilrs::EventType::Disconnected => self.pad_buttons.clear(),
                    _ => {}
                }
                if let gilrs::EventType::ButtonPressed(btn, _) = ev.event {
                    let name = format!("{btn:?}");
                    if let Some((action, true)) = self.capture {
                        self.bindings.pad.insert(action, name.clone());
                        self.capture = None;
                    } else if let Some((a, _)) = b.pad.iter().find(|(_, n)| **n == name) {
                        if *a != Action::Starter {
                            out.pressed.push(*a);
                        }
                    }
                    self.pad_buttons.push(name);
                }
                if let gilrs::EventType::ButtonReleased(btn, _) = ev.event {
                    let name = format!("{btn:?}");
                    self.pad_buttons.retain(|n| *n != name);
                }
            }
            // The pad last used, else the first one connected.
            let pad = self
                .active_pad
                .and_then(|id| g.connected_gamepad(id))
                .or_else(|| g.gamepads().next().map(|(_, p)| p));
            self.pad_raw = 0.0;
            if let Some(pad) = pad {
                self.pad_name = Some(pad.name().to_string());
                self.pad_raw = read_pad_axis(&pad, &b.pad_axis);
                if let Some(btn) = b.pad.get(&Action::Starter) {
                    starter |= self.pad_buttons.iter().any(|n| n == btn);
                }
            } else {
                self.pad_name = None;
            }
        }
        let v = b.shape_trigger(self.pad_raw);
        thr = pad_throttle(thr, v, &mut self.pad_driving, key_opening);
        let thr = thr.clamp(0.0, 1.0);
        if (thr - throttle).abs() > 1e-9 {
            out.throttle = Some(thr);
        }
        if starter != self.starter_held {
            self.starter_held = starter;
            out.starter = Some(starter);
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn throttle_follows_the_pad_axis_and_closes_on_release() {
        let mut driving = false;
        // At rest: the slider value is kept.
        assert_eq!(pad_throttle(0.3, 0.0, &mut driving, false), 0.3);
        assert_eq!(pad_throttle(0.3, 0.8, &mut driving, false), 0.8);
        assert_eq!(pad_throttle(0.8, 0.4, &mut driving, false), 0.4);
        assert_eq!(pad_throttle(0.4, 0.0, &mut driving, false), 0.0);
        // Released: the slider is free again; a held key wins over a smaller axis value.
        assert_eq!(pad_throttle(0.5, 0.0, &mut driving, false), 0.5);
        assert_eq!(pad_throttle(1.0, 0.2, &mut driving, true), 1.0);
        assert_eq!(Bindings::default().shape_trigger(-1.0), 0.0);
    }

    #[test]
    fn defaults_round_trip_and_trigger_shape() {
        let b = Bindings::default();
        let s = toml::to_string_pretty(&b).unwrap();
        let c: Bindings = toml::from_str(&s).unwrap();
        assert_eq!(c.keys, b.keys);
        for a in Action::ALL {
            assert!(b.key(a).is_some(), "{a:?} has a valid key");
        }
        assert_eq!(b.shape_trigger(0.03), 0.0);
        assert!((b.shape_trigger(1.0) - 1.0).abs() < 1e-12);
        assert!(b.shape_trigger(0.5) < 0.5); // curve > 1: finer near idle
    }
}
