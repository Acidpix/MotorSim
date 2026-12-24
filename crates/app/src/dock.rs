//! Workspaces of dockable panes (architecture §25.1): each top-bar tab is a workspace with its own
//! layout of panes that can be moved, resized, stacked in tabs, detached, closed and added back.
//! Layouts are saved to the user's configuration folder.

use std::path::PathBuf;

use eframe::egui;
use egui_dock::{DockArea, DockState, NodeIndex, SurfaceIndex, TabViewer};
use serde::{Deserialize, Serialize};

use crate::App;

/// One dockable pane.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Pane {
    /// Technical sheet of the engine (from the configuration).
    EngineSheet,
    /// Subsystem menu opening the matching settings.
    ConfigMenu,
    /// Settings generated from the parameter registry.
    Settings,
    /// Main engine view (cross-section, head, timing wheel, ducts).
    View,
    /// Large instrument values.
    Instruments,
    /// Analog dials.
    Dials,
    /// Ambient conditions.
    Conditions,
    /// Driver controls (throttle, starter, ignition, speed hold).
    SimControl,
    /// Time control (real time, pause, slow motion, steps, rewind).
    TimeControl,
    /// Bench results summary.
    Performance,
    /// Torque and power curves of the bench.
    Curves,
    /// Brake specific fuel consumption of the bench.
    Bsfc,
    /// Scrolling real-time data.
    RealTime,
    /// Per-cylinder strip.
    Cylinders,
    /// p–V diagram.
    PV,
    /// p–θ diagram.
    PTheta,
    /// Valve flows over the cycle.
    Flows,
    /// Bench control and plots.
    Bench,
    /// Discretisation error study.
    Convergence,
    /// Thermal gauges and cycle results.
    Thermal,
    /// Audio tracks.
    Mixer,
    /// Spectrum and spectrogram.
    Spectrum,
    /// Preset library.
    Library,
    /// Keyboard and gamepad bindings.
    Controls,
}

impl Pane {
    /// Every pane, for the "add a pane" menu.
    pub const ALL: [Pane; 24] = [
        Pane::EngineSheet,
        Pane::ConfigMenu,
        Pane::Settings,
        Pane::View,
        Pane::Instruments,
        Pane::Dials,
        Pane::Conditions,
        Pane::SimControl,
        Pane::TimeControl,
        Pane::Performance,
        Pane::Curves,
        Pane::Bsfc,
        Pane::RealTime,
        Pane::Cylinders,
        Pane::PV,
        Pane::PTheta,
        Pane::Flows,
        Pane::Bench,
        Pane::Convergence,
        Pane::Thermal,
        Pane::Mixer,
        Pane::Spectrum,
        Pane::Library,
        Pane::Controls,
    ];

    /// Title shown in the tab.
    pub fn title(self) -> &'static str {
        match self {
            Pane::EngineSheet => "Moteur",
            Pane::ConfigMenu => "Configuration",
            Pane::Settings => "Réglages",
            Pane::View => "Vue moteur",
            Pane::Instruments => "Instruments",
            Pane::Dials => "Cadrans",
            Pane::Conditions => "Conditions",
            Pane::SimControl => "Conduite",
            Pane::TimeControl => "Contrôle du temps",
            Pane::Performance => "Performances (banc)",
            Pane::Curves => "Courbes principales",
            Pane::Bsfc => "Consommation spécifique",
            Pane::RealTime => "Données en temps réel",
            Pane::Cylinders => "Cylindres",
            Pane::PV => "Diagramme p–V",
            Pane::PTheta => "Pression p–θ",
            Pane::Flows => "Débits aux soupapes",
            Pane::Bench => "Banc de puissance",
            Pane::Convergence => "Étude de convergence",
            Pane::Thermal => "Thermique et bilan",
            Pane::Mixer => "Pistes audio",
            Pane::Spectrum => "Spectre",
            Pane::Library => "Bibliothèque",
            Pane::Controls => "Commandes",
        }
    }
}

/// A workspace of the top bar.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Workspace {
    /// Overview.
    Home,
    /// Engine configuration.
    Config,
    /// Observing the running engine.
    Simulation,
    /// Cycle analysis and bench.
    Analysis,
    /// Sound.
    Sound,
    /// Preset library.
    Library,
}

impl Workspace {
    /// In top-bar order.
    pub const ALL: [Workspace; 6] = [
        Workspace::Home,
        Workspace::Config,
        Workspace::Simulation,
        Workspace::Analysis,
        Workspace::Sound,
        Workspace::Library,
    ];

    /// Label with its icon.
    pub fn label(self) -> &'static str {
        match self {
            Workspace::Home => "⌂  Accueil",
            Workspace::Config => "🔧  Configuration",
            Workspace::Simulation => "▶  Simulation",
            Workspace::Analysis => "📈  Analyse",
            Workspace::Sound => "🔊  Son",
            Workspace::Library => "📚  Bibliothèque",
        }
    }

    /// Default layout.
    pub fn default_layout(self) -> DockState<Pane> {
        match self {
            Workspace::Home => {
                let mut s = DockState::new(vec![Pane::View]);
                let t = s.main_surface_mut();
                let [top, bottom] = t.split_below(NodeIndex::root(), 0.64, vec![Pane::Instruments]);
                let [b_mid, _b_left] =
                    t.split_left(bottom, 0.24, vec![Pane::SimControl, Pane::TimeControl]);
                t.split_right(b_mid, 0.72, vec![Pane::Conditions]);
                let [center, left] = t.split_left(top, 0.22, vec![Pane::EngineSheet]);
                t.split_below(left, 0.55, vec![Pane::ConfigMenu]);
                let [_, right] = t.split_right(center, 0.66, vec![Pane::Curves, Pane::Performance]);
                t.split_below(right, 0.5, vec![Pane::RealTime, Pane::Bsfc]);
                s
            }
            Workspace::Config => {
                let mut s = DockState::new(vec![Pane::Settings]);
                let t = s.main_surface_mut();
                let [center, _] = t.split_left(
                    NodeIndex::root(),
                    0.22,
                    vec![Pane::ConfigMenu, Pane::Library],
                );
                let [_, right] = t.split_right(center, 0.6, vec![Pane::EngineSheet]);
                t.split_below(right, 0.4, vec![Pane::View]);
                s
            }
            Workspace::Simulation => {
                let mut s = DockState::new(vec![Pane::View]);
                let t = s.main_surface_mut();
                let [top, bottom] = t.split_below(
                    NodeIndex::root(),
                    0.66,
                    vec![Pane::Cylinders, Pane::RealTime],
                );
                t.split_left(bottom, 0.32, vec![Pane::TimeControl, Pane::SimControl]);
                let [_, right] = t.split_right(top, 0.72, vec![Pane::Dials]);
                t.split_below(right, 0.55, vec![Pane::Thermal]);
                s
            }
            Workspace::Analysis => {
                let mut s = DockState::new(vec![Pane::PV]);
                let t = s.main_surface_mut();
                let [top, bottom] =
                    t.split_below(NodeIndex::root(), 0.5, vec![Pane::Bench, Pane::Convergence]);
                let [_, tr] = t.split_right(top, 0.5, vec![Pane::PTheta, Pane::Flows]);
                let _ = tr;
                t.split_right(
                    bottom,
                    0.55,
                    vec![Pane::Curves, Pane::Bsfc, Pane::Performance],
                );
                s
            }
            Workspace::Sound => {
                let mut s = DockState::new(vec![Pane::Spectrum]);
                s.main_surface_mut().split_left(
                    NodeIndex::root(),
                    0.32,
                    vec![Pane::Mixer, Pane::Controls],
                );
                s
            }
            Workspace::Library => {
                let mut s = DockState::new(vec![Pane::Library]);
                s.main_surface_mut()
                    .split_right(NodeIndex::root(), 0.62, vec![Pane::EngineSheet]);
                s
            }
        }
    }
}

/// All workspaces with their layouts.
#[derive(Serialize, Deserialize)]
pub struct Workspaces {
    /// Current workspace.
    pub current: Workspace,
    /// Layout of each workspace, in [`Workspace::ALL`] order.
    pub layouts: Vec<DockState<Pane>>,
}

impl Default for Workspaces {
    fn default() -> Self {
        Workspaces {
            current: Workspace::Home,
            layouts: Workspace::ALL.iter().map(|w| w.default_layout()).collect(),
        }
    }
}

/// Folder of the user settings (`%APPDATA%\MotorSim` on Windows, `~/.config/motorsim` elsewhere).
pub fn config_dir() -> Option<PathBuf> {
    let base = std::env::var_os("APPDATA")
        .map(PathBuf::from)
        .or_else(|| std::env::var_os("HOME").map(|h| PathBuf::from(h).join(".config")))?;
    Some(base.join(if cfg!(windows) {
        "MotorSim"
    } else {
        "motorsim"
    }))
}

impl Workspaces {
    fn path() -> Option<PathBuf> {
        config_dir().map(|d| d.join("layouts.ron"))
    }

    /// Loads the saved layouts, or the defaults.
    pub fn load() -> Self {
        Self::path()
            .and_then(|p| std::fs::read_to_string(p).ok())
            .and_then(|s| ron::from_str::<Workspaces>(&s).ok())
            .filter(|w| w.layouts.len() == Workspace::ALL.len())
            .unwrap_or_default()
    }

    /// Saves the layouts.
    pub fn save(&self) -> Result<(), String> {
        let p = Self::path().ok_or("no configuration folder")?;
        if let Some(d) = p.parent() {
            std::fs::create_dir_all(d).map_err(|e| e.to_string())?;
        }
        // RON, not JSON: egui_dock stores unset rectangles as infinities, which JSON cannot hold.
        let s = ron::to_string(self).map_err(|e| e.to_string())?;
        std::fs::write(p, s).map_err(|e| e.to_string())
    }

    /// Index of a workspace.
    pub fn index(w: Workspace) -> usize {
        Workspace::ALL.iter().position(|x| *x == w).unwrap_or(0)
    }

    /// Resets the layout of the current workspace.
    pub fn reset_current(&mut self) {
        let i = Self::index(self.current);
        self.layouts[i] = self.current.default_layout();
    }
}

/// Adapter between the dock area and the application.
struct Viewer<'a> {
    app: &'a mut App,
    added: Vec<(SurfaceIndex, NodeIndex, Pane)>,
}

impl TabViewer for Viewer<'_> {
    type Tab = Pane;

    fn title(&mut self, tab: &mut Pane) -> egui::WidgetText {
        tab.title().into()
    }

    fn id(&mut self, tab: &mut Pane) -> egui::Id {
        egui::Id::new(("pane", *tab as usize))
    }

    fn ui(&mut self, ui: &mut egui::Ui, tab: &mut Pane) {
        self.app.pane(ui, *tab);
    }

    fn scroll_bars(&self, tab: &Pane) -> [bool; 2] {
        match tab {
            Pane::View
            | Pane::Instruments
            | Pane::Dials
            | Pane::Curves
            | Pane::Bsfc
            | Pane::RealTime
            | Pane::PV
            | Pane::PTheta
            | Pane::Flows
            | Pane::Spectrum => [false, false],
            _ => [false, true],
        }
    }

    fn add_popup(&mut self, ui: &mut egui::Ui, surface: SurfaceIndex, node: NodeIndex) {
        ui.set_min_width(200.0);
        ui.label(egui::RichText::new("Ajouter un volet").strong());
        for p in Pane::ALL {
            if ui.button(p.title()).clicked() {
                self.added.push((surface, node, p));
                ui.close();
            }
        }
    }
}

impl App {
    /// Shows the dock area of the current workspace.
    pub(crate) fn dock(&mut self, ui: &mut egui::Ui) {
        let i = Workspaces::index(self.workspaces.current);
        let mut state = std::mem::replace(&mut self.workspaces.layouts[i], DockState::new(vec![]));
        let style = crate::theme::dock_style(ui.ctx());
        let mut viewer = Viewer {
            app: self,
            added: Vec::new(),
        };
        DockArea::new(&mut state)
            .style(style)
            .show_add_buttons(true)
            .show_leaf_collapse_buttons(false)
            .show_inside(ui, &mut viewer);
        let added = std::mem::take(&mut viewer.added);
        for (surface, node, pane) in added {
            state.set_focused_node_and_surface((surface, node));
            state.push_to_focused_leaf(pane);
        }
        self.workspaces.layouts[i] = state;
    }
}
