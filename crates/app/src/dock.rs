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
    /// Blueprint sheet of the selected settings category.
    Blueprint,
    /// Lighting, exposure and display of the 3D view.
    Render3d,
    /// Camera shots and offline rendering.
    Cinema,
    /// Head seen from above (valves, plugs, flame fronts).
    HeadTop,
    /// Valve timing diagram.
    Timing,
    /// Ducts with their pressure waves.
    DuctsWaves,
    /// Simulation settings (software side: rates, cells, precision).
    SimSettings,
    /// General preferences of the application.
    Preferences,
}

impl Pane {
    /// Every pane, for the "add a pane" menu.
    pub const ALL: [Pane; 30] = [
        Pane::EngineSheet,
        Pane::ConfigMenu,
        Pane::Settings,
        Pane::View,
        Pane::Instruments,
        Pane::Dials,
        Pane::Conditions,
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
        Pane::Blueprint,
        Pane::Render3d,
        Pane::Cinema,
        Pane::HeadTop,
        Pane::Timing,
        Pane::DuctsWaves,
        Pane::SimSettings,
        Pane::Preferences,
    ];

    /// Line icon of the pane (Phosphor).
    pub fn icon(self) -> &'static str {
        use egui_phosphor::regular as ic;
        match self {
            Pane::EngineSheet => ic::ENGINE,
            Pane::ConfigMenu => ic::SLIDERS_HORIZONTAL,
            Pane::Settings => ic::GEAR_SIX,
            Pane::View => ic::CUBE,
            Pane::Instruments => ic::GAUGE,
            Pane::Dials => ic::SPEEDOMETER,
            Pane::Conditions => ic::THERMOMETER_SIMPLE,
            Pane::Performance => ic::LIGHTNING,
            Pane::Curves => ic::CHART_LINE,
            Pane::Bsfc => ic::GAS_PUMP,
            Pane::RealTime => ic::PULSE,
            Pane::Cylinders => ic::COLUMNS,
            Pane::PV => ic::CHART_SCATTER,
            Pane::PTheta => ic::CHART_LINE_UP,
            Pane::Flows => ic::WIND,
            Pane::Bench => ic::FLASK,
            Pane::Convergence => ic::CROSSHAIR,
            Pane::Thermal => ic::THERMOMETER_HOT,
            Pane::Mixer => ic::SLIDERS,
            Pane::Spectrum => ic::WAVEFORM,
            Pane::Library => ic::BOOKS,
            Pane::Controls => ic::GAME_CONTROLLER,
            Pane::Blueprint => ic::BLUEPRINT,
            Pane::Render3d => ic::APERTURE,
            Pane::Cinema => ic::FILM_SLATE,
            Pane::HeadTop => ic::CIRCLES_FOUR,
            Pane::Timing => ic::CLOCK_CLOCKWISE,
            Pane::DuctsWaves => ic::PIPE,
            Pane::SimSettings => ic::CPU,
            Pane::Preferences => ic::GEAR_SIX,
        }
    }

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
            Pane::Blueprint => "Planche technique",
            Pane::Render3d => "Rendu 3D",
            Pane::Cinema => "Cinématique",
            Pane::HeadTop => "Culasse (dessus)",
            Pane::Timing => "Distribution",
            Pane::DuctsWaves => "Conduits et ondes",
            Pane::SimSettings => "Simulation",
            Pane::Preferences => "Général",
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
    /// 3D view, camera shots and films.
    Cinema,
    /// Settings of the software itself (simulation, graphics, controls).
    Preferences,
}

impl Workspace {
    /// In top-bar order.
    pub const ALL: [Workspace; 8] = [
        Workspace::Home,
        Workspace::Config,
        Workspace::Simulation,
        Workspace::Analysis,
        Workspace::Sound,
        Workspace::Cinema,
        Workspace::Library,
        Workspace::Preferences,
    ];

    /// Label of the top bar.
    pub fn label(self) -> &'static str {
        match self {
            Workspace::Home => "Accueil",
            Workspace::Config => "Configuration",
            Workspace::Simulation => "Simulation",
            Workspace::Analysis => "Analyse",
            Workspace::Sound => "Son",
            Workspace::Library => "Bibliothèque",
            Workspace::Cinema => "Cinéma",
            Workspace::Preferences => "Paramètres",
        }
    }

    /// Line icon of the top bar (Phosphor).
    pub fn icon(self) -> &'static str {
        use egui_phosphor::regular as ic;
        match self {
            Workspace::Home => ic::HOUSE,
            Workspace::Config => ic::WRENCH,
            Workspace::Simulation => ic::CLOCK,
            Workspace::Analysis => ic::CHART_LINE_UP,
            Workspace::Sound => ic::SPEAKER_HIGH,
            Workspace::Library => ic::BOOKS,
            Workspace::Cinema => ic::FILM_STRIP,
            Workspace::Preferences => ic::GEAR_SIX,
        }
    }

    /// Default layout.
    pub fn default_layout(self) -> DockState<Pane> {
        match self {
            Workspace::Home => {
                // Engine view in the middle with the head, timing and duct views under it; engine
                // sheet and instruments on the left; vertical configuration on the right; the
                // bench and real-time curves side by side across the bottom.
                let mut s = DockState::new(vec![Pane::View]);
                let t = s.main_surface_mut();
                let [upper, bottom] = t.split_below(NodeIndex::root(), 0.76, vec![Pane::Curves]);
                let [_, b2] = t.split_right(bottom, 0.25, vec![Pane::Performance]);
                let [_, b3] = t.split_right(b2, 0.333, vec![Pane::RealTime]);
                t.split_right(b3, 0.5, vec![Pane::Bsfc]);
                let [mid, _] = t.split_right(upper, 0.76, vec![Pane::ConfigMenu]);
                let [center, left] = t.split_left(mid, 0.2, vec![Pane::EngineSheet, Pane::Conditions]);
                t.split_below(left, 0.42, vec![Pane::Instruments]);
                let [_, small] = t.split_below(center, 0.64, vec![Pane::HeadTop]);
                let [_, s2] = t.split_right(small, 0.28, vec![Pane::Timing]);
                t.split_right(s2, 0.4, vec![Pane::DuctsWaves]);
                s
            }
            Workspace::Config => {
                // Large blueprint of the selected category above the full settings table.
                let mut s = DockState::new(vec![Pane::Blueprint]);
                s.main_surface_mut().split_below(NodeIndex::root(), 0.68, vec![Pane::Settings]);
                s
            }
            Workspace::Simulation => {
                let mut s = DockState::new(vec![Pane::View]);
                let t = s.main_surface_mut();
                let [top, bottom] = t.split_below(NodeIndex::root(), 0.66, vec![Pane::Cylinders]);
                t.split_right(bottom, 0.5, vec![Pane::RealTime]);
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
                s.main_surface_mut().split_left(NodeIndex::root(), 0.32, vec![Pane::Mixer]);
                s
            }
            Workspace::Cinema => {
                // Large 3D view, shot editor and lighting on the right, driving below.
                let mut s = DockState::new(vec![Pane::View]);
                let t = s.main_surface_mut();
                let [left, right] = t.split_right(NodeIndex::root(), 0.70, vec![Pane::Cinema]);
                t.split_below(right, 0.58, vec![Pane::Render3d]);
                t.split_below(left, 0.80, vec![Pane::Instruments]);
                s
            }
            Workspace::Library => {
                let mut s = DockState::new(vec![Pane::Library]);
                s.main_surface_mut()
                    .split_right(NodeIndex::root(), 0.62, vec![Pane::EngineSheet]);
                s
            }
            Workspace::Preferences => {
                // Simulation settings, graphics engine, general preferences and controls.
                let mut s = DockState::new(vec![Pane::SimSettings]);
                let t = s.main_surface_mut();
                let [_, right] = t.split_right(NodeIndex::root(), 0.32, vec![Pane::Render3d]);
                t.split_right(right, 0.62, vec![Pane::Preferences, Pane::Controls]);
                s
            }
        }
    }
}

/// Version of the default layouts: saved layouts of another version are replaced by the defaults.
const LAYOUT_VERSION: u32 = 8;

/// All workspaces with their layouts.
#[derive(Serialize, Deserialize)]
pub struct Workspaces {
    /// [`LAYOUT_VERSION`] when saved.
    #[serde(default)]
    pub version: u32,
    /// Current workspace.
    pub current: Workspace,
    /// Layout of each workspace, in [`Workspace::ALL`] order.
    pub layouts: Vec<DockState<Pane>>,
}

impl Default for Workspaces {
    fn default() -> Self {
        Workspaces {
            version: LAYOUT_VERSION,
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
            .filter(|w| w.version == LAYOUT_VERSION && w.layouts.len() == Workspace::ALL.len())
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
        // Accent icon, then the title in the tab colour (placeholder colour = the dock's text colour).
        let mut job = egui::text::LayoutJob::default();
        job.append(
            tab.icon(),
            0.0,
            egui::TextFormat { font_id: egui::FontId::proportional(15.0), color: crate::theme::ACCENT, valign: egui::Align::Center, ..Default::default() },
        );
        job.append(
            tab.title(),
            8.0,
            egui::TextFormat { font_id: crate::theme::strong(13.5), color: egui::Color32::PLACEHOLDER, valign: egui::Align::Center, ..Default::default() },
        );
        job.into()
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
            | Pane::Blueprint
            | Pane::Dials
            | Pane::Curves
            | Pane::Bsfc
            | Pane::RealTime
            | Pane::PV
            | Pane::PTheta
            | Pane::Flows
            | Pane::HeadTop
            | Pane::Timing
            | Pane::DuctsWaves
            | Pane::Spectrum => [false, false],
            _ => [false, true],
        }
    }

    fn add_popup(&mut self, ui: &mut egui::Ui, surface: SurfaceIndex, node: NodeIndex) {
        ui.set_min_width(200.0);
        ui.label(egui::RichText::new("Ajouter un volet").strong());
        for p in Pane::ALL {
            if ui.button(format!("{}  {}", p.icon(), p.title())).clicked() {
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
        state.translations = french();
        let style = crate::theme::dock_style(ui.ctx());
        let mut viewer = Viewer {
            app: self,
            added: Vec::new(),
        };
        DockArea::new(&mut state)
            .style(style)
            .show_add_buttons(true)
            .show_close_buttons(false)
            .tab_context_menus(true)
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

/// French texts of the dock area (tab context menu: right click on a tab).
fn french() -> egui_dock::Translations {
    let mut t = egui_dock::Translations::english();
    t.tab_context_menu.close_button = "Fermer ce volet".into();
    t.tab_context_menu.eject_button = "Détacher dans une fenêtre".into();
    t.leaf.close_button_disabled_tooltip = "Ce volet ne peut pas être fermé".into();
    t.leaf.close_all_button = "Fermer tous les volets".into();
    t.leaf.minimize_button = "Réduire".into();
    t
}
