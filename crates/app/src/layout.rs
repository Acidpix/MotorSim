//! Workspaces (architecture §25.1): each top-bar tab shows a fixed arrangement of cards. A card holds
//! one pane, or several shown as tabs in its title row. The arrangement is a tree of rows and
//! columns; movable panes can come back on the same pane list.

use sim_core::t;
use std::path::PathBuf;

use eframe::egui::{self, Align2, Color32, Pos2, Rect, Sense, Stroke, UiBuilder, pos2, vec2};

use crate::App;
use crate::theme::{self, card, line, muted, text};

/// Arrangement of a workspace. Numbers are shares of the parent's length.
#[derive(Debug, Clone, Copy)]
pub enum Node {
    /// Children side by side.
    Row(&'static [(f32, Node)]),
    /// Children stacked.
    Col(&'static [(f32, Node)]),
    /// A card with one pane or tabs.
    Card(&'static [Pane]),
}

/// One pane.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Pane {
    /// Technical sheet of the engine (from the configuration).
    EngineSheet,
    /// Settings of the engine by category.
    ConfigMenu,
    /// Main engine view (cross-section, head, timing wheel, ducts).
    View,
    /// Large instrument values.
    Instruments,
    /// Analog dials.
    Dials,
    /// Load on the crankshaft: brake, bench, vehicle.
    Load,
    /// Ambient conditions.
    Conditions,
    /// Bench curves (power, torque, consumption) and key figures.
    BenchSummary,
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
    /// Swirl, tumble and turbulence over the cycle.
    ChargeMotion,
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
    /// Engine selected in the library.
    LibraryPreview,
    /// Blueprint sheet of the selected settings category.
    Blueprint,
    /// Lighting, exposure and display of the 3D view.
    Render3d,
    /// Camera shots and offline rendering.
    Cinema,
    /// Keyframes of the camera shot over time.
    Timeline,
    /// Head seen from above (valves, plugs, flame fronts).
    HeadTop,
    /// Valve timing diagram.
    Timing,
    /// Ducts with their pressure waves.
    DuctsWaves,
    /// Settings of the software: side menu and page.
    Preferences,
    /// Maps of the control unit.
    EcuMaps,
    /// Lambda and corrections over time.
    EcuHistory,
    /// State and switches of the control unit.
    EcuControl,
    /// Calibration, injectors and map files.
    EcuTools,
}

impl Pane {
    /// Every pane (checks).
    #[cfg(test)]
    pub const ALL: [Pane; 33] = [
        Pane::EngineSheet,
        Pane::ConfigMenu,
        Pane::View,
        Pane::Instruments,
        Pane::Dials,
        Pane::Load,
        Pane::Conditions,
        Pane::BenchSummary,
        Pane::RealTime,
        Pane::Cylinders,
        Pane::PV,
        Pane::PTheta,
        Pane::Flows,
        Pane::ChargeMotion,
        Pane::Bench,
        Pane::Convergence,
        Pane::Thermal,
        Pane::Mixer,
        Pane::Spectrum,
        Pane::Library,
        Pane::LibraryPreview,
        Pane::Blueprint,
        Pane::Render3d,
        Pane::Cinema,
        Pane::Timeline,
        Pane::HeadTop,
        Pane::Timing,
        Pane::DuctsWaves,
        Pane::Preferences,
        Pane::EcuMaps,
        Pane::EcuHistory,
        Pane::EcuControl,
        Pane::EcuTools,
    ];

    /// Line icon of the pane (Phosphor).
    pub fn icon(self) -> &'static str {
        use egui_phosphor::regular as ic;
        match self {
            Pane::EngineSheet => ic::ENGINE,
            Pane::ConfigMenu => ic::SLIDERS_HORIZONTAL,
            Pane::View => ic::CUBE,
            Pane::Instruments => ic::GAUGE,
            Pane::Dials => ic::SPEEDOMETER,
            Pane::Load => ic::CAR_PROFILE,
            Pane::Conditions => ic::THERMOMETER_SIMPLE,
            Pane::BenchSummary => ic::CHART_LINE,
            Pane::RealTime => ic::PULSE,
            Pane::Cylinders => ic::COLUMNS,
            Pane::PV => ic::CHART_SCATTER,
            Pane::PTheta => ic::CHART_LINE_UP,
            Pane::Flows => ic::WIND,
            Pane::ChargeMotion => ic::SPIRAL,
            Pane::Bench => ic::FLASK,
            Pane::Convergence => ic::CROSSHAIR,
            Pane::Thermal => ic::THERMOMETER_HOT,
            Pane::Mixer => ic::SLIDERS,
            Pane::Spectrum => ic::WAVEFORM,
            Pane::Library => ic::BOOKS,
            Pane::LibraryPreview => ic::ENGINE,
            Pane::Blueprint => ic::BLUEPRINT,
            Pane::Render3d => ic::APERTURE,
            Pane::Cinema => ic::FILM_SLATE,
            Pane::Timeline => ic::FILM_STRIP,
            Pane::HeadTop => ic::CIRCLES_FOUR,
            Pane::Timing => ic::CLOCK_CLOCKWISE,
            Pane::DuctsWaves => ic::PIPE,
            Pane::Preferences => ic::GEAR_SIX,
            Pane::EcuMaps => ic::TABLE,
            Pane::EcuHistory => ic::WAVEFORM,
            Pane::EcuControl => ic::CIRCUITRY,
            Pane::EcuTools => ic::MAGIC_WAND,
        }
    }

    /// Title shown in the tab.
    pub fn title(self) -> &'static str {
        match self {
            Pane::EngineSheet => t!("Engine"),
            Pane::ConfigMenu => t!("Configuration"),
            Pane::View => t!("Engine view"),
            Pane::Instruments => t!("Instruments"),
            Pane::Dials => t!("Dials"),
            Pane::Load => t!("Engine load"),
            Pane::Conditions => t!("Conditions"),
            Pane::BenchSummary => t!("Dyno"),
            Pane::RealTime => t!("Real-time data"),
            Pane::Cylinders => t!("Cylinders"),
            Pane::PV => t!("p–V diagram"),
            Pane::PTheta => t!("p–θ pressure"),
            Pane::Flows => t!("Valve flows"),
            Pane::ChargeMotion => t!("Swirl and tumble"),
            Pane::Bench => t!("Power dyno"),
            Pane::Convergence => t!("Convergence study"),
            Pane::Thermal => t!("Thermal state and balance"),
            Pane::Mixer => t!("Audio tracks"),
            Pane::Spectrum => t!("Spectrum"),
            Pane::Library => t!("Library"),
            Pane::LibraryPreview => t!("Preview"),
            Pane::Blueprint => t!("Technical sheet"),
            Pane::Render3d => t!("3D rendering"),
            Pane::Cinema => t!("Cinematics"),
            Pane::Timeline => t!("Timeline"),
            Pane::HeadTop => t!("Cylinder head (top)"),
            Pane::Timing => t!("Valve timing"),
            Pane::DuctsWaves => t!("Ducts and waves"),
            Pane::Preferences => t!("Settings"),
            Pane::EcuMaps => t!("Control unit maps"),
            Pane::EcuHistory => t!("Lambda sensor"),
            Pane::EcuControl => t!("Control unit"),
            Pane::EcuTools => t!("Calibration and files"),
        }
    }
}

/// Arrangement of the home workspace, chosen at its top. It changes what is shown only: the engine and its
/// settings are those of the application.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum HomePreset {
    /// Overview: the engine, its views and its settings.
    #[default]
    Visualisation,
    /// Driving the running engine and its load, with its gauges.
    Simulation,
}

impl HomePreset {
    pub const ALL: [HomePreset; 2] = [HomePreset::Visualisation, HomePreset::Simulation];

    /// What the preset shows.
    pub fn tooltip(self) -> &'static str {
        match self {
            HomePreset::Visualisation => t!("The engine, its views and its settings"),
            HomePreset::Simulation => t!("Drive the engine and its load, with its dials and temperatures"),
        }
    }

    /// Label of the selector.
    pub fn label(self) -> &'static str {
        match self {
            HomePreset::Visualisation => t!("Visualisation"),
            HomePreset::Simulation => t!("Simulation"),
        }
    }
}

/// A workspace of the top bar.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Workspace {
    /// Overview.
    Home,
    /// Engine configuration.
    Config,
    /// Control unit: maps and lambda loop.
    Ecu,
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
        Workspace::Ecu,
        Workspace::Analysis,
        Workspace::Sound,
        Workspace::Cinema,
        Workspace::Library,
        Workspace::Preferences,
    ];

    /// Label of the top bar.
    pub fn label(self) -> &'static str {
        match self {
            Workspace::Home => t!("Home"),
            Workspace::Config => t!("Configuration"),
            Workspace::Ecu => t!("Control unit"),
            Workspace::Analysis => t!("Analysis"),
            Workspace::Sound => t!("Sound"),
            Workspace::Library => t!("Library"),
            Workspace::Cinema => t!("Rendering"),
            Workspace::Preferences => t!("Settings"),
        }
    }

    /// Line icon of the top bar (Phosphor).
    pub fn icon(self) -> &'static str {
        use egui_phosphor::regular as ic;
        match self {
            Workspace::Home => ic::HOUSE,
            Workspace::Config => ic::WRENCH,
            Workspace::Ecu => ic::CIRCUITRY,
            Workspace::Analysis => ic::CHART_LINE_UP,
            Workspace::Sound => ic::SPEAKER_HIGH,
            Workspace::Library => ic::BOOKS,
            Workspace::Cinema => ic::FILM_STRIP,
            Workspace::Preferences => ic::GEAR_SIX,
        }
    }

    /// Arrangement of the cards. `home` is the preset of the home workspace; the others have one only.
    pub fn layout(self, home: HomePreset) -> Node {
        use Node::{Card, Col, Row};
        match self {
            // The history is long: it runs under the view and the load.
            Workspace::Home if home == HomePreset::Simulation => Row(&[
                (0.72, Col(&[(0.68, Row(&[(0.74, Card(&[Pane::View])), (0.26, Card(&[Pane::Load]))])), (0.32, Card(&[Pane::RealTime]))])),
                (0.28, Col(&[(0.26, Card(&[Pane::Dials])), (0.46, Card(&[Pane::Thermal])), (0.28, Card(&[Pane::Cylinders]))])),
            ]),
            // Square views (head, timing) stacked beside the engine view; long views (ducts, bench,
            // history) across the bottom.
            Workspace::Home => Col(&[
                (
                    0.71,
                    Row(&[
                        (0.175, Col(&[(0.44, Card(&[Pane::EngineSheet, Pane::Conditions])), (0.56, Card(&[Pane::Instruments]))])),
                        (0.415, Card(&[Pane::View])),
                        (0.18, Col(&[(0.5, Card(&[Pane::HeadTop])), (0.5, Card(&[Pane::Timing]))])),
                        (0.23, Card(&[Pane::ConfigMenu])),
                    ]),
                ),
                (0.29, Row(&[(0.55, Card(&[Pane::DuctsWaves])), (0.45, Card(&[Pane::RealTime]))])),
            ]),
            // The engine stays in sight beside the sheet: the effect of each change shows at once.
            Workspace::Config => Row(&[
                (0.23, Card(&[Pane::ConfigMenu])),
                (0.47, Card(&[Pane::Blueprint])),
                (0.3, Col(&[(0.6, Card(&[Pane::View])), (0.4, Card(&[Pane::EngineSheet]))])),
            ]),
            Workspace::Ecu => Row(&[
                (0.72, Col(&[(0.66, Card(&[Pane::EcuMaps])), (0.34, Card(&[Pane::EcuHistory]))])),
                (0.28, Col(&[(0.62, Card(&[Pane::EcuControl])), (0.38, Card(&[Pane::EcuTools, Pane::Load]))])),
            ]),
            Workspace::Analysis => Col(&[
                (0.5, Row(&[(0.5, Card(&[Pane::PV])), (0.5, Card(&[Pane::PTheta, Pane::Flows, Pane::ChargeMotion]))])),
                (0.5, Row(&[(0.55, Card(&[Pane::Bench, Pane::Convergence])), (0.45, Card(&[Pane::BenchSummary]))])),
            ]),
            Workspace::Sound => Row(&[(0.32, Card(&[Pane::Mixer])), (0.68, Card(&[Pane::Spectrum]))]),
            Workspace::Cinema => Row(&[
                (0.66, Col(&[(0.78, Card(&[Pane::View])), (0.22, Card(&[Pane::Timeline, Pane::Instruments]))])),
                (0.34, Col(&[(0.55, Card(&[Pane::Cinema])), (0.45, Card(&[Pane::Render3d]))])),
            ]),
            Workspace::Library => Row(&[(0.7, Card(&[Pane::Library])), (0.3, Card(&[Pane::LibraryPreview]))]),
            Workspace::Preferences => Card(&[Pane::Preferences]),
        }
    }
}

/// Folder of the user settings (`%APPDATA%\PistonForge` on Windows, `~/Library/Application Support/PistonForge`
/// on macOS, `~/.config/pistonforge` elsewhere).
pub fn config_dir() -> Option<PathBuf> {
    if cfg!(target_os = "macos") {
        return std::env::var_os("HOME").map(|h| PathBuf::from(h).join("Library/Application Support/PistonForge"));
    }
    let base = std::env::var_os("APPDATA")
        .map(PathBuf::from)
        .or_else(|| std::env::var_os("HOME").map(|h| PathBuf::from(h).join(".config")))?;
    Some(base.join(if cfg!(windows) { "PistonForge" } else { "pistonforge" }))
}

/// Takes over the settings folder of the former name of the application, once.
pub fn adopt_former_config() {
    let Some(new) = config_dir().filter(|d| !d.exists()) else { return };
    let former = new.with_file_name(if cfg!(any(windows, target_os = "macos")) { "MotorSim" } else { "motorsim" });
    if former.is_dir()
        && let Err(e) = std::fs::rename(&former, &new)
    {
        eprintln!("{}: {e}", former.display());
    }
}

/// Rule between two cards: they touch, as the cells of the web site.
const GAP: f32 = 1.0;
/// Space around detached cards, and radius of their corners.
const DETACHED_GAP: f32 = 8.0;
const DETACHED_RADIUS: f32 = 12.0;
/// Height of a card's title row.
const TITLE_H: f32 = 34.0;

/// How a pane uses the body of its card.
enum Body {
    /// Fills the card; below this size the card scrolls instead of squeezing the drawing.
    Fill(egui::Vec2),
    /// Content of its own height, scrolled when it does not fit.
    Scroll,
}

fn body(p: Pane) -> Body {
    match p {
        Pane::View => Body::Fill(vec2(300.0, 200.0)),
        Pane::Timeline => Body::Fill(vec2(420.0, 104.0)),
        Pane::Blueprint => Body::Fill(vec2(420.0, 300.0)),
        Pane::Library => Body::Fill(vec2(330.0, 220.0)),
        Pane::HeadTop => Body::Fill(vec2(130.0, 130.0)),
        Pane::Timing => Body::Fill(vec2(130.0, 100.0)),
        Pane::DuctsWaves => Body::Fill(vec2(320.0, 120.0)),
        Pane::BenchSummary | Pane::RealTime => Body::Fill(vec2(240.0, 110.0)),
        Pane::Dials | Pane::PV | Pane::PTheta | Pane::Flows | Pane::ChargeMotion => Body::Fill(vec2(220.0, 180.0)),
        Pane::Spectrum => Body::Fill(vec2(300.0, 270.0)),
        Pane::EcuMaps => Body::Fill(vec2(420.0, 260.0)),
        Pane::EcuHistory => Body::Fill(vec2(260.0, 170.0)),
        Pane::ConfigMenu => Body::Fill(vec2(190.0, 160.0)),
        Pane::Preferences => Body::Fill(vec2(220.0, 160.0)),
        _ => Body::Scroll,
    }
}

impl App {
    /// Shows the cards of the current workspace.
    pub(crate) fn cards(&mut self, ui: &mut egui::Ui) {
        if self.workspace == Workspace::Home {
            self.home_selector(ui);
        }
        let rect = ui.available_rect_before_wrap();
        ui.allocate_rect(rect, Sense::hover());
        // Shows between the cards.
        // Detached cards stand on the page, away from its edges.
        let detached = self.prefs.detached_cards;
        ui.painter().rect_filled(rect, 0.0, if detached { theme::bg() } else { line() });
        let rect = if detached { rect.shrink(DETACHED_GAP) } else { rect };
        // Each preset of the home workspace keeps its own open tabs.
        let home = (self.workspace == Workspace::Home).then_some(self.prefs.home);
        let id = egui::Id::unique(("cards", self.workspace.label(), home.map(HomePreset::label)));
        self.node(ui, rect, self.workspace.layout(self.prefs.home), id);
    }

    /// The two presets of the home workspace, side by side above its cards.
    fn home_selector(&mut self, ui: &mut egui::Ui) {
        ui.add_space(7.0);
        ui.horizontal(|ui| {
            ui.spacing_mut().item_spacing.x = 6.0;
            ui.add_space(theme::MARGIN);
            for preset in HomePreset::ALL {
                if crate::ui_kit::text_button(ui, preset.label(), preset.tooltip(), self.prefs.home == preset).clicked() {
                    self.show_home(preset);
                }
            }
        });
        ui.add_space(1.0);
        let (r, _) = ui.allocate_exact_size(vec2(ui.available_width(), 1.0), Sense::hover());
        ui.painter().rect_filled(r, 0.0, line());
    }

    /// Shows a preset of the home workspace and remembers it.
    pub(crate) fn show_home(&mut self, preset: HomePreset) {
        if self.prefs.home != preset {
            self.prefs.home = preset;
            let _ = self.prefs.save();
        }
    }

    fn node(&mut self, ui: &mut egui::Ui, rect: Rect, node: Node, id: egui::Id) {
        let (children, row) = match node {
            Node::Card(panes) => return self.card(ui, rect, panes, id),
            Node::Row(c) => (c, true),
            Node::Col(c) => (c, false),
        };
        let total: f32 = children.iter().map(|c| c.0).sum();
        let gap = if self.prefs.detached_cards { DETACHED_GAP } else { GAP };
        let len = if row { rect.width() } else { rect.height() } - gap * (children.len() as f32 - 1.0);
        let mut at = if row { rect.min.x } else { rect.min.y };
        for (i, (share, child)) in children.iter().enumerate() {
            let l = (len * share / total).max(1.0);
            // Whole pixels: crisp borders, no drift between neighbours.
            let (a, b) = (at.round(), (at + l).round());
            let r = if row { Rect::from_min_max(pos2(a, rect.min.y), pos2(b, rect.max.y)) } else { Rect::from_min_max(pos2(rect.min.x, a), pos2(rect.max.x, b)) };
            self.node(ui, r, *child, id.with(i));
            at += l + gap;
        }
    }

    fn card(&mut self, ui: &mut egui::Ui, rect: Rect, panes: &'static [Pane], id: egui::Id) {
        if self.prefs.detached_cards {
            ui.painter().rect(rect, DETACHED_RADIUS, card(), Stroke::new(1.0_f32, line()), egui::StrokeKind::Inside);
        } else {
            ui.painter().rect_filled(rect, 0.0, card());
        }
        let mut sel = ui.data(|d| d.get_temp::<usize>(id)).unwrap_or(self.shot_tab).min(panes.len() - 1);
        // Title row: one title, or tabs.
        let title = Rect::from_min_size(rect.min, vec2(rect.width(), TITLE_H));
        let p = ui.painter_at(title);
        let mut x = title.min.x + theme::MARGIN;
        let name = |pane: &Pane, c| p.layout_job(theme::kicker(pane.title(), 11.0, c));
        // In a narrow card only the open tab keeps its name, so that every tab stays within reach.
        let full: f32 = panes.iter().map(|q| 18.0 + name(q, muted()).size().x).sum();
        let compact = panes.len() > 1 && full > title.width() - 12.0;
        for (i, pane) in panes.iter().enumerate() {
            let active = i == sel;
            // A light title marks the open tab; a card with a single pane has a grey one.
            let gt = name(pane, if active && panes.len() > 1 { text() } else { muted() });
            let named = active || !compact;
            let w = if named { gt.size().x } else { 16.0 };
            let r = Rect::from_min_size(pos2(x, title.min.y), vec2(w, TITLE_H));
            if panes.len() > 1 {
                let resp = ui.interact(r.expand2(vec2(6.0, 0.0)), id.with(("tab", i)), Sense::click()).on_hover_cursor(egui::CursorIcon::PointingHand);
                let resp = if named { resp } else { resp.on_hover_text(pane.title()) };
                if resp.clicked() {
                    sel = i;
                    ui.data_mut(|d| d.insert_temp(id, sel));
                }
                if active {
                    p.rect_filled(Rect::from_min_max(pos2(r.min.x, r.max.y - 1.0), r.max), 0.0, text());
                }
            }
            // The word is enough; a tab without room for it shows its icon.
            if named {
                p.galley(pos2(x, r.center().y - gt.size().y / 2.0), gt, Color32::PLACEHOLDER);
            } else {
                p.text(pos2(x + 8.0, r.center().y), Align2::CENTER_CENTER, pane.icon(), theme::font(14.0), muted());
            }
            x += w + 18.0;
        }
        ui.painter().line_segment([pos2(rect.min.x, title.max.y), pos2(rect.max.x, title.max.y)], Stroke::new(1.0_f32, line()));
        // Body, inside the rounded corners.
        let inner = Rect::from_min_max(pos2(rect.min.x + theme::MARGIN, title.max.y + 8.0), rect.max - vec2(theme::MARGIN, 9.0));
        if inner.width() < 8.0 || inner.height() < 8.0 {
            return;
        }
        let pane = panes[sel];
        let mut child = ui.new_child(UiBuilder::new().id_salt(id.with(pane as usize)).max_rect(inner).layout(egui::Layout::top_down(egui::Align::Min)));
        child.set_clip_rect(inner.expand(2.0).intersect(ui.clip_rect()));
        match body(pane) {
            Body::Fill(min) if inner.width() >= min.x && inner.height() >= min.y => self.pane(&mut child, pane),
            Body::Fill(min) => {
                egui::ScrollArea::both().auto_shrink([false, false]).show(&mut child, |ui| {
                    let size = vec2(inner.width().max(min.x), inner.height().max(min.y));
                    let (r, _) = ui.allocate_exact_size(size, Sense::hover());
                    ui.scope_builder(UiBuilder::new().max_rect(r), |ui| self.pane(ui, pane));
                });
            }
            Body::Scroll => {
                egui::ScrollArea::vertical().auto_shrink([false, false]).show(&mut child, |ui| self.pane(ui, pane));
            }
        }
    }
}

/// Covers the four square corners of an opaque drawing with the card colour, rounding them.
pub fn round_corners(p: &egui::Painter, r: Rect, radius: f32) {
    let n = 6;
    for (c, sx, sy) in [(r.min, 1.0, 1.0), (r.right_top(), -1.0, 1.0), (r.max, -1.0, -1.0), (r.left_bottom(), 1.0, -1.0)] {
        let centre = c + vec2(sx * radius, sy * radius);
        let arc: Vec<Pos2> = (0..=n)
            .map(|i| i as f32 / n as f32 * std::f32::consts::FRAC_PI_2)
            .map(|a| centre - vec2(sx * radius * a.cos(), sy * radius * a.sin()))
            .collect();
        for w in arc.windows(2) {
            p.add(egui::Shape::convex_polygon(vec![c, w[0], w[1]], card(), Stroke::NONE));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn check(n: Node, found: &mut Vec<Pane>) {
        match n {
            Node::Row(c) | Node::Col(c) => {
                assert!((c.iter().map(|x| x.0).sum::<f32>() - 1.0).abs() < 1e-3, "shares must add up to 1");
                c.iter().for_each(|x| check(x.1, found));
            }
            Node::Card(p) => found.extend(p),
        }
    }

    #[test]
    fn every_pane_is_reachable() {
        let mut found = Vec::new();
        for w in Workspace::ALL {
            for home in HomePreset::ALL {
                check(w.layout(home), &mut found);
            }
        }
        for p in Pane::ALL {
            assert!(found.contains(&p), "{p:?} is in no workspace");
        }
    }

    #[test]
    fn home_presets_hold_their_panes() {
        let panes = |home| {
            let mut found = Vec::new();
            check(Workspace::Home.layout(home), &mut found);
            found
        };
        // Everything the former Simulation tab showed.
        let drive = panes(HomePreset::Simulation);
        for p in [Pane::View, Pane::Load, Pane::RealTime, Pane::Dials, Pane::Thermal, Pane::Cylinders] {
            assert!(drive.contains(&p), "{p:?} is missing from the Simulation preset");
        }
        let watch = panes(HomePreset::Visualisation);
        assert!(!watch.contains(&Pane::Load) && !watch.contains(&Pane::BenchSummary));
    }
}
