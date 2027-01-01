//! Preset library (architecture §33.9): every engine of the presets folder with its isometric
//! drawing, as large or small tiles, a list or a table. A click selects and shows the engine beside the
//! list; a double click, or the button of the preview, loads it.

use std::cmp::Ordering;
use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::sync::mpsc::{Receiver, TryRecvError, channel};

use eframe::egui::{self, Align2, Color32, FontId, Key, Painter, Pos2, Rect, RichText, Sense, Stroke, StrokeKind, pos2, vec2};
use egui_phosphor::regular as ic;
use sim_core::engine::create::{self, Cycle, NewEngine};
use sim_core::engine::Arrangement;
use sim_core::engine::config::{CombustionKind, EngineConfig};
use sim_core::fuel::FuelSystemKind;
use sim_core::{t, tf};

use crate::App;
use crate::blueprint;
use crate::iso;
use crate::live::Live;
use crate::theme::{BUTTON_RADIUS, accent, accent2, bad, bg, card, good, line, mix, muted, raised, soft, strong, text, warn};
use crate::ui_kit::{icon_button, text_button};

const RPM: f64 = 60.0 / std::f64::consts::TAU;

/// Room left for the scroll bar on the right.
const SCROLL_BAR: f32 = 8.0;

/// How the engines are shown.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum View {
    /// Drawing, names and tags.
    #[default]
    Tiles,
    /// Small drawing and short name.
    SmallTiles,
    /// One row per engine.
    List,
    /// Figures side by side.
    Table,
}

impl View {
    pub const ALL: [View; 4] = [View::Tiles, View::SmallTiles, View::List, View::Table];

    fn icon(self) -> &'static str {
        match self {
            View::Tiles => ic::SQUARES_FOUR,
            View::SmallTiles => ic::GRID_NINE,
            View::List => ic::LIST,
            View::Table => ic::TABLE,
        }
    }

    fn label(self) -> &'static str {
        match self {
            View::Tiles => t!("Large tiles"),
            View::SmallTiles => t!("Small tiles"),
            View::List => t!("List"),
            View::Table => t!("Comparison table"),
        }
    }
}

/// Order of the engines; also the columns of the table.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Sort {
    /// Single cylinder, in line, V, flat; then by number of cylinders.
    #[default]
    Layout,
    /// Full name.
    Name,
    /// Total displacement.
    Displacement,
    Bore,
    Stroke,
    Compression,
    /// Total number of valves.
    Valves,
    /// Highest speed.
    Speed,
}

impl Sort {
    const COLUMNS: [Sort; 8] = [Sort::Layout, Sort::Name, Sort::Displacement, Sort::Bore, Sort::Stroke, Sort::Compression, Sort::Valves, Sort::Speed];

    fn label(self) -> &'static str {
        match self {
            Sort::Layout => t!("Layout"),
            Sort::Name => t!("Name"),
            Sort::Displacement => t!("Displacement"),
            Sort::Bore => t!("Bore"),
            Sort::Stroke => t!("Stroke"),
            Sort::Compression => t!("Compression (ratio, short)"),
            Sort::Valves => t!("Valves"),
            Sort::Speed => t!("Max speed"),
        }
    }

    /// Share of the table width.
    fn share(self) -> f32 {
        match self {
            Sort::Layout => 1.75,
            Sort::Name => 2.6,
            _ => 1.0,
        }
    }

    fn compare(self, a: &EngineConfig, b: &EngineConfig) -> Ordering {
        let by = |f: fn(&EngineConfig) -> f64| f(a).total_cmp(&f(b));
        match self {
            Sort::Layout => rank(a).total_cmp(&rank(b)),
            Sort::Name => a.name.to_lowercase().cmp(&b.name.to_lowercase()),
            Sort::Displacement => by(displacement),
            Sort::Bore => by(|c| c.kin.bore.si()),
            Sort::Stroke => by(|c| c.kin.stroke.si()),
            Sort::Compression => by(|c| c.kin.compression_ratio),
            Sort::Valves => by(|c| valves(c) as f64),
            Sort::Speed => by(|c| c.rev_limit),
        }
    }

    /// Value shown in the table.
    fn value(self, c: &EngineConfig) -> String {
        match self {
            Sort::Layout => title(c),
            Sort::Name => display_name(&c.name),
            Sort::Displacement => size(c),
            Sort::Bore => format!("{:.1} mm", c.kin.bore.si() * 1e3),
            Sort::Stroke => format!("{:.1} mm", c.kin.stroke.si() * 1e3),
            Sort::Compression => format!("{:.1} : 1", c.kin.compression_ratio),
            Sort::Valves if c.two_stroke.is_some() => t!("ports").into(),
            Sort::Valves => valves(c).to_string(),
            Sort::Speed => max_speed(c),
        }
    }
}

/// What engines can be filtered by. Every engine has one value of each.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Facet {
    Layout,
    Cylinders,
    Size,
    Cycle,
    Ignition,
    Aspiration,
    Fuelling,
    Cooling,
}

impl Facet {
    const ALL: [Facet; 8] = [Facet::Layout, Facet::Cylinders, Facet::Size, Facet::Cycle, Facet::Ignition, Facet::Aspiration, Facet::Fuelling, Facet::Cooling];

    fn label(self) -> &'static str {
        match self {
            Facet::Layout => t!("Layout"),
            Facet::Cylinders => t!("Cylinders"),
            Facet::Size => t!("Displacement"),
            Facet::Cycle => t!("Cycle"),
            Facet::Ignition => t!("Ignition"),
            Facet::Aspiration => t!("Aspiration"),
            Facet::Fuelling => t!("Fuel system"),
            Facet::Cooling => t!("Cooling"),
        }
    }

    /// Names of its values, in the order of [`Facet::value`].
    fn values(self) -> Vec<&'static str> {
        match self {
            Facet::Layout => vec![t!("Single"), t!("Inline"), t!("V"), t!("Flat")],
            Facet::Cylinders => vec!["1", "2", "3", "4", "5 – 6", "7 – 8", t!("9 and more")],
            Facet::Size => vec![t!("below 250 cm³"), "250 – 750 cm³", "750 – 1500 cm³", "1500 – 3000 cm³", t!("above 3000 cm³")],
            Facet::Cycle => vec![t!("2-stroke"), t!("4-stroke")],
            Facet::Ignition => vec![t!("Spark"), t!("Diesel"), t!("No combustion")],
            Facet::Aspiration => vec![t!("Natural"), "Turbo"],
            Facet::Fuelling => vec![t!("Premixed charge"), t!("Carburettor"), t!("Port injection"), t!("Direct injection")],
            Facet::Cooling => vec![t!("Air"), t!("Water")],
        }
    }

    /// Value of an engine: place in [`Facet::values`].
    fn value(self, c: &EngineConfig) -> usize {
        let n = c.cylinders.len();
        match self {
            Facet::Layout if n == 1 => 0,
            Facet::Layout => match c.arrangement {
                Arrangement::Inline => 1,
                Arrangement::V { .. } => 2,
                Arrangement::Flat => 3,
            },
            Facet::Cylinders => match n {
                0..=4 => n.max(1) - 1,
                5..=6 => 4,
                7..=8 => 5,
                _ => 6,
            },
            Facet::Size => [250.0, 750.0, 1500.0, 3000.0].iter().filter(|&&v| displacement(c) * 1e6 >= v).count(),
            Facet::Cycle => usize::from(c.two_stroke.is_none()),
            Facet::Ignition => match c.combustion {
                CombustionKind::Diesel => 1,
                CombustionKind::Motoring => 2,
                _ => 0,
            },
            Facet::Aspiration => usize::from(turbo(c)),
            Facet::Fuelling => match c.fuel_system.kind {
                FuelSystemKind::Premixed => 0,
                FuelSystemKind::Carburettor(_) => 1,
                FuelSystemKind::PortInjection => 2,
                FuelSystemKind::DirectInjection => 3,
            },
            Facet::Cooling => usize::from(!air_cooled(c)),
        }
    }
}

/// Chosen values: any of those of one facet, and all the facets together.
#[derive(Debug, Default, Clone, PartialEq, Eq)]
struct Filter {
    /// Bits of the values kept, per facet of [`Facet::ALL`]; none: all of them.
    kept: [u32; Facet::ALL.len()],
    favourites: bool,
}

impl Filter {
    fn is_on(&self, f: Facet, value: usize) -> bool {
        self.kept[f as usize] >> value & 1 == 1
    }

    fn toggle(&mut self, f: Facet, value: usize) {
        self.kept[f as usize] ^= 1 << value;
    }

    /// Number of values ticked, the favourites included.
    fn count(&self) -> u32 {
        self.kept.iter().map(|k| k.count_ones()).sum::<u32>() + u32::from(self.favourites)
    }

    /// Whether an engine passes, `but` one facet.
    fn passes(&self, c: &EngineConfig, but: Option<Facet>) -> bool {
        Facet::ALL.iter().all(|&f| but == Some(f) || self.kept[f as usize] == 0 || self.is_on(f, f.value(c)))
    }
}

/// Width of the column of filters.
const COLUMN: f32 = 190.0;

/// Narrower than this, the page keeps its width for the engines: the filters open on demand.
const NARROW: f32 = 560.0;

/// Display choices kept between sessions.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct LibraryPrefs {
    pub view: View,
    pub sort: Sort,
    pub descending: bool,
    /// The column of filters is closed, on a wide page.
    pub filters_closed: bool,
}

/// One file of the presets folder.
pub struct Entry {
    /// Path as written in the favourites.
    pub path: String,
    /// The same file, in the form used to compare paths.
    id: PathBuf,
    /// Saved by the user, or opened from elsewhere; otherwise shipped with the program.
    mine: bool,
    /// The engine, or why it cannot be read.
    pub cfg: Result<EngineConfig, String>,
}

/// A finished drawing and its file.
type Drawn = (PathBuf, Option<iso::Drawing>);

/// Textures of the drawings: one per size of [`iso::SIZES`], none if the drawing failed.
type Drawings = HashMap<PathBuf, Option<Vec<egui::TextureHandle>>>;

/// Pages of the library.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
enum Tab {
    /// Engines saved by the user, or opened from another folder.
    #[default]
    Mine,
    /// Engines shipped with the program.
    Shipped,
}

/// Question asked over the interface.
enum Dialog {
    /// Name of the engine to save, why it could not be, and whether the field still has to take the focus.
    Save { name: String, error: Option<String>, fresh: bool },
    /// Choices and name of an engine to create from scratch.
    New { spec: NewEngine, name: String, error: Option<String>, fresh: bool },
    /// Delete this file of the user?
    Delete(PathBuf),
}

/// Extension of the engine files; `.toml`, that of earlier versions, is still read.
pub const EXTENSION: &str = "engine";

/// State of the library page.
#[derive(Default)]
pub struct Library {
    tab: Tab,
    dialog: Option<Dialog>,
    /// Folder of the engines saved by the user.
    user_dir: Option<PathBuf>,
    /// Engines in motion under the pointer (none without a graphics card).
    live: Option<Live>,
    /// The engines are being prepared for it.
    warm: bool,
    /// File shown as if it were under the pointer (screenshots).
    pub shot_hover: Option<String>,
    entries: Vec<Entry>,
    loaded: bool,
    loading: Option<Receiver<Vec<Entry>>>,
    /// Isometric drawings, as they get ready.
    drawings: Drawings,
    drawing: Option<Receiver<Drawn>>,
    /// Engine shown in the preview (none: the running one).
    selected: Option<PathBuf>,
    /// Preset the running engine was loaded from.
    current: Option<PathBuf>,
    /// The same as given, to read it again.
    current_path: String,
    /// Why the last engine could not be loaded.
    error: Option<String>,
    search: String,
    filter: Filter,
    /// The column of filters is open, on a narrow page.
    filters_narrow: bool,
    /// Bring the selection into sight at the next frame.
    reveal: bool,
}

/// One form for every way of writing a path.
fn canonical(path: &Path) -> PathBuf {
    path.canonicalize().unwrap_or_else(|_| path.to_path_buf())
}

/// The engines built into the program.
fn shipped() -> Vec<Entry> {
    let entry = |name: &str| {
        let path = crate::host::builtin_path(name);
        Entry { cfg: crate::host::load_config(&path), id: PathBuf::from(&path), path, mine: false }
    };
    crate::host::BUILTINS.iter().map(|(name, _)| entry(name)).collect()
}

/// The engines of a folder of the user.
fn read(dir: &Path) -> Vec<Entry> {
    let files = std::fs::read_dir(dir).into_iter().flatten().filter_map(|e| Some(e.ok()?.path()));
    files
        .filter(|p| p.extension().is_some_and(|x| x == EXTENSION || x == "toml"))
        .map(|p| {
            let path = p.to_string_lossy().into_owned();
            Entry { cfg: crate::host::load_config(&path), id: canonical(&p), path, mine: true }
        })
        .collect()
}

/// File name for an engine called `name`: its letters and digits, the rest as `_`.
fn file_for(name: &str) -> Option<String> {
    let words: Vec<String> = name.split(|c: char| !c.is_alphanumeric()).filter(|w| !w.is_empty()).map(str::to_owned).collect();
    (!words.is_empty()).then(|| format!("{}.{EXTENSION}", words.join("_")))
}

/// File of `dir` for an engine called `name`: the one an earlier version wrote, so as not to double it.
fn path_in(dir: &Path, name: &str) -> Option<PathBuf> {
    let path = dir.join(file_for(name)?);
    let former = path.with_extension("toml");
    Some(if !path.exists() && former.exists() { former } else { path })
}

/// Copies an engine file into `dir`, under its own name followed by a number if that one is taken.
fn import_file(dir: &Path, from: &Path) -> Result<PathBuf, String> {
    let fail = |e: &dyn std::fmt::Display| format!("{}: {e}", file_name(&from.to_string_lossy()));
    let text = std::fs::read_to_string(from).map_err(|e| fail(&e))?;
    let cfg = EngineConfig::from_toml(&text).map_err(|e| fail(&e))?;
    let stem = from.file_stem().map(|s| s.to_string_lossy().into_owned()).unwrap_or_default();
    let stem = if file_for(&stem).is_some() { stem } else { cfg.name };
    let base = file_for(&stem).map_or_else(|| "engine".to_string(), |f| f.trim_end_matches(&format!(".{EXTENSION}")).to_string());
    let free = |p: &PathBuf| !p.exists() && !p.with_extension("toml").exists();
    let numbered = (2..).map(|i| dir.join(format!("{base}_{i}.{EXTENSION}")));
    let to = std::iter::once(dir.join(format!("{base}.{EXTENSION}"))).chain(numbered).find(free).ok_or_else(|| fail(&dir.display()))?;
    write_whole(&to, &text).map_err(|e| fail(&e))?;
    Ok(to)
}

/// Writes a file completely or not at all.
fn write_whole(path: &Path, text: &str) -> std::io::Result<()> {
    if let Some(d) = path.parent() {
        std::fs::create_dir_all(d)?;
    }
    let part = path.with_extension("part");
    std::fs::write(&part, text)?;
    std::fs::rename(&part, path)
}

/// Favourites of an earlier version: the shipped engines were files of a `presets` folder beside the program.
pub fn adopt_former_favourites(favorites: &mut [String], user_dir: Option<&Path>) {
    for f in favorites {
        let path = Path::new(f.as_str());
        let folder = path.parent().filter(|d| Some(*d) != user_dir && d.file_name().is_some_and(|n| n == "presets"));
        let name = folder.and_then(|_| path.file_name()?.to_str());
        if let Some(new) = name.map(|n| format!("{}{n}", crate::host::BUILTIN)).filter(|p| crate::host::builtin(p).is_some()) {
            *f = new;
        }
    }
}

/// Folder of the engines saved by the user; none in tests, which leave them alone.
pub fn user_dir() -> Option<PathBuf> {
    crate::layout::config_dir().filter(|_| !cfg!(test)).map(|d| d.join("presets"))
}

impl Library {
    pub fn new() -> Self {
        Library { user_dir: user_dir(), ..Self::default() }
    }

    fn read_all(user_dir: Option<&Path>) -> Vec<Entry> {
        let mut v = shipped();
        v.extend(user_dir.into_iter().flat_map(read));
        v
    }

    /// Reads the presets folders in the background.
    fn refresh(&mut self, ctx: &egui::Context) {
        let (tx, rx) = channel();
        let (ctx, dir) = (ctx.clone(), self.user_dir.clone());
        std::thread::spawn(move || {
            let _ = tx.send(Self::read_all(dir.as_deref()));
            ctx.request_repaint();
        });
        self.loading = Some(rx);
    }

    fn poll(&mut self, ctx: &egui::Context) {
        if !self.loaded && self.loading.is_none() {
            self.refresh(ctx);
        }
        match self.loading.as_ref().map(Receiver::try_recv) {
            Some(Ok(v)) => {
                (self.entries, self.loaded, self.loading) = (v, true, None);
                self.drawings.clear();
                if let Some(l) = &mut self.live {
                    self.entries.iter().for_each(|e| l.forget(&e.id));
                }
                self.warm = false;
                self.add_current();
                self.draw_missing(ctx);
            }
            Some(Err(TryRecvError::Disconnected)) => (self.loaded, self.loading) = (true, None),
            _ => {}
        }
        while let Some((id, d)) = self.drawing.as_ref().and_then(|rx| rx.try_recv().ok()) {
            let textures = d.map(|d| {
                let texture = |(alpha, (size, _)): (&Vec<u8>, ([usize; 2], usize))| {
                    // White with the ink density as opacity: tinted with the ink colour when drawn.
                    let pixels = alpha.iter().map(|&a| Color32::from_white_alpha(a)).collect();
                    ctx.load_texture("engine", egui::ColorImage::new(size, pixels), egui::TextureOptions::LINEAR)
                };
                d.0.iter().zip(iso::SIZES).map(texture).collect()
            });
            self.drawings.insert(id, textures);
        }
        let frame = ctx.cumulative_frame_nr();
        let Some(live) = &mut self.live else { return };
        live.poll(frame);
        // Once the still drawings are there, everything gets ready to move, the simplest first.
        if !self.warm && self.loaded && self.entries.iter().all(|e| e.cfg.is_err() || self.drawings.contains_key(&e.id)) {
            self.warm = true;
            let mut all: Vec<(&Entry, &EngineConfig)> = self.entries.iter().filter_map(|e| Some((e, e.cfg.as_ref().ok()?))).collect();
            all.sort_by_key(|(_, c)| c.cylinders.len());
            all.into_iter().for_each(|(e, c)| live.prepare(&e.id, c, false));
        }
    }

    /// A preset opened from another folder joins the list.
    fn add_current(&mut self) {
        let Some(id) = self.current.clone().filter(|c| !self.entries.iter().any(|e| e.id == *c)) else { return };
        let path = self.current_path.clone();
        self.entries.push(Entry { cfg: crate::host::load_config(&path), id, path, mine: true });
    }

    /// Draws the engines that have no drawing yet, on a few threads: the simulation keeps the others.
    fn draw_missing(&mut self, ctx: &egui::Context) {
        if cfg!(test) {
            return;
        }
        let mut todo: Vec<(PathBuf, EngineConfig)> = self.entries.iter().filter(|e| !self.drawings.contains_key(&e.id)).filter_map(|e| Some((e.id.clone(), e.cfg.as_ref().ok()?.clone()))).collect();
        // Taken from the end: the running engine, then the shortest to draw.
        todo.sort_by_key(|(id, c)| (Some(id) == self.current.as_ref(), std::cmp::Reverse(c.cylinders.len())));
        let todo = std::sync::Arc::new(std::sync::Mutex::new(todo));
        let (tx, rx) = channel();
        // Threads of an earlier list stop at their next result.
        self.drawing = Some(rx);
        for _ in 0..(std::thread::available_parallelism().map_or(4, |n| n.get()) / 4).clamp(1, 4) {
            let (todo, tx, ctx) = (todo.clone(), tx.clone(), ctx.clone());
            std::thread::spawn(move || {
                iso::set_priority(true);
                let next = || todo.lock().ok()?.pop();
                while let Some((id, cfg)) = next() {
                    // An engine that cannot be drawn must not take the others with it.
                    let d = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| iso::cached(&id, &cfg))).ok().flatten();
                    if tx.send((id, d)).is_err() {
                        return;
                    }
                    ctx.request_repaint();
                }
            });
        }
    }

    /// Reads the presets folder at once.
    #[cfg(test)]
    pub fn load(&mut self) {
        (self.entries, self.loaded) = (Self::read_all(self.user_dir.as_deref()), true);
    }

    /// Whether this file is in the folder of the engines saved by the user.
    pub fn owns(&self, path: &Path) -> bool {
        self.user_dir.as_deref().is_some_and(|d| canonical(path).parent() == Some(canonical(d).as_path()))
    }

    /// A file of the list was written again: it is read and drawn anew, and the page stays as it is.
    pub fn rewritten(&mut self, path: &Path, ctx: Option<&egui::Context>) {
        let id = canonical(path);
        let Some(e) = self.entries.iter_mut().find(|e| e.id == id) else { return };
        e.cfg = crate::host::load_config(&e.path);
        self.drawings.remove(&id);
        if let Some(l) = &mut self.live {
            l.forget(&id);
        }
        self.warm = false;
        if let Some(ctx) = ctx {
            self.draw_missing(ctx);
        }
    }

    /// The running engine now comes from this file.
    pub fn opened(&mut self, path: &str, ctx: Option<&egui::Context>) {
        self.current = Some(canonical(Path::new(path)));
        self.current_path = path.into();
        (self.selected, self.error) = (self.current.clone(), None);
        if self.loaded {
            let n = self.entries.len();
            self.add_current();
            if let Some(ctx) = ctx.filter(|_| self.entries.len() > n) {
                self.draw_missing(ctx);
            }
        }
    }

    /// Takes a file just written, as the origin of the running engine.
    fn saved(&mut self, path: &Path, ctx: &egui::Context) {
        let id = canonical(path);
        self.entries.retain(|e| e.id != id);
        self.drawings.remove(&id);
        if let Some(l) = &mut self.live {
            l.forget(&id);
        }
        self.warm = false;
        self.tab = Tab::Mine;
        self.opened(&path.to_string_lossy(), Some(ctx));
    }

    /// Takes engine files into those of the user and selects the last one; the running engine stays.
    fn import(&mut self, files: &[PathBuf], ctx: &egui::Context) {
        let Some(dir) = self.user_dir.clone() else { return };
        self.error = None;
        let mut failed = Vec::new();
        for file in files {
            match import_file(&dir, file) {
                Ok(to) => {
                    let (path, id) = (to.to_string_lossy().into_owned(), canonical(&to));
                    self.entries.push(Entry { cfg: crate::host::load_config(&path), id: id.clone(), path, mine: true });
                    (self.selected, self.tab, self.reveal) = (Some(id), Tab::Mine, true);
                }
                Err(e) => failed.push(e),
            }
        }
        self.error = (!failed.is_empty()).then(|| failed.join("\n"));
        self.warm = false;
        self.draw_missing(ctx);
    }

    /// Deletes a file of the user.
    fn delete(&mut self, id: &Path) -> Result<(), String> {
        let Some(k) = self.entries.iter().position(|e| e.id == id && e.mine) else { return Ok(()) };
        std::fs::remove_file(&self.entries[k].path).map_err(|e| e.to_string())?;
        self.entries.remove(k);
        self.drawings.remove(id);
        iso::forget(id);
        if let Some(l) = &mut self.live {
            l.forget(id);
        }
        // The engine goes on running, without a file.
        self.current = self.current.take().filter(|c| c != id);
        self.selected = None;
        Ok(())
    }

    /// The file could not be loaded.
    pub fn failed(&mut self, error: String) {
        self.error = Some(error);
    }

    /// Whether the column of filters is on screen.
    fn filters_shown(&self, prefs: &LibraryPrefs, narrow: bool) -> bool {
        if narrow { self.filters_narrow } else { !prefs.filters_closed }
    }

    /// Entries that pass the filter and the search, in order.
    fn shown(&self, prefs: &LibraryPrefs, favourites: &[String]) -> Vec<usize> {
        let words: Vec<String> = self.search.to_lowercase().split_whitespace().map(str::to_owned).collect();
        let keep = |e: &Entry| {
            if e.mine != (self.tab == Tab::Mine) {
                return false;
            }
            // An unreadable file has no properties: only an empty filter shows it.
            let kept = (!self.filter.favourites || favourites.contains(&e.path)) && match &e.cfg {
                Ok(c) => self.filter.passes(c, None),
                Err(_) => self.filter.kept == Filter::default().kept,
            };
            if !kept || words.is_empty() {
                return kept;
            }
            let mut all = file_name(&e.path).to_lowercase();
            if let Ok(c) = &e.cfg {
                all += &format!(" {} {} {}", title(c), display_name(&c.name), tags(c).iter().map(|t| t.0.as_str()).collect::<Vec<_>>().join(" ")).to_lowercase();
            }
            words.iter().all(|w| all.contains(w))
        };
        let mut v: Vec<usize> = (0..self.entries.len()).filter(|&i| keep(&self.entries[i])).collect();
        v.sort_by(|&a, &b| {
            let (a, b) = (&self.entries[a], &self.entries[b]);
            match (&a.cfg, &b.cfg) {
                (Ok(x), Ok(y)) => {
                    let o = prefs.sort.compare(x, y);
                    // Engines alike in this respect: by architecture, then by name.
                    (if prefs.descending { o.reverse() } else { o }).then_with(|| Sort::Layout.compare(x, y)).then_with(|| a.path.cmp(&b.path))
                }
                // Unreadable files last.
                (x, y) => x.is_err().cmp(&y.is_err()).then_with(|| a.path.cmp(&b.path)),
            }
        });
        v
    }
}

fn file_name(path: &str) -> String {
    Path::new(path).file_name().map(|f| f.to_string_lossy().into_owned()).unwrap_or_default()
}

/// Total displacement, m³.
fn displacement(c: &EngineConfig) -> f64 {
    c.kin.displacement() * c.cylinders.len() as f64
}

fn size(c: &EngineConfig) -> String {
    format!("{:.0} cm³", displacement(c) * 1e6)
}

fn valves(c: &EngineConfig) -> usize {
    if c.two_stroke.is_some() { 0 } else { c.layout.valves.len() * c.cylinders.len() }
}

fn turbo(c: &EngineConfig) -> bool {
    c.ducts.as_ref().is_some_and(|d| !d.turbos.is_empty())
}

fn air_cooled(c: &EngineConfig) -> bool {
    matches!(c.cooling.cooling, sim_core::thermal::engine_walls::Cooling::Air(_))
}

fn max_speed(c: &EngineConfig) -> String {
    if c.rev_limit.is_finite() { tf!("{:.0} rpm", c.rev_limit * RPM) } else { "—".into() }
}

/// Order of the architectures.
fn rank(c: &EngineConfig) -> f64 {
    let n = c.cylinders.len() as f64;
    let kind = match c.arrangement {
        Arrangement::Inline => 0.0,
        Arrangement::V { bank_angle } => 1.0 + bank_angle * 1e-6,
        Arrangement::Flat => 2.0,
    };
    // Displacement last, below any difference of architecture.
    kind * 1000.0 + n + displacement(c).min(0.1)
}

/// Usual name of the architecture.
pub fn title(c: &EngineConfig) -> String {
    let n = c.cylinders.len();
    match (c.arrangement, n) {
        (_, 1) => t!("Single-cylinder").into(),
        (Arrangement::Inline, 2) => t!("Inline twin").into(),
        (Arrangement::Inline, _) => tf!("Inline-{n}"),
        (Arrangement::V { bank_angle }, 2) => tf!("V-twin {:.0}°", bank_angle.to_degrees()),
        (Arrangement::V { bank_angle }, _) => format!("V{n} {:.0}°", bank_angle.to_degrees()),
        (Arrangement::Flat, 2) => t!("Flat-twin").into(),
        (Arrangement::Flat, _) => tf!("Flat-{n}"),
    }
}

/// What sets the engine apart, with a colour.
fn tags(c: &EngineConfig) -> Vec<(String, Color32)> {
    let mut v = vec![if c.two_stroke.is_some() { (t!("2-stroke").to_string(), warn()) } else { (t!("4-stroke").to_string(), muted()) }];
    if turbo(c) {
        v.push(("Turbo".into(), accent()));
    }
    if c.combustion == CombustionKind::Diesel {
        v.push(("Diesel".into(), accent2()));
    }
    match &c.fuel_system.kind {
        FuelSystemKind::Carburettor(_) => v.push((t!("Carburettor").into(), good())),
        FuelSystemKind::PortInjection => v.push((t!("Port injection").into(), muted())),
        FuelSystemKind::DirectInjection => v.push((t!("Direct injection").into(), muted())),
        FuelSystemKind::Premixed => {}
    }
    v.push((if air_cooled(c) { t!("Air-cooled") } else { t!("Water-cooled") }.into(), muted()));
    v
}

/// One line of text cut with an ellipsis at `width`; returns its width and whether it was cut.
fn cut(p: &Painter, at: Pos2, align: Align2, s: &str, font: FontId, col: Color32, width: f32) -> (f32, bool) {
    let mut job = egui::text::LayoutJob::simple_singleline(s.replace('\n', " "), font, col);
    job.wrap = egui::text::TextWrapping::truncate_at_width(width.max(1.0));
    let g = p.layout_job(job);
    let r = align.anchor_size(at, g.size());
    let out = (g.size().x, g.elided);
    p.galley(r.min, g, col);
    out
}

/// Tags side by side from `at` (left centre), as many as fit in `width`.
fn chips(p: &Painter, at: Pos2, c: &EngineConfig, width: f32) {
    let mut x = at.x;
    for (label, col) in tags(c) {
        let g = p.layout_no_wrap(label, crate::theme::font(11.0), mix(col, text(), 0.25));
        let r = Rect::from_min_size(pos2(x, at.y - 9.0), vec2(g.size().x + 12.0, 18.0));
        if r.max.x > at.x + width {
            break;
        }
        p.rect_stroke(r, 9.0, Stroke::new(1.0_f32, crate::theme::edge()), StrokeKind::Inside);
        p.galley(pos2(r.min.x + 6.0, r.center().y - g.size().y / 2.0), g, col);
        x = r.max.x + 5.0;
    }
}

/// "Running" badge with its left centre at `at`; returns its width.
fn badge(p: &Painter, at: Pos2) -> f32 {
    let g = p.layout_no_wrap(t!("Current").into(), strong(11.0), bg());
    let r = Rect::from_min_size(pos2(at.x, at.y - 9.0), vec2(g.size().x + 14.0, 18.0));
    p.rect_filled(r, 9.0, good());
    p.galley(pos2(r.min.x + 7.0, r.center().y - g.size().y / 2.0), g, bg());
    r.width()
}

/// What the drawings are made with.
struct Art<'a> {
    drawings: &'a Drawings,
    live: Option<&'a mut Live>,
    /// The engine is selected or under the pointer: it glows and turns.
    active: bool,
    /// In the preview, not in the list.
    preview: bool,
}

/// Grey of the same lightness as a colour of the theme, scaled by `k`: the drawings of the library are not tinted.
fn grey(c: Color32, k: f32) -> Color32 {
    Color32::from_gray((c.intensity() * 255.0 * k).round().clamp(0.0, 255.0) as u8)
}

/// Paper of the drawings: a little darker than the blueprint sheets.
fn paper() -> Color32 {
    let c = blueprint::paper();
    grey(c, if c.intensity() < 0.5 { 0.7 } else { 0.93 })
}

/// Lines of the drawings.
fn ink() -> Color32 {
    grey(blueprint::ink(), 1.0)
}

/// Lit lines and halo: on dark paper the lines light up, on light paper they darken.
fn lit() -> Color32 {
    if paper().intensity() < 0.5 { crate::theme::data::MARK } else { crate::theme::data::BLACK }
}

/// Light around a selected engine or one under the pointer, `glow` from 0 to 1: a halo on the paper, and the outline of the
/// picture spread around it.
fn halo(p: &Painter, texture: egui::TextureId, r: Rect, glow: f32) {
    // Ink spread on light paper soon looks like a smudge.
    let glow = glow * if paper().intensity() < 0.5 { 0.5 } else { 0.24 };
    let (c, radius) = (r.center(), 0.62 * r.height());
    let mut disc = egui::Mesh::default();
    disc.colored_vertex(c, lit().gamma_multiply(0.30 * glow));
    const N: u32 = 40;
    for k in 0..N {
        let d = egui::Vec2::angled(k as f32 / N as f32 * std::f32::consts::TAU);
        disc.colored_vertex(c + vec2(d.x * radius * 1.35, d.y * radius), Color32::TRANSPARENT);
        disc.add_triangle(0, 1 + k, 1 + (k + 1) % N);
    }
    p.add(disc);
    let uv = Rect::from_min_max(Pos2::ZERO, pos2(1.0, 1.0));
    let spread = (0.012 * r.height()).max(1.0);
    for (ring, alpha) in [(1.0, 0.16), (2.4, 0.08)] {
        for k in 0..8 {
            let d = egui::Vec2::angled(k as f32 / 8.0 * std::f32::consts::TAU) * spread * ring;
            p.image(texture, r.translate(d), uv, lit().gamma_multiply(alpha * glow));
        }
    }
}

/// Isometric drawing of an engine on blueprint paper, framed for a large one.
fn picture(p: &Painter, r: Rect, e: &Entry, art: &mut Art, large: bool) {
    let Ok(cfg) = &e.cfg else {
        p.rect_filled(r, 4.0, raised());
        p.text(r.center(), Align2::CENTER_CENTER, ic::WARNING, crate::theme::font((0.4 * r.height()).min(34.0)), bad());
        return;
    };
    let p = &p.with_clip_rect(r.intersect(p.clip_rect()));
    p.rect_filled(r, 4.0, paper());
    if large {
        p.rect_stroke(r.shrink(6.0), 2.0, Stroke::new(1.0_f32, ink().gamma_multiply(0.45)), egui::StrokeKind::Inside);
    }
    match art.drawings.get(&e.id) {
        Some(Some(sizes)) => {
            let room = r.shrink(if large { 11.0 } else { 3.0 });
            let [w, h] = iso::SIZES[0].0.map(|v| v as f32);
            let size = vec2(w, h) * (room.width() / w).min(room.height() / h);
            // The smallest size with a texel per pixel.
            let px = size.x * p.pixels_per_point();
            let best = iso::SIZES.iter().position(|s| s.0[0] as f32 >= 0.85 * px).unwrap_or(iso::SIZES.len() - 1);
            let at = Rect::from_center_size(room.center(), size);
            let pixels = [size.x, size.y].map(|v| (v * p.pixels_per_point()).round().clamp(1.0, 1600.0) as u32);
            let moving = art.live.as_mut().and_then(|l| l.show(p.ctx(), &e.id, cfg, art.preview, art.active, pixels));
            let texture = moving.unwrap_or(sizes[best].id());
            let glow = p.ctx().animate_bool_with_time(egui::Id::unique(("library_glow", &e.id, art.preview)), art.active, 0.25);
            if glow > 0.0 {
                halo(p, texture, at, glow);
            }
            p.image(texture, at, Rect::from_min_max(Pos2::ZERO, pos2(1.0, 1.0)), mix(ink(), lit(), 0.45 * glow));
        }
        // No drawing: the paper stays blank under a sign, faint while it is being made.
        found => {
            let sign = if found.is_some() { ic::ENGINE } else { ic::HOURGLASS };
            p.text(r.center(), Align2::CENTER_CENTER, sign, crate::theme::font((0.35 * r.height()).min(30.0)), ink().gamma_multiply(0.35));
        }
    }
    if turbo(cfg) {
        volute(p, r.right_bottom() - if large { vec2(24.0, 23.0) } else { vec2(12.0, 10.0) }, if large { 11.0 } else { 6.0 });
    }
}

/// Sign of a turbocharger: a spiral that opens into the outlet, around the wheel.
fn volute(p: &Painter, c: Pos2, r: f32) {
    use std::f32::consts::{FRAC_PI_2, PI};
    let mut pts: Vec<Pos2> = (0..=28).map(|i| i as f32 / 28.0).map(|q| c + egui::Vec2::angled(-FRAC_PI_2 - 1.8 * PI * (1.0 - q)) * r * (0.55 + 0.45 * q)).collect();
    pts.push(c + vec2(1.1 * r, -r));
    p.circle_filled(c, 1.1 * r, paper());
    p.add(egui::Shape::line(pts, Stroke::new(1.4_f32, blueprint::hot_ink())));
    p.circle_stroke(c, 0.3 * r, Stroke::new(1.2_f32, blueprint::hot_ink()));
}

/// The name to show for an engine: those of the shipped engines are translated, also in front of what a
/// conversion adds to them.
pub fn display_name(name: &str) -> String {
    let (base, rest) = name.split_at(name.find(" → ").unwrap_or(name.len()));
    let base = match base {
        "500 cc single" => t!("500 cc single"),
        "500 cc single, carburettor" => t!("500 cc single, carburettor"),
        "500 cc two-valve single" => t!("500 cc two-valve single"),
        "500 cc diesel single" => t!("500 cc diesel single"),
        "125 cc racing two-stroke" => t!("125 cc racing two-stroke"),
        "1.0 L parallel twin" => t!("1.0 L parallel twin"),
        "1.0 L V-twin" => t!("1.0 L V-twin"),
        "1.0 L flat-twin" => t!("1.0 L flat-twin"),
        "1.5 L three-cylinder" => t!("1.5 L three-cylinder"),
        "2.0 L four-cylinder" => t!("2.0 L four-cylinder"),
        "2.0 L turbo four-cylinder" => t!("2.0 L turbo four-cylinder"),
        "2.0 L flat-four" => t!("2.0 L flat-four"),
        "3.0 L straight-six" => t!("3.0 L straight-six"),
        "3.0 L V6" => t!("3.0 L V6"),
        "4.0 L V8" => t!("4.0 L V8"),
        "6.0 L V12" => t!("6.0 L V12"),
        other => other,
    };
    format!("{base}{rest}")
}

/// Title and second line of an entry.
fn names(e: &Entry) -> (String, String) {
    match &e.cfg {
        Ok(c) => (display_name(&c.name), title(c)),
        Err(m) => (file_name(&e.path), m.clone()),
    }
}

/// What the user did on an entry.
#[derive(Default)]
struct Actions {
    select: Option<usize>,
    open: Option<usize>,
    favourite: Option<usize>,
}

impl App {
    pub(crate) fn pane_library(&mut self, ui: &mut egui::Ui) {
        self.start_live(ui.ctx());
        self.library.poll(ui.ctx());
        self.library_tabs(ui);
        let narrow = ui.available_width() < NARROW;
        self.library_toolbar(ui, narrow);
        ui.add_space(4.0);
        let mut rest = ui.available_rect_before_wrap();
        if self.library.filters_shown(&self.prefs.library, narrow) {
            let column = Rect::from_min_size(rest.min, vec2(COLUMN, rest.height()));
            ui.scope_builder(egui::UiBuilder::new().max_rect(column), |ui| self.library_filters(ui));
            ui.painter().vline(column.max.x + 6.0, column.y_range(), Stroke::new(1.0_f32, line()));
            rest.min.x = column.max.x + 13.0;
        }
        ui.scope_builder(egui::UiBuilder::new().max_rect(rest), |ui| {
            ui.set_clip_rect(rest.intersect(ui.clip_rect()));
            self.library_engines(ui);
        });
    }

    /// The engines that pass the filters.
    fn library_engines(&mut self, ui: &mut egui::Ui) {
        if !self.library.loaded {
            ui.horizontal(|ui| {
                ui.spinner();
                ui.label(t!("Reading the presets…"));
            });
            return;
        }
        let shown = self.library.shown(&self.prefs.library, &self.prefs.favorites);
        if shown.is_empty() {
            ui.add_space(30.0);
            let none = self.library.tab == Tab::Mine && !self.library.entries.iter().any(|e| e.mine);
            ui.vertical_centered(|ui| {
                if !none {
                    ui.label(RichText::new(t!("No engine matches.")).color(muted()));
                    return;
                }
                ui.label(RichText::new(ic::FLOPPY_DISK).size(36.0).color(muted()));
                ui.label(RichText::new(t!("Your engines will appear here.")).font(strong(15.0)));
                ui.label(RichText::new(t!("Set up an engine, then save it: it keeps all its settings, ducts and maps included.")).color(muted()));
                ui.add_space(6.0);
                if ui.button(tf!("{}  Save the running engine…", ic::FLOPPY_DISK)).clicked() {
                    self.ask_save();
                }
                if ui.button(tf!("{}  Import…", ic::DOWNLOAD_SIMPLE)).clicked() {
                    self.ask_import(ui.ctx());
                }
                if let Some(e) = &self.library.error {
                    ui.colored_label(bad(), e);
                }
            });
            return;
        }
        let view = self.prefs.library.view;
        if view == View::Table {
            self.library_header(ui);
        }
        let mut act = Actions::default();
        egui::ScrollArea::vertical().id_salt(("library", view as usize)).auto_shrink([false, false]).show(ui, |ui| self.library_items(ui, &shown, view, &mut act));
        if let Some(i) = act.favourite {
            let path = self.library.entries[i].path.clone();
            self.toggle_favourite(path);
        }
        if let Some(i) = act.select {
            self.library.selected = Some(self.library.entries[i].id.clone());
            self.library.error = None;
        }
        if let Some(i) = act.open {
            let path = self.library.entries[i].path.clone();
            self.open_preset_path(&path);
        }
    }

    /// Starts the live drawings, with the graphics card of the interface.
    fn start_live(&mut self, ctx: &egui::Context) {
        if let (None, Some(rs)) = (&self.library.live, &self.gpu) {
            let gpu = self.render_gpu.clone().unwrap_or_else(|| render3d::Gpu::shared(rs.device.clone(), rs.queue.clone(), rs.adapter.get_info().name));
            self.library.live = Some(Live::new(rs.clone(), gpu, ctx));
        }
    }

    /// Asks for the name under which to save the running engine.
    pub(crate) fn ask_save(&mut self) {
        let mine = self.library.entries.iter().any(|e| e.mine && Some(&e.id) == self.library.current.as_ref());
        let name = if mine { self.cfg.name.clone() } else { tf!("My {}", title(&self.cfg)) };
        self.library.dialog = Some(Dialog::Save { name, error: None, fresh: true });
    }

    /// Asks what engine to create.
    pub(crate) fn ask_new(&mut self) {
        let dir = self.library.user_dir.clone();
        let taken = |n: &str| dir.as_deref().and_then(|d| path_in(d, n)).is_some_and(|p| p.exists());
        let base = t!("New engine").to_string();
        let name = std::iter::once(base.clone()).chain((2..).map(|i| format!("{base} {i}"))).find(|n| !taken(n)).unwrap_or(base);
        self.library.dialog = Some(Dialog::New { spec: NewEngine::default(), name, error: None, fresh: true });
    }

    /// Builds the engine of `spec`, saves it at `path` and starts it.
    fn create_engine(&mut self, spec: &NewEngine, name: &str, path: &Path, ctx: &egui::Context) -> Result<(), String> {
        let text = spec.build(name)?.to_saved().map_err(|e| e.to_string())?;
        // The new engine may take the file of the running one: that one is written first, and not after.
        self.autosave_now();
        self.autosave = None;
        write_whole(path, &text).map_err(|e| format!("{}: {e}", path.display()))?;
        // The list takes the new file before the engine is opened from it.
        self.library.saved(path, ctx);
        self.open_preset_path(&path.to_string_lossy());
        Ok(())
    }

    /// Writes the running engine, as it is now, to `path`.
    pub(crate) fn write_engine(&mut self, name: &str, path: &Path) -> Result<(), String> {
        self.sync_learned();
        let cfg = EngineConfig { name: name.into(), ..self.cfg.clone() };
        let text = cfg.to_saved().map_err(|e| e.to_string())?;
        // What cannot be read back is not worth keeping.
        EngineConfig::from_toml(&text).map_err(|e| e.to_string())?;
        write_whole(path, &text).map_err(|e| format!("{}: {e}", path.display()))
    }

    /// Saves the running engine under `name` at `path`, which becomes its file.
    fn save_engine(&mut self, name: &str, path: &Path, ctx: &egui::Context) -> Result<(), String> {
        self.write_engine(name, path)?;
        self.cfg.name = name.into();
        self.library.saved(path, ctx);
        self.watch_engine(&path.to_string_lossy());
        // The engine as saved is measured again; its present gain holds meanwhile.
        self.level.find(path, false, self.use_audio);
        self.apply_level();
        Ok(())
    }

    /// Asks for engine files to take into those of the user.
    fn ask_import(&mut self, ctx: &egui::Context) {
        let dialog = rfd::FileDialog::new().add_filter(t!("PistonForge engine"), &[EXTENSION, "toml"]);
        if let Some(files) = dialog.pick_files() {
            self.library.import(&files, ctx);
        }
    }

    /// Text of the engine to export: the running one with its present settings, another one as it is kept.
    fn export_text(&mut self, path: &str, running: bool) -> Result<String, String> {
        if !running {
            return crate::host::read_text(path).map(Into::into).map_err(|e| e.to_string());
        }
        self.sync_learned();
        self.cfg.to_saved().map_err(|e| e.to_string())
    }

    /// Asks where to write the engine called `name`, and writes it.
    fn ask_export(&mut self, name: &str, path: &str, running: bool) {
        let dialog = rfd::FileDialog::new().add_filter(t!("PistonForge engine"), &[EXTENSION]).set_file_name(file_for(name).unwrap_or_else(|| format!("engine.{EXTENSION}")));
        let Some(to) = dialog.save_file() else { return };
        let written = self.export_text(path, running).and_then(|text| write_whole(&to, &text).map_err(|e| format!("{}: {e}", to.display())));
        self.library.error = written.err();
    }

    /// Questions of the library, over any page.
    pub(crate) fn library_dialogs(&mut self, ctx: &egui::Context) {
        let Some(dialog) = self.library.dialog.take() else { return };
        let (mut keep, mut done) = (true, false);
        match dialog {
            Dialog::Save { mut name, mut error, mut fresh } => {
                let modal = egui::Modal::new(egui::Id::unique("library_save")).show(ctx, |ui| {
                    ui.set_width(380.0);
                    ui.label(RichText::new(t!("Save the engine")).font(strong(17.0)));
                    ui.add_space(4.0);
                    let field = ui.add(egui::TextEdit::singleline(&mut name).char_limit(80).hint_text(t!("name of the engine")).desired_width(f32::INFINITY));
                    if std::mem::take(&mut fresh) {
                        field.request_focus();
                    }
                    let path = self.library.user_dir.as_deref().and_then(|d| path_in(d, &name));
                    let taken = path.as_ref().is_some_and(|p| p.exists());
                    let note = if taken { t!("An engine already has this name: it will be replaced.") } else { t!("All the settings are kept, ducts and maps included.") };
                    ui.label(RichText::new(note).size(12.5).color(if taken { warn() } else { muted() }));
                    if let Some(e) = &error {
                        ui.colored_label(bad(), e);
                    }
                    ui.add_space(8.0);
                    let entered = field.lost_focus() && ui.input(|i| i.key_pressed(Key::Enter));
                    ui.horizontal(|ui| {
                        let label = if taken { t!("Replace") } else { t!("Save") };
                        let b = egui::Button::new(RichText::new(label).font(strong(14.0)).color(bg())).fill(if taken { warn() } else { text() });
                        // Enter does not replace an engine.
                        let ok = ui.add_enabled(path.is_some(), b).clicked() || entered && !taken;
                        if ui.button(t!("Cancel")).clicked() {
                            keep = false;
                        }
                        if let Some(p) = path.filter(|_| ok) {
                            match self.save_engine(name.trim(), &p, ctx) {
                                Ok(()) => done = true,
                                Err(e) => error = Some(e),
                            }
                        }
                    });
                });
                if keep && !done && !modal.should_close() {
                    self.library.dialog = Some(Dialog::Save { name, error, fresh });
                }
            }
            Dialog::New { mut spec, mut name, mut error, mut fresh } => {
                let modal = egui::Modal::new(egui::Id::unique("library_new")).show(ctx, |ui| {
                    ui.set_width(380.0);
                    ui.label(RichText::new(t!("New engine")).font(strong(17.0)));
                    ui.add_space(4.0);
                    let before = spec;
                    new_engine_fields(ui, &mut spec);
                    if spec != before {
                        error = None;
                    }
                    ui.add_space(6.0);
                    let field = ui.add(egui::TextEdit::singleline(&mut name).char_limit(80).hint_text(t!("name of the engine")).desired_width(f32::INFINITY));
                    if std::mem::take(&mut fresh) {
                        field.request_focus();
                    }
                    let path = self.library.user_dir.as_deref().and_then(|d| path_in(d, &name));
                    let taken = path.as_ref().is_some_and(|p| p.exists());
                    if taken {
                        ui.label(RichText::new(t!("An engine already has this name: it will be replaced.")).size(12.5).color(warn()));
                    }
                    if let Some(e) = &error {
                        ui.colored_label(bad(), e);
                    }
                    ui.add_space(8.0);
                    ui.horizontal(|ui| {
                        let label = if taken { t!("Replace") } else { t!("Create") };
                        let b = egui::Button::new(RichText::new(label).font(strong(14.0)).color(bg())).fill(if taken { warn() } else { text() });
                        let ok = ui.add_enabled(path.is_some(), b).clicked();
                        if ui.button(t!("Cancel")).clicked() {
                            keep = false;
                        }
                        if let Some(p) = path.filter(|_| ok) {
                            match self.create_engine(&spec, name.trim(), &p, ctx) {
                                Ok(()) => done = true,
                                Err(e) => error = Some(e),
                            }
                        }
                    });
                });
                if keep && !done && !modal.should_close() {
                    self.library.dialog = Some(Dialog::New { spec, name, error, fresh });
                }
            }
            Dialog::Delete(id) => {
                let Some(e) = self.library.entries.iter().find(|e| e.id == id) else { return };
                let (name, path) = (names(e).0, e.path.clone());
                let modal = egui::Modal::new(egui::Id::unique("library_delete")).show(ctx, |ui| {
                    ui.set_width(380.0);
                    ui.label(RichText::new(tf!("Delete “{name}”?")).font(strong(17.0)));
                    ui.label(RichText::new(t!("The file is deleted for good.")).color(muted()));
                    ui.add_space(8.0);
                    ui.horizontal(|ui| {
                        if ui.add(egui::Button::new(RichText::new(t!("Delete")).font(strong(14.0)).color(bg())).fill(bad())).clicked() {
                            done = true;
                        }
                        if ui.button(t!("Cancel")).clicked() {
                            keep = false;
                        }
                    });
                });
                if done {
                    match self.library.delete(&id) {
                        Ok(()) if self.prefs.favorites.contains(&path) => self.toggle_favourite(path),
                        Ok(()) => {}
                        Err(e) => self.library.error = Some(e),
                    }
                } else if keep && !modal.should_close() {
                    self.library.dialog = Some(Dialog::Delete(id));
                }
            }
        }
    }

    /// Engines of the user, and the shipped ones.
    fn library_tabs(&mut self, ui: &mut egui::Ui) {
        ui.horizontal(|ui| {
            for (tab, icon, name) in [(Tab::Mine, ic::USER, t!("My engines")), (Tab::Shipped, ic::BOOKS, t!("Shipped engines"))] {
                let n = self.library.entries.iter().filter(|e| e.mine == (tab == Tab::Mine)).count();
                let on = self.library.tab == tab;
                let g = ui.painter().layout_no_wrap(format!("{icon}  {name}  ({n})"), strong(14.5), Color32::PLACEHOLDER);
                let (r, resp) = ui.allocate_exact_size(g.size() + vec2(22.0, 14.0), Sense::click());
                let col = if on { text() } else if resp.hovered() { soft() } else { muted() };
                ui.painter().galley_with_override_text_color(r.center() - g.size() / 2.0, g, col);
                if on {
                    ui.painter().rect_filled(Rect::from_min_max(pos2(r.min.x + 4.0, r.max.y - 1.0), pos2(r.max.x - 4.0, r.max.y)), 0.0, text());
                }
                if resp.on_hover_cursor(egui::CursorIcon::PointingHand).clicked() {
                    self.library.tab = tab;
                }
            }
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                if ui.button(tf!("{}  Save the running engine…", ic::FLOPPY_DISK)).clicked() {
                    self.ask_save();
                }
                if ui.button(tf!("{}  New engine…", ic::PLUS)).clicked() {
                    self.ask_new();
                }
            });
        });
        ui.separator();
    }

    fn toggle_favourite(&mut self, path: String) {
        let f = &mut self.prefs.favorites;
        match f.iter().position(|x| *x == path) {
            Some(i) => drop(f.remove(i)),
            None => f.push(path),
        }
        let _ = self.prefs.save();
    }

    fn library_toolbar(&mut self, ui: &mut egui::Ui, narrow: bool) {
        let before = self.prefs.library;
        ui.horizontal_wrapped(|ui| {
            ui.add(egui::TextEdit::singleline(&mut self.library.search).hint_text(tf!("{}  search an engine", ic::MAGNIFYING_GLASS)).desired_width(190.0));
            let p = &mut self.prefs.library;
            let open = self.library.filters_shown(p, narrow);
            let label = match self.library.filter.count() {
                0 => format!("{} {}", ic::FUNNEL, t!("Filters")),
                n => format!("{} {} ({n})", ic::FUNNEL, t!("Filters")),
            };
            if text_button(ui, &label, t!("Show or hide the filters"), open).clicked() {
                if narrow {
                    self.library.filters_narrow = !open;
                } else {
                    p.filters_closed = open;
                }
            }
            egui::ComboBox::from_id_salt("library_sort").width(120.0).selected_text(p.sort.label()).show_ui(ui, |ui| {
                for s in Sort::COLUMNS {
                    ui.selectable_value(&mut p.sort, s, s.label());
                }
            });
            let (icon, tip) = if p.descending { (ic::SORT_DESCENDING, t!("Descending order")) } else { (ic::SORT_ASCENDING, t!("Ascending order")) };
            if icon_button(ui, icon, tip, false).clicked() {
                p.descending = !p.descending;
            }
            ui.separator();
            for v in View::ALL {
                if icon_button(ui, v.icon(), v.label(), p.view == v).clicked() {
                    p.view = v;
                    self.library.reveal = true;
                }
            }
            ui.separator();
            if icon_button(ui, ic::ARROWS_CLOCKWISE, t!("Read the presets folder again"), false).clicked() {
                self.library.refresh(ui.ctx());
            }
            if ui.button(tf!("{}  Import…", ic::DOWNLOAD_SIMPLE)).clicked() {
                self.ask_import(ui.ctx());
            }
        });
        if self.prefs.library != before {
            let _ = self.prefs.save();
        }
    }

    /// Column of filters: the favourites, then one section per property, each value with the number of engines it
    /// would show.
    fn library_filters(&mut self, ui: &mut egui::Ui) {
        let shown = self.library.shown(&self.prefs.library, &self.prefs.favorites).len();
        let Library { entries, filter, search, tab, .. } = &mut self.library;
        let entries: Vec<&Entry> = entries.iter().filter(|e| e.mine == (*tab == Tab::Mine)).collect();
        let count = |filter: &Filter, f: Facet, v: usize| entries.iter().filter_map(|e| e.cfg.as_ref().ok()).filter(|c| f.value(c) == v && filter.passes(c, Some(f))).count();
        // The count and the way out stay under the sections, whatever their length.
        let height = (ui.available_height() - 52.0).max(0.0);
        egui::ScrollArea::vertical().id_salt("library_filters").max_height(height).auto_shrink([false, false]).show(ui, |ui| {
            ui.checkbox(&mut filter.favourites, format!("{} {}", ic::STAR, t!("Favourites"))).on_hover_text(t!("Favourites only"));
            for f in Facet::ALL {
                let on = (0..f.values().len()).filter(|&v| filter.is_on(f, v)).count();
                let title = if on == 0 { f.label().to_string() } else { format!("{} ({on})", f.label()) };
                egui::CollapsingHeader::new(RichText::new(title).font(strong(13.0)))
                    .id_salt(("library_facet", f as usize))
                    .default_open(matches!(f, Facet::Layout | Facet::Cylinders))
                    .show(ui, |ui| {
                        for (v, name) in f.values().into_iter().enumerate() {
                            let (n, mut ticked) = (count(filter, f, v), filter.is_on(f, v));
                            let text = RichText::new(format!("{name}   ({n})")).color(if n == 0 { muted() } else { text() });
                            if ui.add_enabled(n > 0 || ticked, egui::Checkbox::new(&mut ticked, text)).changed() {
                                filter.toggle(f, v);
                            }
                        }
                    });
            }
        });
        ui.add_space(4.0);
        ui.label(RichText::new(tf!("{shown} of {} engines", entries.len())).color(muted()));
        if (*filter != Filter::default() || !search.is_empty()) && text_button(ui, &format!("{} {}", ic::X, t!("Clear")), t!("Clears the filters and the search"), false).clicked() {
            (*filter, *search) = (Filter::default(), String::new());
        }
    }

    /// Titles of the table; a click sorts, a second one reverses.
    fn library_header(&mut self, ui: &mut egui::Ui) {
        let (r, _) = ui.allocate_exact_size(vec2(ui.available_width() - SCROLL_BAR, 28.0), Sense::hover());
        let prefs = &mut self.prefs.library;
        let before = *prefs;
        ui.painter().rect_filled(r, BUTTON_RADIUS as f32, raised());
        for (s, c) in columns(r) {
            let resp = ui.interact(c, ui.scope_id().with(("library_column", s as usize)), Sense::click()).on_hover_cursor(egui::CursorIcon::PointingHand);
            let on = prefs.sort == s;
            let p = ui.painter_at(c);
            let label = if on { format!("{} {}", s.label(), if prefs.descending { ic::CARET_DOWN } else { ic::CARET_UP }) } else { s.label().into() };
            cut(&p, pos2(c.min.x + 6.0, c.center().y), Align2::LEFT_CENTER, &label, strong(12.5), if on { text() } else if resp.hovered() { soft() } else { muted() }, c.width() - 8.0);
            if resp.clicked() {
                (prefs.descending, prefs.sort) = (on && !prefs.descending, s);
            }
        }
        if *prefs != before {
            let _ = self.prefs.save();
        }
    }

    fn library_items(&mut self, ui: &mut egui::Ui, shown: &[usize], view: View, act: &mut Actions) {
        const GAP: f32 = 10.0;
        let w = ui.available_width() - SCROLL_BAR;
        let (min, h) = match view {
            View::Tiles => (236.0, 214.0),
            View::SmallTiles => (132.0, 122.0),
            View::List => (w, 60.0),
            View::Table => (w, 30.0),
        };
        let grid = matches!(view, View::Tiles | View::SmallTiles);
        let gap = if grid { GAP } else if view == View::List { 5.0 } else { 0.0 };
        let cols = if grid { (((w + gap) / (min + gap)).floor() as usize).max(1) } else { 1 };
        let tile = vec2((w - gap * (cols - 1) as f32) / cols as f32, h);
        let rows = shown.len().div_ceil(cols);
        let (area, _) = ui.allocate_exact_size(vec2(w, rows as f32 * (h + gap)), Sense::hover());
        let place = |k: usize| Rect::from_min_size(area.min + vec2((k % cols) as f32 * (tile.x + gap), (k / cols) as f32 * (h + gap)), tile);
        let selected = self.library.selected.as_ref().or(self.library.current.as_ref());
        let at = shown.iter().position(|&i| Some(&self.library.entries[i].id) == selected);
        // The whole page takes the keyboard, so that the arrows do not drive the engine meanwhile.
        let keys = ui.interact(area.union(ui.clip_rect()), ui.scope_id().with("library_keys"), Sense::click());
        if ui.input(|i| i.pointer.any_pressed()) && !ui.rect_contains_pointer(ui.clip_rect()) {
            keys.surrender_focus();
        }
        if keys.has_focus() {
            ui.memory_mut(|m| m.set_focus_lock_filter(keys.id, egui::EventFilter { tab: false, horizontal_arrows: true, vertical_arrows: true, escape: true }));
            for (key, step) in [(Key::ArrowLeft, -1), (Key::ArrowRight, 1), (Key::ArrowUp, -(cols as i32)), (Key::ArrowDown, cols as i32)] {
                if ui.input(|i| i.key_pressed(key)) {
                    let k = at.map_or(0, |k| k as i32 + step);
                    if (0..shown.len() as i32).contains(&k) {
                        act.select = Some(shown[k as usize]);
                        ui.scroll_to_rect(place(k as usize), None);
                    }
                }
            }
            if ui.input(|i| i.key_pressed(Key::Enter)) {
                act.open = at.map(|k| shown[k]);
            }
            if ui.input(|i| i.key_pressed(Key::Escape)) {
                keys.surrender_focus();
            }
        }
        if std::mem::take(&mut self.library.reveal)
            && let Some(k) = at
        {
            ui.scroll_to_rect(place(k), None);
        }
        for (k, &i) in shown.iter().enumerate() {
            let r = place(k);
            if !ui.is_rect_visible(r) {
                continue;
            }
            let e = &self.library.entries[i];
            #[cfg(test)]
            ui.data_mut(|d| d.insert_temp(egui::Id::unique(("library_item", file_name(&e.path))), r));
            // Not focusable one by one: the page has the keyboard.
            let resp = ui.interact(r, ui.scope_id().with(("library_item", &e.path)), Sense::CLICK).on_hover_cursor(egui::CursorIcon::PointingHand);
            if resp.clicked() || resp.double_clicked() {
                keys.request_focus();
                act.select = Some(i);
            }
            if resp.double_clicked() {
                act.open = Some(i);
            }
            // Over the star too.
            let hovered = ui.rect_contains_pointer(r) || self.library.shot_hover.as_ref().is_some_and(|f| *f == file_name(&e.path));
            #[cfg(test)]
            if hovered {
                ui.data_mut(|d| d.insert_temp(egui::Id::unique("library_hovered"), file_name(&e.path)));
            }
            let state = State { selected: at == Some(k), current: self.library.current.as_ref() == Some(&e.id), hovered, odd: k % 2 == 1 };
            let active = state.selected || hovered;
            #[cfg(test)]
            if active {
                ui.data_mut(|d| d.get_temp_mut_or_default::<Vec<String>>(egui::Id::unique("library_active")).push(file_name(&e.path)));
            }
            let mut art = Art { drawings: &self.library.drawings, live: self.library.live.as_mut(), active, preview: false };
            let star = item(&ui.painter_at(r.expand(1.0)), r, e, &mut art, view, &state);
            let favourite = self.prefs.favorites.contains(&e.path);
            if let Some(c) = star {
                let hit = ui.interact(Rect::from_center_size(c, vec2(26.0, 26.0)), ui.scope_id().with(("library_star", &e.path)), Sense::CLICK);
                if hit.clicked() {
                    act.favourite = Some(i);
                }
                let col = if favourite { warn() } else if hit.hovered() { text() } else { muted() };
                let p = ui.painter();
                if view == View::Tiles {
                    p.circle_filled(c, 12.0, card().gamma_multiply(0.85));
                }
                if favourite {
                    // The icon font has outlines only: a filled centre marks a favourite from afar.
                    p.circle_filled(c, 3.5, warn());
                }
                p.text(c, Align2::CENTER_CENTER, ic::STAR, crate::theme::font(16.0), col);
                hit.on_hover_text(if favourite { t!("Remove from the favourites") } else { t!("Add to the favourites") });
            }
            // Under the drawing only, not over the engine that turns.
            let caption = match view {
                View::Tiles => r.max.y - 78.0,
                View::SmallTiles => r.max.y - 38.0,
                _ => r.min.y,
            };
            if ui.input(|i| i.pointer.hover_pos()).is_some_and(|q| q.y > caption) {
                resp.on_hover_text(e.cfg.as_ref().map_or_else(|m| m.clone(), |c| display_name(&c.name)));
            }
        }
    }

    /// Selected engine: large drawing, figures, and the button that loads it.
    pub(crate) fn pane_library_preview(&mut self, ui: &mut egui::Ui) {
        self.start_live(ui.ctx());
        self.library.poll(ui.ctx());
        let id = self.library.selected.clone().or_else(|| self.library.current.clone());
        let entry = self.library.entries.iter().find(|e| Some(&e.id) == id.as_ref());
        let is_current = id == self.library.current;
        // The running engine as it is now, settings changed since included.
        let cfg = match entry {
            Some(Entry { cfg: Err(e), path, .. }) => {
                ui.label(RichText::new(format!("{}  {}", ic::WARNING, file_name(path))).font(strong(16.0)).color(bad()));
                ui.label(e);
                if entry.is_some_and(|e| e.mine) && ui.button(tf!("{}  Delete…", ic::TRASH)).clicked() {
                    self.library.dialog = id.map(Dialog::Delete);
                }
                return;
            }
            Some(Entry { cfg: Ok(c), .. }) if !is_current => c,
            _ => &self.cfg,
        };
        let w = ui.available_width();
        let (r, _) = ui.allocate_exact_size(vec2(w, (0.66 * w).clamp(120.0, 380.0)), Sense::hover());
        if let Some(e) = entry {
            // Always the selected engine here: it keeps turning.
            picture(ui.painter(), r, e, &mut Art { drawings: &self.library.drawings, live: self.library.live.as_mut(), active: true, preview: true }, true);
            crate::layout::round_corners(ui.painter(), r, 8.0);
        }
        ui.add_space(6.0);
        let mine = entry.is_some_and(|e| e.mine);
        let (first, second) = (display_name(&cfg.name), title(cfg));
        ui.add(egui::Label::new(RichText::new(first).font(strong(20.0)).color(text())).wrap());
        ui.add(egui::Label::new(RichText::new(second).color(soft())).wrap());
        let (mut open, mut favourite, mut save, mut save_as, mut delete, mut export) = (false, false, false, false, false, false);
        ui.add_space(4.0);
        ui.horizontal_wrapped(|ui| {
            if let Some(e) = entry {
                let label = if is_current { tf!("{}  Reload", ic::ARROWS_CLOCKWISE) } else { tf!("{}  Open this engine", ic::ARROW_SQUARE_OUT) };
                let b = egui::Button::new(RichText::new(label).font(strong(14.0)).color(if is_current { text() } else { bg() })).min_size(vec2(0.0, 32.0));
                let b = if is_current { b } else { b.fill(text()) };
                open = ui.add(b).on_hover_text(t!("Replaces the running engine and its settings.")).clicked();
                let on = self.prefs.favorites.contains(&e.path);
                favourite = icon_button(ui, ic::STAR, t!("Favourite"), on).clicked();
            }
            if is_current {
                save = mine && icon_button(ui, ic::FLOPPY_DISK, t!("Save the present settings in this engine"), false).clicked();
                save_as = icon_button(ui, ic::FLOPPY_DISK_BACK, t!("Save under another name…"), false).clicked();
            }
            delete = mine && icon_button(ui, ic::TRASH, t!("Delete this engine…"), false).clicked();
            export = ui.button(tf!("{}  Export…", ic::EXPORT)).clicked();
            if is_current {
                let (r, _) = ui.allocate_exact_size(vec2(74.0, 32.0), Sense::hover());
                badge(ui.painter(), r.left_center());
            }
        });
        if let Some(e) = &self.library.error {
            ui.colored_label(bad(), e);
        }
        ui.add_space(6.0);
        crate::panes::engine_sheet(ui, cfg);
        let path = entry.map(|e| e.path.clone()).unwrap_or_default();
        if export {
            let name = display_name(&cfg.name);
            self.ask_export(&name, &path, is_current);
        } else if favourite {
            self.toggle_favourite(path);
        } else if open {
            self.open_preset_path(&path);
        } else if save {
            let name = self.cfg.name.clone();
            if let Err(e) = self.save_engine(&name, Path::new(&path), ui.ctx()) {
                self.library.failed(e);
            }
        } else if save_as {
            self.ask_save();
        } else if delete {
            self.library.dialog = id.map(Dialog::Delete);
        }
    }
}

/// Main choices of a new engine.
fn new_engine_fields(ui: &mut egui::Ui, spec: &mut NewEngine) {
    egui::Grid::new("new_engine").num_columns(2).spacing(vec2(14.0, 6.0)).show(ui, |ui| {
        ui.label(t!("Engine type"));
        ui.horizontal(|ui| {
            for (c, name) in [(Cycle::Petrol, t!("4-stroke petrol")), (Cycle::Diesel, t!("Diesel")), (Cycle::TwoStroke, t!("2-stroke"))] {
                ui.selectable_value(&mut spec.cycle, c, name);
            }
        });
        ui.end_row();
        ui.label(t!("Number of cylinders"));
        ui.add(crate::ui_kit::num_field(&mut spec.cylinders).range(1..=24).speed(0.05));
        ui.end_row();
        // Two banks need pairs.
        let paired = spec.cylinders % 2 == 0;
        if !paired {
            spec.arrangement = Arrangement::Inline;
        }
        ui.label(t!("Arrangement"));
        ui.horizontal(|ui| {
            let v = match spec.arrangement {
                Arrangement::V { .. } => spec.arrangement,
                _ => Arrangement::V { bank_angle: std::f64::consts::FRAC_PI_2 },
            };
            for (a, name) in [(Arrangement::Inline, t!("inline")), (v, t!("V (lowercase)")), (Arrangement::Flat, t!("flat"))] {
                if ui.add_enabled(paired || a == Arrangement::Inline, egui::Button::selectable(spec.arrangement == a, name)).clicked() {
                    spec.arrangement = a;
                }
            }
        });
        ui.end_row();
        for (label, value, range) in [(t!("Bore"), &mut spec.bore, create::BORE_RANGE), (t!("Stroke"), &mut spec.stroke, create::STROKE_RANGE)] {
            ui.label(label);
            let mut mm = *value * 1e3;
            if ui.add(crate::ui_kit::num_field(&mut mm).range(range.0 * 1e3..=range.1 * 1e3).speed(0.2).max_decimals(1).suffix(" mm")).changed() {
                *value = mm / 1e3;
            }
            ui.end_row();
        }
        ui.label(t!("Cooling"));
        ui.horizontal(|ui| {
            ui.selectable_value(&mut spec.air_cooled, false, t!("Water-cooled"));
            ui.selectable_value(&mut spec.air_cooled, true, t!("Air-cooled"));
        });
        ui.end_row();
        let four_stroke = spec.cycle != Cycle::TwoStroke;
        spec.turbo &= four_stroke;
        ui.label(t!("Turbocharger"));
        ui.add_enabled(four_stroke, egui::Checkbox::without_text(&mut spec.turbo));
        ui.end_row();
    });
    ui.label(RichText::new(format!("{:.0} cm³", spec.displacement() * 1e6)).color(soft()));
    ui.label(RichText::new(t!("Everything else comes from a reference engine of this type, resized; all of it can be changed afterwards.")).size(12.5).color(muted()));
}

/// Columns of the table inside a row; a narrow table drops the full name.
fn columns(r: Rect) -> impl Iterator<Item = (Sort, Rect)> {
    let list: Vec<Sort> = Sort::COLUMNS.into_iter().filter(|s| *s != Sort::Name || r.width() > 840.0).collect();
    // The first 30 px hold the star.
    let (x0, w) = (r.min.x + 30.0, r.width() - 30.0);
    let total: f32 = list.iter().map(|s| s.share()).sum();
    let mut x = x0;
    list.into_iter().map(move |s| {
        let c = Rect::from_min_max(pos2(x, r.min.y), pos2(x + w * s.share() / total, r.max.y));
        x = c.max.x;
        (s, c)
    })
}

struct State {
    selected: bool,
    current: bool,
    hovered: bool,
    odd: bool,
}

/// Draws an entry and returns the place of its star.
fn item(p: &Painter, r: Rect, e: &Entry, art: &mut Art, view: View, st: &State) -> Option<Pos2> {
    let (title, name) = names(e);
    let edge = Stroke::new(1.0_f32, if st.selected { text() } else if st.hovered { muted() } else { line() });
    let fill = if st.selected { raised() } else { card() };
    let c = e.cfg.as_ref().ok();
    match view {
        View::Tiles => {
            p.rect(r, 9.0, fill, edge, StrokeKind::Inside);
            let pic = Rect::from_min_max(r.min + vec2(6.0, 6.0), pos2(r.max.x - 6.0, r.max.y - 78.0));
            picture(p, pic, e, art, true);
            if st.current {
                badge(p, pic.min + vec2(10.0, 18.0));
            }
            let (x, w) = (r.min.x + 11.0, r.width() - 22.0);
            let y = pic.max.y;
            let taken = c.map_or(0.0, |c| cut(p, pos2(r.max.x - 11.0, y + 16.0), Align2::RIGHT_CENTER, &size(c), crate::theme::font(12.5), soft(), 90.0).0 + 8.0);
            cut(p, pos2(x, y + 16.0), Align2::LEFT_CENTER, &title, strong(15.0), text(), w - taken);
            cut(p, pos2(x, y + 36.0), Align2::LEFT_CENTER, &name, crate::theme::font(11.5), muted(), w);
            if let Some(c) = c {
                chips(p, pos2(x, y + 59.0), c, w);
            }
            Some(pos2(pic.max.x - 18.0, pic.min.y + 18.0))
        }
        View::SmallTiles => {
            p.rect(r, 8.0, fill, edge, StrokeKind::Inside);
            let pic = Rect::from_min_max(r.min + vec2(5.0, 5.0), pos2(r.max.x - 5.0, r.max.y - 38.0));
            picture(p, pic, e, art, false);
            if st.current {
                p.circle(pic.min + vec2(9.0, 9.0), 4.5, good(), Stroke::new(1.5_f32, bg()));
            }
            let w = r.width() - 12.0;
            cut(p, pos2(r.center().x, r.max.y - 26.0), Align2::CENTER_CENTER, &title, strong(12.5), text(), w);
            if let Some(c) = c {
                // What tells apart engines of the same architecture.
                let special = tags(c).into_iter().map(|t| t.0).find(|t| ["Turbo", "Diesel", t!("Carburettor"), t!("2-stroke")].contains(&t.as_str()));
                let line = special.map_or(size(c), |s| format!("{} · {s}", size(c)));
                cut(p, pos2(r.center().x, r.max.y - 11.0), Align2::CENTER_CENTER, &line, crate::theme::font(11.0), muted(), w);
            }
            None
        }
        View::List => {
            p.rect(r, 8.0, fill, edge, StrokeKind::Inside);
            let pic = Rect::from_min_size(r.min + vec2(5.0, 5.0), vec2(96.0, r.height() - 10.0));
            picture(p, pic, e, art, false);
            let star = pos2(r.max.x - 20.0, r.center().y);
            let mut right = star.x - 20.0;
            if let Some(c) = c {
                if r.width() > 460.0 {
                    p.text(pos2(right, r.center().y), Align2::RIGHT_CENTER, max_speed(c), crate::theme::font(12.5), soft());
                    right -= 96.0;
                }
                p.text(pos2(right, r.center().y), Align2::RIGHT_CENTER, size(c), strong(13.5), text());
                right -= 88.0;
                if r.width() > 760.0 {
                    let w = (0.36 * r.width()).min(330.0);
                    chips(p, pos2(right - w, r.center().y), c, w);
                    right -= w + 10.0;
                }
            }
            let (x, w) = (pic.max.x + 12.0, right - pic.max.x - 12.0);
            let room = if st.current { 74.0 } else { 0.0 };
            let used = cut(p, pos2(x, r.min.y + 20.0), Align2::LEFT_CENTER, &title, strong(14.5), text(), w - room).0;
            if st.current {
                badge(p, pos2(x + used + 8.0, r.min.y + 20.0));
            }
            cut(p, pos2(x, r.min.y + 41.0), Align2::LEFT_CENTER, &name, crate::theme::font(11.5), muted(), w);
            Some(star)
        }
        View::Table => {
            if st.selected || st.hovered || st.odd {
                p.rect_filled(r, 4.0, if st.selected { crate::theme::edge() } else if st.hovered { raised() } else { mix(card(), raised(), 0.35) });
            }
            for (s, cell) in columns(r) {
                let first = s == Sort::Layout;
                let value = match c {
                    Some(c) => s.value(c),
                    None if first => title.clone(),
                    None => "—".into(),
                };
                let dot = if first && st.current { 14.0 } else { 0.0 };
                if dot > 0.0 {
                    p.circle_filled(pos2(cell.min.x + 9.0, cell.center().y), 4.0, good());
                }
                cut(p, pos2(cell.min.x + 6.0 + dot, cell.center().y), Align2::LEFT_CENTER, &value, if first { strong(13.0) } else { crate::theme::font(13.0) }, if c.is_none() { bad() } else if first { text() } else { soft() }, cell.width() - 10.0 - dot);
            }
            Some(pos2(r.min.x + 15.0, r.center().y))
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tests::LANGUAGE;
    use sim_core::lang::{self, Lang};

    fn preset(name: &str) -> String {
        crate::host::builtin_path(name.trim_end_matches(".toml"))
    }

    fn app() -> App {
        let path = preset("inline4_4t_si.toml");
        let mut app = App::new(crate::host::load_config(&path).unwrap(), false);
        app.library.opened(&path, None);
        app.library.load();
        assert_eq!(app.library.tab, Tab::Mine, "the page of the user comes first");
        app.library.tab = Tab::Shipped;
        app.prefs.library = LibraryPrefs::default();
        app.workspace = crate::layout::Workspace::Library;
        app
    }

    /// One frame at time `t` (s).
    fn frame(ctx: &egui::Context, app: &mut App, t: f64, events: Vec<egui::Event>) -> egui::FullOutput {
        let input = egui::RawInput { screen_rect: Some(Rect::from_min_size(Pos2::ZERO, vec2(1500.0, 900.0))), time: Some(t), events, ..Default::default() };
        crate::tests::run_ui(ctx, input, |ui| app.draw(ui))
    }

    fn button(pos: Pos2, pressed: bool) -> egui::Event {
        egui::Event::PointerButton { pos, button: egui::PointerButton::Primary, pressed, modifiers: Default::default() }
    }

    fn click(ctx: &egui::Context, app: &mut App, t: f64, name: &str) {
        let r: Rect = ctx.data(|d| d.get_temp(egui::Id::unique(("library_item", name.to_string())))).unwrap_or_else(|| panic!("{name} is not on screen"));
        // The lower part may be cut by the end of the page.
        let q = r.min + vec2(40.0, 40.0);
        frame(ctx, app, t, vec![egui::Event::PointerMoved(q)]);
        frame(ctx, app, t + 0.02, vec![button(q, true)]);
        frame(ctx, app, t + 0.04, vec![button(q, false)]);
    }

    #[test]
    fn architectures_have_their_usual_names() {
        let _alone = LANGUAGE.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
        lang::set(Lang::Fr);
        for (file, want) in [
            ("single_cylinder_4t_si_ducts", "Monocylindre"),
            ("inline2_4t_si", "Bicylindre en ligne"),
            ("v2_4t_si", "Bicylindre en V 90°"),
            ("flat2_4t_si", "Flat-twin"),
            ("inline4_4t_si", "4 en ligne"),
            ("flat4_4t_si", "Flat-4"),
            ("v6_4t_si", "V6 60°"),
            ("v8_4t_si", "V8 90°"),
        ] {
            assert_eq!(title(&crate::host::load_config(&preset(&format!("{file}.toml"))).unwrap()), want);
        }
    }

    #[test]
    fn the_catalogue_reads_every_preset_and_sorts_and_filters() {
        let _alone = LANGUAGE.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
        lang::set(Lang::Fr);
        let mut lib = Library { tab: Tab::Shipped, ..Library::default() };
        lib.load();
        assert!(lib.entries.len() >= 15);
        for e in &lib.entries {
            assert!(e.cfg.is_ok(), "{}: {:?}", e.path, e.cfg.as_ref().err());
        }
        let files = |lib: &Library, p: LibraryPrefs| lib.shown(&p, &[]).into_iter().map(|i| file_name(&lib.entries[i].path)).collect::<Vec<_>>();
        let p = LibraryPrefs::default();
        let all = files(&lib, p);
        assert!(all[0].starts_with("single") && all.last().unwrap().starts_with("flat4"), "{all:?}");
        for s in Sort::COLUMNS {
            for descending in [false, true] {
                assert_eq!(files(&lib, LibraryPrefs { sort: s, descending, ..p }).len(), all.len());
            }
        }
        assert_eq!(files(&lib, LibraryPrefs { sort: Sort::Displacement, descending: true, ..p })[0], "v12_4t_si.toml");
        lib.filter.toggle(Facet::Layout, 3);
        assert_eq!(files(&lib, p), ["flat2_4t_si.toml", "flat4_4t_si.toml"]);
        // Two values of a facet add up, two facets restrict each other.
        lib.filter.toggle(Facet::Layout, 2);
        lib.filter.toggle(Facet::Cylinders, 1);
        assert_eq!(files(&lib, p), ["v2_4t_si.toml", "flat2_4t_si.toml"]);
        lib.filter = Filter::default();
        lib.filter.toggle(Facet::Ignition, 1);
        assert_eq!(files(&lib, p), ["single_cylinder_4t_diesel.toml"]);
        lib.filter = Filter { favourites: true, ..Filter::default() };
        assert!(files(&lib, p).is_empty());
        lib.filter = Filter::default();
        // Every engine has a value with a name.
        for f in Facet::ALL {
            assert!(lib.entries.iter().all(|e| f.value(e.cfg.as_ref().unwrap()) < f.values().len()), "{f:?}");
        }
        lib.search = "turbo ligne".into();
        assert_eq!(files(&lib, p), ["inline4_4t_si_turbo.toml"]);
    }

    /// Every display of every engine, wide or narrow: no text leaves its frame.
    #[test]
    fn texts_stay_inside_their_item() {
        let _alone = LANGUAGE.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
        lang::set(Lang::Fr);
        let ctx = egui::Context::default();
        crate::theme::apply(&ctx, &Default::default());
        let _ = crate::tests::run_ui(&ctx, Default::default(), |_| {});
        let mut entries = shipped();
        entries.push(Entry { mine: false, path: "broken.toml".into(), id: PathBuf::new(), cfg: Err("key 'geometry.bore': unit missing, a rather long message".into()) });
        for (view, sizes) in [(View::Tiles, [(236.0, 214.0), (400.0, 214.0)]), (View::SmallTiles, [(132.0, 122.0), (200.0, 122.0)]), (View::List, [(330.0, 60.0), (1000.0, 60.0)]), (View::Table, [(420.0, 30.0), (1000.0, 30.0)])] {
            for (w, h) in sizes {
                for e in &entries {
                    let r = Rect::from_min_size(pos2(20.0, 20.0), vec2(w, h));
                    let st = State { selected: true, current: true, hovered: false, odd: true };
                    let out = crate::tests::run_ui(&ctx, Default::default(), |ui| {
                        item(ui.painter(), r, e, &mut Art { drawings: &Drawings::new(), live: None, active: true, preview: false }, view, &st);
                    });
                    for s in &out.shapes {
                        if let egui::Shape::Text(t) = &s.shape {
                            let b = Rect::from_min_size(t.pos, t.galley.size());
                            assert!(r.expand(0.5).contains_rect(b), "{view:?} {w}: '{}' {b:?} outside {r:?}", t.galley.text());
                        }
                    }
                }
            }
        }
    }

    /// The engine under the pointer is the one that moves, in every display with drawings.
    #[test]
    fn the_engine_under_the_pointer_is_found() {
        let ctx = egui::Context::default();
        let mut app = app();
        let hovered = || ctx.data(|d| d.get_temp::<String>(egui::Id::unique("library_hovered")));
        for (k, view) in [View::Tiles, View::SmallTiles, View::List].into_iter().enumerate() {
            app.prefs.library.view = view;
            let t = 10.0 * k as f64;
            for i in 0..3 {
                frame(&ctx, &mut app, t + 0.1 * i as f64, vec![]);
            }
            // egui refuses a clock going backwards: each engine gets its own second.
            for (n, name) in ["inline2_4t_si.toml", "single_cylinder_4t_diesel.toml"].into_iter().enumerate() {
                let at = t + 1.0 + n as f64;
                let r: Rect = ctx.data(|d| d.get_temp(egui::Id::unique(("library_item", name.to_string())))).unwrap();
                frame(&ctx, &mut app, at, vec![egui::Event::PointerMoved(r.min + vec2(40.0, 40.0))]);
                frame(&ctx, &mut app, at + 0.1, vec![]);
                assert_eq!(hovered().as_deref(), Some(name), "{view:?}");
            }
            // Out of the list: nothing moves any more.
            ctx.data_mut(|d| d.remove::<String>(egui::Id::unique("library_hovered")));
            frame(&ctx, &mut app, t + 3.0, vec![egui::Event::PointerMoved(pos2(5.0, 5.0))]);
            frame(&ctx, &mut app, t + 3.1, vec![]);
            assert_eq!(hovered(), None);
        }
    }

    /// Without the pointer, the selected engine alone is in motion; it changes with the selection.
    #[test]
    fn the_motion_follows_the_selection() {
        let ctx = egui::Context::default();
        let mut app = app();
        for t in 0..3 {
            frame(&ctx, &mut app, 0.1 * t as f64, vec![]);
        }
        let id = egui::Id::unique("library_active");
        let mut t = 1.0;
        for name in ["inline2_4t_si.toml", "single_cylinder_4t_diesel.toml"] {
            click(&ctx, &mut app, t, name);
            frame(&ctx, &mut app, t + 0.1, vec![egui::Event::PointerMoved(pos2(5.0, 5.0))]);
            ctx.data_mut(|d| d.remove::<Vec<String>>(id));
            frame(&ctx, &mut app, t + 0.2, vec![]);
            let active = ctx.data(|d| d.get_temp::<Vec<String>>(id)).unwrap_or_default();
            assert_eq!(active, [name]);
            t += 1.0;
        }
    }

    #[test]
    fn a_click_selects_and_a_double_click_opens() {
        let ctx = egui::Context::default();
        let mut app = app();
        // The whole width: the engines clicked here are then on screen.
        app.prefs.library.filters_closed = true;
        for t in 0..3 {
            frame(&ctx, &mut app, 0.1 * t as f64, vec![]);
        }
        let (name, throttle) = (app.cfg.name.clone(), app.throttle);
        click(&ctx, &mut app, 1.0, "inline2_4t_si.toml");
        assert_eq!(app.library.selected, Some(canonical(Path::new(&preset("inline2_4t_si.toml")))));
        assert_eq!(app.cfg.name, name, "a click does not touch the running engine");
        // The arrows move the selection and leave the throttle alone.
        let key = |key, pressed| egui::Event::Key { key, physical_key: None, pressed, repeat: false, modifiers: Default::default() };
        let before = app.library.selected.clone();
        frame(&ctx, &mut app, 3.0, vec![key(Key::ArrowRight, true)]);
        frame(&ctx, &mut app, 3.1, vec![key(Key::ArrowRight, false)]);
        frame(&ctx, &mut app, 3.2, vec![key(Key::ArrowUp, true)]);
        frame(&ctx, &mut app, 3.4, vec![key(Key::ArrowUp, false)]);
        assert_ne!(app.library.selected, before);
        assert_eq!(app.throttle, throttle);
        click(&ctx, &mut app, 5.0, "v2_4t_si.toml");
        click(&ctx, &mut app, 5.1, "v2_4t_si.toml");
        assert!(app.cfg.name.starts_with("1.0 L V-twin"), "{}", app.cfg.name);
        assert_eq!(app.library.current, app.library.selected);
        // Enter opens the selection.
        click(&ctx, &mut app, 8.0, "inline2_4t_si.toml");
        frame(&ctx, &mut app, 9.0, vec![key(Key::Enter, true)]);
        assert!(app.cfg.name.starts_with("1.0 L parallel"), "{}", app.cfg.name);
    }

    /// Several values are ticked in the column, and the page follows; its button closes it.
    #[test]
    fn the_filter_column_takes_several_values() {
        let _alone = LANGUAGE.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
        lang::set(Lang::Fr);
        let ctx = egui::Context::default();
        let mut app = app();
        let mut time = 0.0;
        let mut press = |app: &mut App, start: &str| {
            let mut at = None;
            for _ in 0..3 {
                time += 0.1;
                let out = frame(&ctx, app, time, vec![]);
                at = out.shapes.iter().rev().find_map(|s| match &s.shape {
                    egui::Shape::Text(t) if t.galley.text().starts_with(start) => Some(t.pos + 0.5 * t.galley.size()),
                    _ => None,
                });
            }
            let q = at.unwrap_or_else(|| panic!("'{start}' is not on screen"));
            for (k, events) in [vec![egui::Event::PointerMoved(q)], vec![button(q, true)], vec![button(q, false)]].into_iter().enumerate() {
                frame(&ctx, app, time + 0.02 * (k + 1) as f64, events);
            }
            // Not a double click with the next one.
            time += 1.0;
        };
        press(&mut app, "2   (");
        press(&mut app, "3   (");
        assert!(app.library.filter.is_on(Facet::Cylinders, 1) && app.library.filter.is_on(Facet::Cylinders, 2));
        assert_eq!(app.library.shown(&app.prefs.library, &[]).len(), 4);
        press(&mut app, "En ligne   (");
        assert_eq!(app.library.shown(&app.prefs.library, &[]).len(), 2);
        assert_eq!(app.library.filter.count(), 3);
        press(&mut app, &format!("{} Filtres (3)", ic::FUNNEL));
        assert!(app.prefs.library.filters_closed);
    }

    #[test]
    fn an_unreadable_file_is_listed_with_its_error() {
        let dir = std::env::temp_dir().join(format!("pistonforge_library_test_{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        std::fs::write(dir.join("broken.toml"), "name = \"x\"\n[geometry]\nbore = 86\n").unwrap();
        let ctx = egui::Context::default();
        let mut app = app();
        let mut found = read(&dir);
        std::fs::remove_dir_all(&dir).unwrap();
        assert!(found.len() == 1 && found[0].cfg.is_err());
        let (id, path) = (found[0].id.clone(), found[0].path.clone());
        app.library.entries.append(&mut found);
        app.library.selected = Some(id);
        for view in View::ALL {
            app.prefs.library.view = view;
            for _ in 0..3 {
                frame(&ctx, &mut app, 0.0, vec![]);
            }
        }
        let name = app.cfg.name.clone();
        app.open_preset_path(&path);
        assert!(app.library.error.is_some() && app.cfg.name == name);
    }

    /// Saving a changed engine gives a file of the user, on the other page, that opens as it was; then it goes.
    #[test]
    fn an_engine_is_saved_opened_and_deleted() {
        let dir = std::env::temp_dir().join(format!("pistonforge_user_test_{}", std::process::id()));
        let ctx = egui::Context::default();
        let mut app = app();
        app.library.user_dir = Some(dir.clone());
        app.apply_param("geometry.bore", 0.0835);
        let shipped = app.library.shown(&app.prefs.library, &[]).len();
        app.ask_save();
        let Some(Dialog::Save { name, .. }) = &mut app.library.dialog else { panic!("no question") };
        *name = "Mon 4 pattes: été/2 ?".into();
        for t in 0..3 {
            frame(&ctx, &mut app, 0.1 * t as f64, vec![]);
        }
        frame(&ctx, &mut app, 0.4, vec![egui::Event::Key { key: Key::Enter, physical_key: None, pressed: true, repeat: false, modifiers: Default::default() }]);
        assert!(app.library.dialog.is_none(), "saved with Enter");
        let file = dir.join("Mon_4_pattes_été_2.engine");
        assert!(file.is_file());
        assert_eq!((app.library.tab, app.library.current.clone()), (Tab::Mine, Some(canonical(&file))));
        assert_eq!(app.library.shown(&app.prefs.library, &[]).len(), 1);
        let saved = app.cfg.clone();
        // Another engine, then this one again.
        app.open_preset_path(&preset("v2_4t_si.toml"));
        assert_eq!(app.library.tab, Tab::Mine, "loading an engine leaves the page");
        app.library.tab = Tab::Shipped;
        assert_eq!(app.library.shown(&app.prefs.library, &[]).len(), shipped);
        app.open_preset_path(&file.to_string_lossy());
        assert_eq!((app.cfg.name.as_str(), app.cfg.kin.bore), ("Mon 4 pattes: été/2 ?", saved.kin.bore));
        assert_eq!(format!("{:?}", app.cfg.ducts), format!("{:?}", saved.ducts));
        // A name already taken is not replaced by Enter.
        app.ask_save();
        for t in 0..3 {
            frame(&ctx, &mut app, 1.0 + 0.1 * t as f64, vec![]);
        }
        frame(&ctx, &mut app, 1.4, vec![egui::Event::Key { key: Key::Enter, physical_key: None, pressed: true, repeat: false, modifiers: Default::default() }]);
        assert!(app.library.dialog.is_some());
        app.library.dialog = None;
        app.library.delete(&canonical(&file)).unwrap();
        assert!(!file.exists() && app.library.current.is_none());
        frame(&ctx, &mut app, 2.0, vec![]);
        // A shipped engine cannot be deleted.
        let id = canonical(Path::new(&preset("v2_4t_si.toml")));
        app.library.delete(&id).unwrap();
        assert!(app.library.entries.iter().any(|e| e.id == id));
        std::fs::remove_dir_all(&dir).unwrap();
    }

    /// A change of an engine of the user reaches its file by itself; a shipped engine is never written.
    #[test]
    fn changes_of_an_engine_of_the_user_are_saved() {
        let dir = std::env::temp_dir().join(format!("pistonforge_autosave_{}", std::process::id()));
        let file = dir.join("Mine.engine");
        let ctx = egui::Context::default();
        let mut app = app();
        app.prefs.auto_save = Default::default();
        app.library.user_dir = Some(dir.clone());
        app.apply_param("geometry.bore", 0.0835);
        app.tick_autosave(0.0, false);
        assert!(app.autosave.is_none(), "a shipped engine");
        app.save_engine("Mine", &file, &ctx).unwrap();
        let bore = || crate::host::load_config(&file.to_string_lossy()).unwrap().kin.bore.si();
        app.apply_param("geometry.bore", 0.084);
        // Not in the middle of a gesture, and once the change has settled.
        app.tick_autosave(1.0, true);
        app.tick_autosave(2.0, false);
        assert_eq!(bore(), 0.0835);
        app.tick_autosave(3.0, false);
        assert_eq!(bore(), 0.084);
        // Another engine is opened at once: the change is not lost.
        app.apply_param("geometry.bore", 0.0845);
        app.open_preset_path(&preset("v2_4t_si.toml"));
        assert_eq!(bore(), 0.0845);
        // Turned off, the file is left as it is.
        app.open_preset_path(&file.to_string_lossy());
        app.prefs.auto_save.0 = false;
        app.apply_param("geometry.bore", 0.085);
        app.open_preset_path(&preset("v2_4t_si.toml"));
        assert_eq!(bore(), 0.0845);
        // A deleted file stays deleted.
        app.prefs.auto_save.0 = true;
        app.open_preset_path(&file.to_string_lossy());
        app.apply_param("geometry.bore", 0.085);
        std::fs::remove_file(&file).unwrap();
        app.autosave_now();
        assert!(!file.exists());
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn an_exported_engine_is_imported_as_it_was_and_replaces_none() {
        let dir = std::env::temp_dir().join(format!("pistonforge_exchange_{}", std::process::id()));
        let ctx = egui::Context::default();
        let mut app = app();
        app.library.user_dir = Some(dir.join("mine"));
        app.apply_param("geometry.bore", 0.0835);
        let current = app.library.current.clone();
        let text = app.export_text(&preset("inline4_4t_si.toml"), true).unwrap();
        let out = dir.join("Mon moteur.engine");
        write_whole(&out, &text).unwrap();
        let broken = dir.join("broken.engine");
        std::fs::write(&broken, "name = 1").unwrap();
        app.library.tab = Tab::Shipped;
        app.library.import(&[out.clone(), broken, out], &ctx);
        assert!(app.library.error.as_ref().is_some_and(|e| e.starts_with("broken.engine")), "{:?}", app.library.error);
        assert_eq!((app.library.tab, app.library.current.clone()), (Tab::Mine, current));
        let files = ["Mon_moteur.engine", "Mon_moteur_2.engine"];
        let made: Vec<bool> = files.iter().map(|f| dir.join("mine").join(f).is_file()).collect();
        assert_eq!(made, [true, true], "{:?}", std::fs::read_dir(dir.join("mine")).unwrap().collect::<Vec<_>>());
        app.open_preset_path(&dir.join("mine").join(files[1]).to_string_lossy());
        assert_eq!(app.cfg.kin.bore.si(), 0.0835);
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn engines_of_earlier_versions_are_read_and_not_doubled() {
        let dir = std::env::temp_dir().join(format!("pistonforge_former_{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        std::fs::copy(crate::host::presets_dir().join("v2_4t_si.toml"), dir.join("Old.toml")).unwrap();
        assert!(read(&dir).iter().any(|e| e.cfg.is_ok()));
        assert_eq!(path_in(&dir, "Old"), Some(dir.join("Old.toml")));
        assert_eq!(path_in(&dir, "New"), Some(dir.join("New.engine")));
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn a_new_engine_is_created_saved_and_started() {
        let (ctx, mut app) = (egui::Context::default(), app());
        let dir = std::env::temp_dir().join(format!("pistonforge_new_engine_{}", std::process::id()));
        app.library.user_dir = Some(dir.clone());
        app.ask_new();
        // The question draws itself.
        for t in 0..3 {
            frame(&ctx, &mut app, 0.1 * t as f64, vec![]);
        }
        let Some(Dialog::New { spec, name, .. }) = app.library.dialog.take() else { panic!("no question") };
        let spec = NewEngine { cylinders: 3, bore: 0.075, ..spec };
        let file = dir.join(file_for(&name).unwrap());
        app.create_engine(&spec, &name, &file, &ctx).unwrap();
        assert!(file.is_file());
        assert_eq!((app.cfg.name.as_str(), app.cfg.cylinders.len(), app.library.tab), (name.as_str(), 3, Tab::Mine));
        assert!(app.settings_error.is_none());
        // The name is taken now: the next question proposes another one.
        app.ask_new();
        let Some(Dialog::New { name: next, .. }) = &app.library.dialog else { panic!("no question") };
        assert_ne!(*next, name);
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn favourites_of_shipped_files_follow_the_built_in_engines() {
        let user = Path::new("home").join("presets");
        let kept = [user.join("v2_4t_si.toml"), Path::new("app").join("presets").join("other.toml"), Path::new("else").join("v2_4t_si.toml")];
        let mut favorites: Vec<String> = kept.iter().map(|p| p.to_string_lossy().into_owned()).collect();
        favorites.push(Path::new("app").join("presets").join("v2_4t_si.toml").to_string_lossy().into_owned());
        let before = favorites.clone();
        adopt_former_favourites(&mut favorites, Some(&user));
        assert_eq!(favorites[..3], before[..3]);
        assert_eq!(favorites[3], crate::host::builtin_path("v2_4t_si"));
    }

    #[test]
    fn older_preferences_open_the_large_tiles() {
        let old: crate::Prefs = serde_json::from_str(r#"{"favorites":["a.toml"]}"#).unwrap();
        assert_eq!((old.library, old.favorites.len()), (LibraryPrefs::default(), 1));
    }
}
