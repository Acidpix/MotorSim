//! Settings reference of the web site, from the parameter registry.
//!
//! `cargo run -p sim-core --example param_reference -- <folder>` writes `params.fr.json` and `params.en.json`:
//! every setting of every supplied engine, and of the engines made from them by changing one choice (direct
//! injection, carburettor…). The settings repeated for each pipe, cylinder or plug are listed once.

use sim_core::engine::EngineConfig;
use sim_core::lang::{self, Lang};
use sim_core::params::{self, ApplyKind, ParamSpec};

/// Engine whose values are given as examples.
const EXAMPLE: &str = "inline4_4t_si.toml";

/// Texts of the web page alone: French and English, outside the tables of the application.
fn say(fr: &'static str, en: &'static str) -> &'static str {
    if Lang::current() == Lang::Fr { fr } else { en }
}

struct Row {
    key: String,
    group: &'static str,
    label: String,
    unit: &'static str,
    min: f64,
    max: f64,
    integer: bool,
    choices: Vec<&'static str>,
    helps: Vec<String>,
    apply: ApplyKind,
    example: Option<f64>,
}

/// Identifier with the name of the element (pipe, plug, cylinder…) replaced by `*`, and that name.
fn generic(id: &str) -> (String, Option<String>) {
    let mut parts: Vec<&str> = id.split('.').collect();
    let named = ["pipe", "volume", "silencer", "throttle", "filter", "turbo", "valve", "orifice"];
    let at = parts.iter().position(|s| s.parse::<usize>().is_ok()).or_else(|| (parts.len() > 2 && named.contains(&parts[0])).then_some(1));
    let Some(at) = at else { return (id.to_string(), None) };
    let name = parts[at].to_string();
    parts[at] = "*";
    (parts.join("."), Some(name))
}

/// Label without the name of the element.
fn generic_label(label: &str, name: &str) -> String {
    let text = if name.parse::<usize>().is_ok() {
        label.replace(&format!(" {name}"), "")
    } else if label.starts_with(name) {
        label.split_once(':').map_or(label, |(_, rest)| rest.trim()).to_string()
    } else {
        label.replace(&format!(" ({name})"), "").replace(name, "…")
    };
    let mut c = text.chars();
    c.next().map(|f| f.to_uppercase().chain(c).collect()).unwrap_or_default()
}

fn add(rows: &mut Vec<Row>, cfg: &EngineConfig, spec: &ParamSpec, example: bool, after: &mut usize) {
    let (key, name) = generic(&spec.id);
    let (min, max) = (spec.to_display(spec.min), spec.to_display(spec.max));
    let value = example.then(|| params::get(cfg, &spec.id)).flatten().map(|v| spec.to_display(v));
    let at = match rows.iter().position(|r| r.key == key) {
        Some(at) => at,
        None => {
            let label = name.as_deref().map_or_else(|| spec.label.clone(), |n| generic_label(&spec.label, n));
            // Kept in the order of the registry: after the setting met just before.
            let at = (*after).min(rows.len());
            rows.insert(at, Row { key, group: spec.group, label, unit: spec.unit, min, max, integer: spec.integer, choices: Vec::new(), helps: Vec::new(), apply: spec.apply, example: None });
            at
        }
    };
    let row = &mut rows[at];
    row.min = row.min.min(min);
    row.max = row.max.max(max);
    for c in &spec.choices {
        if !row.choices.contains(c) {
            row.choices.push(c);
        }
    }
    if !row.helps.contains(&spec.tooltip) {
        row.helps.push(spec.tooltip.clone());
    }
    row.example = row.example.or(value);
    *after = at + 1;
}

fn collect(rows: &mut Vec<Row>, cfg: &EngineConfig, example: bool) {
    let mut after = 0;
    for spec in params::registry(cfg) {
        add(rows, cfg, &spec, example, &mut after);
    }
}

fn number(v: f64) -> String {
    let digits = if v.abs() >= 100.0 { 0 } else if v.abs() >= 10.0 { 1 } else { 3 };
    let mut s = format!("{v:.digits$}");
    if s.contains('.') {
        s = s.trim_end_matches('0').trim_end_matches('.').to_string();
    }
    if s == "-0" {
        s = "0".into();
    }
    if Lang::current() == Lang::Fr { s.replace('.', ",") } else { s }
}

fn with_unit(text: String, unit: &str) -> String {
    match unit {
        "" => text,
        "°" => format!("{text}°"),
        u if u.starts_with('°') && u != "°C" => format!("{text} {u}"),
        u => format!("{text} {u}"),
    }
}

/// Bounds that depend on the engine, said in words.
fn range(r: &Row) -> String {
    if r.key.starts_with("plug.*.") || r.key.starts_with("injector.") {
        return say("± la moitié de l’alésage", "± half the bore").into();
    }
    if r.key == "chamber.dome_height" {
        return say("0 à la hauteur du toit de la chambre", "0 to the height of the chamber roof").into();
    }
    if !r.choices.is_empty() {
        return r.choices.join(" · ");
    }
    if r.integer && r.min == 0.0 && r.max == 1.0 {
        return "0 / 1".into();
    }
    with_unit(format!("{} – {}", number(r.min), number(r.max)), r.unit)
}

/// Help without the references to the architecture document, which the site does not show.
fn plain(help: &str) -> String {
    let mut s = help.to_string();
    while let Some(a) = s.find(" (architecture §") {
        let Some(n) = s[a..].find(')') else { break };
        s.replace_range(a..=a + n, "");
    }
    s
}

fn quote(s: &str) -> String {
    let mut out = String::from("\"");
    for c in s.chars() {
        match c {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            c if c.is_control() => {}
            c => out.push(c),
        }
    }
    out.push('"');
    out
}

fn main() {
    let folder = std::path::PathBuf::from(std::env::args().nth(1).expect("output folder"));
    let presets = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../presets");
    let mut files: Vec<_> = std::fs::read_dir(&presets).expect("presets").map(|e| e.unwrap().path()).filter(|p| p.extension().is_some_and(|x| x == "toml")).collect();
    // The example engine first: it sets the order of the settings.
    files.sort_by_key(|p| (p.file_name().is_none_or(|n| n != EXAMPLE), p.clone()));
    for l in [Lang::Fr, Lang::En] {
        lang::set(l);
        let mut rows = Vec::new();
        for file in &files {
            let cfg = EngineConfig::load(file).unwrap_or_else(|e| panic!("{}: {e}", file.display()));
            collect(&mut rows, &cfg, file.file_name().is_some_and(|n| n == EXAMPLE));
            for spec in params::registry(&cfg).iter().filter(|s| !s.choices.is_empty() || s.id == "simulation.precision") {
                for k in 0..=(spec.max - spec.min) as usize {
                    let mut other = cfg.clone();
                    if params::set(&mut other, &spec.id, spec.min + k as f64).is_ok() {
                        collect(&mut rows, &other, false);
                    }
                }
            }
        }
        let mut out = String::from("[\n");
        for (i, r) in rows.iter().enumerate() {
            let apply = match r.apply {
                ApplyKind::Hot => say("appliqué aussitôt", "applied at once"),
                ApplyKind::Rebuild => say("reconstruit le moteur", "rebuilds the engine"),
            };
            let example = r.example.map(|v| match r.choices.get((v - r.min).round() as usize) {
                Some(c) => c.to_string(),
                None => with_unit(number(v), r.unit),
            });
            out.push_str(&format!(
                "{{\"id\":{},\"group\":{},\"title\":{},\"label\":{},\"range\":{},\"apply\":{},\"example\":{},\"help\":[{}]}}{}\n",
                quote(&r.key),
                quote(r.group),
                quote(params::group_label(r.group)),
                quote(&r.label),
                quote(&range(r)),
                quote(apply),
                example.map_or("null".into(), |e| quote(&e)),
                r.helps.iter().map(|h| quote(&plain(h))).collect::<Vec<_>>().join(","),
                if i + 1 < rows.len() { "," } else { "" },
            ));
        }
        out.push_str("]\n");
        let path = folder.join(format!("params.{}.json", l.code()));
        std::fs::write(&path, out).expect("write");
        println!("{}: {} settings", path.display(), rows.len());
    }
}
