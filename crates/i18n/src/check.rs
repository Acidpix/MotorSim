//! Reads the texts from the sources of the workspace and compares them with the catalogs.

use std::collections::BTreeSet;
use std::path::Path;

use proc_macro2::{TokenStream, TokenTree};
use syn::LitStr;

/// The texts of the sources, by their keys.
type Keys = BTreeSet<String>;

fn literal(t: Option<&TokenTree>) -> Option<String> {
    match t? {
        TokenTree::Literal(l) => syn::parse_str::<LitStr>(&l.to_string()).ok().map(|l| l.value()),
        // A literal handed through a `macro_rules` comes in an invisible group.
        TokenTree::Group(g) => literal(g.stream().into_iter().next().as_ref()),
        _ => None,
    }
}

fn walk(tokens: TokenStream, keys: &mut Keys) {
    let v: Vec<TokenTree> = tokens.into_iter().collect();
    for (i, t) in v.iter().enumerate() {
        if let TokenTree::Group(g) = t {
            walk(g.stream(), keys);
        }
        let TokenTree::Ident(name) = t else { continue };
        let (Some(TokenTree::Punct(bang)), Some(TokenTree::Group(g))) = (v.get(i + 1), v.get(i + 2)) else { continue };
        if bang.as_char() != '!' || !["t", "tf", "tl"].contains(&name.to_string().as_str()) {
            continue;
        }
        let args: Vec<TokenTree> = g.stream().into_iter().collect();
        if let Some(key) = literal(args.first()) {
            keys.insert(key);
        }
    }
}

fn sources(dir: &Path, keys: &mut Keys) {
    for e in std::fs::read_dir(dir).unwrap() {
        let path = e.unwrap().path();
        if path.is_dir() {
            if !path.ends_with("target") && !path.ends_with("i18n") {
                sources(&path, keys);
            }
        } else if path.extension().is_some_and(|x| x == "rs") {
            let text = std::fs::read_to_string(&path).unwrap();
            let tokens: TokenStream = text.parse().unwrap_or_else(|e| panic!("{}: {e}", path.display()));
            walk(tokens, keys);
        }
    }
}

/// The format placeholders of a pattern: the positional ones in order, the named ones sorted.
fn placeholders(s: &str) -> Vec<String> {
    let mut out = Vec::new();
    let mut rest = s.replace("{{", "").replace("}}", "");
    while let Some(a) = rest.find('{') {
        let Some(b) = rest[a..].find('}') else { break };
        out.push(rest[a..a + b + 1].to_owned());
        rest = rest[a + b + 1..].to_owned();
    }
    // A stable sort keeps the order of the positional ones, which all have an empty name.
    out.sort_by_key(|p| p[1..p.len() - 1].split(':').next().unwrap_or_default().to_owned());
    out
}

#[test]
fn every_text_is_translated_in_every_catalog() {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let mut keys = Keys::new();
    sources(&root.join("crates"), &mut keys);
    assert!(keys.len() > 500, "the scan of the sources found only {} texts", keys.len());
    let mut errors = Vec::new();
    for (code, _) in crate::CATALOGS {
        let c = crate::catalog(code).unwrap_or_else(|e| {
            errors.push(e);
            Default::default()
        });
        for en in &keys {
            match c.get(en) {
                None => errors.push(format!("{code}: missing {en:?}")),
                Some(t) if placeholders(t) != placeholders(en) => errors.push(format!("{code}: other placeholders than {en:?}: {t:?}")),
                Some(t) if t.trim().is_empty() && !en.trim().is_empty() => errors.push(format!("{code}: empty {en:?}")),
                Some(_) => {}
            }
        }
        errors.extend(c.keys().filter(|k| !keys.contains(*k)).map(|k| format!("{code}: unused {k:?}")));
    }
    assert!(errors.is_empty(), "{} errors:\n{}", errors.len(), errors.iter().take(60).cloned().collect::<Vec<_>>().join("\n"));
}
