//! `t!`, `tf!` and `tl!`: a text in every language of the interface.
//!
//! The source holds the key, in English; the text of every language, French and English included,
//! is in `locales/<code>.toml` at the workspace root. A text missing from one of them is a compile
//! error, so the application cannot be built partly translated. `cargo test -p i18n` lists the
//! missing and the unused entries.
//!
//! When one English word has several meanings, the key says which one (`"Stop (cancel)"`) and
//! `en.toml` gives the word shown.

use std::collections::HashMap;
use std::path::PathBuf;
use std::sync::{Arc, Mutex};
use std::time::SystemTime;

use proc_macro2::{Span, TokenStream};
use quote::quote;
use syn::parse::{ParseStream, Parser};
use syn::{LitStr, Token};

#[cfg(test)]
mod check;

/// Code of each catalog and variant of `sim_core::lang::Lang`, in the order of the variants.
const CATALOGS: [(&str, &str); 9] = [("fr", "Fr"), ("en", "En"), ("de", "De"), ("es", "Es"), ("it", "It"), ("pt", "Pt"), ("ro", "Ro"), ("nl", "Nl"), ("pl", "Pl")];

fn locales_dir() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../locales")
}

type Catalog = Arc<HashMap<String, String>>;

/// The catalog of a language, read again when its file changes (the macro server of an editor
/// lives longer than one build).
fn catalog(code: &str) -> Result<Catalog, String> {
    static CACHE: Mutex<Option<HashMap<String, (SystemTime, Catalog)>>> = Mutex::new(None);
    let path = locales_dir().join(format!("{code}.toml"));
    let fail = |e: &dyn std::fmt::Display| format!("locales/{code}.toml: {e}");
    let stamp = std::fs::metadata(&path).and_then(|m| m.modified()).map_err(|e| fail(&e))?;
    let mut cache = CACHE.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
    let cache = cache.get_or_insert_default();
    if let Some((t, c)) = cache.get(code)
        && *t == stamp
    {
        return Ok(c.clone());
    }
    let text = std::fs::read_to_string(&path).map_err(|e| fail(&e))?;
    let c: Catalog = Arc::new(toml::from_str(&text).map_err(|e| fail(&e))?);
    cache.insert(code.to_owned(), (stamp, c.clone()));
    Ok(c)
}

/// The literals of one text, in the order of `Lang`, and the arguments that follow.
struct Text {
    literals: Vec<LitStr>,
    variants: Vec<syn::Ident>,
    args: TokenStream,
}

fn parse(input: TokenStream) -> syn::Result<Text> {
    let (key, args) = (|s: ParseStream| {
        let key: LitStr = s.parse()?;
        s.parse::<Option<Token![,]>>()?;
        Ok((key, s.parse::<TokenStream>()?))
    })
    .parse2(input)?;
    let name = key.value();
    let mut literals = Vec::new();
    let mut variants = Vec::new();
    let mut missing = Vec::new();
    for (code, variant) in CATALOGS {
        match catalog(code).map_err(|e| syn::Error::new(key.span(), e))?.get(&name) {
            // Same span as the key: `{name}` captures the caller's variables.
            Some(text) => literals.push(LitStr::new(text, key.span())),
            None => missing.push(code),
        }
        variants.push(syn::Ident::new(variant, Span::call_site()));
    }
    if !missing.is_empty() {
        let list = missing.join(", ");
        return Err(syn::Error::new(key.span(), format!("not translated in locales/{{{list}}}.toml: {name:?}")));
    }
    Ok(Text { literals, variants, args })
}

/// A text that takes no argument.
fn alone(text: Text) -> syn::Result<Text> {
    match text.args.clone().into_iter().next() {
        Some(extra) => Err(syn::Error::new(extra.span(), "one text only: the translations go in locales/*.toml")),
        None => Ok(text),
    }
}

fn expand(text: syn::Result<Text>, f: impl FnOnce(Text) -> TokenStream) -> proc_macro::TokenStream {
    text.map(f).unwrap_or_else(syn::Error::into_compile_error).into()
}

/// `t!("English")`: the text in the current language.
#[proc_macro]
pub fn t(input: proc_macro::TokenStream) -> proc_macro::TokenStream {
    expand(parse(input.into()).and_then(alone), |Text { literals, variants, .. }| {
        quote!(match ::sim_core::lang::Lang::current() { #(::sim_core::lang::Lang::#variants => #literals,)* })
    })
}

/// `tf!("{} parts", n)`: [`format!`] with the pattern of the current language.
#[proc_macro]
pub fn tf(input: proc_macro::TokenStream) -> proc_macro::TokenStream {
    expand(parse(input.into()), |Text { literals, variants, args }| {
        quote!(match ::sim_core::lang::Lang::current() { #(::sim_core::lang::Lang::#variants => ::std::format!(#literals, #args),)* })
    })
}

/// `tl!("English")`: every language, for a constant table read with `lang::pick`.
#[proc_macro]
pub fn tl(input: proc_macro::TokenStream) -> proc_macro::TokenStream {
    expand(parse(input.into()).and_then(alone), |Text { literals, .. }| quote!([#(#literals),*]))
}
