//! Language of the texts shown to the user. The source holds each text in English
//! ([`t!`](crate::t), [`tf!`](crate::tf), [`tl!`](crate::tl)), as the key of its entry in
//! `locales/<code>.toml`, French and English included. A missing translation does not compile, and
//! the choice acts at once.
//!
//! The language is one setting of the whole process. It only changes texts: identifiers, preset
//! files and results do not depend on it.

use std::sync::atomic::{AtomicU8, Ordering};

pub use i18n::{t, tf, tl};

/// Language of the interface.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Lang {
    /// French.
    Fr,
    /// English.
    En,
    /// German.
    De,
    /// Spanish.
    Es,
    /// Italian.
    It,
    /// Portuguese (European).
    Pt,
    /// Romanian.
    Ro,
    /// Dutch.
    Nl,
    /// Polish.
    Pl,
}

static CURRENT: AtomicU8 = AtomicU8::new(Lang::En as u8);

impl Lang {
    /// Number of languages.
    pub const COUNT: usize = 9;

    /// All, for a menu, in the order of the variants.
    pub const ALL: [Lang; Lang::COUNT] = [Lang::Fr, Lang::En, Lang::De, Lang::Es, Lang::It, Lang::Pt, Lang::Ro, Lang::Nl, Lang::Pl];

    /// Name in its own language.
    pub fn name(self) -> &'static str {
        match self {
            Lang::Fr => "Français",
            Lang::En => "English",
            Lang::De => "Deutsch",
            Lang::Es => "Español",
            Lang::It => "Italiano",
            Lang::Pt => "Português",
            Lang::Ro => "Română",
            Lang::Nl => "Nederlands",
            Lang::Pl => "Polski",
        }
    }

    /// Code used in files (ISO 639-1).
    pub fn code(self) -> &'static str {
        match self {
            Lang::Fr => "fr",
            Lang::En => "en",
            Lang::De => "de",
            Lang::Es => "es",
            Lang::It => "it",
            Lang::Pt => "pt",
            Lang::Ro => "ro",
            Lang::Nl => "nl",
            Lang::Pl => "pl",
        }
    }

    /// Language of a code or locale name (`fr`, `en-GB`, `de_AT.UTF-8`…): English for a language
    /// the application does not have.
    pub fn from_code(code: &str) -> Lang {
        let primary = code.split(['-', '_', '.', '@']).next().unwrap_or_default();
        Lang::ALL.into_iter().find(|l| l.code().eq_ignore_ascii_case(primary)).unwrap_or(Lang::En)
    }

    /// Language of a Windows language identifier: its low ten bits are the primary language.
    pub fn from_windows(id: u16) -> Lang {
        match id & 0x3FF {
            0x0C => Lang::Fr,
            0x07 => Lang::De,
            0x0A => Lang::Es,
            0x10 => Lang::It,
            0x16 => Lang::Pt,
            0x18 => Lang::Ro,
            0x13 => Lang::Nl,
            0x15 => Lang::Pl,
            _ => Lang::En,
        }
    }

    /// Current language (English until [`set`]: the application sets the user's at start).
    pub fn current() -> Lang {
        Lang::ALL[CURRENT.load(Ordering::Relaxed) as usize]
    }
}

/// Changes the language of the process.
pub fn set(l: Lang) {
    CURRENT.store(l as u8, Ordering::Relaxed);
}

/// Text of a table entry made by [`tl!`](crate::tl).
pub fn pick(texts: [&'static str; Lang::COUNT]) -> &'static str {
    texts[Lang::current() as usize]
}

#[cfg(test)]
mod tests {
    use super::Lang;

    #[test]
    fn locale_names_give_a_language() {
        for (code, l) in [("fr", Lang::Fr), ("fr-CA", Lang::Fr), ("FR_fr.UTF-8", Lang::Fr), ("en-GB", Lang::En), ("de_AT", Lang::De), ("pt-BR", Lang::Pt), ("ja", Lang::En), ("", Lang::En), ("é", Lang::En)] {
            assert_eq!(Lang::from_code(code), l, "{code}");
        }
        assert_eq!(Lang::ALL.map(|l| Lang::from_code(l.code())), Lang::ALL);
        assert_eq!(Lang::ALL.map(|l| l as usize), std::array::from_fn(|i| i));
        assert_eq!(Lang::from_windows(0x0816), Lang::Pt);
    }
}
