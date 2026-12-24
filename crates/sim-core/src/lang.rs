//! Language of the texts shown to the user. Both versions stand side by side in the source
//! ([`t!`](crate::t), [`tf!`](crate::tf)), so none can be missing, and the choice acts at once.
//!
//! The language is one setting of the whole process. It only changes texts: identifiers, preset
//! files and results do not depend on it.

use std::sync::atomic::{AtomicU8, Ordering};

/// Language of the interface.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Lang {
    /// French.
    Fr,
    /// English.
    En,
}

static CURRENT: AtomicU8 = AtomicU8::new(0);

impl Lang {
    /// All, for a menu.
    pub const ALL: [Lang; 2] = [Lang::Fr, Lang::En];

    /// Name in its own language.
    pub fn name(self) -> &'static str {
        match self {
            Lang::Fr => "Français",
            Lang::En => "English",
        }
    }

    /// Code used in files (ISO 639-1).
    pub fn code(self) -> &'static str {
        match self {
            Lang::Fr => "fr",
            Lang::En => "en",
        }
    }

    /// Language of a code or locale name (`fr`, `en-GB`, `fr_FR.UTF-8`…): French for French,
    /// English for any other language.
    pub fn from_code(code: &str) -> Lang {
        if code.get(..2).is_some_and(|c| c.eq_ignore_ascii_case("fr")) { Lang::Fr } else { Lang::En }
    }

    /// Current language (French until [`set`]).
    pub fn current() -> Lang {
        if CURRENT.load(Ordering::Relaxed) == 0 { Lang::Fr } else { Lang::En }
    }
}

/// Changes the language of the process.
pub fn set(l: Lang) {
    CURRENT.store(l as u8, Ordering::Relaxed);
}

/// Text of a table entry `[French, English]`.
pub fn pick(pair: [&'static str; 2]) -> &'static str {
    pair[Lang::current() as usize]
}

/// `t!("français", "english")`: the text in the current language.
#[macro_export]
macro_rules! t {
    ($fr:expr, $en:expr $(,)?) => {
        match $crate::lang::Lang::current() {
            $crate::lang::Lang::Fr => $fr,
            $crate::lang::Lang::En => $en,
        }
    };
}

/// `tf!("{} pièces", "{} parts", n)`: [`format!`] with the pattern of the current language.
#[macro_export]
macro_rules! tf {
    ($fr:literal, $en:literal $(, $($arg:tt)*)?) => {
        match $crate::lang::Lang::current() {
            $crate::lang::Lang::Fr => format!($fr $(, $($arg)*)?),
            $crate::lang::Lang::En => format!($en $(, $($arg)*)?),
        }
    };
}

#[cfg(test)]
mod tests {
    use super::Lang;

    #[test]
    fn locale_names_give_a_language() {
        for (code, l) in [("fr", Lang::Fr), ("fr-CA", Lang::Fr), ("FR_fr.UTF-8", Lang::Fr), ("en-GB", Lang::En), ("de", Lang::En), ("", Lang::En), ("é", Lang::En)] {
            assert_eq!(Lang::from_code(code), l, "{code}");
        }
        assert_eq!(Lang::ALL.map(|l| Lang::from_code(l.code())), Lang::ALL);
    }
}
