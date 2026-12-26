# PistonForge

## Interface texts: every language, always

Every text a user can see (labels, tooltips, error messages, menu entries, names of choices) goes through
`t!("English")`, `tf!("{n} parts", …)` (a format pattern) or `tl!("English")` (a constant table read with
`lang::pick`). Never write such a text as a bare string literal.

The literal in the code is the key. A new or changed text needs its entry in **all nine** files of `locales/`
(fr, en, de, es, it, pt, ro, nl, pl), with the same format placeholders: the build fails without it. Write real
translations, never a copy of the English to make the build pass, and remove the entries no longer used.
When one English word has two meanings, make two keys (`"Stop (cancel)"`) and give the word shown in
`en.toml`. `cargo test -p i18n` lists what is missing or unused. Details: `docs/ARCHITECTURE.md` §33.4.

## Releases and web site

Each version has its entry at the top of `releases.json` (French and English: a one-line `summary`, `added`,
`improved`), written for users, short, before its tag `vX.Y.Z` is made. The tag builds the archives on GitHub
and updates the web site (`../PistonForge-Site`, `tools/hooks/pre-push`).
