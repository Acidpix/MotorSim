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

## Working rules

- Before coding, locate the files involved with a targeted search. Do not read the whole repository.
- Announce a plan of at most 10 lines, then carry on without waiting, unless a choice is irreversible
  or changes the expected behaviour.
- Find the cause of a bug before fixing it. No workaround that hides the symptom.
- Change only what is asked. Report anything else without touching it.
- Reuse existing components before creating new ones.
- Projects and engines already registered must always open.
- The official website is the reference for the art direction.
- Handle items one at a time. Build and test after each one, with one commit per item.
  Exception: for a purely aesthetic change, or when a test is not necessary, this can be skipped.
- End with a short summary: what is done, what is not, and what the user must check by hand.
