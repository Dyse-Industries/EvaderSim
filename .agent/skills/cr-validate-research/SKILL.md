---
name: cr-validate-research
description: >
  Validate a research pair (documentation/<project>/research/<slug>.json
  plus <slug>.bib) against /Users/mitchelldscott/Desktop/evasive-rc-system/.agent/cr-core/research.schema.json. Use after
  writing or reviewing research, before /cr-research handoff, and during
  /cr-review of the research phase. Checks extra keys, bibliographic fields in
  JSON, bib_key bidirectional sync, and required BibTeX fields by worktype.
  Fail closed; do not invent missing fields.
allowed-tools: Bash Read Glob
---

# cr-validate-research

Mechanical checker for the quotes/bib split. Canonical schema path:
`/Users/mitchelldscott/Desktop/evasive-rc-system/.agent/cr-core/research.schema.json`. Path shapes: `GEMINI.md`.

## Hard rules

- Run the bundled script. Do not “validate by inspection” and skip it.
- Fail closed: if the script exits non-zero, do not treat the pair as done.
- Do not invent `author`, `title`, `year`, `doi`, `url`, or other bib fields to make the checker pass.
- Do not paraphrase quotes, add JSON keys, or write conclusions into either file in order to satisfy the schema.

## Run

From the repository root (or pass absolute paths):

```bash
python3 /Users/mitchelldscott/Desktop/evasive-rc-system/.agent/skills/cr-validate-research/scripts/validate.py \
  documentation/<project>/research/<slug>.json
```

The `.bib` defaults to the same stem. Override with a second argument. Schema
defaults to `/Users/mitchelldscott/Desktop/evasive-rc-system/.agent/cr-core/research.schema.json` (`--schema` to override).

Exit 0 = pass. Exit 1 = errors (and optional warnings still printed).

## What the script checks

1. JSON parses and matches the schema: required keys only, no extras, types, enums (`source_type` primary/secondary; query `status` `open`/`resolved`).
2. No bibliographic field names as JSON keys (`author`, `title`, `year`, `doi`, `url`, …).
3. `<slug>.bib` exists when JSON exists (missing bib is an error).
4. Every evidence `bib_key` has a BibTeX entry; every BibTeX entry is referenced by at least one quote.
5. Every entry has `citeauthor`, `worktype`, `author`, `title`, `year`.
6. `worktype` is one of: `journal`, `conference`, `book`, `techreport`, `website`, `software`, `repository`.
7. `website` / `software` / `repository` require `url` and `urldate`.
8. `journal` / `conference` / `book` / `techreport` require `doi` or `pages` or `url` (otherwise error).

## After the run

- **Pass**: continue the current command’s handoff.
- **Fail**: list the script’s errors in the handoff. Fix only real defects (wrong keys, missing `bib_key` links, empty required fields that are knowable from the source). Leave unknown bib fields omitted; keep paywalled queries `"open"`.

Used by `/cr-research` before handoff and `/cr-review … research`.
