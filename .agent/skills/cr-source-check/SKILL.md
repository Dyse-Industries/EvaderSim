---
name: cr-source-check
description: >
  Complain when an openly available datasheet, user manual or specification that
  a research .bib references has no local copy in the research
  directory. Use at the end of /cr-research, before writing or reviewing a
  design, and before /cr-implement. Runs a script; never fetches or invents
  the document.
allowed-tools: Bash Read Glob
---

# cr-source-check

Local copies are the evidence behind register maps, pin tables, timing limits and
protocol rules. A design or implementation that leans on a document nobody can
open is unverifiable.

## Run

```bash
python3 /Users/mitchelldscott/Desktop/evasive-rc-system/.agent/skills/cr-source-check/scripts/check_sources.py documentation/<project>/research/<slug>.bib \
  [--shared documentation/research] [--json]
```

Pass every `.bib` the work touches (the slug's own plus any listed in
`prior_research_files`). Exit 0: nothing missing. Exit 1: complaint. Exit 2: bad
input.

## What counts

- **Referenced**: a `.bib` entry (every entry is quoted in the JSON; see
  `cr-validate-research`).
- **Datasheet, manual or specification**: `doctype = {datasheet|manual|spec}` on
  the entry, else a keyword match on `title`, `note` or `howpublished` (journal
  and conference papers are skipped). `doctype = {other}` excludes an entry.
- **Open**: the entry has a `url` and no `access = {restricted}`. Paywalled or
  restricted documents never trigger a complaint.
- **Available**: a non-empty `<bib_key>.<ext>` (not `.json` or `.bib`), a
  non-empty `<bib_key>/` directory, or the path in the entry's `file` field,
  beside the `.bib` or in `--shared`.

`doctype`, `access` and `file` are optional extra `.bib` fields. The validator
tolerates them.

## Complain

If the script exits 1, put this at the top of the handoff, before any summary:

> Missing local copy of N open source document(s): `<kind> <bib_key>`, title,
> URL (one line each). Save each beside `<slug>.bib` as `<bib_key>.<ext>`.

Then continue the current command. The complaint does not block a phase. Do not
download the file, do not pretend it was read, and do not quote from it until a
copy exists. Offer to fetch it only if the user asks.

## Boundaries

Research files are internal and untracked. Never mention a local copy's path or
the check in a design doc, code or comment. The complaint lives in chat only.
