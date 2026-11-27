---
name: cr-resolve-topic
description: >
  Resolve a <project>/<slug> to artifact paths, design phase, and
  pipeline status. Use at the start of every /cr-* command and when the user
  names a slug in chat. Confirms the contract names the project. Matches either
  *-design.md or *-design-doc.md. Does not write files or infer missing facts.
allowed-tools: Read Glob Bash
---

# cr-resolve-topic

Locator + repo guard. Canonical strings: `GEMINI.md`. Do not invent aliases.

## Repo guard

Confirm `GEMINI.md` exists in this directory or a parent and ends with a
`# Project:` section. If not, stop and ask which project this is. Do not
write files. Where the Project section lists its own paths, they replace
the defaults below.

## Paths

| Artifact | Path |
|:---------|:-----|
| Research JSON | `documentation/<project>/research/<slug>.json` |
| Research BibTeX | `documentation/<project>/research/<slug>.bib` |
| Schema | `/Users/mitchelldscott/Desktop/evasive-rc-system/.agent/cr-core/research.schema.json` |
| Design | `documentation/<project>/<slug>-design.md` first, else `<slug>-design-doc.md` |
| Prototype | Project section, else `examples/prototypes/<project>/<slug>/` |

If both design filenames exist, use `-design.md` and mention the duplicate in
the handoff. Prefer `-design.md` on create.

## Header

Read the design header with `docmeta status <doc> --json` (skill `cr-doc-meta`):
phase, AI badge, unsigned rows. Commands never write the
phase. `/cr-implement` is unblocked only by `docmeta gate <doc> implement`.
A header from an earlier dialect (an `Approval`, extra status or prototype
badge, or a Design Status value outside the four below) reports `Legacy`: tell the user to run
`docmeta migrate`.

## Status labels (from artifacts only)

| Status | Meaning |
|:-------|:--------|
| Research Available | JSON + `.bib` exist; no design doc |
| Design Draft | Design Status is `Draft` |
| Design Ready | Design Status is `Ready` |
| Design Shipped | Design Status is `Shipped` |
| Design Stale | Design Status is `Stale` |

Also report, without inferring: JSON without `.bib`; open queries; whether
the prototype directory exists.

## Output to the caller

Return a short record the rest of the command can use: locator, paths that
exist, phase and AI badge, status label, prototype yes/no. Then the calling
command continues. This skill does not start a phase.
