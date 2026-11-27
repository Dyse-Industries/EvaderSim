---
name: cr-cite
description: >
  Emit design-doc citations from the research .bib only. Use when
  writing or reviewing a design doc's IEEE numeric inline cites and the IEEE
  ## References list. JSON supplies the quoted claim and bib_key, not
  bibliographic fields. Never invent authors, titles, years, or DOIs.
  Missing fields are omitted and listed under Open Questions.
allowed-tools: Read
---

# cr-cite

Citation builder for `/cr-design-doc` and `/cr-review … design`. Templates:
[references/ieee-templates.md](references/ieee-templates.md). Path and badge
strings: `GEMINI.md`.

## Sources

- `.bib` - `citeauthor`, `yearsuffix`, `worktype`, `author`, `title`, `year`, and worktype-specific fields.
- JSON - quoted claim, `bib_key`, `source_type`, tags only.

Prefer published primary-source quotes: papers, books, standards, and
third-party software or documentation. Do not cite this project, its source,
sibling design docs, `Cargo.toml`, or the project's own standards and guides
as bibliographic references. Sibling files are filename
mentions, not cites. Original project choices stay uncited prose. Treat
`uncorroborated` as weak evidence. Do not paste long verbatim excerpts into
the design prose; the cite points at the evidence.

## Inline (IEEE numeric)

- Cite as `[n]`, the source's number in `## References`.
- Several sources: `[1], [3]`; a consecutive run: `[2]–[4]`.
- Narrative: `Smith et al. [3] showed that …`, with the name from `.bib` `citeauthor`.
- A source keeps its number on every later cite.
- A new document numbers sources in order of first citation. In an existing
  document, a new source takes the next unused number; never renumber
  existing citations.

## References list

One `## References` section at the bottom, listed by number (`[1]`, `[2]`,
…). Every inline cite resolves; every
entry is cited at least once. Match the IEEE templates in
[references/ieee-templates.md](references/ieee-templates.md). Omit fields that
do not apply (including `month` when absent). Keep punctuation and italics.

Use `note` as the software short description when present; omit the description
clause if `note` is missing.

Do not append a cite-key or cross-walk table. Inline cites and the numbered list are the only citation apparatus.

## Missing fields

If a field is missing in the `.bib`, omit it rather than inventing it. If the
cite is material, list the gap under Open Questions. Do not add bibliographic
keys to the JSON to paper this over.

A paragraph with no citation is scaffolding or an original project choice.
Cite building blocks when they exist. Do not insert a novelty banner.
