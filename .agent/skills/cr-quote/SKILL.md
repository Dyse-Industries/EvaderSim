---
name: cr-quote
description: >
  Capture one verbatim evidence quote into a research pair
  (documentation/<project>/research/<slug>.json plus <slug>.bib). Use when
  adding or repairing a quote during /cr-research or an ad-hoc "add this
  paper" request. Never paraphrase into JSON. Never invent bib fields.
  Paywalled empty body leaves the query open.
allowed-tools: Read Edit Write Bash
---

# cr-quote

One evidence entry, one `.bib` row. Schema:
`/Users/mitchelldscott/Desktop/evasive-rc-system/.agent/cr-core/research.schema.json`. After edits, run `cr-validate-research`.

## Hard rules

- If a sentence is not an exact quote from a source, it does not belong in `evidence`.
- Mark elisions with ellipses; brackets only for minimal clarifying insertions. Never reword.
- Bibliographic fields (`author`, `title`, `year`, `doi`, `url`, …) go only in the `.bib`. JSON links by `bib_key` alone.
- If author, title, and year are not available, skip the source.
- Paywalled / empty body: leave the query `"status": "open"` and put the URL in `method`. Do not invent a quote.
- Prefer primary sources. Tag `uncorroborated` when a secondary quote lacks a primary backup.
- Do not write summaries, conclusions, or API proposals into either file.
- Do not create `.bib` rows for this repository. Current-tree behavior is not a published source.

## JSON evidence entry

Required keys, no others:

- `quote` - verbatim text
- `source_type` - `primary` (official docs, papers, third-party crate/source, crates.io, issue trackers) or `secondary` (blog posts, tutorials, AI-generated wikis)
- `location` - section heading, page, or file path with line numbers
- `tags` - short retrieval labels, not commentary
- `bib_key` - cite key of the matching `.bib` entry (reuse when the same work is quoted again)

## BibTeX entry

One entry per unique `bib_key`. Cite key: ASCII, no spaces. Default
`<PrimaryAuthorOrOrg><Year><yearsuffix?>` (e.g. `Smith2023`, `Smith2023a`,
`nalgebra2023`).

**Required on every entry**: `citeauthor`, `worktype`, `author`, `title`, `year`.

`worktype` is one of: `journal`, `conference`, `book`, `techreport`, `website`,
`software`, `repository`. Map to `@article` / `@inproceedings` / `@book` /
`@techreport` / `@misc` / `@software` (fallback `@misc`) / `@misc`.

`citeauthor`: `Smith`, `Smith and Jones`, `Smith et al.`, or an org/product name.
`yearsuffix`: `a` / `b` when the same `citeauthor`+`year` would collide; fold into `bib_key`.

`url` and `urldate` are required for `website`, `software`, and `repository`.
They are not required for print types when `doi` or pagination is present.
Omit unknown fields; never invent.

Collect when known:

- `journal` - journal, volume, number, pages, month, doi
- `conference` - booktitle, address, pages
- `book` - edition, address, publisher
- `techreport` - publisher (org), address, number
- `website` - howpublished/note (site)
- `software` - version, note (short description)
- `repository` - howpublished/note (repo)

Stop pursuing a query once one or two primary sources address it.

## After the write

Invoke `cr-validate-research` on the pair. If a **named idea** was not
found as a published method, keep that first query `"open"` and quote
building blocks only - then `cr-prompt-gate` (named-method-not-found) if
the user needs to choose. Skip that gate for a research brief or
maintenance one-liner.
