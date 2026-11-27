---
name: cr-research
description: Phase 1 of the pipeline. Researches prior work and numerical/theoretical background for a proposed feature, and writes findings to documentation/<project>/research/ as a paired <slug>.json (metadata + quotes) and <slug>.bib (citations only). Does not propose novel ideas, write a design doc or implement code.
---

# /cr-research <project>/<slug> "<one-line idea>"

Paths and invocation shape: Canonical contract in `GEMINI.md`.

Invoke the `cr-resolve-topic` skill before doing anything else.

The one-liner is a **named idea**, a **research brief**, or (when the
research pair already exists) **maintenance**. Research cites building
blocks; it does not mint methods, APIs, or definitions.

Classify after `cr-resolve-topic` (no extra question when the kind is
clear):

1. **JSON exists** → **maintenance**. Do not overwrite `idea`. Do not add
   a query asking whether this one-liner is a published method. Do not
   fire named-method-not-found. Add or update queries that carry out the
   instruction. Quote building-block tools only. Leave any pre-existing
   open named-method query on the stored `idea` unless the instruction
   says to change it.
2. **JSON missing** → classify the phrase:
   - **Named idea**: noun phrase that could be a method, algorithm,
     construct, or product.
   - **Research brief**: imperative or survey (“survey…”, “consider…”,
     “update queries…”, “add quotes…”). Store it in `idea`. Generate
     operational queries. No method-existence query on that sentence.
     No named-method gate. Do not mint a method name.
   - **Unclear** → `cr-prompt-gate` (one-liner kind): Named idea /
     Research brief / Maintenance / Stop.

Given a **named idea**, research:
- Whether that named idea already exists as a published method (first query)
- Existing implementations and prior work outside this feature
- How similar problems are already solved in this repository and the projects it depends on
- Open questions that require more research

Given a **research brief** or **maintenance** instruction, research the
topics it names (tools, APIs, integration models, query repairs). Do not
treat the instruction sentence as a method name.

Do not survey MATLAB Control System Toolbox, python-control, or SciPy as
comparators. Host-language equivalents belong to `/cr-prototype` after
design.

In-repository sources: merged public API, package manifests and lockfiles,
and documentation of already-landed modules are in-bounds as `primary` sources.
Source of the feature under design is not. Quote packages; do not recommend
adopting them.

## Before writing

Check `documentation/<project>/research/` for existing research files related
to this topic. Read them. Do not re-collect quotes that already exist in a
prior file - list that file by name in `prior_research_files` instead. If new
evidence contradicts a quote in a prior file, include the new quote and point
out the conflict in your handoff message - never annotate it in the file
itself.

If `documentation/<project>/research/<slug>.json` does not exist, create both
`<slug>.json` and `<slug>.bib`, and use the one-liner to generate an initial
set of queries in the JSON. For a **named idea**, the **first** query must
be whether that name already exists as a published method. For a
**research brief**, skip that query. A query can be a name, question,
proposal, statement, or unresolved open question. Keep the `.bib` empty (or
with only `%` comments) until sources are collected.

## Conducting the search

Work through the queries in `<slug>.json` one at a time, searching for each
directly rather than browsing broadly. Stop pursuing a query once you have
found one or two primary sources that address it. Prefer primary sources.
Treat paywalled pages that return no body as unresolved.

For each source, invoke the `cr-quote` skill (verbatim JSON quote + `.bib`
row; no overlapping citation content).

Quotes + query metadata in JSON; citation material only in BibTeX; join only
by `bib_key`. Do not write summaries, paraphrases, syntheses, analyses,
recommendations, conclusions, or pipeline references into either file.

## Open questions

Unresolved questions stay as queries with `"status": "open"` so a later
research pass can pick them up. If a **named idea** is not found as a
published method, keep that first query `"open"` and collect quotes only
for building blocks. Do not invent a definition in JSON or `.bib`. Invoke
`cr-prompt-gate` (named-method-not-found) only for that case. Do not
invoke it for a brief, a maintenance one-liner, or after the user has
already said the phrase is not a method name.

## Boundaries

Do not propose a specific API, do not reach conclusions in the files, do
not write a design doc, and do not write any code. Do not mint a novel
method name or fill in an unpublished algorithm as if it were established.

## Handoff

Invoke `cr-validate-research` and run its script on the pair. Do not treat
the files as done if the script fails. Then invoke `cr-source-check` on the
`.bib` and put any complaint at the top of the handoff.

Any interpretation of the evidence lives only in this chat message - never
in the JSON or BibTeX files. When both files are written, stop and tell
the user:
1. What you found (2-3 sentence summary)
2. Any open questions (`status: open`) you could not resolve. If a named
   idea was not found as a published method, say **named method not found
   in evidence**. Do not use that line for a brief or maintenance pass.
3. Whether any `.bib` entries are missing required fields, and whether any
   JSON `bib_key` values are missing from `<slug>.bib` (the validator
   reports this).

Next command, when the user wants it: `/cr-design-doc <project>/<slug>`.
Do not proceed to the next phase yourself, even if the research seems
conclusive. Optional: invoke `cr-publish-briefing` if many queries resolved.
