---
name: cr-publish-briefing
description: >
  Publish a private Artifact page for pipeline status. Use after
  /cr-info or /cr-review, or when a research/design handoff is too large for
  chat. Renders slug-by-stage table, open queries, labeled vs unlabeled
  proposals, blocking vs polish. Does not write into documentation/ or src/.
  Does not change a phase or the AI badge. Does not advance a phase.
---

# cr-publish-briefing

Visual deliverable for pipeline state. Canonical paths: `GEMINI.md`. Resolve locators with `cr-resolve-topic` if not already resolved.

## Hard rules

- Do **not** write under `documentation/`, `src/`, `examples/`, or any crate
  path except `target/claude/`.
- Do **not** set status badges or start the next `/cr-*` command.
- Report only what artifacts contain. Do not infer missing facts or paraphrase quotes into conclusions.

## When to fire

- `/cr-info` listing or topic briefing.
- `/cr-review` visual state + findings.
- Optional after `/cr-research` when many queries resolved.

If there is nothing to show (no matching slugs), say so in chat and skip the Artifact.

## Page contents

Write a Markdown (or HTML) briefing, then publish it with the **Artifact** tool
as a private page. Session-local path only:
`target/claude/outputs/cr-briefing-<slug>.md`.

Title: `<repository> - <project>` or `<repository> - <project>/<slug>`.

### 1. Stage table

One row per slug. Status labels from artifacts only (`GEMINI.md` / `/cr-info`):

| Slug | Research | Design phase | AI | Implement |
|:-----|:---------|:-------|:----------|:----------|
| `<slug>` | JSON+`.bib` present or missing | Draft / Ready / Shipped / Stale / none | Generated or none | working-tree code present or absent |

Mark the phase under review when this briefing came from `/cr-review`.

### 2. Open items

- Queries with `"status": "open"` (quote the query string; do not answer it).
- JSON without paired `.bib`.
- Dual design filenames if both `*-design.md` and `*-design-doc.md` exist.

### 3. Findings (review only)

Per slug: what passes the requested phase’s quality bar and what does not.
Blocking vs polish. Cite files, sections, or `bib_key` values. If nothing is
wrong, say so.

### 4. Next command

Exact invocation from `GEMINI.md` for each slug (including `<project>/<slug>`).
Whether the design phase currently gates `/cr-implement`. For a passing
**design** review: the human may sign the rows and run `ready`; do not run it. Mention
`/cr-prototype` when a design exists and no prototype directory is present.

## After publish

In chat, give the Artifact URL (or the tool’s confirmation) and a two-line
summary. Do not paste the whole page back into the transcript.
