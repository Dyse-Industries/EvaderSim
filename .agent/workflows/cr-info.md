---
name: cr-info
description: Read-only status and summary command for the pipeline. Summarizes research files, design docs (either *-design.md or *-design-doc.md), their phase, AI badge and coverage status, open queries, labeled vs unlabeled proposals, and whether a prototype oracle exists.
---

# /cr-info [<project>[/<slug>]]

Paths and invocation shape: Canonical contract in `GEMINI.md`.

Invoke the `cr-resolve-topic` skill before doing anything else.

- `/cr-info` - scan `documentation/*/research/`,
  `documentation/*/*-design.md`, and `documentation/*/*-design-doc.md`.
  List every slug with its pipeline status, then prompt for a
  `<project>/<slug>` if a detailed briefing is wanted (`cr-prompt-gate`
  if a choice is needed).
- `/cr-info <project>` - same listing, scoped to that project.
- `/cr-info <project>/<slug>` - detailed briefing for that topic.

Status labels come from `cr-resolve-topic` (artifacts only). Also report JSON without `.bib`, open queries, and prototype
presence.

## Execution

Read the artifacts `cr-resolve-topic` reports. Research JSON contains
only schema metadata and verbatim quotes linked by `bib_key`. When
briefing on research, present quotes with `.bib` fields looked up via
`bib_key` (`cr-cite` lookup rules). Do not paraphrase quotes into
conclusions or "key findings."

If a design doc exists, report its decisions and rationale as the doc
states them. Report pipeline status and the next command
(`/cr-research` → `/cr-design-doc` → `/cr-implement`), including whether
the design phase currently gates implementation (`docmeta status --json`: phase,
AI badge, unsigned rows). Mention
`/cr-review <project>/<slug> <phase>` as the quality-bar command for the
current phase. Mention `/cr-prototype <project>/<slug>` when a design
exists and no prototype directory is present.

Invoke `cr-publish-briefing` for the visual state.

Report the content of the files faithfully - do not add new research,
conclusions, or recommendations of your own.

## Boundaries

This command is read-only. Do not create, modify, or delete any files, and
do not proceed to any pipeline phase yourself.
