---
name: cr-diagram
description: Read-only diagram command for the pipeline. Converts a block of source text (pasted, or extracted from a topic's research/design artifacts) into a Mermaid diagram using the canonical notation of the domain - control flow for logic, UML for software hierarchy, classic block diagrams for dynamic systems. Does not edit files or advance the pipeline.
---

# /cr-diagram [<project>/<slug>] ["<one-line focus>"]

Paths and invocation shape: Canonical contract in `GEMINI.md`.

Invoke the `cr-resolve-topic` skill before doing anything else.

- `/cr-diagram` - convert the text block in the current user message.
- `/cr-diagram <project>/<slug>` - extract source text from that topic's
  research pair and/or design doc, then diagram it.
- `/cr-diagram <project>/<slug> "<one-line focus>"` - diagram only the
  named aspect (e.g. "feedback loop", "trait hierarchy", "update sequence").

*The user may paste the source text in the message instead of, or in
addition to, a locator. Pasted text takes precedence over artifacts. The
one-line focus, when present, narrows which part of the source to draw.*

## Gathering source

Use the first source that applies:

1. A text block pasted in the user message.
2. If `<project>/<slug>` is given, the artifacts `cr-resolve-topic` found.

If a locator is given and none of those files exist, stop and tell the
user. Do not invent a system to diagram.

Extract only the structure present in the source: named components,
relationships, signal paths, control flow, and hierarchy. Ignore
citations, status badges, and pipeline metadata unless the focus is the
pipeline itself.

## Draw

Invoke the `cr-diagram-form` skill (canonical form, drawing rules, chat
output shape). If the focus is usage scenarios, operators or the operating
environment, `cr-diagram-form` routes to `cr-conops-diagram`. Optional: `cr-publish-briefing` if the figure should live
on an Artifact page. Do not insert the diagram into the design file.

## Boundaries

This command is read-only. Do not create, modify, or delete any files, do
not update status badges, and do not proceed to any pipeline phase
yourself. The diagram is advisory - the user decides whether to paste it
into a design doc.
