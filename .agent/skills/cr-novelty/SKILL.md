---
name: cr-novelty
description: >
  Keep design docs free of "Proposal (not in evidence)" banners.
  Use from /cr-design-doc and /cr-review … design. Original project choices
  are ordinary prose. Do not mint method names in research. Do not write
  badges.
allowed-tools: Read
---

# cr-novelty

Design-prose hygiene for `/cr-design-doc` and `/cr-review … design`.
Canonical strings: `GEMINI.md`. Citations: `cr-cite`.

## Hard rules

- Do not write **Proposal (not in evidence)** (or `Proposal: not in
  evidence`, `Proposal; not in evidence`) into a design doc.
- Original project choices are ordinary design sentences. Cite building
  blocks when the research pair has them. Do not stamp a banner on the
  rest.
- Research JSON and `.bib` still must not present unpublished algorithms
  as established methods. This skill does not edit those files.
- Do not write status badges.

## Procedure

1. Read the resolved design doc.
2. `/cr-design-doc`: if a novelty banner is present, remove it and leave
   the surrounding sentence. Do not replace it with “assumption” or
   another stamp. Write original choices as prose; cite where a `bib_key`
   exists. Do not gate the handoff on uncited paragraphs.
3. `/cr-review … design`: leftover banners are polish. Do not edit the
   file. Uncited original choices are not blocking.

## Boundaries

Do not invent a cite or `bib_key`. Do not mint a method name in research.
Do not start the next `/cr-*` phase.
