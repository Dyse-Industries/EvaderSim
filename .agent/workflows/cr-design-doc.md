---
name: cr-design-doc
description: Phase 2 of the pipeline. Turns research findings at documentation/<project>/research/<slug>.json (+ paired <slug>.bib) into a design doc at documentation/<project>/<slug>-design.md (or historical *-design-doc.md). Follows the design template. Does not do new research or write implementation code.
---

# /cr-design-doc <project>/<slug> ["<one-line focus>"]

Paths and invocation shape: Canonical contract in `GEMINI.md`.

Invoke the `cr-resolve-topic` skill before doing anything else.

Confirm `documentation/<project>/research/<slug>.json` exists. If the
paired `<slug>.bib` is missing, stop: do not write the design. Tell the
user to run `/cr-research <project>/<slug>` as a **maintenance** pass to
collect citations (JSON without `.bib` is not a silent skip of the bib
requirement). If the JSON is also missing, tell them to run
`/cr-research <project>/<slug>` first.

*The user may also use the one-line to request maintenance on an existing
design doc (e.g. revising a section after review feedback). That
one-liner is never a named-method search.*

## Before writing

Invoke `cr-source-check` on the research `.bib`. Report any complaint first in
the handoff and continue.

Read the research pair in full - JSON is the evidence base (metadata +
verbatim quotes linked by `bib_key`); `.bib` is the sole citation store.
Read the design template and `/Users/mitchelldscott/Desktop/evasive-rc-system/.agent/cr-core/design-doc-rules.md`. Check sibling
`documentation/<project>/*-design.md` and `*-design-doc.md`. If a prior
design made a decision relevant to this one, either build on it or
explicitly note where and why this design differs. Do not silently
contradict earlier designs - reference them by filename.

Read `GEMINI.md` conventions and apply the Project section's design rules,
if it has any.

Collect the user's supplied content for this doc before writing: their
scenarios, requirement items, condition/test proposals, bounds, notes, or
dictation in the invocation and session, plus any items they approve below.
Research, sibling designs, and your own inference are context, not supplied
content (`/Users/mitchelldscott/Desktop/evasive-rc-system/.agent/cr-core/design-doc-rules.md` §0). If the user has supplied nothing for a section, that
section gets an outline or placeholder and a named gap - not drafted content.

Resolve the output path via `cr-resolve-topic` (prefer `-design.md`).

## Writing the design doc

Write to the resolved design path, following the design template.
Omit template sections that do not apply - do not pad them.

Header and §10: invoke `cr-doc-meta`. Create with `docmeta new … --ai`;
its first row is unsigned. While the last row is unsigned, amend it for
every edit. Add a `docmeta rev` row only when the last row is signed, then
amend that row. Follow that skill's revision rule, including the
one-sentence description. Never edit badges or the §10 table by hand.

### Section discipline

Each template section has one job. Write only what that section asks for,
scoped to `<slug>` and the research evidence for it. Prefer short
sentences/paragraphs over exhaustive narration.

Follow the design template and `/Users/mitchelldscott/Desktop/evasive-rc-system/.agent/cr-core/design-doc-rules.md` §0–§2 for authorship, introduction
scenarios, and requirements. Work in this order:

1. **Suggest outside the file.** From the user's supplied material, build
   suggestion lists in chat: candidate requirements, candidate verification
   conditions/tests and bounds, and bullet outlines for §1, §3, and §4. Nothing
   suggestion-shaped lands in the file at this step.
2. **Gate on approval.** Present the lists item-by-item and invoke
   `cr-prompt-gate` (header `Design content authorship`) for what is missing
   or unapproved. The user selects, edits, or rejects each item, or supplies
   their own text. Do not proceed on a blanket approval of items not shown.
3. **Transcribe only what was approved.** Requirements (§2) and verification
   conditions (§6.1 `VC-x.y` rows, §6.2 claims/bounds) are formatting of the
   user's items: ID, classification, grammar, ordering, supported citations.
   A proposed split, bound, method, or target is a new suggestion - back to
   step 1.
4. **Outline the human sections.** §1, §3, and §4 get bullets/content outlines
   and code samples/signatures only (§4 per `/Users/mitchelldscott/Desktop/evasive-rc-system/.agent/cr-core/design-doc-rules.md` §4, so a human's prose
   and `/cr-implement` have the decisions named; the agent does not write that
   prose). Strip architecture that leaked into the §1 outline; keep the
   user-supplied scenarios §2 traces to. Leave template placeholders where the
   user supplied nothing, and name each such gap in §8.
5. Development Plan (§9 table, covering approved requirements only) and
   Revision History (§10 table).

Citations: invoke the `cr-cite` skill (IEEE `[n]` inline + IEEE
`## References` from the `.bib` only). A cite-key / cross-walk table or a
self-cite of this project is blocking.

Novelty: invoke the `cr-novelty` skill. Do not write novelty banners into
the doc.

Diagrams: prefer a figure over a wall of text. Invoke `cr-diagram-form`;
for a §1 operational-concept figure invoke `cr-conops-diagram`. Do not
insert the figure unless the user asks.

Package adoption: invoke `cr-project-checks` (dependency tree, transitive
cost). An adoption with no tree check is incomplete.

Other constraints:
- §4 outlines name every public type, trait and signature `/cr-implement` must build, where it lives and which §2 IDs it serves (`/Users/mitchelldscott/Desktop/evasive-rc-system/.agent/cr-core/design-doc-rules.md` §4), with the signatures themselves as code blocks. Omit private helpers and line-level detail. Beside a code block, bullets state memory placement (Flash versus RAM), concurrency and ownership invariants, and module boundaries. They do not restate the type names, field names, or signatures the block shows. Decisions the user has not made appear as outline questions or §8 gaps, never as settled prose.
- Frame alternatives around objective technical tradeoffs, not revision history. List only alternatives the user actually considered; agent-raised alternatives are chat suggestions.
- Verification (§6): The §6.1 table holds only user-proposed or user-approved verification conditions (`VC-x.y`) with `Method`, `Target` named as the project's runner reports it, and precise `Criterion`. Do not decompose a requirement into rows yourself in the file; propose the decomposition in chat first. A requirement with no approved condition gets a §8 gap, not an invented row. Same rule for §6.2 claims and bounds.
- Group the development plan (§9) into a 3–5 phase table (`| Phase | Delivers | Requirements | Effort | Status |`). Include §10 Revision History table.
- Deliverables rule in `GEMINI.md`: the design file must not mention `/cr-*`,
  skill names, agent instruction files, or pipeline process. Cite project
  rules by the rule, not the instruction file.

## Boundaries

Do not do new research, do not write implementation code, do not modify
files outside the resolved design path, and do not change the Design Status or the AI badge.
Do not write a requirement, verification condition, acceptance bound, or
§1/§3/§4 prose paragraph that the user did not supply or approve item-by-item
(`/Users/mitchelldscott/Desktop/evasive-rc-system/.agent/cr-core/design-doc-rules.md` §0) - on create and on maintenance edits alike. Reformatting,
reordering, ID assignment, and trace-reference updates to user-approved items
are allowed; changing what an item claims is a new suggestion.

## Validation

Before handoff, re-read the doc and:
1. Remove AI meta-narratives, prompt iteration logs, conversational filler,
   and any mention of this pipeline. §10 ends with at most one unsigned
   row. Its description is one sentence (`cr-doc-meta`). When several
   unsigned rows end the table, consolidate them with a new `--desc`.
2. Delete any paragraph that wanders off `<slug>` or the section's job.
3. Confirm §1, §2 and §4 follow `/Users/mitchelldscott/Desktop/evasive-rc-system/.agent/cr-core/design-doc-rules.md`: every §2 ID appears in a §4
   subsection and every §6.1 `Target` names an item §4 defines.
4. Confirm authorship (`/Users/mitchelldscott/Desktop/evasive-rc-system/.agent/cr-core/design-doc-rules.md` §0): every §2 ID, §6.1 row, and §6.2 claim
   transcribes a user-supplied or user-approved item, and §1/§3/§4 contain no
   agent-written prose paragraphs - outlines, code blocks, placeholders, and
   §8 gaps only. Remove anything that fails this, or take it back to chat as
   a suggestion.
5. Re-run `cr-cite` and `cr-novelty` checks.
6. In each §4 subsection that contains a code block, confirm the surrounding
   bullets and narrative do not restate that block's type names, field names,
   or signatures. They state memory placement, concurrency and ownership
   invariants, and module boundaries.

## Handoff

When the file is written, stop and tell the user:
1. Which items were transcribed from their input, which sections are still
   agent outline awaiting their prose, and which §8 gaps need their content
   (2-3 sentence summary). Do not present agent suggestions as decisions made.
2. Any original project choices or open questions the review
   should focus on
3. That `/cr-implement <project>/<slug>` stays blocked until the design is
   `Ready`; list what is missing (`cr-doc-meta`).
   Optional next: `/cr-prototype <project>/<slug>` for a host-side oracle.
   Next review command: `/cr-review <project>/<slug> design`.

Do not proceed to the next phase yourself, even if the design seems
settled.
