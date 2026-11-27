---
name: cr-review
description: Read-only review command for the pipeline. Reviews a single phase (research, design, or implement), checks the phase's artifacts against that phase's quality bar, and produces a summary with a visual of the current state. Does not edit files or advance the pipeline.
---

# /cr-review <project>[/<slug>] <phase> ["<one-line focus>"]

Paths and invocation shape: Canonical contract in `GEMINI.md`.

`<phase>` is one of: `research`, `design`, `implement`.

Invoke the `cr-resolve-topic` skill before doing anything else.

- `/cr-review <project> <phase>` - every slug in that project that has
  reached the given phase.
- `/cr-review <project>/<slug> <phase>` - that topic only, in depth.

*The user may use the one-line focus to narrow the review (e.g. "only check
citation quality" or "focus on the verification plan"). That one-liner is
never a named-method search.*

## Gathering state

Read whichever artifacts `cr-resolve-topic` reports as present: research
pair, design doc + header (`docmeta status`), prototype directory, and (for
`implement`) working-tree files.

## Phase review criteria

Apply only the criteria for the requested phase:

**research** - Invoke `cr-source-check` (a complaint is polish, not blocking), then `cr-validate-research` (schema, no bibliographic
fields in JSON, `bib_key` sync, required BibTeX fields by `worktype`).
Are unresolved questions `"status": "open"`? If JSON `idea` is a **named
idea**, is the first query whether that name already exists as a
published method? If that method was not found, is the query still
`"open"` (quotes only for building blocks; no invented definition)? If
`idea` is a **research brief**, the first query must not be a
method-existence check on the brief sentence. A maintenance one-liner on
this review is focus only; it is not the named idea. Treating a brief as
a method and inventing a definition is blocking.

**design** - Does it follow the design template's section placement? Does
§4 follow `/Users/mitchelldscott/Desktop/evasive-rc-system/.agent/cr-core/design-doc-rules.md` §4: every §2 ID served by a §4 subsection, public
signatures stated, every §6.1 `Target` defined in §4? A requirement with no
§4 home is blocking. A subsection that has a code block restates that block's type names, field names, or signatures in the surrounding bullets or narrative: blocking. Does each section stay on that section's job and on the slug's
scope? Does §2 follow the template's requirement rules (polish, not
blocking - existing docs stay shippable)? Authorship (`/Users/mitchelldscott/Desktop/evasive-rc-system/.agent/cr-core/design-doc-rules.md` §0) is
blocking, and it is not grandfathered by the §2 polish rule: a §2 ID, §6.1
row, or §6.2 claim/bound that the agent originated - in this session, or in
the unsigned revision under review with no user-supplied source behind it -
is a blocking finding. Cite the item and leave it in the file. §1, §3, or §4
finished prose written by the agent in the revision under review (paragraphs
beyond the outline, code, and diagrams the user approved) is likewise a
blocking finding. Cite the paragraphs and leave them in the file. Content
from already-signed revisions is not re-litigated unless the one-line focus
asks for a full authorship audit. Where provenance cannot be established from
the session or the diff, report that item as an open authorship finding; do
not pass it. Record every authorship finding and continue through the rest
of the review to the Output section. An
incomplete table or a section still in outline with named §8 gaps is not a
finding - inventing the missing rows would be. Does §6 hold only
user-proposed or user-approved verification conditions (`VC-x.y`) in the
§6.1 table with valid `Method` and `Target`, and clear `Criterion`?
Does §9 define a 3–5 phase development table (`| Phase | Delivers | Requirements | Effort | Status |`)?
Does §10 contain a revision history table that ends with at most one unsigned row, with a one-sentence description (`cr-doc-meta`)? Several unsigned rows at the end, or a description that narrates the drafting, are blocking until consolidated. Invoke `cr-cite` (IEEE `[n]`
inline + IEEE `## References`). A cite-key / cross-walk table or a self-cite
of this project is blocking. Invoke `cr-novelty` (no novelty banners
in the file; leftover banners are polish, not blocking). Pipeline mentions
(`/cr-*`, skill names, agent instruction files, “pipeline artifact”) in
the design file are blocking. Are alternatives framed as technical tradeoffs? Does it contradict
any earlier design doc without referencing it? Invoke `cr-project-checks`
if the design adopts a third-party package (no tree check is blocking). Apply the
Project section's design rules, if any. Run `docmeta check --git` and report its
errors; report the phase, AI badge and unsigned rows from
`docmeta status --json`.

**implement** - For each slug with a Ready or Shipped design (either filename): is the implementation present in the working tree? Does
the code match the design doc's architecture, or has it filled a gap or
made an unapproved decision? Unapproved gap-filling is blocking. Do the
tests and proof harnesses implementing the targets declared in the §6.1
Verification table exist? If an oracle suite exists, note whether tests or
cross-checks used it (optional, not blocking). Invoke `cr-project-checks` (the Project section's quality gate). Apply any
review rules the Project section states.

## Output

Present the visual state and the findings in chat before any `cr-prompt-gate`
call. The report comes first. A gate never stands in for it.

Authorship is part of those findings. This command does not fire `Design
content authorship`. Text already in the document stays there. Approving it,
rewriting it, or leaving it is a later `/cr-design-doc` choice, made after
the findings are visible. An authorship finding records a rule result. It
does not mean the engineering is wrong, and this command does not revert,
delete, or reduce that text.

Invoke `cr-publish-briefing` for the visual state (slug × stage table,
open items, blocking vs polish, next command). Also present the briefing
in chat:

1. **Visual state** - compact picture of where every reviewed slug sits.
   Table plus, when it aids understanding, a Mermaid of the pipeline:
   Research Available → Design Draft → Design Ready → Design Shipped
   (Design Stale returns to Draft). (`cr-diagram-form` if you draw it.)
2. **Findings** - per slug, what passes the phase's quality bar and what
   does not, citing specific files, sections, or quotes. Distinguish
   blocking problems from polish suggestions. If nothing is wrong, say so
   plainly.

End with the recommended next command for each slug
(`/cr-research <project>/<slug>` → `/cr-design-doc <project>/<slug>` →
`/cr-implement <project>/<slug>`), and whether the design phase
currently gates implementation.

After those findings are in the chat, if this was a **design** review and the
quality bar passes, invoke `cr-prompt-gate` (header `Ready is human-only`).
Do not write the badge. If the quality bar does not pass, stop after the
findings and the next command. Only `Ready` or `Shipped` unlocks
`/cr-implement`; recommend the human sign the revision rows and run `ready`.
Mention `/cr-prototype <project>/<slug>` as an optional utility.

## Boundaries

This command is read-only. Do not create, modify, or delete any files, do
not update status badges, do not change any phase or AI badge, and
do not proceed to any pipeline phase yourself. The review is advisory -
the user decides whether a gate is passed.
