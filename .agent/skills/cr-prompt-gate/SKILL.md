---
name: cr-prompt-gate
description: >
  Ask the human a structured multiple-choice question at a pipeline
  gate. Use when a human-only decision is blocking: implementation gap, design
  content authorship (requirement, condition, or prose the user has not
  supplied), crate adoption vs native, named method not found, one-liner kind,
  which next command to run, whether to sign off revision rows, or whether to
  mark a design ready. Never write a phase or the AI badge. Never auto-advance a phase. Never infer the answer.
allowed-tools: AskUserQuestion Read
---

# cr-prompt-gate

Human-only pause for the pipeline. Canonical strings (paths,
badges, invocation shapes) live in `GEMINI.md`. Do not fork them.

## Hard rules

- Call `AskUserQuestion`. Do not bury the choice in chat prose and keep going.
- 2–4 concrete options. The tool already adds Other.
- Never write a badge or phase (`Draft` / `Ready` / `Shipped` / `Stale`, AI mark).
- Never start the next `/cr-*` phase yourself.
- Do not invent the missing method, API, type, crate, or “minimal fix” while waiting.
- During `/cr-review`, the only gate is `Ready is human-only`, and only after the findings are in the chat and the quality bar has passed. `Design content authorship` is for `/cr-design-doc`, while the items are still unwritten. "Keep them as chat suggestions only" keeps those suggestions out of the file and leaves text already in the document where it is. Do not reword that option into an offer to undo existing work.
- The question is one or two plain sentences naming the decision. When the block is an authorship rule, say so. Do not describe existing technical text as poor work.

## When to fire

| Situation | Header | Options to offer |
|:----------|:-------|:-----------------|
| Implementation plan or code would fill a silence | Implementation gap | Amend design / Amend plan / Explicit instruction (user will type it) / Stop |
| `/cr-design-doc` is about to write a requirement, condition, bound, or §1/§3/§4 prose the user has not supplied or approved item-by-item | Design content authorship | Supply or approve the specific items (user will type/edit them) / Keep them as chat suggestions only / Leave outline or placeholder with a §8 gap / Stop |
| Design would adopt a third-party package | Package adoption | Native implementation / Adopt after dependency tree recorded / Drop the package / Stop |
| First research query: **named idea** not found as a published method | Named method not found | Keep query open; quote building blocks only / Restate the named idea / Stop |
| Create-time one-liner kind is unclear | One-liner kind | Named idea / Research brief / Maintenance / Stop |
| Design review quality bar passed | Ready is human-only | Sign the rows and mark Ready / Leave as Draft / Run `/cr-review` again |
| Sign-off or ready requested in a session | Sign-off | Confirm as the recognized `@handle` / I am someone else / Stop (protocol in `cr-doc-meta`) |
| Simulation integrity check fails | Integrity failure | Resolve integrity finding / Inspect quarantined code / Stop |
| Qualitative pass criteria or missing threshold | Criteria gap | Specify numeric CRITERIA in requirement / Stop |
| Simulation verdict is FAIL or OUT_OF_DOMAIN | Verdict result | Report verdict as valid deliverable / Re-run with debug trace / Stop |
| Phase artifact written; next step unclear | Next command | name the exact `/cr-*` invocations from `GEMINI.md` as options; include Stop |

**Do not fire named-method-not-found** when the research JSON already
exists and the one-liner is maintenance or a survey; when the one-liner
is a research brief; or when the user already said the phrase is not a
published method name.

If more than one gate is open, ask one header at a time. Gaps before package
adoption.

## Question shape

One `AskUserQuestion` call, one question:

- **header**: short label from the table (or equally short).
- **question**: one or two sentences stating what is missing or blocked, naming `<project>/<slug>` and the file/section when known.
- **options**: 2–4; labels are the action, descriptions are the consequence.

Do not include “I’ll decide for you” or “the obvious choice is …”.

## After the answer

- **Stop / Leave as Draft / Keep query open**: stop. Report the decision in the handoff. Do not write files that encode the rejected path.
- **Amend design / Amend plan**: wait for the user to supply the amendment, or tell them the exact `/cr-design-doc` / plan follow-up. Do not draft the amendment as if it were already approved.
- **Supply or approve the specific items** (`Design content authorship`): wait for the user's text or item-by-item edits, then transcribe only those items into the doc. **Keep as chat suggestions**: leave the doc unchanged (outline/placeholder/§8 gap stays, and text already in the document stays); report the suggestion list in the handoff. A blanket approval of items not shown individually is not approval - re-present the items.
- **Explicit instruction / Restate the named idea / Adopt after tree**: apply only what they chose, then continue the current phase.
- **Sign the rows and mark Ready**: run the `Sign-off` gate (`cr-doc-meta`), then `sign` and `ready` with `--attest`. Never hand the user a command to run.
- **Confirm as `@handle`**: run only the one command the prompt named, with `--user @handle --attest`.
- **Named idea / Research brief / Maintenance** (one-liner kind): apply that classification and continue the current phase. Do not re-ask.
- **Next command chosen**: print that invocation. Do not run it.

## Boundaries

This skill does not write research JSON, `.bib`, design docs, or code.
`cr-gap-pause` owns the implement-phase stop-coding rule; invoke that skill
when the current phase is `/cr-implement` and a gap appeared.
