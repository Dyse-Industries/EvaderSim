---
name: cr-gap-pause
description: >
  Stop a /cr-implement pass when the design or plan is silent.
  Use when implementation would fill a gap: types, error variants, no_std,
  numeric policy, extra crates, or a "minimal fix." Stop writing code, list
  the gap, invoke cr-prompt-gate, and wait. Do not resolve it in the plan or
  the code. Approval of a Proposal does not license extra unspecified choices.
disallowed-tools: Edit Write NotebookEdit
---

# cr-gap-pause

Implement-phase stop. Canonical contract: `GEMINI.md`. Human questions:
`cr-prompt-gate`.

## What counts as a gap

Any of these, if the Ready design (or the confirmed plan) does not specify it:

- architecture, algorithm, or API shape
- types, error variants, numeric policy, `no_std`
- dependencies / crates
- filling a silence, picking among unspecified alternatives, inventing a “minimal fix”
- bypassing mathematical sensor models, injecting true state as a faked measurement, or mocking physical interactions
- qualitative pass statements or missing numeric thresholds in requirement `CRITERIA`
- unverified control loop polarity or uncalculated loop stability margins
- missing negative controls for evaluated requirement criteria

Mechanical translation of what the design already specifies is allowed.
The Ready design may include original project choices written as ordinary
prose. That approval does not license extra unspecified choices.

## Procedure

1. **Stop writing code.** Do not edit the plan or the tree to paper over the gap.
2. **List the gap** in chat: file/section in the design or plan, what is missing or contradictory, and why continuing would be an unapproved decision.
3. **Invoke `cr-prompt-gate`** with header `Implementation gap` and the options in that skill (Amend design / Amend plan / Explicit instruction / Stop).
4. **Wait.** Resume only after the user settles it. Apply only the settlement they gave.

If a new gap appears later in the same `/cr-implement` pass, pause again. Do not batch-guess.

## Boundaries

Do not modify research or design docs except to note implementation-driven
corrections the user has already approved. Leave version control to the user.
Do not start `/cr-design-doc` or `/cr-research` yourself.
