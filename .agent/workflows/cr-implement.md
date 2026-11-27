---
name: cr-implement
description: Phase 3 of the pipeline. Implements a Ready design doc (*-design.md or historical *-design-doc.md) as code in the working tree, with full test coverage. Translates the spec; does not make unapproved decisions. Pauses if the implementation plan has gaps or problems. May consult the prototype oracle for golden values. Does not perform version control.
---

# /cr-implement <project>/<slug> ["<one-line focus>"]

Paths and invocation shape: Canonical contract in `GEMINI.md`.

Invoke the `cr-resolve-topic` skill before doing anything else.

Confirm the resolved design exists and that `docmeta gate <doc> implement`
exits 0 (phase `Ready` or `Shipped`, no AI badge, clean check). If the
file is missing or the gate fails, implementation is
blocked - stop and tell the user:
`Implementation for '<project>/<slug>' is blocked. The design doc must exist and pass `docmeta gate` (Ready or Shipped, no AI badge) before implementation can proceed.`

*The user may also use the one-line to request maintenance on an existing
implementation (e.g. addressing review feedback). That one-liner is
never a named-method search.*

## Execution

Read the resolved design doc as the authoritative specification.
Implementation translates that spec; it does not decide. Mechanical
translation of what the design already specifies is allowed. Filling a
silence, picking among unspecified alternatives, or inventing a "minimal
fix" is not.

Do not alter architecture, algorithms, APIs, types, error variants,
numeric policy, `no_std`, or dependencies without explicit user
approval. If the design or the implementation plan has a gap,
contradiction, ambiguity, or other problem, invoke the `cr-gap-pause`
skill immediately. Do not resolve it in the plan or in the code, even
when the choice looks obvious.

The Ready design is the spec, including original project choices written
as ordinary prose. That approval does not license extra unspecified
choices.

If the prototype oracle path (`GEMINI.md`) exists, you may use it as a
source of golden numerical values. Its absence does not block
implementation.

Write in the working tree. Do not perform version control.

0. **Sources**: invoke `cr-source-check` on the research `.bib`. Report any
   complaint first in the plan. It does not block.
1. **Plan**: Enter plan mode and produce a concise implementation plan
   (target files, struct/trait outlines, test files) derived directly from
   the design doc. List any gaps or problems; do not fill them. If the
   plan is incomplete or has problems, invoke `cr-gap-pause` - do not
   implement. Await user confirmation of a complete plan.
2. **Implement**: Write code following the confirmed plan and the
   conventions in `GEMINI.md`. Comments and doc comments do not mention this
   pipeline. If a new gap or problem appears, invoke `cr-gap-pause`; do
   not decide it.
3. **Verify**: Implement the verification targets called for by the design doc's
   Verification table (§6.1). Ensure test functions and proof harnesses match
   the fully qualified `Target` paths declared for each verification condition (`VC-x.y`).
   Write property tests, unit tests, or proof harnesses as specified.
4. **Quality gate**: Invoke `cr-project-checks` and run the Project section's
   quality gate, including requirement tracing where the project has it.

## Boundaries

Leave version control to the user. Do not modify the research or design
docs except to note implementation-driven corrections the user has
approved. Do not settle open design questions in the plan or in code.

## Handoff

When the quality gate passes, stop and tell the user:
1. What was implemented (2-3 sentence summary)
2. Any deviations from the design doc and why they were approved. If the
   phase paused on a gap, say what the user settled.
3. That the working-tree changes are ready for the user to take. Suggested
   review: `/cr-review <project>/<slug> implement`. Once the user accepts the
   implementation, a maintainer runs `docmeta ship` (`cr-doc-meta`).

Do not proceed further yourself.
