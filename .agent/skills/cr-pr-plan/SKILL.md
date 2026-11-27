---
name: cr-pr-plan
description: >
  Plan the tracks and stacks for a body of control-rs work (toolbox overhauls, subsystem work) from outline designs, using link-method requirements. Use before cutting branches, splitting a stack, or re-planning closed PRs. One doc covers the work in scope. A track may hold many stacks. The doc's shape follows the work.
allowed-tools: Read Edit Write Bash
---
# cr-pr-plan

Produces one plan for the work in scope, not branches. A track proceeds in parallel with other tracks and holds one or more stacks. How many tracks, stacks, and layers the plan has comes from the outlines. Write `claude/<slug>-stack-plan-<date>.md` in the working tree. What the doc must show is under **Plan doc**. Do not create branches, commit, restack, or open PRs. The user does that.

## Read first

- Memory: control-rs-roadmap, control-rs-toolboxes, ways-of-working, preferences.
- The current `requirement-traceability-design.md` (condition grammar, methods, `marked_methods`, `trace.toml`). The plan depends on what the tracer can express. Re-read it each time; do not rely on this skill's description of it.
- The outline designs in scope and any earlier plan for the same area.
- `gh pr list` and the branch graph for state only (open, merged, closed). Scope comes from designs, never from existing PR boundaries.

## Fixed rules (stated by the user)

1. Each PR lands one or more complete design docs with implementation, `VC` tests and examples. No design-only PRs (they cannot pass the gates and force merges).
2. A later PR never adds, splits or rewords a requirement in a doc an earlier PR completed.
3. A doc is Approved and added to `.cargo/trace/trace.toml` at merge.
4. No clippy allows. Unrelated work goes on its own branch. Moving work between branches uses per-file checkout, not cherry-pick.
5. A stack is one feature and its immediate follow-ups, in dependency order. Another feature is another stack, even when it depends on this one. The user runs `gh stack rebase --upstack` and `cargo ci` at the top branch.
6. Independent tracks run in parallel. A track holds as many stacks as its work needs. User design sign-off is the bottleneck, so the plan is shaped around it.

## Layers, when the outlines have them

These names fit toolbox outlines. Use a layer only when the work has it. A plan may use all four, a subset, or none of these names.

- Kernels: `subprograms` items such as Schur, Hessenberg, Sylvester and SVD.
- Components: one algorithm family or subsystem, each with its own complete design doc (for example Riccati solvers, pole placement, realizations, margins).
- Toolbox doc: facade, API and integration claims. Most conditions use the `link` method. The doc is an outline and an integrator; the component docs are the design work.
- Examples and cross-validation suites that consume the components and, when present, the toolbox doc.

## The `link` method

Definition to use in plans (confirm against the tracer design; if the grammar differs, adapt and record the difference):

- A condition with method `link` names one or more target docs in its Criterion.
- It is Covered iff every condition of every target doc is Covered. Review in any target propagates as Review. Any Uncovered target gives Uncovered. Requirement status keeps the worst-first rule.
- `link` needs no marker, so it is not in `marked_methods`.
- A requirement that only exposes or re-exports component behavior is a single `link` condition. A requirement with its own behavior (composition, defaults, error mapping) keeps `test` conditions. A mixed requirement states the conjunction in its Criterion, for example "FR-4 holds iff VC-4.1 (link) and VC-4.2 (test)".
- Link targets are whole docs, never requirement subsets. If only part of a component is needed, the component is mis-split: split the component doc, not the link.
- The link graph is acyclic and every target is Approved and listed in `trace.toml`.

Consequences for planning:

- A target merges before the linking doc or in the same PR. The trace gate enforces this mechanically (an unresolved link is a defect), so a toolbox doc cannot merge ahead of its components.
- If the tracer lacks `link`, tracer support is its own stack, with its own design revision and tests. Toolbox stacks start after it merges.
- A toolbox doc is completed by exactly one PR, the one that closes its last component. Rule 2 forbids growing it across PRs.

## Procedure

1. **Inventory.** List every requirement and condition in the outlines. Classify each by the role the outline gives it. Skip roles the outline does not have.
2. **Derive components.** Cluster by shared algorithm, data structure or error type. A component passes if it can be designed, implemented and verified without the toolbox doc and has at least one consumer. A capability used by two or more toolboxes (for example Schur in modern, robust and sysid) is its own stack, scheduled before the consumers. Never duplicate it, and never make it a layer of the first consumer's stack.
3. **Build the DAG.** Edges are code dependencies, link dependencies and doc cross-references. The DAG is merge order across stacks. Break cycles by extracting the shared part into a new component. Depending on another feature starts a new stack. It does not add a layer to this one.
4. **Assign ownership.** Every requirement has exactly one owning doc and one owning PR (the PR where the doc completes). Conditions a PR cannot run (host-only tests in a target doc, board-specific rows) move to the doc whose PR can run them, before approval.
5. **Size by review load, not lines.** Units: requirements, conditions, public API items and new kernels. Default budget per PR, tunable by the user: about 12 requirements, 30 conditions and one new algorithm family. Exclude fixtures and generated files from line counts. Over budget means split the component by sub-capability now, while the doc is an outline. After Approval a split violates rule 2.
6. **Shape tracks and stacks.** Each stack is one feature and the PRs that immediately follow it. A track holds the stacks that share its schedule; those stacks need not depend on each other. Stack a child only on a base that is already signed off, and only when that child is a follow-up of that feature. When a stack is deep, say what stalls if a base does not merge. Rebase children as soon as a base merges.
7. **Design checkpoint inside the PR.** Commit 1 on each branch is the design doc (Draft). The user signs off on it in the branch before implementation commits follow. The PR opens with both. This keeps the sign-off bottleneck incremental without a design-only PR.
8. **Critical path and parallel work.** Mark the PRs on the critical path. Use other stacks and tracks to fill review idle time. Unrelated work is another stack, not a layer on this one.
9. **Examples and validation.** When a PR introduces a component, it carries an example or cross-validation signal that consumes it. An integrating PR carries the integrating example. Skip this when the scope has no such split.
10. **Write the plan doc** as **Plan doc** describes. Omit a section the scope does not need. Do not add an empty section to match a template.

## Invariants (check all before delivering)

- Every requirement is owned by exactly one PR.
- Every link target is owned by the same PR or an earlier one. No cycles.
- Every PR can pass `cargo ci` and the trace gate on its own base.
- No PR touches a requirement of a doc an earlier PR completed.
- No PR is design-only.
- A stack's depth is that feature's follow-ups, not the rest of the DAG. A deep stack names what stalls if a base does not merge. No planning-only branch sits above an implementation branch.
- Bot or agent-generated PRs target `main` only, never a stack base.
- Kernels required by a component (SVD and non-symmetric eigen for modern and sysid) are scheduled before it.

## Anti-patterns observed in control-rs (2026-09 to 2026-10)

- PRs sized by topic: one PR carried 9.5k lines.
- 5 to 6 layer stacks: closing one base stranded every layer above it.
- Planning commits stacked on implementation branches, leaving the same design commits under 2 or 3 hashes.
- Splitting a document across PRs after approval (the ETS vertical slices S1 to S4 were dropped for this).
- Design-only stacks that cannot pass gates.
- Manual retargeting after a base merged, which duplicated a diff (#118 to #119).
- Discarded branches left on the remote.

## Plan doc

One file. Headings and tables follow the work. A track with one stack and a track with several are both normal. Follow-ups stay on that feature's stack. A later feature that only depends on it is the next stack.

The reader must be able to see:

- The tracks that run in parallel, and every stack in each track.
- For each stack, its PRs in dependency order: what it depends on, the component, owned docs, links out, implementation, examples, and gate risks.
- The critical path, and which other stacks or tracks proceed while a base waits on sign-off.
- Requirement ownership, the link graph, doc fixes the rules require, where existing branches and commits land, branches to create and to retire, and the open decisions.

## Report back

Give the plan doc path, the tracks and the stacks in each, the PR count, the critical path, and at most three open decisions. Do not restate the plan.