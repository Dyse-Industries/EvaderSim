# Type/Module Name (<slug>)

![Date Badge](https://img.shields.io/badge/Date-Month_D,_YYYY-blue)
![Author Badge](https://img.shields.io/badge/Author-@AuthorName-blueviolet)
![Design Status Badge](https://img.shields.io/badge/Design%20Status-Draft-orange)

<!--
Authoring notes live in HTML comments like this one. They do not render and
Vale skips them. Delete each note once its section is written.

1. The agent creates the document with `docmeta new <project>/<slug> --user @handle`.
   It copies this file, writes the header and the first revision row. The
   Author is a maintainer or lead from the roster.
2. Design Status is the only badge a person decides; the agent records the
   decision through `docmeta` after the person confirms:
   Draft (being written or reviewed) -> Ready (`docmeta ready`: reviewed,
   may be implemented) -> Shipped (`docmeta ship`: implemented).
   `docmeta mark-stale` marks a doc that needs re-review; `docmeta reopen`
   returns it to Draft. A major revision returns Ready or Shipped to Draft.
   Date is the creation date (the date of revision 1.0) and never
   changes. The AI badge marks a fully AI
   generated document and blocks Ready until a maintainer takes ownership
   (`docmeta unset-ai`).
3. A revision row stays open until a person signs it off. While the last
   row is unsigned, every edit amends it (`docmeta amend`); `docmeta rev`
   adds a row only after the last row is signed. Unsigned rows at the end of
   the table are consolidated (`docmeta consolidate`) into one row with a
   one-sentence description of the net change. List names in the Author
   cell: a reviewer's `@handle`, then any assisting agent by name.
4. Add a row for this document to its project table in
   `documentation/README.md`.
-->

---

### 1. Introduction

<!--
Human-written. The agent leaves a bullet outline of the motivation, scope,
and scenarios for a person to write as prose; agent prose here is removed on
review. Code samples and diagrams may be agent-generated.
-->

[Motivation and scope in one or two paragraphs.]

Primary usage scenarios:

- **[Scenario name]**: [A job a user performs with this component, and what failure looks like.]
- **[Scenario name]**: [A job a user performs with this component, and what failure looks like.]

<!--
Name 2 to 5 jobs a user can succeed or fail at. Every requirement in §2
traces to a scenario here or to an inherited constraint. A requirement that
traces to neither is architecture and belongs in §4.
-->

---

### 2. Requirements

<!--
The project's requirement tracer parses this section with the grammar in its
configuration. The rules below add to that grammar.

- Human-supplied only: each bullet transcribes a specific item the user
  supplied or approved item-by-item. Agent-suggested requirements belong in
  chat, never in this section from scratch. The agent's part is formatting:
  ID, classification, grammar, ordering.
- One claim per bullet, written exactly as `- **FR-n - Name**: Text` with an
  em dash. No nested sub-bullets, no suffixed IDs (`NFR-1a`) and no ID
  families other than `FR`, `NFR` and `C`.
- Name the requirement after the need, not the solution: "Exact product
  rescale", not "Widening multiply helper".
- Append new IDs; never renumber one, because other documents and test
  markers cite them. To remove an ID, delete its bullet and every reference
  to it (§6.1 rows, `Serves:` lines, §9 rows, prose, other documents and test
  markers); grep the repository for the qualified ID before finishing. Do not
  keep withdrawn bullets or mark IDs retired.
- An inherited bound is one `C-n` that points at its owner instead of
  restating it:
  `- **C-1 - Inherited numeric types**: Conforms to num-types-design.md C-1.`
- Cite another document's requirement as `<slug>-design.md` FR-n, in code
  format.
- A bound is either an NFR or a C, never both.
-->

#### 2.1 Functional Requirements

- **FR-1 - [Short Name]**: [Observable behavior or capability.]
- **FR-2 - [Short Name]**: [Observable behavior or capability.]

#### 2.2 Non-Functional Requirements

- **NFR-1 - [Short Name]**: [Quality, performance, or resource bound.]
- **NFR-2 - [Short Name]**: [Quality, performance, or resource bound.]

#### 2.3 Constraints

- **C-1 - [Short Name]**: [Bound, target environment, inherited decision, or explicit exclusion.]
- **C-2 - [Short Name]**: [Bound, target environment, inherited decision, or explicit exclusion.]

---

### 3. Technical Overview

<!--
Human-written prose from an agent-supplied bullet outline: component scope,
primary subsystems, where it lives in the workspace (crate and module) and
which sibling designs it depends on.
-->

A high-level explanation of the component's scope, its primary subsystems, where it lives in the workspace (crate and module) and which sibling designs it depends on.

```mermaid
flowchart TD
    A[Component A] --> B[Component B]
```

---

### 4. Architecture

<!--
Human-written prose from an agent-supplied content outline. The agent provides
subsection headings, `Serves:` lines, and the code blocks below. Bullets and
prose beside a code block state only memory placement, concurrency and
ownership invariants, and module boundaries. They do not restate the type
names, fields, or signatures the block shows. Undecided items are outline
questions or §8 entries, not settled text.
-->

Describe the implementation in detail, starting from a broad scope and focusing in on the specifics.

[Where the component lives: package, module path, sibling designs and upstream projects it uses.]

#### 4.1 [Component Name]

Serves: [FR-1, NFR-1]

```rust
// Public items only: types with fields or generics, traits with methods, functions.
```

[Memory placement (Flash versus RAM), concurrency and ownership invariants, and module boundaries. Do not restate the type names, fields, or signatures in the code block.]

#### 4.2 [Component Name]

Serves: [FR-2]

[Algorithm with its cited source, state machine or formulation, and the numeric policy it needs.]

<!--
Implementation translates §4 and stops on anything it leaves open. Every FR
and NFR is served by a subsection, and every §6.1 Target is defined here.
-->

#### 4.3 Error Handling

[The error type, its variants and the conditions that produce each.]

#### 4.4 Dependencies

| Crate | Features | `no_std` | Justification |
|:------|:---------|:---------|:--------------|
| [...] | [...]    | [...]    | [...]         |

<!--
Keep Error Handling and Dependencies as the last two subsections, numbered
after your own. Omit Error Handling when the component cannot fail. Omit
Dependencies when the design adds no third-party crate; otherwise base each
row on the package's real dependency tree.
-->

---

### 5. Alternatives

Describe any architecture or implementation choices that were considered but not chosen, along with the technical tradeoffs justifying the decision.

| Alternative | Rejected Because | Reference |
|:------------|:-----------------|:----------|
| [...]       | [...]            | [...]     |

<!--
One row per rejected option. Where possible, state the reason in terms of §2
("violates C-2", "misses the NFR-1 budget").
-->

---

### 6. Verification & Validation

The plan for showing this component is correct and meets its requirements.

#### 6.1 Verification

How each requirement is verified. Each requirement is a decision: decompose it
into verification conditions (`VC-x.y`), one row each, and state in the first
condition's `Criterion` how the conditions combine into the requirement.
`Method` is an automated test, a proof harness, analysis, inspection or
review. An automated method lists in `Target` the test or harness that
discharges it, as the project's runner names it; the condition passes only
when every listed target passes. Other methods put `-` in `Target` and are
listed for review sign-off. `Criterion` is one sentence stating the pass
condition, including any bound, and names no other condition ID or method.

| Condition | Requirement | Method      | Target                 | Criterion                                 |
|:----------|:------------|:------------|:-----------------------|:------------------------------------------|
| VC-1.1    | FR-1        | test        | `[test name]`          | [...]; FR-1 holds iff all conditions hold |
| VC-1.2    | FR-1        | proof       | `[harness name]`       | [...]                                     |
| VC-2.1    | NFR-1       | analysis    | -                      | [...]                                     |
| VC-3.1    | C-1         | review      | -                      | [...]                                     |

<!--
One row per condition. Every FR, NFR and C needs at least one VC row, and each
row transcribes a condition/test the user proposed or approved for that
requirement. The agent proposes decompositions in chat only; a requirement
with no approved condition has no row and a §8 entry naming the gap.
Method names and Target formats are those of the project's tracer
configuration. Conditions may share a target; one condition may name several targets, each
in its own code span. State any coverage target below the table with its
exclusions.
-->

#### 6.2 Acceptance

Numerical claims and quantitative bounds.

| Claim | Oracle | Measure | Bound |
|:------|:-------|:--------|:------|
| [...] | [...]  | [...]   | [...] |

<!--
Omit 6.2 when the component makes no quantitative claim. Each claim and bound
is user-supplied or user-approved; the agent suggests claims and bounds in
chat with their justification and writes only approved rows.

Oracle, strongest first. Use the strongest that applies:
1. Closed-form or manufactured solution.
2. Independent reference implementation (`cross-check`).
3. Metamorphic relation between input and output changes.
4. Invariant or algebraic property over generated inputs.
5. Recorded golden value, with the tool, version and inputs that produced it.

Measure: exact equality for integer, fixed-point and structural results;
absolute, relative, ULP or scaled-residual error for floating point.

Bound: justify each bound from conditioning or a cited error analysis, never
from what the current implementation achieves.
-->

#### 6.3 Limits

What this verification plan does not establish, unverified conditions, or explicitly deferred capabilities.

<!--
Scope, not a backlog. Name requirements that only review can check and
targets or configurations the plan does not exercise. Work planned for later
belongs in §9.
-->

---

### 7. Performance & Resource Considerations

Describe how the design meets its resource bounds: stack and static memory, allocation (`#![no_std]`, zero-heap guarantees), execution time and jitter, and supported numeric types (`f32`, `f64`, fixed-point).

<!--
A bound that must hold is an NFR or C in §2. This section explains how the
design meets it. `no_std` and numeric-type support are decided here, per
module.
-->

---

### 8. Risks & Open Questions

Acknowledge any unspecified details, technical risks, design assumptions, or open questions.

<!--
Name the requirement or section each question affects. Resolve any question
that blocks implementation before approval: implementation does not choose
between options the document leaves open.
-->

---

### 9. Development Plan

| Phase | Delivers | Requirements | Effort | Status |
|:------|:---------|:-------------|:-------|:-------|
| 1. [Name] | [...] | [FR-1, C-1] | [n days] | Planned |
| 2. [Name] | [...] | [FR-2, NFR-1] | [n days] | Planned |
| 3. [Name] | [...] | [FR-3] | [n days] | Planned |

<!--
3 to 5 phases, not a task list. Every requirement lands
in at least one phase. Effort is in engineer-days. Status is `Planned`,
`In progress` or `Complete`.
-->

---

### 10. Revision History

| Revision | Date           | Author       | Description              |
|:---------|:---------------|:-------------|:-------------------------|
| 1.0      | Month D, YYYY  | @AuthorName  | Initial design document. |

<!--
One row per revision, oldest first, above References. While the last row is
unsigned, edits amend it (`docmeta amend`) instead of adding a row. The
description is one sentence. `docmeta rev` assigns the number: major for a
change to requirements or architecture (which also returns the document to
`Draft`), minor otherwise, and lists every requirement ID the revision adds,
changes or removes.
-->

---

## References

[1] A. Author, "Title," *Publication/Venue*, vol. n, no. n, pp. n–n, Year.

[2] Organization, "Page Title," *Site Name*. [Online]. Available: https://example.com. Accessed: Mon. D, YYYY.

<!--
IEEE style, numbered in order of first citation, cited inline as [n].
Published works only.
-->
