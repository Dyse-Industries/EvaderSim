# Design Document Authoring Instructions & Guidelines

Authoring rules for each section of the design template. They build on the
project's requirement tracer grammar (Project section) and add writing rules
to it. Where a rule here and the tracer configuration differ on what parses,
the tracer configuration decides.

---

## 0. Human Authorship (all sections - overrides the sections below)

Requirements, verification conditions, and finished prose are human-authored.
The agent formats human input; it does not originate design content in the
document.

- **In the document, only from the user.** Write a requirement (§2), a
  verification condition (§6.1), or an acceptance claim/bound (§6.2) only when
  the user has supplied that specific item - in their own words, in supplied
  notes, or by explicitly approving/editing a specific suggestion - or when it
  is an inherited bound owned by a standing project rule or a `Ready` sibling
  design (write it as a pointer to that owner, §2). Research evidence, a §1
  scenario, a sibling design, and the agent's own inference are supporting
  context, not a source: none of them alone licenses a new item. The agent's
  contribution is formatting only: ID, classification, grammar, ordering, and
  citations the user's item already supports. Splitting, merging, rewording
  beyond grammar, or changing a bound changes content - propose it outside the
  document and wait for approval of the changed item.
- **Suggestions live outside the document.** The agent may generate lists of
  suggested requirements, conditions, tests, and bounds in chat (or session
  scratch under `target/claude/`). Suggestions never land in the design doc
  directly, quoted or paraphrased. Only items the user selects, edits, or
  approves item-by-item are transcribed, preserving the user's meaning.
- **Introductions and architecture are outlines only.** For §1, §3, and §4 the
  agent writes bullets or a content outline - topics, scenario names, component
  names, decisions to be made - plus code samples and signatures. Beside a
  code block, those bullets state memory placement, concurrency and ownership
  invariants, and module boundaries, and do not restate the block's type names,
  fields, or signatures. Finished prose paragraphs in those sections are
  written by a human. Agent-written
  outline bullets stay in the file only as scaffolding for that human pass;
  they are not a finished introduction or architecture description.
- **When input is missing, stop.** Leave the template placeholder or outline,
  record the gap in §8, and ask the user for the specific items (skill
  `cr-prompt-gate`, header `Design content authorship`). Do not fill the gap to
  make the document look complete. A document full of outline and placeholders
  with named gaps is a correct agent output; a complete-looking document of
  agent origin is not. A review reports agent-originated or missing items in
  its findings and leaves the file unchanged. It does not open this gate, and
  it does not delete text to satisfy this rule.

---

## 1. Introduction Guidelines (§1)

- Human-written: scope and motivation in a short paragraph (§0). The agent
  supplies only a bullet outline of that paragraph and of the scenarios.
- Focus strictly on system-level usage, goals, and primary usage scenarios.
- File paths, trait trees, and "this module provides" lists belong in §3/§4, not in §1.

---

## 2. Requirements Guidelines (§2)

A requirement is a testable user need, not a specific feature. Per §0, every
ID under 2.1, 2.2, and 2.3 transcribes a specific item the user supplied or
approved; agent-derived one-liners are suggestions and stay off the page until
then.

Keep existing IDs stable. Split only when two claims are independently testable; append the new ID. To remove a requirement or condition, delete it and every reference to it: its §6.1 rows (and the conditions they leave without a parent), `Serves:` lines, §9 rows, prose mentions, other documents' citations and test markers. Grep the repository for the qualified ID before finishing. Do not mark IDs retired or withdrawn.

### 2.1 Classification

- **FR (Functional Requirement)** - Observable behavior the module must provide.
- **NFR (Non-Functional Requirement)** - A quality of that behavior (cost, size, determinism, performance).
- **C (Constraint)** - A bound, inherited decision, toolchain requirement, or explicit out-of-scope restriction.

The same claim must not appear as both NFR and C.

### 2.2 Derivation Steps

These steps produce a suggestion list in chat, not document text (§0). Only
step 6 writes to the file.

1. From the user's supplied scenarios, notes, or dictation, list candidate needs as one-liners and classify each as FR, NFR, or C.
2. Flag any one-liner that contains two independently testable claims; propose the split as two separate suggestions, do not split it in the file.
3. Present the list to the user. The user selects, edits, or rejects each item; silence or a general "looks good" for the whole topic is not approval of items the user has not seen individually.
4. Name each approved ID from the need, not the solution (`Exact product rescale`, not `Widening multiply helper`).
5. Body: 1–3 sentences transcribing the user's item. First states the need. Second bounds it (what is not required, or what would go wrong), only as the user stated or approved it. Cite research where the user's item relies on it. Do not name types, methods, or files unless the need _is_ that contract.
6. Write only the approved items. Order IDs as the user would explain them: core capability, then consequences, then how this module participates in the rest of the crate. Do not group by subsystem.
7. Every ID traces to a user-supplied scenario or item, or to a standing project constraint (the Project section's design rules, a `Ready` sibling design) written as a pointer to that owner. An agent-inferred need that traces to neither stays a chat suggestion. A supplied item that is really architecture goes back to the user as a proposed §4 outline bullet, not a requirement.

### 2.3 Shape & Sizing

```markdown
- **FR-n - Short name**: One to three sentences. First states the need.
  Second bounds it.
```

- Same form for `NFR-n` and `C-n`.
- Typical size: 4–8 FRs, 1–3 NFRs, 2–5 Cs.
- Present tense; use `must` / `does not`.

### 2.4 Accept vs. Reject Examples

**Accept** - One need, named from the need, where the next ID is a consequence of the last:

- **FR-3 - Zero-copy strided reinterpretation**: Algorithms require reinterpreting underlying storage across submatrix windows, transpositions, and vector reversals through signed strides without data copying. Copying matrix elements for stride or orientation adjustments would exhaust microcontroller stack budgets and introduce runtime allocation.
- **FR-4 - Exact product rescale**: Multiplication forms its product in a representation wide enough to hold it before rescaling. A same-width multiply would discard the high half of every product.

**Reject** - Architecture slogan as the title, nested inventory, several claims glued with "and", API mandate, or a literature review in the body:

- **FR-1 - Decoupled Storage Subsystems Architecture**: Provide distinct, zero-cost storage subsystem contracts across dense strided arrays (`DenseStorage<T>` / `Storage<T, R, C>`), packed structured matrices (`PackedStorage<T>`), and compressed sparse backends (`SparseStorage<T>`).
- **FR-1 - Continuous & Discrete Algebraic Riccati Solvers**: The module must solve the Continuous-Time Algebraic Riccati Equation and the Discrete-Time Algebraic Riccati Equation for stabilizing positive semi-definite $P$.

**Also Reject**:

- Nested trait/kernel sub-bullets (indicates an architecture dump - split or move to §4).
- An FR that is only true after choosing the §4 design.
- The same cap restated as both NFR and C.
- Paper citations in the FR body without stating the concrete need.
- `*(deferred)*` IDs.

---

## 3. Technical Overview Guidelines (§3)

- Human-written prose (§0): a brief explanation of the project's scope, primary subsystems, and the expertise it will require. The agent supplies a bullet outline of those topics.
- Provide a high-level conceptual diagram (e.g., Mermaid flowchart or class diagram) capturing primary components and relationships. Diagrams and code samples are agent-generated content; the prose around them is not.

---

## 4. Architecture Guidelines (§4)

§4 is what implementation translates. Anything §4 leaves open, implementation must stop and ask about, so name each decision here. Broad to specific.

Agent output in §4 is a content outline plus code (§0): subsection headings,
`Serves:` lines for user-approved requirements, code blocks for public
signatures, and bullets for what those signatures cannot express. The human
writes that surrounding text as prose when they replace the outline. An outline
bullet that states a decision the user has not made is a suggestion: move it to
chat or §8, do not leave it in §4 as settled text.

- Open with where the component lives: package, module path, and the sibling designs or upstream projects it uses. (Outline bullet until a human writes it.)
- One subsection per component. First line: `Serves: FR-n, NFR-m`. Every FR and NFR appears in at least one subsection.
- State public items as signatures in a code block: types with fields or generic parameters, traits with methods, free functions. Private helpers stay out.
- When a subsection has a code block, that block owns the type names, field names, and signatures. Surrounding bullets and human narrative state only what the signature cannot express: memory placement (Flash versus RAM), concurrency and ownership invariants, and module boundaries. They do not restate what the block shows.
- Name each algorithm with its cited source and the numeric policy it needs (types, tolerances, fixed or variable step).
- Error Handling lists the error type, every variant and the condition that produces it. When those variants are already in a code block, name only the condition that produces each one.
- Dependencies lists every third-party package with its dependency-tree check.
- Every item a §6.1 `Target` names is defined in §4.
- Reference requirement IDs; do not restate requirement text.

---

## 5. Alternatives Guidelines (§5)

- Describe architectural/implementation details the user considered but did not choose. The agent outlines them as bullets (§0) and may suggest alternatives in chat; it does not present an alternative it raised as one that was considered and rejected.
- Frame strictly around objective technical tradeoffs (e.g., precision vs. ergonomics, static vs. dynamic dispatch, dependency costs), never as chronological revision history.

---

## 6. Verification & Validation Guidelines (§6)

The plan for showing this component is correct and meets its requirements.

### 6.1 Verification Table (§6.1)

How each requirement is verified. Conditions are human-proposed (§0): each
`VC-x.y` row transcribes a condition, test, or bound the user supplied or
approved for that requirement. The agent may propose a decomposition in chat -
one suggestion per condition, with method, target, and criterion - but writes
no row from scratch. Decomposing an approved requirement into conditions is
new content, not formatting, even when the decomposition looks mechanical.
Each requirement is a decision: state in the first condition's `Criterion` how
the conditions combine into the requirement, as the user approved it.

| Condition | Requirement | Method      | Target                 | Criterion                                 |
|:----------|:------------|:------------|:-----------------------|:------------------------------------------|
| VC-1.1    | FR-1        | test        | `[test name]`          | [...]; FR-1 holds iff all conditions hold |
| VC-1.2    | FR-1        | proof       | `[harness name]`       | [...]                                     |
| VC-2.1    | NFR-1       | analysis    | -                      | [...]                                     |
| VC-3.1    | C-1         | review      | -                      | [...]                                     |

#### Rules:
- **One row per condition**: Every FR, NFR, and C needs at least one user-proposed or user-approved `VC-x.y` row. A requirement with no approved condition stays without a row; name the missing condition in §8 and ask - do not invent a row to complete the table.
- **Method**: an automated test, a proof harness, `analysis`, `inspection` or `review`. An automated method names in `Target` the test or harness as the project's runner reports it. Other methods put `-` in `Target`.
- **Proof harnesses**: assert the Criterion itself, state the assumed input domain, show each assumption is satisfiable (non-vacuity) and state any bounds.
- **MC/DC**: Where it applies, a condition is a property to discharge. Named tests or harness witnesses exercise each premise combination and independence pair.
- **Criterion**: A single declarative sentence with the exact pass bound. It names no other condition ID or method.
- **Coverage**: State any coverage target below the table with its exclusions.

### 6.2 Acceptance Criteria Rules (§6.2)

Numerical claims and quantitative bounds only - each one user-supplied or
user-approved (§0). The agent may suggest a claim, oracle, measure, or bound
in chat with its justification; a cited error analysis supports a bound, it
does not originate one. Omit when the component makes no quantitative claim,
and omit any claim the user has not approved rather than filling the table.

| Claim | Oracle | Measure | Bound |
|:------|:-------|:--------|:------|
| [...] | [...]  | [...]   | [...] |

#### Oracles (Strongest first - use the highest that applies):
1. **Closed-form or manufactured solution**: Choose the answer, derive the input that produces it. Preferred for solvers, integrators, and estimators.
2. **Independent reference implementation (`cross-check`)**: Independent only if not derived from the implementation under test.
3. **Metamorphic relation**: Relate an input change to the expected output change where no oracle exists.
4. **Invariant or algebraic property**: Property-based relations over generated inputs.
5. **Recorded golden value**: Last resort, with tool name, version, and exact inputs.

#### Measures:
- Exact equality for integer, fixed-point, and structural results.
- Absolute error when magnitude is known and bounded away from zero.
- Relative error across orders of magnitude.
- ULP distance against correctly-rounded reference.
- Relative $\ell_2$ for trajectories.
- Interval enclosure for declared range.
- Scaled residual ratio for factorizations, solves, and eigenproblems.

#### Bounds:
- Justify each bound from conditioning or a cited error analysis, never from what the current implementation achieves.

### 6.3 Limits (§6.3)

What this verification plan does not establish, unverified conditions, or explicitly deferred capabilities. Scope limitations, not a backlog. Work planned for later belongs in §9.

---

## 7. Performance & Resource Guidelines (§7)

- Optional section to describe requirements and bounds based on the practical nature of the implementation.
- Focus on memory footprint, execution time, stack envelopes, `#![no_std]` zero-heap guarantees, and WCET bounds.

---

## 8. Risks & Open Questions Guidelines (§8)

- Acknowledge any unspecified details, partial thoughts, technical risks, or design assumptions.

---

## 9. Development Plan Guidelines (§9)

- Group work into 3–5 logical, high-level phases rather than long lists of trivial micro-steps.
- Provide a summary table where every requirement lands in at least one phase.

| Phase | Delivers | Requirements | Effort | Status |
|:------|:---------|:-------------|:-------|:-------|
| 1. [Name] | [...] | [FR-1, C-1] | [n days] | Planned |
| 2. [Name] | [...] | [FR-2, NFR-1] | [n days] | Planned |
| 3. [Name] | [...] | [FR-3] | [n days] | Planned |

Effort is in engineer-days. Status is `Planned`, `In progress`, or `Complete`.

---

## 10. Revision History Guidelines (§10)

- One row per revision, oldest first, above References. A row records a reviewed revision, not a prompt iteration or a single edit.
- The first row's date is the creation date and the header `Date` badge. It never changes.
- A revision stays open until a person signs it off. While the last row is unsigned, every edit amends it (`docmeta amend`), whichever branch added it. `docmeta rev` adds a row only after the last row is signed and refuses otherwise.
- Several unsigned rows at the end of the table are consolidated into one (`docmeta consolidate --desc "..."`) before sign-off. The new description replaces the old ones.
- The description is one sentence of at most 20 words naming the net change the row records. A new document says `Initial design document.`
- `docmeta rev` assigns the number: major for a change to requirements or architecture (returns the doc to `Draft`), minor otherwise, and it appends every affected requirement ID.
- The Author cell lists names: `@handle` for people, the agent's own display name for agents. An agent writes an unsigned row; a person approves it and the agent records that with `docmeta sign`. No column per author.

| Revision | Date          | Author      | Description              |
|:---------|:--------------|:------------|:-------------------------|
| 1.0      | Month D, YYYY | @AuthorName | Initial design document. |

---

## References

[1] NASA, "SWE-028 - Verification Planning," NASA Software Engineering Handbook, 2023.

[2] NASA, _NASA Systems Engineering Handbook_, NASA/SP-2016-6105 Rev 2, Washington, DC, USA, 2016.

[3] D. Yeo, "A Summary of Industrial Verification, Validation, and Uncertainty Quantification Procedures in Computational Fluid Dynamics," NISTIR 8298, NIST, Gaithersburg, MD, USA, 2020.

[4] NASA, "SWE-073 - Platform or Hi-Fidelity Simulations," NASA Software Engineering Handbook, Ver. D, 2022.

[5] The Rust Project Developers, "Documentation tests," _The rustdoc book_.

[6] K. Claessen and J. Hughes, "QuickCheck: A Lightweight Tool for Random Testing of Haskell Programs," in _Proc. 5th ACM SIGPLAN Int. Conf. Functional Programming_, Montreal, Canada, 2000, pp. 268-279.

[7] S. Segura, G. Fraser, A. B. Sanchez and A. Ruiz-Cortes, "A Survey on Metamorphic Testing," _IEEE Trans. Softw. Eng._, vol. 42, no. 9, pp. 805-824, 2016.

[8] IEEE, "IEEE Standard for Floating-Point Arithmetic," IEEE Std 754-2019, IEEE, New York, NY, USA, 2019.

[9] E. Anderson, J. Dongarra and S. Ostrouchov, "Installation Guide for LAPACK," LAPACK Working Note 41, Univ. of Tennessee, Knoxville, TN, USA, 1994.

[10] E. Anderson et al., _LAPACK Users' Guide_, 3rd ed. Philadelphia, PA, USA: SIAM, 1999.
