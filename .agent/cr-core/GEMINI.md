# Antigravity Project Instructions (layer-3)

Antigravity pipeline files live under `.agent/` in this repo. Do not read
`~/.claude` or follow paths into Claude Code's directory. If a `CLAUDE.md`
is present, ignore its `~/.claude` paths; use this file and `.agent/` instead.

# Pipeline contract

Shared rules for the `/cr-*` commands and `cr-*` skills. They package rules,
context and hints for each phase; they are not a full specification of it.
The **Project** section at the end of this file holds the project's identity,
layout, checks and domain rules. Where the two disagree, the Project section wins.

## Pipeline principles

**Pipeline.** Optimize for anti-hallucination and academic traceability, not
speed. Evidence and interpretation stay split: quotes in JSON, bibliography
in `.bib`, conclusions only in the design doc and the chat handoff. Agents
stop at each gate. Marking a design `Ready`, removing the AI
badge and signing revision rows are human decisions, run only after the
user confirms.

**Novelty.** Research only cites building blocks. The project may contain
original algorithms; the agent may not mint them as published methods in
research JSON or `.bib`. Design docs state original project choices as
ordinary prose. Design docs cite published works only; this project is not a
bibliographic source. Do not stamp **Proposal (not in evidence)** (or
equivalent banners) into the design.

**Human authorship of design docs.** Requirements (§2), verification
conditions (§6.1), and acceptance claims/bounds (§6.2) enter a design doc only
as formatting of a specific item the user supplied or explicitly approved, or
as a pointer to an inherited bound owned by a standing project rule or a
`Ready` sibling design (`/Users/mitchelldscott/Desktop/evasive-rc-system/.agent/cr-core/design-doc-rules.md` §0). For introductions and architecture
(§1, §3, §4) the agent writes only bullets/content outlines plus code samples
and signatures; the prose is human-written. Agent-generated requirements,
conditions, tests, and bounds are welcome as suggestion lists in chat or
session scratch - never written into the document from scratch, and never
paraphrased in as if human-supplied. Missing user input is a named gap and a
gate (`cr-prompt-gate`, `Design content authorship`), not material for the
agent to invent. This applies to creating and to editing a design doc. A
review reports an authorship gap in its findings and leaves the document
unchanged.

The `/cr-research` one-liner is either a **named idea** (a method,
algorithm, construct, or product that could appear in prior art) or a
**research brief** (survey, consider, update queries, add quotes). When
the research pair already exists, a later one-liner is **maintenance**:
do not overwrite JSON `idea`. The first query is whether a named idea
already exists as a published method; that query is not used for a brief
or a maintenance instruction.

**Deliverables.** Research JSON, `.bib`, design docs, prototypes, and project
code (including comments) never mention the pipeline. Forbidden in those
files: `/cr-*` invocations, skill names (`cr-cite`, `cr-novelty`, …),
agent instruction files, “pipeline artifact”, phase-gate language, and
prompt history. The design doc header badges and the agent names in the §10
Author column are the exception (document metadata, not process narrative). Chat handoff and `target/claude/` may
name commands. Cite project rules by the rule (minimize dependencies, no
panic outside tests), not by the instruction file.

**Separation.** Three sources stay apart:

- The project's requirement tracer documentation and configuration own the
  requirement and verification-condition grammar. They live in the repository.
- The design template and `/Users/mitchelldscott/Desktop/evasive-rc-system/.agent/cr-core/design-doc-rules.md` own how to write a design doc: section
  jobs, header, status, revisions and citation style. `/Users/mitchelldscott/Desktop/evasive-rc-system/.agent/cr-core/adr-template.md` owns
  how to write a decision record (ADR). They live only here, build on the
  tracer grammar and never restate it.
- The project's code documentation standard owns doc comments in source. It
  is not design guidance.

Never write document-writing guidance for design docs or ADRs into a
repository: no template, authoring notes, section rules, header or status
rules in its docs, standards or contributing guide. Never name a repository's standards files
in these agent files; the Project section points to the tracer documentation.

## Scope and economy

- **Minimal delta:** preserve existing names, order, structure, and context; make the smallest localized change that satisfies the request. Do not rewrite or renumber an existing system or document when an insertion or edit is sufficient.
- **Strict scope:** do only what the request asks. Do not infer a mandate to flesh out, invent specifications, add boilerplate, or extrapolate.
- **Maximum economy:** use the shortest complete implementation or explanation. Omit narrative, repetition, and optional structure.

## Conventions (apply to all work here)

- **Implementation decisions**: `/cr-implement` translates a
  `Ready` design. It does not choose among unspecified alternatives. Gaps or
  problems in the design or the implementation plan pause the phase
  until the user settles them.
- **Dependencies**: Minimize dependency use. A design that adopts a
  third-party package records its real dependency tree (Project section,
  Checks) before treating reuse as cheaper than implementing it.
- **Version control**: Leave it to the user. Write files in the working tree
  only. Session scratch (assistant reports, staged-for-deletion files) goes
  under `target/claude/` (or `target/agent/`), which `**/target` already ignores. Do not create
  `Claude outputs/` or `_to_delete/` at the repository root.
- **Commit messages**: Git commit messages must never exceed 500 characters in total length. Keep them concise and focused on the technical summary of what and why. Do not write essay-like commit logs, repetitive narration, or conversational filler.

## Canonical contract

Every `/cr-*` command uses these strings. Do not invent aliases.

**Invocation** (first argument is a locator: `<project>`, `<project>/<slug>`,
or omitted where listed):

| Command | Invocation |
|:--------|:-----------|
| Research | `/cr-research <project>/<slug> "<one-line idea>"` |
| Design | `/cr-design-doc <project>/<slug> ["<one-line focus>"]` |
| Implement | `/cr-implement <project>/<slug> ["<one-line focus>"]` |
| Status | `/cr-info [<project>[/<slug>]]` |
| Review | `/cr-review <project>[/<slug>] <phase> ["<one-line focus>"]` |
| Diagram | `/cr-diagram [<project>/<slug>] ["<one-line focus>"]` |
| Prototype | `/cr-prototype <project>/<slug> ["<one-line focus>"]` |

`<phase>` is `research`, `design`, or `implement`. Missing-file hints must
use the same invocation shape, including `<project>/<slug>`.

**Paths**:

| Artifact | Path |
|:---------|:-----|
| Research JSON | `documentation/<project>/research/<slug>.json` |
| Research BibTeX | `documentation/<project>/research/<slug>.bib` |
| Research JSON Schema | `/Users/mitchelldscott/Desktop/evasive-rc-system/.agent/cr-core/research.schema.json` |
| Design doc | `documentation/<project>/<slug>-design.md` **or** `documentation/<project>/<slug>-design-doc.md` (historical name). Prefer `-design.md` on create. Treat either as the design artifact. |
| Design template | `/Users/mitchelldscott/Desktop/evasive-rc-system/.agent/cr-core/design-template.md` |
| ADR template | `/Users/mitchelldscott/Desktop/evasive-rc-system/.agent/cr-core/adr-template.md` |
| Authoring rules | `/Users/mitchelldscott/Desktop/evasive-rc-system/.agent/cr-core/design-doc-rules.md` |
| Roster | `/Users/mitchelldscott/Desktop/evasive-rc-system/.agent/cr-core/maintainers.json` |
| Prototype oracle | Project section, else `examples/prototypes/<project>/<slug>/` |

**Resolving the design doc**: look for `<slug>-design.md` first, then
`<slug>-design-doc.md`. If both exist, use `-design.md` and mention the
duplicate in the handoff. Commands that require a design doc must search
both names.

**Design doc header.** Badges: `Date`, `Author`, `AI` (fully AI generated
only), `Design Status`. `Date` is the creation date and never changes. Design Status is the only human decision: `Draft`
(being written or reviewed), `Ready` (reviewed, may be implemented), `Shipped`
(implemented), `Stale` (needs re-review). Grammar and phase rules live in the script. Every header and revision operation goes
through `/Users/mitchelldscott/Desktop/evasive-rc-system/.agent/skills/cr-doc-meta/scripts/docmeta.py` (skill `cr-doc-meta`). A revision row stays open
until a human signs it off: edits amend an unsigned last row (`amend`), and
`rev` adds a row only after the last row is signed. The description is one
sentence. No command or person hand-edits a
badge, a phase or a revision number. `/cr-implement` is unblocked only by
`docmeta gate <doc> implement` (`Ready` or `Shipped`, no AI badge).

**Recognizing users.** The agent identifies the session user with
`docmeta whoami`, confirms through `cr-prompt-gate`, then runs the human-only
command with `--attest`. Do not infer a user from the conversation.

## Agentic Pipeline Architecture

Development follows three gated phases: `research` (`/cr-research`) →
`design doc` (`/cr-design-doc`) → `implementation` (`/cr-implement`).
Query generation is a step inside `/cr-research`, not a separate phase.

1. **Research (`/cr-research`)**: From the one-liner, write or update
   queries in the research JSON, search, and collect sources. On create,
   the one-liner is a named idea or a research brief; later one-liners
   are maintenance and do not replace JSON `idea`. The first query asks
   whether a **named idea** already exists as a published method; skip
   that query for a brief or maintenance pass. Quotes + query metadata in
   JSON; citation material only in BibTeX; join only by `bib_key`. Schema:
   `/Users/mitchelldscott/Desktop/evasive-rc-system/.agent/cr-core/research.schema.json`.
2. **Design (`/cr-design-doc`)**: Create or update the design doc from the
   research pair and the user's supplied content, following the design
   template. Requires both JSON and `.bib`. New docs start `Draft` with the
   AI badge. The agent transcribes user-supplied or user-approved requirements
   and verification conditions, and outlines §1/§3/§4 for human prose
   (**Human authorship**, above); it does not fill those sections from the
   research pair alone. Original project choices not supported by a quote are
   ordinary design prose once a human has made and written them. Do not add a
   novelty banner.
3. **Implementation (`/cr-implement`)**: Unblocked only when `docmeta gate`
   passes (phase `Ready` or `Shipped`, no AI badge). Allowed once
   ready; never started automatically. Writes in the working tree;
   leaves version control to the user. Translates the `Ready` design;
   does not invent missing choices. An incomplete or problematic
   implementation plan pauses this phase until the user settles it. May
   consult the prototype oracle path for golden values
   when present.

**Utilities** (do not advance the pipeline; do not change the Design Status
phase or the AI badge):

- `/cr-info [<project>[/<slug>]]` - list topics or brief one topic
  (quotes looked up via `bib_key`, design status, prototype presence, next
  command).
- `/cr-review <project>[/<slug>] <phase>` - check artifacts against that
  phase's quality bar. If a design pass succeeds, recommend that the human
  sign the revision rows and run `ready`. Never write the phase.
- `/cr-diagram [<project>/<slug>]` - convert pasted text, or a topic's
  research/design artifacts, into a Mermaid diagram in the domain's
  canonical notation. Never write the file.
- `/cr-prototype <project>/<slug>` - write a host-side numerical oracle
  under the prototype oracle path from the design doc.
  Python by default; MATLAB only if the one-liner asks. Not a gate; does
  not require `Ready`.

**Skills** (`/Users/mitchelldscott/Desktop/evasive-rc-system/.agent/skills/cr-*/SKILL.md`). Composable primitives the
`/cr-*` commands invoke. They do not replace phases, do not change
the Design Status phase, and do not auto-advance. Path, badge, and
invocation strings stay in this file.

| Skill | Job |
|:------|:----|
| `cr-resolve-topic` | Repo guard, artifact paths, phase and status labels |
| `cr-doc-meta` | Header, phase, revision rows and user recognition via `docmeta.py` |
| `cr-prompt-gate` | `AskUserQuestion` at a human-only decision |
| `cr-publish-briefing` | Artifact page for `/cr-info` / `/cr-review` visual state |
| `cr-validate-research` | Schema + `bib_key` sync script on the research pair |
| `cr-source-check` | Complain when an open datasheet, manual or specification has no local copy beside its `.bib` |
| `cr-library` | Copy and fetch a repository's cited documents into the topic-foldered research library with an index |
| `cr-quote` | One verbatim evidence quote + matching `.bib` row |
| `cr-cite` | IEEE `[n]` inline cites + IEEE `## References` from `.bib` |
| `cr-novelty` | Keep design prose free of novelty banners |
| `cr-gap-pause` | Stop `/cr-implement` when the spec is silent |
| `cr-project-checks` | Run the Project section's checks; dependency-tree check before adopting a package |
| `cr-diagram-form` | Canonical Mermaid notation; does not write the design file |
| `cr-conops-diagram` | §1 operational-concept figure (actors, environments, scenario threads); SoI stays a black box |

**Phase Gate Rule**: Stop after producing each phase's artifact and request
human review. Do not auto-advance. The user starts the next command.
Research → design is the user invoking `/cr-design-doc` (both research
files must exist). Design → implement additionally requires a `Ready`
design without the AI badge. `/cr-implement` also pauses inside the phase if the implementation
plan has gaps or problems - do not fill them. Commands never run `ready`,
`reopen`, `mark-stale`, `unset-ai` or `sign` before the user confirms. `/cr-prototype` is not a phase and does not
unlock or block `/cr-implement`.

## Communication & Anti-AI Artifact Standards

All text outputs (research notes, design docs, and code comments)
must maintain high technical density and adhere to the following:

- **Tone & Tense**: Professional, direct, concise technical English in the
  present tense. Imperative for steps, third-person objective for concepts.
- **No Meta-Narrative or Draft Backstory**: Exclude prompt history, false
  starts, draft revision logs, or speculative commentary on past author intent.
  State only the current system state, requirements, and design choices.
  Deliverable files do not mention this pipeline; see **Deliverables** above.
- **No Defensive Filler**: Eliminate conversational fluff, defensive
  justifications, and over-explanations of standard language mechanics.
- **Metadata Headers**: Badges or clean, simple HTML/Markdown headers (
  `**Date:** ...`, simple HTML blocks) are acceptable. Keep metadata
  uncluttered.
- **Design Document Scope**: §4 Architecture specifies what `/cr-implement`
  builds, so implementation never has to choose: public types, traits and
  signatures, where each lives, who owns which data, the error variants, and
  the §2 IDs each part serves. Leave out private helpers and line-level detail.
  Follow the design template for section placement and `/Users/mitchelldscott/Desktop/evasive-rc-system/.agent/cr-core/design-doc-rules.md` §4 for the
  hints; the hygiene below constrains how sections are written.
- **Strict Section Hygiene**:
    - *Requirements*: High-level structural and behavioral goals, transcribed
      from user-supplied or user-approved items only (**Human authorship**,
      above). Move file-change audits to Architecture & Impact Analysis; move
      testing rules to Verification Plan.
    - *Architecture & Overview*: Agent text is structural diagrams, concise
      bullet/content outlines, and code samples covering all relevant
      components without repeating requirement text verbatim. The prose that
      turns the outline into a description is human-written. Beside a code
      block, that text states memory placement, concurrency and ownership
      invariants, and module boundaries, and does not restate the block's type
      names, fields, or signatures.
    - *Alternatives Considered*: Frame strictly as objective technical
      tradeoffs (e.g., precision vs ergonomics), never as chronological revision
      history.
    - *Verification & Performance*: Omit inapplicable boilerplate sections (
      e.g., on-target testing when no target code is touched). Keep performance invariants
      concise (1–2 sentences for zero-cost markers).
    - *Development Plan*: Group work into 3–5 logical, high-level phases rather
      than long lists of trivial micro-steps.

> Sometimes your writing can read as overproduced: dense citation chains, long
> defensive caveats, and sweeping prior-art claims. The "artificial" risk here
> is over-sophistication, not lack of quality. To mitigate this keep changes
> concise; do not overwrite an entire paragraph just to fix the introduction.

# Project: Layer 3

Layer 3 of the control-rs ecosystem: autonomy, guidance, estimation and
mission logic for vehicle and system products. Each product is its own
directory.

## Conventions

- Run `/cr-*` commands from inside a product directory; it is the repository
  root for pipeline paths.
- A product's own instruction file overrides this one inside that product,
  including which pipeline rules apply.
- Each product's documentation holds its operational concept, which is the
  source for §1 of its designs.

## Checks

Use the product's own documented entry points.

## Simulation integrity

Simulation verifies a design; it does not demonstrate it. Apply these rules
to simulation, plant, estimator and control work, and check them in
`/cr-review … implement`.

1. A FAIL or out-of-domain verdict is a valid result. Report it. Do not change
   production code, models, scenarios, criteria, evaluators or design
   parameters to turn it into a PASS unless the user asks for that change.
2. Production code receives only the messages its interface contract defines.
   It imports nothing from simulation, scenario or verification code and never
   sees truth state, scenario identifiers, fault flags or simulation time.
3. Faults are defined in scenarios and injected at a physical layer (plant,
   sensor, link, operator). Never implement a fault response by reading the fault.
4. Never write a numeric pass threshold outside a formal requirement. If a
   criterion is missing or qualitative, stop and invoke `cr-prompt-gate`.
5. Every parameter carries provenance, source and uncertainty. Do not call a
   value measured, calibrated or validated without a linked calibration record.
6. Every evaluator ships with a negative control that fails it.
7. Single-seed runs are demonstrations. Verdicts use the full declared seed set.
8. Generated results and reports are regenerated, never edited by hand.
9. Check only what the simulator represents. Unmodeled aspects get no verdict.
10. Quarantined code produces no evidence.
11. Control changes build bottom-up: a change to a loop passes its polarity and
    margin checks before any layer is added above it.
12. Gains are derived from plant models and trim states, not chosen by hand.
    Edit the design targets; the analysis derives the gains.
