---
name: cr-conops-diagram
description: >
  Draw a concept-of-operations (ConOps / OpsCon, OV-1 style) diagram in
  Mermaid for a topic or pasted text. Use when a design doc §1
  needs a figure of who uses the system, in what environment, and through
  which numbered scenario threads. System of interest stays a black box.
  Draw only what the source states. Do not write the design file.
allowed-tools: Read
---

# cr-conops-diagram

Operational-concept figure for design doc §1 (usage scenarios). Paths and
badges: `GEMINI.md`. Element definitions and the review checklist:
[references/conops-elements.md](references/conops-elements.md). Optional
publish: `cr-publish-briefing`. The human pastes the figure; this skill
does not insert it.

A ConOps diagram answers four questions from the operator's viewpoint:
**who** interacts with the system, **where** it operates, **what** crosses
its boundary, and **in what order** for each scenario. It does not answer
**how** the system works internally. Internal structure is §4 architecture
and belongs to `cr-diagram-form`.

## When this form applies

| Source contains | Use |
|:----------------|:----|
| Usage scenarios with actors, environment and exchanged items | This skill |
| Interfaces only, no scenarios or environment | Context diagram: this skill's notation, caption it "System context", omit scenario numbers |
| Internal components, signal flow, feedback loops | `cr-diagram-form` block diagram |
| Modes and transitions | `cr-diagram-form` state machine (second figure, not merged) |
| Message order between two or three parties | `cr-diagram-form` sequence diagram |

If the source has neither actors nor scenarios, stop and say what is
missing. Do not invent an operator, environment or mission.

## Procedure

1. **Extract** from the source, without inference:
   - System of interest (SoI): one name.
   - Scenarios: id `S<k>` and one-line title, in source order. In a design doc these are the §1 scenarios.
   - Actors: human roles (`Operator`, `Test engineer`), not people or job titles the source does not use.
   - External systems: hardware, software or services outside the SoI boundary.
   - Environments: operating and support settings the source names (bench, vehicle, CI, field).
   - Exchanges: for each scenario step, source, destination and the item that crosses (a noun).
2. **Classify** every exchange as information, energy/actuation or support/offline (see Notation).
3. **Number** each exchange `S<k>.<n>` in scenario order. One step, one edge.
4. **Draw** with the notation below.
5. **Check** against the checklist in the reference file. Fix or report every failure before output.

## Notation (Mermaid `flowchart LR`)

| Element | Syntax | Rule |
|:--------|:-------|:-----|
| System of interest | `SOI[["<name> (SoI)"]]` | Exactly one. No children, no internal nodes. |
| Human actor | `ID(["<role>"])` | Stadium shape. Role noun. |
| External system | `ID["<name>"]` | Rectangle. |
| Persistent data store | `ID[("<name>")]` | Cylinder. Only if the source names stored data. |
| Environment | `subgraph ID ["<kind>: <name>"]` | Contains every node located there. SoI sits in its operating environment. |
| Information / command | `A -->\|"S1.2 setpoint r"\| B` | Solid. |
| Energy, power, actuation, motion | `A ==>\|"S1.3 PWM duty"\| B` | Thick. |
| Support, maintenance, offline | `A -.->\|"S2.2 firmware image"\| B` | Dotted. |
| Legend | `subgraph KEY ["Legend"]` | Required whenever two or more edge kinds appear. |

Layout: actors on the left, SoI centre, physical plant and environment
entities on the right, support environment in its own subgraph. Default
Mermaid styling only. No colors, themes, icons or emojis.

## Drawing rules

- Black box. The SoI never shows modules, crates, tasks, threads or blocks. If the source describes them, leave them out and mention a `cr-diagram-form` follow-up.
- Every node takes part in at least one numbered exchange. No orphans.
- Every scenario has at least one exchange. Report a scenario that cannot be drawn.
- Edge labels: `S<k>.<n>` plus the item noun (`encoder count`, `setpoint r`). Not verbs, not sentences. Units or symbols only if the source gives them.
- Every edge crosses the SoI boundary or links two externals within a scenario. Exchanges between externals unrelated to any scenario are out of scope.
- Arrow direction is the direction of the item flow. Bidirectional exchanges are two edges with two step numbers.
- At most about 12 nodes. If larger, split by scenario group into Figure a/b with the same node names.
- Node IDs alphanumeric; never `end`. Quote every label.

## Chat output

1. **Type**: "Concept of operations" or "System context", with one sentence on why (source content, not taste).
2. **Scenario key**: table `ID | Scenario | Steps` mapping each `S<k>` to its source title and step range.
3. **Diagram**: one fenced `mermaid` block, no commentary inside the fence.
4. **Caption**: one present-tense sentence naming the SoI and environments. If the source is an artifact, name the file and section. Unique figure id.
5. **Omitted**: bullet list of source facts left out (internal structure, unscoped exchanges) and gaps the checklist found. Omit the heading if empty.

Target section: design doc §1 Introduction. Do not insert it.

## Example

Source: "S1 Speed regulation: the operator enters a speed setpoint on the
host PC, which forwards setpoint r to the speed controller. The controller
drives the motor driver with a PWM command; the driver applies armature
voltage to the DC motor, whose encoder count returns to the controller.
The controller streams telemetry to the host, which records it to a log.
S2 Verification: a test engineer requests a test run on CI; the CI runner
flashes the firmware image to the controller and collects test verdicts."

```mermaid
flowchart LR
    subgraph ENV ["Operating environment: lab bench"]
        OP(["Operator"])
        HOST["Host PC"]
        SOI[["Speed controller (SoI)"]]
        DRV["Motor driver"]
        MOT["DC motor + encoder"]
        LOG[("Telemetry log")]
    end
    subgraph SUP ["Support environment: CI"]
        ENG(["Test engineer"])
        CI["CI runner"]
    end
    OP -->|"S1.1 speed setpoint"| HOST
    HOST -->|"S1.2 setpoint r"| SOI
    SOI ==>|"S1.3 PWM command"| DRV
    DRV ==>|"S1.4 armature voltage"| MOT
    MOT -->|"S1.5 encoder count"| SOI
    SOI -->|"S1.6 telemetry"| HOST
    HOST -->|"S1.7 records"| LOG
    ENG -->|"S2.1 test request"| CI
    CI -.->|"S2.2 firmware image"| SOI
    SOI -.->|"S2.3 test verdicts"| CI
    subgraph KEY ["Legend"]
        K1[" "] -->|"information"| K2[" "]
        K3[" "] ==>|"energy / actuation"| K4[" "]
        K5[" "] -.->|"support / offline"| K6[" "]
    end
```

Caption: *Figure 1: Operational concept of the speed controller on the lab
bench (S1) and in CI verification (S2).* The controller's internal
estimator and PI loop are omitted; they belong in a §4 block diagram.
