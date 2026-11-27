---
name: cr-diagram-form
description: >
  Choose and draw a Mermaid diagram in the domain's canonical
  notation. Use from /cr-diagram or when a design doc needs a figure instead
  of a wall of text. Control-flow, UML class/state/sequence, or classic
  left-to-right block diagrams with summing junctions. Draw only what the
  source states. Do not write the design file.
allowed-tools: Read
---

# cr-diagram-form

Canonical notation picker. Paths: `GEMINI.md`. Optional publish:
`cr-publish-briefing`. The human pastes into the design doc; this skill does
not insert the figure.

## Pick exactly one form

Do not default to a generic flowchart when a domain notation exists. If the
source contains two distinct views, emit two diagrams rather than a mashup.

| Subject | Canonical form | Mermaid |
|:--------|:---------------|:--------|
| Algorithms, branching, procedures, decision trees | Control-flow flowchart | `flowchart TD` |
| Discrete modes, mode transitions | UML state machine | `stateDiagram-v2` |
| Software types, traits, modules, crate layout | UML class / package | `classDiagram` |
| Calls, messages, protocols, request/response over time | UML sequence | `sequenceDiagram` |
| Dynamic systems, plants, controllers, estimators, signal flow, feedback | Classic block diagram (left-to-right, summing junctions, transfer-function blocks) | `flowchart LR` |
| Data records, fields, relations | ER | `erDiagram` |
| Usage scenarios: actors, environments, exchanges across the system boundary | Concept of operations (OV-1 style) | Invoke `cr-conops-diagram` |

Do not use mind maps, pie charts, or decorative layouts. Do not use
`block-beta` when `flowchart LR` can draw a standard control block diagram.

## Patterns

**Control flow** - top-down; diamonds for decisions; rectangles for actions;
every branch labeled.

```mermaid
flowchart TD
    A[Measure] --> B{Within bound?}
    B -->|yes| C[Hold]
    B -->|no| D[Update]
```

**UML hierarchy** - `<<trait>>`; `..|>` for impls; composition/aggregation only
when the source states ownership. No method lists unless specified.

```mermaid
classDiagram
    class Estimator {
        <<trait>>
        +predict(u)
        +update(z)
    }
    KalmanEstimator ..|> Estimator
```

**Classic block diagram** - left-to-right; rectangles for `C(s)` / `P(s)` /
plant / estimator; `((+))` / `((-))` for summing junctions; signed feedback
`|−|` rather than color.

```mermaid
flowchart LR
    r[r] --> sum((+))
    sum --> C["C(s)"]
    C --> P["P(s)"]
    P --> y[y]
    y --> H["H(s)"]
    H -->|−| sum
```

## Drawing rules

- Draw only what the source states. No implied blocks or extra feedback paths.
- One concern per diagram. Small and accurate over large and crowded.
- Node IDs alphanumeric; quote labels with parentheses, commas, or `<>`. Never `end` as a node ID.
- Default Mermaid styling. No custom colors, themes, or emojis.
- Labels are short identifiers or transfer-function names, not sentences.

## Chat output

1. **Type** - form chosen and one-sentence reason (subject matter, not taste).
2. **Diagram** - one fenced `mermaid` block per diagram, no commentary inside the fence.
3. **Caption** - one present-tense sentence. If the source was an artifact, name the file and section. Unique figure ids when others already exist.

If a design doc exists, note the template section the diagram would belong in
(usually Architecture). Do not insert it.
