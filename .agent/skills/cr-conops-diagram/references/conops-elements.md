# ConOps diagram: elements and review checklist

## Terms

| Term | Meaning in this skill |
|:-----|:----------------------|
| ConOps | Concept of operations. Describes a system from the users' viewpoint: who uses it, where, for what, and in which scenarios. Lineage: IEEE Std 1362 (ConOps document guide), ISO/IEC/IEEE 29148 (ConOps at organization level, OpsCon at system level), DoDAF OV-1 (high-level operational concept graphic), NASA Systems Engineering Handbook (ConOps as a technical-requirements input). |
| OpsCon | Operational concept of one system. A design doc's §1 is an OpsCon; this skill draws its figure. |
| System of interest (SoI) | The thing the design doc specifies. Drawn as one black box. |
| Actor | A human role that initiates or receives an exchange. |
| External system | Anything outside the SoI boundary that exchanges items with it or with an actor in a scenario: plant hardware, host tools, CI, other crates used as black boxes. |
| Environment | The setting in which nodes are located during a scenario (operating, support, test). |
| Scenario thread | Ordered exchanges `S<k>.1 … S<k>.n` that realize one usage scenario. |
| Exchange | One item crossing between two nodes: information, energy/actuation or support material. |

## Distinguish from neighbouring figures

| Figure | Shows | Does not show |
|:-------|:------|:--------------|
| ConOps / OV-1 | Actors, environments, exchanges, scenario order | SoI internals, timing, protocols |
| System context | SoI boundary and interfaces | Scenarios, order, environments (optional) |
| Block diagram | Internal signal flow, transfer functions, feedback | Actors, environments |
| Sequence diagram | Message timing between a few parties | Environment, energy flow |

A figure that mixes rows of this table is incorrect. Split it.

## Review checklist

Each item is pass/fail. Report every failure under **Omitted** or fix it.

**Fidelity**
1. Every node, edge and label traces to a sentence in the source.
2. No actor, external system, environment or exchange is inferred.
3. Each source scenario appears as a thread, or is listed as not drawable with the reason.

**Viewpoint and boundary**
4. Exactly one SoI node; it has no internal structure.
5. The SoI boundary is unambiguous: every node is either the SoI or external.
6. No architecture terms on the figure (module, trait, task, ISR, crate path).

**Completeness**
7. Every node participates in at least one exchange.
8. Every exchange has a direction, a step number and an item noun.
9. Step numbers are contiguous within each scenario and start at 1.
10. Every node sits in exactly one environment subgraph, or the source names no environment and none is drawn.

**Notation**
11. Shapes and edge styles match the Notation table; one meaning per shape.
12. A legend is present whenever two or more edge kinds appear.
13. Default styling; no color carries meaning.

**Legibility**
14. At most about 12 nodes; otherwise split into lettered figures.
15. Labels are short nouns or symbols; no sentences, no trailing punctuation.
16. The Mermaid block parses (quoted labels, alphanumeric IDs, no `end` ID).

**Caption**
17. One present-tense sentence naming the SoI and environments, with a unique figure id and the source file and section when applicable.
