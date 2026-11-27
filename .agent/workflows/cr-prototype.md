---
name: cr-prototype
description: Utility (not a gate) for the pipeline. Translates an existing design doc into a host-side numerical oracle under the prototype oracle path (default examples/prototypes/<project>/<slug>/). Python (numpy/scipy) by default; MATLAB only if the one-liner asks. Does not replace /cr-implement and does not require `Ready`.
---

# /cr-prototype <project>/<slug> ["<one-line focus>"]

Paths and invocation shape: Canonical contract in `GEMINI.md`.

Invoke the `cr-resolve-topic` skill before doing anything else.

**Role:** Utility, not a pipeline phase. Translate the design doc's algorithm
into a host-side numerical equivalent so humans can check numerics and so
later Rust tests can use it as an oracle. Does not replace `/cr-implement`.
Does not require `Ready`: a `Draft` design is enough.

*The one-liner is optional focus (which algorithm, which smoke case). It
also selects language: MATLAB only when it asks (e.g. `"matlab"`, `"python
and matlab"`). Default is Python. If a prototype directory already exists,
treat the one-liner as maintenance (regenerate from the current design).
The one-liner is never a named-method search.*

## Gathering source

Resolve the design artifact via `cr-resolve-topic`. If neither design
filename exists, stop and tell the user to run
`/cr-design-doc <project>/<slug>` first.

The research pair is optional context for equations, not a substitute for
the design. Do not invent steps the design does not state. Original project
choices in the design may be prototyped. Do not add a novelty banner to
the README.

## Languages

- Default: **Python** (`numpy` / `scipy` as needed). One file is enough
  unless the design has two separable algorithms.
- **MATLAB** only when the one-liner asks for it.

## Writing

Write **only** under the prototype oracle path (`GEMINI.md`):

- `README.md` - one short paragraph: host oracle derived from which design
  file; not the project API; how to run. Do not mention this
  pipeline.
- `<slug>.py` - always. Include a tiny `__main__` / driver that runs a
  numeric smoke case taken from the design's Verification section when
  one exists.
- `<slug>.m` - only if MATLAB was requested. Same smoke case.

Do not add these paths to the workspace build. Do not write project code. Do not
modify research or design docs. Do not invent numerical methods, defaults,
or extra pipeline stages the design omits. Do not start `/cr-implement`.

## Handoff

When the files are written, stop and tell the user:
1. 2–3 sentence summary of what the oracle implements
2. File paths and how to run them
3. That `/cr-implement <project>/<slug>` remains a separate,
   `Ready`-gated step. The prototype does not unlock implementation.

Do not proceed to implementation yourself.
