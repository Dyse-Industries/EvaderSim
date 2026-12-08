# Modelling core

The common interface is data, not a Python base class. Each component owns its equations, parameter names and units, and the stages it participates in. A run can contain descriptors for several components; reading one does not require importing any of their implementations.

## Model lifecycle

1. **Declare** physical quantities and configuration from identified sources. Keep the source, provenance and uncertainty of each parameter; distinguish example values from measurements.
2. **Fit**, where applicable, from identified calibration captures. **Synthesize** derived parameters from those inputs and design targets. Record the resolved configuration used by the run, not values reconstructed later from current defaults.
3. **Run** the component with its configured parameters and contracted inputs. Truth is not a runtime input to the estimator or controller.
4. **Analyze** recorded inputs and outputs (P1). Pool comparable runs (P2), draw and replay stochastic models (P3), and score against separately recorded truth (P4) where the component design defines those operations. A deterministic controller need not invent noise or implement an empty fit stage.

## Descriptor and consumer responsibilities

`models/<name>.json` describes one component: `name`, `base` (the equation or algorithm identifier), `params`, and optional `noise` and `weights`. `weights` references an external artifact by path and digest; it does not contain the learned model. Existing descriptors retain their field names and layout.

- **Producer:** Write ordinary JSON with `json.dump`. Resolve any selected example configuration explicitly before writing. Do not silently substitute example coefficients for missing recorded values.
- **Reader:** Use `json.load` to obtain the stored fields. A directory helper may enumerate descriptors by file stem; it neither instantiates models nor adds defaults.
- **Typed consumer:** Validate the fields its chosen `base` needs. For example, a camera consumer converts mount and distortion arrays to its geometry type; a reporting tool can read the same JSON without NumPy. Report a missing required field as such. If a legacy descriptor needs an assumption for replay, record that assumption separately from observed configuration.
- **Weights consumer:** Use the backend's native loader only when the component needs the weights. Reading metadata does not load a checkpoint.

## Shared utilities

The shared weights-tag utility resolves a component’s tag name to its weights directory or the path of a named artifact within it (`weights_root/<component>/<tag>/`). It returns paths without loading weights; an unknown tag produces a lookup error rather than selecting another tag. This path convention is unrelated to post-run `cohort_id` grouping.

Tag lookup locates an artifact; manifest hashing verifies its contents. The manifest hashes parameter data using a consistent JSON encoding and hashes external artifacts from their bytes. Compare a computed weights digest with the declared digest: a mismatch is an integrity error, and an unavailable file leaves the digest unverified. Neither condition changes what the JSON reader returns.

The [pipeline design](pipelines.md) owns orchestration, `cohort_id` derivation, and the `runs/` / `cohorts/` layout. Individual component designs own their stage inputs, outputs, conversions and metrics.
