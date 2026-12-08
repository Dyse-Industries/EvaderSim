# Opt-In ML / TensorFlow Backend Proposal

**Status:** Active proposal (on hold; reconcile `.tflite` vs. ONNX Runtime target on Raspberry Pi during review)

## Summary

Keep `evader-py` core dependencies minimal (`numpy`, `opencv-python-headless`) and keep the pipeline contract at the **artifact boundary** (`models/<name>.json` + `host.manifest` SHA-256), rather than introducing a mandatory Python ABC or forcing TensorFlow onto all analytical models. Models that use deep learning or autodiff opt into an optional `[ml]` dependency group in `evader-py/pyproject.toml` (installed in the host/training Docker image, omitted from the companion runtime image).

## Training (`Pre: Fit`) & Checkpointing

- Learned models implement `Pre: Fit` using TensorFlow/Keras (`Model.fit`, callbacks, checkpoints) inside `host.design` / model-specific fit entry points.
- Intermediate checkpoints and training logs stay in the fit working directory.
- `Pre: Fit` emits `models/<name>.json` referencing the final exported weights/model path; `host.manifest` records its SHA-256 so `pool` / `sample` / `grade` group runs by exact model weights.

## Deployment Export

- **Companion / Pi models:** Export to a lightweight inference format (ONNX Runtime `.onnx`—recommended in the newer Pi runtime note—or `.tflite` / pure-NumPy JSON parameters; pick one canonical Pi runtime before implementation) so the companion image does not require full TensorFlow/PyTorch.
- **Host-only models:** `.keras` / `SavedModel` is acceptable when inference only runs in `evader analyze` / `evader sample`.
- **Runtime wrapper:** Each model's `evader_py` module loads `models/<name>.json` + the exported artifact and exposes its existing domain interface (`step`, `detect`, etc.).

## Planned Documentation Updates

1. `documentation/pipelines.md` (`Model Contract Template`): Document the optional `Pre: Fit` ML path (training inputs, checkpointing, exported artifact path in `models/<name>.json`, and `host.manifest` hashing).
2. Per-model design docs using ML/autodiff: Add a **Training & Export Spec** section covering dataset & provenance, training (loss, optimizer, stopping/checkpoint criteria, seed policy), export format & runtime target, and acceptance/negative-control gate.

## Exploratory Sub-Note: Distilled SITL Surrogate

- **Autopilot distillation:** Train a compact causal transformer surrogate on full ArduCopter and ArduRover SITL rollouts to approximate the closed-loop firmware behavior directly in lockstep host steps, eliminating multi-process SITL IPC bottlenecks during high-throughput rollouts.
- **Unified vehicle + physics surrogate:** Longer-term extension into a single learned SITL world model covering both vehicle control firmware and rigid-body/contact physics behind the existing MAVLink/RC/sensor SITL interface.
- **Scope:** High-risk, long-horizon research item; full ArduPilot SITL remains the ground-truth verification reference for flight-critical behavior, mode transitions, and failsafes.
