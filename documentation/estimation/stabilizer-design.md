# Observation attitude stabilize (stabilizer)

![Date Badge](https://img.shields.io/badge/Date-December_5,_2026-blue)
![Author Badge](https://img.shields.io/badge/Author-@MitchellDScott-blueviolet)
![AI Badge](https://img.shields.io/badge/AI-Generated-red)
![Design Status Badge](https://img.shields.io/badge/Design%20Status-Draft-orange)

Related: [`../perception/beacon-detector-design.md`](../perception/beacon-detector-design.md), [`evader-ekf-design.md`](evader-ekf-design.md), [`../simulation/fpv-design.md`](../simulation/fpv-design.md), [`../perception/research/camera-dejitter.json`](../perception/research/camera-dejitter.json).

---

### 1. Introduction

- Derotate a downward camera observation from measured lean toward a yaw-preserving nadir optical frame so roll/pitch does not move beacon centroids across the association gate.
- Scope is the geometric warp and the matching virtual camera pose. Association policy, gates, and lock live in the measurement model and filter.
- This is not a predictive gate and does not invent association rules.

---

### 2. Requirements

- This document assigns no requirement identifiers.
- Behavior is in §4.

---

### 3. Technical Overview

- Observation-level: `evader_py.estimation.stabilizer` warps centroids; `nadir_camera_inputs` rewrites camera rotations so projection matches. Live path: `ugv_estimator`.
- Image-level display: `evader_py.estimation.attitude_warp` in the FPV prestep (`../simulation/fpv-design.md`). Never feeds the detector.
- Host path: `Estimator.run(..., stabilize=True)`.

```mermaid
flowchart LR
  CamPose[camera attitude] --> Corr[R_corr]
  Cent[raw centroids] --> Warp[warp u' ~ K R_corr Kinv u]
  Corr --> Warp
  Warp --> StabObs[nadir-frame centroids]
  CamPose --> Nadir[nadir camera pose]
  StabObs --> EKF[pixel update]
  Nadir --> EKF
```

---

### 4. Architecture

#### 4.1 Correction

```python
def correction_from_base(
    R_world_from_base: np.ndarray,
    R_base_from_optical: np.ndarray,
    *,
    ref: str = "nadir",
    R_smooth: np.ndarray | None = None,
    smooth_alpha: float = 0.1,
) -> tuple[np.ndarray, np.ndarray, np.ndarray | None]: ...
```

- Reference: `nadir` (yaw-only base) or `smooth` (spherical EMA of recent attitude).
- \(R_{\mathrm{corr}} = R_{\mathrm{ref}}^{\mathsf{T}} R_{\mathrm{cam}}\). Full correction; no angle clamp.

#### 4.2 Observation warp

```python
def stabilize_observations(
    inputs: Sequence[dict],
    observations: Sequence[dict],
    seeds: Any,
) -> list[dict]: ...


def nadir_camera_inputs(inputs: Sequence[dict], seeds: Any) -> list[dict]: ...
```

- Apply \(u' \sim K\, R_{\mathrm{corr}}\, K^{-1}\, u\) to each centroid.
- Caller runs the filter on nadir camera poses with the warped observations.

#### 4.3 Display image warp

- FPV applies `attitude_warp` on downward RGB before LED CoM crop. Estimation topics stay raw.

---

### 5. Alternatives

| Alternative | Why not chosen |
| :--- | :--- |
| Predictive association gate | Changes the measurement model; out of scope here |
| Widen `gate_px` alone | Wrong-LED pairs under lean; rejected in the measurement design |
| Warp into detector as the only path | Optional; observation-level and image-level both use the same math |

---

### 6. Verification

- Unit: `evader-py/tests/test_attitude_warp.py` (identity, lean recovery, smooth ref).
- Harness: `tests/harness/test_stabilizer_pursuit_tilt.py` lean-mismatch recovery on P1 folders when present (relative to the yaw-only failure mode; no absolute PASS bound).


---

### 7. Performance

- One 3×3 homography per centroid set (or one `warpPerspective` per image). Cost follows frame rate.

---

### 8. Risks & Open Questions

- Uncompensated pursuit tilt with stabilize off collapses association under detector-only \(R\) and `gate_px = 5` (bag `2026-12-04_19-27-34`). That is an estimator open risk, not a bound of this design.
- Stamp lag between image and odom misaligns the warp.
- Image-level remaps of stabilized IR into `beacon_detector` are not used. The live path derotates centroids inside `ugv_estimator` so FPV and the detector stay on raw images.

---

### 9. Development Plan

| Phase | Delivers | Status |
|:------|:---------|:-------|
| 1. Attitude math | `attitude_warp`, observation stabilizer | Written |
| 2. Host flag | `Estimator.run(stabilize=True)` | Written |
| 3. Estimator wire | `ugv_estimator` observation-level stabilize | Written |
| 4. FPV display | attitude warp prestep in `evader_operator.fpv_bore_mux` | Written |

---

### 10. Revision History

| Revision | Date | Author | Description |
|:---------|:-----|:-------|:------------|
| 1.0 | December 5, 2026 | Claude | Lean stabilizer: nadir derotation only; no clamp or predictive gate. |
| 1.1 | December 5, 2026 | Claude | Wire observation-level stabilize into `ugv_estimator`; FPV and detector stay raw. |
