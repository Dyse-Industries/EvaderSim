# Beacon detector (beacon-detector)

![Date Badge](https://img.shields.io/badge/Date-December_5,_2026-blue)
![Author Badge](https://img.shields.io/badge/Author-@MitchellDScott-blueviolet)
![AI Badge](https://img.shields.io/badge/AI-Generated-red)
![Design Status Badge](https://img.shields.io/badge/Design%20Status-Draft-orange)

Related: [`../algorithms.md`](../algorithms.md), [`camera-localization-sizing.md`](camera-localization-sizing.md), [`../estimation/evader-ekf-design.md`](../estimation/evader-ekf-design.md).

---

### 1. Introduction

- One bore IR frame in, one `BeaconObservation` out. The observation is in the camera optical frame and stamped with the capture time.
- Scope is blob detection and the P3P pose solve. Association gates and filter lock live in the estimator.
- Nominal path: threshold the mono8 image, take intensity-weighted blob centroids, solve P3P on one LED triangle, project every LED and match it to a blob, keep the pose the most LEDs agree on.

---

### 2. Requirements

- This document assigns no requirement identifiers.
- Behavior is in §4.

---

### 3. Technical Overview

- Algebra: `evader_py.estimation.beacon` (`detect_leds`, `solve_beacon`). No ROS imports.
- Node: `beacon_detector` in `evader_perception`. Publishes while the goal server has activated it.
- Layout and triangles: `SIM_LED_LAYOUT_BODY` and `SIM_LED_TRIANGLES` from `evader_py.estimation.example_coefficients` (4-LED shared-edge layout).
- Stateless per frame. Does not read UAV pose, truth, or fault flags.

```mermaid
flowchart LR
  IR["/uav/bore_ir/image_raw"] --> DET[beacon_detector]
  CI["/uav/bore_ir/camera_info"] --> DET
  DET --> OBS["/uav/beacon/observation"]
```

---

### 4. Architecture

#### 4.1 Detect

```python
def detect_leds(img: np.ndarray, threshold: float, min_area: int, max_area: int) -> np.ndarray: ...
```

- Binary threshold on mono8, connected components, intensity-weighted centroid per blob whose area is in `[min_area, max_area]`.

#### 4.2 Solve

```python
@dataclass(frozen=True)
class SolveLimits:
    gate_px: float
    max_rms_px: float
    min_matched: int


def solve_beacon(
    points: np.ndarray,
    layout: np.ndarray,
    K: np.ndarray,
    dist: np.ndarray,
    triangles: Sequence[Sequence[int]],
    limits: SolveLimits,
) -> tuple[np.ndarray, np.ndarray, list[int], float] | None: ...
```

- For each triangle and each ordered choice of three blobs, `cv2.solveP3P` yields up to four poses.
- Drop a pose with the beacon behind the camera (`t_z ≤ 0`) or facing away (`R[2,2] ≥ 0`).
- Project every LED; greedy nearest unused blob within `gate_px`.
- A candidate needs at least `min_matched` matches and RMS ≤ `max_rms_px`.
- Best candidate: most matches, then lowest RMS. Returns `(R, t, ids, rms_px)` or `None`.

#### 4.3 Node publish

- With a pose: centroids, `led_ids`, position, orientation, `reprojection_rms_px`. Pose covariance is unmeasured (`-1`).
- Without a pose: centroids alone (estimator may still associate).
- Bring-up defaults: `match_gate_px=3`, `max_rms_px=1`, `min_matched=4`. Not tuned on sim or field frames.

---

### 5. Alternatives

- None selected.

---

### 6. Verification

- Unit: `evader-py/tests/test_beacon.py` (detect centroids, exact-pixel solve, render→detect→solve).
- Harness: `tests/harness/test_detector_replay.py` — synthetic recover on P1 poses, bag centroid sanity, optional bag-image redetect.
- No numeric field pass bound is set here.

---

### 7. Performance

- Work scales with blob count × triangle count × P3P hypotheses. Image size stays with the camera.

---

### 8. Risks & Open Questions

- Bring-up gates are untuned on sim and field frames.
- No field wrong-pose corpus. The layout notebook is not this design.
- Attitude stabilize of the IR image before detect is a separate component (`../estimation/stabilizer-design.md`); this detector stays on the optical frame it is given.

---

### 9. Development Plan

| Phase | Delivers | Status |
|:------|:---------|:-------|
| 1. Library solve | `evader_py.estimation.beacon` | Written |
| 2. ROS node | `beacon_detector` lifecycle node | Written |

---

### 10. Revision History

| Revision | Date | Author | Description |
|:---------|:-----|:-------|:------------|
| 1.0 | December 5, 2026 | Claude | Lean detector design: P3P → project → match → most matches. |
