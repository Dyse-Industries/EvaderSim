# Beacon Detector

Stateless per-frame IR blob detector and P3P pose solver for the 4-LED roof beacon.

- **Algebra:** `evader_py.estimation.beacon_detector` (`detect_leds`, `solve_beacon`). No ROS imports.
- **Node:** `beacon_detector` (`ros/src/evader_perception/`), lifecycle-managed by `uav_goal_server`.
- **Layout:** `SIM_LED_LAYOUT_BODY` and `SIM_LED_TRIANGLES` in `evader_py.estimation.defaults` (4-LED shared-edge dual triangle).

```mermaid
flowchart LR
  IR["/uav/bore_ir/image_raw"] --> DET[beacon_detector]
  CI["/uav/bore_ir/camera_info"] --> DET
  DET --> OBS["/uav/beacon/observation"]
```

## Algorithm & API

```python
def detect_leds(img: np.ndarray, threshold: float, min_area: int, max_area: int) -> np.ndarray: ...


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

```text
on_ir_frame(img, K, dist):
  blobs = []
  for comp in connected_components(img >= threshold):
    if min_area <= comp.area <= max_area:
      blobs.append(intensity_weighted_centroid(comp))

  best = None  # (matched_count, rms_px, R, t, led_ids)
  for tri in triangles:
    for triple in ordered_triples(blobs):
      for (R, t) in solveP3P(layout[tri], triple, K, dist):
        if t.z <= 0 or R[2, 2] >= 0:          # behind camera or facing away
          continue
        proj = project_points(layout, R, t, K, dist)
        matches, rms = greedy_nearest_match(proj, blobs, gate_px)
        if len(matches) >= min_matched and rms <= max_rms_px:
          best = max_matches_then_min_rms(best, (len(matches), rms, R, t, matches.ids))

  if best is not None:
    publish BeaconObservation(centroids=blobs, pose=(best.R, best.t), led_ids=best.led_ids, rms=best.rms, cov=-1)
  else:
    publish BeaconObservation(centroids=blobs, pose=None)
```

## Pipeline Contract (`detector`)

| Stage | Inputs (Files / Params) | Outputs (Files & Params) |
| :--- | :--- | :--- |
| **Pre: Fit** | Bench / synthetic IR frames, recall/false-positive target, `models/{camera,beacon}.json` | `models/detector.json` (`threshold`, `min_area`, `max_area`, `match_gate_px`, `max_rms_px`, `min_matched`) |
| **Post: P1 Analyze** | Recorded MCAP bag (`/uav/beacon/observation`), `truth.jsonl`, `models/detector.json` | `stats/models/detector.json` (`pose_pos_rmse_m`, `pose_rot_rmse_rad`, `valid_pose_recall`, `mean_matched_leds`, `rms_p50_px`, `rms_p95_px`, `wrong_pose_rate`) |
| **Post: P2 Pool** | Group `stats/models/detector.json` | `groups/<id>/models/detector.json` (pooled `noise.centroid_std_px`, `noise.pose_std`, `dropout_rate`, `false_blob_rate`) |
| **Post: P4 Score** | P3 MC runs, `truth.jsonl` | `verdicts/detector.json` (ranked by `pose_pos_rmse_m`, `valid_pose_recall`, `wrong_pose_rate`) |

## Defaults & Verification

- **Bring-up defaults (untuned):** `match_gate_px = 3`, `max_rms_px = 1`, `min_matched = 4`.
- **Tests:** `evader-py/tests/test_beacon.py` and `evader-py/tests/harness/test_detector_replay.py`.
- **Open:** Gates are untuned on field frames; no field wrong-pose corpus yet.

## Notebooks

- **Analysis demo** (`analysis/notebooks/detector.ipynb`): Follows the four-section `runs/<run_id>/` and `groups/<group_id>/` skeleton via `evader-py` (frame-by-frame `detect_leds` blobs and `solve_beacon` P3P reprojection, `pose_pos_rmse_m` / `valid_pose_recall` / `wrong_pose_rate` checks with interactive `SolveLimits` sweeps, and pooled `verdicts/detector.json`).
- **Sizing & tuning** (`analysis/tuning/`): Manual implementation of detector parameter fitting before automation—`threshold`, `min_area`, and `max_area` (**Bench + Synthetic IR Frames + Bag** recall vs. `false_blob_rate` and `dropout_rate` across altitudes/lighting), and `SolveLimits` (`match_gate_px`, `max_rms_px`, `min_matched`) (**Sim + Bag Replay** trading off `valid_pose_recall`, `mean_matched_leds`, `rms_p50_px`/`rms_p95_px`, and `wrong_pose_rate`).
