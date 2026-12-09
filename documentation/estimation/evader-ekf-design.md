# Evader EKF

Lead design for the car state estimator. Integrates the car process model ([`car-dynamics-proposal.md`](car-dynamics-proposal.md)) and beacon pixel measurement model ([`ekf-measurement-model-design.md`](ekf-measurement-model-design.md)) inside `evader_py.estimation.ekf` and the `ugv_estimator` ROS 2 node (`ros/src/evader_estimation/`). Quad roll/pitch tilt is handled directly through the full 3D camera pose in the measurement model (no nadir centroid warping).

## Integration Pseudocode

```text
on_rc_in(rc):
  u_held = rover_manual_rc(rc)                         # (steer, throttle) in [-1, 1]

on_predict_timer():
  if estimate is not None:
    estimate = predict(estimate, u_held, process)      # RK2 step + jacobian_step + Q
    publish /ugv/odom, TF(map -> ugv/base_link)

on_beacon_observation(obs, stamp):
  cam_pose = lookup_tf(map -> camera_optical, stamp)
  if cam_pose is None:
    return

  if estimate is None or (stamp - last_fix) > lost_after_s:
    if obs.pose_valid:
      estimate = init_from_pose(cam_pose * obs.pose)   # warm start only; no update
      last_fix = stamp
      publish /ugv/odom, TF(map -> ugv/base_link)
    return

  while estimate.t < stamp:
    estimate = predict(estimate, u_held, process)

  draft = pixel_measurement(estimate, obs.centroids, obs.led_ids, cam_pose, gate_px)
  if draft is not NoMeasurement:
    # S = H P H^T + R, K = P H^T S^-1, x += K y, P = (I - K H) P
    estimate = correct_pixels(estimate, obs.centroids, draft, gate_px)
    last_fix = stamp
  publish /ugv/odom, TF(map -> ugv/base_link)
```

- Working precision is `float64`. Pixel Jacobian is nonzero for `X`, `Y`, `phi`, and `cg_height` (when present).
- `correct_pose` (SO(3) residual with 6-DOF χ²₉₅ NIS gate `POSE_NIS_GATE_95`) exists in `evader_py.estimation.ekf` but is unused as a recurring update.

## Node I/O (`ugv_estimator`)

- **In:** `/uav/beacon/observation`, `/ugv/mavros/rc/in`, TF (`map` → `uav/base_link` → camera optical).
- **Out:** `/ugv/odom` (`nav_msgs/Odometry`, unmeasured covariances `-1`), TF `map` → `ugv/base_link`, `/ugv/track_status` (`ACQUIRING`, `LOCKED`, `COASTING`, `LOST`).
- Reads no truth state, scenario ID, or fault flag.

## Pipeline Contract (`estimator`)

| Stage | Inputs (Files / Params) | Outputs (Files & Params) |
| :--- | :--- | :--- |
| **Pre: Synthesize** | Design targets (`chi2_alpha`), `models/{car,camera,detector}.json` | `models/estimator.json` (`gate_px`, `initial_std`, `noise.process_noise_std`, `noise.cam_sigma_px`, `noise.pose_std`) |
| **Live** | `config/<sim\|field>.yaml` (`lost_after_s`, `locked_hold_s`, `with_calibration`), `models/estimator.json` | `/ugv/odom`, `/ugv/track_status`, TF `map` → `ugv/base_link` |
| **Post: P1 Analyze** | Recorded MCAP bag, `truth.jsonl`, `models/estimator.json` | `stats/models/estimator.json` (`pos_rmse_m`, `pos_median_m`, `heading_rmse_rad`, `nees_in_95_frac`, `nis_in_95_frac`, `assoc_rate`, `wrong_pair_count`, `locked_frac`, `coasting_frac`, `lost_frac`) |
| **Post: P4 Score** | P3 MC runs, `truth.jsonl` | `verdicts/estimator.json` (ranked by `pos_rmse_m` & `heading_rmse_rad` paired with `|nees_in_95_frac - 0.95|` / `|nis_in_95_frac - 0.95|`) |

## Verification & Tests

- **Ideal host (`evader scenario`, 20 seeds):** NEES and NIS per DOF inside 95% band on ≥90% of counted steps; 0/20 wrong-LED-pair seeds.
- **SITL & P1–P4 replay:** `ugv_estimator` runs under `companion.launch.py config:=sim`; offline bag replay and pooling follow [`../pipelines.md`](../pipelines.md).

## Open Risks

- `PROCESS_NOISE_STD`, `sigma_c = 0.3 px`, and `example_parameters()` are unmeasured bring-up values.
- Rodrigues wrap near 180° nadir viewing on `correct_pose`.
- Calibration states (`with_calibration`, `/ugv/model_param`) are not wired into the node.

## References

[1] G. Welch and G. Bishop, "An Introduction to the Kalman Filter," UNC Chapel Hill, Tech. Rep. TR 95-041, Apr. 2004.
[2] F. L. Lewis, L. Xie, and D. Popa, *Optimal and Robust Estimation*, 2nd ed. CRC Press, 2008, pp. 273–275, 283.

## Notebooks

- **Analysis demo** (`analysis/notebooks/estimator.ipynb`): Follows the four-section `runs/<run_id>/` and `groups/<group_id>/` skeleton via `evader-py` (bag replay or `evader scenario` ideal-model run with provenance banner, `/ugv/odom` vs. truth shaded by `/ugv/track_status`, `1σ`/`2σ` envelopes, NEES/NIS against `χ²(2)`/`χ²(6)` with gate-conditioned `γ(τ, m)` toggle, candidate comparison, and `grade/verdict.json`).
- **Sizing & tuning** (`analysis/tuning/`): Manual implementation of filter tuning before automation:
  - `PROCESS_NOISE_STD` (**Model + Bag Replay** across 20-seed `evader scenario` and 3–5 s / 30 s coast bags until NEES/DOF is inside 95% $\chi^2$ on $\ge 90\%$ of steps) and `initial_std` (**Model + Bag** matched to `detector.json` `noise.pose_std`).
  - Gating (`gate_px` and frame NIS $\chi^2_{0.999}(2m)$ / split 2-DOF + 6-DOF) and reseed rule `N` (`30`–`60` consecutive rejections + pose stability) (**Model + Bag Replay** against 15–30 px spike tests, $\gamma(\tau, m)$ contraction bounds, `0/20` wrong-LED-pair seeds, and nominal tilted bags).
  - `lost_after_s` / FOV-scaled `pos_std` threshold and `locked_hold_s` (**Sim Layer 1 & 3 + Bag** across 30 s coasts and SITL re-acquisition Cases A–C) and range fusion $\sigma_Z$ ablation (**Model + Bag**).
