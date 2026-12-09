# Quad Pose Sensors (IMU & Compass)

Models the quadcopter's onboard pose and attitude estimate (IMU + compass fused by ArduCopter EKF3 and published via `/uav/mavros/local_position/odom` and TF `map` → `uav/base_link`) as a sensor input to camera extrinsics, EKF projection, and FPV attitude inversion.

## Sensor Contract

- **Provided:** Quad position \(p_{\mathrm{quad}}^{\mathrm{world}}\), orientation \(R_{\mathrm{world\_from\_base}}\), and body/ENU velocity \(v_{\mathrm{quad}}^{\mathrm{world}}\) at capture stamp.
- **Consumers:**
  - `ugv_estimator`: looks up `map` → `uav/bore_ir_optical` at beacon capture stamp (`tf_wait_s = 0.2 s`).
  - `camera-attitude-dynamics.md`: inverts \(R_{\mathrm{world\_from\_base}}\) to nadir/smooth reference.
  - `evader_operator/fpv`: uses attitude for image warp and velocity for zoom lead.

## Error Model (Host & Field)

```text
reported_pose(p_true, R_true):
  R_rep = R_true @ exp(bias_att_run + N(0, sigma_att^2))   # per-run roll/pitch/yaw bias + white noise
  p_rep = p_true + N(0, sigma_pos^2)                       # white position noise
  return p_rep, R_rep
```

- **Commanded lean vs. sensor noise:** Under pursuit, true quad lean (SITL p95 ≈ 8.5°, max ≈ 17.3°) dominates raw image motion; IMU/compass noise is additive on top of that lean ([`../simulation/quad-plant-design.md`](../simulation/quad-plant-design.md)).
- **Current status:** `bias_att_run`, `sigma_att`, and `sigma_pos` default to `0` in host checks (`example`, unmeasured). No pose covariance is published on TF or fused into the EKF yet.

## Pipeline Contract (`quad_pose_sensor`)

| Stage | Inputs (Files / Params) | Outputs (Files & Params) |
| :--- | :--- | :--- |
| **Pre: Fit** | Static bench IMU/EKF3 log (no sim run) | `models/quad.json` (`noise.att_noise_std_rad`, `noise.pos_noise_std_m`) |
| **Live** | `config/<sim\|field>.yaml` (`tf_wait_s`) | TF `map` → `uav/base_link` lookups in `ugv_estimator` |
| **Post: P1 Analyze** | Recorded MCAP bag (`/uav/mavros/local_position/odom`), `truth.jsonl` | `stats/models/quad.json` (`bias_att_run`, reported-vs-truth `pos_rmse_m`, `att_rmse_rad`) |
| **Post: P2 Pool** | Group `stats/models/quad.json` | `groups/<id>/models/quad.json` (pooled flight `noise.att_noise_std_rad`, `noise.pos_noise_std_m`) |

## Open

- Measure IMU/compass attitude bias, noise, and yaw drift on field hardware.
- Characterize timestamp lag between camera capture and MAVROS pose/TF stamps.
- Decide whether quad pose covariance should enter EKF measurement covariance \(R\).

## Notebooks

- **Analysis demo** (`analysis/notebooks/quad.ipynb`): Follows the four-section `runs/<run_id>/` and `groups/<group_id>/` skeleton via `evader-py` (MAVROS/TF `p_rep`, `R_rep` vs. `truth.jsonl`, `bias_att_run` / `pos_rmse_m` / `att_rmse_rad`, attitude-vs-reprojection lag cross-correlation, and pooled `models/quad.json` / `run_placement.json`).
- **Sizing & tuning** (`analysis/tuning/`): Manual implementation of sensor noise fitting before automation—`noise.att_noise_std_rad` and `noise.pos_noise_std_m` (**Bench** static IMU/EKF3 logs in `Pre: Fit`, pooled with **Bag** flight residuals in `Post: P2 Pool`), and per-run `bias_att_run` on $SO(3)$ (**Bag** in `P1 Analyze`).
