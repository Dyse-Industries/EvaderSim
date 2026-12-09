# Quad Plant

Host-side quadcopter plant (`evader_py.host.plant.quad`) mapping ENU velocity + yaw-rate commands (`cmd_vel`) to true plant pose and noisy reported pose. All coefficients are `example` unless marked `measured`.

## Step Pseudocode

```text
step(state, (v_cmd_enu, yaw_rate_cmd), dt):
  a = (v_cmd_enu - state.v) / tau
  v = state.v + a * dt
  p = state.p + v * dt
  yaw_rate = state.yaw_rate + (yaw_rate_cmd - state.yaw_rate) / tau
  yaw = state.yaw + yaw_rate * dt

  # Attitude from thrust vector: a + drag + g*z_hat, tilt capped at max_tilt (30 deg)
  a_drag = c_d * norm(v_xy) * v_xy
  z_body = clamp_tilt(normalize(a + a_drag + [0, 0, g]), max_tilt)
  x_body = normalize(project_onto_plane([cos(yaw), sin(yaw), 0], z_body))
  R_plant = [x_body, cross(z_body, x_body), z_body]

  # Reported pose adds per-run attitude bias + per-frame white attitude/position noise (default 0)
  p_rep, R_rep = add_nav_noise(p, R_plant)
  return PlantState(p, v, yaw, R_plant), ReportedPose(p_rep, R_rep)
```

- **Two poses:** The filter and guidance read only `ReportedPose`; `PlantState` is truth-only.
- **Camera pose:** Bore camera mounts directly on `R_plant` / `R_rep` via `bore_camera()`.
- **Omitted:** Wind, vibration, timestamp error, ground effect, takeoff.

## Provisional SITL Lean Envelope

Measured on Gazebo / ArduCopter (`2026-12-04_19-27-34`, not field-validated):

- Tilt p50 / p95 / max: `0.7° / 8.5° / 17.3°` (`|roll|` p95 ≈ 4.7°, `|pitch|` p95 ≈ 7.0°).
- At 18 m and \(f_x \approx 1109\), p95 tilt shifts the bore image by ≈ 173 px.

## Pipeline Contract (`quad`, `follow`)

| Stage | Inputs (Files / Params) | Outputs (Files & Params) |
| :--- | :--- | :--- |
| **Pre: Fit (`quad`)** | Prior bench/field velocity-step logs (sim-run fits run in **Post**) | `models/quad.json` (`tau`, `c_d`, `max_tilt_rad`) |
| **Pre: Synthesize (`follow`)** | `models/{quad,car}.json`, design targets (FOV, trail distance, height) | `models/follow.json` (`height_m`, `trail_m`, `kp`, `kff`, `stale_s`, `yaw_rate_gain`), `config/<sim\|field>.yaml` |
| **Post: P1 Analyze** | Recorded MCAP bag (`/uav/mavros/setpoint_velocity/cmd_vel`, `/ugv/odom`), `truth.jsonl`, `models/{quad,follow}.json` | `stats/models/quad.json` (`pos_rmse_m`, `vel_rmse_mps`, `vel_lag_s`, `tilt_p50_deg`, `tilt_p95_deg`, `tilt_max_deg`), `stats/models/follow.json` (`view_err_rmse_m`, `sat_frac`, `stale_zero_frac`, `car_in_fov_frac`) |
| **Post: P4 Score** | P3 MC runs, `truth.jsonl` | `verdicts/quad.json` (ranked by `pos_rmse_m`, `vel_rmse_mps`, tilt-envelope match) |

## Open

- Measured `tau`, `c_d`, navigation noise magnitudes, and field tilt envelope.

## Notebooks

- **Analysis demo** (`analysis/notebooks/quad.ipynb`): Follows the four-section `runs/<run_id>/` and `groups/<group_id>/` skeleton via `evader-py` (MAVROS/TF `p_rep`, `R_rep` vs. `truth.jsonl` alongside pursuit lean, `bias_att_run` / `pos_rmse_m` / `att_rmse_rad` checks with attitude-vs-reprojection lag cross-correlation, and pooled `models/quad.json` / `run_placement.json`).
- **Sizing & tuning** (`analysis/tuning/`): Thrust/torque constant calibration and lean-envelope sizing.
