# IR Camera & LED Beacon Sensor Model

Physical model of the 4-LED 850 nm roof beacon and downward/forward pinhole IR cameras (`evader_py.geom.pinhole_frames`, `evader_py.estimation.defaults`). Upstream optical sizing and range/bearing error bounds live in [`../perception/camera-localization-sizing.md`](../perception/camera-localization-sizing.md).

## Sensor Geometry

- **Beacon layout:** 4-LED shared-edge dual triangle (`SIM_LED_LAYOUT_BODY`, `SIM_LED_TRIANGLES`) mounted on the car roof at `beacon_height_m = 0.13 m` above the car origin.
- **Camera intrinsics & distortion:** Pinhole matrix \(K = (f_x, f_y, c_x, c_y)\) with OpenCV radial/tangential distortion \((k_1, k_2, k_3, p_1, p_2)\) [1]. Sim bore IR is `1280×800` mono8 at 30 Hz, 60° HFOV.
- **Mount extrinsics:** Fixed transform \(R_{\mathrm{base\_from\_optical}}, t_{\mathrm{base\_from\_optical}}\) from `config/mounts/<config>.yaml`.

## Observation Equation

$$y_i = \pi\bigl(K,\ \mathrm{dist},\ T_{\mathrm{cam}}^{\mathrm{world}\,-1}\, T_{\mathrm{car}}^{\mathrm{world}}\, e_i\bigr) + v_i, \qquad v_i \sim \mathcal{N}(0,\ \sigma_c^2 I_2)$$

where \(e_i \in \mathbb{R}^3\) is the \(i\)-th LED in the car body frame, \(T_{\mathrm{cam}}^{\mathrm{world}}\) comes from [`quad-pose-sensors.md`](quad-pose-sensors.md), and \(\sigma_c\) is the centroid localization std (bring-up `0.3 px`, `assumed`).

Field intrinsics, lens distortion, and mount extrinsics are produced by external calibration tools. The camera driver publishes intrinsics and distortion as ROS `CameraInfo`; the companion loads the supplied mount transform from `config/mounts/field.yaml` and publishes it as static TF. Record the source, calibration record, and uncertainty with the field parameters. Simulation geometry comes from the simulator configuration and is not field calibration.

## Pipeline Contract (`camera`, `beacon`)

| Stage | Inputs (Files / Params) | Outputs (Files & Params) |
| :--- | :--- | :--- |
| **Pre: Declare** | Simulator spec or supplied field geometry, beacon layout | `models/camera.json` (intrinsics, distortion, mount, frame rate), `models/beacon.json` (`beacon_height_m`, `led_positions_body_m`, `led_triangles`, `sigma_led_m`) |
| **Pre: Fit (noise input only)** | Supplied centroid noise `sigma_c_px` or assumed bring-up value | `models/camera.json` (`noise.sigma_c_px`) |
| **Post: P1 Analyze** | Recorded MCAP bag (`/uav/beacon/observation`), `truth.jsonl`, `models/{camera,beacon}.json` | `stats/models/camera.json` (`stamp_lag_s`, reprojection `p50_px`, `p95_px`, bias `du`/`dv`, `in_fov_frac`), `stats/models/beacon.json` (`inter_led_err_px`, `all_4_visible_frac`) |
| **Post: P4 Score** | P3 MC runs, `truth.jsonl` | `verdicts/camera.json` (ranked by reprojection `p95_px` & bias) |

For camera geometry, the current pre-run CLI only emits the nominal simulation model. Its camera Fit hook copies the supplied centroid noise or uses the bring-up assumption; it does not fit geometry, process calibration images, or write mount YAML.

## Open

- Field camera intrinsics, distortion, and mount extrinsics are unmeasured; `config/mounts/field.yaml` is absent.
- The live detector uses `CameraInfo` distortion. The EKF pixel path does not use it: its retained distortion values start at zero and the measurement Jacobian does not estimate them.
- Empirical \(\sigma_c\) under sun background, glint, and motion blur.
- Final field LED layout (4-LED dual triangle is the current sim/bring-up baseline).

## References

[1] OpenCV, "Camera Calibration and 3D Reconstruction," *OpenCV 4.13.0 documentation*.

## Notebooks

- **Analysis demos** (`analysis/notebooks/beacon.ipynb`, `analysis/notebooks/camera.ipynb`): Follow the four-section `runs/<run_id>/` and `groups/<group_id>/` skeleton via `evader-py` (`beacon.ipynb`: 4-LED shared-edge dual-triangle roof layout, `SIM_LED_LAYOUT_BODY` projection, `inter_led_err_px` / `all_4_visible_frac` checks, and pooled percentile/z-score placement; `camera.ipynb`: `(du, dv)` quiver/scatter with `stamp_lag_s` slider, tilt-stratified `p50_px`/`p95_px` residuals, distortion-path check, and `verdicts/camera.json`).
- **Sizing & tuning** (`analysis/tuning/`): Manual implementation of the fitting/sizing pipeline before automation—`led_positions_body_m` / `led_triangles` / `beacon_height_m` (**Model + Bench** optical sizing verified against `inter_led_err_px` and `all_4_visible_frac` on **Bag**), `sigma_led_m` (**Bench** caliper/CAD tolerance), `noise.sigma_c_px` (**Bench + Bag** residual std decomposing per-LED shape noise from common-mode frame shift), and `stamp_lag_s` (**Bag** cross-correlation of `/uav/beacon/observation` against `/uav/mavros/local_position/odom` / TF during quad lean). Field intrinsics `K`, 5-parameter OpenCV distortion, and `config/mounts/field.yaml` extrinsics remain external calibration inputs.
