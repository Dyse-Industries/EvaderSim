# Analysis

Interactive GNC and algorithm notebooks. Post-run scored analysis is the `evader` command (`evader-py`); its output is under `sim/results/analysis/`.

All notebooks load data, models, and replay helpers directly from `evader-py` and `evadersim-py` without extra loader/saver modules.

## End-user analysis demos (`notebooks/`)

Run the notebooks in Docker: `cd sim && docker compose --profile notebook up notebook`, then open the http://127.0.0.1:8888/ link with the token from its log. More in [`../documentation/compose.md`](../documentation/compose.md).

Each notebook exercises one `evader-py` model or subsystem over the `evader analyze` / `evader score` directory contract (`runs/<run_id>/` and `groups/<group_id>/`), with no ROS or Docker required. Every notebook follows the same four-section skeleton:

1. **Choose single run:** Select `runs/<run_id>/` from `index.json` and load `models/<name>.json`, `stats/models/<name>.json` (or `stats/mission.json`), and `series/*.jsonl`.
2. **Show viz/replay:** Interactive replay or geometric visualization against `truth.jsonl`.
3. **Show analysis/checks:** Per-run metrics, residual diagnostics, and model-specific consistency checks.
4. **Show pool/roll-out result:** Group-level `groups/<group_id>/models/<name>.json`, `run_placement.json`, P3 Monte Carlo draws (`mc/draw_*/`), and `verdicts/<name>.json` (or `grade/verdict.json`).

| Notebook | Covers |
| :--- | :--- |
| `beacon.ipynb` | 4-LED shared-edge dual-triangle roof geometry, image-plane projection, and inter-LED spacing residuals |
| `camera.ipynb` | Pinhole intrinsics, distortion, `stamp_lag_s` offset sweep, and tilt-stratified reprojection residuals |
| `car.ipynb` | Open-loop `rk2_kinematic` / `rk2_dynamic` rollout fan, speed/throttle residuals, and P3 MC horizon ranking |
| `detector.ipynb` | `detect_leds` blobs, `solve_beacon` P3P reprojection, `SolveLimits` sweeps, and dropout/false-blob rates |
| `estimator.ipynb` | EKF `/ugv/odom` vs. truth, `1σ`/`2σ` envelopes, NEES/NIS (`χ²(2)`/`χ²(6)`), and candidate comparison |
| `follow.ipynb` | UAV-vs-UGV FOV retention, `COASTING` → `LOCKED` re-acquisition, and `LOST` timeout behavior |
| `quad.ipynb` | MAVROS/TF quad pose vs. truth, pursuit lean envelope, and attitude-vs-reprojection lag correlation |
| `rc_mapping.ipynb` | Raw `/ugv/mavros/rc/in` to normalized `(steer, throttle)` mapping, saturation, deadzone, and rate checks |

## Tuning and development notebooks (`tuning/`)

Sizing studies, parameter sweeps, layout optimization, and calibration notebooks live under `analysis/tuning/` (separate from the end-user analysis demos in `notebooks/`).

These notebooks serve as the **manual implementation of the automated pipeline** (`Pre: Fit` / `Synthesize` and `Post: P1 Analyze` / `P2 Pool` / `P3 MC`): they demonstrate and validate that each parameter fit, sizing calculation, or scoring rule works on `model`, `sim`, `bag`, or `bench` data before it is promoted into automated `evader-py` / `evadersim-py` pipeline stages.

### Promotion loop (`analysis/tuning/` → `evader design`)

1. **Interactive prototype:** Import `evader-py` and `evadersim-py` helpers directly to run fits, sweeps, and candidate ablations over `runs/<run_id>/`, `groups/<group_id>/`, and `evader scenario` ensembles.
2. **Diagnostic gate:** Verify identifiability, absence of sign/singularity bugs, and cross-validation across 2–3+ diverse bags.
3. **Automated hook (`Pre: Fit` / `Pre: Synthesize`):** Promote the stabilized solver into the registered `evader design` hook with recorded provenance, source, and uncertainty.

### Guardrails

- **Root-cause physical bugs before fitting:** Fix unmodeled physics (e.g., sign-safe `\tanh(v/v_0)` coast braking, `stamp_lag_s`, and shared camera-pose shift vs. per-LED floor) before fitting parameters.
- **Preserve identifiability & mode separation:** Keep external calibration inputs (`K`, distortion, `config/mounts/field.yaml`) and `Pre: Declare` specs (`l_f, l_r, m, I_z`, ArduRover `.parm`) fixed during `Fit`; fit actuator and chassis parameters per mode (`Manual` vs. `Guided`).
- **Use gate-aware costs:** Account for selection-induced contraction ($\gamma(\tau, m)$) when tuning `Q`/`R` with NIS, and evaluate NEES separately from NIS when ground truth is available.
- **Require negative controls & multi-bag cross-validation:** Every tuned evaluator or gate must fail its negative control and pass on held-out bags before updating defaults.

### Tuning notebooks → `evader design` hooks

| Tuning notebook | Interactive work in `analysis/tuning/` | Automated hook target (`evader design`) |
| :--- | :--- | :--- |
| `camera_tuning`, `quad_tuning` | Isolate `stamp_lag_s`, stratify `(du, dv)` by quad tilt to separate `sigma_c_px` from shared frame shift, inspect `bias_att_run` and static IMU/EKF3 `sigma_att`/`sigma_pos` | `camera` `Pre: Fit`, `quad_pose_sensor` `Pre: Fit` + `Post: P2 Pool` |
| `beacon_tuning` | Optical sizing and placement-noise studies for `led_positions_body_m`, `led_triangles`, `beacon_height_m` | `beacon` `Pre: Declare` |
| `detector_tuning` | Sweep `detect_leds` (`threshold`, `min_area`, `max_area`) and `SolveLimits` (`match_gate_px`, `max_rms_px`, `min_matched`) | `detector` `Pre: Fit` |
| `car_tuning` | Multi-window open-loop rollouts on `Manual` accel/coast/slalom bags for actuator, longitudinal, lateral, and `v_0` parameters | `car` `Pre: Fit` |
| `estimator_tuning` | Tune `PROCESS_NOISE_STD`, anisotropic/tilt-scaled shared `R`, split 2-DOF/6-DOF NIS gates, reseed `N`, and hybrid FOV/time `LOST` bounds | `ekf` / `measurement` `Pre: Synthesize` |
| `fpv_tuning`, `follow_tuning` | Validate `attitude_alpha` from `cutoff_hz` and `fps`; tune follow/coasting transitions on `/ugv/track_status` | `fpv_attitude_warp` `Pre: Synthesize`, follow config synthesis |
