# Analysis

Notebooks that step an `evader-py` model on a synthetic input, then optionally print one analyzed run. Nothing in `evader-py`, `evadersim-py`, or `ros/` imports a notebook. A notebook does not write `.py`, `.yaml`, or `sim/results/`.

Parameter studies belong in the notebook for that model. Do not fit them anywhere else and copy the number back.

## Running (`analysis/notebooks/`)

Start Jupyter and the LaTeX build with `evadersim analysis start`; it opens http://127.0.0.1:8888/ (see [`../documentation/compose.md`](../documentation/compose.md)). Each save under `analysis/reports/` rebuilds `analysis/reports/build/<name>.pdf`; open it in the editor's PDF viewer to see it reload.

Recorded-run cells use `evader_py.replay`: `ReplayStore` and `load_truth` read extracted HDF5 signals and Gazebo truth, and `evader_py.replay.evader_plotlib` (`eplt`) provides `load_run()`, consistent Foxglove-colored ENU vehicle/covariance views (`enu_axes`, `paint_rovers`, `paint_quads`, `plot_cov_ellipses`), non-intrusive mission-state overlays (`overlay_mission`), and 3D scene snapshots and GIFs (`plot_scene_3d`, `scene_3d_gif`).

| Notebook | Steps |
| :--- | :--- |
| `rover.ipynb` | `evader_py.vehicles.rover` (intro/onboarding reference & synthetic flat/hill drives) |
| `rover_sysid_decoupled.ipynb` | `evader_py.vehicles.rover` (`ugv_cmd_vel -> rc -> joint_states -> world` polarity & delay audit, decoupled channel fit) |
| `rover_sysid_lstsq.ipynb` | `evader_py.vehicles.rover` (direct tall linear least-squares `X_{k+1} = F X_k + G U_k` / DMDc closed-form fit) |
| `rover_sysid_trajopt.ipynb` | `evader_py.vehicles.rover` (windowed multi-run forward-sensitivity `L-BFGS-B` trajectory fit) |
| `low-fidelity-rover.ipynb` | 4-wheel PyTorch rover model & autograd trajectory fit (`analysis/reports/low-fidelity-rover.tex`) |
| `quad.ipynb` | `evader_py.vehicles.quad` |
| `camera.ipynb` | `evader_py.perception.model` (forward image projection & IR intensity) |
| `detector.ipynb` | `evader_py.perception.solvers` (IR blob detection, pixel noise & dropout) |
| `reprojection.ipynb` | `evader_py.perception.model`, `evader_py.perception.solvers` (inverse 6DoF PnP pose) |
| `estimator.ipynb` | `evader_py.vehicles.rover`, `evader_py.perception` (8-state EKF, NEES & NIS) |
| `estimator_jumps.ipynb` | `evader_py.estimation.rover_ekf`, `evader_py.replay` (dataset of every jump in the recorded rover estimate, cached in `analysis/notebooks/cache/`, and the same routines run on each) |
| `ground.ipynb` | `evader_py.estimation.ground` |
| `waypoint.ipynb` | `evader_py.vehicles.rover`, `evader_py.goals` |
| `planner.ipynb` | `evader_py.guidance.ilqr`, `evader_py.guidance.plan_tracker`, `evader_py.vehicles.rover`, `evader_py.goals`, `evader_py.replay` (synthetic plans, recorded-run ENU path, cursor index over time, tracking errors & commands) |
| `ilqr-planning.ipynb` | `evader_py.guidance.ilqr`, `evader_py.guidance.plan_tracker`, `evader_py.vehicles.rover`, `evader_py.replay` (saturation anomaly scanner, estimator/UAV context, quadratic costs, feedforward/feedback split, LQR gain attribution, event log & closed-loop mismatch debugger) |
