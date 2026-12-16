# Analysis

Notebooks that step an `evader-py` model on a synthetic input, then optionally print one analyzed run. Nothing in `evader-py`, `evadersim-py`, or `ros/` imports a notebook. A notebook does not write `.py`, `.yaml`, or `sim/results/`.

Parameter studies belong in the notebook for that model. Do not fit them anywhere else and copy the number back.

## Running (`analysis/notebooks/`)

Start Jupyter with `evadersim notebook start`, then open http://127.0.0.1:8888/ (see [`../documentation/compose.md`](../documentation/compose.md)).

Recorded-run cells use `evader_py.replay`: `ReplayStore` and `load_truth` read extracted HDF5 signals and Gazebo truth, and `evader_py.replay.evader_plotlib` (`eplt`) provides `load_run()`, consistent Foxglove-colored ENU vehicle/covariance views (`enu_axes`, `paint_rovers`, `paint_quads`, `plot_cov_ellipses`), non-intrusive mission-state overlays (`overlay_mission`), and 3D scene snapshots and GIFs (`plot_scene_3d`, `scene_3d_gif`).

| Notebook | Steps |
| :--- | :--- |
| `rover.ipynb` | `evader_py.vehicles.rover` |
| `quad.ipynb` | `evader_py.vehicles.quad` |
| `camera.ipynb` | `evader_py.perception.model` (forward image projection & IR intensity) |
| `detector.ipynb` | `evader_py.perception.solvers` (IR blob detection, pixel noise & dropout) |
| `reprojection.ipynb` | `evader_py.perception.model`, `evader_py.perception.solvers` (inverse 6DoF PnP pose) |
| `estimator.ipynb` | `evader_py.vehicles.rover`, `evader_py.perception` (8-state EKF, NEES & NIS) |
| `ground.ipynb` | `evader_py.estimation.ground` |
| `waypoint.ipynb` | `evader_py.vehicles.rover`, `evader_py.goals` |
