# Algorithms (`evader-py`)

**Status:** Describes the tree as of 2026-12-04 · Light, not traced. The code wins where this page differs.

`evader-py` (import name `evader_py`) holds the algorithms. ROS nodes are thin: they import these modules, so the sim and the field run the same code. Every module is pure Python with no ROS import. Install and a short Python example are in [`../evader-py/README.md`](../evader-py/README.md). Pinned dependencies: NumPy 2.5.5 and `opencv-python-headless` 5.1.0.95 (`pyproject.toml`); the notebooks add Matplotlib and ipywidgets. The bag notebook also uses `mcap` 1.7.0 and `mcap-ros2-support` 0.7.0 (`mcap` pulls `lz4` and `zstandard`). That reader stays on the host; the companion image does not install it.

The written models stay in their own docs and are linked below, not copied here.

## Modules a run calls

These are imported by a node the launch starts.

| Module | Called by | Does | Written model |
| :--- | :--- | :--- | :--- |
| `scenes` | `beacon_detector`, `ugv_estimator` | The one coefficient set (`example_parameters()`), the sim camera geometry, and the beacon layouts. `SIM_LED_LAYOUT_BODY` and `SIM_LED_TRIANGLES` are the 4-LED layout on the car. `SIZING_NOTE_LAYOUT_BODY` (the older 4-LED layout the sizing note was written for) and `TRIANGLE_LAYOUT_BODY` (the 3-LED layout-plan baseline) are kept apart from the car. Nothing here is measured | none |
| `process` | `ugv_estimator` (built there and stepped inside `predict`) | Planar car model: command delay, scale and lag, then the kinematic or single-track chassis. The caller chooses chassis, sample time and integrator | [`estimation/car-dynamics-proposal.md`](estimation/car-dynamics-proposal.md) |
| `ekf` | `ugv_estimator` | `predict` (adds `PROCESS_NOISE_STD`), then a pixel update from centroids that associate inside the gate. The node does not call `correct_pose` | [`estimation/car-ekf-design.md`](estimation/car-ekf-design.md) |
| `rc` | `ugv_estimator` | The car's manual command from its RC channels, converted as ArduRover Manual does (Rover 4.5.7 source). Sim RC calibration is Rover's defaults; field is unmeasured | none |
| `follow` | `uav_setpoint_controller`, `uav_goal_server` | Viewing setpoint (the car's position, moved back by a trail table), horizontal and vertical velocity, yaw rate, and the follow / hold / release decision. The controller publishes the command. The goal server uses the viewing setpoint for feedback distance. `kff` is 1. The other gains are not tuned | none |

`geometry` (frames and the pinhole) and `record` (parameter rows) come in through `process` and `scenes`.

The beacon solver the detector calls, `detect_leds` and `solve_beacon`, is in `ros/src/evadersim_perception/evadersim_perception/beacon.py`, not in `evader-py`. It may move into `evader-py`.

## Modules for host checks only

No node imports these directly. `ekf` calls `measurement` on each pixel update. The rest run on the host, in notebooks, or from the scripts.

| Module | Does | Written model |
| :--- | :--- | :--- |
| `measurement` | Beacon pixel and pose measurement from the car state and the camera pose at the capture stamp, with Jacobians and association. `ekf.pixel_draft` and `ekf.pixel_innovation` call it | [`estimation/ekf-measurement-model-design.md`](estimation/ekf-measurement-model-design.md) |
| `quad` | Quad plant: velocity and yaw-rate command to a body pose and a reported camera pose with navigation error. Coefficients are `example` | [`simulation/quad-plant-design.md`](simulation/quad-plant-design.md) |
| `consistency` | NEES and NIS statistics and chi-square bands. Statistics, not pass thresholds | [`estimation/estimator-analysis-tools-proposal.md`](estimation/estimator-analysis-tools-proposal.md) |
| `scenario` | Host scenario runner: scripted car commands, the quad plant driven by a scripted or follow user, the filter under test, many seeds. Truth joins only after the run | same |
| `replay` | Self-contained offline 3D replay page for a runner folder | same |
| `tracking` | Viewing-setpoint error, command sign, and cap use after a position loop. Statistics, not a pass line | [`analysis/README.md`](analysis/README.md) |
| `analyze` | One bag: the filter and the follow law, one folder, one replay page. Parameters come from the bag; a yaml file replaces only the keys it contains | same |

Scripts: `scripts/estimator_sweep.py` sweeps the runner; `scripts/estimator_report_figures.py` draws the report figures.

## Other written models

- [`perception/camera-localization-sizing.md`](perception/camera-localization-sizing.md): sizing formulas, image-point error to position error. Its LED coordinates are the older layout in `SIZING_NOTE_LAYOUT_BODY`, not the car's.
- [`simulation/rc-operator-input-design.md`](simulation/rc-operator-input-design.md): operator input requirements for the browser session.

## Notebooks

| Notebook | Exercises |
| :--- | :--- |
| [`../evader-py/notebooks/car-dynamics.ipynb`](../evader-py/notebooks/car-dynamics.ipynb) | `process` |
| [`../evader-py/notebooks/measurement-model.ipynb`](../evader-py/notebooks/measurement-model.ipynb) | `measurement` |
| [`../evader-py/notebooks/bag-estimator.ipynb`](../evader-py/notebooks/bag-estimator.ipynb) | The filter replay, as cells. A bag is pointed at with `python -m evader_py.analyze` |
| [`perception/placement-noise.ipynb`](perception/placement-noise.ipynb) | Placement noise for the sizing |

## Open items

The list is [`companion.md`](companion.md#open-items).
