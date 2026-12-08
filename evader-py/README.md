# evader-py

Import name: `evader_py`. **Flight and analysis algorithms** for the companion: beacon detection math, car EKF, follow guidance, and host bag/harness tools. No module here imports ROS or Gazebo. The ROS nodes import this package, so the sim and the field run the same code. A sim run mounts the source tree into the companion, so an edit takes effect on the next start without rebuilding the image.

The other Python package, [`evadersim-py`](../sim/evadersim-py/README.md) (`evadersim_py`), is **sim-only harness** (SITL procedures, truth/estimate recorders, Gazebo helpers). It drives and records a run; it does not implement the filter or guidance the vehicle flies. Prefer this package for anything that should ship on the Pi.

Pins: NumPy 2.5.5, `opencv-python-headless` 5.1.0.95. Host bag analyze adds `mcap` / `mcap-ros2-support` via `pip install -e "./evader-py[analyze]"`.

## Companion modules

Nodes import `estimation` and `guidance`. Everything under `host` stays off the vehicle.

| Module | Called by | Does | Written model |
| :--- | :--- | :--- | :--- |
| `estimation.defaults` | `beacon_detector`, `ugv_estimator` | Coefficient set, sim cameras, beacon layouts. Nothing measured | none |
| `estimation.car_dynamics` | `ugv_estimator` | Planar car: delay, scale, lag, kinematic or single-track chassis | [`car-dynamics-proposal.md`](../documentation/estimation/car-dynamics-proposal.md) |
| `estimation.ekf` | `ugv_estimator` | Predict, then pixel update on associated centroids | [`evader-ekf-design.md`](../documentation/estimation/evader-ekf-design.md) |
| `estimation.ekf_measurement` | `ekf` | Predicted beacon pixels, pose measurement, association | [`ekf-measurement-model-design.md`](../documentation/estimation/ekf-measurement-model-design.md) |
| `estimation.rc_mapping` | `ugv_estimator` | Manual command from RC channels (ArduRover Manual) | none |
| `estimation.beacon_detector` | `beacon_detector` | LED blobs → P3P pose in the optical frame | [`beacon-detector-design.md`](../documentation/perception/beacon-detector-design.md) |
| `estimation.camera_attitude` | FPV | Nadir derotation of bore images for display | [`camera-attitude-dynamics.md`](../documentation/sensors/camera-attitude-dynamics.md) |
| `estimation.run_stats` | `run_stats` | Within-run estimand accumulator (companion publishes; host pools) | [`pipelines.md`](../documentation/pipelines.md) |
| `guidance.viewing_follow` | `uav_setpoint_controller`, `uav_goal_server` | Viewing setpoint and velocity / yaw-rate command | none |
| `guidance.fpv_zoom_center` | `evader_operator` / host replay | FPV zoom centre | [`fpv-design.md`](../documentation/simulation/fpv-design.md) |

`geom.pinhole_frames` and `geom.param_provenance` are used by car dynamics and example coefficients.

## Host modules

| Module | Does | Written model |
| :--- | :--- | :--- |
| `host.descriptors` | Pure-stdlib JSON descriptor read/write and component registry | [`modelling-core-design.md`](../documentation/modelling-core-design.md) |
| `host.manifest` | Pure-stdlib manifest hashing, `group_id`, and weights-tag/SHA-256 checks | [`modelling-core-design.md`](../documentation/modelling-core-design.md) |
| `host.pipeline` | Generic thread-pooled stage runner (`run_prerun`, `run_stage_pool`) | [`pipelines.md`](../documentation/pipelines.md) |
| `host.design` | Pre-run `Declare → Fit → Synthesize` (`.parm` parsing + validated `models/*.json`) | [`pipelines.md`](../documentation/pipelines.md) |
| `host.analyzers` | Thread-pooled per-model and mission behavioral analyzers (P1) | [`pipelines.md`](../documentation/pipelines.md) |
| `host.plant.quad` | Host quad plant | [`quad-plant-design.md`](../documentation/simulation/quad-plant-design.md) |
| `host.stats.consistency` | NEES, NIS, chi-square bands (statistics, not pass lines) | [`pipelines.md`](../documentation/pipelines.md) |
| `host.stats.tracking` | Viewing-setpoint error after a position loop | [`pipelines.md`](../documentation/pipelines.md) |
| `host.stats.param_stats` | Pool bags into one analysis folder | [`pipelines.md`](../documentation/pipelines.md) |
| `host.scenario` | Multi-seed runner and offline 3D replay page | [`pipelines.md`](../documentation/pipelines.md) |
| `host.analyze` | One bag → structured `runs/<stamp>/` replay folder; finds a sim run folder's bag and truth | [`pipelines.md`](../documentation/pipelines.md) |
| `host.pool` | Pooling by `group_id` into `groups/<id>/`, `run_placement.json`, sampling distributions | [`pipelines.md`](../documentation/pipelines.md) |
| `host.sample` | Latin hypercube draws from the pooled distributions, replayed into `groups/<id>/mc/` | [`pipelines.md`](../documentation/pipelines.md) |
| `host.grade` | Grade the draws against truth into `groups/<id>/grade/verdict.json` |
| `host.prune` | Bags that fail the analyze topic gate; runs with an old manifest schema | [`pipelines.md`](../documentation/pipelines.md) | [`pipelines.md`](../documentation/pipelines.md) |

## Install

Python 3.11 or newer. From the repository root:

```bash
python3 -m venv .venv
.venv/bin/pip install -r requirements.txt
```

That installs the package in editable mode and the host analyze extras (Matplotlib, MCAP). The package alone is `pip install -e "./evader-py"`.

The formatter and the style check are host tools. Python versions and style rules are in [`CONTRIBUTING.md`](../CONTRIBUTING.md).

```bash
.venv/bin/pip install -r requirements-dev.txt
.venv/bin/pre-commit install
```

## The evader command

`pip install -e "./evader-py[analyze]"` puts `evader` on the path (`python -m evader_py` is the same). It reads bags and result folders and never starts the sim; `evadersim` calls it through the analysis container (`evader-py/docker/Dockerfile`). `--root` is an analysis root: `runs/<stamp>/` per analyzed bag, `groups/<group_id>/` per group of runs with the same model, environment and software hashes.

```bash
evader analyze --root DIR --run RUN_DIR [--stamp STAMP] [--params PATH]   # a sim run folder
evader analyze --root DIR --bag BAG [--truth PATH] [--params PATH]        # one bag
evader score --root DIR [--draws 20] [--seed 0] [--world ideal|realistic] [--jobs N]
evader pool --root DIR          # score's steps one at a time: pool, sample, grade
evader sample --root DIR [--draws N] [--seed N] [--world W] [--jobs N]
evader grade --root DIR
evader design CONFIG.json --out DIR [--jobs N]
evader scenario --profile slalom --runs 20 --out DIR [--replay]
evader scenario-page FOLDER
evader prune bags --results DIR [--open] [--yes]   # dry run without --yes
evader prune stale --root DIR [--yes]
```

`score` is pool, then sample, then grade, over every valid folder in `runs/`.

## Tests

```bash
.venv/bin/python -m pytest evader-py/tests
pytest evader-py/tests/harness                                  # CI: synthetics + skip missing live artifacts
pytest evader-py/tests/harness --harness-require                # pipeline health gate after a real run
pytest -m p4 --harness-root=sim/results/analysis                # single-stage check
```

## Using the model and filter from Python

`example_parameters()` is the one coefficient set. Where the sim model sets a value, that value replaces the round number: mass, yaw inertia, and the axle distances are the sim placeholders, and every other coefficient stays a round number. Build a `Model` with an explicit sample time, chassis (`kinematic` or `dynamic`), and integrator (`euler` or `rk2`). A command is `(steer_command, throttle_command)` in the units of the parameter gains. When `longitudinal_accel` is omitted, the kinematic step computes it from the achieved throttle with the dynamic force law divided by mass. A passed value overrides. Pure delay is a shift register: the command that has finished the delay is the one the lags see on that step.

```python
from evader_py.estimation.car_dynamics import KINEMATIC, RK2, Model
from evader_py.estimation.defaults import example_parameters

process = Model(example_parameters(), 0.05, KINEMATIC, RK2)
state = process.initial(X=1.0, Y=-0.2, phi=0.3, v=2.0)
state = process.step(state, (0.2, 0.5), longitudinal_accel=0.0)
```

The filter uses that same step. `predict` propagates the mean and covariance and adds no process noise. `correct_pixels` updates from the centroids that associate with the predicted LEDs. `correct_pose` updates from one detector pose, translation then a Rodrigues vector. Both corrections take the camera pose at the capture stamp. A frame with no association, or no camera pose, stays on the prediction.

```python
import numpy as np

from evader_py.estimation.ekf import Estimate, predict, with_calibration

estimate = with_calibration(Estimate(state.names, state.values, np.eye(process.n)))
estimate = predict(estimate, (0.2, 0.5), process, longitudinal_accel=0.0)
```
