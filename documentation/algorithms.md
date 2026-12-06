# Algorithms (`evader-py`)

**Status:** Describes the tree as of 2026-12-05 · Light, not traced. The code wins where this page differs.

Import name `evader_py`. Pure Python, no ROS. Nodes import `estimation` and `guidance`. `host` stays off the vehicle. Install and a short example: [`../evader-py/README.md`](../evader-py/README.md). Pins: NumPy 2.5.5, `opencv-python-headless` 5.1.0.95. Host bag analyze adds `mcap` / `mcap-ros2-support` via `pip install -e "./evader-py[analyze]"`.

Written models are linked below, not copied here.

## Companion modules

| Module | Called by | Does | Written model |
| :--- | :--- | :--- | :--- |
| `estimation.example_coefficients` | `beacon_detector`, `ugv_estimator` | Coefficient set, sim cameras, beacon layouts. Nothing measured | none |
| `estimation.car_dynamics` | `ugv_estimator` | Planar car: delay, scale, lag, kinematic or single-track chassis | [`estimation/car-dynamics-proposal.md`](estimation/car-dynamics-proposal.md) |
| `estimation.ekf` | `ugv_estimator` | Predict, then pixel update on associated centroids | [`estimation/evader-ekf-design.md`](estimation/evader-ekf-design.md) |
| `estimation.rover_manual_rc` | `ugv_estimator` | Manual command from RC channels (ArduRover Manual) | none |
| `estimation.beacon` | `beacon_detector` | LED blobs → P3P pose in the optical frame | [`perception/beacon-detector-design.md`](perception/beacon-detector-design.md) |
| `estimation.stabilizer` / `attitude_warp` | `ugv_estimator` / FPV | Nadir derotation of centroids (estimation) or bore images (display) | [`estimation/stabilizer-design.md`](estimation/stabilizer-design.md) |
| `estimation.run_stats` | `run_stats` | Within-run estimand accumulator (companion publishes; host pools) | [`estimation/bag-parameter-stats-design.md`](estimation/bag-parameter-stats-design.md) |
| `guidance.viewing_follow` | `uav_setpoint_controller`, `uav_goal_server` | Viewing setpoint and velocity / yaw-rate command | none |

`geom.pinhole_frames` and `geom.param_provenance` are used by car dynamics and example coefficients.

## Host modules

| Module | Does | Written model |
| :--- | :--- | :--- |
| `estimation.measurement` | Predicted beacon pixels, pose measurement, association (called from `ekf`) | [`estimation/ekf-measurement-model-design.md`](estimation/ekf-measurement-model-design.md) |
| `host.plant.quad` | Host quad plant | [`simulation/quad-plant-design.md`](simulation/quad-plant-design.md) |
| `host.stats.consistency` | NEES, NIS, chi-square bands (statistics, not pass lines) | [`estimation/estimator-analysis-tools-proposal.md`](estimation/estimator-analysis-tools-proposal.md) |
| `host.stats.tracking` | Viewing-setpoint error after a position loop | [`analysis/README.md`](analysis/README.md) |
| `host.stats.param_stats` | Pool bags into one analysis folder | [`estimation/bag-parameter-stats-design.md`](estimation/bag-parameter-stats-design.md) |
| `host.scenario` | Multi-seed runner and offline 3D replay page | same |
| `host.analyze` | One bag → filter/follow folder and replay page | same |
| `guidance.fpv_zoom_center` | FPV zoom centre (host replay parity) | none |

```bash
python -m evader_py.host.analyze
python -m evader_py.host.scenario
python -m evader_py.host.scenario.scenario_replay_page
python -m evader_py.host.stats.param_stats
```

The sizing-note check is `evader-py/tests/test_sizing.py` ([`camera-localization-sizing.md`](perception/camera-localization-sizing.md)).

## Other written models

- [`perception/camera-localization-sizing.md`](perception/camera-localization-sizing.md)
- [`simulation/rc-operator-input-design.md`](simulation/rc-operator-input-design.md)
- [`perception/placement-noise.ipynb`](perception/placement-noise.ipynb) — placement noise for the sizing

## Open items

[`companion.md`](companion.md#open-items).
