# evader-py

Import name: `evader_py`. **Flight and analysis algorithms** for the companion: beacon detection math, rover EKF, follow guidance, and host bag tools. No module here imports ROS or Gazebo. The ROS nodes import this package, so the sim and the field run the same code. The images install this package editable from the `/ws` mount, so an edit here, like a node edit under `ros/src`, is picked up when that process starts again.

The other Python package, [`evadersim-py`](../evadersim-py/README.md) (`evadersim_py`), is **sim-only harness** (SITL procedures, truth/estimate recorders, Gazebo helpers). It drives and records a run; it does not implement the filter or guidance the vehicle flies. Prefer this package for anything that should ship on the Pi.

Pins: NumPy 2.5.5, `opencv-python-headless` 5.1.0.95.

## Companion modules

Nodes import `estimation` and `guidance`. Everything under `host` stays off the vehicle.

| Module | Called by | Does | Notebook |
| :--- | :--- | :--- | :--- |
| `estimation.description` | `evader_description`, `companion.launch.py`, `bore_debug_view`, replay | URDF geometry/sensor parser and vehicle JSON model loader (`assets/{models,urdf,params}`) | |
| `estimation.evader_estimator` | `evader_estimator` | Vehicle-, measurement-, and terrain-independent Joseph EKF and 9-DoF `VelocityBody` | |
| `estimation.evader_tracker` | `evader_estimator` | Rewind/re-predict history, `CorrectionFade`, and track state machine | |
| `vehicles.rover_rc_mapping` | `rover_autopilot_relay` | Manual command from RC channels (ArduRover Manual) | |
| `estimation.beacon_detector` | `beacon_detector` | LED blobs → P3P pose in the optical frame | [`perception.ipynb`](../analysis/notebooks/perception.ipynb) |
| `estimation.camera_attitude` | FPV | Nadir derotation of bore images for display | [`perception.ipynb`](../analysis/notebooks/perception.ipynb) |
| `estimation.run_stats` | `run_stats` | Within-run estimand accumulator (companion publishes; host pools) | |
| `guidance.spectate` | `uav_goal_server` | `SpectatorController`: viewing setpoint and horizontal velocity + altitude + yaw-rate command | [`follow.ipynb`](../analysis/notebooks/follow.ipynb) |
| `guidance.playback` | `ugv_goal_server` | Open-loop steer/throttle schedule for a map-frame `[x, y, v]` polyline | |
| `guidance.fpv_zoom_center` | `evader_operator` / host replay | FPV zoom centre | |

`geom.pinhole_frames` and `geom.param_provenance` hold camera geometry and parameter records.

## Vehicle models

Analytical vehicle models stepped by the companion filter, planner, and notebooks.

| Module | Does | Notebook |
| :--- | :--- | :--- |
| `terrain` | Pluggable `TerramechanicSurface` interface and `FLAT_SURFACE` / `HILLS_SURFACE` presets | [`01_rover.ipynb`](../analysis/notebooks/01_rover.ipynb) |
| `vehicles.terrain_rover` | 35-DOF rigid-body, suspension, and contact-patch rover with injected surface | [`01_rover.ipynb`](../analysis/notebooks/01_rover.ipynb) |
| `vehicles.rover` | 3D bicycle: lagged steer and speed, pitch along the terrain | [`01_rover.ipynb`](../analysis/notebooks/01_rover.ipynb) |
| `vehicles.quad` | Velocity lag, drag, and a tilt cap | [`quad.ipynb`](../analysis/notebooks/quad.ipynb) |

## Host modules

| Module | Does |
| :--- | :--- |
| `host.descriptors` | Pure-stdlib JSON descriptor read/write and component registry |
| `host.manifest` | Pure-stdlib manifest hashing, `group_id`, and weights-tag/SHA-256 checks |
| `host.pipeline` | Generic thread-pooled stage runner (`run_prerun`, `run_stage_pool`) |
| `host.design` | Pre-run declare, fit, and synthesize (`.parm` parsing + validated `models/*.json`) |
| `host.analyzers` | Thread-pooled per-model and mission behavioral analyzers |
| `host.plant.quad` | Host quad plant ([`quad.ipynb`](../analysis/notebooks/quad.ipynb)) |
| `host.stats.consistency` | NEES, NIS, chi-square bands (statistics, not pass lines) |
| `host.stats.tracking` | Viewing-setpoint error after a position loop |
| `host.scenario` | Multi-seed runner and offline 3D replay page |
| `host.analyze` | One bag → structured `runs/<stamp>/` replay folder; finds a sim run folder's bag and truth |
| `host.prune` | Bags that fail the analyze topic gate; runs with an old manifest schema |

## Install

Python 3.12 or newer. From the repository root:

```bash
python3 -m venv .venv
.venv/bin/pip install -e ./evader-py
```

That installs the package in editable mode.

The formatter and the style check are host tools. Python versions and style rules are in [`CONTRIBUTING.md`](../CONTRIBUTING.md).

```bash
.venv/bin/pip install -e "./evader-py[dev]"
.venv/bin/pre-commit install
```

## Tests

From the repository root:

```bash
source .venv/bin/activate
pytest
```

## Using the model and filter from Python

`Rover` integrates the 9-state 3D bicycle model (`[px, py, pz, roll, pitch, yaw, v, steer_rad, u_v_lag]`) under normalized `(steer, throttle)` commands in `[-1, 1]`. `RoverEkf` propagates the state and covariance over `Rover` and applies 6DoF pose updates.

```python
import numpy as np

from evader_py.estimation.rover_ekf import RoverEkf
from evader_py.vehicles.rover import NX, Rover, RoverParams

rover = Rover(RoverParams())
ekf = RoverEkf(rover, use_rk4=True)
ekf.reset(np.zeros(NX))
ekf.predict(np.array([0.2, 0.5]), dt=0.05)
```
