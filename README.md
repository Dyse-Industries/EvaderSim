# EvaderSim

![Status: Prototype](https://img.shields.io/badge/status-prototype-orange)
![Layer: 3](https://img.shields.io/badge/layer-3-blue)

A quadcopter (ArduCopter) flies above a 1/8 scale RC car (ArduRover) and tracks an infrared beacon on the car's roof. The car has **no GPS**: its position and heading come from the drone's camera. This repository holds the simulation, the companion computer software that runs on the drone, and the `evader-py` algorithms.

![sim](image.png)

## Sim walkthrough

Everything runs in Docker. You need Docker Desktop, and XQuartz for the rqt viewer in step 8. Run the commands from the `sim/` directory:

```bash
cd sim
```

### 1. Build the containers

```bash
./evader build gz clock-bridge companion rqt
```

That builds Gazebo with ArduPilot SITL, the ROS clock and camera bridge, the companion (the same image that runs on the drone's Raspberry Pi), and the rqt viewer on the companion image. The first build takes a while because it compiles ArduPilot. The viewer is built after the companion image, which it is based on.

After you edit the companion code, `./evader build` on its own rebuilds just the companion.

### 2. Start the containers

```bash
./evader sim
```

This starts Gazebo, both autopilots, the companion and the browser controller. Logs stream to this terminal, and each service also writes one to `results/sim/session/`. Add `-d` to run it in the background.

Wait for this line, about a minute after start-up on the Mac:

```
session: the car is yours; arm it with throttle at zero and steering held right
```

The companion flies the quad on its own: it arms, climbs and follows the car.

### 3. Attach to the companion

In a second terminal, from `sim/`:

```bash
./evader attach
```

This opens a shell in the running companion container with ROS 2 and the workspace already sourced.

### 4. Echo ROS data

Inside the companion shell:

```bash
ros2 topic list
ros2 topic echo /ugv/odom             # car position and heading from the drone
ros2 topic echo /ugv/track_status     # tracking state: 0 acquiring, 1 locked, 2 coasting, 3 lost
ros2 topic echo /uav/beacon/observation --no-arr   # beacon detections, without the pixel lists
ros2 topic hz /uav/bore_ir/image_raw  # downward IR camera frame rate
ros2 topic echo /ugv/mavros/state     # car autopilot: armed flag and mode
```

You can also run one command without opening a shell, for example `./evader attach ros2 topic list`.

### 5. Open the browser controller

Open http://localhost:8090/ and set the controls at the top of the page:

- **Vehicle:** Car
- **Input:** Keyboard, or Xbox controller
- **View:** pick one of the drone's four cameras

Then click **Take control**. The page shows whether the car is armed and its current mode.

### 6. Arm the car

Hold throttle at zero and steering right until the page shows **Armed**:

- Keyboard: hold **D** and don't press W or S.
- Xbox controller: hold the left stick right, with both triggers released.

### 7. Drive the car

| Action | Keyboard | Xbox controller |
| :--- | :--- | :--- |
| Steer | A / D | Left stick |
| Forward | W | Right trigger |
| Reverse | S | Left trigger |
| Mode switch positions 1 to 6 | 1 to 6 | A, B, X, Y, left bumper, right bumper |

Keep the page in the foreground. If the page loses input for 2 seconds (the tab closes, or the controller unplugs), the sim pauses until input comes back. **Release control** sets the car's sticks to neutral and keeps the sim running.

### 8. Open the rqt viewer

rqt draws on the Mac through XQuartz. One-time setup: in XQuartz, go to Settings, then Security, and turn on "Allow connections from network clients". Then quit and reopen XQuartz.

Each time, with XQuartz open and the sim running, from `sim/`:

```bash
./evader rqt
```

The viewer joins the Gazebo container's network, so it is on the same ROS network as the companion. It uses UDP only, the same setting as the clock bridge, because the viewer runs as root and the companion does not.

The saved layout, `sim/evadersim.perspective`, opens six views:

| View | Shows |
| :--- | :--- |
| Image View | Downward IR camera, `/uav/bore_ir/image_raw` |
| Plot 1 | Car position from `/ugv/odom` and quad position from `/uav/mavros/local_position/pose` (x and y) |
| Plot 2 | Tracking state, number of beacon blobs, and beacon reprojection error |
| Node Graph | Nodes and topics. Press its refresh button if it opens empty. |
| Topic Monitor | Every topic with its type. Tick a topic to see its rate and bandwidth. |
| Console | Node log messages (the nodes log only events and errors) |

Only the downward IR camera is bridged into ROS. The other three cameras are on the browser page.

To change the saved layout, run `./evader rqt write`, rearrange the views, then use **Perspectives**, then **Export**, and save over `/evadersim.perspective`.

### Stop

```bash
./evader stop
```

Logs from the session stay in `sim/results/sim/session/`. The companion also writes an MCAP bag there, and the harness writes `truth_<stamp>.jsonl` beside it. How those files become a report and a replay page is [`documentation/analysis/README.md`](documentation/analysis/README.md).

The replay of the 2026-12-03 browser session is kept in the repository: [open `replay.html`](documentation/analysis/records/2026-12-03_20-55-12-session/replay.html).

## Tests

`./evader test smoke` and `./evader test track` each start a fresh stack, run one procedure, and tear it down. `./evader test all` runs both in order. See [`sim/README.md`](sim/README.md).

## Repository layout

| Path | Contents |
| :--- | :--- |
| `sim/` | Simulation: compose file, assets, browser controller, and `evader_sim_py` test package. See [`sim/README.md`](sim/README.md). |
| `ros/` | Companion ROS 2 workspace: beacon detector, car estimator, quad position controller and goal server. See [`ros/README.md`](ros/README.md). |
| `evader-py/` | Algorithms the ROS nodes import. Directory guide: [`evader-py/README.md`](evader-py/README.md). Install and a short example are below. |
| `documentation/` | Designs and runbooks. Start at [`documentation/README.md`](documentation/README.md). |

## evader-py

`evader-py` holds the algorithms and analysis for the core evasion system. The import name is `evader_py`. The ROS nodes import it, so the sim and the field run the same code. A sim run mounts the source tree into the companion, so an edit takes effect on the next start without rebuilding the image.

Python 3.11 or newer. From the repository root:

```bash
python3 -m venv .venv
.venv/bin/pip install -r requirements.txt
```

That installs the package in editable mode and the notebook dependencies (NumPy, Matplotlib, IPython). The package alone, with NumPy, is `pip install -e "./evader-py"`.

The formatter and the style check are host tools, not notebook packages. Python versions, the rules, and the sub-project report are in [`documentation/developers.md`](documentation/developers.md).

```bash
.venv/bin/pip install -r requirements-dev.txt
.venv/bin/pre-commit install
```

The algebra checks are in `evader-py/tests` (pytest, `pip install -e "./evader-py[test]"`):

```bash
.venv/bin/python -m pytest evader-py/tests
```

| Notebook | What it exercises |
| :--- | :--- |
| [`evader-py/notebooks/car-dynamics.ipynb`](evader-py/notebooks/car-dynamics.ipynb) | Car process step. Written model: [`car-dynamics-proposal.md`](documentation/estimation/car-dynamics-proposal.md) |
| [`evader-py/notebooks/measurement-model.ipynb`](evader-py/notebooks/measurement-model.ipynb) | Beacon pixels and pose. Written model: [`ekf-measurement-model-design.md`](documentation/estimation/ekf-measurement-model-design.md) |
| [`evader-py/notebooks/bag-estimator.ipynb`](evader-py/notebooks/bag-estimator.ipynb) | The same filter replay as `python -m evader_py.analyze`, written out as cells |

The filter contract is [`documentation/estimation/car-ekf-design.md`](documentation/estimation/car-ekf-design.md).

<details>
<summary>Using the model and filter from Python</summary>

`example_parameters()` is the one coefficient set. Where the sim model sets a value, that value replaces the round number: mass, yaw inertia, and the axle distances are the sim placeholders, and every other coefficient stays a round number. Build a `Model` with an explicit sample time, chassis (`kinematic` or `dynamic`), and integrator (`euler` or `rk2`). A command is `(steer_command, throttle_command)` in the units of the parameter gains. When `longitudinal_accel` is omitted, the kinematic step computes it from the achieved throttle with the dynamic force law divided by mass. A passed value overrides. Pure delay is a shift register: the command that has finished the delay is the one the lags see on that step.

```python
from evader_py.process import KINEMATIC, RK2, Model
from evader_py.scenes import example_parameters

process = Model(example_parameters(), 0.05, KINEMATIC, RK2)
state = process.initial(X=1.0, Y=-0.2, phi=0.3, v=2.0)
state = process.step(state, (0.2, 0.5), longitudinal_accel=0.0)
```

The filter uses that same step. `predict` propagates the mean and covariance and adds no process noise. `correct_pixels` updates from the centroids that associate with the predicted LEDs. `correct_pose` updates from one detector pose, translation then a Rodrigues vector. Both corrections take the camera pose at the capture stamp. A frame with no association, or no camera pose, stays on the prediction.

```python
import numpy as np

from evader_py import predict
from evader_py.ekf import Estimate, with_calibration

estimate = with_calibration(Estimate(state.names, state.values, np.eye(process.n)))
estimate = predict(estimate, (0.2, 0.5), process, longitudinal_accel=0.0)
```

</details>

## About the system

The quad's downward IR camera sees a 4-LED infrared beacon on the car's roof, and the companion turns each frame into the car's position and heading in the map frame. The same companion image runs on the drone's Raspberry Pi 5; the sim and the field differ only by `config:=sim` or `config:=field`.

- **The companion flies the quad. It does not drive the car.** The car is driven through its RC receiver port, by you from the browser or by the track test. Neither uses RC override.
- **The car estimate** is the filter mean on `/ugv/odom`: predict on the car's RC command, then a pixel update from the beacon centroids. Height on `/ugv/track_status` comes from the beacon range alone.
- **The algorithms** live in `evader-py` and the nodes import them, so the sim and the field run the same code.

[`documentation/system.md`](documentation/system.md) has the diagram of what runs and the list of open items.

### Documentation

| Document | Covers |
| :--- | :--- |
| [`documentation/system.md`](documentation/system.md) | The stack that runs, what each run does, open items, and an index of every other doc |
| [`documentation/sitl.md`](documentation/sitl.md) | The sim containers: images, services, ports, models, harness, scenarios, and the browser session |
| [`documentation/analysis/README.md`](documentation/analysis/README.md) | From a SITL bag and `truth_<stamp>.jsonl` to the host report and replay page |
| [`documentation/companion.md`](documentation/companion.md) | The companion image, node by node, as the launch starts it |
| [`documentation/algorithms.md`](documentation/algorithms.md) | `evader-py`: the modules the nodes call, and the ones used only for host checks |
| [`documentation/developers.md`](documentation/developers.md) | Editor container for companion Python completions |

### Development approach

Each topic moves through research, then design, then implementation, with review between steps. Simulation verifies a design against its requirements before field testing; it does not by itself demonstrate the system. Hardware testing follows the architecture roadmap: bench, fixed mast, hovering drone, then follow-me.

## Safety

Two vehicles operate together. Every test needs a pilot who can take manual control of the drone, a separate manual control of the car, and a check of the local drone regulations for the test site. The operational concepts are [`documentation/conops/traversal.md`](documentation/conops/traversal.md) and [`documentation/conops/closed-area-evasion.md`](documentation/conops/closed-area-evasion.md). Field failsafes are not specified yet.
