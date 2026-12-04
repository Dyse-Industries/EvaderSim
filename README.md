# EvaderSim

![Status: Prototype](https://img.shields.io/badge/status-prototype-orange)
![Layer: 3](https://img.shields.io/badge/layer-3-blue)

A cooperative air-to-ground robotics prototype. A Pixhawk quadcopter (ArduCopter) flies above a 1/8 scale off-road RC car (ArduRover), tracks an infrared beacon on the car's roof, and steers the car over MAVLink. The car carries **no GPS**. Its position and heading come entirely from the drone's overhead view.

![sim](image.png)

## System at a glance

```mermaid
flowchart LR
    GCS["Ground Control Station<br/>Mission Planner / QGC / custom UI"]
    subgraph UAV["UAV (ArduCopter)"]
        CAM["USB cameras<br/>bore IR (global shutter, 850 nm)<br/>bore RGB (H.264)<br/>forward RGB (later)"]
        PI["Raspberry Pi 5<br/>IR detection + PnP pose<br/>baro + PnP height fusion<br/>Pure Pursuit guidance<br/>mavlink-router"]
        FC1["Pixhawk<br/>GPS, compass, IMU, baro"]
        CAM --> PI
        FC1 <--> PI
    end
    subgraph UGV["UGV, 1/8 off-road car (ArduRover)"]
        LED["Asymmetric IR beacon<br/>4-5 LEDs, 850 nm"]
        FC2["Pixhawk<br/>no GPS, compass off"]
        ACT["Steering servo + brushless ESC"]
        RC["Manual RC receiver<br/>(safety override)"]
        FC2 --> ACT
        RC --> FC2
    end
    GCS <-->|"5.8 GHz Wi-Fi<br/>MAVLink + video"| PI
    PI <-->|"915 MHz SiK or ESP-NOW<br/>MAVLink v2"| FC2
    LED -. "seen by bore IR camera" .-> CAM
```

Key design choices (see the architecture proposal for detail and rationale):

- **No rangefinder.** Height is fused from the drone's barometer and the range measured from the beacon's known LED layout (solvePnP).
- **Low-cost USB cameras on a Raspberry Pi 5.** The tracking camera is a global-shutter mono OV9281 with an 850 nm bandpass filter. The operator video camera outputs H.264 itself because the Pi 5 has no hardware video encoder.
- **Heading from vision, not magnetometer.** The car's compass is disabled because it sits next to the brushless motor.
- **Two guidance options.** Option A sends yaw-rate and throttle targets (`SET_ATTITUDE_TARGET`). Option B feeds the car's EKF with `VISION_POSITION_ESTIMATE` so ArduRover's own waypoint navigation can run.

## Mission scenarios

| # | Scenario | Summary |
| :- | :--- | :--- |
| 1 | Preprogrammed waypoint traversal | Drone guides the car along an uploaded course. |
| 2 | Click-to-navigate | Operator draws a path on the drone's live video. |
| 3 | Follow-me overwatch | Drone moves to keep the car in frame over long routes. |
| 4 | Obstacle avoidance and re-routing | Drone spots hazards and plans a detour (future). |

Full definitions, operational modes and failsafes are in the ConOps.

## Documentation

| Document | Purpose |
| :--- | :--- |
| [`documentation/ConOps.md`](documentation/ConOps.md) | Concept of operations: purpose, system elements, modes, scenarios, failsafes |
| [`documentation/system_architecture_proposal.md`](documentation/system_architecture_proposal.md) | Hardware, communications, vision math, ArduRover control strategy, phased roadmap |
| [`documentation/multi_vehicle_gazebo_ardupilot_sitl_guide.md`](documentation/multi_vehicle_gazebo_ardupilot_sitl_guide.md) | Two-vehicle ArduPilot SITL + Gazebo setup and the simulation test matrix |

The ConOps is the operational concept for this product. Per-topic research and design documents go under `documentation/<project>/`, with research in `documentation/<project>/research/`.

## Development approach

Each topic moves through research, then design, then implementation, with review between steps. Simulation verifies a design against its requirements before field testing; it does not by itself demonstrate the system. Hardware testing follows the architecture roadmap: bench, fixed mast, hovering drone, then follow-me.

## Getting started

Start in simulation: `sim/README.md` runs everything in Docker. From `sim/`, `./evader sim` starts the browser session and `./evader test` runs smoke, find, or track. `./evader attach` opens a shell in the running companion. The SITL guide is the original plan (toolchain, both vehicles, no-GPS rover parameters, tests SIM-1 to SIM-4); where it differs from `sim/`, `sim/` is current.

The core evasion algorithms are the `evader-py` package, in the next section.

## evader-py

`evader-py` holds the algorithms and analysis for the core evasion system. The distribution name is `evader-py`. The import name is `evader_py`. It contains the car process (`evader_py.process`), the beacon measurement (`evader_py.measurement`), and the filter that calls both (`evader_py.ekf`).

Python 3.11 or newer. From the repository root:

```bash
python3 -m venv .venv
.venv/bin/pip install -r requirements.txt
```

That installs the package in editable mode and the notebook dependencies (NumPy, Matplotlib, IPython). The package alone, with NumPy, is `pip install -e "./evader-py"`. Notebook extras without the pin file are `pip install -e "./evader-py[notebooks]"`.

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

estimate = with_calibration(
    Estimate(state.names, state.values, np.eye(process.n))
)
estimate = predict(estimate, (0.2, 0.5), process, longitudinal_accel=0.0)
```

The notebooks use the interpreter `.venv/bin/python`:

| Notebook | What it exercises |
| :--- | :--- |
| [`evader-py/notebooks/car-dynamics.ipynb`](evader-py/notebooks/car-dynamics.ipynb) | Process step. Written model: [`documentation/estimation/car-dynamics-proposal.md`](documentation/estimation/car-dynamics-proposal.md) |
| [`evader-py/notebooks/measurement-model.ipynb`](evader-py/notebooks/measurement-model.ipynb) | Beacon pixels and pose. Written model: [`documentation/estimation/ekf-measurement-model-design.md`](documentation/estimation/ekf-measurement-model-design.md) |

The filter contract is [`documentation/estimation/car-ekf-design.md`](documentation/estimation/car-ekf-design.md).

The companion image installs this package with `pip install --no-deps` on the apt NumPy, so sim and field import `evader_py` with no extra mount. A simulation run bind-mounts `evader-py` at `/opt/evader-py` and the entrypoint reinstalls it editable. The companion does not mount `sim/`.

Each module's `self_check` exercises the algebra. It is an interface check, and a printout of the example coefficients is an exercise record.

```bash
.venv/bin/python -c "from evader_py.geometry import self_check; self_check()"
.venv/bin/python -c "from evader_py.process import self_check; self_check()"
.venv/bin/python -c "from evader_py.measurement import self_check; self_check()"
.venv/bin/python -c "from evader_py.ekf import self_check; self_check()"
```

## Current status and open items

- The simulation (Docker Compose, Gazebo Harmonic, ArduCopter and ArduRover SITL) is in `sim/`; the companion it tests is the ROS workspace in `ros/`; see `sim/README.md`.
- Simulation runs (`sim/run_set.sh`): a smoke check, find the parked car, and track the moving car, all with the ROS companion; plus the browser session (`./evader sim`). The companion flies the quad. Stop `/uav/position_controller` to take the sticks. GUIDED is accepted only while disarmed.
- File logging is off in SITL: this ArduPilot build raises SIGFPE in the file logger (open).
- The ConOps and the SITL guide still describe a LiDAR / altimeter. Bring them in line with the architecture, which has removed it.
- Camera parts, lens field of view and operating altitude need to be fixed together, along with a top-speed requirement.
- The documents disagree on altitude band, guidance update rate and LED wavelength (850 vs 940 nm).
- The evasive behaviour is not yet defined in any document.

## Safety

Two vehicles operate together. Every test needs a pilot who can take manual control of the drone, a separate manual RC override for the car, and a check of the local drone regulations for the test site. Failsafe behaviour is specified in the ConOps and must be verified in simulation before field use.
