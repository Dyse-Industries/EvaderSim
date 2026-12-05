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
./evadersim build gz clock-bridge companion
```

That builds Gazebo with ArduPilot SITL, the ROS clock and camera bridge, and the companion (the same image that runs on the drone's Raspberry Pi, including rqt). The first build takes a while because it compiles ArduPilot.

After you edit the companion code, `./evadersim build` on its own rebuilds just the companion.

### 2. Start the containers

```bash
./evadersim sim
./evadersim log
```

This starts Gazebo, both autopilots, the companion and the browser controller in the background. `./evadersim log` follows container output; each service also writes one to `results/sim/session/`.

Wait for this line in the log, about a minute after start-up on the Mac:

```
car-model-spawner: the car is yours; arm it with throttle at zero and steering held right
```

The companion flies the quad on its own: it arms, climbs and follows the car.

### 3. Attach to the companion

In a second terminal, from `sim/`:

```bash
./evadersim attach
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

You can also run one command without opening a shell, for example `./evadersim attach ros2 topic list`.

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
./evadersim rqt
```

The viewer joins the Gazebo container's network, so it is on the same ROS network as the companion. It uses UDP only, the same setting as the clock bridge, because the viewer runs as root and the companion does not.

The saved layout, `ros/src/evader_companion/perspectives/evadersim.perspective`, opens maximized with a locked 50/50 split: plots on the right half; the console and four cameras share the left half:

| View | Shows |
| :--- | :--- |
| Console (left) | Node log messages (INFO: wiring/lifecycle edges; raise `--log-level debug` for rates/idle). Highlights companion nodes (`beacon_detector`, `ugv_estimator`, `goal_server`, `operator_bridge`, …) |
| Image View ×4 (left, top→bottom) | Bore IR, bore RGB, forward IR, forward RGB (`/uav/bore_ir`, `/uav/bore_rgb`, `/uav/fwd_ir`, `/uav/fwd_rgb` `image_raw`) |
| Plot 1 (top right, half width) | Car position from `/ugv/odom` and quad position from `/uav/mavros/local_position/pose` (x and y) |
| Plot 2 (bottom right, half width) | Tracking state, number of beacon blobs, and beacon reprojection error |
| Node Graph | Starts hidden; open it from Plugins. Nodes and topics — press refresh if it opens empty. |
| Topic Monitor | Starts hidden; open it from Plugins. Every topic with its type. Tick a topic to see its rate and bandwidth. |

Bore IR/RGB, forward IR/RGB, and the sim overview camera are bridged into ROS for the companion operator console.

To change the saved layout, run `./evadersim rqt write`, rearrange the views, then use **Perspectives**, then **Export**, and save over `/opt/evader/share/evader_companion/perspectives/evadersim.perspective`.

### Stop

```bash
./evadersim stop
```

Logs from the session stay in `sim/results/sim/session/`. The companion also writes an MCAP bag there, and the harness writes `truth_<stamp>.jsonl` beside it. How those files become a report and a replay page is [`documentation/analysis/README.md`](documentation/analysis/README.md).

The replay of the 2026-12-03 browser session is kept in the repository: [open `replay.html`](documentation/analysis/records/2026-12-03_20-55-12-session/replay.html).

## Tests

`./evadersim test smoke` and `./evadersim test track` each start a fresh stack, run one procedure, and tear it down. `./evadersim test all` runs both in order. See [`sim/README.md`](sim/README.md).

## Repository layout

| Path | Contents |
| :--- | :--- |
| `sim/` | Simulation: compose file, assets, browser controller, and `evadersim-py` test package. See [`sim/README.md`](sim/README.md). |
| `ros/` | Companion ROS 2 workspace: beacon detector, car estimator, quad position controller and goal server. See [`ros/README.md`](ros/README.md). |
| `evader-py/` | Algorithms the ROS nodes import. Install, examples, and directory guide: [`evader-py/README.md`](evader-py/README.md). |
| `documentation/` | Designs and runbooks. Start at [`documentation/README.md`](documentation/README.md). |

## evader-py

Algorithms and host analysis for the core evasion system. Install and the Python walkthrough: [`evader-py/README.md`](evader-py/README.md). Design: [`model-verification-harness-design.md`](documentation/estimation/model-verification-harness-design.md).

```bash
python -m evader_py.host.analyze BAG [--truth PATH] [--params PATH] [--out DIR]
python -m evader_py.host.pool REPLAY_DIR ... --out DIR
python -m evader_py.host.simulate REPLAY_DIR ... --pool POOL_DIR --draws N [--seed INT] --out DIR
python -m evader_py.host.grade REPLAY_DIR ... --mc MC_DIR --out DIR

pytest evader-py/tests/harness                                  # CI: synthetics + skip missing live artifacts
pytest evader-py/tests/harness --harness-require                # pipeline health gate after a real run
pytest -m p4 --harness-root=sim/results/analysis                # single-stage check
```

## About the system

The quad's downward IR camera sees a 4-LED infrared beacon on the car's roof, and the companion turns each frame into the car's position and heading in the map frame. The same companion image runs on the drone's Raspberry Pi 5; the sim and the field differ only by `config:=sim` or `config:=field`.

- **The companion flies the quad** and hosts the operator console. Quad sticks use MAVROS RC override. **Car sticks** go through the quad-mounted RC radio (sim remaps that to SITL UDP so the car still hears a receiver).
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


```
EVADER_SKIP_BUILD=1 EVADER_SKIP_ANALYSIS=1 ./evadersim test smoke
```