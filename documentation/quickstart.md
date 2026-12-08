# Quickstart (Mac-OS)

Everything runs in Docker. You need Docker Desktop, and XQuartz for the rqt viewer in step 8. Run the commands from the `sim/` directory:

```bash
cd sim
```

## 1. Build the containers

```bash
evadersim build
```

That builds every image: Gazebo with ArduPilot SITL, the ROS clock and camera bridge, the companion (the same image that runs on the drone's Raspberry Pi, including rqt), and the test and analysis images. `evadersim build all` does the same. The first build takes a while because it compiles ArduPilot.

After you edit the companion code, `evadersim build companion` rebuilds just the companion.

## 2. Start the containers

```bash
evadersim sim
evadersim log
```

This starts Gazebo, both autopilots, the companion and the browser controller in the background. `evadersim log` follows container output; each service also writes one to `results/sim/session/`.

Wait for this line in the log, about a minute after start-up on the Mac:

```
rover-model-spawner: the rover is yours; arm it with throttle at zero and steering held right
```

The companion auto-starts FollowCar once both autopilots are connected and the quad has a local pose: it arms, climbs and follows the car. The operator page can start FollowCar again or cancel-and-land.

## 3. Attach to the companion

In a second terminal, from `sim/`:

```bash
evadersim attach
```

This opens a shell in the running companion container with ROS 2 and the workspace already sourced.

## 4. Echo ROS data

Inside the companion shell:

```bash
ros2 topic list
ros2 topic echo /ugv/odom             # car position and heading from the drone
ros2 topic echo /ugv/track_status     # 0 acquiring, 1 locked, 2 coasting (RC predict), 3 lost
ros2 topic echo /uav/beacon/observation --no-arr   # beacon detections, without the pixel lists
ros2 topic hz /uav/bore_ir/image_raw  # downward IR camera frame rate
ros2 topic echo /ugv/mavros/state     # car autopilot: armed flag and mode
```

You can also run one command without opening a shell, for example `evadersim attach ros2 topic list`.

## 5. Open the browser controller

Open http://localhost:8090/. The page drives the car with the keyboard. Optionally pick a **Driver view** camera, then click **Take control**. The page shows whether the car is armed and its current mode.

## 6. Arm the car

Hold throttle at zero and steering right until the page shows **Armed**: hold **D** and don't press W or S.

## 7. Drive the car

| Action | Key |
| :--- | :--- |
| Steer | A / D |
| Forward | W |
| Reverse | S |
| Mode switch positions 1 to 6 | 1 to 6 |

Keep the page in the foreground. If the page loses input for 2 seconds (for example the tab closes), the sim pauses until input comes back. **Release control** sets the car's sticks to neutral and keeps the sim running.

## 8. Open the rqt viewer

rqt draws on the Mac through XQuartz. One-time setup: in XQuartz, go to Settings, then Security, and turn on "Allow connections from network clients". Then quit and reopen XQuartz.

Each time, with XQuartz open and the sim running, from `sim/`:

```bash
evadersim rqt
```

The viewer joins the Gazebo container's network, so it is on the same ROS network as the companion. It uses UDP only, the same setting as the clock bridge, because the viewer runs as root and the companion does not.

The saved layout, `ros/src/evader_companion/perspectives/evadersim.perspective`, opens maximized with a locked 50/50 split: plots on the right half; the console and four cameras share the left half:

| View | Shows |
| :--- | :--- |
| Console (left) | Node log messages (INFO: wiring/lifecycle edges; raise `--log-level debug` for rates/idle). Highlights companion nodes (`beacon_detector`, `ugv_estimator`, `goal_server`, `mission`, `operator_bridge`, …) |
| Image View ×4 (left, top→bottom) | Bore IR, bore RGB, forward IR, forward RGB (`/uav/bore_ir`, `/uav/bore_rgb`, `/uav/fwd_ir`, `/uav/fwd_rgb` `image_raw`) |
| Plot 1 (top right, half width) | Car position from `/ugv/odom` and quad position from `/uav/mavros/local_position/pose` (x and y) |
| Plot 2 (bottom right, half width) | Tracking state, number of beacon blobs, and beacon reprojection error |
| Node Graph | Starts hidden; open it from Plugins. Nodes and topics — press refresh if it opens empty. |
| Topic Monitor | Starts hidden; open it from Plugins. Every topic with its type. Tick a topic to see its rate and bandwidth. |

Bore IR/RGB, forward IR/RGB, and the sim overview camera are bridged into ROS for the companion operator console.

To change the saved layout, run `evadersim rqt write`, rearrange the views, then use **Perspectives**, then **Export**, and save over `/opt/evader/share/evader_companion/perspectives/evadersim.perspective`.

## Stop

```bash
evadersim stop
```

Logs from the session stay in `sim/results/sim/session/`. The companion also writes an MCAP bag there, and the harness writes `truth_<stamp>.jsonl` beside it. For post-run replay, see [`pipelines.md`](pipelines.md). Interactive model notebooks are in [`../analysis/README.md`](../analysis/README.md).

## Automated tests

`evadersim test smoke` and `evadersim test track` each start a fresh stack, run one procedure, and tear it down. `evadersim test all` runs both in order. See [`../sim/README.md`](../sim/README.md) for flags and runner details.
