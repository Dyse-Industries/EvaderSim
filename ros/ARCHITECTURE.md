# Companion architecture

**Status:** Describes the tree as of 2026-12-13 · Light, not traced. The code wins where this page differs.

The companion is the software that runs on the quad's Raspberry Pi 5. In the sim it is the `companion` service of [`../sim/README.md`](../sim/README.md), from the same image. Build and development steps are in [`README.md`](README.md).

## Image

`ros/docker/Dockerfile`, target `companion`, context the repository root, linux/amd64 and linux/arm64.

- ROS 2 Jazzy base (pinned digest), mavros, mavlink-router (pinned v4 commit), cv_bridge, tf2, foxglove bridge, rosbag2 MCAP.
- The `ros/src` workspace built into `/opt/evader` by `colcon --symlink-install` with the system python3.
- `evader-py` and `evadersim-py` installed editable (`pip install -e`) from `/src` into the system Python, with `evader-py`'s pinned NumPy (2.5.5) and `opencv-python-headless` (5.1.0.95) ahead of apt's. OpenCV comes from pip because Ubuntu's 4.6 `solveP3P` misses the beacon points; 4.13 or newer is needed.
- The entrypoint sources ROS and `/opt/evader`. The workspace install symlinks that prefix at `/ws/src` and `/ws/build`, and both stay in the image. Compose mounts `ros/src` at `/ws/src`, `evader-py` and `evadersim-py` at `/src` (all read-only), and the run directory. A node or `evader-py` edit is what the next start of that process imports. Generated interfaces stay in `/ws/build` until the next image build.

## Launch

`companion.launch.py config:=sim|field`. `play.launch.py` plays a recorded MCAP into the live detector and estimator; see `src/evader_companion/README.md`. Every node takes `config/companion.yaml`. A sim launch sets `use_sim_time`; a field launch uses the system clock. `config` selects the mavlink router, the Gazebo bridge, and the operator transport. At INFO, nodes log wiring and lifecycle edges (ready, configure/activate, first I/O, link up/down) plus events and errors. DEBUG adds throttled rates and idle reasons (`--ros-args --log-level debug`). Algorithm health stays on topics and Foxglove, not in the log.

| Started | Namespace / name | Package |
| :--- | :--- | :--- |
| `mavlink-routerd` | process | from the image |
| mavros | `/uav/mavros` | mavros |
| mavros | `/ugv/mavros` | mavros |
| robot_state_publisher | `/uav/robot_state_publisher` (camera mounts) | robot_state_publisher |
| robot_state_publisher | `/ugv/robot_state_publisher` | robot_state_publisher |
| `beacon_detector` | `/uav/beacon_detector` | `evader_perception` |
| `ugv_estimator` | `/ugv/ugv_estimator` | `evader_estimation` |
| `uav_goal_server` | `/uav/goal_server` | `evader_guidance` |
| `ugv_goal_server` | `/ugv/goal_server` | `evader_guidance` |
| `operator_bridge` | process | `evader_operator` (HTTP :8090) |
| `fpv` | `/fpv` | `evader_operator` |
| `companion_health` | `/companion/health` | `evader_estimation` |

`companion_health` publishes a latched JSON snapshot on `/companion/health`: the required nodes are up, and `/ugv/track_status` is at 1 Hz. `evadersim validate` waits until that snapshot is ok. A field launch fails without `quad_model`, whose URDF has the camera mounts. The field camera mounts are unmeasured. On shutdown the operator page and FPV ignore the first SIGINT until `/uav/goal_server` and `/ugv/goal_server` have exited. Launch sends them SIGTERM after 50 s, the quad server's landing window. The Gazebo image bridge stays up until the companion container exits.

## Operator console (`evader_operator`)

Serves http://0.0.0.0:8090/ on the companion (hotspot / `evadersim sim`). Cameras are ROS Image topics; FPV publishes `/uav/fpv/bore_rgb` and `/uav/fpv/mux_rgb`. The page controls the rover. The bridge publishes `/operator/uav_control_latch` and `/operator/ugv_control_latch`; the quad latch stays clear because this console does not fly the quad. Rover RC on the quad-mounted radio (`udp` → SITL 5511 in sim; `radio` device path open in field) is operator sticks while the rover latch is held, `/ugv/drive_ff` while a drive command is active, and neutral otherwise. Sim pause/play/step goes to `evadersim_py.gz_controls` over UDP 8091. **Follow rover**, **Hover**, and **Cancel** are goal-client calls (`operator_client.py`) on `/uav/goal_server` `follow_rover` and `hover_at`. Cancel ends the goal. The same actions are what the runner sends (no vehicle takeover required). Launch and land stay on the quad server. The companion bag (MCAP zstd) records bore IR for replay but omits RGB/FPV/overview frames; those stay live on ROS. The page shows the downward FPV.

## mavlink-router

`config/mavlink-router/<config>.conf`. In the sim the upstreams are SITL serial 1 over TCP (5762 copter, 5772 rover). In the field the quad is the Pi UART (`/dev/ttyAMA0`, 921600); the SiK link to the rover is not configured because its device path is not chosen (open). Two UDP endpoints feed mavros, 14540 for the quad and 14541 for the rover, each filtered to its own system id. TCP 5790 serves other local MAVLink clients.

## mavros, two instances

| Instance | Target | Companion component | Plugins |
| :--- | :--- | :--- | :--- |
| `/uav/mavros` | system 1 (ArduCopter) | 191 | sys_status, sys_time, command, local_position, imu, setpoint_position, setpoint_velocity, setpoint_raw, rc_io |
| `/ugv/mavros` | system 2 (ArduRover) | 192 | sys_status, sys_time, command, setpoint_raw, rc_io |

No `param` plugin: a full PARAM_REQUEST_LIST on connect races SITL baro/INS calibration and floods `unsolicited param value`. Mode-switch labels are `mode_slots` in the operator channel maps.

The quad's local position goes on TF as `map` → `uav/base_link`. The operator console drives the rover through the quad-mounted RC radio (UDP to SITL in sim; field device path open). It does not open a MAVLink client.

## beacon_detector

One bore IR frame in, one `BeaconObservation` out, stateless. It publishes only while the goal server has activated it. Thresholds the mono8 image, takes intensity-weighted blob centroids, solves P3P on one LED triangle, projects every LED and matches it to a blob, and keeps the pose the most LEDs agree on. The observation is in the camera optical frame (`uav/bore_ir_optical`), stamped with the frame's capture time. The solver is `evader_py.estimation.beacon_detector` (pure, no ROS). The projection and the display homography are in [`../analysis/notebooks/perception.ipynb`](../analysis/notebooks/perception.ipynb).

- Layout and triangles: `SIM_LED_LAYOUT_BODY` and `SIM_LED_TRIANGLES` from `evader_py.estimation.defaults`, the 4-LED shared-edge layout (a right triangle and an equilateral triangle on a 0.20 m shared edge).
- `min_matched` is 4: all four LEDs must match. Match gate 3 px, pose RMS limit 1 px. All bring-up values, not tuned on sim or field frames.
- Pose covariance is not estimated (`-1`).

In: `/uav/bore_ir/image_raw`, `/uav/bore_ir/camera_info`. Out: `/uav/beacon/observation`, `/uav/beacon/crop`.

## ugv_estimator

- Each observation waits until the camera pose and the quad pose at its capture stamp are in TF. It is dropped if they have not arrived within `tf_wait_s` (0.2 s). Until the first successful `map` → `uav/base_link` lookup it drops unpaired frames quietly (one INFO); after that, missing stamps WARN as before.
- The filter (`evader_py.estimation.ekf`) starts from the detector pose placed in the map. That pose is a warm start only, not a measurement update. It starts again from the next pose fix after `lost_after_s` without an associated frame. The parameter default is 0.5 s; `config/companion.yaml` sets 30.0 s so ordinary association flicker does not clear the lock.
- On a later frame it calls `predict` with the held RC command, in steps of `process_dt_s`, up to the frame stamp, then a pixel update (`pixel_draft`, `pixel_innovation`, `apply`) on centroids that associate inside `gate_px` (default / sim bring-up 12 px). A start frame is published before that pixel update. `predict` adds `PROCESS_NOISE_STD`.
- A timer also predicts at `process_dt_s` between beacon frames and publishes `/ugv/odom`, so the RC command coasts the estimate when detections are sparse.
- Publishes `/ugv/odom` and the TF `map` → `ugv/base_link` after a start, after each later frame, and on the predict timer. `x`, `y`, and yaw come from the filter. `z` is `beacon_height_m` (0.13 m in sim, the beacon origin in the rover model). Pose covariance is the filter's on `x`, `y`, and yaw; `z`, roll, and pitch are `-1`. Twist `linear.x` is the filter speed with its variance; the other twist entries are `-1`.
- Publishes `/ugv/track_status` at 10 Hz: ACQUIRING before the first start; LOCKED while an association is newer than `locked_hold_s` (1.5 s in sim) and no fix has been rejected since; COASTING while the estimate is held on RC predict otherwise; LOST after `lost_after_s` without an associated frame.
- Pixel updates prefer detector `led_ids` when the solve labeled the blobs; otherwise they fall back to nearest-centroid pairing inside `gate_px`.
- Height above the beacon on that status is the quad height minus the pose-fix height, from the PnP range alone, and only when the frame has a valid pose. Baro fusion is not in the node. Height variance is `-1`.
- Builds the rover filter (`evader_py.estimation.rover_ekf.RoverEkf` on `evader_py.vehicles.rover.Rover`) from the `rover` and `beacon` parameters of `/ugv/description` (`Ros2ModelParamClient`), and starts its subscriptions and timers once both have arrived. A later value replaces the LED layout or the filter's rover. `process_dt_s` has no default; sim sets the bore IR frame period, 1/30 s.
- Reads the rover's RC sticks from `/ugv/mavros/rc/in`, gets RC_CHANNELS at 20 Hz from the rover's `SR1_RC_CHAN` (`evadersim_py` `assets/params/ugv.parm`), and converts steering and throttle as ArduRover Manual does (`evader_py.estimation.rc_mapping`). Until the first message the command is `(0, 0)`. The channel numbers and RC calibration are parameters with no default; `companion.yaml` carries the SITL rover's, and a field launch loads that same map.
- Does not publish `/ugv/model_param`. The process and the pixel update are in [`../analysis/notebooks/estimator.ipynb`](../analysis/notebooks/estimator.ipynb).
- Publishes `/diagnostics` once a second as one array. Status names are `/ugv/ugv_estimator: command`, `obs`, `tf`, and `track`. The hardware id is the rover's MAVROS UAS id, `uas:///uas2`.

## run_stats

First-class within-run estimand accumulator for cross-run pooling on the host. Not debug instrumentation.

- Subscribes to `/uav/beacon/observation`, `/ugv/track_status`, and `map`→`uav/base_link` on `/tf`.
- Publishes cumulative `/companion/run_stats` (`ModelParam`: estimand ID, value, status, source note) at `publish_rate_hz` (1 Hz).
- Phase-2 IDs: A2, A3, A8, A10, C1, C2, C5, C8. Tilt and height come from TF (and track height when finite), not from sim truth.

## ugv_goal_server

The rover's goal server. Serves `/ugv/goal_server/drive_trajectory` (`DriveTrajectory`). It rejects the goal when the rover operator latch is held, another goal is running, or `playback_schedule` (`evader_py.guidance.playback`) cannot build the trajectory. The schedule's top speed and steer limit come from the active rover's URDF on latched `/ugv/robot_description` (`evader_py.estimation.description.rover_drive_limits`: the ArduPilotPlugin wheel and steering command at full stick, times the wheel radius, steer capped at the joint limit). Until that description arrives, or when it has no such controls, every trajectory is rejected. Startup cancels a pending disarm and arms through `/ugv/mavros/cmd/arming`, and fails immediately if `/ugv/mavros` is disconnected. The same arm runs when throttle sits in the trim dead zone and steering is held full right: the sim rover has stick arming disabled, so the server sends the command. The left corner does not disarm. It plays each segment as latched `/ugv/drive_ff` (`RoverDriveCommand`). Tear-down publishes neutral drive, then disarms after `disarm_delay_s` unless a new goal is accepted first. A low battery on either vehicle stops the goal through `~/low_power` (below); with no goal running the rover goes neutral and disarms.

There is no mission node. Goal clients are the runner and the operator console; the policy for each action lives in its goal server ([`src/evader_guidance/README.md`](src/evader_guidance/README.md#vehicle-policies)).

## uav_goal_server

The quad's MAVROS server. One goal at a time. It calls `/uav/mavros` for GUIDED, arm, takeoff, and land, and is the only in-flight publisher of `/uav/mavros/setpoint_position/local` and `/uav/mavros/setpoint_raw/local` (through `UavMavrosClient`).

On goal accept it waits for CONNECT (UAV mavros connected and a local pose), then configures and activates `beacon_detector` (`lifecycle_msgs` `change_state`). It starts Unconfigured. On goal end it publishes `idle` and deactivates it. The rover estimator is not managed: it stays the ordinary node the launch starts.

`/uav/flight_phase` is latched `FlightPhase` status. The operator console reads `phase`, and nothing reads `mode` as a command.

It subscribes to `/ugv/track_status` and to `/uav/mavros/battery`. A lost track is recorded on the action feedback and the goal continues. `FollowRover` feedback also carries the latest `TrackStatus` state in `track_state`. Each goal server watches only its own vehicle's battery. While a finite percentage is below `battery_low_fraction`, its health tick (1 s) calls the other vehicle's `~/low_power` (`std_srvs/Trigger`, `/ugv/goal_server/low_power` or `/uav/goal_server/low_power`), then its own. `~/low_power` aborts the running goal with reason `low power`, or with no goal running runs the vehicle's response: the quad lands if armed or airborne, the rover sends neutral drive and disarms. A held operator latch refuses it. The quad's `~/land` is the same handler. `companion.yaml` sets the fraction to 0.2 (MAVROS `BatteryState.percentage`, 0..1); no fraction is measured. A missing or negative percentage is not low.

It subscribes to `/operator/uav_control_latch`. A goal is rejected while the operator holds that latch or while another goal is running. If the operator asserts the latch during a goal, the goal is preempted: the server publishes `idle` and deactivates the detector and does not land. Asserting it with no goal running while a finished goal's hold is active does the same.

Both goal servers publish `diagnostic_msgs/DiagnosticArray` on `/diagnostics` once a second. The status name is `<fully qualified node>: goal` (`/uav/goal_server: goal`), the same form MAVROS `diagnostic_updater` uses. The hardware id is that vehicle's MAVROS UAS id (`uas:///uas1` for the quad, `uas:///uas2` for the rover). MAVROS runs with `diagnostic_updater.use_fqn`, so its statuses are `/uav/mavros: MAVROS UAS` and `/ugv/mavros: MAVROS UAS`. Values include `connected`, `goal_status` (the active goal's name: `HoverAt`, `FollowRover`, or `DriveTrajectory`, otherwise `idle`), and `goal_phase` (quad: `CONNECT`, `ARM`, `TAKEOFF`, `GOTO`, `HOLD`, `FOLLOW`, or `idle`; rover: `DRIVE` or `idle`).

- `HoverAt`: connect, activate the detector, GUIDED and arm, take off to the target height, publish the target pose once per tick (`setpoint_rate_hz`) through `GOTO` until arrival and `HOLD` for `hold_s`. The last pose sent stays the target.
- `FollowRover`: connect, activate the detector, arm, take off clear of the ground (`TAKEOFF_CLEARANCE_M`), run `evader_py.guidance.spectate.SpectatorController` and send velocity + altitude (`setpoint_raw/local`) while armed in GUIDED for `duration_s` (`0` follows until canceled), then hold the last pose. A lost track is recorded and the goal continues.

A finished or canceled goal leaves the quad hovering when it is airborne and landed when it never took off. Teardown sends one pose (the last measured pose, unless a hover already reached `HOLD`), after which nothing is published. An operator-latch preempt publishes `idle` and deactivates the detector. Only the operator asserts that latch. A low-power request, or process exit while the quad is still armed in GUIDED and MAVROS is connected, lands without publishing a pose. Operator **Cancel** cancels the active goal and does not land. **Hover** ends a running follow first and does not land. **Land** does not wait until the hover point is reached.

## Setpoints (`UavMavrosClient`, `Ros2UgvController`)

`evader_ros/mavros.py` (`UavMavrosClient`) owns `/uav/mavros/setpoint_position/local` (`send_pose`) and `/uav/mavros/setpoint_raw/local` (`send_vel_alt`, ENU horizontal velocity + altitude + yaw rate). `uav_goal_server` calls `evader_py.guidance.spectate.SpectatorController` on `/ugv/odom` and on the run-loop tick (at most `follow.max_command_rate_hz`). A stale rover estimate (`follow.stale_s`, 30.0 s, matching `lost_after_s`) commands zero horizontal velocity at `follow.height_m`. Follow height, coast height, trail, and gains are `follow.*` on `/uav/goal_server`; a valid `ros2 param set` swaps in a new `SpectatorController` atomically and an invalid one is rejected. `evader_guidance/ugv_controller.py` (`Ros2UgvController`) owns latched `/ugv/drive_ff` and steps the waypoint playback on the rover pose from `/ugv/odom`.

## Interfaces (`evader_interfaces`)

| Interface | Used by |
| :--- | :--- |
| `msg/BeaconObservation` | detector → estimator |
| `msg/TrackStatus` | estimator → goal server |
| `msg/FlightPhase` | goal server → operator console (status) |
| `msg/RoverDriveCommand` | rover goal server → operator bridge rover RC mux |
| `msg/ModelParam` | `/companion/run_stats` (within-run estimands). Also defined for filter calibration on `/ugv/model_param` (not published yet) |
| `action/HoverAt` | goal server; sent by the runner and the operator console |
| `action/FollowRover` | goal server; sent by the runner and the operator console |
| `action/DriveTrajectory` | rover goal server; sent by the runner |

`FollowRover.action` says `duration_s` 0 follows until canceled. The server does that. A positive `duration_s` ends FOLLOW and holds.

## Open items

This is the only list.

- `/ugv/odom` covariance covers filter `x`, `y`, yaw, and speed. `z`, roll, and pitch stay `-1`. Track height variance is `-1`. Baro fusion is not in the node. The node does not publish `/ugv/model_param`. `PROCESS_NOISE_STD` is a guess.
- Field camera mounts, the rover's field RC calibration and the SiK device path are unmeasured or unchosen.
- Follow gains other than `kff`, the trail curve, the stale limit, and the detector thresholds are bring-up values. `kff` is 1. `battery_low_fraction` is a bring-up placeholder: no fraction is measured.
- The rover estimator is not a lifecycle node. The goal server does not activate or deactivate it.
- The beacon layout is the 4-LED dual triangle for now. The layout optimization may replace it.
- `disarm_delay_s` is a bring-up placeholder (2 s). No post-goal disarm delay has been measured.
