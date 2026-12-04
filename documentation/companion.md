# Companion

**Status:** Describes the tree as of 2026-12-04 · Light, not traced. The code wins where this page differs.

The companion is the software that runs on the quad's Raspberry Pi 5. In the sim it is the `companion` service of [`sitl.md`](sitl.md), from the same image. Build and development steps are in [`../ros/README.md`](../ros/README.md).

## Image

`ros/docker/Dockerfile`, target `companion`, context the repository root, linux/amd64 and linux/arm64.

- ROS 2 Jazzy base (pinned digest), mavros, mavlink-router (pinned v4 commit), cv_bridge, tf2, foxglove bridge, rosbag2 MCAP.
- The `ros/src` workspace built into `/opt/evadersim`.
- `evader-py` installed editable into `/opt/.venv`, with its pinned NumPy (2.5.5) and `opencv-python-headless` (5.1.0.95). OpenCV comes from pip because Ubuntu's 4.6 `solveP3P` misses the beacon points; 4.13 or newer is needed.
- The build runs the `evader-py` tests and fails if any fails; `tests/test_beacon.py` checks that this OpenCV solves the beacon pose on one captured sim frame.
- The entrypoint reinstalls a mounted `/opt/evader-py` editable, so in the sim a source edit is what the nodes import.

## Launch

`companion.launch.py config:=sim|field`. Every node takes `config/<sim|field>.yaml`. Sim sets `use_sim_time`; field uses the system clock. Nodes log only events and errors.

| Started | Namespace / name | Package |
| :--- | :--- | :--- |
| `mavlink-routerd` | process | from the image |
| mavros | `/uav/mavros` | mavros |
| mavros | `/ugv/mavros` | mavros |
| static transform per camera mount | from `config/mounts/<config>.yaml` | tf2_ros |
| `beacon_detector` | `/uav/beacon_detector` | `evadersim_perception` |
| `ugv_estimator` | `/ugv/ugv_estimator` | `evadersim_estimation` |
| `uav_setpoint_controller` | `/uav/setpoint_controller` | `evadersim_planning` |
| `uav_goal_server` | `/uav/goal_server` | `evadersim_planning` |

The launch fails if `config/mounts/<config>.yaml` is missing. Only `sim.yaml` exists: the field camera mounts are unmeasured.

## mavlink-router

`config/mavlink-router/<config>.conf`. In the sim the upstreams are SITL serial 1 over TCP (5762 copter, 5772 rover). In the field the quad is the Pi UART (`/dev/ttyAMA0`, 921600); the SiK link to the car is not configured because its device path is not chosen (open). Two UDP endpoints feed mavros, 14540 for the quad and 14541 for the car, each filtered to its own system id. TCP 5790 serves other local MAVLink clients.

## mavros, two instances

| Instance | Target | Companion component | Plugins |
| :--- | :--- | :--- | :--- |
| `/uav/mavros` | system 1 (ArduCopter) | 191 | sys_status, sys_time, command, param, local_position, imu, setpoint_position, setpoint_velocity |
| `/ugv/mavros` | system 2 (ArduRover) | 192 | sys_status, sys_time, command, param, setpoint_raw, rc_io |

The quad's local position goes on TF as `map` → `uav/base_link`. `setpoint_raw` is allowed on the car instance, but no node publishes to it: the companion does not drive the car.

## beacon_detector

One bore IR frame in, one `BeaconObservation` out, stateless. It publishes only while the goal server has activated it. Thresholds the mono8 image, takes intensity-weighted blob centroids, solves P3P on one LED triangle, projects every LED and matches it to a blob, and keeps the pose the most LEDs agree on. The observation is in the camera optical frame (`uav/bore_ir_optical`), stamped with the frame's capture time. The solver is `evadersim_perception/beacon.py` (pure, no ROS); it may move into `evader-py`.

- Layout and triangles: `SIM_LED_LAYOUT_BODY` and `SIM_LED_TRIANGLES` from `evader_py.scenes`, the 4-LED shared-edge layout (a right triangle and an equilateral triangle on a 0.20 m shared edge).
- `min_matched` is 4: all four LEDs must match. Match gate 3 px, pose RMS limit 1 px, at most 12 blobs. All bring-up values, not tuned on sim or field frames.
- Pose covariance is not estimated (`-1`).

In: `/uav/bore_ir/image_raw`, `/uav/bore_ir/camera_info`. Out: `/uav/beacon/observation`.

## ugv_estimator

- Each observation waits until the camera pose and the quad pose at its capture stamp are in TF. It is dropped if they have not arrived within `tf_wait_s` (0.2 s).
- The filter (`evader_py.ekf`) starts from the detector pose placed in the map. It starts again from the next pose fix after `lost_after_s` (0.5 s) without an associated frame. That pose is the start, not an update: the node does not call `correct_pose`.
- On a later frame it calls `predict` with the held RC command, in steps of `process_dt_s`, up to the frame stamp, then a pixel update (`pixel_draft`, `pixel_innovation`, `apply`) on centroids that associate inside `gate_px` (default 5 px, a host-analysis value). A start frame is published before that pixel update. `predict` adds `PROCESS_NOISE_STD`.
- Publishes `/ugv/odom` and the TF `map` → `ugv/base_link` after a start and after each later frame. `x`, `y`, and yaw come from the filter. `z` is `beacon_height_m` (0.13 m in sim, the beacon origin in the car model). Pose covariance is the filter's on `x`, `y`, and yaw; `z`, roll, and pitch are `-1`. Twist `linear.x` is the filter speed with its variance; the other twist entries are `-1`.
- Publishes `/ugv/track_status` at 10 Hz: ACQUIRING before the first start, then LOCKED, or LOST after 0.5 s without an associated frame. COASTING is defined in the message and not used.
- Height above the beacon on that status is the quad height minus the pose-fix height, from the PnP range alone, and only when the frame has a valid pose. Baro fusion is not in the node. Height variance is `-1`.
- Builds the car process (`evader_py.process.Model`, kinematic, RK2, `example_parameters()`). `process_dt_s` has no default; sim sets the bore IR frame period, 1/30 s.
- Reads the car's RC sticks from `/ugv/mavros/rc/in`, asks the car for RC_CHANNELS at 20 Hz, and converts steering and throttle as ArduRover Manual does (`evader_py.rc`). Until the first message the command is `(0, 0)`. The channel numbers and RC calibration are parameters with no default; `sim.yaml` carries the sim car's, and the field values are unmeasured.
- Does not publish `/ugv/model_param`. The filter contract is [`estimation/car-ekf-design.md`](estimation/car-ekf-design.md). The node does not follow that contract's timer predict, `correct_pose`, or `model_param` items.

## uav_goal_server

The quad's MAVROS server. One goal at a time. It calls `/uav/mavros` for GUIDED, arm, takeoff, and land. It does not publish setpoints.

On goal accept it configures and activates `beacon_detector` and `uav_setpoint_controller` (`lifecycle_msgs` `change_state`). They start Unconfigured. On goal end it publishes `idle` and deactivates them, the controller first. The car estimator is not in that set: it stays the ordinary node the launch starts.

It publishes `/uav/flight_phase` (`FlightPhase`, latched). `goto` and `hold` carry the hover pose. `follow` asks for the follow law. `idle` is the phase during connect, arm, takeoff, and land.

It subscribes to `/ugv/track_status` and to `/uav/mavros/battery` and `/ugv/mavros/battery`. A lost track is recorded on the action feedback and the goal continues. A finite battery percentage below `battery_low_fraction` publishes `idle`, lands if the quad is already flying, and ends the goal. The fraction has no default and is not set in `sim.yaml`: no fraction is measured, and a goal is rejected until it is. A missing or negative percentage is not low.

- `HoverAt`: connect, GUIDED and arm, take off to the target height, `goto` until arrival, `hold` for `hold_s`, land. Cancel or abort lands.
- `FollowCar`: connect, arm, take off to `follow.height_m` (20 m), `follow` for `duration_s`, land. If the quad leaves GUIDED or disarms, the goal ends without landing.

Taking the sticks in the browser moves an armed Guided quad to Loiter. The goal server then publishes `idle` and deactivates the controller.

## uav_setpoint_controller

The only publisher of `/uav/mavros/setpoint_position/local` and `/uav/mavros/setpoint_velocity/cmd_vel`. It streams only while active, the quad is armed in GUIDED, and the phase asks for it. `goto` and `hold` repeat the pose at `setpoint_rate_hz`. `follow` runs `evader_py.follow` once per `/ugv/odom`. `follow.kff` is 1, so the command at the car is the car's velocity. A lost or stale track commands zero velocity for the whole gap. `idle` publishes nothing.

## Interfaces (`evadersim_interfaces`)

| Interface | Used by |
| :--- | :--- |
| `msg/BeaconObservation` | detector → estimator |
| `msg/TrackStatus` | estimator → goal server, setpoint controller |
| `msg/FlightPhase` | goal server → setpoint controller |
| `msg/ModelParam` | Defined for the filter's calibration output (`/ugv/model_param` in the filter contract). No node publishes it yet |
| `action/HoverAt` | goal server. No sim service sends it |
| `action/FollowCar` | goal server; sent by `evader_sim_py` and the session `goal` service |

`FollowCar.action` says `duration_s` 0 follows until canceled. The server computes the end time as now plus `duration_s`, so 0 ends FOLLOW at once and lands. Open.

## Open items

This is the only list.

- `/ugv/odom` covariance covers filter `x`, `y`, yaw, and speed. `z`, roll, and pitch stay `-1`. Track height variance is `-1`. Baro fusion is not in the node. The node does not call `correct_pose` and does not publish `/ugv/model_param`. `PROCESS_NOISE_STD` is a guess.
- Field camera mounts, the car's field RC calibration and the SiK device path are unmeasured or unchosen.
- Follow gains other than `kff`, the trail curve, the stale limit, and the detector thresholds are bring-up values. `kff` is 1. `battery_low_fraction` is unset: no fraction is measured.
- The car estimator is not a lifecycle node. The goal server does not activate or deactivate it.
- The beacon layout is the 4-LED dual triangle for now. The layout optimization may replace it.
