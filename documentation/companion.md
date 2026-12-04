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
| `uav_position_controller` | `/uav/position_controller` | `evadersim_planning` |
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

One bore IR frame in, one `BeaconObservation` out, stateless. Thresholds the mono8 image, takes intensity-weighted blob centroids, solves P3P on one LED triangle, projects every LED and matches it to a blob, and keeps the pose the most LEDs agree on. The observation is in the camera optical frame (`uav/bore_ir_optical`), stamped with the frame's capture time. The solver is `evadersim_perception/beacon.py` (pure, no ROS); it may move into `evader-py`.

- Layout and triangles: `SIM_LED_LAYOUT_BODY` and `SIM_LED_TRIANGLES` from `evader_py.scenes`, the 4-LED shared-edge layout (a right triangle and an equilateral triangle on a 0.20 m shared edge).
- `min_matched` is 4: all four LEDs must match. Match gate 3 px, pose RMS limit 1 px, at most 12 blobs. All bring-up values, not tuned on sim or field frames.
- Pose covariance is not estimated (`-1`).

In: `/uav/bore_ir/image_raw`, `/uav/bore_ir/camera_info`. Out: `/uav/beacon/observation`.

## ugv_estimator

- Each valid observation waits until the quad pose at its capture stamp is in TF, then is placed in the map with the camera pose at that stamp. It is dropped if the pose has not arrived within `tf_wait_s` (0.2 s).
- Publishes `/ugv/odom` once per valid fix, and the TF `map` → `ugv/base_link`. Heading is the beacon's x axis in the map. Odometry covariance is not estimated: the first pose and twist covariance entries are `-1`.
- Publishes `/ugv/track_status` at 10 Hz: ACQUIRING before the first fix, then LOCKED, or LOST after 0.5 s without a fix. COASTING is defined in the message and not used.
- Height above the beacon is the quad height minus the fix height, from the PnP range alone. Baro fusion is not in the node. Height variance is `-1`.
- Builds the car process (`evader_py.process.Model`, kinematic, RK2, 0.05 s, `example_parameters()`).
- Reads the car's RC sticks from `/ugv/mavros/rc/in`, asks the car for RC_CHANNELS at 20 Hz, and converts steering and throttle as ArduRover Manual does (`evader_py.rc`). The channel numbers and RC calibration are parameters with no default; `sim.yaml` carries the sim car's, and the field values are unmeasured.
- **Does not call the filter.** The process and the command are held, not used. The filter contract it is meant to meet is [`estimation/car-ekf-design.md`](estimation/car-ekf-design.md).

## uav_goal_server

One goal at a time, flown through `/uav/mavros`.

- `HoverAt`: connect, GUIDED and arm, take off to the target height, fly to a position setpoint, hold for `hold_s`, land. Cancel or abort lands.
- `FollowCar`: connect, arm, take off to `follow.height_m` (20 m), follow for `duration_s`, land. While following it sends one velocity command per new `/ugv/odom` message, at most `follow.max_command_rate_hz`, from `evader_py.follow`. It sends a stop when the track is not locked or the estimate is older than `follow.stale_s`. If the quad leaves GUIDED or disarms, the goal ends without landing and commands stop.

Out: `/uav/mavros/setpoint_position/local`, `/uav/mavros/setpoint_velocity/cmd_vel`.

## uav_position_controller

Always on. Same law and same `follow.*` parameters as the goal server, its own copy in `sim.yaml`. Whenever the quad is connected, armed and in GUIDED and the track is locked with a fresh estimate, it sends one velocity command per new `/ugv/odom` message to `/uav/mavros/setpoint_velocity/cmd_vel`. It sends a stop when the track drops after it has been following, and goes silent when the quad leaves GUIDED or disarms. Stopping this node is how the trainee takes the quad's sticks in the browser session.

## The shared velocity topic

`uav_goal_server` (during FOLLOW) and `uav_position_controller` both publish `/uav/mavros/setpoint_velocity/cmd_vel` while a follow is locked, from the same law on the same estimate. The position controller does not check whether a goal is running, so it also publishes during a `HoverAt` hold once the track locks, while the goal server publishes position setpoints. Which one should own the quad is open.

## Interfaces (`evadersim_interfaces`)

| Interface | Used by |
| :--- | :--- |
| `msg/BeaconObservation` | detector → estimator |
| `msg/TrackStatus` | estimator → goal server, position controller |
| `msg/ModelParam` | Defined for the filter's calibration output (`/ugv/model_param` in the filter contract). No node publishes it yet |
| `action/HoverAt` | goal server; sent by the find-car `operator` service |
| `action/FollowCar` | goal server; sent by the track-car `operator` and the session `goal` service |

`FollowCar.action` says `duration_s` 0 follows until canceled. The server computes the end time as now plus `duration_s`, so 0 ends FOLLOW at once and lands. Open.

## Open items

- The filter is not called; odometry and height covariance are not estimated; baro fusion is not in the node.
- Two publishers on the quad velocity setpoint (above).
- Field camera mounts, the car's field RC calibration and the SiK device path are unmeasured or unchosen.
- Every follow gain, trail curve, stale limit and detector threshold is a bring-up value.
