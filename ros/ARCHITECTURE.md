# Companion architecture

**Status:** Describes the tree as of 2026-12-08 · Light, not traced. The code wins where this page differs.

The companion is the software that runs on the quad's Raspberry Pi 5. In the sim it is the `companion` service of [`../sim/README.md`](../sim/README.md), from the same image. Build and development steps are in [`README.md`](README.md).

## Image

`ros/docker/Dockerfile`, target `companion`, context the repository root, linux/amd64 and linux/arm64.

- ROS 2 Jazzy base (pinned digest), mavros, mavlink-router (pinned v4 commit), cv_bridge, tf2, foxglove bridge, rosbag2 MCAP.
- The `ros/src` workspace built into `/opt/evader`.
- `evader-py` installed editable into `/opt/.venv`, with its pinned NumPy (2.5.5) and `opencv-python-headless` (5.1.0.95). OpenCV comes from pip because Ubuntu's 4.6 `solveP3P` misses the beacon points; 4.13 or newer is needed.
- The build runs the `evader-py` tests and fails if any fails.
- The entrypoint reinstalls a mounted `/opt/evader-py` editable, so in the sim a source edit is what the nodes import.

## Launch

`companion.launch.py config:=sim|field`. `play.launch.py` plays a recorded MCAP into the same node builders; see `src/evader_companion/README.md`. Every node takes `config/<sim|field>.yaml`. Sim sets `use_sim_time`; field uses the system clock. At INFO, nodes log wiring and lifecycle edges (ready, configure/activate, first I/O, link up/down) plus events and errors. DEBUG adds throttled rates and idle reasons (`--ros-args --log-level debug`). Algorithm health stays on topics and the rqt plots, not in the log.

| Started | Namespace / name | Package |
| :--- | :--- | :--- |
| `mavlink-routerd` | process | from the image |
| mavros | `/uav/mavros` | mavros |
| mavros | `/ugv/mavros` | mavros |
| static transform per camera mount | from `config/mounts/<config>.yaml` | tf2_ros |
| `beacon_detector` | `/uav/beacon_detector` | `evader_perception` |
| `ugv_estimator` | `/ugv/ugv_estimator` | `evader_estimation` |
| `uav_setpoint_controller` | `/uav/setpoint_controller` | `evader_guidance` |
| `uav_goal_server` | `/uav/goal_server` | `evader_guidance` |
| `uav_mission` | `/uav/mission` | `evader_guidance` |
| `operator_bridge` | process | `evader_operator` (HTTP :8090) |
| `fpv` | `/fpv` | `evader_operator` |

The launch fails if `config/mounts/<config>.yaml` is missing. Only `sim.yaml` exists: the field camera mounts are unmeasured.

## Operator console (`evader_operator`)

Serves http://0.0.0.0:8090/ on the companion (hotspot / `evadersim sim`). Cameras are ROS Image topics; FPV publishes `/uav/fpv/bore_rgb` and `/uav/fpv/mux_rgb`. Quad sticks and arm/mode use `/uav/mavros`. Car sticks use the quad-mounted RC radio (`udp` → SITL 5511 in sim; `radio` device path open in field). The bridge also applies `/uav/rover_arm_command`: forced disarm idles outbound car RC so stick forward cannot drive. Sim pause/play/step goes to `evadersim_py.gz_controls` over UDP 8091. **Follow car** and **Cancel and land** call `/uav/mission` services (no vehicle takeover required). The companion bag (MCAP zstd) records bore IR for replay but omits RGB/FPV/overview frames; those stay live on ROS for the console only.

## mavlink-router

`config/mavlink-router/<config>.conf`. In the sim the upstreams are SITL serial 1 over TCP (5762 copter, 5772 rover). In the field the quad is the Pi UART (`/dev/ttyAMA0`, 921600); the SiK link to the car is not configured because its device path is not chosen (open). Two UDP endpoints feed mavros, 14540 for the quad and 14541 for the car, each filtered to its own system id. TCP 5790 serves other local MAVLink clients.

## mavros, two instances

| Instance | Target | Companion component | Plugins |
| :--- | :--- | :--- | :--- |
| `/uav/mavros` | system 1 (ArduCopter) | 191 | sys_status, sys_time, command, local_position, imu, setpoint_position, setpoint_velocity, rc_io |
| `/ugv/mavros` | system 2 (ArduRover) | 192 | sys_status, sys_time, command, setpoint_raw, rc_io |

No `param` plugin: a full PARAM_REQUEST_LIST on connect races SITL baro/INS calibration and floods `unsolicited param value`. Mode-switch labels are `mode_slots` in the operator channel maps.

The quad's local position goes on TF as `map` → `uav/base_link`. The operator console drives the quad with MAVROS `rc/override` and the car through the quad-mounted RC radio (UDP to SITL in sim; field device path open).

## beacon_detector

One bore IR frame in, one `BeaconObservation` out, stateless. It publishes only while the goal server has activated it. Thresholds the mono8 image, takes intensity-weighted blob centroids, solves P3P on one LED triangle, projects every LED and matches it to a blob, and keeps the pose the most LEDs agree on. The observation is in the camera optical frame (`uav/bore_ir_optical`), stamped with the frame's capture time. The solver is `evader_py.estimation.beacon_detector` (pure, no ROS). Design: [`../documentation/perception/beacon-detector-design.md`](../documentation/perception/beacon-detector-design.md).

- Layout and triangles: `SIM_LED_LAYOUT_BODY` and `SIM_LED_TRIANGLES` from `evader_py.estimation.defaults`, the 4-LED shared-edge layout (a right triangle and an equilateral triangle on a 0.20 m shared edge).
- `min_matched` is 4: all four LEDs must match. Match gate 3 px, pose RMS limit 1 px. All bring-up values, not tuned on sim or field frames.
- Pose covariance is not estimated (`-1`).

In: `/uav/bore_ir/image_raw`, `/uav/bore_ir/camera_info`. Out: `/uav/beacon/observation`.

## ugv_estimator

- Each observation waits until the camera pose and the quad pose at its capture stamp are in TF. It is dropped if they have not arrived within `tf_wait_s` (0.2 s). Until the first successful `map` → `uav/base_link` lookup it drops unpaired frames quietly (one INFO); after that, missing stamps WARN as before.
- The filter (`evader_py.estimation.ekf`) starts from the detector pose placed in the map. That pose is a warm start only, not a measurement update. It starts again from the next pose fix after `lost_after_s` without an associated frame. The parameter default is 0.5 s; `config/sim.yaml` sets 5.0 s so ordinary association flicker does not clear the lock.
- On a later frame it calls `predict` with the held RC command, in steps of `process_dt_s`, up to the frame stamp, then a pixel update (`pixel_draft`, `pixel_innovation`, `apply`) on centroids that associate inside `gate_px` (default / sim bring-up 12 px). A start frame is published before that pixel update. `predict` adds `PROCESS_NOISE_STD`.
- A timer also predicts at `process_dt_s` between beacon frames and publishes `/ugv/odom`, so the RC command coasts the estimate when detections are sparse.
- Publishes `/ugv/odom` and the TF `map` → `ugv/base_link` after a start, after each later frame, and on the predict timer. `x`, `y`, and yaw come from the filter. `z` is `beacon_height_m` (0.13 m in sim, the beacon origin in the car model). Pose covariance is the filter's on `x`, `y`, and yaw; `z`, roll, and pitch are `-1`. Twist `linear.x` is the filter speed with its variance; the other twist entries are `-1`.
- Publishes `/ugv/track_status` at 10 Hz: ACQUIRING before the first start; LOCKED while an association is newer than `locked_hold_s` (1.5 s in sim); COASTING while the estimate is held on RC predict without a fresh association; LOST after `lost_after_s` without an associated frame.
- Pixel updates prefer detector `led_ids` when the solve labeled the blobs; otherwise they fall back to nearest-centroid pairing inside `gate_px`.
- Height above the beacon on that status is the quad height minus the pose-fix height, from the PnP range alone, and only when the frame has a valid pose. Baro fusion is not in the node. Height variance is `-1`.
- Builds the car process (`evader_py.estimation.car_dynamics.Model`, kinematic, RK2, `ExampleParameters`). `process_dt_s` has no default; sim sets the bore IR frame period, 1/30 s.
- Reads the car's RC sticks from `/ugv/mavros/rc/in`, gets RC_CHANNELS at 20 Hz from the car's `SR1_RC_CHAN` (`sim/assets/params/ugv.parm`), and converts steering and throttle as ArduRover Manual does (`evader_py.estimation.rc_mapping`). Until the first message the command is `(0, 0)`. The channel numbers and RC calibration are parameters with no default; `sim.yaml` carries the sim car's, and the field values are unmeasured.
- Does not publish `/ugv/model_param`. The filter contract is [`../documentation/estimation/evader-ekf-design.md`](../documentation/estimation/evader-ekf-design.md).

## run_stats

First-class within-run estimand accumulator for cross-run pooling on the host ([`../documentation/pipelines.md`](../documentation/pipelines.md)). Not debug instrumentation.

- Subscribes to `/uav/beacon/observation`, `/ugv/track_status`, and `map`→`uav/base_link` on `/tf`.
- Publishes cumulative `/companion/run_stats` (`ModelParam`: estimand ID, value, status, source note) at `publish_rate_hz` (1 Hz). Host `evader_py.host.stats.param_stats` takes the last sample in each bag and pools across runs.
- Phase-2 IDs: A2, A3, A8, A10, C1, C2, C5, C8. Tilt and height come from TF (and track height when finite), not from sim truth.

## uav_mission

Sole `FollowCar` action client on the companion. Launch args `mission:=follow_car|none` and `follow_duration_s:=…` override config. When `mission` is `follow_car`, it sends one FollowCar after both mavros links are connected (`bringup_wait_s`, default 300 s). Local pose and arm still wait inside the goal server CONNECT/ARM phases. When `none`, it waits for `~/start_follow_car` (tests and the operator UI). `~/cancel_and_land` cancels the active goal so the server lands. Publishes latched `~/state` (`idle` / `active`).

## uav_goal_server

The quad's MAVROS server. One goal at a time. It calls `/uav/mavros` for GUIDED, arm, takeoff, and land. It does not publish setpoints.

On goal accept it waits for CONNECT (UAV mavros connected and a local pose), then configures and activates `beacon_detector` and `uav_setpoint_controller` (`lifecycle_msgs` `change_state`). They start Unconfigured. On goal end it publishes `idle` and deactivates them, the controller first. The car estimator is not in that set: it stays the ordinary node the launch starts.

It publishes `/uav/flight_phase` (`FlightPhase`, latched). `goto` and `hold` carry the hover pose. `follow` asks for the follow law. `idle` is the phase during connect, arm, takeoff, and land.

It subscribes to `/ugv/track_status` and to `/uav/mavros/battery` and `/ugv/mavros/battery`. A lost track is recorded on the action feedback and the goal continues. A finite battery percentage below `battery_low_fraction` publishes `idle`, lands if the quad is already flying, and ends the goal. `sim.yaml` / `field.yaml` set it to 0.2 (MAVROS `BatteryState.percentage`, 0..1); no fraction is measured. A missing or negative percentage is not low.

It publishes latched `/uav/rover_arm_command` (`RoverArmCommand`: `RELEASE`, `DISARM`, `ARM`). During `FollowCar` FOLLOW it forces `ARM` while the track is LOCKED or COASTING and `DISARM` otherwise (ACQUIRING/LOST). Outside FOLLOW it forces `DISARM`, then `RELEASE` when idle. A lost track does not end the goal; it only disarms the rover. The operator bridge applies the command through `/ugv/mavros/cmd/arming` and idles outbound car RC on `DISARM`, so stick/controller forward cannot drive through a forced disarm.

- `HoverAt`: connect, activate detector/setpoints, GUIDED and arm, take off to the target height, `goto` until arrival, `hold` for `hold_s`, land. Cancel or abort lands.
- `FollowCar`: connect, activate detector/setpoints, arm, take off to `follow.height_m` (20 m), `follow` for `duration_s`, land. If the quad leaves GUIDED or disarms, the goal ends without landing.

Taking the sticks in the browser moves an armed Guided quad to Loiter. The goal server then publishes `idle` and deactivates the controller (no land). Operator **Cancel and land** cancels the mission client's goal so the server lands.

## uav_setpoint_controller

The only publisher of `/uav/mavros/setpoint_position/local` and `/uav/mavros/setpoint_velocity/cmd_vel`. It streams only while active, the quad is armed in GUIDED, and the phase asks for it. `goto` and `hold` repeat the pose at `setpoint_rate_hz`. `follow` runs `evader_py.guidance.viewing_follow` once per `/ugv/odom`. `follow.kff` is 1, so the command at the car is the car's velocity. A lost or stale track (`follow.stale_s`, 5.0 s in sim to match `lost_after_s`) commands zero velocity for the whole gap. `idle` publishes nothing. The goal server's `follow.*` block in `sim.yaml` still carries the same gains for the installed image; the source goal server uses only `height_m` and `trail_m` for feedback distance.

## Interfaces (`evader_interfaces`)

| Interface | Used by |
| :--- | :--- |
| `msg/BeaconObservation` | detector → estimator |
| `msg/TrackStatus` | estimator → goal server, setpoint controller |
| `msg/FlightPhase` | goal server → setpoint controller |
| `msg/RoverArmCommand` | goal server → operator bridge (and track harness); forced rover arm/disarm during FollowCar |
| `msg/ModelParam` | `/companion/run_stats` (within-run estimands). Also defined for filter calibration on `/ugv/model_param` (not published yet) |
| `action/HoverAt` | goal server. No sim client sends it yet |
| `action/FollowCar` | goal server; sent only by `uav_mission` (auto-start, operator UI, or test harness via its services) |

`FollowCar.action` says `duration_s` 0 follows until canceled. The server computes the end time as now plus `duration_s`, so 0 ends FOLLOW at once and lands. Open.

## Open items

This is the only list.

- `/ugv/odom` covariance covers filter `x`, `y`, yaw, and speed. `z`, roll, and pitch stay `-1`. Track height variance is `-1`. Baro fusion is not in the node. The node does not publish `/ugv/model_param`. `PROCESS_NOISE_STD` is a guess.
- Field camera mounts, the car's field RC calibration and the SiK device path are unmeasured or unchosen.
- Follow gains other than `kff`, the trail curve, the stale limit, and the detector thresholds are bring-up values. `kff` is 1. `battery_low_fraction` is a bring-up placeholder: no fraction is measured.
- The car estimator is not a lifecycle node. The goal server does not activate or deactivate it.
- The beacon layout is the 4-LED dual triangle for now. The layout optimization may replace it.
