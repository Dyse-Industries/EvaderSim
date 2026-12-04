# Companion Software as ROS 2 Nodes (Proposal)

> **Retired (2026-12-04).** Not a description of what runs. This proposed six-node graph is not the graph that launches. The launched graph is [`companion.md`](companion.md).

**Status:** Draft proposal · **Date:** 2026-11-30 · **Scope:** UAV companion computer (Raspberry Pi 5) software

Related: `system_architecture_proposal.md` (hardware, frames, PnP math), `ConOps.md` (scenarios, failsafes), `perception/camera-localization-sizing.md` (error budget, FOV under tilt).

## 1. Goal and ground rules

- Restructure the companion as a ROS 2 graph so every intermediate result (blobs, beacon pose, car track, plans, setpoints) is a topic that can be echoed, plotted, recorded and replayed.
- ArduCopter and ArduRover stay as the flight and drive firmware. They do stabilization, inner rate/speed loops, their own EKFs, failsafes and actuator output. They do **none** of: IR detection, obstacle detection, car estimation/tracking, path planning, car path following, or drone positioning relative to the car. Those are the six companion nodes below.
- **The software in the sim is the software in the field.** One container image (multi-arch, arm64 for the Pi 5), one set of nodes and launch files. Sim and field differ only in:
  - adapter nodes at the edges (camera source, MAVLink upstream, clock source), and
  - the config file passed at launch (`sim.yaml` / `field.yaml`) plus per-camera calibration files.
- Production nodes never import sim, scenario or evaluator code and never see ground truth (project simulation-integrity rule 2). Running on the Gazebo clock in the sim (`use_sim_time`) does not break this rule: nodes read time through the ROS clock API and cannot tell sim from field (decided, §7 Q1).

## 2. Node graph

```mermaid
flowchart LR
  subgraph EDGE_IN["Adapters (sim or field)"]
    CAMIR["bore_ir_camera"]
    CAMRGB["rgb_cameras"]
    MAVU["mavros (uav)"]
    MAVG["mavros (ugv)"]
  end
  subgraph CORE["Production nodes (identical in sim and field)"]
    BD["1a. beacon_detector"]
    OD["1b. obstacle_detector"]
    EST["2a. ugv_estimator"]
    OT["2b. obstacle_tracker"]
    GP["3. global_planner"]
    LP["4. local_planner"]
    CC["5. car_controller"]
    PC["6. uav_position_controller"]
    SUP["supervisor (see Q9)"]
  end
  CAMIR -- image_raw / camera_info --> BD
  CAMRGB -- image --> OD
  BD -- beacon observation --> EST
  MAVU -- pose (TF), altitude --> EST
  MAVG -. imu (optional) .-> EST
  OD -- detections --> OT
  MAVU -- TF --> OT
  EST -- /ugv/odom --> OT
  OT -- /map/static --> GP
  OT -- /obstacles/tracks --> LP
  GP -- /plan/global --> LP
  EST -- /ugv/odom --> LP & CC & PC
  LP -- /plan/local --> CC
  LP -- /plan/local --> PC
  CC -- attitude setpoint --> MAVG
  PC -- velocity setpoint --> MAVU
  EST -- track_status --> SUP
  SUP -- set_mode / HOLD --> MAVG & MAVU
```

Frames follow REP-103/105 (ENU, FLU). mavros converts to and from ArduPilot NED/FRD at the boundary, so no node handles NED except inside the pure math library.

| Frame | Meaning | Published by |
| :--- | :--- | :--- |
| `map` | UAV EKF local origin (ENU) | mavros (uav) |
| `uav/base_link` | UAV body | mavros (uav), TF from `local_position/pose` |
| `uav/bore_ir_optical`, `uav/bore_rgb_optical`, `uav/fwd_rgb_optical` | Camera optical frames | static TF from calibration files |
| `ugv/base_link` | Car body (beacon plane origin) | `ugv_estimator` |

## 3. Nodes

Rates below are proposals taken from the architecture doc and ConOps, not requirements. Sim values in brackets where the sim camera differs (640x400 at 30 Hz today).

### 3.0 Adapters (the only sim/field-specific code)

| Adapter | Field | Sim | Output (same in both) |
| :--- | :--- | :--- | :--- |
| Bore IR camera | V4L2 driver node on the OV9281 (`/dev/video*`). Stamps each frame with the V4L2 buffer timestamp (CLOCK_MONOTONIC, converted to ROS time) minus the calibrated latency. See Q3. | `ros_gz_bridge` for `/downcam/image`; Gazebo header stamp is the capture time. | `/uav/bore_ir/image_raw` (`sensor_msgs/Image`, mono8), `/uav/bore_ir/camera_info` |
| `camera_info` | `camera_info_manager` from `calibration/bore_ir.yaml` | Same node, `calibration/sim_bore_ir.yaml` generated from the SDF, checked once at startup against Gazebo `CameraInfo`. SDF gets a `<distortion>` block so the undistort path runs in sim. | `/uav/<cam>/camera_info` |
| RGB cameras | V4L2/MJPEG at low rate for perception. The H.264 GCS video relay stays a GStreamer process outside the ROS graph (no decode/re-encode). | `ros_gz_bridge` for `/borecam_rgb/image`, `/fwdcam_rgb/image` | `/uav/bore_rgb/image_raw`, `/uav/fwd_rgb/image_raw` |
| MAVLink | `mavlink-router`: upstream `/dev/ttyAMA0` (TELEM2, 921600) and SiK serial to the car; local UDP endpoints for mavros and GCS | Same `mavlink-router` and config, upstream = SITL TCP 5762 (copter `-I0`) and 5772 (rover `-I1`) | mavros endpoints identical |
| Clock | System clock | `/clock` from `ros_gz_bridge`, nodes launched with `use_sim_time:=true` (decided, Q1) | ROS time |
| Static TF | `calibration/mounts.yaml` (measured) | `calibration/sim_mounts.yaml` (from SDF) | `uav/base_link → uav/*_optical` |

Two mavros instances, both in the production image:

- `/uav/mavros`: `tgt_system 1`. Uses `local_position/pose` (published to TF as `map → uav/base_link`), `altitude` (`mavros_msgs/Altitude`, stamped, relative alt for height fusion), `state`, `setpoint_velocity/cmd_vel`, services `set_mode`, `cmd/arming`. Stream rates: attitude and local position at 50 Hz (architecture §2.1).
- `/ugv/mavros`: `tgt_system 2`, over the SiK link. Uses `setpoint_raw/attitude`, `state`, `set_mode`; optionally `imu/data` and `vision_pose/pose` (Option B, Q8). Plugin allowlist kept small to save link bandwidth.
- `sys_time` plugin runs MAVLink `TIMESYNC` on both, so FCU timestamps arrive already mapped to the companion clock.

### 3.1 Detection

**1a. `beacon_detector`** (wraps today's `beacon.py`, unchanged math)

- Responsibilities: threshold, sub-pixel centroids, undistort with `K` and distortion from `camera_info`, LED identification and pose (dual-triangle P3P with a match check on the other LEDs, since 2026-12-03). Stateless per frame. No UAV pose, no NED.
- Subscribes: `/uav/bore_ir/image_raw`, `/uav/bore_ir/camera_info`.
- Publishes: `/uav/beacon/observation` (`evadersim_interfaces/BeaconObservation`: header = frame capture stamp and `uav/bore_ir_optical`; centroids; LED ids; beacon pose in camera frame with covariance; reprojection RMS; blob count). Debug: `~/debug_image` (annotated, throttled, off by default).
- Rate: per frame, 60 Hz [30 Hz].
- Parameters: beacon geometry, threshold, blob area bounds, each with source and uncertainty in the config file (audit finding 6).

**1b. `obstacle_detector`**

- Responsibilities: find obstacles in RGB (and optionally IR) images and report them in image space. Method is open (Q5).
- Subscribes: `/uav/bore_rgb/image_raw` and/or `/uav/fwd_rgb/image_raw` (+ `camera_info`).
- Publishes: `/obstacles/detections` (`vision_msgs/Detection2DArray`, camera frame, capture stamp).
- Rate: 2–10 Hz, set by the Pi CPU budget (Q5).

### 3.2 Estimation and tracking

**2a. `ugv_estimator`**

- Responsibilities:
  - Look up `map → uav/bore_ir_optical` from TF **at the frame stamp**. tf2 interpolates between the 50 Hz mavros poses, which replaces "latest attitude" pairing (audit finding 3).
  - Height fusion (baro relative altitude + PnP range, architecture §3.3), re-scale to ground (§3.4), heading (§3.5).
  - Car state filter (position, heading, speed, yaw rate) with prediction between frames, so downstream nodes get a state at their own rate.
  - Track status: acquiring / locked / coasting / lost, with time since last valid fix.
- Subscribes: `/uav/beacon/observation`, `/uav/mavros/altitude`, TF. Optional: `/ugv/mavros/imu/data` (car gyro yaw rate, link-budget dependent).
- Publishes: `/ugv/odom` (`nav_msgs/Odometry`, `map → ugv/base_link`, with covariance), TF `map → ugv/base_link`, `/ugv/track_status` (`evadersim_interfaces/TrackStatus`, includes fused height above beacon plane).
- Rate: update per observation; publish odom at 50 Hz (prediction).

**2b. `obstacle_tracker`**

- Responsibilities: project image detections to the ground plane (camera TF at the detection stamp plus fused height), associate across frames, classify static vs moving, maintain the static obstacle grid. Excludes the car's own footprint using `/ugv/odom`.
- Subscribes: `/obstacles/detections`, `/ugv/odom`, `/ugv/track_status`, TF.
- Publishes: `/obstacles/tracks` (`evadersim_interfaces/ObstacleArray`: id, position, velocity, size, covariance, static flag), `/map/static` (`nav_msgs/OccupancyGrid`, `map` frame).
- Rate: per detection batch; grid republished on change, at most 1 Hz.

### 3.3 Planning

**3. `global_planner`** (static obstacles)

- Responsibilities: route from the mission (preprogrammed path, Scenario 1, or operator path, Scenario 2) to a feasible car path around static obstacles, respecting the car's minimum turn radius.
- Subscribes: `/mission/route` (`nav_msgs/Path`, from the supervisor/GCS intake, Q6), `/map/static`, `/ugv/odom`.
- Publishes: `/plan/global` (`nav_msgs/Path`).
- Services: `~/replan` (`std_srvs/Trigger`).
- Rate: event-driven (new route, grid change that blocks the path), at most 1 Hz.
- Implementation: open (Q4). The leaning is a simple in-house goal server behind this interface, not Nav2.

**4. `local_planner`** (dynamic obstacles)

- Responsibilities: short-horizon trajectory that follows `/plan/global`, avoids predicted positions of moving obstacles and merges back (ConOps Scenario 4). Raises "blocked" when no safe trajectory exists.
- Subscribes: `/plan/global`, `/ugv/odom`, `/obstacles/tracks`, `/map/static`.
- Publishes: `/plan/local` (`evadersim_interfaces/Trajectory`: poses with speed and time-from-start, `map` frame), `/plan/local_status` (ok / blocked).
- Rate: 10 Hz.

### 3.4 Control

`car_controller` and `uav_position_controller` are the follow user, split into its two outputs. Each reads the car estimate and the quad's reported pose; neither reads truth. The two laws are plain functions in `evader-py` that the host runner calls (`evader_py.follow` is the quad half), and the ROS nodes are wrappers. Today the quad half runs inside `uav_goal_server`'s `FollowCar` goal, and no car law exists.

**5. `car_controller`**

- Responsibilities: track `/plan/local` (pure pursuit first, architecture §4 Option A) and turn it into the command ArduRover GUIDED accepts. Stops commanding when the track is lost or the odom is stale.
- Subscribes: `/plan/local`, `/ugv/odom`, `/ugv/track_status`.
- Publishes: the car's manual command `(steer, throttle)`, the command the filter reads on `/ugv/mavros/rc/in` (`car-ekf-design.md` §4.1), not `SET_ATTITUDE_TARGET`: the car has no position estimate and cannot take Guided setpoints. In the sim it goes through the car's RC receiver port, as the trainee's does. In the field the candidate is mavros `rc/override` (`RC_CHANNELS_OVERRIDE`); whether ArduRover accepts it from the companion's system id is unverified. Diagnostics: cross-track and heading error.
- Rate: 20 Hz (ConOps 10–20 Hz). Link load for the field transport is unmeasured.

**6. `uav_position_controller`**

- Responsibilities: place the UAV so the car and the path ahead stay inside the usable part of the bore IR frame (ConOps Scenario 3, 20% edge margin), inside the planned altitude band. Option to yaw the UAV so the long image axis follows the car's motion (sizing doc §7). ArduCopter still does the position/velocity loops; this node only computes the velocity setpoint.
- Subscribes: `/ugv/odom`, `/plan/local`, `/ugv/track_status`, TF (`map → uav/base_link`).
- Publishes: `/uav/mavros/setpoint_velocity/cmd_vel` (`geometry_msgs/TwistStamped`; becomes `SET_POSITION_TARGET_LOCAL_NED` velocity in GUIDED).
- Rate: 10–20 Hz.

### 3.5 Supporting nodes (not in the six, needed to run)

- `supervisor`: operating modes (ConOps §3), failsafes (ConOps §5: lost lock > 0.5 s → car HOLD; UAV RTL → car HOLD; immobilized flag), mode changes through mavros services, mission/route intake from the GCS. See Q9.
- `rosbag2` recorder (MCAP): all topics except raw images by default; raw IR at full rate on request. Same command in sim and field, so a field bag replays through the same nodes.
- `foxglove_bridge` (optional): live view from the GCS laptop over the 5.8 GHz link.

## 4. QoS

| Profile | Settings | Topics |
| :--- | :--- | :--- |
| Sensor | best effort, volatile, keep last 1–5 | `*/image_raw`, `/obstacles/detections` |
| State | reliable, volatile, keep last 10, deadline set per topic | `/uav/beacon/observation`, `/ugv/odom`, `/obstacles/tracks`, `/plan/local` |
| Latched | reliable, transient local, keep last 1 | `camera_info`, `/map/static`, `/plan/global`, `/mission/route`, `/ugv/track_status`, `/plan/local_status` |
| Commands to mavros | match the mavros subscriber QoS (`ros2 topic info -v`) | `setpoint_raw/attitude`, `setpoint_velocity/cmd_vel` |

- Deadline-missed events on `/ugv/odom` and `/plan/local` drive the controllers' stop behaviour and are reported to the supervisor, so stale data is detected by the middleware rather than by ad hoc timers.
- `beacon_detector` and `ugv_estimator` can run in one component container with intra-process transport if image copies cost too much on the Pi (Q3).
- RMW pinned in the image (`RMW_IMPLEMENTATION`), same in sim and field. Shared-memory transport between containers needs `ipc: shareable`/`host`.

## 5. Time handling

- One rule for every node: a message stamp is the **physical time the data was sampled**, on the ROS clock.
  - Camera frames: capture time (field: V4L2 buffer timestamp minus calibrated latency; sim: Gazebo render stamp).
  - Autopilot data: FCU `time_boot_ms` mapped through mavros `TIMESYNC`.
- Consumers combine data by stamp (TF lookup at the frame stamp, filter prediction to the stamp), never by arrival order.
- Field: ROS clock = system clock. Sim: ROS clock = Gazebo `/clock`. SITL is lockstepped to Gazebo over the JSON interface, so autopilot time and `/clock` agree and `TIMESYNC` behaves as on hardware.
- The sim camera adapter can delay delivery by the calibrated latency while keeping the capture stamp, so the estimator sees field-like late arrival. This is a sensor-layer effect, injected in the adapter.
- Record field renamed from `sim_time` to `t_capture`. Evaluators map it back to sim time on their side.

## 6. Packaging and images

Repository layout (moves production code out of `sim/`, audit finding 5):

```text
ros/src/
  evadersim_interfaces/     BeaconObservation, TrackStatus, ObstacleArray, Trajectory
  evadersim_perception/     beacon.py (pure library), beacon_detector, obstacle_detector
  evadersim_estimation/     ugv_estimator, obstacle_tracker
  evadersim_planning/       global_planner, local_planner
  evadersim_control/        car_controller, uav_position_controller, supervisor
  evadersim_drivers/        V4L2 IR camera node (field adapter)
  evadersim_bringup/        launch, config/{sim,field}.yaml, calibration/, mavros + mavlink-router configs
sim/                      worlds, models, params, scenarios, eval, harness, sim launch (ros_gz_bridge)
```

Images:

| Image | Base | Contents | Runs |
| :--- | :--- | :--- | :--- |
| `evadersim-companion` | `ros:jazzy-ros-base` (multi-arch amd64/arm64) | `ros/` workspace built with colcon, mavros (+ GeographicLib datasets), mavlink-router (pinned source build), OpenCV, rosbag2 MCAP, foxglove_bridge, `evader-py` (`pip install --no-deps` on the apt NumPy). No Gazebo, no SITL. | Pi 5 and sim, same tag |
| `evadersim:gazebo` | existing | adds `ros-jazzy-ros-gz` (Jazzy's paired Gazebo is Harmonic, which the sim already uses) | sim only |

- Build with `docker buildx --platform linux/amd64,linux/arm64`, pin the base by digest, record installed package versions in a lock file used by both (audit finding 11). The Mac host appears to be Apple Silicon, so the sim already runs the arm64 build natively.
- Sim compose: the `companion` service switches to `evadersim-companion:<tag>` running `ros2 launch evadersim_bringup companion.launch.py config:=sim`. New `gz-bridge` service (sim image) for images and `/clock`. `truth` stays on Gazebo transport and off the ROS graph, so production nodes cannot subscribe to truth even by mistake. Evaluators read the MCAP bag plus `truth.jsonl`.
- Field: `docker run --network host --ipc host --device /dev/video0 --device /dev/ttyAMA0 ... evadersim-companion:<tag> ros2 launch evadersim_bringup companion.launch.py config:=field` (or a `field/compose.yaml`).
- Each sim run gets its own `ROS_DOMAIN_ID` so parallel placement runs cannot cross-talk.

How this closes the audit findings:

| Audit finding | Addressed by |
| :--- | :--- |
| 1. Gazebo-bound runtime, no camera abstraction | Camera adapters (§3.0); detectors only see `sensor_msgs/Image` |
| 2. K from Gazebo, no distortion | `camera_info` from calibration files in both; SDF `<distortion>` |
| 3. Sim-time stamps, latest-attitude pairing | §5 stamp rule, mavros `TIMESYNC`, TF lookup at frame stamp |
| 4. No Pi-runnable image | `evadersim-companion` multi-arch image used by sim and field |
| 5. Production code under `sim/` | `ros/src/` packages |
| 6. Hardcoded constants | `config/{sim,field}.yaml` with provenance per value |
| 7. Sim-only MAVLink defaults, no router | mavlink-router in both, same config, different upstream |
| 8. JSONL output only | Topics + MCAP bag; MAVLink out through mavros |
| 11. Unpinned deps | Digest-pinned base, lock file |
| 16. `ATTITUDE` vs `ATTITUDE_QUATERNION` | mavros pose (quaternion) through TF |

Findings 9, 10 (param files, firmware parity) are independent of ROS and stay as the audit describes.

## 7. Questions

Decided: Q1 (sim time in the sim) and Q2 (mavros). All others are open, including Q4 (planners).

1. **Sim time (decided).** The sim runs every node with `use_sim_time:=true` on the Gazebo `/clock`. Field runs the system clock. This is consistent with integrity rule 2, because production code has no sim-specific time source or field and cannot tell the clocks apart. A wall-clock sim was rejected.
2. **ArduPilot interface (decided: mavros).** Chosen because it needs the least code: two mavros instances behind mavlink-router are configuration only, and `TIMESYNC`, NED/ENU conversion, TF publishing and setpoint encoding come built in. Rejected: ArduPilot native DDS (AP_DDS) needs a DDS-enabled build of the pinned 4.5 firmware plus a Micro XRCE-DDS agent per vehicle, and does not fit the SiK MAVLink link to the car. A custom pymavlink bridge node means writing and maintaining that conversion code ourselves.
3. **Language and camera driver.** Keep Python (rclpy) for the per-frame nodes and measure 60 Hz 1280x800 on the Pi, porting `beacon_detector` to C++ only if needed? For the field IR driver, check whether the stock `v4l2_camera` node stamps with the V4L2 buffer timestamp; if not, write a small driver in `evadersim_drivers`.
4. **Planner implementation (open; leaning toward a simple goal server).** Not decided yet. Current lean: a small in-house goal server (route/goal in, `/plan/global` out) rather than Nav2, which is a large dependency and can be painful to configure. The interfaces above (`Path`, `OccupancyGrid`, odometry, TF) stay Nav2-compatible, so Nav2 (e.g. Smac Hybrid-A* global, MPPI local for an Ackermann car) remains a drop-in option if the simple planners fall short.
5. **Obstacle detection.** Which cameras (bore RGB, forward RGB, IR) and which method (segmentation, height-from-motion, classical)? What counts as an obstacle for a 1/8 car (rocks, ruts, people)? This sets the detector rate and the Pi CPU budget.
6. **GCS route and click intake.** How do paths and clicks reach the companion: MAVLink mission protocol addressed to SYSID 191, a custom web UI, or Foxglove over the Wi-Fi link?
7. **Car failsafe heartbeat.** ArduRover's GCS failsafe watches heartbeats from `SYSID_MYGCS` (255 by default). Should the rover treat the companion (191) as its GCS, so the failsafe trips when the companion dies, or keep 255?
8. **Option A vs B for the car.** With our own `car_controller`, does the estimator also feed `VISION_POSITION_ESTIMATE` to the rover EKF (dead-reckoning through short dropouts), or stay Option A only?
9. **Supervisor.** Modes and failsafes need an owner that isn't in your list of six. A separate `supervisor` node is proposed. Agree, or fold it into one of the six?
10. **Distro.** ROS 2 Jazzy (LTS, Ubuntu 24.04, pairs with Gazebo Harmonic, arm64 supported). Confirm.
11. **`map` frame anchoring.** `map` is the UAV EKF origin, so UAV GPS drift moves world-fixed paths (architecture §3.6). Acceptable for Scenario 1, or anchor routes to a landmark?

## 8. Migration phases

1. **Same behaviour, new graph.** Workspace, `evadersim_interfaces`, multi-arch companion image, `ros_gz_bridge` adapter, `beacon_detector` + `ugv_estimator` (no filter yet), MCAP recording. Run find-car P1–P4 with the existing criterion and report the verdict as-is.
2. **Timing and calibration.** mavlink-router + mavros in sim, `TIMESYNC`, TF-at-stamp, calibration files, SDF distortion, height fusion.
3. **Control.** `car_controller` and `uav_position_controller`, supervisor failsafes; moving-car scenario.
4. **Planning and obstacles.** Detectors, tracker, both planners; a Scenario 4 world.
5. **Field bench.** Same image on the Pi 5 with the V4L2 adapter on the tripod setup (architecture Phase 2); replay field bags through the same nodes on the Mac.
