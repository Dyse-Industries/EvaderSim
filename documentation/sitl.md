# SITL subsystem

**Status:** Describes the tree as of 2026-12-04 · Light, not traced. The code wins where this page differs.

The SITL subsystem is every container in [`../sim/compose.yaml`](../sim/compose.yaml) except the companion's nodes, which are [`companion.md`](companion.md). It is one Compose project (`-p sim`). Commands and run recipes are in [`../README.md`](../README.md) and [`../sim/README.md`](../sim/README.md).

## Images

| Image | Built from | Contents |
| :--- | :--- | :--- |
| `evadersim:sitl` | `sim/docker/Dockerfile`, target `sitl` | ArduPilot SITL (`arducopter`, `ardurover`) from a pinned commit (`ARDUPILOT_REF`, Rover 4.5.7) |
| `evadersim:gazebo` | target `gazebo` | `sitl` plus Gazebo Harmonic, the `ardupilot_gazebo` plugin (`ARDUPILOT_GAZEBO_REF`), and the same OpenCV pin as `evader-py` |
| `evadersim:bridge` | target `bridge` | ROS 2 Jazzy `ros_gz_bridge`. No Gazebo |
| `evadersim:rqt` | target `rqt`, built on the companion image | rqt and its plugins, for viewing on the Mac. Not in the compose file. `./evader build rqt` builds it; `./evader rqt` runs it |
| `evadersim-companion:dev` | `ros/docker/Dockerfile`, context the repository root | The field companion image. The SITL stack starts it; its contents are in [`companion.md`](companion.md) |

## Services

Every service shares the `gz` container's network namespace, so all ports below are on localhost. ROS services also share its IPC namespace, so Fast DDS shared memory works. Each service tees its output to `<service>.log` under `$RUN` (`sim/results/<test>/<case>/`).

| Service | Image | Profile | Does |
| :--- | :--- | :--- | :--- |
| `gz` | gazebo | always | `gz sim` server, headless rendering, `worlds/air_ground.sdf`. Publishes port 8090 to the host |
| `copter` | gazebo | always | ArduCopter SITL, instance 0, JSON model, after Gazebo is up |
| `rover` | gazebo | always | ArduRover SITL, instance 1, with `ugv.parm` and `ugv_sim.parm` |
| `clock-bridge` | bridge | always | Bridges Gazebo `/clock`, `/downcam/image` and `/downcam/camera_info` into ROS, remapped to `/uav/bore_ir/image_raw` and `/uav/bore_ir/camera_info`. UDP-only Fast DDS, because it runs as root and the companion does not |
| `companion` | companion | always | `ros2 launch evadersim_bringup companion.launch.py config:=sim` |
| `truth` | gazebo | test | Gazebo ground-truth poses to `truth.jsonl` |
| `estimate-recorder` | companion | test | `/ugv/odom` to `estimates.jsonl`, in local NED, with the quad position at the fix stamp |
| `smoke-gcs`, `smoke` | gazebo, companion | test | The smoke run (only when `TEST=smoke`; otherwise they sleep) |
| `operator` | companion | test | Sends the goal: `HoverAt` 15 m for find-car, `FollowCar` 150 s for track-car |
| `find-car`, `track-car` | gazebo | test | The scenario for that run (only the one `TEST` names runs) |
| `rc-bridge` | gazebo | sim | Browser controllers in, RC receiver packets out; serves the control page on 8090 |
| `fpv` | gazebo | sim | Republishes the bore RGB frame, whole and lightly blurred, as `/fpv/bore_rgb` for the page |
| `session` | gazebo | sim | Spawns the car 3 m north, connects to both autopilots so they boot, logs the car's status text |
| `goal` | companion | sim | Sends a one-hour `FollowCar` |
| `summary` | sitl | summary | Writes the find-car set verdict after the placements |

## Ports

| Port | What |
| :--- | :--- |
| 9002, 9012 | ArduPilot JSON link, Gazebo plugin to copter and rover |
| 5760, 5770 | SITL MAVLink serial 0 (copter, rover): the harness and `session` |
| 5762, 5772 | SITL serial 1: the companion's mavlink-router |
| 5763, 5773 | SITL serial 2: `rc_input.link` reads arm state and mode switch |
| 5501, 5511 | SITL RC receiver input (UDP), quad and car |
| 8090 | Control page and camera MJPEG streams (host-published) |

## World and models

- `worlds/air_ground.sdf`: 1 ms physics step, real-time factor 1, a 200 m ground plane, low ambient light standing in for the scene behind an 850 nm filter. The quad (`iris`) starts at the origin, nose north. The world frame is ENU. The car is spawned per case by the scenario or `session`.
- `models/iris_downcam`: `iris_with_ardupilot` plus four cameras at 30 Hz with the bore IR lens (60° HFOV): bore IR 1280×800 mono (the one the companion reads), bore RGB, forward IR and forward RGB. The other three are shown only on the browser page.
- `models/evadersim_car`: 1/8 scale Ackermann car with placeholder chassis, wheel and mass values. The beacon is 4 emissive disks in the dual-triangle layout, the same coordinates as `SIM_LED_LAYOUT_BODY` in `evader_py.scenes`. Steering on servo 1 and throttle on servo 3.

## Parameters

- `params/ugv.parm`: the car's vehicle configuration, shared with the field: system id 2, no GPS, no compass.
- `params/ugv_sim.parm`: sim only. GPS disabled, arming checks off, servo mapping to the Gazebo plugin.
- `params/sitl_nolog.parm`: SITL file logging off, because this SITL build aborts in the file logger (open issue).

## Harness, scenarios and eval

- `harness/`: MAVLink helpers, Gazebo world helpers (spawn the car, wait on a condition), ENU-to-NED frames, JSON-lines records, waits, the truth logger, the estimate recorder, and a stopwatch that skips Mac sleep.
- `scenarios/`: `link_gcs` and `link_check` (smoke), `find_car`, `track_car`. A scenario observes and drives the car; the goal comes from the `operator` service.
- `eval/`: pure functions of the record files. `find_car` scores mission and accuracy against the sizing bound in `budget.py` (a placeholder bound). `sets` gives the find-car set verdict. `track_car` reports errors and gaps with no pass line.
- `run_set.sh` runs a test over its cases on a fresh stack each; `evader` is the short-command wrapper.

## Operator services

The browser session is the training sim. `rc_input/bridge.py` turns a keyboard or Xbox controller into 16 RC channels every 20 ms and sends them to the vehicle's SITL RC receiver port, the path a field receiver uses, never MAVLink override. Losing a controller is a sim error: the bridge stops that vehicle's input and pauses Gazebo, and the SITLs stop with it in lockstep. Channel maps are `rc_input/maps/car.toml` and `quad.toml`. Requirements are [`simulation/rc-operator-input-design.md`](simulation/rc-operator-input-design.md); the page is described in [`../sim/rc_input/README.md`](../sim/rc_input/README.md).

## The mount boundary

The companion container mounts `sim/results/<test>/<case>/companion/` as `/log`, `evader-py` as `/opt/evader-py`, and the host `config/sim.yaml` read-only so detector parameters apply without a rebuild. It does not mount `sim/` and never sees truth records. It sees camera images, MAVLink and `evader-py`. The test-profile services that run in the companion image (`estimate-recorder`, `smoke`, `operator`) do mount `sim/`; they are harness, not the system under test.
