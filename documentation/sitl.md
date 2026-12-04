# SITL subsystem

**Status:** Describes the tree as of 2026-12-04 · Light, not traced. The code wins where this page differs.

The SITL subsystem is every container in [`../sim/compose.yaml`](../sim/compose.yaml) except the companion's nodes, which are [`companion.md`](companion.md). It is one Compose project (`-p sim`). How to run a procedure is [`start.md`](start.md). Image build commands are [`../sim/README.md`](../sim/README.md).

## Images

| Image | Built from | Contents |
| :--- | :--- | :--- |
| `evadersim:sitl` | `sim/docker/Dockerfile`, target `sitl` | ArduPilot SITL (`arducopter`, `ardurover`) from a pinned commit (`ARDUPILOT_REF`, Rover 4.5.7) |
| `evadersim:gazebo` | target `gazebo` | `sitl` plus Gazebo Harmonic, the `ardupilot_gazebo` plugin (`ARDUPILOT_GAZEBO_REF`), and the same OpenCV pin as `evader-py` |
| `evadersim:bridge` | target `bridge` | ROS 2 Jazzy `ros_gz_bridge`. No Gazebo |
| `evadersim:rqt` | target `rqt`, built on the companion image | rqt and its plugins, for viewing on the Mac. Not in the compose file. `./evader build rqt` builds it; `./evader rqt` runs it |
| `evadersim:harness` | target `harness`, built on the companion image | Test image: Gazebo client and pymavlink on the companion image. Runs `evader_sim_py`. Root, Fast DDS on UDP. Not the field image |
| `evadersim-companion:dev` | `ros/docker/Dockerfile`, context the repository root | The field companion image. The SITL stack starts it; its contents are in [`companion.md`](companion.md) |

## Services

Every service shares the `gz` container's network namespace, so all ports below are on localhost. ROS services also share its IPC namespace, so Fast DDS shared memory works. Each service tees its output to `<service>.log` under `$RUN` (`sim/results/<test>/<case>/`).

| Service | Image | Profile | Does |
| :--- | :--- | :--- | :--- |
| `gz` | gazebo | always | `gz sim` server, headless rendering, `$WORLD_FILE` (default `assets/worlds/air_ground.sdf`). Publishes port 8090 to the host |
| `copter` | gazebo | always | ArduCopter SITL, instance 0, JSON model, after Gazebo is up |
| `rover` | gazebo | always | ArduRover SITL, instance 1, with `ugv.parm` and `ugv_sim.parm` |
| `clock-bridge` | bridge | always | Bridges Gazebo `/clock`, `/downcam/image` and `/downcam/camera_info` into ROS, remapped to `/uav/bore_ir/image_raw` and `/uav/bore_ir/camera_info`. UDP-only Fast DDS, because it runs as root and the companion does not |
| `companion` | companion | always | `ros2 launch evadersim_bringup companion.launch.py config:=sim` |
| `truth` | gazebo | always | Gazebo ground-truth poses to `truth.jsonl` |
| `estimate-recorder` | companion | test | `/ugv/odom` to `estimates.jsonl`, in local NED, with the quad position at the fix stamp |
| `test` | harness image | test | One procedure (`$TEST`: smoke or track). Runs `evader_sim_py.runner` |
| `rc-bridge` | gazebo | sim | Browser controllers in, RC receiver packets out; serves the control page on 8090 |
| `fpv` | gazebo | sim | Republishes the bore RGB frame, whole and lightly blurred, as `/fpv/bore_rgb` for the page |
| `session` | gazebo | sim | Spawns the car at the start pose (default 3 m north), connects to both autopilots so they boot, logs the car's status text |
| `goal` | companion | sim | Sends a one-hour `FollowCar` |

## Ports

| Port | What |
| :--- | :--- |
| 9002, 9012 | ArduPilot JSON link, Gazebo plugin to copter and rover |
| 5760, 5770 | SITL MAVLink serial 0 (copter, rover): the test runner and `session` |
| 5762, 5772 | SITL serial 1: the companion's mavlink-router |
| 5763, 5773 | SITL serial 2: `evader_web_ui.link` reads arm state and mode switch |
| 5501, 5511 | SITL RC receiver input (UDP), quad and car |
| 8090 | Control page and camera MJPEG streams (host-published) |

## World and models

- `assets/worlds/air_ground.sdf`: 1 ms physics step, real-time factor 1, a 200 m ground plane, low ambient light standing in for the scene behind an 850 nm filter. The quad (`iris`) starts at the origin, nose north. The world frame is ENU. The car is spawned per case by the test runner or `session`.
- `assets/models/iris_downcam`: `iris_with_ardupilot` plus four cameras at 30 Hz with the bore IR lens (60° HFOV): bore IR 1280×800 mono (the one the companion reads), bore RGB, forward IR and forward RGB. The other three are shown only on the browser page.
- `assets/models/evadersim_car`: 1/8 scale Ackermann car with placeholder chassis, wheel and mass values. The beacon is 4 emissive disks in the dual-triangle layout, the same coordinates as `SIM_LED_LAYOUT_BODY` in `evader_py.scenes`. Steering on servo 1 and throttle on servo 3.

## Parameters

- `assets/params/ugv.parm`: the car's vehicle configuration, shared with the field: system id 2, no GPS, no compass.
- `assets/params/ugv_sim.parm`: sim only. GPS disabled, arming checks off, servo mapping to the Gazebo plugin.
- `assets/params/sitl_nolog.parm`: SITL file logging off, because this SITL build aborts in the file logger (open issue).

## Test package

`evader_sim_py` is the test package: wait, truth logger, estimate recorder, and the smoke/track runner. Static content is under `assets/`. `scripts/run_set.sh` runs one procedure on a fresh stack; `evader` is the short command.

## Operator services

The browser session is the training sim. `evader_web_ui/bridge.py` turns a keyboard or Xbox controller into 16 RC channels every 20 ms and sends them to the vehicle's SITL RC receiver port, the path a field receiver uses, never MAVLink override. Losing a controller is a sim error: the bridge stops that vehicle's input and pauses Gazebo, and the SITLs stop with it in lockstep. Channel maps are `evader_web_ui/maps/car.toml` and `quad.toml`. Requirements are [`simulation/rc-operator-input-design.md`](simulation/rc-operator-input-design.md); the page is described in [`../sim/evader_web_ui/README.md`](../sim/evader_web_ui/README.md).

## The mount boundary

The companion container mounts `sim/results/<test>/<case>/companion/` as `/log`, `evader-py` as `/opt/evader-py`, and the host `config/sim.yaml` read-only so detector parameters apply without a rebuild. It does not mount `sim/` and never sees truth records. It sees camera images, MAVLink and `evader-py`. The test runner and the `estimate-recorder` do mount `sim/`; they are not the system under test.
