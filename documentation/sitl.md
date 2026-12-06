# SITL subsystem

**Status:** Describes the tree as of 2026-12-04 · Light, not traced. The code wins where this page differs.

The SITL subsystem is every container in [`../sim/compose.yaml`](../sim/compose.yaml) except the companion's nodes, which are [`companion.md`](companion.md). It is one Compose project (`-p sim`). How to run a procedure is [`start.md`](start.md). Image build commands are [`../sim/README.md`](../sim/README.md).

## Images

| Image | Built from | Contents |
| :--- | :--- | :--- |
| `evader:sitl` | `sim/docker/Dockerfile`, target `sitl` | ArduPilot SITL (`arducopter`, `ardurover`) from a pinned commit (`ARDUPILOT_REF`, Rover 4.5.7) |
| `evader:gazebo` | target `gazebo` | `sitl` plus Gazebo Harmonic, the `ardupilot_gazebo` plugin (`ARDUPILOT_GAZEBO_REF`), and the same OpenCV pin as `evader-py` |
| `evader:bridge` | target `bridge` | ROS 2 Jazzy `ros_gz_bridge`. No Gazebo |
| `evader:harness` | target `harness`, built on the companion image | Test image: Gazebo client and pymavlink on the companion image. Runs `evadersim_py`. Root, Fast DDS on UDP. Not the field image |
| `evader-companion:dev` | `ros/docker/Dockerfile`, context the repository root | The field companion image, including rqt. The SITL stack starts it; its contents are in [`companion.md`](companion.md). `./evadersim rqt` runs `ros2 launch evader_companion rqt.launch.py` on this image |

## Services

Every service shares the `gz` container's network namespace, so all ports below are on localhost. ROS services also share its IPC namespace, so Fast DDS shared memory works. Each service tees its output to `<service>.log` under `$RUN` (`sim/results/<test>/<case>/`).

| Service | Image | Profile | Does |
| :--- | :--- | :--- | :--- |
| `gz` | gazebo | always | `gz sim` server, headless rendering, `$WORLD_FILE` (sim default `assets/worlds/offroad_drive.sdf`; tests use `air_ground.sdf`). Healthy when pose topic and UDP 9002 are up. Publishes port 8090 to the host |
| `rover-spawn` | gazebo | always | One-shot: spawn `evadersim_rover` at `$ROVER_*` and wait until UDP 9012 is bound |
| `copter` | gazebo | always | ArduCopter SITL, instance 0, JSON model, after Gazebo is healthy (port 9002) |
| `rover` | gazebo | always | ArduRover SITL, instance 1, after `rover-spawn` (port 9012), with `ugv.parm` and `ugv_sim.parm` |
| `clock-bridge` | bridge | always | Bridges Gazebo `/clock` and the quad cameras (bore IR/RGB, forward IR/RGB, simcam) into ROS. UDP-only Fast DDS, because it runs as root and the companion does not |
| `companion` | companion | always | `ros2 launch evader_companion companion.launch.py config:=sim` (includes `evader_operator` operator console + FPV) |
| `truth` | gazebo | always | Gazebo ground-truth poses to `truth.jsonl` |
| `estimate-recorder` | companion | test | `/ugv/odom` to `estimates.jsonl`, in local NED, with the quad position at the fix stamp |
| `test` | harness image | test | One procedure (`$TEST`: smoke or track). Runs `evadersim_py.smoke_track_runner` |
| `gz-controls` | gazebo | sim | Play / pause / step the Gazebo world over UDP for the operator console |
| `simcam` | gazebo | sim | Moves the world sim camera so the quad and rover stay in frame |
| `rover-model-spawner` | gazebo | sim | Holds serial-0 after `rover-spawn`, connects to both autopilots so they boot, logs the rover's status text |

## Ports

| Port | What |
| :--- | :--- |
| 9002, 9012 | ArduPilot JSON link, Gazebo plugin to copter and rover |
| 5760, 5770 | SITL MAVLink serial 0 (copter, rover): the test runner and `rover-model-spawner` |
| 5762, 5772 | SITL serial 1: the companion's mavlink-router |
| 5501, 5511 | SITL RC receiver input (UDP); car radio backend remaps to 5511 in sim |
| 8090 | Operator console HTTP/WebSocket (companion; host-published on `gz`) |
| 8091 | `gz_controls` UDP commands from the operator console |

## World and models

- `assets/worlds/offroad_drive.sdf` (sim default): same physics and spawn hooks as `air_ground`, with grass texture, mud patches, and trees for operator drive practice. The world frame is ENU. The rover is spawned per case by the test runner or `rover-model-spawner`.
- `assets/worlds/air_ground.sdf` (test default): 1 ms physics step, real-time factor 1, a 200 m dark grid ground plane, low ambient light standing in for the scene behind an 850 nm filter. The quad (`iris`) starts at the origin, nose north.
- `assets/models/iris_downcam`: `iris_with_ardupilot` plus four cameras at 30 Hz with the bore IR lens (60° HFOV): bore IR 1280×800 mono (the one the companion reads), bore RGB, forward IR and forward RGB. The other three are shown only on the browser page.
- `assets/models/iris_with_ardupilot`: local overlay of the ArduPilot Gazebo model with `fdm_port_in` 9002 and `lock_step` 0 (avoids a dual-SITL physics freeze).
- `assets/models/evadersim_rover`: 1/8 scale Ackermann car with placeholder chassis, wheel and mass values. The beacon is 4 emissive disks in the dual-triangle layout, the same coordinates as `SIM_LED_LAYOUT_BODY` in `evader_py.estimation.example_coefficients`. Steering on servo 1 and throttle on servo 3. `fdm_port_in` 9012, `lock_step` 0.

## Parameters

- `assets/params/ugv.parm`: the car's vehicle configuration, shared with the field: system id 2, no GPS, no compass.
- `assets/params/ugv_sim.parm`: sim only. GPS disabled, arming checks off, servo mapping to the Gazebo plugin.
- `assets/params/sitl_nolog.parm`: SITL file logging off, because this SITL build aborts in the file logger (open issue).

## Test package

`evadersim-py` (`evadersim_py`) is the test package: wait, truth logger, estimate recorder, and the smoke/track runner. Static content is under `assets/`. `scripts/run_set.sh` runs one procedure on a fresh stack; `evader` is the short command.

## Operator services

The browser session is the companion operator console ([`../ros/src/evader_operator`](../ros/src/evader_operator/README.md)). Quad sticks use MAVROS `rc/override`. Car sticks go through the quad-mounted RC radio abstraction, remapped in sim to SITL UDP `5511` so the car's receiver path still sees normal RC. Losing a controller is a simulator error: the bridge stops that vehicle's input and pauses Gazebo via `gz_controls`. Channel maps ship in the package. Requirements are [`simulation/rc-operator-input-design.md`](simulation/rc-operator-input-design.md).

## The mount boundary

The companion container mounts `sim/results/<test>/<case>/companion/` as `/log`, `evader-py` as `/opt/evader-py`, host `config/sim.yaml`, and the host `evader_operator` / `evader_estimation` / `evader_perception` packages over the image install so node edits apply without a rebuild. It does not mount `sim/` and never sees truth records. It sees camera images, MAVLink and `evader-py`. The test runner and the `estimate-recorder` do mount `sim/`; they are not the system under test.
