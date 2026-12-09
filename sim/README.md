# Simulation

All dependencies run in Docker. Compose starts Gazebo, SITL, and the companion (`-p sim`).
Run commands from this `sim/` directory.

## Quick commands

| Command | Runs |
| :--- | :--- |
| `evadersim sim` | Start the browser session in the background; open http://localhost:8090/ |
| `evadersim log` | Follow compose logs for the running session |
| `evadersim validate smoke` | One smoke run on a fresh stack (`record:=false`) |
| `evadersim validate track` | One track run on a fresh stack |
| `evadersim validate all` | `smoke` then `track`, each on a fresh stack |
| `EVADER_SKIP_BUILD=1` | Skip companion/harness image rebuild |
| `EVADER_FORCE_BUILD=1` | Rebuild even when images already exist |
| `evadersim attach [name]` | Shell in the running companion (`name` if more than one) |
| `evadersim sweep` | Closed-path track grid, looping rover models, then worlds, then paths; `evader analyze` per case, then `evader score` once (`--overnight` runs every rover model and world) |
| `evadersim stop` / `down` | Stop containers; then `evader analyze` on the last run |
| `evadersim build, sim, rqt` | Comma-separated verbs run in order; the chain stops at the first failure. `log`, `rqt` and `attach` must come last |

Analysis, scoring and pruning without the sim are evader-py's `evader` command ([`../evader-py/README.md`](../evader-py/README.md#the-evader-command)).

## Images

| Image | Built from | Contents |
| :--- | :--- | :--- |
| `evader:sitl` | `sim/docker/Dockerfile`, target `sitl` | ArduPilot SITL (`arducopter`, `ardurover`) from a pinned commit (`ARDUPILOT_REF`, Rover 4.5.7) |
| `evader:gazebo` | target `gazebo` | `sitl` plus Gazebo Harmonic, the `ardupilot_gazebo` plugin (`ARDUPILOT_GAZEBO_REF`), and the same OpenCV pin as `evader-py` |
| `evader:bridge` | target `bridge` | ROS 2 Jazzy `ros_gz_bridge`. No Gazebo |
| `evader:harness` | target `harness`, built on the companion image | Test image: Gazebo client and pymavlink on the companion image. Runs `evadersim_py`. Root, Fast DDS on UDP. Not the field image |
| `evader-companion:dev` | `ros/docker/Dockerfile`, context the repository root | The field companion image, including rqt. The SITL stack starts it; its contents are in [`../ros/ARCHITECTURE.md`](../ros/ARCHITECTURE.md). `evadersim rqt` runs `ros2 launch evader_companion rqt.launch.py` on this image |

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

## Runner contract

- Procedures are hard-coded: `smoke` and `track`.
- Canonical entrypoint: `python3 -m evadersim_py.smoke_track_runner`.
- Track sets `battery_low_fraction` to `1.0` by default.
- Track waits for FCU ready, starts FollowCar, and drives when `/uav/rover_arm_command`
  is `ARM` (goal server arms the rover from track lock). Quad arming stays on the goal server.
- No scoring in the runner. `run.json` is the pass/fail record.
- Track records `rtf` from `truth.jsonl` sim span over the procedure wall clock.
  Set `MIN_EXPECTED_RTF` (e.g. `0.8`) to fail the run when RTF is below that floor.
- Gazebo must be healthy (pose topic + UDP 9002) before SITL starts. `rover-spawn`
  binds UDP 9012 before `rover`. Both ArduPilot plugins use `lock_step` 0.
- Hot-path Gazebo helpers (`simcam` set_pose, `gz_controls` play/pause/step) use a
  long-lived `gz.transport13.Node.request(...)` instead of spawning `gz service`
  each call. A short-lived CLI client joins discovery and often exits before the
  reply; Gazebo then logs `NodeShared::RecvSrvRequest() error sending response:
  Host unreachable` and RTF drops. Pattern: [Gazebo Transport Python — Service
  Requester](https://gazebosim.org/api/transport/13/python.html#service-requester)
  ([`requester.py`](https://github.com/gazebosim/gz-transport/blob/gz-transport13/python/examples/requester.py)).

## Start flags

| Flag | Default |
| :--- | :--- |
| `--rover-north`, `--rover-east`, `--rover-heading` | 3 m north, 0 east, heading 0 |
| `--world FILE` | `assets/worlds/offroad_drive.sdf` (`air_ground` for `evadersim validate`) |
| `--rc FILE` | none; track only |
| `--battery-low-fraction F` | `1.0` in tests |

`--world` and `--rc` files must be under `sim/`. World file stem must match SDF `<world name>`.

## What each run does

| Run | Behavior | Output |
| :--- | :--- | :--- |
| `smoke` | Clock, mavros links, GUIDED + arm/disarm | `results/smoke/<case>/run.json` |
| `track` | Arm both, start `FollowCar` 150 s via mission client, drive 4 m leg or RC, wait disarm | `results/track/<case>/run.json` |

The test container always exits `0` so compose does not treat a soft procedure
outcome as a stack failure. `run.json` carries `status_code` (`0` when
`step: done`; `3` on timeout / unfinished step / `MIN_EXPECTED_RTF` / lock
warning) and `stopped_at` when unfinished. The host CLI prints that code and
returns it. `run.json` also includes `rtf`, `sim_span_s`, and `wall_span_s`
after track.

## Operator services

The browser session is the companion operator console ([`../ros/src/evader_operator/README.md`](../ros/src/evader_operator/README.md)). Quad sticks use MAVROS `rc/override`. Car sticks go through the quad-mounted RC radio abstraction, remapped in sim to SITL UDP `5511` so the car's receiver path still sees normal RC. Losing a controller is a simulator error: the bridge stops that vehicle's input and pauses Gazebo via `gz_controls`. Channel maps ship in the package. Requirements are [`../documentation/simulation/rc-operator-input-design.md`](../documentation/simulation/rc-operator-input-design.md).

## The mount boundary

The companion container mounts `sim/results/<test>/<case>/companion/` as `/log`, `evader-py` as `/opt/evader-py`, host `config/sim.yaml`, and the host `evader_operator` / `evader_estimation` / `evader_perception` packages over the image install so node edits apply without a rebuild. It does not mount `sim/` and never sees truth records. It sees camera images, MAVLink and `evader-py`. The test runner and the `estimate-recorder` do mount `sim/`; they are not the system under test.

## Layout

| Path | Role |
| :--- | :--- |
| `evadersim-py/` | Sim helpers package (`evadersim_py` import): smoke/track runner, Gazebo ready/spawn, truth, estimates, car driver, follow camera, gz_controls. See [`evadersim-py/README.md`](evadersim-py/README.md). |
| `scripts/` | Host helpers (`run_set.sh` compatibility) and compose health/spawn stubs |
| `assets/` | Static sim content: `params/`, `worlds/`, `models/`; see [`assets/README.md`](assets/README.md) |
| `docker/` | `Dockerfile` for SITL, Gazebo, clock-bridge and harness targets (the analysis image is `../evader-py/docker/Dockerfile`) |

## Service + scripts

- `/sim/scripts/run_set.sh smoke|track` (compatibility wrapper around `evadersim_py.runtime.run_test`)
- In-container test service runs `python3 -m evadersim_py.smoke_track_runner` directly
- `/sim/scripts/run_all_cases.sh`

From the host: `evadersim validate all`.
