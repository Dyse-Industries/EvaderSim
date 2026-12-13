# Simulation

All dependencies run in Docker. Images, services, profiles, ports and raw compose commands: [`../documentation/compose.md`](../documentation/compose.md).
Run commands from this `sim/` directory.

## Quick commands

| Command | Runs |
| :--- | :--- |
| `evadersim sim` | Start the browser session in the background; open http://localhost:8090/ |
| `evadersim log` | Follow compose logs for the running session |
| `evadersim validate smoke` | One smoke run on a fresh stack (`record:=false`) |
| `evadersim validate track` | One track run on a fresh stack |
| `evadersim validate all` | `smoke`, then `launch`, then `latch`, then `track`, each on a fresh stack |
| `EVADER_SKIP_BUILD=1` | Skip companion/harness image rebuild |
| `evadersim attach [name]` | Shell in the running companion (`name` if more than one) |
| `evadersim play BAG` | Replay that MCAP in a one-off companion container (ROS domain 12). `--replace slot:package/executable` swaps a node. |
| `evadersim sweep` | Closed-path track grid, looping rover models, then worlds, then paths; `evader analyze` per case, then `evader score` once (`--overnight` runs every rover model and world) |
| `evadersim stop` / `down` | Stop containers; then `evader analyze` on the last run |
| `evadersim build && evadersim sim && evadersim rqt` | Chain commands with `&&`; the shell stops at the first failure |
| `evadersim notebook {start,stop,export}` | Start/stop Jupyter notebooks or export them via `nbconvert` (default HTML) |

```mermaid
flowchart LR
    sim["evadersim sim\n(interactive)"] --> stack["Compose sim stack\n(gz + copter + rover + companion)"]
    val["evadersim validate\n(smoke | launch | latch | track | all)"] --> orch["orchestrator\nscenario_orchestrator"]
    sweep["evadersim sweep\n(evader_py.scenario sweep)"] --> orch
    orch -- "scenario.json" --> runner["runner\nscenario_runner"]
    runner -- "goals" --> stack
    orch -- "bag" --> extract["extract → HDF5"]
    extract --> analyze["evader analyze"]
    sweep --> score["evader score"]
```

Analysis, scoring and pruning without the sim are evader-py's `evader` command ([`../evader-py/README.md`](../evader-py/README.md#the-evader-command)).

## Compose

See [`../documentation/compose.md`](../documentation/compose.md).

## Stack

```mermaid
flowchart LR
    subgraph SITL["SITL stack (sim/compose.yaml)"]
        GZ["gz: Gazebo, offroad_drive.sdf"]
        CP["copter: ArduCopter SITL, instance 0"]
        RV["rover: ArduRover SITL, instance 1"]
        BR["clock-bridge: /clock and cameras into ROS"]
        OPS["sim helpers: gz-controls, simcam, serial0-hold"]
        RUNS["runner: evadersim_py.scenario_runner"]
    end
    subgraph COMP["companion container (field image)"]
        MR["mavlink-router"]
        MU["mavros /uav"]
        MG["mavros /ugv"]
        BD["beacon_detector"]
        UE["ugv_estimator"]
        GS["uav_goal_server"]
        UGS["ugv_goal_server"]
        SP["uav_setpoint_controller"]
        UI["evader_operator operator console"]
    end
    GZ <--> CP
    GZ <--> RV
    GZ --> BR --> BD --> UE
    CP <--> MR
    RV <--> MR
    MR <--> MU
    MR <--> MG
    MG -- "RC channels" --> UE
    UE -- "/ugv/odom, /ugv/track_status" --> GS
    UE -- "/ugv/odom, /ugv/track_status" --> SP
    RUNS -- "HoverAt, FollowCar, land" --> GS
    RUNS -- "DriveTrajectory" --> UGS
    UI -- "HoverAt, FollowCar, land" --> GS
    UGS -- "/ugv/drive_ff" --> UI
    UI -- "/operator/uav_control_latch" --> GS
    UI -- "/operator/ugv_control_latch" --> UGS
    UI -- "muxed car RC / UDP 5511" --> RV
    GS -- "mode, arm, takeoff, land, lifecycle" --> SP
    GS -- "lifecycle" --> BD
    SP -- "position and velocity setpoints" --> MU
    MU -- "battery" --> GS
    MG -- "battery" --> GS
    MU -- "battery" --> UGS
    MG -- "battery" --> UGS
```

Node behavior is [`../ros/ARCHITECTURE.md`](../ros/ARCHITECTURE.md). A run passes through separate owners. Each calls the next through a file or an action.

| Owner | Owns | Does not |
| :--- | :--- | :--- |
| `evader_py.scenario`, `evader_py.goals` | The `Scenario` type, the sweep axes, and the goal tuples. A mission is a named goal tuple (`smoke`, `guidance`, `launch_land`). | Import ROS, Gazebo, or compose |
| Orchestrator | Build the sweep, prepare each run directory, start and stop compose, hand one scenario to the runner, extract the bag | Talk to a vehicle |
| Runner | Read one `scenario.json`, wait until companion health is ok, send each goal at its timestamp, write `run.json` | Arm, take off, land, change mode, or drive the car RC port |
| Goal servers | Each vehicle's start-up and tear-down for each action ([`../ros/src/evader_guidance/README.md`](../ros/src/evader_guidance/README.md)) | Know about scenarios, sweeps, or truth |
| Operator console | The same actions as the runner, from the browser | Hold its own vehicle policy |
| Extract | Bag to HDF5 replay files | Run the sim |

## Runner contract

- One scenario per run. Missions are hard-coded goal tuples in `evader_py.goals` (`smoke`, `guidance`, `launch_land`).
- Entrypoint: `python3 -m evadersim_py.scenario_runner`. Reads `$RUN/scenario.json`, writes `$RUN/run.json`.
- The runner sends goals (`HoverAt`, `FollowCar`, `land`, `DriveTrajectory`) at their timestamps and drives the simulated operator. Arming, mode, takeoff and landing stay on the goal servers.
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
| `--rover-model NAME` / `--heavy` | `evadersim_rover` (`--heavy` sets `evadersim_rover_heavy`) |
| `--world FILE` / `--off-road` | `assets/worlds/air_ground.sdf` (`--off-road` sets `offroad_drive.sdf`) |
| `--rc FILE` | none; track only |
| `--battery-low-fraction F` | `1.0` in tests |
| `--alt METERS` | config default (`follow.height_m` on guidance nodes) |
| `--lighting {cave,normal,ultra-bright}` | world SDF default (applied via `gz-controls` in all sim modes) |

`--world` and `--rc` files must be under `sim/`. World file stem must match SDF `<world name>`.

## What each run does

| Run | Behavior | Output |
| :--- | :--- | :--- |
| `smoke` | Clock, mavros links, GUIDED + arm/disarm | `results/smoke/<case>/run.json` |
| `launch` | Send one `HoverAt`. The quad server launches and the goal ends in a hold | `results/launch/<case>/run.json` |
| `track` | Send `FollowCar` and `DriveTrajectory`, drive the path, then cancel the goals | `results/track/<case>/run.json` |

The test container always exits `0` so compose does not treat a soft procedure
outcome as a stack failure. `run.json` carries `status_code` (`0` when
`step: done`; `3` on timeout / unfinished step / `MIN_EXPECTED_RTF` / lock
warning) and `stopped_at` when unfinished. The host CLI prints that code and
returns it. `run.json` also includes `rtf`, `sim_span_s`, and `wall_span_s`
after track.

## Operator services

The browser session is the companion operator console ([`../ros/src/evader_operator/README.md`](../ros/src/evader_operator/README.md)). The page controls the car. Car sticks go through the quad-mounted RC radio abstraction, remapped in sim to SITL UDP `5511` so the car's receiver path still sees normal RC. Losing the car controller is a simulator error: the bridge pauses Gazebo via `gz_controls`. The console does not open a MAVLink client. Channel maps ship in the package.

## The mount boundary

The companion container mounts only its log folder, `evader-py`, and host config, launch and node files over the image install ([`../documentation/compose.md`](../documentation/compose.md)). It does not mount `sim/` and never sees truth records. It sees camera images, MAVLink and `evader-py`. The test runner and the `estimate-recorder` do mount `sim/`; they are not the system under test.

## Layout

| Path | Role |
| :--- | :--- |
| `evadersim-py/` | Sim harness package (`evadersim_py`): orchestrator, runner, extract, simulated operator, Gazebo helpers. See [`evadersim-py/README.md`](evadersim-py/README.md). |
| `scripts/` | Host helpers (`run_set.sh` compatibility) and compose health/spawn stubs |
| `assets/` | Static sim content: `params/`, `worlds/`, `models/`; see [`assets/README.md`](assets/README.md) |
| `docker/` | `Dockerfile` for the Gazebo, bridge and harness images ([`../documentation/compose.md`](../documentation/compose.md)) |

## Service + scripts

- In-container test service runs `python3 -m evadersim_py.scenario_runner`
- `/sim/scripts/run_all_cases.sh`

From the host: `evadersim validate all`.
