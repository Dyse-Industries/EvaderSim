# Simulation

All dependencies run in Docker. Images, services, profiles, ports and raw compose commands: [`../documentation/compose.md`](../documentation/compose.md).
Run commands from this `sim/` directory.

## Quick commands

| Command | Runs |
| :--- | :--- |
| `evadersim sim` | Start the browser session in the background; open http://localhost:8090/ |
| `evadersim log` | Follow compose logs for the running session |
| `evadersim validate smoke` | One smoke run on a fresh stack |
| `evadersim validate track` | One track run on a fresh stack |
| `evadersim validate all` | `smoke`, then `launch`, then `latch`, then `track`, each on a fresh stack |
| `EVADER_SKIP_BUILD=1` | Skip the image rebuild before a procedure |
| `evadersim attach [name]` | Shell in the running companion (`name` if more than one) |
| `evadersim play BAG` | Replay that MCAP in a one-off companion container (ROS domain 12). `--replace slot:package/executable` swaps a node. |
| `evadersim sweep` | Closed-path track grid. Each run is a new `results/runs/<id>/`. The scan writes `results/replay/runs/<id>.h5` for each closed bag, then `evader score` runs once (`--no-score` skips the score; `--overnight` runs every rover model and world) |
| `evadersim extract` | Scan `results/runs` again and write a replay file for each closed bag that does not have one yet |
| `evadersim stop` / `down` | Stop containers; then `evader analyze` on the last run |
| `evadersim build && evadersim sim && evadersim rqt` | Chain commands with `&&`; the shell stops at the first failure |
| `evadersim notebook {start,stop,export}` | Start/stop Jupyter notebooks or export them via `nbconvert` (default HTML) |

```mermaid
flowchart LR
    sim["evadersim sim\n(interactive)"] --> stack["sim + companion"]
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
    subgraph SITL["sim container (evader:gazebo)"]
        GZ["gz.stack: Gazebo, both SITL binaries, truth, controls, serial 0"]
    end
    subgraph COMP["companion container (evader:ros)"]
        BR["ros_gz_bridge: /clock and cameras"]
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
    GZ --> BR --> BD --> UE
    GZ <--> MR
    MR <--> MU
    MR <--> MG
    MG -- "RC channels" --> UE
    UE -- "/ugv/odom, /ugv/track_status" --> GS
    UE -- "/ugv/odom, /ugv/track_status" --> SP
    RUNS["test: scenario_runner"] -- "HoverAt, FollowCar, land" --> GS
    RUNS -- "DriveTrajectory" --> UGS
    UI -- "HoverAt, FollowCar, land" --> GS
    UGS -- "/ugv/drive_ff" --> UI
    UI -- "/operator/uav_control_latch" --> GS
    UI -- "/operator/ugv_control_latch" --> UGS
    UI -- "muxed car RC / UDP 5511" --> GZ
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
| `evader_py.scenario`, `evader_py.goals` | The `Scenario` type, the sweep axes, and the goal tuples. A mission is a named goal tuple (`smoke`, `guidance`, `launch_land`, `latch`). | Import ROS, Gazebo, or compose |
| Orchestrator | Build the sweep, prepare each run directory, start and stop compose, hand one scenario to the runner, extract the bag | Talk to a vehicle |
| Runner | Read one `scenario.json`, wait until companion health is ok, send each goal at its timestamp, write `run.json` | Arm, take off, land, change mode, or drive the car RC port |
| Goal servers | Each vehicle's start-up and tear-down for each action ([`../ros/src/evader_guidance/README.md`](../ros/src/evader_guidance/README.md)) | Know about scenarios, sweeps, or truth |
| Operator console | The same actions as the runner, from the browser | Hold its own vehicle policy |
| Extract | Bag to HDF5 replay files | Run the sim |

## Runner contract

- One scenario per run. Missions are hard-coded goal tuples in `evader_py.goals` (`smoke`, `guidance`, `launch_land`, `latch`).
- Entrypoint: `python3 -m evadersim_py.scenario_runner`. Reads `results/runs/<EVADER_ORCHESTRATOR_RUN_ID>/scenario.json` and writes `run.json` in that directory.
- The runner sends goals (`HoverAt`, `FollowCar`, `land`, `DriveTrajectory`) at their timestamps and drives the simulated operator. Arming, mode, takeoff and landing stay on the goal servers.
- No scoring in the runner. `run.json` is the pass/fail record.
- Launch, latch, and track record `rtf` from `truth.jsonl` sim span over the procedure wall clock.
  Set `MIN_EXPECTED_RTF` (e.g. `0.8`) to fail the run when RTF is below that floor.
- Gazebo and both SITL binaries start in `python -m evadersim_py.gz.stack`. That process holds serial 0. The runner only sends goals. Both ArduPilot plugins use `lock_step` 0.
- World controls and the spectator camera use a long-lived `gz.transport13.Node.request(...)` instead of spawning `gz service` each call. A short-lived CLI client joins discovery and often exits before the reply; Gazebo then logs `NodeShared::RecvSrvRequest() error sending response: Host unreachable` and RTF drops. Pattern: [Gazebo Transport Python — Service Requester](https://gazebosim.org/api/transport/13/python.html#service-requester) ([`requester.py`](https://github.com/gazebosim/gz-transport/blob/gz-transport13/python/examples/requester.py)).

## Start flags

| Flag | Default |
| :--- | :--- |
| `--rover-north`, `--rover-east`, `--rover-heading` | 3 m north, 0 east, heading 0 |
| `--rover-model NAME` / `--heavy` | `evadersim_rover` (`--heavy` sets `evadersim_rover_heavy`) |
| `--world FILE` / `--off-road` | Installed `air_ground` (`--off-road` sets `offroad_drive`) |
| `--rc FILE` | none; track only |
| `--battery-low-fraction F` | `1.0` in tests |
| `--alt METERS` or `--alt TRACK COAST` | One value sets track and coast. Two values set track, then coast. Omitted: config `follow.height_m` (20 m). A sweep with no `--alt` records 20 m for both. `--alts` repeats the one-value form and is ignored when `--alt` is set |
| `--lighting {cave,normal,ultra-bright}` | world SDF default (applied by world controls in every sim) |

`--world` is an installed world, or a file under `sim/` whose stem matches `<world name>`. The container runs the copy in the image.

## What each run does

| Run | Behavior | Output |
| :--- | :--- | :--- |
| `smoke` | Clock, both MAVROS links, GUIDED, and arm | `results/runs/<id>/run.json` |
| `launch` | Send one `HoverAt`. The quad server launches and the goal ends in a hold | `results/runs/<id>/run.json` |
| `latch` | Hold each vehicle's operator latch and check that it blocks only that vehicle | `results/runs/<id>/run.json` |
| `track` | Send `FollowCar` and `DriveTrajectory`, drive the path, then cancel the follow | `results/runs/<id>/run.json` |

The test container always exits `0`. The host reads `run.json` and prints the verdict. Stops and the cases each procedure is there to catch are below.

## Validation edge cases

`evadersim validate` runs one of `smoke`, `launch`, `latch`, or `track`. `all` runs them in that order, each on a fresh stack, and stops at the first failure. Bags stay in the run directory. Validate does not scan. `evadersim stop` analyzes `results/.last_run`, which is the run just prepared. A sweep scans `results/runs` once after the grid.

Goals run in timestamp order. Equal timestamps keep the order in `scenario.json`, which is why latch and track are unambiguous at timestamp 0. A missing or negative timestamp is 0. A `link` goal in that loop is a no-op. Smoke does not enter the loop.

The runner writes `status_code` 0 when `stage` is `done` and the run has neither `rtf_fail` nor `lock_fail`. Every other finished run is 3. `stage` is the procedure stage last entered (`done` when the goals finished). Compose sees that container exit as success. The host then reads `run.json`: a present integer `status_code` is the result, a missing or non-integer one is 3, and a file with no `status_code` is 3 when `rtf_fail` or `lock_fail` is set or `stage` is not `done`. A missing, unreadable, or non-object file is 3. A non-zero compose exit replaces a 0 from `run.json`. The verdict line is `PASS`, `FAIL`, or `ERROR`. `FAIL` is a check that ran and did not pass (`stopped_at`). `ERROR` is an exception in `error`, a missing `run.json`, or compose exiting after the checks passed. The line also names the procedure, `stage` when it differs from `stopped_at`, `status_code`, and `compose_exit` when compose itself failed. The host exit stays `3` for both `FAIL` and `ERROR`.

Waits use the sim clock. A clock that does not advance for 30 s of wall time ends the wait. The opening check and a wait for a goal timestamp record `clock`. A stall during a later wait records that wait's own stop.

Launch, latch, and track also stop at `boot` when the Gazebo world, rover plugin port 9012, or either MAVLink TCP port does not come up, and at `health` when `/companion/health` is not ok within 180 s. An unrecognized goal name stops at `unknown_goal:<name>`. An exception is stored in `error` and the run fails. These three procedures record `rtf`, `sim_span_s`, and `wall_span_s` from `truth.jsonl` over the procedure wall clock. A short or non-positive span stores `rtf_error` and leaves the result unchanged. `MIN_EXPECTED_RTF` sets `rtf_fail` when `rtf` is below that floor, including when `stage` is `done`.

A procedure that omits altitude, lighting, or a sweep path clears `EVADER_ORCHESTRATOR_QUAD_ALT_M`, `EVADER_ORCHESTRATOR_QUAD_ALT_COAST_M`, `EVADER_ORCHESTRATOR_WORLD_LIGHTING`, and the `EVADER_ORCHESTRATOR_SWEEP_*` variables, so the next procedure in the same process does not inherit them. Each prepare writes a new directory `results/runs/<id>/`. The bag directory and `truth_<id>.jsonl` use that id. The follow law uses the track altitude. The coast altitude is stored on the quad goal server and the setpoint controller.

### smoke

Separate check, 120 s budget. Stops at `clock`, at `health`, at `fcu_connect` when either MAVROS state is not connected, or at `arm` when GUIDED was commanded and the quad is not armed within 30 s. It then commands disarm and waits up to 15 s. That wait leaves the result unchanged. Failure rows omit `status_code`. The host still returns 3 because `stage` is not `done`.

### launch

One `HoverAt` at the track altitude from `--alt`, or at 2 m. Each `--alt` value has to be finite and positive. Stops at `uav_not_ready` when the quad is not connected or has no pose within 60 s, at `hover_at_rejected` when the server refuses the goal, and at `hover_at` when the goal is still open after 120 s. The timeout cancels the goal.

### latch

The car latch and the quad latch each block only that vehicle. The other vehicle's goal is admitted. A latch publish has to name `uav` or `ugv`, and 0.5 s of sim time has to pass within 2 s, or the run stops at `set_latch`.

| Step | Check | Failure stop |
| :--- | :--- | :--- |
| Hold the car latch | Publish settles | `set_latch` |
| `DriveTrajectory` with `expect: reject` | The car server refuses | `drive_rejected` when it accepts |
| `HoverAt` at 2 m with `expect: accept` | The quad server accepts, and the hover finishes | `hover_at_rejected`, `uav_not_ready`, or `hover_at` |
| Release the car latch | Publish settles | `set_latch` |
| Hold the quad latch | Publish settles | `set_latch` |
| `HoverAt` with `expect: reject` | The quad server refuses a new goal after the previous hover has finished | `hover_at_rejected` when it accepts |
| `DriveTrajectory` with `expect: accept` and `until: accept` | The car server admits the goal. The runner returns at admission | `drive_start` when it refuses |
| Release the quad latch | Publish settles | `set_latch` |

The drive leg is one point, 10 m north of the spawn, at 1 m/s. `until: accept` is what keeps that leg from having to finish while the quad latch is the subject.

### track

`FollowCar`, then a small rectangle `DriveTrajectory` (4 m at 1.5 m/s). Both are timestamp 0, so the follow is sent first and stays active while the car drives. A later drive is still sent when the follow has already finished. The car server admits it when the latch is clear and the trajectory is valid, then arms the car and enables the drive. That goal passes only when its own result is succeeded.

Stops at `follow_start` when `FollowCar` is refused, at `arm_wait` when the quad is not armed within 120 s, and at `follow_ended` when the follow finishes during the 60 s lock-acquire wait. The loop continues after `follow_ended` and still sends the drive. An earlier `stopped_at` stays if the drive then fails.

The drive has to be accepted (`drive_start` when it is refused). The wait is at least 240 s, and at least the path length divided by speed plus 210 s when the goal carries a trajectory. The car server fails its own arm at 30 s (`arm_timeout_s`). The wait ends when the drive result arrives. A missing result or a result other than succeeded stops at `drive`.

The runner then cancels the follow. The cancel has to finish within 180 s (`release` otherwise). The lock record is written as `lock_acquired`, `lock_losses`, and `locked_frac`. `LOCKED` acquires the lock. `COASTING` leaves the loss count unchanged. `LOST` after `LOCKED` or `COASTING` increments it. `LOST` before the first `LOCKED` leaves it unchanged. `lock_fail` is set when the lock was never acquired or a loss was counted, and the host status is 3. On a track run whose last stage is the drive, that failure is recorded as `stopped_at=drive`. The verdict line carries that name. `lock_fail` itself is only in `run.json`. An earlier `stopped_at`, such as `follow_ended`, stays.

## Operator services

The browser session is the companion operator console ([`../ros/src/evader_operator/README.md`](../ros/src/evader_operator/README.md)). The page controls the car. Car sticks go through the quad-mounted RC radio abstraction, remapped in sim to SITL UDP `5511` so the car's receiver path still sees normal RC. Losing the car controller is a simulator error: the bridge pauses Gazebo via `gz_controls`. The console does not open a MAVLink client. Channel maps ship in the package.

## The mount boundary

The companion mounts `ros/src` at `/ws/src` and the run directory under `sim/results`. The image install follows `/ws/src`, so a node edit is what the next start runs. It does not mount `sim/` and it does not import truth state. It sees camera images, MAVLink, and the `evader-py` installed in the image. The test container mounts the results directory and speaks ROS. Serial 0 stays in the Gazebo container.

## Layout

| Path | Role |
| :--- | :--- |
| `evadersim-py/` | Sim package (`evadersim_py`): orchestrator, runner, Gazebo stack. Worlds and params are package data under `src/evadersim_py/assets/`. See [`evadersim-py/README.md`](evadersim-py/README.md). |
| `docker/` | `Dockerfile` for `evader:gazebo` ([`../documentation/compose.md`](../documentation/compose.md)) |

## Service + scripts

- In-container test service runs `python3 -m evadersim_py.scenario_runner`
- `/sim/scripts/run_all_cases.sh`

From the host: `evadersim validate all`.
