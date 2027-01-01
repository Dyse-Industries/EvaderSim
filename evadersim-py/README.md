# evadersim-py

Import name: `evadersim_py`. **Sim package**: Docker Compose orchestration, the scenario runner, and the Gazebo/SITL stack. It is installed in `evader:gazebo`, `evader:ros`, and `evader:dev`. Nothing here flies on the Pi.

The other Python package, [`evader-py`](../evader-py/README.md) (`evader_py`), holds the **algorithms and vehicle assets (`urdf`, `models`, `params`) the companion imports**, plus the `Scenario` type, sweep axes, and goal tuples (missions) the orchestrator uses. Images, services, profiles, ports, and raw compose commands: [`../documentation/compose.md`](../documentation/compose.md).

Run `evadersim` commands from any directory. Runs go to `sim/runs/` and their replay files to `sim/replays/`.

## Quick commands

| Command | Runs |
| :--- | :--- |
| `evadersim sim` | Start the browser session in the background; open http://localhost:8090/ |
| `evadersim log` | Follow compose logs for the running session |
| `evadersim validate smoke` | One smoke run on a fresh stack |
| `evadersim validate track` | One track run on a fresh stack |
| `evadersim validate all` | `smoke`, `launch`, `latch`, `track`, then `evade`, each on a fresh stack |
| `evadersim validate --no-cache …` | Rebuild the images without the build cache before each procedure |
| `evadersim attach [name]` | Shell in the running companion (`name` if more than one) |
| `evadersim play [RUN]` | Replay a run in a one-off companion container (ROS domain 12). `RUN` is the start of a run id or a path; the default is the newest finished run. |
| `evadersim sweep` | Closed-path track grid. Each run is a new `sim/runs/<id>/`. The scan writes `sim/replays/runs/<id>.h5` for each closed bag (`--overnight` runs every rover model and world) |
| `evadersim extract` | Scan `sim/runs` again and write a replay file for each closed bag that does not have one yet |
| `evadersim stop` | Stop the sim containers |
| `evadersim down` | Stop the sim, analysis, and replay containers |
| `evadersim build && evadersim sim && evadersim log` | Chain commands with `&&`; the shell stops at the first failure |
| `evadersim analysis {start,stop,log,export}` | Start/stop Jupyter and the live LaTeX build of `analysis/reports`, or export notebooks via `nbconvert` (default HTML). `start` opens Jupyter in the browser unless `--no-browser` |

Tab completion for subcommands and run ids: `evadersim completion install zsh` or `evadersim completion install bash` (for Zsh, add `fpath=(~/.zfunc $fpath)` before `compinit` in `~/.zshrc`). Override the results directory with `EVADERSIM_RESULTS_DIR` if needed.

```mermaid
flowchart LR
    sim["evadersim sim\n(interactive)"] --> stack["sim + companion"]
    val["evadersim validate\n(smoke | launch | latch | track | evade | all)"] --> orch["orchestrator\nscenario_orchestrator"]
    sweep["evadersim sweep\n(evader_py.scenario sweep)"] --> orch
    orch -- "scenario.json" --> runner["runner\nscenario_runner"]
    runner -- "goals" --> stack
    orch -- "bag" --> extract["extract → HDF5"]
```

## Layout

| Path | Role |
| :--- | :--- |
| `docker/compose.yaml` | Compose services (`sim`, `companion`, `operator`, `test`, `jupyter`, `latex`) |
| `docker/Dockerfile` | `Dockerfile` for `evader:sitl` and `evader:gazebo` ([`../documentation/compose.md`](../documentation/compose.md)) |
| `src/evadersim_py/cli.py` | `evadersim` command |
| `src/evadersim_py/scenario_orchestrator.py` | Host: build the sweep, prepare run directories, start and stop compose, hand one scenario to the runner, extract |
| `src/evadersim_py/scenario_runner.py` | Container: one `scenario.json` in, goals out in timestamp order, `run.json` out |
| `src/evadersim_py/mission_client.py` | Runner's goal client and vehicle-state monitor |
| `src/evadersim_py/mock_operator.py` | `path_length_m`, the waypoint path length. The runner does not send rover RC |
| `src/evadersim_py/extract.py` | Bag to HDF5 replay store (`evader_py.replay`) |
| `src/evadersim_py/status.py` | Run status report |
| `src/evadersim_py/gz/stack.py` | Gazebo, both SITL binaries, truth, controls, spectator camera, serial 0 |
| `src/evadersim_py/gz/startup.py` | Wait for Gazebo and spawn models |
| `src/evadersim_py/gz/truth_logger.py` | Gazebo poses to `truth.jsonl` |
| `src/evadersim_py/gz/world_controls.py` | Pause, play, step, lighting |
| `src/evadersim_py/gz/spectator_camera.py` | Spectator camera framed on quad and rover |
| `src/evadersim_py/assets/` | Gazebo worlds, terrain/adversary models, evaluation criteria, and SITL `.parm` files |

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
        UE["evader_estimator"]
        GS["uav_goal_server"]
        UGS["ugv_goal_server"]
        UI["evader_operator operator console"]
    end
    GZ --> BR --> BD --> UE
    GZ <--> MR
    MR <--> MU
    MR <--> MG
    MG -- "RC channels" --> UE
    UE -- "/ugv/odom, /ugv/track_status" --> GS
    RUNS["scenario: scenario_runner"] -- "HoverAt, FollowRover, land" --> GS
    RUNS -- "DriveTrajectory" --> UGS
    UI -- "HoverAt, FollowRover, land" --> GS
    UGS -- "mode, arm, manual sticks" --> MG
    UI -- "/operator/uav_control_latch" --> GS
    UI -- "/operator/ugv_control_latch" --> UGS
    UI -- "muxed rover RC / UDP 5511" --> GZ
    GS -- "GUIDED, arm, takeoff, land, setpoints" --> MU
    GS -- "lifecycle" --> BD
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
| Runner | Read one `scenario.json`, wait until companion health is ok, send each goal at its timestamp, write `run.json` | Arm, take off, land, change mode, or drive the rover RC port |
| Goal servers | Each vehicle's start-up and tear-down for each action ([`../ros/src/evader_guidance/README.md`](../ros/src/evader_guidance/README.md)) | Know about scenarios, sweeps, or truth |
| Operator console | The same actions as the runner, from the browser | Hold its own vehicle policy |
| Extract | Bag to HDF5 replay files | Run the sim |

## Runner contract

- One scenario per run. Missions are hard-coded goal tuples in `evader_py.goals` (`smoke`, `guidance`, `launch_land`, `latch`).
- Entrypoint: `python3 -m evadersim_py.scenario_runner`. Reads `/sim/runs/<EVADER_RUN_ID>/scenario.json` and writes `run.json` in that directory.
- The runner sends goals (`HoverAt`, `FollowRover`, `land`, `DriveTrajectory`) at their timestamps and drives the simulated operator. Arming, mode, takeoff and landing stay on the goal servers.
- No scoring in the runner. `run.json` is the pass/fail record.
- Launch, latch, and track record `rtf` from `truth.jsonl` sim span over the procedure wall clock.
  Set `MIN_EXPECTED_RTF` (e.g. `0.8`) to fail the run when RTF is below that floor.
- Gazebo and both SITL binaries start in `python -m evadersim_py.gz.stack`. That process holds serial 0. The runner only sends goals. Both ArduPilot plugins use `lock_step` 0.
- World controls and the spectator camera use a long-lived `gz.transport13.Node.request(...)` instead of spawning `gz service` each call. A short-lived CLI client joins discovery and often exits before the reply; Gazebo then logs `NodeShared::RecvSrvRequest() error sending response: Host unreachable` and RTF drops. Pattern: [Gazebo Transport Python — Service Requester](https://gazebosim.org/api/transport/13/python.html#service-requester) ([`requester.py`](https://github.com/gazebosim/gz-transport/blob/gz-transport13/python/examples/requester.py)).

## Start flags

| Flag | Default |
| :--- | :--- |
| `--rover-north`, `--rover-east`, `--rover-heading` | 3 m north, 0 east, heading 0 |
| `--rover-model NAME` / `--heavy` | `rover` (`--heavy` sets `rover_heavy`) |
| `--terrain NAME` | `flat` |
| `--lighting {cave,normal,ultra-bright}` | world SDF default (applied by world controls in every sim) |
| `--adversaries N` | Number of pure-pursuit lead adversaries to spawn |

`--terrain` selects the ground on both sides: Gazebo loads `assets/worlds/<name>.sdf`, and the companion gets the same name for `evader-py/src/evader_py/assets/params/terrains/<name>.json`. A name is accepted only when both files exist (`flat`, `offroad`).

## What each run does

| Run | Behavior | Output |
| :--- | :--- | :--- |
| `smoke` | Clock, both MAVROS links, GUIDED, and arm | `sim/runs/<id>/run.json` |
| `launch` | Send one `HoverAt`. The quad server launches and the goal ends in a hold | `sim/runs/<id>/run.json` |
| `latch` | Hold each vehicle's operator latch and check that it blocks only that vehicle | `sim/runs/<id>/run.json` |
| `track` | Send `FollowRover` and `DriveTrajectory`, drive the path, then cancel the follow | `sim/runs/<id>/run.json` |
| `evade` | Same `FollowRover` and fixed-rectangle `DriveTrajectory` as `track` with spawned adversaries; validates adversary spawning and capture/stuck evaluation | `sim/runs/<id>/run.json` |

The test container always exits `0`. The host reads `run.json` and prints the verdict. Stops and the cases each procedure is there to catch are below.

## Validation edge cases

`evadersim validate` runs one of `smoke`, `launch`, `latch`, `track`, or `evade`. `all` runs `smoke`, `launch`, `latch`, `track`, and `evade` in that order, each on a fresh stack, and stops at the first failure. Bags stay in the run directory. Validate does not scan. A sweep scans `sim/runs` once after the grid.

Goals run in timestamp order. Equal timestamps keep the order in `scenario.json`, which is why latch and track are unambiguous at timestamp 0. A missing or negative timestamp is 0. A `link` goal waits up to 30 s for the quad FCU link and both goal servers' actions, and stops at `link` otherwise.

The runner writes `status_code` 0 when `stage` is `done` and the run has neither `rtf_fail` nor `lock_fail`. Every other finished run is 3. `stage` is the procedure stage last entered (`done` when the goals finished). Compose sees that container exit as success. The host then reads `run.json`: a present integer `status_code` is the result, a missing or non-integer one is 3, and a file with no `status_code` is 3 when `rtf_fail` or `lock_fail` is set or `stage` is not `done`. A missing, unreadable, or non-object file is 3. A non-zero compose exit replaces a 0 from `run.json`. The verdict line is `PASS`, `FAIL`, or `ERROR`. `FAIL` is a check that ran and did not pass (`stopped_at`). `ERROR` is an exception in `error`, a missing `run.json`, or compose exiting after the checks passed. The line also names the procedure, `stage` when it differs from `stopped_at`, `status_code`, and `compose_exit` when compose itself failed. The host exit stays `3` for both `FAIL` and `ERROR`.

Waits use the sim clock. A clock that does not advance for 30 s of wall time ends the wait. The opening check and a wait for a goal timestamp record `clock`. A stall during a later wait records that wait's own stop.

Launch, latch, and track also stop at `boot` when the Gazebo world, rover plugin port 9012, or either MAVLink TCP port does not come up, and at `health` when `/companion/health` is not ok within 180 s. An unrecognized goal name stops at `unknown_goal:<name>`. An exception is stored in `error` and the run fails. These three procedures record `rtf`, `sim_span_s`, and `wall_span_s` from `truth.jsonl` over the procedure wall clock. A short or non-positive span stores `rtf_error` and leaves the result unchanged. `MIN_EXPECTED_RTF` sets `rtf_fail` when `rtf` is below that floor, including when `stage` is `done`.

A procedure that omits lighting clears `EVADER_WORLD_LIGHTING`, so the next procedure in the same process does not inherit it. Each prepare writes a new directory `sim/runs/<id>/`. The bag directory and `truth_<id>.jsonl` use that id. Follow height, coast height, and trail are `follow.*` on `/uav/goal_server` in `ros/src/evader_companion/config/companion.yaml`. The quad model is `quad`.

### smoke

One `link` goal. Neither vehicle arms or receives a goal. Stops at `clock`, at `health` when `/companion/health` is not ok, and at `link` when the quad FCU link or either goal server's actions are not up within 30 s.

### launch

One `HoverAt` at 2 m. Stops at `uav_not_ready` when the quad is not connected or has no pose within 60 s, at `hover_at_rejected` when the server refuses the goal, and at `hover_at` when the goal is still open after 120 s. The timeout cancels the goal.

### latch

The rover latch and the quad latch each block only that vehicle. The other vehicle's goal is admitted. A latch publish has to name `uav` or `ugv`, and 0.5 s of sim time has to pass within 2 s, or the run stops at `set_latch`.

| Step | Check | Failure stop |
| :--- | :--- | :--- |
| Hold the rover latch | Publish settles | `set_latch` |
| `DriveTrajectory` with `expect: reject` | The rover server refuses | `drive_rejected` when it accepts |
| `HoverAt` at 15 m with `expect: accept` | The quad server accepts, and the hover finishes. The detector stays on in the hold, so the rover estimator publishes `/ugv/odom` before the final drive | `hover_at_rejected`, `uav_not_ready`, or `hover_at` |
| Release the rover latch | Publish settles | `set_latch` |
| Hold the quad latch | Publish settles, and the quad goal server's `/diagnostics` `goal_phase` is `idle` (the latch stops the finished hover's hold stream) | `set_latch` or `flight_phase` |
| `HoverAt` with `expect: reject` | The quad server refuses a new goal after the previous hover has finished | `hover_at_rejected` when it accepts |
| `DriveTrajectory` with `expect: accept` and `until: accept` | The rover server admits the goal. The runner returns at admission | `drive_start` when it refuses |
| Release the quad latch | Publish settles | `set_latch` |

The drive leg is one point, 10 m north of the spawn, at 1 m/s. `until: accept` is what keeps that leg from having to finish while the quad latch is the subject.

### track

`FollowRover` with the goal's `duration_s` (default 0, follow until canceled), then a small rectangle `DriveTrajectory` (4 m at 1.5 m/s). Both are timestamp 0, so the follow is sent first and stays active while the rover drives. A later drive is still sent when the follow has already finished. The rover server admits it when the latch is clear and the trajectory is valid, then arms the rover and enables the drive. That goal passes only when its own result is succeeded.

Stops at `follow_start` when `FollowRover` is refused, at `arm_wait` when `FollowRover` feedback does not report `TAKEOFF` or `FOLLOW` within 120 s, and at `follow_ended` when the follow finishes during the 60 s lock-acquire wait. `follow_ended` ends the goal loop: the drive is not sent.

The drive has to be accepted (`drive_start` when it is refused). The wait is at least 240 s, and at least the path length divided by speed plus 210 s when the goal carries a trajectory. The rover server fails its own arm at 30 s (`arm_timeout_s`). The wait ends when the drive result arrives. A missing result or a result other than succeeded stops at `drive`.

The runner then cancels the follow. The cancel has to finish within 180 s (`release` otherwise). The lock record is written as `lock_acquired`, `lock_losses`, and `locked_frac`, from `track_state` in the `FollowRover` feedback. `LOCKED` acquires the lock. `COASTING` leaves the loss count unchanged. `LOST` after `LOCKED` or `COASTING` increments it. `LOST` before the first `LOCKED` leaves it unchanged. `lock_fail` is set when the lock was never acquired or a loss was counted, and the host status is 3. On a track run whose last stage is the drive, that failure is recorded as `stopped_at=drive`. The verdict line carries that name. `lock_fail` itself is only in `run.json`. An earlier `stopped_at`, such as `follow_ended`, stays.

While following, the quad has to stay within `FoV * altitude / 2` of the rover horizontally (`quad_distance`), with the bore camera's horizontal FoV in radians: about 10.5 m at 20 m.

## Operator services

The browser session is the companion operator console ([`../ros/src/evader_operator/README.md`](../ros/src/evader_operator/README.md)). The page controls the rover. Rover sticks go through the quad-mounted RC radio abstraction, remapped in sim to SITL UDP `5511` so the rover's receiver path still sees normal RC. Losing the rover controller is a simulator error: the bridge pauses Gazebo via `gz_controls`. The console does not open a MAVLink client. Channel maps ship in the package.

## The mount boundary

The companion mounts `ros/src` at `/ws/ros/src` and the host `sim/` directory at `/sim`. The workspace install follows `/ws/ros/src`, so a node edit is what the next start of that process runs. It does not import truth state. It sees camera images, MAVLink, and `evader-py` from the `/ws` mount. The test container mounts the results directory and the `/ws` packages, and speaks ROS. Serial 0 stays in the Gazebo container.
