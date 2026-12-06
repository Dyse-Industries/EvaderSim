# Simulation

All dependencies run in Docker. Compose starts Gazebo, SITL, and the companion.
Run commands from this `sim/` directory.

## Quick commands

| Command | Runs |
| :--- | :--- |
| `./evadersim sim` | Start the browser session in the background; open http://localhost:8090/ |
| `./evadersim log` | Follow compose logs for the running session |
| `./evadersim test smoke` | One smoke run on a fresh stack (`record:=false`) |
| `./evadersim test track` | One track run on a fresh stack |
| `./evadersim test all` | `smoke` then `track`, each on a fresh stack |
| `EVADER_SKIP_BUILD=1` | Skip companion/harness image rebuild |
| `EVADER_FORCE_BUILD=1` | Rebuild even when images already exist |
| `./evadersim attach [name]` | Shell in the running companion (`name` if more than one) |
| `./evadersim stop` / `down` | Stop containers; one-shot post-run analysis |
| `./evadersim prune [--yes]` | List or delete companion bags that fail the analyze topic gate |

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
| `--world FILE` | `assets/worlds/offroad_drive.sdf` (`air_ground` for `./evadersim test`) |
| `--rc FILE` | none; track only |
| `--battery-low-fraction F` | `1.0` in tests |

`--world` and `--rc` files must be under `sim/`. World file stem must match SDF
`<world name>`.

## What each run does

| Run | Behavior | Output |
| :--- | :--- | :--- |
| `smoke` | Clock, mavros links, GUIDED + arm/disarm | `results/smoke/<case>/run.json` |
| `track` | Arm both, start `FollowCar` 150 s via mission client, drive 4 m leg or RC, wait disarm | `results/track/<case>/run.json` |

Exit `0` when `step: done`. Timeouts and `MIN_EXPECTED_RTF` failures return `3`.
`run.json` includes `rtf`, `sim_span_s`, and `wall_span_s` after track.

## Layout

| Path | Role |
| :--- | :--- |
| `evadersim-py/` | Sim helpers package (`evadersim_py` import): smoke/track runner, Gazebo ready/spawn, truth, estimates, car driver, follow camera, gz_controls |
| `scripts/` | Thin wrappers used by the compose test service |
| `analysis/` | Post-run launch (`run.sh`) + optional watcher; see `analysis/README.md` |
| `assets/` | Static sim content: `params/`, `worlds/`, `models/` |

The operator console lives in [`../ros/src/evader_operator`](../ros/src/evader_operator/README.md) and runs on the companion.

## Service + scripts

- `/sim/scripts/run_set.sh smoke|track` (host: one fresh stack; used by `./evadersim test`)
- `/sim/scripts/run_case.sh smoke|track` (in-container procedure)
- `/sim/scripts/run_all_cases.sh`

From the host: `./evadersim test all`.
