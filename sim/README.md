# Simulation

All dependencies run in Docker. Compose starts Gazebo, SITL, and the companion.
Run commands from this `sim/` directory.

## Quick commands

| Command | Runs |
| :--- | :--- |
| `./evadersim sim` | Start the browser session in the background; open http://localhost:8090/ |
| `./evadersim log` | Follow compose logs for the running session |
| `./evadersim test smoke` | One smoke run on a fresh stack |
| `./evadersim test track` | One track run on a fresh stack |
| `./evadersim test all` | `smoke` then `track`, each on a fresh stack |
| `./evadersim attach [name]` | Shell in the running companion (`name` if more than one) |
| `./evadersim stop` | Stop session/test containers; one-shot post-run analysis stub |

## Runner contract

- Procedures are hard-coded: `smoke` and `track`.
- Canonical entrypoint: `python3 -m evadersim_py.runner`.
- Track sets `battery_low_fraction` to `1.0` by default.
- Track arms both vehicles at startup and drives independently of the goal server.
- No scoring in the runner. `run.json` is the pass/fail record.

## Start flags

| Flag | Default |
| :--- | :--- |
| `--car-north`, `--car-east`, `--car-heading` | 3 m north, 0 east, heading 0 |
| `--world FILE` | `assets/worlds/air_ground.sdf` |
| `--rc FILE` | none; track only |
| `--battery-low-fraction F` | `1.0` in tests |

`--world` and `--rc` files must be under `sim/`. World file stem must match SDF
`<world name>`.

## What each run does

| Run | Behavior | Output |
| :--- | :--- | :--- |
| `smoke` | Clock, mavros links, GUIDED + arm/disarm | `results/smoke/<case>/run.json` |
| `track` | Arm both, `FollowCar` 150 s, drive 4 m leg or RC, wait disarm | `results/track/<case>/run.json` |

Exit `0` when `step: done`. Timeouts return `3`.

## Layout

| Path | Role |
| :--- | :--- |
| `evadersim-py/` | Sim helpers package (`evadersim_py` import): runner, wait, truth, estimates, control, simcam, gz_controls |
| `scripts/` | Thin wrappers used by the compose test service |
| `analysis/` | Post-run launch (`run.sh`) + optional watcher; see `analysis/README.md` |
| `assets/` | Static sim content: `params/`, `worlds/`, `models/` |

The operator console lives in [`../ros/src/evader_operator`](../ros/src/evader_operator/README.md) and runs on the companion.

## Service + scripts

- `/sim/scripts/run_set.sh smoke|track` (host: one fresh stack; used by `./evadersim test`)
- `/sim/scripts/run_case.sh smoke|track` (in-container procedure)
- `/sim/scripts/run_all_cases.sh`

From the host: `./evadersim test all`.
