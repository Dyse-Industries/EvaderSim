# Simulation

All dependencies run in Docker. Compose starts Gazebo, SITL, and the companion.
Run commands from this `sim/` directory.

## Quick commands

| Command | Runs |
| :--- | :--- |
| `./evader sim` | Browser session, then open http://localhost:8090/ |
| `./evader test smoke` | One smoke run on a fresh stack |
| `./evader test track` | One track run on a fresh stack |
| `./evader test all` | `smoke` then `track`, each on a fresh stack |
| `./evader attach` | Shell in the running companion |
| `./evader stop` | Stop session/test containers |

## Runner contract

- Procedures are hard-coded: `smoke` and `track`.
- Canonical entrypoint: `python3 -m evader_sim_py.runner`.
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
| `evader_sim_py/` | All sim test Python: runner, wait, truth, estimates, control |
| `scripts/` | Thin wrappers used by the compose test service |
| `assets/` | Static sim content: `params/`, `worlds/`, `models/` |
| `evader_web_ui/` | Browser operator UI (RC bridge, cameras, FPV); no ROS / evader-py / evader-sim-py imports |

## Service + scripts

- `/sim/scripts/run_set.sh smoke|track` (host: one fresh stack; used by `./evader test`)
- `/sim/scripts/run_case.sh smoke|track` (in-container procedure)
- `/sim/scripts/run_all_cases.sh`

From the host: `./evader test all`.
