# evadersim-py

Import name: `evadersim_py`. **Sim harness only**: smoke/track procedures, Gazebo wait/spawn, truth and estimate recorders, simcam and pause/play. It lives under `sim/` and is on the harness image’s `PYTHONPATH` (`/sim/evadersim-py`). Nothing here flies on the Pi.

The other Python package, [`evader-py`](../../evader-py/README.md) (`evader_py`), holds the **algorithms the companion imports** (beacon solve, EKF, follow). Prefer that package for filter, detection, or guidance changes; use this one to boot SITL, drive a scripted car, or write `truth.jsonl` / `estimates.jsonl`.

```bash
python3 -m evadersim_py.runner
```

Or via the service helper:

```bash
/sim/scripts/run_case.sh smoke|track
```

| Path | What it is |
| :--- | :--- |
| [`evadersim_py/`](evadersim_py/) | Harness modules (runner, wait, truth, estimates, control, simcam, gz_controls) |
| [`tests/`](tests/) | Host-side unit checks for helpers that do not need Gazebo |

| Module | Role |
| :--- | :--- |
| `runner.py` | Procedure orchestration and `main` |
| `runtime.py` | World boot, car spawn, serial-0 hold |
| `car_model_spawner.py` | Browser-drive only: spawn the car model, hold serial-0 so SITL boots, relay car status text |
| `control.py` | Car RC sticks, built-in leg, RC replay |
| `ros.py` | FollowCar, arming, battery, smoke link check |
| `wait.py` | Block until Gazebo or a TCP port is up |
| `world.py` | Spawn the car |
| `truth_logger.py` | Gazebo poses to `truth.jsonl` |
| `ros_estimates.py` | `/ugv/odom` to `estimates.jsonl` |
| `mav.py`, `record.py`, `frames.py`, `awake.py` | Shared helpers |

Static Gazebo and ArduPilot assets live in `../assets/` (`params`, `worlds`, `models`). Compose and CLI: [`../README.md`](../README.md).
