# evadersim-py

Import name: `evadersim_py`. **Sim harness only**: smoke/track procedures, Gazebo wait/spawn, truth and estimate recorders, follow camera and pause/play. It lives under `sim/` and is on the harness image’s `PYTHONPATH` (`/sim/evadersim-py/src`). Nothing here flies on the Pi.

The other Python package, [`evader-py`](../../evader-py/README.md) (`evader_py`), holds the **algorithms the companion imports** (beacon solve, EKF, follow). Prefer that package for filter, detection, or guidance changes; use this one to boot SITL, drive a scripted car, or write `truth.jsonl` / `estimates.jsonl`.

```bash
python3 -m evadersim_py.smoke_track_runner
```

Or via the service helper:

```bash
# Prefer on the host:
evadersim validate smoke|track
# Inside the harness container the compose test service runs:
python3 -m evadersim_py.smoke_track_runner
```

| Path | What it is |
| :--- | :--- |
| [`evadersim_py/`](evadersim_py/) | Harness modules (smoke/track runner, Gazebo ready/spawn, truth, estimates, car driver, follow camera, gz_controls) |
| [`tests/`](tests/) | Host-side unit checks for helpers that do not need Gazebo |

| Module | Role |
| :--- | :--- |
| `smoke_track_runner.py` | Procedure orchestration and `main` |
| `sitl_world_boot.py` | World boot, rover spawn, serial-0 hold |
| `rover_model_spawner.py` | Browser-drive only: spawn the rover model, hold serial-0 so SITL boots, relay rover status text |
| `rover_driver.py` | Rover RC sticks, built-in leg, RC replay |
| `sitl_flight_helpers.py` | FollowCar, arming, battery, smoke link check |
| `gz_port_ready.py` | Block until Gazebo or a TCP/UDP port is up |
| `gz_rover_spawn.py` | Spawn the rover |
| `truth_logger.py` | Gazebo poses to `truth.jsonl` |
| `ros_estimates.py` | `/ugv/odom` to `estimates.jsonl` |
| `gz_follow_camera.py` | Gazebo spectator camera framed on quad+rover |
| `mavlink_connect.py`, `harness_jsonl.py`, `enu_to_ned.py` | Shared helpers |

Static Gazebo and ArduPilot assets live in `../assets/` (`params`, `worlds`, `models`). Compose and CLI: [`../README.md`](../README.md).
