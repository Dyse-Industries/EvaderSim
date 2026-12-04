# evader_sim_py

Streamlined sim test package. Two procedures: `smoke` and `track`.

```bash
python3 -m evader_sim_py.runner
```

Or via the service helper:

```bash
/sim/scripts/run_case.sh smoke|track
```

| Module | Role |
| :--- | :--- |
| `runner.py` | Procedure orchestration and `main` |
| `runtime.py` | World boot, car spawn, serial-0 hold |
| `control.py` | Car RC sticks, built-in leg, RC replay |
| `ros.py` | FollowCar, arming, battery, smoke link check |
| `wait.py` | Block until Gazebo or a TCP port is up |
| `world.py` | Spawn the car |
| `truth_logger.py` | Gazebo poses to `truth.jsonl` |
| `ros_estimates.py` | `/ugv/odom` to `estimates.jsonl` |
| `mav.py`, `record.py`, `frames.py`, `awake.py` | Shared helpers |

Static Gazebo and ArduPilot assets live in `../assets/` (`params`, `worlds`, `models`).
