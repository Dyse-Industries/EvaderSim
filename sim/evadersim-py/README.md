# evadersim-py

Import name: `evadersim_py`. **Sim harness only**: the orchestrator, the runner, bag extraction, the simulated operator and Gazebo helpers. It lives under `sim/` and is on the harness image's `PYTHONPATH` (`/sim/evadersim-py/src`). Nothing here flies on the Pi.

The other Python package, [`evader-py`](../../evader-py/README.md) (`evader_py`), holds the **algorithms the companion imports** and the `Scenario` type, sweep axes and goal tuples (missions) the orchestrator uses. Ownership across orchestrator, runner and goal servers is [`../../sim/README.md`](../../sim/README.md#stack).

```bash
# On the host:
evadersim validate smoke|launch|latch|track
evadersim sweep
# Inside the harness container the compose test service runs:
python3 -m evadersim_py.scenario_runner
```

| Module | Role |
| :--- | :--- |
| `cli.py` | `evadersim` command |
| `scenario_orchestrator.py` | Host: build the sweep, prepare run directories, start and stop compose, hand one scenario to the runner, extract |
| `scenario_runner.py` | Container: one `scenario.json` in, goals out in timestamp order, `run.json` out |
| `ros_flight.py` | Runner's goal client and vehicle-state monitor |
| `mock_operator.py` | `path_length_m` and `rover_state` from `truth.jsonl`. The runner does not send car RC |
| `extract.py` | Bag to HDF5 replay store (`evader_py.replay`) |
| `status.py` | Run status report |
| `gz/startup.py` | Wait for Gazebo and spawn models |
| `gz/truth_logger.py` | Gazebo poses to `truth.jsonl` |
| `gz/world_controls.py` | Pause, play, step, lighting |
| `gz/spectator_camera.py` | Spectator camera framed on quad and car |

Static Gazebo and ArduPilot assets live in `../assets/` (`params`, `worlds`, `models`). Compose and CLI: [`../README.md`](../README.md).
