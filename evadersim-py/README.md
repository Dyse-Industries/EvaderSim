# evadersim-py

Import name: `evadersim_py`. **Sim package**: the orchestrator, the runner, and the Gazebo stack. It is installed in `evader:gazebo`, `evader:ros`, and `evader:py`. Nothing here flies on the Pi.

The other Python package, [`evader-py`](../../evader-py/README.md) (`evader_py`), holds the **algorithms the companion imports** and the `Scenario` type, sweep axes and goal tuples (missions) the orchestrator uses. Ownership across orchestrator, runner and goal servers is [`../../sim/README.md`](../../sim/README.md#stack). What `smoke`, `launch`, `latch`, and `track` check, and the stops they record, is [Validation edge cases](../../sim/README.md#validation-edge-cases).

```bash
# On the host:
evadersim validate smoke|launch|latch|track
evadersim sweep
# Install tab completion for your shell:
evadersim completion install bash
# Or:
evadersim completion install zsh
# Inside the test container:
python3 -m evadersim_py.scenario_runner
```

For Zsh, add `fpath=(~/.zfunc $fpath)` before `compinit` in `~/.zshrc`. Bash completion requires `bash-completion` to be loaded. Set `EVADERSIM_SIM_DIR` to the repository's `sim/` directory if the CLI cannot locate it automatically.

| Module | Role |
| :--- | :--- |
| `cli.py` | `evadersim` command |
| `scenario_orchestrator.py` | Host: build the sweep, prepare run directories, start and stop compose, hand one scenario to the runner, extract |
| `scenario_runner.py` | Container: one `scenario.json` in, goals out in timestamp order, `run.json` out |
| `mission_client.py` | Runner's goal client and vehicle-state monitor |
| `mock_operator.py` | `path_length_m` and `rover_state` from `truth.jsonl`. The runner does not send rover RC |
| `extract.py` | Bag to HDF5 replay store (`evader_py.replay`) |
| `status.py` | Run status report |
| `gz/stack.py` | Gazebo, both SITL binaries, truth, controls, spectator camera, serial 0 |
| `gz/startup.py` | Wait for Gazebo and spawn models |
| `gz/truth_logger.py` | Gazebo poses to `truth.jsonl` |
| `gz/world_controls.py` | Pause, play, step, lighting |
| `gz/spectator_camera.py` | Spectator camera framed on quad and rover |

Worlds, models, and SITL params ship in `src/evadersim_py/assets/` (`params`, `worlds`, `models`). The images install the package editable from `/src/evadersim-py`, so that directory is `/src/evadersim-py/src/evadersim_py/assets`. Compose and CLI: [`../README.md`](../README.md).
