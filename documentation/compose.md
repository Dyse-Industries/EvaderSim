# Docker Compose

`evadersim` is the runner. It calls compose in `evadersim-py/docker/` with project name `sim`. The commands below are what that call does.

## The stack

```mermaid
flowchart LR
  sim["sim\nevader:gazebo"]
  companion["companion\nevader:ros"]
  test["test\nevader:ros, profile test"]
  jupyter["jupyter\nevader:py, profile analysis"]
  latex["latex\nevader:py, profile analysis"]
  sim --> companion
  sim --> test
  companion --> test
```

`sim` is one process: Gazebo, both SITL binaries, the truth logger, world controls, the spectator camera, and the serial-0 hold. `companion` shares that container's network and runs `companion.launch.py config:=sim`, including `ros_gz_bridge` for `/clock`. `test` is the same ROS image and runs `python3 -m evadersim_py.scenario_runner`. `jupyter` and `latex` use `evader:py` and do not start the sim. `latex` runs `latexmk -pvc` on `analysis/reports` and writes `build/`.

## Images

| Image | Dockerfile | Stage | Services |
| :--- | :--- | :--- | :--- |
| `evader:gazebo` | `evadersim-py/docker/Dockerfile` | `gazebo` | `sim` |
| `evader:ros` | `ros/docker/Dockerfile` | `companion` | `companion`, `test` |
| `evader:py` | `evader-py/docker/Dockerfile` | `tex` | `jupyter`, `latex` |

`evader:ros` and `evader:py` install `evader-py` and `evadersim-py` editable from `/src`; `evader:gazebo` installs `evadersim-py` and copies the vehicle URDFs from `evader-py/src/evader_py/assets/models`. In `evader:ros` the ROS packages come from the colcon workspace in `/opt/evader`; `evader:py` installs their Python packages editable from `/ws/src`. Worlds, Gazebo terrain models, and SITL params ship in `evadersim-py` at `/src/evadersim-py/src/evadersim_py/assets`.

`ros/compose.yaml` is the field file. It uses the same `evader:ros` image. Build the sim's copy via `evadersim build companion` so `USERNAME`, `USER_UID`, and `USER_GID` match the host. The field file leaves those unset and runs as root. The sim companion runs as root so Gazebo transport can reach `sim`. The test container keeps the image user and writes `run.json` as you.

## What evadersim runs

`evadersim` sets `USERNAME`, `USER_UID`, and `USER_GID`, prepares `sim/runs/<id>/`, then calls compose. Project name `sim`. A second project name collides on port 8090. The containers are named `sim`, `companion`, and `test`, so the up and log lines use those names.

```bash
evadersim build sim companion   # evader:gazebo and evader:ros
evadersim sim                   # compose up -d  (sim and companion)
evadersim log                   # compose logs -f
evadersim validate smoke        # build sim, companion, test; up --profile test --exit-code-from test
evadersim analysis start        # compose --profile analysis up -d jupyter latex
evadersim stop                  # stop companion, then compose down
```

Jupyter is http://127.0.0.1:8888/. The operator page is http://127.0.0.1:8090/. Foxglove is 127.0.0.1:8765.

Ports that stay inside the `sim` network: 8091 (pause and play), 9002 and 9012 (ArduPilot JSON), 5760 and 5770 (SITL serial 0), 5501 and 5511 (SITL RC). Companion and test use ROS domain 11 and UDP DDS. `evadersim play` uses domain 12 and host port 8766.

## Mounts

Every service mounts the editable sources read-only: `evader-py` and `evadersim-py` at `/src` (`sim` only `evadersim-py`), and `ros/src` at `/ws/src` for `companion` and `jupyter`. An edit is what the next start of that process imports. `sim`, `companion`, and `test` mount `sim` at `/sim`; `jupyter` mounts it read-only at `/workspace/sim`, and `ros/src` also at `/workspace/ros/src` for the planner notebooks. `latex` mounts `analysis/reports` read-write and `analysis/references.bib` read-only. Compose stops the companion with SIGINT, which runs the launch shutdown (SIGTERM ends `ros2 launch` at once and leaves the bag open), and waits 90 s, longer than the launch's 60 s recorder window. `test` does not mount `ros/src`. It does not see truth state except the truth file the Gazebo process writes under the run directory.
