# Docker Compose

`evadersim` is the runner. It calls compose in `sim/` with project name `sim`. The commands below are what that call does.

## The stack

```mermaid
flowchart LR
  sim["sim\nevader:gazebo"]
  companion["companion\nevader:ros"]
  test["test\nevader:ros, profile test"]
  notebook["notebook\nevader:py"]
  sim --> companion
  sim --> test
  companion --> test
```

`sim` is one process: Gazebo, both SITL binaries, the truth logger, world controls, the spectator camera, and the serial-0 hold. `companion` shares that container's network and runs `companion.launch.py config:=sim`, including `ros_gz_bridge` for `/clock`. `test` is the same ROS image and runs `python -m evadersim_py.scenario_runner`. `notebook` uses `evader:py` and does not start the sim.

## Images

| Image | Dockerfile | Stage | Services |
| :--- | :--- | :--- | :--- |
| `evader:gazebo` | `sim/docker/Dockerfile` | `gazebo` | `sim` |
| `evader:ros` | `ros/docker/Dockerfile` | `companion` | `companion`, `test` |
| `evader:py` | `evader-py/docker/Dockerfile` | `notebook` | `notebook` |

Each image has `evader-py`, `evadersim-py`, and the ROS Python packages installed. There is no `PYTHONPATH`. Worlds, Gazebo models, and SITL params ship in `evadersim-py` at `/opt/evadersim/assets`. Rover and quad URDFs are copied into the Gazebo image.

`ros/compose.yaml` is the field and dev file. It uses the same `evader:ros` image. Build the sim's copy from `sim/` so `USERNAME`, `USER_UID`, and `USER_GID` match the host. The field file leaves those unset and runs as root. The sim companion runs as root so Gazebo transport can reach `sim`. The test container keeps the image user and writes `run.json` as you.

## What evadersim runs

`evadersim` sets `USERNAME`, `USER_UID`, and `USER_GID`, prepares `sim/results/runs/<id>/`, then calls compose. Project name `sim`. A second project name collides on port 8090. The containers are named `sim`, `companion`, and `test`, so the up and log lines use those names.

```bash
evadersim build sim companion   # evader:gazebo and evader:ros
evadersim sim                   # compose up -d  (sim and companion)
evadersim log                   # compose logs -f
evadersim validate smoke        # build sim, companion, test; up --profile test --exit-code-from test
evadersim notebook start        # compose --profile notebook up -d notebook
evadersim stop                  # stop companion, then compose down
```

Jupyter is http://127.0.0.1:8888/. The operator page is http://127.0.0.1:8090/. Foxglove is 127.0.0.1:8765.

Ports that stay inside the `sim` network: 8091 (pause and play), 9002 and 9012 (ArduPilot JSON), 5760 and 5770 (SITL serial 0), 5501 and 5511 (SITL RC). Companion and test use ROS domain 11 and UDP DDS. `evadersim play` uses domain 12 and host port 8766.

## Mounts

`sim` mounts `sim/results` at `/sim/results`. `companion` mounts that directory and `ros/src` at `/ws/src` (read-only). The workspace install follows `/ws/src`, so a node edit is what the next start of that process imports. `evader-py` is the copy in the image. `test` mounts only the results directory. It does not see truth state except the truth file the Gazebo process writes under the run directory.
