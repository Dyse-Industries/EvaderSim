# Docker Compose

How the compose stacks fit together, and the raw commands behind `evadersim`. Other docs link here.

## The stack at a glance

```mermaid
flowchart LR
  subgraph always["always on (no profile)"]
    gz --> quad-spawn --> copter
    gz --> rover-spawn --> rover
    gz --> clock-bridge
    gz --> truth
    copter --> companion
    rover --> companion
    clock-bridge --> companion
  end
  subgraph sim["--profile sim"]
    gz-controls
    simcam
    rover-model-spawner
  end
  subgraph test["--profile test"]
    estimate-recorder
    test-runner["test"]
  end
  subgraph oneshot["one-shot, never start the sim"]
    analysis["analysis (--profile analysis)"]
    notebook["notebook (--profile notebook)"]
  end
  companion --> estimate-recorder --> test-runner
  gz --> sim
```

Arrows are start order (`depends_on`).

## How it works

1. **Two compose files.** `sim/compose.yaml` is the whole sim; run it from `sim/`. `ros/compose.yaml` builds and runs the companion alone (`companion`, plus `dev` for colcon builds); run it from `ros/`. The editor container (`.devcontainer/`) is separate from both.

2. **One project, `sim`.** Plain `docker compose` in `sim/` always reaches the same stack, so leave out `-p`. Another project name starts a second full stack, which fails on port 8090.
   ```bash
   cd sim
   docker compose ps            # what is running
   docker compose ls            # every project; a second one is a stray copy
   ```

3. **The core is always on.** Gazebo, both spawners, both autopilots, the clock bridge, the companion and the truth logger have no profile. Any `up` that doesn't name a service starts them.
   ```bash
   docker compose up -d
   ```

4. **Profiles add services on top.** `sim` adds the browser-session helpers. `test` adds the estimate recorder and the test runner. The session and the test runs share containers, so run one at a time.
   ```bash
   docker compose --profile sim up -d
   docker compose --profile test up ...
   ```

5. **Naming a service starts only it and its dependencies.** `analysis` and `notebook` have none, so they never start the sim.
   ```bash
   docker compose --profile analysis run --rm --no-deps analysis --help    # evader CLI
   docker compose --profile notebook up notebook                           # Jupyter, token in its log
   ```

6. **One shared network.** Every sim service joins `gz`'s network, so they talk on localhost. Three ports reach the Mac, on 127.0.0.1: 8090 (operator console), 8765 (Foxglove) and 8888 (Jupyter). The rest stay inside: 8091 (pause and play), 9002 and 9012 (ArduPilot to Gazebo), 5760 and 5770 (SITL MAVLink), 5762 and 5772 (mavlink-router), 5501 and 5511 (SITL RC input).

7. **Runs write to `sim/results/$TEST/$CASE/`,** `sim/session` by default, with one `<service>.log` each.
   ```bash
   TEST=smoke CASE=try1 docker compose --profile test up ...   # sim/results/smoke/try1/
   ```

8. **The companion can't see the sim.** It is the system under test, so it mounts only its log folder, `evader-py`, and the host's config, launch and node files (read-only), never `sim/`. Node edits need a restart, not a rebuild. The other services mount `sim/` at `/sim`, except the notebook, which mounts the repo read-only.

9. **Six images from three Dockerfiles.** Each is built by the service named below.

   | Image | Dockerfile | Target | Built by |
   | :--- | :--- | :--- | :--- |
   | `evader:gazebo` | `sim/docker/Dockerfile` | `gazebo` | `gz` |
   | `evader:bridge` | `sim/docker/Dockerfile` | `bridge` | `clock-bridge` |
   | `evader:harness` | `sim/docker/Dockerfile` | `harness` | `test` |
   | `evader-companion:dev` | `ros/docker/Dockerfile` | `companion` | `companion` |
   | `evader:analysis` | `evader-py/docker/Dockerfile` | `analysis` | `analysis` |
   | `evader:notebook` | `evader-py/docker/Dockerfile` | `notebook` | `notebook` |

   `harness` builds on `evader-companion:dev`, so build the companion first. `build` only covers the profiles you name.
   ```bash
   docker compose build companion
   docker compose --profile sim --profile test --profile analysis --profile notebook build
   ```

10. **Build the companion from `sim/`.** Both compose files tag `evader-companion:dev`, and the last build wins. Built from `sim/` with `USERNAME`, `USER_UID` and `USER_GID` set (as `evadersim` does), it runs as you; from `ros/`, as root.

## What evadersim runs

`evadersim` sets `USERNAME`, `USER_UID`, `USER_GID` and `STAMP`, then calls compose (its `-p sim` is the same project):

```bash
evadersim build [svc]       # docker compose --profile sim --profile test --profile analysis --profile notebook build [svc]
evadersim sim               # docker compose --profile sim up -d
evadersim log               # docker compose logs -f
evadersim validate smoke    # docker compose --profile test build companion; ... build test
                            # TEST=smoke docker compose --profile test up --abort-on-container-exit --exit-code-from test --attach test
                            # docker compose --profile test down; then the analysis step
evadersim stop              # docker compose --profile sim --profile test --profile analysis down --remove-orphans; then the analysis step
# analysis step:            docker compose --profile analysis run --rm --no-deps analysis analyze --root /sim/results/analysis --run /sim/results/$TEST/$CASE ...
```

`evadersim sim` also creates the companion log folder and records the run for `stop` to analyze; raw `up` does neither. `attach` and `rqt` use plain `docker exec` and `docker run`.

## Raw commands

```bash
cd sim
export USERNAME=$(id -un) USER_UID=$(id -u) USER_GID=$(id -g)

docker compose --profile sim up -d             # browser session, http://localhost:8090/
docker compose logs -f companion               # follow one service
docker compose restart companion               # pick up node edits
docker compose --profile notebook up notebook  # notebooks
docker compose stop notebook                   # stop only the notebook
docker compose --profile sim --profile test --profile analysis --profile notebook down --remove-orphans   # stop everything
```
