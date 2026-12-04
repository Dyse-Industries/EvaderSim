# Simulation

All dependencies run in Docker. Docker Compose (`compose.yaml`) starts Gazebo and SITL; the Python harness only connects, records and scores. Run every command from this `sim/` directory.

## Images

`docker/Dockerfile` has three targets. The companion image is `../ros/docker/Dockerfile`, built with the repository root as its context:

| Image | Contents |
| :--- | :--- |
| `evadersim:sitl` | ArduPilot SITL (`ardurover`, `arducopter`) built from a pinned commit (`ARDUPILOT_REF`) |
| `evadersim:gazebo` | `sitl` plus Gazebo Harmonic and the `ardupilot_gazebo` plugin from a pinned commit (`ARDUPILOT_GAZEBO_REF`) |
| `evadersim:bridge` | ROS 2 Jazzy with `ros_gz_bridge`: Gazebo `/clock` and the bore camera onto the ROS graph |
| `evadersim-companion:dev` | The field companion image: ROS 2 Jazzy, mavros, mavlink-router, the `ros/src` workspace, and `evader-py` on the apt NumPy |

```bash
docker compose --profile find-car build
```

Override a pin with `--build-arg ARDUPILOT_REF=<commit or tag>` on `docker build`.

## Layout

| Path | Role |
| :--- | :--- |
| `compose.yaml` | Every run, one profile each: `smoke`, `find-car`, `track-car`, `follow-car`, `training`, `training-follow` |
| `evader` | Short commands for those runs, the training sim, and a shell in the SITL companion |
| `run_set.sh` | Runs a test over its cases on a fresh stack per case; writes the find-car set verdict |
| `harness/` | MAVLink session, Gazebo world helpers, ENU-to-NED frames, JSON-lines records, waits, ground-truth logger, ROS estimate recorder |
| `scenarios/` | One module per run (`python3 -m scenarios.<name>`) |
| `eval/` | Scoring, pure functions of the record files |
| `rc_input/` | Training sim: RC bridge, control page, controller maps (see `rc_input/README.md`) |
| `models/`, `worlds/` | Gazebo models and world (sim infrastructure, including the car's joint state publisher) |
| `params/` | ArduPilot parameters: `ugv.parm` is the car's vehicle configuration, shared with the field; `ugv_sim.parm` and `sitl_nolog.parm` are simulation only |
| `results/` | Generated output, one directory per run; not in git |

The system under test is the ROS companion in `../ros`, the same image that runs on the Pi, plus the vehicle parameters. Its container mounts its log folder (`results/<run>/<case>/companion/`) and the `evader-py` tree at `/opt/evader-py`. It does not mount this `sim/` tree or the truth records. It sees camera images, MAVLink, and that package; truth goes only to the evaluators. `./run_set.sh` builds the companion image before the cases. The entrypoint reinstalls a mounted `evader-py` editable, so a source edit is what the node imports.

## Quick commands

`./evader` from this directory. It runs the commands in the table below.

| Command | Runs |
| :--- | :--- |
| `./evader smoke` | `./run_set.sh smoke` |
| `./evader find-car [placements]` | `./run_set.sh find-car` |
| `./evader track-car [routes]` | `./run_set.sh track-car` |
| `./evader follow-car [routes]` | `./run_set.sh follow-car` |
| `./evader training` | Training profile. Then open http://localhost:8090/ |
| `./evader training-follow` | Builds the companion image, then the training-follow profile |
| `./evader companion` | Shell in the running SITL companion. ROS 2 and the workspace are sourced |
| `./evader down` | Stops the training stack and any test stack |

A training command forwards extra arguments to `docker compose up` (`./evader training -d` detaches). Arguments after `companion` run in the container instead of opening a shell (`./evader companion ros2 topic list`). When both stacks have a companion, name one: `./evader companion sim-training`.

## Runs

| Run | Command | What it does | Verdict |
| :--- | :--- | :--- | :--- |
| Smoke | `./run_set.sh smoke` | Brings up Gazebo, both SITLs and the companion; checks Gazebo clock and both vehicles reach ROS through mavros, and the quad takes GUIDED, arm and disarm. Writes `run.json`. | None: it records what it saw |
| Find the parked car | `./run_set.sh find-car [placements]` | The goal server flies the quad to a 15 m hover over the parked car; the companion reports the car | Mission and accuracy per placement, set verdict over all four |
| Track the moving car | `./run_set.sh track-car [routes]` | The quad holds at 20 m while the scenario drives the car round a 5 m square through the car's RC receiver port (never RC override), steering from truth | Errors reported, no pass line |
| Follow the moving car | `./run_set.sh follow-car [routes]` | The same routes, but the companion's FollowCar goal flies the quad after the car (bring-up gains, not tuned) | Errors reported, no pass line |
| Training sim | `docker compose -p sim-training --profile training up`, then http://localhost:8090/ | Drive the car or fly the quad from the browser | None: a training session, logs only |
| Training sim, quad follows | `docker compose -p sim-training --profile training-follow build companion`, then `docker compose -p sim-training --profile training-follow up`, then http://localhost:8090/ | Drive the car; the companion flies the quad after it (FollowCar, bring-up gains) | None: a training session, logs only |

Each case writes `results/<run>/<case>/` (`case.json`, `estimates.jsonl`, `truth.jsonl`, one log per service). The terminal shows the scenario's progress; the runner keeps the Mac awake while it runs (`caffeinate`).

### Find the parked car

Placements, one per run: `2m_north` (heading north), `3m_east` (east), `2m_south_2m_west` (south), `1m_north_3m_west` (west). Two verdicts per placement:

- **Mission:** armed, reached altitude, a fix at altitude. Time from altitude to first fix and the fraction of frames with a fix are reported; their criteria are open.
- **Accuracy:** over the 20 s window after a 5 s settle, RMS north and RMS east error each within the 1-sigma bound of the camera localization sizing at that placement (`eval/budget.py`), and RMS heading error within 3°. The bound is a placeholder: its angular input is the sizing inversion at the old 0.1 m line.

A verdict covers the whole set (`eval/sets.py`, written to `results/find-car/summary.json`); one placement on its own is a demonstration. Outcomes are `PASS`, `FAIL` or `NO VERDICT` (a step ran out of its harness timeout, the set is incomplete, or the evaluator controls failed).

### Quad cameras

| Camera | Topic | Image | Mount |
| :--- | :--- | :--- | :--- |
| Bore IR | `/downcam/image` | 1280x800 L8 | Nadir; read by the companion |
| Bore RGB | `/borecam_rgb/image` | 640x360 RGB | Nadir, beside the bore IR |
| Forward IR | `/fwdcam_ir/image` | 640x400 L8 | Body +X, no pitch |
| Forward RGB | `/fwdcam_rgb/image` | 640x360 RGB | Body +X, no pitch |

All four use the bore IR lens (60° HFOV) at 30 Hz. Gazebo renders a camera only while something subscribes to its topic. The training sim shows all four live.


## Known issues

`params/sitl_nolog.parm` disables SITL file logging: with logging on, this SITL build intermittently aborts with SIGFPE in `AP_Logger_File::periodic_1Hz` about one second after a client connects. Telemetry is unaffected.
