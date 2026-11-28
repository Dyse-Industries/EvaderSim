# Simulation

All dependencies run in Docker. Docker Compose (`compose.yaml`) starts Gazebo and SITL; the Python harness only connects, records and scores. Run every command from this `sim/` directory.

## Images

`docker/Dockerfile` has three targets:

| Target | Contents |
| :--- | :--- |
| `sitl` | ArduPilot SITL (`ardurover`, `arducopter`) built inside the image from a pinned commit (`ARDUPILOT_REF`) |
| `gazebo` | `sitl` plus Gazebo Harmonic and the `ardupilot_gazebo` plugin from a pinned commit (`ARDUPILOT_GAZEBO_REF`) |
| `viz` | `gazebo` plus a virtual desktop served over noVNC on port 6080 |

```bash
docker compose --profile probe --profile smoke --profile viz build
```

Override a pin with `--build-arg ARDUPILOT_REF=<commit or tag>` on `docker build`.

## Layout

| Path | Role |
| :--- | :--- |
| `companion/` | System under test: beacon detection, PnP and the simulation companion process. Imports nothing from `harness/`, `scenarios/` or `eval/`. |
| `harness/` | MAVLink session, ENU-to-NED frames, JSON-lines records, Gazebo/TCP wait, ground-truth logger |
| `scenarios/` | One module per run (`python3 -m scenarios.<name>`) |
| `eval/` | Scoring, pure functions of the record files |
| `models/`, `worlds/`, `params/` | Gazebo models and world, ArduPilot parameter files |
| `results/` | Generated output, one directory per run (SITL working directory, logs, records) |

## Runs

### GUIDED probe without a position estimate

ArduRover SITL (built-in rover model, no Gazebo) with `params/ugv_nogps.parm`. Records mode-change and arming results, EKF flags, servo outputs and truth motion (`SIMSTATE`, read by the probe only) while streaming `SET_ATTITUDE_TARGET` at 20 Hz. Writes `results/probe_guided_nogps/run.json`.

```bash
docker compose --profile probe up --abort-on-container-exit --exit-code-from probe
```

### Gazebo loop smoke test

Headless `iris_runway` world, ArduCopter SITL over the JSON interface, arm in GUIDED, take off to 5 m, land. Shows that actuator outputs reach Gazebo and the motion returns to SITL; it says nothing about flight performance. Writes `results/smoke_gazebo_copter/run.json`.

```bash
docker compose --profile smoke up --abort-on-container-exit --exit-code-from smoke
```

### Watching the smoke test

Same run with the Gazebo GUI. Open http://localhost:6080/vnc.html?autoconnect=1&resize=scale. The stack keeps running after the scenario ends; stop it with Ctrl-C.

```bash
docker compose --profile viz up
```

### Find the car

The quad launches, arms, climbs to 15 m and reports the parked car's position from the beacon. Criterion: every fix within ±0.1 m of ground truth in north and in east. One placement per run (`CASE` = `P1`–`P4`); writes `results/find_car/<CASE>/` (`estimates.jsonl`, `truth.jsonl`, `case.json`) and exits non-zero on FAIL.

```bash
CASE=P1 docker compose --profile find-car up --abort-on-container-exit --exit-code-from scenario
```

The full placement set, fresh stack per case, then `results/find_car/summary.json`:

```bash
./find_car_set.sh
```

### Watching the find-the-car run

Same stack as `find-car` with the Gazebo GUI; open http://localhost:6080/vnc.html?autoconnect=1&resize=scale. Results go to `results/find_car_viz/<CASE>/`. The GUI opens with `gui/drone_views.config`: the 3D scene plus one panel per quad camera.

| Panel | Topic | Image | Mount |
| :--- | :--- | :--- | :--- |
| Bore IR | `/downcam/image` | 640x400 L8 | Nadir; read by the companion |
| Bore RGB | `/borecam_rgb/image` | 640x360 RGB | Nadir, beside the bore IR |
| Forward IR | `/fwdcam_ir/image` | 640x400 L8 | Body +X, no pitch |
| Forward RGB | `/fwdcam_rgb/image` | 640x360 RGB | Body +X, no pitch |

All four use the bore IR lens (60° HFOV) at 30 Hz. Gazebo renders a camera only while something subscribes to its topic, so the three viewing cameras cost nothing in headless runs. Rebuild the `viz` image after changing `docker/viz-desktop.sh`.

```bash
CASE=P1 docker compose --profile viz-find-car up
```

## Known issues

`params/sitl_nolog.parm` disables SITL file logging: with logging on, this SITL build intermittently aborts with SIGFPE in `AP_Logger_File::periodic_1Hz` about one second after a client connects. Telemetry is unaffected.
