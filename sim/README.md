# Simulation

All dependencies run in Docker. Docker Compose (`compose.yaml`) starts Gazebo and SITL; the Python harness only connects, records and scores. Run every command from this `sim/` directory.

## Images

`docker/Dockerfile` has three targets:

| Target | Contents |
| :--- | :--- |
| `sitl` | ArduPilot SITL (`ardurover`, `arducopter`) built inside the image from a pinned commit (`ARDUPILOT_REF`) |
| `gazebo` | `sitl` plus Gazebo Harmonic and the `ardupilot_gazebo` plugin from a pinned commit (`ARDUPILOT_GAZEBO_REF`) |
| `bridge` | ROS 2 Jazzy with `ros_gz_bridge`, which puts the Gazebo clock on the ROS graph for the companion |

```bash
TEST=find_car docker compose --profile find_car build
```

Override a pin with `--build-arg ARDUPILOT_REF=<commit or tag>` on `docker build`.

## Layout

| Path | Role |
| :--- | :--- |
| `companion/` | System under test: beacon detection, PnP and the simulation companion process (Gazebo clock as its clock, TIMESYNC to the flight controller, attitude and position interpolated at each image stamp). Imports nothing from `harness/`, `scenarios/` or `eval/`. |
| `harness/` | MAVLink session, ENU-to-NED frames, JSON-lines records, Gazebo/TCP wait, ground-truth logger |
| `scenarios/` | One module per run (`python3 -m scenarios.<name>`) |
| `eval/` | Scoring, pure functions of the record files |
| `models/`, `worlds/`, `params/` | Gazebo models and world, ArduPilot parameter files |
| `results/` | Generated output, one directory per run (SITL working directory, logs, records) |

## Runs

There are two tests. Each has one scenario, one evaluator in `eval/` (a pure function of the record files, with a positive and a negative control) and a declared set of car placements. A verdict covers the whole set (`eval/sets.py`, written to `results/<test>/summary.json`); one placement on its own is a demonstration. Outcomes are `PASS`, `FAIL` or `NO VERDICT` (a step ran out of its harness timeout, the set is incomplete, or the controls failed). The companion sees only camera images and MAVLink; truth goes only to the evaluator.

```bash
./run_set.sh smoke                  # smoke test
./run_set.sh find_car               # find the parked car, all four placements
./run_set.sh find_car 3m_east       # one placement (no set verdict)
```

The terminal shows each placement's progress and ends with a plain-text summary; every service's full log is in the placement's results folder. The runner keeps the Mac awake while it runs (`caffeinate`). Closing the lid on battery still puts the Mac to sleep: the whole simulation pauses with it and carries on when the Mac wakes, and the summary notes how long it slept.

Each placement writes `results/<test>/<placement>/` (`case.json`, `estimates.jsonl`, `truth.jsonl`, one log per service).

### Smoke test

`air_ground`, both vehicles, truth logger and companion; the car parked 2 m north. The copter arms in GUIDED and hops to 10 m, waits for a beacon fix, the car is driven by MAVLink RC override in MANUAL (no position estimate) for 5 s, then the copter lands. Checks: the world is up; heartbeats from the copter, rover and companion; images reach the companion; the truth log holds both models; the copter hops and lands; the car moves; a beacon fix; every step finishes in time. "Moved" (the car, and the copter's height) means displacement within 5 s exceeds the find-the-car position bound at that placement.

### Find the parked car

The quad launches, arms, climbs to 15 m and holds while the companion reports the parked car. Placements, one per run: `2m_north` (heading north), `3m_east` (east), `2m_south_2m_west` (south), `1m_north_3m_west` (west). Two verdicts per placement:

- **Mission:** armed, reached altitude, a fix at altitude. Time from altitude to first fix and the fraction of frames with a fix are reported; their criteria are open.
- **Accuracy:** over the 20 s window after a 5 s settle, RMS north and RMS east error each within the 1-sigma bound of the camera localization sizing at that placement (`eval/budget.py`), and RMS heading error within 3°. The bound is a placeholder: its angular input is the sizing inversion at the old 0.1 m line.

### Quad cameras

To watch the quad's cameras live, use the drive session (`compose.drive.yaml`, browser page at http://localhost:8090/, see `rc_input/README.md`).

| Camera | Topic | Image | Mount |
| :--- | :--- | :--- | :--- |
| Bore IR | `/downcam/image` | 1280x800 L8 | Nadir; read by the companion |
| Bore RGB | `/borecam_rgb/image` | 640x360 RGB | Nadir, beside the bore IR |
| Forward IR | `/fwdcam_ir/image` | 640x400 L8 | Body +X, no pitch |
| Forward RGB | `/fwdcam_rgb/image` | 640x360 RGB | Body +X, no pitch |

All four use the bore IR lens (60° HFOV) at 30 Hz. Gazebo renders a camera only while something subscribes to its topic, so the three viewing cameras cost nothing in headless runs.


## Known issues

`params/sitl_nolog.parm` disables SITL file logging: with logging on, this SITL build intermittently aborts with SIGFPE in `AP_Logger_File::periodic_1Hz` about one second after a client connects. Telemetry is unaffected.
