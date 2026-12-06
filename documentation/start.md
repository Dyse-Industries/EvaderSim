# Run a sim test

This is the streamlined sim flow: two procedures (`smoke`, `track`) and one
runner package (`evadersim_py`).

## What you need

- Docker
- commands run from `sim/`

```bash
cd sim
./evadersim stop
```

Each `./evadersim test` starts a fresh stack and tears it down after the procedure.

## Terms

| Word | Means |
| :--- | :--- |
| Procedure | `smoke` or `track` |
| Runner | `python3 -m evadersim_py.smoke_track_runner` |
| Companion | ROS software that flies the quad |
| Truth | Gazebo pose record (`truth.jsonl`) |

## Procedures

### Smoke

```bash
./evadersim test smoke
```

Checks clock, mavros links, and quad GUIDED + arm/disarm. Writes:

- `results/smoke/<case>/run.json`

### Track

```bash
./evadersim test track
```

Track behavior is fixed:

- sets `battery_low_fraction` (default `1.0`)
- arms quad and car at startup
- starts `FollowCar` (150 s) through the companion mission client
- drives built-in 4 m leg (or RC trace)
- waits for goal completion and disarm

Writes:

- `results/track/<case>/run.json`

Run both:

```bash
./evadersim test all
```

## Start flags

| Flag | Default |
| :--- | :--- |
| `--rover-north`, `--rover-east`, `--rover-heading` | `3`, `0`, `0` |
| `--world FILE` | `assets/worlds/offroad_drive.sdf` (`air_ground` for `./evadersim test`) |
| `--rc FILE` | unset (track only) |
| `--battery-low-fraction F` | `1.0` |

`--world` and `--rc` files must live under `sim/`.

## Service and script parity

The compose test service uses the same helper users can run inside the test
container:

- `/sim/scripts/run_case.sh smoke|track`
- `/sim/scripts/run_all_cases.sh`

From host:

- `./evadersim test smoke`
- `./evadersim test track`
- `./evadersim test all`
