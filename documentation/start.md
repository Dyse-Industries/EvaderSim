# Run a sim test

This is the streamlined sim flow: two procedures (`smoke`, `track`) and one
runner package (`evader_sim_py`).

## What you need

- Docker
- commands run from `sim/`

```bash
cd sim
./evader stop
```

Each `./evader test` starts a fresh stack and tears it down after the procedure.

## Terms

| Word | Means |
| :--- | :--- |
| Procedure | `smoke` or `track` |
| Runner | `python3 -m evader_sim_py.runner` |
| Companion | ROS software that flies the quad |
| Truth | Gazebo pose record (`truth.jsonl`) |

## Procedures

### Smoke

```bash
./evader test smoke
```

Checks clock, mavros links, and quad GUIDED + arm/disarm. Writes:

- `results/smoke/<case>/run.json`

### Track

```bash
./evader test track
```

Track behavior is fixed:

- sets `battery_low_fraction` (default `1.0`)
- arms quad and car at startup
- sends `FollowCar` (150 s)
- drives built-in 4 m leg (or RC trace)
- waits for goal completion and disarm

Writes:

- `results/track/<case>/run.json`

Run both:

```bash
./evader test all
```

## Start flags

| Flag | Default |
| :--- | :--- |
| `--car-north`, `--car-east`, `--car-heading` | `3`, `0`, `0` |
| `--world FILE` | `assets/worlds/air_ground.sdf` |
| `--rc FILE` | unset (track only) |
| `--battery-low-fraction F` | `1.0` |

`--world` and `--rc` files must live under `sim/`.

## Service and script parity

The compose test service uses the same helper users can run inside the test
container:

- `/sim/scripts/run_case.sh smoke|track`
- `/sim/scripts/run_all_cases.sh`

From host:

- `./evader test smoke`
- `./evader test track`
- `./evader test all`
