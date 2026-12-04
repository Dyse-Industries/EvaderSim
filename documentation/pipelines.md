# Pipelines

Three programs produce a result. They share a replay page and they do not share a verdict.

| Pipeline | Entry | What it runs | What a number is |
| :--- | :--- | :--- | :--- |
| Sim test | `./evader test`, from `sim/` | Gazebo, both autopilots, and the companion. `evader_sim_py` drives the car on `track`. | `run.json` with `step: done` (exit 0) or a timeout (`stopped_at`, exit 3). No accuracy scoring in the runner. |
| Bag replay | `python -m evader_py.analyze` | The recorded topics, on the host, after the stack is down. | `PASS` in `report.md` means the bag opened, the topics were present, and every parameter resolved. NEES, NIS, and tracking error are numbers. No cutoff is applied. |
| Host runner | `python -m evader_py.scenario` | The car model and the quad plant, in process. No Gazebo and no ROS. | NEES and NIS against a chi-square band. The band is a statistic. A single seed is a demonstration. |

The hand steps, the result directory, and the mission fields are [start](start.md). File layouts and the bag's topics are [analysis](analysis/README.md).

"Scenario" is one of those three entries, or a [field operation](conops/README.md). The field pages describe later operations, in which the quad would command the car. In the sim the companion flies the quad and does not drive the car.

## Who sees truth

Gazebo writes `truth_<stamp>.jsonl` beside the run. `truth.jsonl` points at the latest one. The companion container mounts its log folder, `evader-py`, and `config/sim.yaml`. It does not mount `sim/` and it never reads the truth file. Host tools join truth after the run.

```mermaid
flowchart LR
    subgraph simrun [Sim test and browser session]
        GZ[Gazebo]
        COMP[companion]
        RUN[evader_sim_py]
        GZ -->|camera and clock| COMP
        GZ -->|truth jsonl| RUN
        COMP -->|odom and bag| RUN
        RUN --> OUT[run.json]
    end
    subgraph host [Host, after the run]
        BAG[MCAP bag]
        TRUTH[truth jsonl]
        AN[evader_py.analyze]
        SC[evader_py.scenario]
        BAG --> AN
        TRUTH --> AN
        SC -->|ideal model| REPLAY[replay.html]
        AN --> REPLAY
    end
```

The test process and the estimate recorder mount `sim/`. They are not the companion. The browser session's `goal` service sends `FollowCar` and does not set `battery_low_fraction`. The track runner sets that parameter (default `1.0`, override with `--battery-low-fraction`).

## Sim test

Commands and flags are [`sim/README.md`](../sim/README.md). Reading `run.json` is [start](start.md).

A procedure that finishes exits 0 with `step: done` in `run.json`. Exit 3 means a step did not finish; `stopped_at` names the step. Offline accuracy scoring is not part of the runner.

## Bag replay

One command reruns the car filter and the follow law on a recorded bag. It does not read the node's internal state. NIS comes from that replay. The node does not record innovations.

```bash
cd evader-py
python -m evader_py.analyze path/to/bag.mcap
```

`--params` replaces only the keys that file names. `--truth` selects one truth file. The lookup order, the topic list, and the output files are [analysis](analysis/README.md).

Parameters come from the bag's `/parameter_events`. The yaml file is a second source for the keys it names. The process coefficients are `example_parameters()`. A required key that is missing stops the run.

The command writes `sim/results/analysis/<bag-stem>/`. The notebook [`bag-estimator.ipynb`](../evader-py/notebooks/bag-estimator.ipynb) is the same replay as cells and writes `sim/results/analysis/bag_<stem>/`. The two folders are the same kind of page. The notebook's truth lookup is the one in the analysis page, and it differs from the command's lookup.

`replay.html` from a bag says `recorded bag, example_parameters`.

Install the host package, including the MCAP reader, from [`evader-py/README.md`](../evader-py/README.md). The companion image does not install that reader.

## Host runner

This path does not read a bag. It steps the car model and the quad plant, runs the filter on synthesized centroids, and joins truth afterwards. Output goes to `sim/results/analysis/analysis_<profile>_<stamp>/`.

```bash
cd evader-py
python -m evader_py.scenario --profile slalom --runs 20 --replay
python -m evader_py.replay ../sim/results/analysis/<run folder>
```

The page says `ideal model (example parameters)`. Coefficients are the example set. The same HTML shell draws this page and the bag page. The wording comes from `run.json`.

`scripts/estimator_sweep.py` runs many of these setups. It writes under `sim/results/analysis/`, which git ignores. It has no pass line.

## Frames and time

The Gazebo world frame is ENU. A truth file is NED: `sim_time`, and `car` and `iris` each with `n`, `e`, `d`, `yaw_ned`, `roll_enu`, `pitch_enu`. Speed is not in the file. The beacon frame shares the car model's horizontal position and sits 0.13 m above the model origin.

`estimates.jsonl` is `/ugv/odom` in local NED, with the quad position at the fix stamp.

Bag replay joins truth after the filter runs. East and north are the NED position (`X = e`, `Y = n`). Heading is the ENU yaw, `phi = π/2 − yaw_ned`. NEES is on `(X, Y, phi)` because the truth file has no speed.

## Telling the replay pages apart

| Header on the page | Pipeline |
| :--- | :--- |
| `recorded bag, example_parameters` | Bag replay |
| `ideal model (example parameters)` | Host runner |
