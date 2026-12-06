# SITL to analysis

**Status:** Describes the tree as of 2026-12-04 · Light, not traced. The code wins where this page differs.

A SITL run records what the companion saw and, separately, what Gazebo did. Analysis on the host reads those files after the run. It does not score them. One bag is one demonstration. The chi-square bands are statistics. No pass threshold is set on the bag page.

The noise environment for follow sessions is **pursuit tilt**, not the 0.3 px detector bring-up alone. Commanded lean moves the image by order \(f\tan\theta\); bag `2026-12-04_19-27-34` reached tilt p95 ≈ 8.5° and max ≈ 17.3°. Model tiers and acceptance live in [`../estimation/ekf-measurement-model-design.md`](../estimation/ekf-measurement-model-design.md) §4.2 / §6.2 and [`../estimation/evader-ekf-design.md`](../estimation/evader-ekf-design.md) §4.7 / §6. Report fields for an unscored SITL bag include tilt percentiles, observation rate, centroid jumps versus `gate_px`, lock losses, position median/RMS, and NEES/NIS fractions.

The walkthrough for starting a session is in [`../../README.md`](../../README.md). The containers are in [`../sitl.md`](../sitl.md). The nodes are in [`../companion.md`](../companion.md). Pooling noise and model parameters across bags is [`../estimation/bag-parameter-stats-design.md`](../estimation/bag-parameter-stats-design.md): companion publishes `/companion/run_stats`; host [`../../sim/analysis/param_stats.py`](../../sim/analysis/param_stats.py) writes `distributions.json` / `runs.csv` / `parameters.json` / `sources.json` / optional `analysis.h5`. Cleanup is [`../../sim/analysis/cleanup_results.py`](../../sim/analysis/cleanup_results.py). Bag HTML remains this page’s `replay.html`. Orchestration is [`../../sim/analysis/run.sh`](../../sim/analysis/run.sh) / [`analysis-automation-design.md`](analysis-automation-design.md) when present.

## What a run writes

`./evadersim sim` and `./evadersim test …` both start the companion with `record:=true`. The launch runs `ros2 bag record` on all topics (MCAP, file zstd), excludes RGB image topics (`bore_rgb`, `fwd_rgb`, FPV, sim overview), keeps bore IR full rate, and uses `--use-sim-time` when `config:=sim`. Bags still grow fast (~30 MB/s raw for bore IR before zstd). The bag is written under the companion's log mount, which the host sees as:

```
sim/results/<test>/<case>/companion/<stamp>_<label>/
```

A browser session is `<test>=sim`, `<case>=session`, and `<label>=sim_session`. A scored run uses the test name and the case name. `./evadersim stop` sends SIGINT so the bag can write its footer. A bag that is killed before that has no footer; the host reader keeps every complete record and stops at the truncated tail.

The companion mounts that log folder and `evader-py`. It does not mount `sim/` and never sees ground truth.

On every run the `truth` service writes Gazebo poses to `truth_<stamp>.jsonl` in the same results directory, and points `truth.jsonl` at the latest one. The stamp is the same stamp as the bag. The file is NED: `sim_time`, and `car` and `iris` each with `n`, `e`, `d`, `yaw_ned`, `roll_enu`, `pitch_enu`. Speed is not in the file. The beacon frame shares the car model's horizontal position and sits 0.13 m above the model origin.

A test run also writes `run.json`, one log per service, and `estimates.jsonl` from the `estimate-recorder` (`/ugv/odom` in local NED). Analysis joins those records offline; that is a different product from the filter page below.

`sim/results/` is gitignored. A page kept for the record is copied out by hand. The copy from the 2026-12-03 browser session is [the replay below](#kept-record).

## The bag the filter replay uses

`ugv_estimator` calls `evader_py.estimation.ekf` on each beacon observation: `predict` on the car's RC command, then a pixel update on the centroids that associate inside the gate. It starts from a detector pose fix and starts again after `lost_after_s` without an association (0.5 s default; 5.0 s in `config/sim.yaml`). The start frame is published before the pixel update. `predict` adds `PROCESS_NOISE_STD`, which the module marks as a bring-up guess.

The host analyze command runs those same calls. It does not read the node's internal state. After the filter has published, it may join truth and compare the offline mean to the `/ugv/odom` that was in the bag.

Streams the command reads:

| Topic | Use |
| :--- | :--- |
| `/uav/bore_ir/camera_info` | Intrinsics. The node uses `k[0]` as the focal length and does not apply the distortion coefficients. |
| `/tf_static` | Mount chain from `uav/base_link` to the observation frame. |
| `/tf` | `map` → `uav/base_link` at the capture stamp. Translation is linear between samples. Rotation is a slerp. |
| `/ugv/mavros/rc/in` | Latest stick message at or before the frame, converted by `evader_py.estimation.rover_manual_rc.manual_command`. `(0, 0)` before the first message. |
| `/uav/beacon/observation` | Centroids, detector `led_id`, and the pose fix. |
| `/ugv/odom` | The message the node published. Compared to the offline mean at the same stamp. |
| `/uav/mavros/setpoint_velocity/cmd_vel` | Map-frame velocity command, drawn on the replay. The filter does not read it. |

## Host command

One command replays a bag. It reruns the car filter and `follow_command` on the recorded car estimate and the quad pose, and writes both into one folder. A raw bag and a bag plus a parameter file are the same command. `--params` replaces only the keys that file contains. `--truth` is optional.

```bash
cd evader-py
python -m evader_py.host.analyze.bag_analyze_cli path/to/bag.mcap
python -m evader_py.host.analyze.bag_analyze_cli path/to/bag.mcap --params path/to/override.yaml
python -m evader_py.host.analyze.bag_analyze_cli path/to/bag.mcap --params path/to/override.yaml --truth path/to/truth.jsonl
```

The bag is an `.mcap` or a `frames.jsonl` extract of the same streams. Reading an `.mcap` needs `mcap` and `mcap-ros2-support` from `requirements.txt`. That reader stays on the host. The companion image does not install it. An extract does not need it.

Parameters come from the bag's `/parameter_events`. The yaml is a second source for the keys it names. Filter keys are the ones `ugv_estimator` reads (`process_dt_s`, `beacon_height_m`, `gate_px`, `initial_std`, `lost_after_s`, and the RC calibration). Follow keys are the `follow.*` entries in `sim.yaml`. A required key that is missing or unusable stops the run.

Truth, when `--truth` is set, is that file and no other. With no flag it is read from the bag, else from `truth_<stamp>.jsonl` beside that bag, else from `truth.jsonl` beside that bag. The stamp is the bag stem with a trailing `_0` and `_sim_session` removed. If none of those exist the replay still runs and the report says none. A file that was named and does not parse stops the run. It does not try the next file.

Each run replaces `sim/results/analysis/<bag-stem>/`:

| File | What it is |
| :--- | :--- |
| `source.json` | Bag path, file name, and the session stamp. The bag is not copied. |
| `truth.jsonl` | The truth that was read, only when truth was held. |
| `plan.png`, `traces.png` | Plan view, and the NEES and NIS traces with the chi-square band. |
| `tracking.png` | The follow command and the horizontal error. |
| `fpv_zoom.png` | Zoom centre minus truth-projected LED CoM (px), when truth is held. Bags omit raw RGB, so the FPV filter is replayed on the oracle image CoM. |
| `replay.html` | The filter's 3D page. The tracking path and the horizontal gap sit on it with NEES and NIS. A lock loss is marked on those traces, on the path, and the estimate car changes on that frame. |
| `report.md` | Data id, parameters marked `bag` or `yaml`, where truth came from, and both checks. |

`PASS` and `FAIL` in the report are the data checks: the bag opens, the pipeline's topics are present, and every parameter it uses resolved. NEES, NIS, and tracking error are numbers on that page. No cutoff is applied. A mission cost can read this folder later. It is not computed here.

The checks stop at the first failure. The failure writes `source.json` and `report.md` and does not write the replay.

## Host scenario runner

This path does not read a SITL bag. `evader_py.host.scenario.filter_scenario_runner` steps the car model and the quad plant, runs the filter on synthesized centroids, and joins truth afterwards. Output goes to `sim/results/analysis/analysis_<profile>_<stamp>/`, also gitignored. `--replay` writes `replay.html` in that folder.

```bash
cd evader-py
python -m evader_py.host.scenario.filter_scenario_runner --profile slalom --runs 20 --replay
python -m evader_py.host.scenario.scenario_replay_page ../sim/results/analysis/<run folder>
```

That page says `ideal model (example parameters)`. Its quad is the host plant, its command and viewing setpoint come from the scripted or follow user, and a red pair is a centroid the runner knows came from a different LED. The same HTML shell draws both pages. The wording comes from `run.json`.

## Kept record

[Replay of the 2026-12-03 browser session](records/2026-12-03_20-55-12-session/replay.html). Open the file in a browser. It is the page written for `2026-12-03_20-55-12_sim_session`, copied here because `sim/results/` is not in git.

The bag has no footer. The page is the records read up to the truncated tail: 293 publishes, sim time 50.234 s to 116.334 s, truth `truth_2026-12-03_20-55-12.jsonl`. The offline mean matches `/ugv/odom` on every shared stamp. Position median 11.5 cm, position RMS 41.3 cm, heading RMS 14.4°. NEES median 93.8 per degree of freedom, 17% of 293 steps inside the single-run 95% band. NIS median 4.32 per degree of freedom, 36% of 146 updates inside the band. On 76 of 443 paired centroids the filter's LED and the detector `led_id` differ. Unscored.

Re-running `python -m evader_py.host.analyze` writes a new page under `sim/results/analysis/`. It does not update this copy.
