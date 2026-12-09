# Pipelines

Four pipelines cover the full loop from hardware/design configs to scored runs. They share parameter formats and replay views, and they do not share a verdict.

| Pipeline | Stage | Entry | What it runs | What it produces |
| :--- | :--- | :--- | :--- | :--- |
| Design automation | Pre-run | `evader design` | **Declare** → **Fit** → **Synthesize** across registered models (thread-pooled per stage with stage barriers) | Validated `models/<name>.json` descriptors and `design_manifest.json` (consumed by companion and host) |
| Sim test | Run | `evadersim validate` or `evadersim sweep`, from `sim/` | Gazebo, both autopilots, and the companion. `evadersim_py` drives the car on `track`. | `run.json` with `step: done` (`status_code` 0) or a timeout (`stopped_at`, `status_code` 3). Container exits 0; host prints/returns the status. No accuracy scoring in the runner. |
| Bag replay | Post-run | `evader analyze`, then `evader score` | Analyze one bag; score pools every analyzed run, samples draws from the pools and grades them | `runs/<stamp>/` (`manifest.json`, `models/`, `stats/`, `series/*.jsonl`); `groups/<group_id>/` (pool, `mc/`, `grade/`) plus root `index.json` |
| Host runner | Offline | `evader scenario` | The car model and the quad plant, in process. No Gazebo and no ROS. | NEES and NIS against a chi-square band. The band is a statistic. A single seed is a demonstration. |

The hand steps, the result directory, and the mission fields are [`quickstart.md`](quickstart.md). Each model design owns its own `## Pipeline Contract` (parameters, stats, and runner hooks).

"Scenario" is one of those runtime entries, or a [field operation](conops/README.md). The field pages describe later operations, in which the quad would command the car. In the sim the companion flies the quad and does not drive the car.

## Pre-run: Design automation

Before a sim or field run, a three-stage runner prepares model and mission parameters. Components participate only in the stages they need. [Field camera calibration](sensors/ir-camera-beacon-model.md) is external: camera geometry is a supplied input, not a Fit output. Each stage runs its registered hooks in a thread pool and joins before the next stage starts (notebooks stay for visual inspection and trade studies, not manual config editing):

```mermaid
flowchart LR
  subgraph pre [Pre-run: Design automation]
    SPEC["Hardware spec + URDF/SDF + .parm"] --> DEC[1. Declare]
    CAL["Bench / sys-ID captures"] --> FIT[2. Fit]
    DEC --> FIT
    TGT["Design targets (FOV, chi2, trail)"] --> SYN[3. Synthesize]
    FIT --> SYN
    SYN --> CFG["Repo param & mount files"]
  end
  CFG --> COMP[Companion / SITL]
  CFG --> HOST[Host replay & scenario runner]
```

```text
# Generic pre-run runner (thread-pooled per stage; stage N+1 waits for all stage N)
run_prerun(design_cfg, registry, pool):
  specs = pool.map(lambda m: (m.name, m.declare(design_cfg.specs[m.name])), registry.models)
  # barrier: all stage-1 declares complete
  fitted = pool.map(lambda m: (m.name, m.fit(specs[m.name], design_cfg.captures[m.name], specs)), registry.models)
  # barrier: all stage-2 fits complete
  params = pool.map(lambda m: (m.name, m.synthesize(fitted[m.name], design_cfg.targets[m.name], fitted)), registry.models)
  for m in registry.models:
    write_repo_config(m.config_path, params[m.name])

# Post-run: evader analyze per bag; evader score over all of them
evader analyze --root R --run RUN:
  analyze_bag(bag, truth) -> R/runs/<stamp>/
evader score --root R:
  replays = valid(R/runs/*)               # barrier: analyzed folders already written
  pool(replays) -> R/groups/<group_id>/ + R/index.json
  sample(replays, groups) -> R/groups/<group_id>/mc/
  grade(replays, groups) -> R/groups/<group_id>/grade/verdict.json
```

## Model Contract Template

Each model design specifies the inputs and outputs of the stages it participates in:

| Stage | Inputs (Files / Params) | Outputs (Files & Params) |
| :--- | :--- | :--- |
| **Pre: Declare** | Hardware specs, URDF/SDF, firmware `.parm` | `models/<name>.json` (declared physical/firmware params) |
| **Pre: Fit** | Bench / pre-existing calibration captures (no live sim runs), declared specs | `models/<name>.json` (fitted params/noise), `config/...` |
| **Pre: Synthesize** | Fitted upstream `models/*.json`, design targets | `models/<name>.json` or `config/<sim\|field>.yaml` (derived gains/gates/covariances) |
| **Live** | `config/<sim\|field>.yaml`, `models/<name>.json` | Runtime ROS topics / TF |
| **Post: Analyze** | Recorded MCAP bag, `truth.jsonl`, `models/<name>.json` | `stats/models/<name>.json` (per-run metrics & residuals) |
| **Post: Pool** | Group `stats/models/<name>.json` | `groups/<id>/models/<name>.json` and `distributions.json` (pooled scalars) |
| **Post: Grade** | Sampled draws, `truth.jsonl` | `groups/<id>/grade/verdict.json` (ranked draws) |

## Docker Compose integration

`sim/compose.yaml` (`-p sim`) wires the runtime and post-run services around the generated configs:

- **Pre-run** runs on the host and writes `config/` and `models/` before `compose up`.
- **Run (`sim` / `test` profiles):** `gz`, `copter`, `rover`, `clock-bridge`, `companion` (mounts `config/sim.yaml` and `evader-py`, never `sim/`), `truth`, and `test` (`evadersim_py`).
- **Post-run (`analysis` service):** the evader-py image (`evader-py/docker/Dockerfile`). evadersim runs `docker compose run --rm analysis <evader args>`: `evader analyze --run` on the last run after `evadersim validate` or `evadersim stop`, and `evader score` once at the end of `evadersim sweep`. To rescore without the sim, run `evader score --root sim/results/analysis` on the host.

## Who sees truth

Gazebo writes `truth_<stamp>.jsonl` beside the run. `truth.jsonl` points at the latest one. The companion container mounts its log folder, `evader-py`, and `config/sim.yaml`. It does not mount `sim/` and it never reads the truth file. Host tools join truth after the run.

```mermaid
flowchart LR
    subgraph simrun [Sim test and browser session]
        GZ[Gazebo]
        COMP[companion]
        RUN[evadersim_py]
        GZ -->|camera and clock| COMP
        GZ -->|truth jsonl| RUN
        COMP -->|odom and bag| RUN
        RUN --> OUT[run.json]
    end
    subgraph host [Host, after the run]
        BAG[MCAP bag]
        TRUTH[truth jsonl]
        AN[evader analyze]
        SC[evader scenario]
        BAG --> AN
        TRUTH --> AN
        SC -->|ideal model| REPLAY[replay.html]
        AN --> REPLAY
    end
```

The test process and the estimate recorder mount `sim/`. They are not the companion. The browser session auto-starts FollowCar via `uav_mission`. Smoke/track leave `mission:=none`; track starts FollowCar through the mission services and may override `battery_low_fraction` (default `1.0`, `--battery-low-fraction`).

## Sim test

Commands, flags, and `run.json` fields are in [`sim/README.md`](../sim/README.md).

A procedure that finishes writes `step: done` and `status_code: 0` in `run.json`. `status_code: 3` means a step did not finish; `stopped_at` names the step. The test container exits 0 either way; the host CLI prints and returns the status code. Offline accuracy scoring is not part of the runner.

## Bag replay and scoring

Run from the repository root with the host `.venv` (`pip install -e "./evader-py[analyze]"`), or let evadersim run them in the analysis container. The full command list is in [`evader-py/README.md`](../evader-py/README.md#the-evader-command).

```bash
evader design CONFIG.json --out DIR [--jobs N]
evader analyze --root DIR --run RUN_DIR [--stamp STAMP] [--params PATH]
evader analyze --root DIR --bag BAG [--truth PATH] [--params PATH]
evader score --root DIR [--draws N] [--seed INT] [--world ideal|realistic]
evader pool --root DIR; evader sample --root DIR; evader grade --root DIR   # one step at a time
```

`analyze` reruns the car filter and follow law on a recorded bag (joining truth after the filter runs) and writes `<root>/runs/<stamp>/` (or `--out DIR`). With `--run`, it takes the run folder's closed bag for `--stamp` (else the newest) and `truth_<stamp>.jsonl` beside `companion/` (else `truth.jsonl`); a run with no closed bag or no truth file is skipped, not failed. Parameters come from `/parameter_events` in the bag, with `--params` overriding named keys.

### Output layout (`sim/results/analysis/`)

```text
runs/<run_id>/
  manifest.json                  # model/env/sw hashes + group_id
  models/<name>.json             # base + params (+ optional noise / weights)
  stats/models/<name>.json       # per-model runtime & residual stats
  stats/mission.json             # run-level RMSE, lock fraction, RTF, completion
  series/{inputs,observations,estimates,truth}.jsonl

index.json                       # thin listing of group_ids + run counts
groups/<group_id>/
  manifest.json
  distributions.json             # sampling input (scalars)
  models/<name>.json             # pooled distribution per scalar param/noise
  stats/{models/<name>.json, mission.json}
  run_placement.json             # descriptive per-run delta/percentile/z-score
  mc/draw_*/                     # sampled draws
  grade/verdict.json             # ranked draws
```

- Producers write one ordinary JSON descriptor per component; consumers read only the fields they need. Typed conversion belongs to the consumer, not the file reader.
- Optional `weights` references an external artifact, excluded from scalar pooling. The manifest distinguishes its declared digest from a verified digest as specified in the modelling core.
- Readers still accept legacy flat files (`params.json`, `noise.json`, `metrics.json`, root `*.jsonl`) when present; new analyze writes use the structured layout only (`models/`, `stats/`, `series/`, plus `source.json` / `manifest.json`).

Interactive per-component analysis demos live in [`../analysis/notebooks/`](../analysis/README.md#end-user-analysis-demos-notebooks), and sizing/tuning notebooks live in [`../analysis/tuning/`](../analysis/README.md#tuning-and-development-notebooks-tuning); both use `evader-py` and `evadersim-py` directly without extra loader/saver modules.

## Host runner

Steps the car model and quad plant in process (no Gazebo, no ROS), runs the filter on synthesized centroids, and joins truth afterwards. Output goes to `<out>/analysis_<profile>_<stamp>/`.

```bash
evader scenario --profile slalom --runs 20 --out sim/results/analysis --replay
evader scenario-page sim/results/analysis/<run folder>
```

The page says `ideal model (example parameters)`. Coefficients are the example set. The same HTML shell draws this page and the bag page. The wording comes from `run.json`.

## Frames and time

The Gazebo world frame is ENU. A truth file is NED: `sim_time`, and `rover` and `quad` each with `n`, `e`, `d`, `yaw_ned`, `roll_enu`, `pitch_enu`. Speed is not in the file. The beacon frame shares the car model's horizontal position and sits 0.13 m above the model origin.

`estimates.jsonl` is `/ugv/odom` in local NED, with the quad position at the fix stamp.

Bag replay joins truth after the filter runs. East and north are the NED position (`X = e`, `Y = n`). Heading is the ENU yaw, `phi = π/2 − yaw_ned`. NEES is on `(X, Y, phi)` because the truth file has no speed.

## Telling the replay pages apart

| Header on the page | Pipeline |
| :--- | :--- |
| `recorded bag, example_parameters` | Bag replay |
| `ideal model (example parameters)` | Host runner |
