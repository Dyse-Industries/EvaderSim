# Model Verification Harness Design

## Purpose

This pipeline produces the parameter and noise sets (`Seeds`, see [`model-seeds-architecture-design.md`](model-seeds-architecture-design.md)) used to test the estimator and plant models. Filter evaluation and tuning are a by-product. P1 and P3 execute via the shared `Model.run(..., seeds=...)` interface, P2 pools `Seeds` fields by `arch`, and P4 emits ranked `Seeds` checkpoints.

## Pipeline

```mermaid
flowchart LR
  bags[many_bags] --> P1[P1_replay]
  P1 --> RFs[replay_folders]
  RFs --> P2[P2_pool]
  P2 --> dist["distributions.json\n(one dist per parameter)"]
  RFs --> P3[P3_simulate]
  dist --> P3
  P3 --> MF[mc_folder]
  RFs --> P4[P4_score]
  MF --> P4
  P4 --> scored[scored_candidates]
```

P2 turns many bags into one distribution per parameter. P3 draws $N$ candidate parameter and noise sets once from those distributions and runs each candidate across the target replay cohort. P4 scores every candidate across all replays and outputs a ranked cohort table (`verdict.json`) for downstream tests or iterative refinement (top-$K$ fed back into P2).

## File Contract

Implement only the files specified below. JSON shapes are normative; numbers are illustrative.

---

## P1 — Replay

```bash
python -m evader_py.host.analyze BAG [--truth PATH] [--params PATH] [--out DIR]
```

One bag produces one `replay_folder`. Truth is required (needed for `truth.jsonl` and `noise.json`); exit `0` when bag and truth data are valid, exit `1` on missing truth or any data failure. No algorithm verdict.

### `replay_folder/source.json`

```json
{
  "path": "/workspace/sim/results/sim/session/companion/2026-12-03_20-55-12_sim_session",
  "name": "2026-12-03_20-55-12_sim_session_0.mcap",
  "stamp": "2026-12-03_20-55-12"
}
```

Bag identity. P2 lists replay folders; P4 records which replay was matched.

### `replay_folder/params.json`

```json
{
  "process_dt_s": 0.0333333333,
  "beacon_height_m": 0.13,
  "gate_px": 5.0,
  "initial_std": [0.05, 0.05, 0.02, 0.5],
  "lost_after_s": 5.0,
  "cam_sigma_px": 0.3,
  "process_noise_std": {"X": 0.02, "Y": 0.02, "phi": 0.02, "v": 0.2},
  "steer_channel": 1,
  "throttle_channel": 3,
  "steer_rc": [1100, 1500, 1900, 30],
  "throttle_rc": [1100, 1500, 1900, 30],
  "steering_reversed_when_reversing": false,
  "camera_intrinsics": {"fx": 800.0, "fy": 800.0, "cx": 640.0, "cy": 360.0},
  "led_positions_body_m": [[0.10, 0.05, 0.0], [0.10, -0.05, 0.0], [-0.10, 0.05, 0.0], [-0.10, -0.05, 0.0]]
}
```

Hard-coded known keys actually used on this bag. Numeric filter keys (`cam_sigma_px`, `process_noise_std`, gate, timing, initial std) feed P2; hardware-mapping and camera/LED geometry keys pass through unchanged to P3 so projection is self-contained.

### `replay_folder/inputs.jsonl`

```json
{"t": 50.234, "command": [0.0, 0.4], "camera_position_m": [1.2, -0.3, 19.85], "camera_rotation_3x3": [1, 0, 0, 0, 0, 1, 0, -1, 0]}
{"t": 50.267, "command": [0.1, 0.4], "camera_position_m": [1.21, -0.29, 19.85], "camera_rotation_3x3": [1, 0, 0, 0, 0, 1, 0, -1, 0]}
```

RC command and camera extrinsics at each filter step. P3 feeds these exogenous inputs to every draw.

### `replay_folder/observations.jsonl`

```json
{"t": 50.234, "centroids": [[640.1, 400.2], [650.0, 402.5], [645.2, 390.0], [635.8, 410.1]], "led_ids": [0, 1, 2, 3]}
{"t": 50.267, "centroids": [[641.0, 401.0], [651.2, 403.0], [646.0, 391.0]], "led_ids": [0, 1, 2]}
```

Bag measurements. Used by P1 to build estimates, P2/P1 to compute pixel residuals against truth, and P3 to mask visible `led_ids` per step.

### `replay_folder/estimates.jsonl`

```json
{"t": 50.234, "names": ["X", "Y", "phi", "v"], "mean": [1.10, -0.20, 0.30, 1.5], "covariance": [0.01, 0, 0, 0, 0, 0.01, 0, 0, 0, 0, 0.002, 0, 0, 0, 0, 0.05], "pairs": [[0, 0], [1, 1], [2, 2], [3, 3]], "nis": 3.2, "nis_dof": 8}
{"t": 50.267, "names": ["X", "Y", "phi", "v"], "mean": [1.12, -0.19, 0.31, 1.52], "covariance": [0.01, 0, 0, 0, 0, 0.01, 0, 0, 0, 0, 0.002, 0, 0, 0, 0, 0.05], "pairs": [[0, 0], [1, 1], [2, 2]], "nis": 2.1, "nis_dof": 6}
```

Offline filter output on the bag. Target trajectory for P4.

### `replay_folder/truth.jsonl`

```json
{"t": 50.234, "names": ["X", "Y", "phi"], "state": [1.11, -0.21, 0.29]}
{"t": 50.267, "names": ["X", "Y", "phi"], "state": [1.13, -0.20, 0.30]}
```

Harness truth. Used by P1 for residual noise (`noise.json`) and P3 to regenerate synthetic measurements. Never enters the filter update.

### `replay_folder/noise.json`

```json
{
  "centroid_std_px": 0.42,
  "n_residuals": 800
}
```

Per-replay standard deviation of `(bag centroid - truth-projected LED pixel)` matched by `led_ids` (independent of filter association `pairs`). Hard-coded key `centroid_std_px` (px).

### `replay_folder/metrics.json`

```json
{
  "nees_fraction_inside": 0.17,
  "nis_fraction_inside": 0.36,
  "n_steps": 293,
  "n_updates": 146
}
```

Unscored bag-side consistency summary for inspecting a single replay.

**Code touch:** `evader-py/evader_py/host/analyze/` — write the files above at the replay folder root (including `noise.json`).

---

## P2 — Pool

```bash
python -m evader_py.host.pool REPLAY_DIR [REPLAY_DIR ...] --out DIR
```

Reads replay folders only. Accumulates scalar parameter samples from `params.json` and `noise.json` across the cohort and writes one distribution summary per parameter.

- `initial_std` is expanded into four scalar keys: `initial_std_X`, `initial_std_Y`, `initial_std_phi`, `initial_std_v`.
- Hardware-mapping and geometry keys (`steer_channel`, `throttle_channel`, `steer_rc`, `throttle_rc`, `steering_reversed_when_reversing`, `camera_intrinsics`, `led_positions_body_m`) are excluded from pooling and passed through from `REPLAY_DIR/params.json` in P3.
- `cam_sigma_px` is pooled from each replay's recorded filter R and from that replay's `centroid_std_px` (so the search can set R to the measured residual).
- `process_noise_std_{X,Y,phi,v}` expand each replay's recorded Q by the search scales `(0.25, 0.5, 1.0, 2.0, 4.0)` — bags do not yet identify process noise, so this is an explicit prior for ranking.
- Folders with `quarantine.json` (or under `analysis/quarantine/`) contribute no samples.

### `pool_folder/distributions.json`

```json
{
  "centroid_std_px": {"n": 12, "mean": 0.45, "std": 0.10, "p50": 0.42, "p95": 0.60, "max": 0.71, "samples": [0.31, 0.42, 0.55]},
  "cam_sigma_px": {"n": 24, "mean": 0.38, "std": 0.12, "p50": 0.40, "p95": 0.60, "max": 0.71, "samples": [0.3, 0.42, 0.55]},
  "gate_px": {"n": 12, "mean": 5.0, "std": 0.0, "p50": 5.0, "p95": 5.0, "max": 5.0, "samples": [5.0, 5.0, 5.0]},
  "beacon_height_m": {"n": 12, "mean": 0.13, "std": 0.0, "p50": 0.13, "p95": 0.13, "max": 0.13, "samples": [0.13, 0.13, 0.13]},
  "process_dt_s": {"n": 12, "mean": 0.0333, "std": 0.0, "p50": 0.0333, "p95": 0.0333, "max": 0.0333, "samples": [0.0333, 0.0333, 0.0333]},
  "initial_std_X": {"n": 12, "mean": 0.05, "std": 0.0, "p50": 0.05, "p95": 0.05, "max": 0.05, "samples": [0.05, 0.05, 0.05]},
  "initial_std_Y": {"n": 12, "mean": 0.05, "std": 0.0, "p50": 0.05, "p95": 0.05, "max": 0.05, "samples": [0.05, 0.05, 0.05]},
  "initial_std_phi": {"n": 12, "mean": 0.02, "std": 0.0, "p50": 0.02, "p95": 0.02, "max": 0.02, "samples": [0.02, 0.02, 0.02]},
  "initial_std_v": {"n": 12, "mean": 0.5, "std": 0.0, "p50": 0.5, "p95": 0.5, "max": 0.5, "samples": [0.5, 0.5, 0.5]},
  "process_noise_std_X": {"n": 60, "mean": 0.02, "std": 0.02, "p50": 0.02, "p95": 0.08, "max": 0.08, "samples": [0.005, 0.02, 0.08]},
  "process_noise_std_Y": {"n": 60, "mean": 0.02, "std": 0.02, "p50": 0.02, "p95": 0.08, "max": 0.08, "samples": [0.005, 0.02, 0.08]},
  "process_noise_std_phi": {"n": 60, "mean": 0.02, "std": 0.02, "p50": 0.02, "p95": 0.08, "max": 0.08, "samples": [0.005, 0.02, 0.08]},
  "process_noise_std_v": {"n": 60, "mean": 0.2, "std": 0.2, "p50": 0.2, "p95": 0.8, "max": 0.8, "samples": [0.05, 0.2, 0.8]}
}
```

P2's only output file. No per-replay draw table in the contract.

**Code home:** `evader_py/host/pool.py` + `evader_py/host/pool/__main__.py` (or `pool.py` runnable via `-m`).

---

## P3 — Simulate

```bash
python -m evader_py.host.simulate REPLAY_DIR [REPLAY_DIR ...] --pool POOL_DIR --draws N [--seed INT] --out DIR
```

1. Derive each draw's seed deterministically from `--seed` (default `0`): `draw_seed = seed + draw_index` for `draw_index` in `0 .. N-1`.
2. For each draw `0 .. N-1`:
   - Using `numpy.random.default_rng(draw_seed)`, sample each parameter independently by uniform pick from its `samples` list in `distributions.json`; reassemble `initial_std` from `initial_std_{X,Y,phi,v}`.
   - Write `draw_XX/draw.json`.
   - For each `REPLAY_DIR` (keyed by its `source.json` `stamp` or folder name `<replay_id>`):
     - Merge sampled parameters with pass-through hardware/geometry keys from `REPLAY_DIR/params.json`.
     - Project `truth.jsonl` LEDs using `inputs.jsonl` camera extrinsics and `params.json` intrinsics/LED layout, masked to the `led_ids` present at each step in `REPLAY_DIR/observations.jsonl`, and add Gaussian pixel noise `N(0, centroid_std_px)` using `numpy.random.default_rng(replay_seed)` where `replay_seed = int.from_bytes(hashlib.sha256(f"{draw_seed}:{replay_id}".encode("utf-8")).digest()[:8], "little")`.
     - Run the offline filter with the sampled parameters and `REPLAY_DIR` commands/camera poses. Filter measurement noise uses the sampled `cam_sigma_px`; process noise uses the sampled `process_noise_std_*`. `centroid_std_px` still corrupts the synthetic pixels.
     - Write `draw_XX/<replay_id>/estimates.jsonl`.

### `mc_folder/run.json`

```json
{
  "replay_dirs": [
    "/workspace/sim/results/analysis/2026-12-03_20-55-12_sim_session"
  ],
  "pool_dir": "/workspace/sim/results/analysis/pool_latest",
  "draws": 20,
  "seed": 0,
  "sample": "independent_from_distributions"
}
```

### `mc_folder/draw_00/draw.json`

```json
{
  "seed": 1000,
  "params": {
    "gate_px": 5.0,
    "beacon_height_m": 0.13,
    "process_dt_s": 0.0333,
    "lost_after_s": 5.0,
    "cam_sigma_px": 0.55,
    "initial_std": [0.05, 0.05, 0.02, 0.5],
    "process_noise_std": {"X": 0.02, "Y": 0.02, "phi": 0.02, "v": 0.2}
  },
  "noise": {"centroid_std_px": 0.55, "cam_sigma_px": 0.55}
}
```

### `mc_folder/draw_00/<replay_id>/estimates.jsonl`

```json
{"t": 50.234, "names": ["X", "Y", "phi", "v"], "mean": [1.105, -0.205, 0.295, 1.48], "covariance": [0.01, 0, 0, 0, 0, 0.01, 0, 0, 0, 0, 0.002, 0, 0, 0, 0, 0.05], "pairs": [[0, 0], [1, 1], [2, 2], [3, 3]], "nis": 2.8, "nis_dof": 8}
```

### `mc_folder/summary.json`

```json
{
  "draws": 20,
  "seed": 0,
  "replays": ["2026-12-03_20-55-12"],
  "pool_dir": "/workspace/sim/results/analysis/pool_latest"
}
```

Index for P4. No verdict here.

**Code home:** `evader_py/host/simulate.py`.

---

## P4 — Score (Cohort Ranking)

```bash
python -m evader_py.host.grade REPLAY_DIR [REPLAY_DIR ...] --mc MC_DIR --out DIR
```

Pure scoring (no simulation). For each `draw_XX` and each `REPLAY_DIR`, compute over shared timestamps between `draw_XX/<replay_id>/estimates.jsonl` and `REPLAY_DIR/truth.jsonl` (not bag estimates):

- `position_rmse_m`: Euclidean RMSE over `(X, Y)` in meters vs truth.
- `heading_rmse_rad`: wrapped-angle RMSE over `phi` in radians vs truth.
- `nees_fraction_inside`: fraction of steps whose NEES on `(X, Y, phi)` falls in the single-run 95% band (consistency diagnostic).
- `nees_fraction_delta`: `|nees_fraction_inside - 0.95|`.

Aggregate each draw across the replay cohort (`mean_position_rmse_m`, `max_position_rmse_m`, `mean_heading_rmse_rad`, `mean_nees_fraction_inside`, `mean_nees_fraction_delta`) and sort draws by ascending `mean_position_rmse_m`. Write `DIR/verdict.json` containing the full scored class; downstream tests use the top-ranked entry or feed the top-$K$ entries back into P2 for refinement.

### `DIR/verdict.json`

```json
{
  "replays": ["2026-12-03_20-55-12", "2026-12-03_21-10-04"],
  "reference": "truth",
  "scored_draws": [
    {
      "draw": "draw_07",
      "mean_position_rmse_m": 0.08,
      "max_position_rmse_m": 0.11,
      "mean_heading_rmse_rad": 0.03,
      "mean_nees_fraction_inside": 0.91,
      "mean_nees_fraction_delta": 0.04,
      "params": {
        "gate_px": 5.0,
        "initial_std": [0.05, 0.05, 0.02, 0.5],
        "process_dt_s": 0.0333333333,
        "beacon_height_m": 0.13,
        "cam_sigma_px": 0.48,
        "process_noise_std": {"X": 0.02, "Y": 0.02, "phi": 0.02, "v": 0.2}
      },
      "noise": {"centroid_std_px": 0.48, "cam_sigma_px": 0.48},
      "per_replay": {
        "2026-12-03_20-55-12": {"position_rmse_m": 0.05, "heading_rmse_rad": 0.02, "nees_fraction_inside": 0.93, "nees_fraction_delta": 0.02},
        "2026-12-03_21-10-04": {"position_rmse_m": 0.11, "heading_rmse_rad": 0.04, "nees_fraction_inside": 0.89, "nees_fraction_delta": 0.06}
      }
    }
  ]
}
```

**Code home:** `evader_py/host/grade.py`.

---

## Negative Control

1. **Absurd-noise pool:** A pool whose `centroid_std_px` samples are all `20.0` px yields a large `scored_draws[0]["mean_position_rmse_m"]` and fails any tight match check.
2. **Planted draw (pytest):** Plant one MC draw whose `estimates.jsonl` matches `REPLAY_DIR/truth.jsonl` (fixture estimates already sit on truth) alongside a perturbed draw, and assert that the planted draw ranks first.

---

## Assertions

- **Field-derived parameter distributions:** P2 aggregates many bags into one distribution per parameter; P3 samples those distributions independently.
- **Truth match:** P4 selects the draw whose simulated filter trajectory is closest to harness truth.
- **Evaluator sanity:** Planted-draw and absurd-noise negative controls verify ranking behavior.

## Explicit Non-Goals

- Per-replay row resampling as the MC source (P2 outputs per-parameter distributions, not a draw list).
- Using `param_stats` A2/C1 inventory as this pool.
- Free-profile `host.scenario` as the MC engine.
- Replacing the match search with NEES-only PASS grading.
- HTML as harness I/O.

## Implementation Order

1. Design file (`documentation/estimation/model-verification-harness-design.md`).
2. P1 `replay_folder` (including per-replay `noise.json` and pass-through camera/LED geometry in `params.json`).
3. P2 `distributions.json` (one object per scalar parameter).
4. P3 `simulate` (deterministic seeded draws from `distributions.json` onto one replay's truth, inputs, and `led_ids` mask).
5. P4 `grade` (`position_rmse_m` vs truth ranking + `heading_rmse_rad` / NEES diagnostics → `DIR/verdict.json`, plus pytest negative controls).
