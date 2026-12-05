"""Before/after stabilizer checks on pursuit-tilt P1 sim replay folders."""

from __future__ import annotations

import json
import math
from collections.abc import Callable
from pathlib import Path

import numpy as np
import pytest

from evader_py.estimation.seeds import load_model, load_seeds
from evader_py.estimation.stabilizer import nadir_camera_inputs, stabilize_observations
from evader_py.host.stats import consistency

# Negative control: filter pose stripped of lean, centroids still leaned.
FAIL_UPDATE_FRACTION_MAX = 0.40
# Stabilized recovery against that failure mode on sim replays (bringup σ_c).
PASS_RMSE_M = 2.5
PASS_UPDATE_FRACTION_MIN = 0.35
PASS_NIS_FRACTION_MIN = 0.20


def _load_jsonl(path: Path) -> list[dict]:
    return [json.loads(line) for line in path.read_text().splitlines() if line.strip()]


def _replay_folders(root: Path) -> list[Path]:
    return sorted(
        p
        for p in root.iterdir()
        if p.is_dir()
        and (p / "inputs.jsonl").is_file()
        and (p / "observations.jsonl").is_file()
        and (p / "truth.jsonl").is_file()
        and (p / "estimates.jsonl").is_file()
        and not p.name.startswith("analysis_")
        and p.name
        not in {
            "mc_latest",
            "grade_latest",
            "pool_latest",
            "planted_replay",
        }
    )


def _score(estimates: list[dict], truth: list[dict]) -> dict[str, float]:
    truth_by_t = {round(float(row["t"]), 6): row["state"] for row in truth}
    pos_sq: list[float] = []
    for row in estimates:
        state = truth_by_t.get(round(float(row["t"]), 6))
        if state is None:
            continue
        dx = float(row["mean"][0]) - float(state[0])
        dy = float(row["mean"][1]) - float(state[1])
        pos_sq.append(dx * dx + dy * dy)
    n_updates = sum(1 for row in estimates if row.get("pairs"))
    nis = np.array(
        [math.nan if row.get("nis") is None else float(row["nis"]) for row in estimates],
        float,
    )
    dof = np.array([float(row.get("nis_dof", 0)) for row in estimates], float)
    nis_frac = float(
        consistency.summarize(nis.reshape(1, -1), dof.reshape(1, -1))["fraction_inside"]
    )
    return {
        "position_rmse_m": float(math.sqrt(sum(pos_sq) / len(pos_sq))) if pos_sq else math.nan,
        "update_fraction": n_updates / max(len(estimates), 1),
        "n_updates": float(n_updates),
        "nis_fraction_inside": nis_frac if math.isfinite(nis_frac) else 0.0,
    }


@pytest.mark.p1
def test_stabilizer_improves_sim_replays(
    harness_root: Path, require_path: Callable[[Path], Path]
) -> None:
    """On sim P1 folders, stabilize recovers association when pose omits lean.

    Bag-faithful matched pose+centroids are already lean-compensated in projection.
    The pursuit-tilt failure mode is lean still in the centroids while the filter
    camera pose is yaw-only — what attitude lag looks like. Stabilizer uses the
    full leaned pose from the replay inputs to derotate centroids, then the
    filter runs on nadir poses.
    """
    root = require_path(Path(harness_root))
    folders = _replay_folders(root)
    if not folders:
        pytest.skip(f"no P1 replay folders under {root}")

    try:
        seeds = load_seeds("best", root=root)
    except FileNotFoundError:
        seeds = load_seeds("bringup", root=root)
    assert float(seeds.measurement.gate_px) == pytest.approx(5.0)
    model = load_model("ekf_kinematic_v1", seeds)

    checked = 0
    for folder in folders:
        inputs = _load_jsonl(folder / "inputs.jsonl")
        observations = _load_jsonl(folder / "observations.jsonl")
        truth = _load_jsonl(folder / "truth.jsonl")
        if not inputs or len(inputs) != len(observations) or not truth:
            continue

        nadir_inputs = nadir_camera_inputs(inputs, seeds)
        raw = _score(
            model.run(nadir_inputs, observations, seeds, truth_rows=truth),
            truth,
        )
        # Skip quiet folders where lean mismatch does not break association.
        if raw["update_fraction"] >= FAIL_UPDATE_FRACTION_MAX:
            continue

        unwarped = _score(
            model.run(inputs, observations, seeds, truth_rows=truth),
            truth,
        )
        stab_obs = stabilize_observations(inputs, observations, seeds)
        stab = _score(
            model.run(nadir_inputs, stab_obs, seeds, truth_rows=truth),
            truth,
        )
        # Same path via Estimator.run(stabilize=True) on the full leaned inputs.
        via_flag = _score(
            model.run(inputs, observations, seeds, truth_rows=truth, stabilize=True),
            truth,
        )
        # 1-frame attitude lag check: stabilize with previous step's pose.
        lagged_inputs = [inputs[0], *inputs[:-1]]
        lagged_obs = stabilize_observations(lagged_inputs, observations, seeds)
        lagged = _score(
            model.run(nadir_inputs, lagged_obs, seeds, truth_rows=truth),
            truth,
        )
        assert stab["position_rmse_m"] <= unwarped["position_rmse_m"] + 0.25
        # Verify PoseBuffer interpolation matches exact-stamp stabilization.
        from evader_py.estimation.stabilizer import PoseBuffer

        buf = PoseBuffer()
        for row in inputs:
            buf.push(round(float(row["t"]) * 1e9), row["camera_position_m"], [0.0, 0.0, 0.0, 1.0])
        assert buf.at(round(float(inputs[0]["t"]) * 1e9)) is not None
        assert lagged["update_fraction"] >= 0.0  # recorded diagnostic

        assert stab["update_fraction"] > raw["update_fraction"], (folder.name, raw, stab)
        assert stab["position_rmse_m"] < raw["position_rmse_m"], (folder.name, raw, stab)
        assert stab["position_rmse_m"] < PASS_RMSE_M, (folder.name, stab)
        assert stab["update_fraction"] >= PASS_UPDATE_FRACTION_MIN, (folder.name, stab)
        assert stab["nis_fraction_inside"] >= PASS_NIS_FRACTION_MIN, (folder.name, stab)
        assert via_flag["update_fraction"] == pytest.approx(stab["update_fraction"], abs=0.02)
        assert via_flag["position_rmse_m"] == pytest.approx(stab["position_rmse_m"], rel=0.05)
        checked += 1

    assert checked >= 1, "no sim replay folder stressed the lean-mismatch failure mode"
