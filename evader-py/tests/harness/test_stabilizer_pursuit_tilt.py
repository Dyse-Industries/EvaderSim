"""Stabilizer checks on P1 sim replay folders.

Injects a lean mismatch (yaw-only filter pose, leaned centroids), then checks
that nadir derotation restores association relative to that failure mode.
"""

from __future__ import annotations

import json
import math
from collections.abc import Callable
from pathlib import Path

import pytest

from evader_py.estimation.model_checkpoints import load_model, load_seeds
from evader_py.estimation.stabilizer import nadir_camera_inputs, stabilize_observations

# Skip folders where yaw-only pose still associates well (no lean stress).
FAIL_UPDATE_FRACTION_MAX = 0.40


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
    return {
        "position_rmse_m": float(math.sqrt(sum(pos_sq) / len(pos_sq))) if pos_sq else math.nan,
        "update_fraction": n_updates / max(len(estimates), 1),
    }


@pytest.mark.p1
def test_stabilizer_improves_sim_replays(
    harness_root: Path, require_path: Callable[[Path], Path]
) -> None:
    """Stabilize restores association when filter pose omits lean.

    Matched lean pose + centroids already project consistently. The failure
    mode under test is leaned centroids with a yaw-only camera pose. Stabilizer
    derotates centroids with the full attitude, then the filter runs on nadir poses.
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
        via_flag = _score(
            model.run(inputs, observations, seeds, truth_rows=truth, stabilize=True),
            truth,
        )

        assert stab["update_fraction"] > raw["update_fraction"], (folder.name, raw, stab)
        assert stab["position_rmse_m"] < raw["position_rmse_m"], (folder.name, raw, stab)
        assert stab["position_rmse_m"] <= unwarped["position_rmse_m"] + 0.25, (
            folder.name,
            unwarped,
            stab,
        )
        assert via_flag["update_fraction"] == pytest.approx(stab["update_fraction"], abs=0.02)
        assert via_flag["position_rmse_m"] == pytest.approx(stab["position_rmse_m"], rel=0.05)
        checked += 1

    assert checked >= 1, "no sim replay folder stressed the lean-mismatch failure mode"
