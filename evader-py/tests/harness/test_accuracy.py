"""Accuracy gates with placeholder limits: the live estimate and the cohort's selected draw.

The limits live in ``evader_py.host.grade`` and are placeholders until the sizing work sets
them. These tests fail on numbers, unlike the contract tests beside them.
"""

from __future__ import annotations

import json
import math
from collections.abc import Callable
from pathlib import Path
from typing import Any

import pytest

from evader_py.host.analyze.replay_folder_writer import series_file
from evader_py.host.grade import (
    LIVE_POSITION_RMSE_LIMIT_M,
    NEES_BAND,
    SELECTED_DRAW_RMSE_LIMIT_M,
)


def _jsonl(path: Path) -> list[dict[str, Any]]:
    return [json.loads(line) for line in path.read_text().splitlines() if line.strip()]


def live_position_rmse(live: list[dict[str, Any]], truth: list[dict[str, Any]]) -> float | None:
    """Position RMSE of the node's published estimate at the truth timestamps it shares."""
    truth_by_t = {round(float(r["t"]), 6): r["state"] for r in truth}
    sq = [
        (float(row["mean"][0]) - float(state[0])) ** 2
        + (float(row["mean"][1]) - float(state[1])) ** 2
        for row in live
        if (state := truth_by_t.get(round(float(row["t"]), 6))) is not None
    ]
    return math.sqrt(sum(sq) / len(sq)) if sq else None


def _scored_runs(root: Path) -> list[Path]:
    runs = root / "runs" if (root / "runs").is_dir() else root
    return sorted(
        p
        for p in runs.iterdir()
        if p.is_dir()
        and not (p / "quarantine.json").is_file()
        and (p / "series" / "live_estimates.jsonl").is_file()
    )


@pytest.mark.p1
def test_p1_live_estimate_accuracy(
    harness_root: Path, require_path: Callable[[Path], Path]
) -> None:
    """The filter that ran (``/ugv/odom``) stays inside the placeholder RMSE limit per run."""
    root = require_path(harness_root)
    folders = _scored_runs(root)
    if not folders:
        require_path(root / "missing_live_estimates")
    for folder in folders:
        rmse = live_position_rmse(
            _jsonl(folder / "series" / "live_estimates.jsonl"),
            _jsonl(series_file(folder, "truth.jsonl")),
        )
        assert rmse is not None, f"{folder.name}: live estimate shares no timestamps with truth"
        assert rmse <= LIVE_POSITION_RMSE_LIMIT_M, (
            f"{folder.name}: live RMSE {rmse:.3f} m > placeholder {LIVE_POSITION_RMSE_LIMIT_M} m"
        )


@pytest.mark.p4
def test_p4_cohort_accuracy(harness_root: Path, require_path: Callable[[Path], Path]) -> None:
    """Each cohort's selected draw: RMSE under the placeholder limit and NEES in band."""
    cohorts = require_path(harness_root / "cohorts")
    verdicts = sorted(cohorts.glob("*/grade/verdict.json"))
    if not verdicts:
        require_path(cohorts / "missing_verdict")
    lo, hi = NEES_BAND
    for path in verdicts:
        verdict = json.loads(path.read_text())
        top = verdict["scored_draws"][0]
        cid = verdict["cohort_id"]
        assert top["mean_position_rmse_m"] <= SELECTED_DRAW_RMSE_LIMIT_M, (
            f"{cid}: selected draw RMSE {top['mean_position_rmse_m']:.3f} m > placeholder "
            f"{SELECTED_DRAW_RMSE_LIMIT_M} m"
        )
        assert lo <= top["mean_nees_fraction_inside"] <= hi, (
            f"{cid}: selected draw NEES fraction {top['mean_nees_fraction_inside']:.2f} "
            f"outside placeholder band {NEES_BAND}"
        )


def test_live_rmse_scores_only_shared_timestamps() -> None:
    """Planted: 3 m off at one shared time, an unshared row ignored."""
    truth = [{"t": 1.0, "state": [0.0, 0.0, 0.0]}, {"t": 2.0, "state": [1.0, 0.0, 0.0]}]
    live = [
        {"t": 1.0, "mean": [0.0, 0.0, 0.0]},
        {"t": 2.0, "mean": [1.0, 3.0, 0.0]},
        {"t": 2.5, "mean": [99.0, 0.0, 0.0]},
    ]
    assert live_position_rmse(live, truth) == pytest.approx(math.sqrt(4.5))
