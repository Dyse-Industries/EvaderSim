"""P4 grade / verdict contract and ranking negative controls."""

from __future__ import annotations

import json
import shutil
import subprocess
import sys
from collections.abc import Callable
from pathlib import Path

import pytest

from evader_py.host.grade import rank_draws

DATA_DIR = Path(__file__).parent / "data"
PLANTED_COHORT = "planted_fixture"


def _run(cmd: list[str]) -> subprocess.CompletedProcess[str]:
    return subprocess.run(cmd, check=False, capture_output=True, text=True)


def _load_json(path: Path) -> dict:
    return json.loads(path.read_text())


def _load_jsonl(path: Path) -> list[dict]:
    return [json.loads(line) for line in path.read_text().splitlines() if line.strip()]


def _write_jsonl(path: Path, rows: list[dict]) -> None:
    path.write_text("".join(json.dumps(r) + "\n" for r in rows))


@pytest.mark.p4
def test_p4_verdict_contract(harness_root: Path, require_path: Callable[[Path], Path]) -> None:
    """P4 verdict contract under cohorts/<cohort_id>/grade/verdict.json."""
    cohorts_dir = require_path(harness_root / "cohorts")
    verdict_paths = sorted(cohorts_dir.glob("*/grade/verdict.json"))
    assert verdict_paths, f"no grade/verdict.json under {cohorts_dir}"

    for path in verdict_paths:
        require_path(path)
        verdict = _load_json(path)
        scored = verdict["scored_draws"]
        rmses = [row["mean_position_rmse_m"] for row in scored]
        assert rmses == sorted(rmses)
        assert "cohort_id" in verdict
        for row in scored:
            for rid in verdict["replays"]:
                assert rid in row["per_replay"]


@pytest.mark.p4
def test_p4_planted_ranks_first(tmp_path: Path) -> None:
    """P4 planted truth-matching draw ranks first."""
    replay = DATA_DIR / "planted_replay"
    stamp = _load_json(replay / "source.json")["stamp"]
    cohorts = tmp_path / "cohorts"
    mc = cohorts / PLANTED_COHORT / "mc"
    d0 = mc / "draw_00" / stamp
    d0.mkdir(parents=True)
    (mc / "draw_00" / "draw.json").write_text(
        json.dumps({"seed": 0, "params": {"gate_px": 5.0}, "noise": {"centroid_std_px": 0.4}})
        + "\n"
    )
    bag_est = _load_jsonl(replay / "estimates.jsonl")
    _write_jsonl(
        d0 / "estimates.jsonl",
        [{**row, "mean": [2.0, 0.0, 0.0, 0.0]} for row in bag_est],
    )
    d1 = mc / "draw_01" / stamp
    d1.mkdir(parents=True)
    (mc / "draw_01" / "draw.json").write_text(
        json.dumps({"seed": 1, "params": {"gate_px": 5.0}, "noise": {"centroid_std_px": 0.4}})
        + "\n"
    )
    # Planted estimates already match truth.jsonl in the fixture.
    shutil.copy(replay / "estimates.jsonl", d1 / "estimates.jsonl")

    result = _run(
        [
            sys.executable,
            "-m",
            "evader_py.host.grade",
            str(replay),
            "--cohorts-out",
            str(cohorts),
        ]
    )
    assert result.returncode == 0, result.stderr
    verdict = _load_json(cohorts / PLANTED_COHORT / "grade" / "verdict.json")
    assert verdict["reference"] == "truth"
    assert verdict["scored_draws"][0]["draw"] == "draw_01"


@pytest.mark.p4
def test_p4_absurd_noise_worse_than_planted(tmp_path: Path) -> None:
    """P4 absurd noise worse than planted."""
    replay = DATA_DIR / "planted_replay"
    stamp = _load_json(replay / "source.json")["stamp"]

    planted_cohorts = tmp_path / "planted_cohorts"
    pdir = planted_cohorts / PLANTED_COHORT / "mc" / "draw_00" / stamp
    pdir.mkdir(parents=True)
    (planted_cohorts / PLANTED_COHORT / "mc" / "draw_00" / "draw.json").write_text(
        json.dumps({"seed": 0, "params": {"gate_px": 5.0}, "noise": {"centroid_std_px": 0.4}})
        + "\n"
    )
    shutil.copy(replay / "estimates.jsonl", pdir / "estimates.jsonl")
    planted_grade = _run(
        [
            sys.executable,
            "-m",
            "evader_py.host.grade",
            str(replay),
            "--cohorts-out",
            str(planted_cohorts),
        ]
    )
    assert planted_grade.returncode == 0, planted_grade.stderr
    planted_rmse = _load_json(planted_cohorts / PLANTED_COHORT / "grade" / "verdict.json")[
        "scored_draws"
    ][0]["mean_position_rmse_m"]

    absurd_cohorts = tmp_path / "absurd_cohorts"
    absurd_src = DATA_DIR / "absurd_cohort" / PLANTED_COHORT / "distributions.json"
    dest = absurd_cohorts / PLANTED_COHORT
    dest.mkdir(parents=True)
    (dest / "distributions.json").write_text(absurd_src.read_text())
    sim = _run(
        [
            sys.executable,
            "-m",
            "evader_py.host.simulate",
            str(replay),
            "--cohorts-out",
            str(absurd_cohorts),
            "--draws",
            "2",
            "--seed",
            "0",
        ]
    )
    assert sim.returncode == 0, sim.stderr
    grade = _run(
        [
            sys.executable,
            "-m",
            "evader_py.host.grade",
            str(replay),
            "--cohorts-out",
            str(absurd_cohorts),
        ]
    )
    assert grade.returncode == 0, grade.stderr
    absurd_rmse = _load_json(absurd_cohorts / PLANTED_COHORT / "grade" / "verdict.json")[
        "scored_draws"
    ][0]["mean_position_rmse_m"]
    assert absurd_rmse > planted_rmse


def test_rank_prefers_consistent_draws_over_lower_rmse() -> None:
    """A draw outside the NEES band never outranks one inside it, whatever its RMSE."""
    draws = [
        {"draw": "tight", "mean_position_rmse_m": 0.05, "mean_nees_fraction_inside": 0.40},
        {"draw": "honest", "mean_position_rmse_m": 0.08, "mean_nees_fraction_inside": 0.93},
    ]
    assert rank_draws(draws) == "in_band"
    assert [d["draw"] for d in draws] == ["honest", "tight"]


def test_rank_flags_when_no_draw_is_consistent() -> None:
    """No draw in band: rank by RMSE and say so."""
    draws = [
        {"draw": "b", "mean_position_rmse_m": 0.2, "mean_nees_fraction_inside": 0.1},
        {"draw": "a", "mean_position_rmse_m": 0.1, "mean_nees_fraction_inside": 0.5},
    ]
    assert rank_draws(draws) == "none_in_band"
    assert [d["draw"] for d in draws] == ["a", "b"]
