"""P4 grade / verdict contract and ranking negative controls."""

from __future__ import annotations

import json
import shutil
import subprocess
import sys
from collections.abc import Callable
from pathlib import Path

import pytest

DATA_DIR = Path(__file__).parent / "data"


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
    """P4 verdict contract (single-version flat or multi-version cohorts.json)."""
    grade_dir = require_path(harness_root / "grade_latest")
    cohorts_path = grade_dir / "cohorts.json"
    if cohorts_path.is_file():
        cohorts = json.loads(cohorts_path.read_text()).get("cohorts", {})
        assert cohorts, "grade_latest/cohorts.json has no version cohorts"
        verdict_paths = [
            require_path(
                Path(info["verdict_path"])
                if Path(info["verdict_path"]).is_absolute()
                else (grade_dir / info["verdict_path"]).resolve()
            )
            for info in cohorts.values()
        ]
    else:
        verdict_paths = [require_path(grade_dir / "verdict.json")]

    for path in verdict_paths:
        verdict = _load_json(path)
        scored = verdict["scored_draws"]
        rmses = [row["mean_position_rmse_m"] for row in scored]
        assert rmses == sorted(rmses)
        for row in scored:
            for rid in verdict["replays"]:
                assert rid in row["per_replay"]


@pytest.mark.p4
def test_p4_planted_ranks_first(tmp_path: Path) -> None:
    """P4 planted truth-matching draw ranks first."""
    replay = DATA_DIR / "planted_replay"
    stamp = _load_json(replay / "source.json")["stamp"]
    mc = tmp_path / "mc"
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

    out = tmp_path / "out"
    result = _run(
        [
            sys.executable,
            "-m",
            "evader_py.host.grade",
            str(replay),
            "--mc",
            str(mc),
            "--out",
            str(out),
        ]
    )
    assert result.returncode == 0, result.stderr
    verdict = _load_json(out / "verdict.json")
    assert verdict["reference"] == "truth"
    assert verdict["scored_draws"][0]["draw"] == "draw_01"


@pytest.mark.p4
def test_p4_absurd_noise_worse_than_planted(tmp_path: Path) -> None:
    """P4 absurd noise worse than planted."""
    replay = DATA_DIR / "planted_replay"
    stamp = _load_json(replay / "source.json")["stamp"]

    planted_mc = tmp_path / "planted_mc"
    pdir = planted_mc / "draw_00" / stamp
    pdir.mkdir(parents=True)
    (planted_mc / "draw_00" / "draw.json").write_text(
        json.dumps({"seed": 0, "params": {"gate_px": 5.0}, "noise": {"centroid_std_px": 0.4}})
        + "\n"
    )
    shutil.copy(replay / "estimates.jsonl", pdir / "estimates.jsonl")
    planted_out = tmp_path / "planted_out"
    planted_grade = _run(
        [
            sys.executable,
            "-m",
            "evader_py.host.grade",
            str(replay),
            "--mc",
            str(planted_mc),
            "--out",
            str(planted_out),
        ]
    )
    assert planted_grade.returncode == 0, planted_grade.stderr
    planted_rmse = _load_json(planted_out / "verdict.json")["scored_draws"][0][
        "mean_position_rmse_m"
    ]

    absurd_mc = tmp_path / "absurd_mc"
    sim = _run(
        [
            sys.executable,
            "-m",
            "evader_py.host.simulate",
            str(replay),
            "--pool",
            str(DATA_DIR / "absurd_pool"),
            "--draws",
            "2",
            "--seed",
            "0",
            "--out",
            str(absurd_mc),
        ]
    )
    assert sim.returncode == 0, sim.stderr
    absurd_out = tmp_path / "absurd_out"
    grade = _run(
        [
            sys.executable,
            "-m",
            "evader_py.host.grade",
            str(replay),
            "--mc",
            str(absurd_mc),
            "--out",
            str(absurd_out),
        ]
    )
    assert grade.returncode == 0, grade.stderr
    absurd_rmse = _load_json(absurd_out / "verdict.json")["scored_draws"][0]["mean_position_rmse_m"]
    assert absurd_rmse > planted_rmse
