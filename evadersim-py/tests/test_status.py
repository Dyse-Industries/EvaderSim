"""Tests for ``evadersim status`` formatting and flags."""

from __future__ import annotations

import json
from pathlib import Path
from unittest import mock

import pytest

from evadersim_py.paths import SimPaths
from evadersim_py.status import print_status


def _paths(results_dir: Path) -> SimPaths:
    return SimPaths(results_dir, results_dir, results_dir)


def _write_sweep(results_dir: Path, lines: list[str]) -> None:
    results_dir.mkdir(parents=True, exist_ok=True)
    (results_dir / "sweep.status").write_text("\n".join(lines) + "\n", encoding="utf-8")


def _write_validate(results_dir: Path, verdicts: list[dict[str, object]]) -> None:
    results_dir.mkdir(parents=True, exist_ok=True)
    (results_dir / "validate.status").write_text(
        json.dumps(verdicts, indent=2) + "\n", encoding="utf-8"
    )


def test_brief_status_shows_latest_sweep_counts_and_failures(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    """Brief status reports latest sweep pass/fail counts and failing names without git/docker."""
    _write_sweep(
        tmp_path,
        [
            "0/4 start rover_models=rover worlds=air_ground",
            "1/4 running case_a (3 left)",
            "1/4 ok case_a",
            "2/4 running case_b (2 left)",
            "2/4 failed case_b status_code=3",
            "3/4 running case_c (1 left)",
            "3/4 failed case_c status_code=3",
            "4/4 running case_d (0 left)",
        ],
    )
    _write_validate(
        tmp_path,
        [
            {"verdict": "PASS", "test": "track", "status_code": 0},
            {
                "verdict": "FAIL",
                "test": "evade",
                "status_code": 3,
                "stopped_at": "waypoint_proximity",
            },
        ],
    )

    with mock.patch("evadersim_py.status._run_text") as run_text:
        print_status(_paths(tmp_path))
        run_text.assert_not_called()

    out = capsys.readouterr().out
    assert "3/4 completed  pass=1  fail=2  (running: case_d)" in out
    assert "Failing (2):" in out
    assert "  case_b" in out
    assert "  case_c" in out
    assert "case_a" not in out
    assert "pass=1  fail=1  error=0" in out
    assert "  FAIL  evade  (waypoint_proximity)" in out
    assert "PASS  track" not in out
    assert "Git" not in out
    assert "Docker" not in out
