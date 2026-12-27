"""Tests for ``evadersim status`` formatting and flags."""

from __future__ import annotations

import json
from pathlib import Path
from unittest import mock

import pytest

from evadersim_py.cli import build_parser
from evadersim_py.status import print_status


def _write_sweep(sim_dir: Path, lines: list[str]) -> None:
    results = sim_dir / "results"
    results.mkdir(parents=True, exist_ok=True)
    (results / "sweep.status").write_text("\n".join(lines) + "\n", encoding="utf-8")


def _write_validate(sim_dir: Path, verdicts: list[dict[str, object]]) -> None:
    results = sim_dir / "results"
    results.mkdir(parents=True, exist_ok=True)
    (results / "validate.status").write_text(
        json.dumps(verdicts, indent=2) + "\n", encoding="utf-8"
    )


def _write_run(
    sim_dir: Path,
    run_id: str,
    *,
    status_code: int | None,
    stopped_at: str | None = None,
    shape: str = "rectangle",
) -> None:
    run_dir = sim_dir / "results" / "runs" / run_id
    run_dir.mkdir(parents=True, exist_ok=True)
    scenario = {
        "name": "track",
        "rover": "evadersim_rover",
        "world": "air_ground",
        "lighting": "",
        "pose": {"n": 3.0, "e": 0.0, "yaw_deg": 0.0},
        "goals": [
            {"name": "follow", "timestamp": 0.0, "content": {}},
            {
                "name": "drive_path",
                "timestamp": 0.0,
                "content": {
                    "shape": shape,
                    "size_label": "small",
                    "speed_label": "fast",
                },
            },
        ],
        "adversaries": [],
    }
    (run_dir / "scenario.json").write_text(json.dumps(scenario), encoding="utf-8")
    if status_code is not None:
        run_data: dict[str, object] = {"stage": "done", "status_code": status_code}
        if stopped_at:
            run_data["stopped_at"] = stopped_at
        (run_dir / "run.json").write_text(json.dumps(run_data), encoding="utf-8")


def test_cli_status_flags() -> None:
    """Verify CLI parsing for ``evadersim status`` flags."""
    parser = build_parser()
    ns = parser.parse_args(["status"])
    assert ns.verbose is False
    assert ns.show_all is False
    assert ns.tail is None

    ns_v = parser.parse_args(["status", "-v", "--all", "--tail", "10"])
    assert ns_v.verbose is True
    assert ns_v.show_all is True
    assert ns_v.tail == 10


def test_brief_status_shows_latest_sweep_counts_and_failures(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    """Brief status reports latest sweep pass/fail counts and failing names without git/docker."""
    _write_sweep(
        tmp_path,
        [
            "0/4 start rover_models=evadersim_rover worlds=air_ground",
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
        print_status(tmp_path)
        run_text.assert_not_called()

    out = capsys.readouterr().out
    assert "Latest Sweep (results/sweep.status)" in out
    assert "3/4 completed  pass=1  fail=2  (running: case_d)" in out
    assert "Failing (2):" in out
    assert "  case_b" in out
    assert "  case_c" in out
    assert "case_a" not in out
    assert "Latest Validation (results/validate.status)" in out
    assert "pass=1  fail=1  error=0" in out
    assert "  FAIL  evade  (waypoint_proximity)" in out
    assert "PASS  track" not in out
    assert "Git" not in out
    assert "Docker" not in out


def test_brief_status_truncates_failures_until_all(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    """Brief status caps long failure lists at 20 unless ``--all`` is passed."""
    lines = ["0/25 start rover_models=r worlds=w"]
    for i in range(1, 26):
        lines.append(f"{i}/25 failed case_{i:02d} status_code=3")
    lines.append("25/25 done (25 failed)")
    _write_sweep(tmp_path, lines)

    print_status(tmp_path)
    brief = capsys.readouterr().out
    assert "25/25 done  pass=0  fail=25" in brief
    assert "  case_20" in brief
    assert "  case_21" not in brief
    assert "... 5 more (use --all to show all)" in brief

    print_status(tmp_path, show_all=True)
    full = capsys.readouterr().out
    assert "  case_25" in full
    assert "use --all" not in full


def test_verbose_status_includes_docker_runs_and_replays_without_git(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    """Verbose status includes Docker, runs, and replays while omitting git."""
    _write_sweep(
        tmp_path,
        [
            "0/2 start rover_models=r worlds=w",
            "1/2 ok case_ok",
            "2/2 failed case_fail status_code=3",
            "2/2 done (1 failed)",
        ],
    )
    _write_run(tmp_path, "aaaa1111bbbb2222", status_code=0, shape="triangle")
    _write_run(
        tmp_path, "cccc3333dddd4444", status_code=3, stopped_at="quad_distance", shape="asterisk"
    )
    _write_run(tmp_path, "eeee5555ffff6666", status_code=None, shape="rectangle")

    with mock.patch("evadersim_py.status._run_text", return_value="(none)") as run_text:
        print_status(tmp_path, verbose=True)

    called_cmds = [call.args[0][0] for call in run_text.call_args_list]
    assert "git" not in called_cmds
    assert "docker" in called_cmds

    out = capsys.readouterr().out
    assert "Git" not in out
    assert "Docker Containers" in out
    assert "Docker Stats" in out
    assert "Related Docker Containers" in out
    assert "Recent sweep log:" in out
    assert "total=3  pass=1  fail=1  incomplete=1" in out
    assert "evadersim_rover-air_ground-follow-asterisk_small_fast" in out
    assert "(quad_distance)" in out
    assert "Replays (top 5)" in out
