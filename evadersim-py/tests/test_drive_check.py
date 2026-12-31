"""Scenario drives are checked with the same ENU samples the runner sends."""

from __future__ import annotations

import json
from pathlib import Path

import pytest

from evader_py.goals import SWEEP_SIZES, SWEEP_SPEEDS, GoalBuilder
from evader_py.scenario import Scenario
from evadersim_py.drive_check import (
    drive_fault,
    rover_playback_params,
    schedule_basis,
)
from evadersim_py.paths import SimPaths
from evadersim_py.scenario_orchestrator import run_test

POSE = {"n": 3.0, "e": 0.0, "yaw_deg": 0.0}


def _fault(shape: str, size: str, speed: str, seed: int, yaw: float) -> str | None:
    pose = {"n": 3.0, "e": 0.0, "yaw_deg": yaw}
    goals = GoalBuilder.guidance(shape, size, speed, pose=pose, seed=seed)
    content = next(goal["content"] for goal in goals if goal["name"] == "drive_path")
    return drive_fault(pose, content, rover_playback_params("rover"))


def test_track_and_default_sweep_drives_are_admissible() -> None:
    """Validate track and the default rectangle, seed-0 asterisk, and figure8 sweeps are commands."""
    faults = [
        f"{shape}/{size}/{speed}: {err}"
        for shape in ("rectangle", "asterisk", "figure8")
        for size in SWEEP_SIZES
        for speed in SWEEP_SPEEDS
        if (err := _fault(shape, size, speed, 0, 0.0))
    ]
    assert faults == []


def test_schedule_limits_follow_the_rover_urdf() -> None:
    """Each rover schedules with the speed and steer its URDF actuator mapping gives."""
    nominal = schedule_basis("rover")
    heavy = schedule_basis("rover_heavy")
    # 0.5 * 148 rad/s * 0.0575 m and 0.5 * 1.04 rad (under the 0.6 rad joint limit).
    assert nominal == pytest.approx(
        {"schedule_top_speed_mps": 4.255, "schedule_max_steer_rad": 0.52}
    )
    # 0.5 * 50 rad/s * 0.09 m and 0.5 * 0.7 rad.
    assert heavy == pytest.approx({"schedule_top_speed_mps": 2.25, "schedule_max_steer_rad": 0.35})
    assert schedule_basis("") == nominal


def test_bad_speed_skips_compose(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """A non-positive speed writes run.json and does not start compose."""
    import evadersim_py.scenario_orchestrator as orch

    def boom(*_args: object, **_kwargs: object) -> None:
        raise AssertionError("compose started")

    monkeypatch.setattr(orch.subprocess, "run", boom)
    monkeypatch.setattr(orch.subprocess, "Popen", boom)
    for key in ("EVADER_RUN_ID", "EVADER_ROVER_MODEL"):
        monkeypatch.delenv(key, raising=False)
    scenario = Scenario(
        name="track",
        world="air_ground",
        pose=POSE,
        rover="rover",
        goals=(
            {"name": "drive_path", "timestamp": 0.0, "content": {"trajectory": [[7.0, 0.0, 0.0]]}},
        ),
    )
    results_dir = tmp_path / "results"
    assert run_test(SimPaths(tmp_path / "compose", results_dir, tmp_path), scenario) == 3
    runs = list((results_dir / "runs").glob("*/run.json"))
    assert len(runs) == 1
    run = json.loads(runs[0].read_text(encoding="utf-8"))
    assert run["stopped_at"] == "drive_admissibility"
    assert "positive" in run["error"]
    check = json.loads(runs[0].with_name("drive_check.json").read_text(encoding="utf-8"))
    assert check["faults"]
    assert check["schedule_top_speed_mps"] == pytest.approx(4.255)
