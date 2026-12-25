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
    scenario_drive_faults,
    schedule_basis,
)
from evadersim_py.scenario_orchestrator import run_sweep, run_test

POSE = {"n": 3.0, "e": 0.0, "yaw_deg": 0.0}


def _fault(shape: str, size: str, speed: str, seed: int, yaw: float) -> str | None:
    pose = {"n": 3.0, "e": 0.0, "yaw_deg": yaw}
    goals = GoalBuilder.guidance(shape, size, speed, pose=pose, seed=seed)
    content = next(goal["content"] for goal in goals if goal["name"] == "drive_path")
    return drive_fault(pose, content, rover_playback_params("evadersim_rover"))


def _track(shape: str, size: str, speed: str, seed: int = 0, yaw: float = 0.0) -> Scenario:
    pose = {"n": 3.0, "e": 0.0, "yaw_deg": yaw}
    return Scenario(
        name="track",
        world="air_ground",
        pose=pose,
        rover="evadersim_rover",
        goals=GoalBuilder.guidance(shape, size, speed, pose=pose, seed=seed),
    )


def test_triangles_are_scenario_paths() -> None:
    """Every default triangle size and speed is playable at the spawn heading."""
    faults = [
        f"{size}/{speed}: {err}"
        for size in SWEEP_SIZES
        for speed in SWEEP_SPEEDS
        if (err := _fault("triangle", size, speed, 0, 0.0))
    ]
    assert faults == []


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


def test_rectangle_is_playable_at_each_spawn_heading() -> None:
    """A rectangle is a command at the spawn heading, including 0, 45, 90, 180, and -90."""
    admitted = {
        yaw: _fault("rectangle", "small", "nominal", 0, yaw) is None
        for yaw in (0, 45, 90, 180, -90)
    }
    assert admitted == {0: True, 45: True, 90: True, 180: True, -90: True}


def test_asterisk_return_is_playable() -> None:
    """Seed 1 still has a return along the spoke. That leg is a reverse command."""
    assert _fault("asterisk", "small", "nominal", 1, 0.0) is None


def test_latch_leg_is_playable() -> None:
    """The latch drive is a straight leg. Its rejection in the mission is the latch, not the path."""
    scenario = Scenario(
        name="latch", pose=POSE, goals=GoalBuilder.latch(POSE), rover="evadersim_rover"
    )
    assert scenario_drive_faults(scenario) == []


def test_schedule_limits_follow_the_rover_urdf() -> None:
    """Each rover schedules with the speed and steer its URDF actuator mapping gives."""
    nominal = schedule_basis("evadersim_rover")
    heavy = schedule_basis("evadersim_rover_heavy")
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
    for key in ("CASE", "STAMP", "TEST", "RUN", "EVADER_ORCHESTRATOR_RUN_ID", "ROVER_MODEL"):
        monkeypatch.delenv(key, raising=False)
    scenario = Scenario(
        name="track",
        world="air_ground",
        pose=POSE,
        rover="evadersim_rover",
        goals=(
            {"name": "drive_path", "timestamp": 0.0, "content": {"trajectory": [[7.0, 0.0, 0.0]]}},
        ),
    )
    assert run_test(tmp_path, scenario) == 3
    runs = list((tmp_path / "results" / "runs").glob("*/run.json"))
    assert len(runs) == 1
    run = json.loads(runs[0].read_text(encoding="utf-8"))
    assert run["stopped_at"] == "drive_admissibility"
    assert "positive" in run["error"]
    check = json.loads(runs[0].with_name("drive_check.json").read_text(encoding="utf-8"))
    assert check["faults"]
    assert check["schedule_top_speed_mps"] == pytest.approx(4.255)


def test_dry_run_keeps_a_triangle(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """A playable drive is recorded as a dry-run and the sweep exits 0."""
    for key in ("CASE", "STAMP"):
        monkeypatch.delenv(key, raising=False)
    scenario = _track("triangle", "small", "nominal")
    assert run_sweep(tmp_path, [scenario], dry_run=True) == 0
    status = (tmp_path / "results" / "sweep.status").read_text(encoding="utf-8")
    assert f"1/1 dry-run {scenario.case_name()}" in status
    assert status.rstrip().endswith("1/1 done")
