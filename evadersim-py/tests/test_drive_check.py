"""Scenario drives are checked with the same ENU samples the runner sends."""

from __future__ import annotations

import json
import math
from pathlib import Path

import pytest

from evader_py.goals import SWEEP_SIZES, SWEEP_SPEEDS, GoalBuilder
from evader_py.scenario import Scenario
from evadersim_py.drive_check import drive_fault
from evadersim_py.paths import SimPaths
from evadersim_py.scenario_orchestrator import run_test

POSE = {"n": 3.0, "e": 0.0, "yaw_deg": 0.0}


def _fault(shape: str, size: str, speed: str, seed: int, yaw: float) -> str | None:
    pose = {"n": 3.0, "e": 0.0, "yaw_deg": yaw}
    goals = GoalBuilder.guidance(shape, size, speed, pose=pose, seed=seed)
    content = next(goal["content"] for goal in goals if goal["name"] == "drive_path")
    return drive_fault(pose, content)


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


@pytest.mark.parametrize(
    ("trajectory", "reason"),
    [
        ([[7.0, 0.0, -1.0]], "positive"),
        ([[7.0, 0.0, math.nan]], "finite"),
        ([[math.inf, 0.0, 1.0]], "finite"),
        ([[3.0, 0.0, 1.0]], "away from the spawn"),
    ],
)
def test_bad_samples_are_refused(trajectory: list[list[float]], reason: str) -> None:
    """A bad speed, a bad position, or a path that stays at the spawn is refused."""
    fault = drive_fault(POSE, {"trajectory": trajectory})
    assert fault is not None and reason in fault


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
        terrain="flat",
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
