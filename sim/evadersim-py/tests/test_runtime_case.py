"""Unit checks for host-side test case env preparation."""

from __future__ import annotations

import json
import os
from pathlib import Path

import pytest

from evadersim_py.runtime import prepare_test_case, procedure_status


def test_prepare_test_case_uses_rover_pose(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """CASE names follow ROVER_* (not legacy CAR_*)."""
    for key in (
        "TEST",
        "CASE",
        "STAMP",
        "ROVER_NORTH",
        "ROVER_EAST",
        "ROVER_HEADING",
        "ROVER_MODEL",
        "WORLD_FILE",
        "WORLD_NAME",
        "RC_FILE",
        "BATTERY_LOW_FRACTION",
        "MISSION",
        "FOLLOW_DURATION_S",
    ):
        monkeypatch.delenv(key, raising=False)

    (tmp_path / "compose.yaml").write_text("services: {}\n")
    env = prepare_test_case(
        tmp_path,
        "track",
        rover_north="5",
        rover_east="2",
        rover_heading="90",
        world_name="air_ground",
        world_file="/sim/assets/worlds/air_ground.sdf",
    )
    assert env["ROVER_NORTH"] == "5"
    assert env["ROVER_MODEL"] == "evadersim_rover"
    assert env["CASE"] == "air_ground__n5_e2_h90"
    assert os.environ["ROVER_NORTH"] == "5"
    assert (tmp_path / "results" / ".last_run").is_file()

    monkeypatch.setenv("ROVER_MODEL", "evadersim_rover_heavy")
    monkeypatch.delenv("CASE", raising=False)
    heavy = prepare_test_case(
        tmp_path,
        "track",
        rover_north="5",
        rover_east="2",
        rover_heading="90",
        world_name="air_ground",
        world_file="/sim/assets/worlds/air_ground.sdf",
    )
    assert heavy["ROVER_MODEL"] == "evadersim_rover_heavy"
    assert heavy["CASE"] == "air_ground__n5_e2_h90__evadersim_rover_heavy"


def test_procedure_status_reads_run_json(tmp_path: Path) -> None:
    """Host status comes from run.json status_code, not the container exit."""
    run_dir = tmp_path / "results" / "track" / "case"
    run_dir.mkdir(parents=True)
    assert procedure_status(tmp_path, "track", "case") == 3

    (run_dir / "run.json").write_text(
        json.dumps({"step": "done", "status_code": 0}) + "\n", encoding="utf-8"
    )
    assert procedure_status(tmp_path, "track", "case") == 0

    (run_dir / "run.json").write_text(
        json.dumps({"step": "aborted", "stopped_at": "aborted", "status_code": 3}) + "\n",
        encoding="utf-8",
    )
    assert procedure_status(tmp_path, "track", "case") == 3

    (run_dir / "run.json").write_text(
        json.dumps({"step": "done", "rtf_fail": True}) + "\n", encoding="utf-8"
    )
    assert procedure_status(tmp_path, "track", "case") == 3
