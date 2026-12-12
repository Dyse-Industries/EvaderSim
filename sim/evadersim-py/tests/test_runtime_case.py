"""Unit checks for host-side Scenario preparation and procedure status."""

from __future__ import annotations

import json
import os
from pathlib import Path

import pytest

from evader_py.scenario import Scenario
from evadersim_py.scenario_orchestrator import prepare_scenario, procedure_status


def test_prepare_scenario_derives_case_and_writes_json(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """CASE names follow pose/model defaults, and scenario.json records the full spec."""
    for key in ("STAMP", "CASE", "QUAD_ALT_M", "WORLD_LIGHTING", "SWEEP_SHAPE"):
        monkeypatch.delenv(key, raising=False)

    base = Scenario(
        name="track",
        world="air_ground",
        pose={"n": 5.0, "e": 2.0, "yaw_deg": 90.0},
        rover="evadersim_rover",
        goals=(
            {"name": "follow", "timestamp": 0.0, "content": {}},
            {"name": "drive_leg", "timestamp": 0.0, "content": {}},
        ),
        lighting="",
    )
    env = prepare_scenario(tmp_path, base)
    assert env["ROVER_NORTH"] == "5"
    assert env["ROVER_MODEL"] == "evadersim_rover"
    assert env["CASE"] == "air_ground__n5_e2_h90"
    assert os.environ["ROVER_NORTH"] == "5"
    assert (tmp_path / "results" / ".last_run").is_file()

    heavy = Scenario(
        name="track",
        world="offroad_drive",
        pose={"n": 4.0, "e": -1.5, "yaw_deg": 45.0},
        rover="evadersim_rover_heavy",
        goals=(
            {"name": "follow", "timestamp": 0.0, "content": {}},
            {
                "name": "drive_path",
                "timestamp": 0.0,
                "content": {"shape": "asterisk", "size_m": 8.0, "speed_mps": 1.5, "seed": 2},
            },
        ),
        quad_alt_setpoint_track=14.0,
        lighting="cave",
    )
    monkeypatch.delenv("CASE", raising=False)
    heavy_env = prepare_scenario(tmp_path, heavy)
    assert heavy_env["CASE"] == "offroad_drive__n4_e-1.5_h45__evadersim_rover_heavy"
    assert heavy_env["QUAD_ALT_M"] == "14.0"
    assert heavy_env["WORLD_LIGHTING"] == "cave"
    assert heavy_env["SWEEP_SHAPE"] == "asterisk"

    saved = json.loads(
        (tmp_path / "results" / "track" / heavy_env["CASE"] / "scenario.json").read_text(
            encoding="utf-8"
        )
    )
    assert saved["name"] == "track"
    assert saved["lighting"] == "cave"
    assert saved["quad_alt_setpoint_track"] == 14.0
    assert [g["name"] for g in saved["goals"]] == ["follow", "drive_path"]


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
