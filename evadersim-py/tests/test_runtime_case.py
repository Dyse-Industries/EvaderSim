"""Scenario preparation, procedure goals, sweep builder counts, and status logs."""

from __future__ import annotations

import json
import os
from pathlib import Path

import pytest

from evader_py.scenario import SWEEP_TERRAINS, Scenario
from evader_py.terrain import load_terrain_params
from evadersim_py import cli
from evadersim_py.paths import SimPaths, assets_dir
from evadersim_py.scenario_orchestrator import (
    build_sweep_scenarios,
    format_verdict,
    prepare_scenario,
    procedure_status,
    run_sweep,
)
from evadersim_py.scenario_runner import ordered_goals


def _drive_points(scenario: Scenario) -> int:
    drive = next(goal for goal in scenario.goals if goal["name"] == "drive_path")
    return len(drive["content"]["trajectory"])


def test_terrain_names_select_a_world_and_a_parameter_file() -> None:
    """Every sweep terrain is offered, its world is named after it, and its file loads."""
    assert set(SWEEP_TERRAINS) <= set(cli.terrain_names())
    for name in cli.terrain_names():
        sdf = (assets_dir() / "worlds" / f"{name}.sdf").read_text(encoding="utf-8")
        assert f'<world name="{name}">' in sdf
        assert load_terrain_params(name).name == name


def test_terrain_without_a_world_is_refused() -> None:
    """``slope`` has a parameter file and no world, so the CLI does not accept it."""
    with pytest.raises(SystemExit):
        cli.build_parser().parse_args(["sim", "--terrain", "slope"])


def test_prepare_scenario_takes_any_named_scenario(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """A scenario name outside the built-in procedures runs. An empty name is refused."""
    monkeypatch.setattr(os, "environ", os.environ.copy())
    env = prepare_scenario(tmp_path, Scenario(name="custom_bt", terrain="flat"))
    assert env["EVADER_PROC_ID"] == "custom_bt"
    with pytest.raises(ValueError):
        prepare_scenario(tmp_path, Scenario(name=" ", terrain="flat"))


def test_sim_presets_export_env_and_default_clears_them(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Heavy, terrain, and lighting land in the scenario. Altitude is not an input."""
    for key in (
        "EVADER_RUN_ID",
        "EVADER_QUAD_MODEL",
        "EVADER_WORLD_LIGHTING",
        "EVADER_ROVER_MODEL",
        "EVADER_TERRAIN",
    ):
        monkeypatch.delenv(key, raising=False)
    monkeypatch.setenv("EVADER_QUAD_MODEL", "other_quad")
    parser = cli.build_parser()
    preset = cli._scenario_from_args(
        parser.parse_args(["sim", "--heavy", "--terrain", "offroad", "--lighting", "cave"]),
        "sim",
    )
    env = prepare_scenario(tmp_path, preset)
    assert env["EVADER_ROVER_MODEL"] == "rover_heavy"
    assert env["EVADER_TERRAIN"] == "offroad"
    assert env["EVADER_QUAD_MODEL"] == "quad"
    assert env["EVADER_WORLD_LIGHTING"] == "cave"
    saved = json.loads(
        (tmp_path / "runs" / env["EVADER_RUN_ID"] / "scenario.json").read_text(encoding="utf-8")
    )
    assert saved["rover"] == "rover_heavy"
    assert saved["terrain"] == "offroad"
    assert saved["lighting"] == "cave"
    assert "quad_alt_setpoint_track" not in saved
    assert "quad_alt_setpoint_coast" not in saved
    launch = cli._scenario_from_args(parser.parse_args(["validate", "launch"]), "launch")
    assert launch.goals[0]["content"]["z"] == 2.0

    monkeypatch.delenv("EVADER_RUN_ID", raising=False)
    prepare_scenario(tmp_path, cli._scenario_from_args(parser.parse_args(["sim"]), "sim"))
    assert "EVADER_WORLD_LIGHTING" not in os.environ


def test_dispatch_keeps_every_goal_in_timestamp_order() -> None:
    """Follow and drive do not drop a later hover, and equal timestamps keep list order."""
    goals = ordered_goals(
        (
            {"name": "follow", "timestamp": 0.0, "content": {}},
            {"name": "hover_at", "timestamp": 5.0, "content": {}},
            {"name": "drive_path", "timestamp": 0.0, "content": {}},
        )
    )
    assert [goal["name"] for goal in goals] == ["follow", "drive_path", "hover_at"]


def test_procedure_scenarios_name_their_goals() -> None:
    """Smoke, launch, latch, and track are separate scenarios with their own goals."""
    parser = cli.build_parser()
    expected = {
        "smoke": ["link"],
        "launch": ["hover_at"],
        "latch": [
            "set_latch",
            "drive_path",
            "hover_at",
            "set_latch",
            "set_latch",
            "hover_at",
            "drive_path",
            "set_latch",
            "cancel",
        ],
        "track": ["follow", "drive_path"],
    }
    for name, goals in expected.items():
        scenario = cli._scenario_from_args(parser.parse_args(["validate", name]), name)
        assert scenario.name == name
        assert [goal["name"] for goal in scenario.goals] == goals

    track = cli._scenario_from_args(
        parser.parse_args(["validate", "track", "--lighting", "ultra-bright"]),
        "track",
    )
    assert track.lighting == "ultra-bright"
    assert [goal["name"] for goal in track.goals] == ["follow", "drive_path"]

    latch = cli._scenario_from_args(parser.parse_args(["validate", "latch"]), "latch")
    expects = [goal["content"].get("expect") for goal in latch.goals]
    assert expects == [None, "reject", "accept", None, None, "reject", "accept", None, None]
    assert latch.goals[4]["content"]["expect_phase"] == "idle"
    assert latch.goals[6]["content"]["until"] == "accept"
    assert latch.goals[8]["content"]["goal"] == "drive"


_NARROWED_OVERNIGHT = [
    "sweep",
    "--shapes",
    "rectangle",
    "asterisk",
    "--sizes",
    "small",
    "--speeds",
    "slow",
    "--overnight",
]


def test_sweep_builder_counts() -> None:
    """The builder returns one scenario per rover, terrain, shape, size, speed, and seed."""
    parser = cli.build_parser()
    default = build_sweep_scenarios(parser.parse_args(["sweep"]))
    assert len(default) == 1 * 1 * 4 * 3 * 3 * 1

    overnight = build_sweep_scenarios(parser.parse_args(["sweep", "--overnight"]))
    assert len(overnight) == 2 * 2 * 4 * 3 * 3 * 1

    narrowed = build_sweep_scenarios(parser.parse_args(_NARROWED_OVERNIGHT))
    assert len(narrowed) == 2 * 2 * 2 * 1 * 1
    assert {case.name for case in narrowed} == {"track"}
    # Terrains, then rovers, then paths. Rectangle has 4 points; asterisk has 12.
    assert [(case.rover, case.terrain, _drive_points(case)) for case in narrowed] == [
        (rover, terrain, points)
        for terrain in ("flat", "offroad")
        for rover in ("rover", "rover_heavy")
        for points in (4, 12)
    ]


def test_sweep_dry_run_writes_status_for_every_case(tmp_path: Path) -> None:
    """A dry-run records each built scenario in sweep.status and does not start compose."""
    scenarios = build_sweep_scenarios(cli.build_parser().parse_args(_NARROWED_OVERNIGHT))
    results_dir = tmp_path / "results"
    paths = SimPaths(tmp_path / "compose", results_dir, tmp_path)
    assert run_sweep(paths, scenarios, dry_run=True) == 0
    status = (results_dir / "sweep.status").read_text(encoding="utf-8")
    dry_lines = [line for line in status.splitlines() if " dry-run " in line]
    assert dry_lines == [
        f"{index}/8 dry-run {scenario.case_name()}"
        for index, scenario in enumerate(scenarios, start=1)
    ]
    assert " inadmissible " not in status
    assert status.rstrip().endswith("8/8 done")


def test_prepare_scenario_writes_a_run_directory(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Each prepare writes scenario.json under sim/runs/<id> and records the sweep path."""
    for key in (
        "EVADER_RUN_ID",
        "EVADER_WORLD_LIGHTING",
    ):
        monkeypatch.delenv(key, raising=False)

    base = Scenario(
        name="track",
        terrain="flat",
        pose={"n": 5.0, "e": 2.0, "yaw_deg": 90.0},
        rover="rover",
        goals=(
            {"name": "follow", "timestamp": 0.0, "content": {}},
            {"name": "drive_leg", "timestamp": 0.0, "content": {}},
        ),
        lighting="",
    )
    results_dir = tmp_path / "results"
    env = prepare_scenario(results_dir, base)
    assert env["EVADER_ROVER_NORTH"] == "5"
    assert env["EVADER_ROVER_MODEL"] == "rover"
    assert env["EVADER_PROC_ID"] == "track"
    assert os.environ["EVADER_ROVER_NORTH"] == "5"
    run_dir = results_dir / "runs" / env["EVADER_RUN_ID"]
    assert (run_dir / "scenario.json").is_file()
    assert not (run_dir / "companion").exists()
    assert (results_dir / ".last_run").is_file()

    heavy = Scenario(
        name="track",
        terrain="offroad",
        pose={"n": 4.0, "e": -1.5, "yaw_deg": 45.0},
        rover="rover_heavy",
        goals=(
            {"name": "follow", "timestamp": 0.0, "content": {}},
            {
                "name": "drive_path",
                "timestamp": 0.0,
                "content": {"shape": "asterisk", "size_m": 8.0, "speed_mps": 1.5, "seed": 2},
            },
        ),
        lighting="cave",
    )
    heavy_env = prepare_scenario(results_dir, heavy)
    assert heavy_env["EVADER_RUN_ID"] != env["EVADER_RUN_ID"]
    assert heavy_env["EVADER_QUAD_MODEL"] == "quad"
    assert heavy_env["EVADER_WORLD_LIGHTING"] == "cave"
    assert heavy_env["EVADER_BAG_DIR"] == f"/sim/runs/{heavy_env['EVADER_RUN_ID']}"
    last_run = (results_dir / ".last_run").read_text(encoding="utf-8")
    assert "STAMP=" not in last_run

    saved = json.loads(
        (results_dir / "runs" / heavy_env["EVADER_RUN_ID"] / "scenario.json").read_text(
            encoding="utf-8"
        )
    )
    assert saved["name"] == "track"
    assert saved["lighting"] == "cave"
    assert [g["name"] for g in saved["goals"]] == ["follow", "drive_path"]
    assert not (results_dir / "runs" / heavy_env["EVADER_RUN_ID"] / "companion").exists()


def test_format_verdict_is_json_after_compose() -> None:
    """PASS, FAIL, and ERROR name the procedure, the stop, and the run file."""
    fail = json.loads(
        format_verdict(
            "latch",
            3,
            {"stage": "uav_not_ready", "stopped_at": "uav_not_ready", "status_code": 3},
            "results/latch/case/run.json",
        )
    )
    assert fail == {
        "verdict": "FAIL",
        "test": "latch",
        "stopped_at": "uav_not_ready",
        "status_code": 3,
        "run": "results/latch/case/run.json",
    }

    passed = json.loads(
        format_verdict(
            "smoke",
            0,
            {"stage": "done", "status_code": 0},
            "results/smoke/case/run.json",
        )
    )
    assert passed == {
        "verdict": "PASS",
        "test": "smoke",
        "stage": "done",
        "status_code": 0,
        "run": "results/smoke/case/run.json",
    }

    missing = json.loads(
        format_verdict("track", 3, None, "results/track/case/run.json", compose_code=1)
    )
    assert missing["verdict"] == "ERROR"
    assert missing["test"] == "track"
    assert missing["error"] == "run.json missing"
    assert missing["compose_exit"] == 1

    crashed = json.loads(
        format_verdict(
            "track",
            3,
            {
                "stage": "drive",
                "stopped_at": "drive",
                "error": "RuntimeError('boom')",
                "status_code": 3,
            },
            "results/track/case/run.json",
        )
    )
    assert crashed["verdict"] == "ERROR"
    assert crashed["stopped_at"] == "drive"
    assert crashed["error"] == "RuntimeError('boom')"
    assert "stage" not in crashed


def test_procedure_status_reads_run_json(tmp_path: Path) -> None:
    """Host status comes from run.json status_code, not the container exit."""
    results_dir = tmp_path / "results"
    run_dir = results_dir / "runs" / "case"
    run_dir.mkdir(parents=True)
    assert procedure_status(results_dir, "case") == 3

    (run_dir / "run.json").write_text(
        json.dumps({"stage": "done", "status_code": 0}) + "\n", encoding="utf-8"
    )
    assert procedure_status(results_dir, "case") == 0

    (run_dir / "run.json").write_text(
        json.dumps({"stage": "aborted", "stopped_at": "aborted", "status_code": 3}) + "\n",
        encoding="utf-8",
    )
    assert procedure_status(results_dir, "case") == 3

    (run_dir / "run.json").write_text(
        json.dumps({"stage": "done", "rtf_fail": True}) + "\n", encoding="utf-8"
    )
    assert procedure_status(results_dir, "case") == 3

    (run_dir / "run.json").write_text(json.dumps({"step": "done"}) + "\n", encoding="utf-8")
    assert procedure_status(results_dir, "case") == 0


def test_runner_refuses_a_missing_run_id(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """The runner exits when the run id is unset."""
    from evadersim_py.scenario_runner import main

    monkeypatch.chdir(tmp_path)
    monkeypatch.delenv("EVADER_RUN_ID", raising=False)
    with pytest.raises(SystemExit):
        main()
