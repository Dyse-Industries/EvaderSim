"""Scenario preparation, procedure goals, sweep builder counts, and status logs."""

from __future__ import annotations

import json
import os
from pathlib import Path

import pytest

from evader_py.scenario import Scenario
from evadersim_py import cli
from evadersim_py.scenario_orchestrator import (
    build_sweep_scenarios,
    format_verdict,
    prepare_scenario,
    procedure_status,
    run_sweep,
)
from evadersim_py.scenario_runner import ordered_goals


def _make_sim_dir(tmp_path: Path) -> Path:
    (tmp_path / "compose.yaml").write_text("services: {}\n", encoding="utf-8")
    worlds = tmp_path / "assets" / "worlds"
    worlds.mkdir(parents=True)
    (worlds / "air_ground.sdf").write_text(
        '<sdf><world name="air_ground"/></sdf>', encoding="utf-8"
    )
    (worlds / "offroad_drive.sdf").write_text(
        '<sdf><world name="offroad_drive"/></sdf>', encoding="utf-8"
    )
    (worlds / "bad_name.sdf").write_text('<sdf><world name="other"/></sdf>', encoding="utf-8")
    return tmp_path


def _drive_points(scenario: Scenario) -> int:
    drive = next(goal for goal in scenario.goals if goal["name"] == "drive_path")
    return len(drive["content"]["trajectory"])


def test_resolve_world_rejects_mismatched_stem(tmp_path: Path) -> None:
    """World SDF name must match its file stem."""
    sim_dir = _make_sim_dir(tmp_path)
    with pytest.raises(SystemExit) as exc:
        cli._resolve_world(sim_dir, "assets/worlds/bad_name.sdf")
    assert exc.value.code == 2


def test_prepare_scenario_takes_any_named_scenario(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """A scenario name outside the built-in procedures runs. An empty name is refused."""
    sim_dir = _make_sim_dir(tmp_path)
    monkeypatch.setattr(os, "environ", os.environ.copy())
    env = prepare_scenario(sim_dir, Scenario(name="custom_bt", world="air_ground"))
    assert env["EVADER_ORCHESTRATOR_PROC_ID"] == "custom_bt"
    with pytest.raises(ValueError):
        prepare_scenario(sim_dir, Scenario(name=" ", world="air_ground"))


def test_sim_presets_export_env_and_default_clears_them(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Heavy, off-road, and lighting land in the scenario. Altitude is not an input."""
    sim_dir = _make_sim_dir(tmp_path)
    for key in (
        "EVADER_ORCHESTRATOR_RUN_ID",
        "EVADER_ORCHESTRATOR_QUAD_ALT_M",
        "EVADER_ORCHESTRATOR_QUAD_ALT_COAST_M",
        "EVADER_ORCHESTRATOR_QUAD_MODEL",
        "EVADER_ORCHESTRATOR_WORLD_LIGHTING",
        "EVADER_ORCHESTRATOR_ROVER_MODEL",
        "EVADER_ORCHESTRATOR_WORLD_NAME",
        "QUAD_ALT_M",
        "QUAD_ALT_COAST_M",
        "WORLD_LIGHTING",
        "ROVER_MODEL",
        "WORLD_NAME",
        "STAMP",
    ):
        monkeypatch.delenv(key, raising=False)
    monkeypatch.setenv("EVADER_ORCHESTRATOR_QUAD_MODEL", "other_quad")
    parser = cli.build_parser()
    preset = cli._scenario_from_args(
        sim_dir,
        parser.parse_args(["sim", "--heavy", "--off-road", "--lighting", "cave"]),
        "sim",
    )
    env = prepare_scenario(sim_dir, preset)
    assert env["EVADER_ORCHESTRATOR_ROVER_MODEL"] == "evadersim_rover_heavy"
    assert env["EVADER_ORCHESTRATOR_WORLD_NAME"] == "offroad_drive"
    assert env["EVADER_ORCHESTRATOR_QUAD_MODEL"] == "evadersim_quad"
    assert "EVADER_ORCHESTRATOR_QUAD_ALT_M" not in env
    assert "EVADER_ORCHESTRATOR_QUAD_ALT_COAST_M" not in env
    assert env["EVADER_ORCHESTRATOR_WORLD_LIGHTING"] == "cave"
    assert "STAMP" not in env and "ROVER_MODEL" not in env and "WORLD_NAME" not in env
    saved = json.loads(
        (
            sim_dir / "results" / "runs" / env["EVADER_ORCHESTRATOR_RUN_ID"] / "scenario.json"
        ).read_text(encoding="utf-8")
    )
    assert saved["rover"] == "evadersim_rover_heavy"
    assert saved["world"] == "offroad_drive"
    assert saved["lighting"] == "cave"
    assert "quad_alt_setpoint_track" not in saved
    assert "quad_alt_setpoint_coast" not in saved
    launch = cli._scenario_from_args(sim_dir, parser.parse_args(["validate", "launch"]), "launch")
    assert launch.goals[0]["content"]["z"] == 2.0

    monkeypatch.delenv("EVADER_ORCHESTRATOR_RUN_ID", raising=False)
    monkeypatch.setenv("EVADER_ORCHESTRATOR_QUAD_ALT_M", "14.0")
    monkeypatch.setenv("EVADER_ORCHESTRATOR_SWEEP_SHAPE", "asterisk")
    prepare_scenario(sim_dir, cli._scenario_from_args(sim_dir, parser.parse_args(["sim"]), "sim"))
    assert "EVADER_ORCHESTRATOR_QUAD_ALT_M" not in os.environ
    assert "EVADER_ORCHESTRATOR_QUAD_ALT_COAST_M" not in os.environ
    assert "EVADER_ORCHESTRATOR_SWEEP_SHAPE" not in os.environ
    assert "EVADER_ORCHESTRATOR_WORLD_LIGHTING" not in os.environ
    assert "QUAD_ALT_M" not in os.environ
    assert "STAMP" not in os.environ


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


def test_procedure_scenarios_name_their_goals(tmp_path: Path) -> None:
    """Smoke, launch, latch, and track are separate scenarios with their own goals."""
    sim_dir = _make_sim_dir(tmp_path)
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
        scenario = cli._scenario_from_args(sim_dir, parser.parse_args(["validate", name]), name)
        assert scenario.name == name
        assert [goal["name"] for goal in scenario.goals] == goals

    track = cli._scenario_from_args(
        sim_dir,
        parser.parse_args(["validate", "track", "--lighting", "ultra-bright"]),
        "track",
    )
    assert track.lighting == "ultra-bright"
    assert [goal["name"] for goal in track.goals] == ["follow", "drive_path"]

    latch = cli._scenario_from_args(sim_dir, parser.parse_args(["validate", "latch"]), "latch")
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
    """The builder returns one scenario per rover, world, shape, size, speed, and seed."""
    parser = cli.build_parser()
    default = build_sweep_scenarios(parser.parse_args(["sweep"]))
    assert len(default) == 1 * 1 * 4 * 3 * 3 * 1

    overnight = build_sweep_scenarios(parser.parse_args(["sweep", "--overnight"]))
    assert len(overnight) == 2 * 2 * 4 * 3 * 3 * 1

    narrowed = build_sweep_scenarios(parser.parse_args(_NARROWED_OVERNIGHT))
    assert len(narrowed) == 2 * 2 * 2 * 1 * 1
    assert {case.name for case in narrowed} == {"track"}
    # Worlds, then rovers, then paths. Rectangle has 4 points; asterisk has 12.
    assert [(case.rover, case.world, _drive_points(case)) for case in narrowed] == [
        (rover, world, points)
        for world in ("air_ground", "offroad_drive")
        for rover in ("evadersim_rover", "evadersim_rover_heavy")
        for points in (4, 12)
    ]


def test_sweep_dry_run_writes_status_for_every_case(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """A dry-run records each built scenario in sweep.status and does not start compose."""
    monkeypatch.delenv("STAMP", raising=False)
    scenarios = build_sweep_scenarios(cli.build_parser().parse_args(_NARROWED_OVERNIGHT))
    assert run_sweep(tmp_path, scenarios, dry_run=True) == 0
    status = (tmp_path / "results" / "sweep.status").read_text(encoding="utf-8")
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
    """Each prepare writes scenario.json under results/runs/<id> and records the sweep path."""
    for key in (
        "STAMP",
        "CASE",
        "TEST",
        "RUN",
        "EVADER_ORCHESTRATOR_RUN_ID",
        "EVADER_ORCHESTRATOR_QUAD_ALT_M",
        "EVADER_ORCHESTRATOR_QUAD_ALT_COAST_M",
        "EVADER_ORCHESTRATOR_WORLD_LIGHTING",
        "EVADER_ORCHESTRATOR_SWEEP_SHAPE",
        "QUAD_ALT_M",
        "WORLD_LIGHTING",
        "SWEEP_SHAPE",
    ):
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
    assert env["EVADER_ORCHESTRATOR_ROVER_NORTH"] == "5"
    assert env["EVADER_ORCHESTRATOR_ROVER_MODEL"] == "evadersim_rover"
    assert env["EVADER_ORCHESTRATOR_PROC_ID"] == "track"
    assert "STAMP" not in env and "CASE" not in env and "TEST" not in env and "RUN" not in env
    assert "ROVER_NORTH" not in env and "ROVER_MODEL" not in env
    assert os.environ["EVADER_ORCHESTRATOR_ROVER_NORTH"] == "5"
    assert "STAMP" not in os.environ
    run_dir = tmp_path / "results" / "runs" / env["EVADER_ORCHESTRATOR_RUN_ID"]
    assert (run_dir / "scenario.json").is_file()
    assert not (run_dir / "companion").exists()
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
        lighting="cave",
    )
    heavy_env = prepare_scenario(tmp_path, heavy)
    assert heavy_env["EVADER_ORCHESTRATOR_RUN_ID"] != env["EVADER_ORCHESTRATOR_RUN_ID"]
    assert heavy_env["EVADER_ORCHESTRATOR_QUAD_MODEL"] == "evadersim_quad"
    assert "EVADER_ORCHESTRATOR_QUAD_ALT_M" not in heavy_env
    assert "EVADER_ORCHESTRATOR_QUAD_ALT_COAST_M" not in heavy_env
    assert "EVADER_ORCHESTRATOR_SWEEP_SHAPE" not in heavy_env
    assert heavy_env["EVADER_ORCHESTRATOR_WORLD_LIGHTING"] == "cave"
    assert (
        heavy_env["EVADER_ORCHESTRATOR_BAG_DIR"]
        == f"/sim/results/runs/{heavy_env['EVADER_ORCHESTRATOR_RUN_ID']}"
    )
    assert "STAMP" not in heavy_env and "BAG_DIR" not in heavy_env
    last_run = (tmp_path / "results" / ".last_run").read_text(encoding="utf-8")
    assert "STAMP=" not in last_run

    saved = json.loads(
        (
            tmp_path
            / "results"
            / "runs"
            / heavy_env["EVADER_ORCHESTRATOR_RUN_ID"]
            / "scenario.json"
        ).read_text(encoding="utf-8")
    )
    assert saved["name"] == "track"
    assert saved["lighting"] == "cave"
    assert [g["name"] for g in saved["goals"]] == ["follow", "drive_path"]
    assert not (
        tmp_path / "results" / "runs" / heavy_env["EVADER_ORCHESTRATOR_RUN_ID"] / "companion"
    ).exists()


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
    run_dir = tmp_path / "results" / "runs" / "case"
    run_dir.mkdir(parents=True)
    assert procedure_status(tmp_path, "case") == 3

    (run_dir / "run.json").write_text(
        json.dumps({"stage": "done", "status_code": 0}) + "\n", encoding="utf-8"
    )
    assert procedure_status(tmp_path, "case") == 0

    (run_dir / "run.json").write_text(
        json.dumps({"stage": "aborted", "stopped_at": "aborted", "status_code": 3}) + "\n",
        encoding="utf-8",
    )
    assert procedure_status(tmp_path, "case") == 3

    (run_dir / "run.json").write_text(
        json.dumps({"stage": "done", "rtf_fail": True}) + "\n", encoding="utf-8"
    )
    assert procedure_status(tmp_path, "case") == 3

    (run_dir / "run.json").write_text(json.dumps({"step": "done"}) + "\n", encoding="utf-8")
    assert procedure_status(tmp_path, "case") == 0


def test_each_scenario_gets_a_new_run_id(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """Two prepares are two directories, and the process env names the second one."""
    for key in ("EVADER_ORCHESTRATOR_RUN_ID", "CASE", "TEST", "RUN", "STAMP"):
        monkeypatch.delenv(key, raising=False)
    first = Scenario(name="track", world="air_ground", rover="evadersim_rover")
    second = Scenario(name="launch", world="air_ground", rover="evadersim_rover")
    env1 = prepare_scenario(tmp_path, first)
    env2 = prepare_scenario(tmp_path, second)
    id1 = env1["EVADER_ORCHESTRATOR_RUN_ID"]
    id2 = env2["EVADER_ORCHESTRATOR_RUN_ID"]
    assert id1 != id2
    assert os.environ["EVADER_ORCHESTRATOR_RUN_ID"] == id2
    assert "RUN" not in env1 and "RUN" not in env2
    for env in (env1, env2):
        run_dir = tmp_path / "results" / "runs" / env["EVADER_ORCHESTRATOR_RUN_ID"]
        assert (run_dir / "scenario.json").is_file()
        assert not (run_dir / "companion").exists()
        assert (
            env["EVADER_ORCHESTRATOR_BAG_DIR"]
            == f"/sim/results/runs/{env['EVADER_ORCHESTRATOR_RUN_ID']}"
        )
        assert "STAMP" not in env and "BAG_DIR" not in env


def test_runner_refuses_a_missing_run_id(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """The runner exits before creating a results directory when the run id is unset."""
    from evadersim_py.scenario_runner import main

    monkeypatch.chdir(tmp_path)
    monkeypatch.delenv("EVADER_ORCHESTRATOR_RUN_ID", raising=False)
    with pytest.raises(SystemExit):
        main()
    assert not (tmp_path / "results" / "track").exists()
    assert not (tmp_path / "results" / "sim" / "session").exists()


def test_build_test_images_skips_duplicate_test_service(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Building test images builds sim and companion once and does not rebuild test."""
    import evadersim_py.scenario_orchestrator as orch

    calls: list[list[str]] = []
    monkeypatch.setattr(orch.subprocess, "run", lambda argv, **_kw: calls.append(list(argv)))
    orch.build_test_images(tmp_path, no_cache=True)
    assert [cmd[-1] for cmd in calls] == ["sim", "companion"]
    assert all("--no-cache" in cmd for cmd in calls)
