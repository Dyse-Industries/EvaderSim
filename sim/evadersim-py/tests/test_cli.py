"""Tests for the evadersim CLI parser, sweep grid, and compose invariants."""

from __future__ import annotations

from pathlib import Path

import pytest
import yaml

from evadersim_py import cli
from evadersim_py import scenario_orchestrator as runtime

SIM_DIR = Path(__file__).resolve().parents[2]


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


@pytest.mark.parametrize(
    "argv",
    [
        ["--help"],
        ["build", "--help"],
        ["sim", "--help"],
        ["log", "--help"],
        ["validate", "--help"],
        ["extract", "--help"],
        ["sweep", "--help"],
        ["attach", "--help"],
        ["rqt", "--help"],
        ["play", "--help"],
        ["notebook", "--help"],
        ["stop", "--help"],
        ["down", "--help"],
    ],
)
def test_help_exits_zero(argv: list[str]) -> None:
    """Every subcommand prints help and exits 0."""
    with pytest.raises(SystemExit) as exc:
        cli.main(argv)
    assert exc.value.code == 0


def test_sim_rejects_unknown_flag(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """Unknown sim flags fail with argparse exit code 2."""
    sim_dir = _make_sim_dir(tmp_path)
    monkeypatch.setenv("EVADERSIM_SIM_DIR", str(sim_dir))
    with pytest.raises(SystemExit) as exc:
        cli.main(["sim", "--not-a-flag"])
    assert exc.value.code == 2


@pytest.mark.parametrize(
    "argv",
    [["sim", "--alt", "0"], ["sim", "--rc", "sticks.toml"], ["sweep", "--alts", "12"]],
)
def test_removed_flags_are_rejected(
    argv: list[str], tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Altitude and RC flags are not launch arguments."""
    sim_dir = _make_sim_dir(tmp_path)
    monkeypatch.setenv("EVADERSIM_SIM_DIR", str(sim_dir))
    with pytest.raises(SystemExit) as exc:
        cli.main(argv)
    assert exc.value.code == 2


def test_sweep_build_cases_pins_and_shuffle() -> None:
    """Quick-start flags pin constant columns and --shuffle reorders deterministically."""
    parser = cli.build_parser()
    ns = parser.parse_args(["sweep", "--heavy", "--off-road", "--lighting", "cave", "--seeds", "2"])
    cases = cli.build_sweep_scenarios(ns)
    assert len(cases) == 3 * 3 * 3 * 2
    assert {c.rover for c in cases} == {"evadersim_rover_heavy"}
    assert {c.world for c in cases} == {"offroad_drive"}
    assert {c.quad_alt_setpoint_track for c in cases} == {0.0}
    assert {c.quad_alt_setpoint_coast for c in cases} == {0.0}
    assert {c.lighting for c in cases} == {"cave"}

    ns_shuf = parser.parse_args(
        ["sweep", "--heavy", "--off-road", "--shuffle", "--shuffle-seed", "42"]
    )
    shuffled = cli.build_sweep_scenarios(ns_shuf)
    assert len(shuffled) == 27
    assert shuffled != cli.build_sweep_scenarios(
        parser.parse_args(["sweep", "--heavy", "--off-road"])
    )


def test_sweep_case_name_includes_the_path_and_lighting() -> None:
    """Sweep case names name the path. A zero altitude is omitted. Lighting stays."""
    parser = cli.build_parser()
    base = cli.build_sweep_scenarios(
        parser.parse_args(
            ["sweep", "--shapes", "rectangle", "--sizes", "medium", "--speeds", "nominal"]
        )
    )[0]
    assert "air_ground" in base.case_name()
    assert base.quad_alt_setpoint_track == 0.0
    assert base.quad_alt_setpoint_coast == 0.0
    assert "alt" not in base.case_name()
    assert "rectangle_medium_nominal" in base.case_name()
    varied = cli.build_sweep_scenarios(
        parser.parse_args(
            [
                "sweep",
                "--shapes",
                "rectangle",
                "--sizes",
                "medium",
                "--speeds",
                "nominal",
                "--lighting",
                "ultra-bright",
            ]
        )
    )[0]
    assert "alt" not in varied.case_name()
    assert varied.quad_alt_setpoint_track == 0.0
    assert "ultra-bright" in varied.case_name()


def test_old_scenario_file_still_loads_altitude_keys() -> None:
    """An old file's altitude keys load. A new sweep does not write them into the name."""
    from evader_py.scenario import Scenario

    loaded = Scenario.from_json(
        {"name": "track", "quad_alt_m": 14.0, "quad_alt_setpoint_coast": 18.0}
    )
    assert loaded.quad_alt_setpoint_track == 14.0
    assert loaded.quad_alt_setpoint_coast == 18.0
    assert "alt14c18" in loaded.case_name()


def test_sweep_worlds_exist() -> None:
    """Every sweep world has a file whose world name is its stem."""
    from evadersim_py.paths import assets_dir

    for world in cli.SWEEP_WORLDS:
        text = (assets_dir() / "worlds" / f"{world}.sdf").read_text(encoding="utf-8")
        assert f'<world name="{world}">' in text


def test_compose_service_invariants() -> None:
    """sim, companion, and test are the stack, on evader:gazebo and evader:ros."""
    services = yaml.safe_load((SIM_DIR / "compose.yaml").read_text(encoding="utf-8"))["services"]
    assert services["sim"]["image"] == "evader:gazebo"
    assert services["companion"]["image"] == "evader:ros"
    assert services["test"]["image"] == "evader:ros"
    assert services["sim"]["container_name"] == "sim"
    assert services["companion"]["container_name"] == "companion"
    assert services["test"]["container_name"] == "test"
    assert "analyze" not in services
    assert "profiles" not in services["sim"]
    assert "profiles" not in services["companion"]
    source = Path(runtime.__file__).read_text(encoding="utf-8")
    for image in ("evader:ros", "evader:py", "evader:gazebo"):
        assert f'"{image}"' in source


def test_status_forwards_output_and_errors(
    tmp_path: Path, capsys: pytest.CaptureFixture[str], monkeypatch: pytest.MonkeyPatch
) -> None:
    """Status lists results/runs and errors from gz, copter, rover, and truth logs."""
    from types import SimpleNamespace

    from evadersim_py import cli, status

    run_dir = tmp_path / "results" / "runs" / "session"
    run_dir.mkdir(parents=True)
    (run_dir / "truth.jsonl").write_text("{}\n", encoding="utf-8")
    (run_dir / "gz.log").write_text("ERROR boom\n", encoding="utf-8")
    (run_dir / "copter.log").write_text("ready\n", encoding="utf-8")
    (run_dir / "rover.log").write_text("ready\n", encoding="utf-8")
    (run_dir / "truth.log").write_text("Traceback (most recent call last):\n", encoding="utf-8")
    empty = tmp_path / "results" / "runs" / "empty"
    empty.mkdir()
    old = tmp_path / "results" / "sim" / "session" / "companion"
    old.mkdir(parents=True)
    (old / "companion.log").write_text("ERROR stale\n", encoding="utf-8")

    monkeypatch.setattr(status, "_run_text", lambda *a, **kw: "unavailable")
    cli._cmd_status(tmp_path, SimpleNamespace(tail=3))
    out = capsys.readouterr().out
    assert "Git\n" in out
    assert "runs/session" in out
    assert "truth=yes" in out
    assert "logs=yes" in out
    assert "bags=no" in out
    assert "truth=no  logs=no  bags=no" in out
    assert "! gz.log: ERROR boom" in out
    assert "! truth.log: Traceback (most recent call last):" in out
    assert "sim/session" not in out
    assert "ERROR stale" not in out
