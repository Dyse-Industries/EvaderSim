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


def test_sim_rejects_non_positive_alt(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """Non-positive --alt is rejected at parse time."""
    sim_dir = _make_sim_dir(tmp_path)
    monkeypatch.setenv("EVADERSIM_SIM_DIR", str(sim_dir))
    with pytest.raises(SystemExit) as exc:
        cli.main(["sim", "--alt", "0"])
    assert exc.value.code == 2


def test_sweep_build_cases_pins_and_shuffle() -> None:
    """Quick-start flags pin constant columns and --shuffle reorders deterministically."""
    parser = cli.build_parser()
    ns = parser.parse_args(
        ["sweep", "--heavy", "--off-road", "--alt", "14.0", "--lighting", "cave", "--seeds", "2"]
    )
    cases = cli.build_sweep_scenarios(ns)
    assert len(cases) == 3 * 3 * 3 * 2
    assert {c.rover for c in cases} == {"evadersim_rover_heavy"}
    assert {c.world for c in cases} == {"offroad_drive"}
    assert {c.quad_alt_setpoint_track for c in cases} == {14.0}
    assert {c.quad_alt_setpoint_coast for c in cases} == {14.0}
    assert {c.lighting for c in cases} == {"cave"}

    ns_shuf = parser.parse_args(
        ["sweep", "--heavy", "--off-road", "--shuffle", "--shuffle-seed", "42"]
    )
    shuffled = cli.build_sweep_scenarios(ns_shuf)
    assert len(shuffled) == 27
    assert shuffled != cli.build_sweep_scenarios(
        parser.parse_args(["sweep", "--heavy", "--off-road"])
    )


def test_sweep_case_name_includes_alt_and_lighting() -> None:
    """Sweep case names stay stable by default and distinguish alt/lighting variants."""
    parser = cli.build_parser()
    base = cli.build_sweep_scenarios(
        parser.parse_args(
            ["sweep", "--shapes", "rectangle", "--sizes", "medium", "--speeds", "nominal"]
        )
    )[0]
    assert "air_ground" in base.case_name()
    assert base.quad_alt_setpoint_track == 20.0
    assert base.quad_alt_setpoint_coast == 20.0
    assert "alt20" in base.case_name()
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
                "--alt",
                "14.0",
                "--lighting",
                "ultra-bright",
            ]
        )
    )[0]
    assert "alt14" in varied.case_name()
    assert varied.quad_alt_setpoint_coast == 14.0
    assert "ultra-bright" in varied.case_name()


def test_alt_pair_and_equal_grid() -> None:
    """One --alt value sets both setpoints. Two values set track, then coast. --alts sets both equal."""
    parser = cli.build_parser()
    narrow = ["--shapes", "rectangle", "--sizes", "small", "--speeds", "slow"]
    pair = cli.build_sweep_scenarios(parser.parse_args(["sweep", "--alt", "14", "18", *narrow]))
    assert {(c.quad_alt_setpoint_track, c.quad_alt_setpoint_coast) for c in pair} == {(14.0, 18.0)}
    assert "alt14c18" in pair[0].case_name()
    grid = cli.build_sweep_scenarios(parser.parse_args(["sweep", "--alts", "12", "16", *narrow]))
    assert {(c.quad_alt_setpoint_track, c.quad_alt_setpoint_coast) for c in grid} == {
        (12.0, 12.0),
        (16.0, 16.0),
    }


def test_alt_rejects_three_values(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """--alt accepts one altitude or a track/coast pair."""
    sim_dir = _make_sim_dir(tmp_path)
    monkeypatch.setenv("EVADERSIM_SIM_DIR", str(sim_dir))
    with pytest.raises(SystemExit) as exc:
        cli.main(["sim", "--alt", "14", "18", "20"])
    assert exc.value.code == 2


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
    assert services["analyze"]["image"] == "evader:py"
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
