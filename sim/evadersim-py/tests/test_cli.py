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
    assert "ultra-bright" in varied.case_name()


def test_sweep_worlds_exist() -> None:
    """Every sweep world has a file whose world name is its stem."""
    for world in cli.SWEEP_WORLDS:
        text = (SIM_DIR / "assets" / "worlds" / f"{world}.sdf").read_text(encoding="utf-8")
        assert f'<world name="{world}">' in text


def test_compose_service_invariants() -> None:
    """Verify compose invariants for gz-controls, notebook, and manifest images."""
    services = yaml.safe_load((SIM_DIR / "compose.yaml").read_text(encoding="utf-8"))["services"]
    # gz-controls must run in every sim mode (no profile) so --lighting applies everywhere.
    assert "profiles" not in services["gz-controls"]
    # notebook must define its Jupyter command and healthcheck.
    assert "jupyter notebook" in services["notebook"]["command"]
    assert "healthcheck" in services["notebook"]
    # Manifest image names match companion, test, and analysis services.
    images = {services[name]["image"] for name in ("companion", "test", "analysis")}
    source = Path(runtime.__file__).read_text(encoding="utf-8")
    for image in images:
        assert f'"{image}"' in source


def test_status_forwards_output_and_errors(
    tmp_path: Path, capsys: pytest.CaptureFixture[str], monkeypatch: pytest.MonkeyPatch
) -> None:
    """Verify status forwards native output and includes recent companion.log errors."""
    from types import SimpleNamespace

    from evadersim_py import cli, status

    run_dir = tmp_path / "results" / "sim" / "session"
    (run_dir / "companion").mkdir(parents=True)
    (run_dir / "truth.jsonl").write_text("{}\n", encoding="utf-8")
    (run_dir / "companion" / "companion.log").write_text("ERROR boom\n", encoding="utf-8")

    monkeypatch.setattr(status, "_run_text", lambda *a, **kw: "unavailable")
    cli._cmd_status(tmp_path, SimpleNamespace(tail=3))
    out = capsys.readouterr().out
    assert "Git\n" in out
    assert "sim/session" in out
    assert "! ERROR boom" in out
