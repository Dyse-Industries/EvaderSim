"""Tests for the evadersim CLI parser, dispatch, sweep grid, and compose invariants."""

from __future__ import annotations

import os
from pathlib import Path
from unittest import mock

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


def test_sim_passes_compose_args_after_double_dash(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Extra arguments after -- are forwarded to docker compose up."""
    sim_dir = _make_sim_dir(tmp_path)
    monkeypatch.setenv("EVADERSIM_SIM_DIR", str(sim_dir))
    with mock.patch.object(cli, "_exec") as exec_mock:
        cli.main(["sim", "--world", "assets/worlds/offroad_drive.sdf", "--", "--force-recreate"])
    exec_mock.assert_called_once_with(
        ["docker", "compose", "-p", "sim", "--profile", "sim", "up", "-d", "--force-recreate"]
    )
    assert os.environ["WORLD_NAME"] == "offroad_drive"
    assert os.environ["WORLD_FILE"] == "/sim/assets/worlds/offroad_drive.sdf"


def test_sim_quick_presets_and_cleanup(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """Quick presets export env vars and subsequent default runs clear stale ones."""
    sim_dir = _make_sim_dir(tmp_path)
    monkeypatch.setenv("EVADERSIM_SIM_DIR", str(sim_dir))
    with mock.patch.object(cli, "_exec") as exec_mock:
        cli.main(["sim", "--heavy", "--off-road", "--alt", "14.0", "--lighting", "cave"])
    exec_mock.assert_called_once()
    assert os.environ["ROVER_MODEL"] == "evadersim_rover_heavy"
    assert os.environ["WORLD_NAME"] == "offroad_drive"
    assert os.environ["QUAD_ALT_M"] == "14.0"
    assert os.environ["WORLD_LIGHTING"] == "cave"

    with mock.patch.object(cli, "_exec"):
        cli.main(["sim"])
    assert "QUAD_ALT_M" not in os.environ
    assert "WORLD_LIGHTING" not in os.environ


def test_validate_rejects_mismatched_world_name(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """World SDF name must match its file stem."""
    sim_dir = _make_sim_dir(tmp_path)
    monkeypatch.setenv("EVADERSIM_SIM_DIR", str(sim_dir))
    with pytest.raises(SystemExit) as exc:
        cli.main(["validate", "smoke", "--world", "assets/worlds/bad_name.sdf"])
    assert exc.value.code == 2


def test_validate_exports_alt_and_lighting(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """Validate builds a Scenario with alt and lighting and passes it to run_test."""
    sim_dir = _make_sim_dir(tmp_path)
    monkeypatch.setenv("EVADERSIM_SIM_DIR", str(sim_dir))
    with (
        mock.patch.object(cli, "run_test", return_value=0) as run_mock,
        pytest.raises(SystemExit) as exc,
    ):
        cli.main(["validate", "track", "--alt", "15", "--lighting", "ultra-bright"])
    assert exc.value.code == 0
    called_sim_dir, scenario = run_mock.call_args.args
    assert called_sim_dir == sim_dir.resolve()
    assert isinstance(scenario, runtime.Scenario)
    assert scenario.name == "track"
    assert scenario.quad_alt_m == "15.0"
    assert scenario.lighting == "ultra-bright"
    assert scenario.record is True
    assert [s.kind for s in scenario.steps] == ["follow", "drive_leg"]


def test_log_follows_named_services(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """Log forwards service names to docker compose logs -f."""
    monkeypatch.setenv("EVADERSIM_SIM_DIR", str(_make_sim_dir(tmp_path)))
    with mock.patch.object(cli, "_exec") as exec_mock:
        cli.main(["log", "gz", "companion"])
    exec_mock.assert_called_once_with(
        ["docker", "compose", "-p", "sim", "logs", "-f", "gz", "companion"]
    )


def test_play_builds_one_off_companion_run(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """Play runs a one-off companion on domain 12 with the bag at /bag; bad --replace exits 2."""
    (tmp_path / "sim").mkdir()
    sim_dir = _make_sim_dir(tmp_path / "sim")
    bag = sim_dir / "results" / "track" / "case" / "companion" / "2026-12-10_10-00-00_track"
    bag.mkdir(parents=True)
    (bag / "metadata.yaml").write_text("{}\n", encoding="utf-8")
    monkeypatch.setenv("EVADERSIM_SIM_DIR", str(sim_dir))
    with (
        mock.patch.object(cli.subprocess, "run") as run_mock,
        pytest.raises(SystemExit) as exc,
    ):
        run_mock.return_value.returncode = 0
        cli.main(["play", str(bag.relative_to(sim_dir))])
    assert exc.value.code == 0
    argv = run_mock.call_args_list[-1].args[0]
    assert argv[:3] == ["docker", "run", "--rm"]
    assert "ROS_DOMAIN_ID=12" in argv
    assert "bag:=/bag" in argv
    assert not any(a.startswith("container:") for a in argv)
    assert "bag_dir:=/log" not in argv
    assert not any(a.startswith("record:=") for a in argv)
    assert "--name" in argv and "evadersim-play" in argv
    assert not any((sim_dir / "results" / "play").iterdir())

    with pytest.raises(SystemExit) as exc:
        cli.main(["play", str(bag.relative_to(sim_dir)), "--replace", "ugv_estimator:pkg"])
    assert exc.value.code == 2


def test_stop_and_down_alias(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """Down alias sets analysis flags and tears down compose."""
    sim_dir = _make_sim_dir(tmp_path)
    monkeypatch.setenv("EVADERSIM_SIM_DIR", str(sim_dir))
    with (
        mock.patch.object(cli.subprocess, "run") as run_mock,
        mock.patch.object(cli, "analyze_last_run", return_value=0),
        pytest.raises(SystemExit) as exc,
    ):
        cli.main(["down", "--no-analysis", "--strict"])
    assert exc.value.code == 0
    assert os.environ["EVADER_SKIP_ANALYSIS"] == "1"
    assert os.environ["EVADER_ANALYSIS_STRICT"] == "1"
    assert run_mock.call_count == 2


def test_notebook_start_stop_export(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """Notebook start, stop, and export invoke the expected docker compose commands."""
    (tmp_path / "sim").mkdir()
    sim_dir = _make_sim_dir(tmp_path / "sim")
    nb_dir = tmp_path / "analysis" / "notebooks"
    nb_dir.mkdir(parents=True)
    (nb_dir / "demo.ipynb").write_text("{}", encoding="utf-8")
    monkeypatch.setenv("EVADERSIM_SIM_DIR", str(sim_dir))

    with mock.patch.object(cli, "_exec") as exec_mock:
        cli.main(["notebook", "start"])
    exec_mock.assert_called_once_with(
        ["docker", "compose", "-p", "sim", "--profile", "notebook", "up", "-d", "notebook"]
    )

    with mock.patch.object(cli, "_exec") as exec_mock:
        cli.main(["notebook", "stop"])
    exec_mock.assert_called_once_with(
        ["docker", "compose", "-p", "sim", "--profile", "notebook", "rm", "-sf", "notebook"]
    )

    with mock.patch.object(cli, "_exec") as exec_mock:
        cli.main(["notebook", "export"])
    exec_mock.assert_called_once_with(
        [
            "docker",
            "compose",
            "-p",
            "sim",
            "--profile",
            "notebook",
            "run",
            "--rm",
            "--no-deps",
            "notebook",
            "jupyter",
            "nbconvert",
            "--to",
            "html",
            "/workspace/analysis/notebooks/demo.ipynb",
        ]
    )

    with mock.patch.object(cli, "_exec") as exec_mock:
        cli.main(["notebook", "export", "--format", "pdf", "--execute", "--out", "/tmp/out"])
    exec_mock.assert_called_once_with(
        [
            "docker",
            "compose",
            "-p",
            "sim",
            "--profile",
            "notebook",
            "run",
            "--rm",
            "--no-deps",
            "notebook",
            "jupyter",
            "nbconvert",
            "--to",
            "pdf",
            "--execute",
            "--output-dir",
            "/tmp/out",
            "/workspace/analysis/notebooks/demo.ipynb",
        ]
    )


@pytest.fixture
def sweep_cases(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> tuple[Path, dict[str, list]]:
    """Stub per-case test and evader score calls for sweep tests."""
    sim_dir = _make_sim_dir(tmp_path)
    monkeypatch.setenv("EVADERSIM_SIM_DIR", str(sim_dir))
    seen: dict[str, list] = {"stamps": [], "evader": [], "cases": []}
    codes = iter([3, 0, 0, 0, 0, 0, 0, 0])

    def fake_run_test(_sim_dir: Path, scenario: runtime.Scenario) -> int:
        assert isinstance(scenario, runtime.Scenario)
        stamp = f"stamp{len(seen['stamps'])}"
        assert "STAMP" not in os.environ
        os.environ["STAMP"] = stamp
        seen["stamps"].append(stamp)
        seen["cases"].append(scenario.case)
        assert scenario.world_file == f"/sim/assets/worlds/{scenario.world_name}.sdf"
        return next(codes)

    def fake_run_evader(_sim_dir: Path, *args: str) -> int:
        seen["evader"].append(args)
        return 0

    monkeypatch.setattr(runtime, "run_test", fake_run_test)
    monkeypatch.setattr(runtime, "run_evader", fake_run_evader)
    for key in (
        "TEST",
        "CASE",
        "SWEEP_SHAPE",
        "SWEEP_SIZE_M",
        "SWEEP_SPEED_MPS",
        "SWEEP_SEED",
        "ROVER_MODEL",
        "WORLD_FILE",
        "WORLD_NAME",
        "QUAD_ALT_M",
        "WORLD_LIGHTING",
        "PYTHONPATH",
    ):
        if key in os.environ:
            monkeypatch.setenv(key, os.environ[key])
        else:
            monkeypatch.delenv(key, raising=False)
    monkeypatch.setenv("STAMP", "process-stamp")
    return sim_dir, seen


SWEEP_ARGS = [
    "sweep",
    "--shapes",
    "rectangle",
    "--sizes",
    "medium",
    "--speeds",
    "nominal",
    "--seeds",
    "2",
]


def test_sweep_failed_case_still_scores(sweep_cases: tuple[Path, dict[str, list]]) -> None:
    """Failed sweep cases stay recorded, sweep continues, and evader score still runs."""
    sim_dir, seen = sweep_cases
    with pytest.raises(SystemExit) as exc:
        cli.main(SWEEP_ARGS)
    assert exc.value.code == 1
    assert seen["stamps"] == ["stamp0", "stamp1"]
    assert seen["evader"] == [("score", "--root", runtime.ANALYSIS_ROOT)]
    status = (sim_dir / "results" / "sweep.status").read_text(encoding="utf-8")
    assert "1/2 failed rover/air_ground/rectangle/medium/nominal s0" in status
    assert "2/2 ok rover/air_ground/rectangle/medium/nominal s1" in status
    assert status.rstrip().endswith("2/2 done (1 failed)")


def test_sweep_no_score_skips_evader_score(sweep_cases: tuple[Path, dict[str, list]]) -> None:
    """--no-score runs every case and skips evader score."""
    sim_dir, seen = sweep_cases
    with pytest.raises(SystemExit) as exc:
        cli.main([*SWEEP_ARGS, "--no-score"])
    assert exc.value.code == 1
    assert seen["evader"] == []
    status = (sim_dir / "results" / "sweep.status").read_text(encoding="utf-8")
    assert status.rstrip().endswith("2/2 done (1 failed; score skipped)")


def test_sweep_overnight_loops_vehicles_then_worlds_then_paths(
    sweep_cases: tuple[Path, dict[str, list]],
) -> None:
    """--overnight loops rover models outermost, then worlds, then paths."""
    _, seen = sweep_cases
    args = [
        "sweep",
        "--shapes",
        "rectangle",
        "asterisk",
        "--sizes",
        "small",
        "--speeds",
        "slow",
        "--overnight",
        "--no-score",
    ]
    with pytest.raises(SystemExit):
        cli.main(args)
    assert seen["cases"] == [
        f"sweep_{rover}_{world}_{shape}_small_slow_s0"
        for rover in ("rover", "rover_heavy")
        for world in ("air_ground", "offroad_drive")
        for shape in ("rectangle", "asterisk")
    ]


def test_sweep_build_cases_pins_and_shuffle() -> None:
    """Quick-start flags pin constant columns and --shuffle reorders deterministically."""
    parser = cli.build_parser()
    ns = parser.parse_args(
        ["sweep", "--heavy", "--off-road", "--alt", "14.0", "--lighting", "cave", "--seeds", "2"]
    )
    cases = cli.build_sweep_scenarios(ns)
    assert len(cases) == 3 * 3 * 3 * 2
    assert {c.rover_model for c in cases} == {"evadersim_rover_heavy"}
    assert {c.world_name for c in cases} == {"offroad_drive"}
    assert {c.quad_alt_m for c in cases} == {"14.0"}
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
    assert base.case == "sweep_rover_air_ground_rectangle_medium_nominal_s0"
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
    assert varied.case == "sweep_rover_air_ground_rectangle_medium_nominal_s0_alt14p0_ultra_bright"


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
