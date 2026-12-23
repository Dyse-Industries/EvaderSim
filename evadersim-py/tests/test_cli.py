"""Tests for the evadersim CLI parser, sweep grid, and compose invariants."""

from __future__ import annotations

from pathlib import Path

import pytest
import yaml

from evadersim_py import cli

SIM_DIR = Path(__file__).resolve().parents[2] / "sim"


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
        ["analysis", "--help"],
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
    """Sweep case names name the path and lighting, and carry no altitude."""
    parser = cli.build_parser()
    base = cli.build_sweep_scenarios(
        parser.parse_args(
            ["sweep", "--shapes", "rectangle", "--sizes", "medium", "--speeds", "nominal"]
        )
    )[0]
    assert "air_ground" in base.case_name()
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
    assert "ultra-bright" in varied.case_name()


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


def test_analysis_start_and_stop_capture_output_and_print_links(
    tmp_path: Path, capsys: pytest.CaptureFixture[str], monkeypatch: pytest.MonkeyPatch
) -> None:
    """Analysis start prints the Jupyter URL and opens Jupyter; stop is quiet."""
    import subprocess
    from types import SimpleNamespace

    calls: list[list[str]] = []

    def fake_run(argv: list[str], **kwargs: object) -> subprocess.CompletedProcess[str]:
        assert kwargs.get("capture_output") is True
        calls.append(list(argv))
        if "list" in argv:
            stdout = (
                "Currently running servers:\n"
                "http://88cd6cf1a5eb:8888/?token=abc123 :: /workspace/analysis\n"
            )
            return subprocess.CompletedProcess(argv, 0, stdout=stdout, stderr="")
        return subprocess.CompletedProcess(argv, 0, stdout="compose noise\n", stderr="")

    monkeypatch.setattr(cli.subprocess, "run", fake_run)

    opened: list[str] = []
    monkeypatch.setattr("webbrowser.open", opened.append)

    cli._cmd_analysis(tmp_path, SimpleNamespace(action="start", no_browser=False))
    assert capsys.readouterr().out == (
        "Right click this link to open jupyter:  http://127.0.0.1:8888/?token=abc123\n"
    )
    assert opened == ["http://127.0.0.1:8888/?token=abc123"]
    assert calls[0][-5:] == ["up", "-d", "--wait", "jupyter", "latex"]
    assert calls[1][-3:] == ["jupyter", "server", "list"]

    cli._cmd_analysis(tmp_path, SimpleNamespace(action="stop"))
    assert capsys.readouterr().out == ""
    assert calls[2][-4:] == ["rm", "-sf", "jupyter", "latex"]


def test_validate_saves_status_and_status_displays_verdicts(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Validate writes results/validate.status and status parses it (or prints (none))."""
    import json

    from evadersim_py.status import _validate_status

    sim_dir = _make_sim_dir(tmp_path)
    results_dir = sim_dir / "results"
    assert _validate_status(results_dir) == "(none)"

    def fake_run_test(
        _sim_dir: Path,
        scenario: object,
        no_cache: bool = False,
        *,
        on_verdict: object = None,
    ) -> int:
        name = getattr(scenario, "name", "unknown")
        status = 0 if name == "hover" else 1
        verdict = {
            "verdict": "PASS" if status == 0 else "FAIL",
            "test": name,
            "status_code": status,
            "run": f"results/runs/{name}/run.json",
        }
        if status != 0:
            verdict["stopped_at"] = "follow_check"
        if callable(on_verdict):
            on_verdict(verdict)
        return status

    monkeypatch.setattr(cli, "run_test", fake_run_test)
    monkeypatch.setattr(cli, "_VALIDATE_PROCEDURES", ("hover", "follow"))
    monkeypatch.setenv("EVADERSIM_SIM_DIR", str(sim_dir))

    with pytest.raises(SystemExit) as exc:
        cli.main(["validate", "all"])
    assert exc.value.code == 1

    saved = json.loads((results_dir / "validate.status").read_text(encoding="utf-8"))
    assert [v["test"] for v in saved] == ["hover", "follow"]
    assert [v["verdict"] for v in saved] == ["PASS", "FAIL"]

    rendered = _validate_status(results_dir)
    assert "validate.status" in rendered
    assert "pass=1  fail=1  error=0" in rendered
    assert "PASS  hover  status_code=0" in rendered
    assert "FAIL  follow  status_code=1  stopped_at=follow_check" in rendered


def test_build_discovers_services_from_docker_compose(
    tmp_path: Path, capsys: pytest.CaptureFixture[str], monkeypatch: pytest.MonkeyPatch
) -> None:
    """Build help and choices come from docker compose config --profiles/--services."""
    import subprocess

    sim_dir = _make_sim_dir(tmp_path)
    monkeypatch.setenv("EVADERSIM_SIM_DIR", str(sim_dir))

    def fake_run(argv: list[str], **_kwargs: object) -> subprocess.CompletedProcess[str]:
        if "--profiles" in argv:
            return subprocess.CompletedProcess(argv, 0, stdout="test\nanalysis\n", stderr="")
        if "--services" in argv:
            assert "--profile" in argv and "test" in argv and "analysis" in argv
            return subprocess.CompletedProcess(
                argv, 0, stdout="sim\ncompanion\njupyter\n", stderr=""
            )
        raise AssertionError(f"unexpected subprocess call: {argv}")

    monkeypatch.setattr(cli.subprocess, "run", fake_run)

    with pytest.raises(SystemExit) as exc:
        cli.main(["build", "--help"])
    assert exc.value.code == 0
    assert "sim, companion, jupyter" in capsys.readouterr().out

    with pytest.raises(SystemExit) as exc:
        cli.main(["build", "analysis"])
    assert exc.value.code == 2
    assert "invalid choice: 'analysis'" in capsys.readouterr().err


def test_build_help_succeeds_when_docker_unavailable(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Build help falls back cleanly if docker cannot run."""
    sim_dir = _make_sim_dir(tmp_path)
    monkeypatch.setenv("EVADERSIM_SIM_DIR", str(sim_dir))

    def fail_run(*_args: object, **_kwargs: object) -> object:
        raise PermissionError("docker blocked")

    monkeypatch.setattr(cli.subprocess, "run", fail_run)

    with pytest.raises(SystemExit) as exc:
        cli.main(["build", "--help"])
    assert exc.value.code == 0
