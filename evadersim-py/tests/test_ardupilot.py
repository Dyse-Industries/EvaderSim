"""Tests for ArduPilot lock parsing, Docker build/test args, and CLI."""

from __future__ import annotations

from pathlib import Path

import pytest

from evadersim_py import cli
from evadersim_py.ardupilot import (
    build_docker_args,
    resolve_waf_targets,
)
from evadersim_py.ardupilot import (
    test_docker_args as ardupilot_test_docker_args,
)
from evadersim_py.paths import SimPaths


@pytest.mark.parametrize(
    ("target", "expected"),
    [
        ("copter", ("copter",)),
        ("rover", ("rover",)),
        ("all", ("rover", "copter")),
    ],
)
def test_resolve_waf_targets_and_docker_args(
    target: str, expected: tuple[str, ...], tmp_path: Path
) -> None:
    """Build resolves copter, rover, or all into waf targets and Docker build args."""
    (tmp_path / "ardupilot.lock").write_text(
        "ARDUPILOT_REPO=https://example.com/ardupilot.git\n"
        "ARDUPILOT_REF=0123456789abcdef0123456789abcdef01234567\n",
        encoding="utf-8",
    )
    assert resolve_waf_targets(target) == expected
    argv = build_docker_args(tmp_path, target, no_cache=True)
    assert "--target" in argv and "sitl" in argv
    assert "ARDUPILOT_REPO=https://example.com/ardupilot.git" in argv
    assert "ARDUPILOT_REF=0123456789abcdef0123456789abcdef01234567" in argv
    assert f"FIRMWARE_TARGETS={' '.join(expected)}" in argv
    assert "--no-cache" in argv
    assert argv[-1] == str(tmp_path)


def test_test_docker_args() -> None:
    """Test args invoke Tools/autotest/autotest.py inside evader:sitl."""
    argv = ardupilot_test_docker_args(["--help"])
    assert argv == [
        "docker",
        "run",
        "--rm",
        "evader:sitl",
        "Tools/autotest/autotest.py",
        "--help",
    ]


def test_ardupilot_cli_dispatches_build_and_test(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """CLI ``evadersim ardupilot build|test`` dispatches the expected docker command."""
    compose_dir = tmp_path / "evadersim-py" / "docker"
    compose_dir.mkdir(parents=True)
    (compose_dir / "compose.yaml").write_text("services: {}\n", encoding="utf-8")
    (tmp_path / "ardupilot.lock").write_text(
        "ARDUPILOT_REPO=https://example.com/ardupilot.git\n"
        "ARDUPILOT_REF=0123456789abcdef0123456789abcdef01234567\n",
        encoding="utf-8",
    )
    paths = SimPaths(compose_dir, tmp_path / "results", tmp_path)
    monkeypatch.setattr(cli, "sim_paths", lambda: paths)

    executed: list[list[str]] = []
    monkeypatch.setattr(cli, "_require_docker", lambda _cmd: None)
    monkeypatch.setattr(cli, "_exec", lambda argv: executed.append(list(argv)))

    cli.main(["ardupilot", "build", "copter"])
    cli.main(["ardupilot", "build", "rover", "--no-cache"])
    cli.main(["ardupilot", "build"])
    cli.main(["ardupilot", "test", "test.Rover.DriveCircle"])

    assert "FIRMWARE_TARGETS=copter" in executed[0]
    assert "FIRMWARE_TARGETS=rover" in executed[1] and "--no-cache" in executed[1]
    assert "FIRMWARE_TARGETS=rover copter" in executed[2]
    assert executed[3] == [
        "docker",
        "run",
        "--rm",
        "evader:sitl",
        "Tools/autotest/autotest.py",
        "test.Rover.DriveCircle",
    ]


@pytest.mark.parametrize(
    "argv",
    [
        ["ardupilot", "--help"],
        ["ardupilot", "build", "--help"],
        ["ardupilot", "test", "--help"],
        ["ardupilot", "update", "--help"],
    ],
)
def test_ardupilot_cli_help_exits_zero(argv: list[str]) -> None:
    """ArduPilot subcommands expose --help and exit 0."""
    with pytest.raises(SystemExit) as exc:
        cli.main(argv)
    assert exc.value.code == 0
