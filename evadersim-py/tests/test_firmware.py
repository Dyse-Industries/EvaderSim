"""Tests for ArduPilot lock parsing and firmware build CLI."""

from __future__ import annotations

from pathlib import Path

import pytest

from evadersim_py import cli
from evadersim_py.firmware import (
    build_docker_args,
    resolve_waf_targets,
)

REPO_ROOT = Path(__file__).resolve().parents[2]
FIRMWARE_DIR = REPO_ROOT / "firmware"
SIM_DOCKERFILE = REPO_ROOT / "sim" / "docker" / "Dockerfile"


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
    """Firmware build resolves copter, rover, or all into waf targets and Docker build args."""
    fw = tmp_path / "firmware"
    fw.mkdir()
    (fw / "ardupilot.lock").write_text(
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


def test_firmware_build_cli_dispatches_selected_vehicle(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """CLI ``evadersim firmware build <copter|rover|all>`` passes the selected target."""
    sim_dir = tmp_path / "sim"
    sim_dir.mkdir()
    (sim_dir / "compose.yaml").write_text("services: {}\n", encoding="utf-8")
    fw = tmp_path / "firmware"
    fw.mkdir()
    (fw / "ardupilot.lock").write_text(
        "ARDUPILOT_REPO=https://example.com/ardupilot.git\n"
        "ARDUPILOT_REF=0123456789abcdef0123456789abcdef01234567\n",
        encoding="utf-8",
    )
    monkeypatch.setenv("EVADERSIM_SIM_DIR", str(sim_dir))

    executed: list[list[str]] = []
    monkeypatch.setattr(cli, "_exec", lambda argv: executed.append(list(argv)))

    cli.main(["firmware", "build", "copter"])
    cli.main(["firmware", "build", "rover", "--no-cache"])
    cli.main(["firmware", "build"])

    assert "FIRMWARE_TARGETS=copter" in executed[0]
    assert "FIRMWARE_TARGETS=rover" in executed[1] and "--no-cache" in executed[1]
    assert "FIRMWARE_TARGETS=rover copter" in executed[2]


@pytest.mark.parametrize(
    "argv",
    [
        ["firmware", "--help"],
        ["firmware", "build", "--help"],
    ],
)
def test_firmware_cli_help_exits_zero(argv: list[str]) -> None:
    """Firmware subcommands expose --help and exit 0."""
    with pytest.raises(SystemExit) as exc:
        cli.main(argv)
    assert exc.value.code == 0
