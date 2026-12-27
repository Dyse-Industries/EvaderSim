"""Unit tests for ``evadersim sim --hitl`` and ``evadersim unoQ``."""

from __future__ import annotations

from pathlib import Path

from evadersim_py import cli, unoq


def test_parser_hitl_and_unoq_subcommands() -> None:
    """``sim --hitl`` and ``unoQ``/``unoq`` subcommands parse cleanly."""
    parser = cli.build_parser()

    assert parser.parse_args(["sim", "--hitl"]).hitl is True
    assert parser.parse_args(["sim"]).hitl is False

    ns = parser.parse_args(["unoQ", "deploy", "--code-only"])
    assert (ns.command, ns.action, ns.code_only) == ("unoQ", "deploy", True)

    ns_start = parser.parse_args(["unoq", "--host", "u@h", "start", "--sim-host", "10.0.0.5"])
    assert (ns_start.action, ns_start.host, ns_start.sim_host) == ("start", "u@h", "10.0.0.5")

    assert parser.parse_args(["unoQ", "stop"]).action == "stop"
    assert parser.parse_args(["unoQ", "log", "companion"]).services == ["companion"]
    assert parser.parse_args(["unoQ", "status"]).action == "status"


def test_build_and_rsync_command_builders(tmp_path: Path) -> None:
    """Command builders target linux/arm64 headless image and exclude Python/macOS caches."""
    build = unoq.build_headless_args(tmp_path, no_cache=True)
    assert "--platform" in build and "linux/arm64" in build
    assert "companion-headless" in build and "--no-cache" in build

    sync = unoq.rsync_args("arduino@board.local", "~/evader")
    assert sync[:3] == ["rsync", "-azR", "--delete"]
    assert "ros/zenoh_hitl.json5" in sync and "evader-py" in sync
    assert "evadersim-py" not in sync
    assert sync[-1] == "arduino@board.local:~/evader/"


def test_remote_log_and_status_argv() -> None:
    """Remote SSH helpers keep ~/ unquoted and forward service filters."""
    log = unoq.log_argv("arduino@board.local", "~/evader", ["companion"])
    assert log[:2] == ["ssh", "arduino@board.local"]
    assert "cd ~/evader/ros" in log[2]
    assert "compose.companion_hitl.yaml logs -f companion" in log[2]
    assert unoq.status_argv("arduino@board.local") == [
        "ssh",
        "arduino@board.local",
        "free -h && docker stats --no-stream",
    ]
