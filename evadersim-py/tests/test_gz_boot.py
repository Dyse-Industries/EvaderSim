"""Unit tests for Gazebo/SITL serial-0 boot sequencing."""

from __future__ import annotations

import sys
import types
from pathlib import Path
from typing import Any

import pytest

from evadersim_py.gz import startup


def test_tcp_port_bound_checks_listen_state(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path
) -> None:
    """Report a TCP port as bound only when ``/proc/net/tcp`` shows LISTEN."""
    proc = tmp_path / "tcp"
    # 5760 = 0x1680 (LISTEN=0A), 5770 = 0x168A (ESTABLISHED=01)
    proc.write_text(
        "  sl  local_address rem_address   st tx_queue rx_queue\n"
        "   0: 00000000:1680 00000000:0000 0A 00000000:00000000\n"
        "   1: 0100007F:168A 0100007F:C350 01 00000000:00000000\n",
        encoding="utf-8",
    )
    real_path = Path

    def _fake_path(p: str | Path) -> Path:
        return proc if str(p) == "/proc/net/tcp" else real_path(p)

    monkeypatch.setattr(startup, "Path", _fake_path)
    assert startup.tcp_port_bound(5760) is True
    assert startup.tcp_port_bound(5770) is False
    assert startup.tcp_port_bound(5780) is False


def test_boot_connects_both_serial0_before_waiting_for_heartbeats(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Connect both SITL serial-0 links before waiting for heartbeats."""
    events: list[str] = []

    class _FakeLink:
        def __init__(self, url: str) -> None:
            self.url = url
            self.mav = types.SimpleNamespace(heartbeat_send=lambda *a: None)

        def wait_heartbeat(self, timeout: float = 120) -> object:
            events.append(f"hb:{self.url}")
            return object()

        def recv_match(self, **_kw: Any) -> None:
            return None

        def close(self) -> None:
            events.append(f"close:{self.url}")

    fake_mavutil = types.SimpleNamespace(
        mavlink_connection=lambda url, source_system=255: (
            events.append(f"connect:{url}") or _FakeLink(url)
        )
    )
    fake_pymavlink = types.ModuleType("pymavlink")
    fake_pymavlink.mavutil = fake_mavutil  # type: ignore[attr-defined]
    monkeypatch.setitem(sys.modules, "pymavlink", fake_pymavlink)

    monkeypatch.setattr(startup, "gz_world_up", lambda _w: True)
    monkeypatch.setattr(startup, "udp_port_bound", lambda p: p == 9012)
    monkeypatch.setattr(startup, "tcp_port_bound", lambda p: p in (5760, 5770))
    monkeypatch.setattr(
        startup, "tcp_up", lambda *_a: pytest.fail("boot must not probe SITL with tcp_up")
    )

    ports = startup.boot("air_ground")
    assert ports is not None
    ports.close()

    assert events[:4] == [
        "connect:tcp:127.0.0.1:5770",
        "connect:tcp:127.0.0.1:5760",
        "hb:tcp:127.0.0.1:5770",
        "hb:tcp:127.0.0.1:5760",
    ]
