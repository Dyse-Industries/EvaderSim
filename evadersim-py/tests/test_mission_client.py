"""Unit tests for ``evadersim_py.mission_client``."""

from __future__ import annotations

import time
from types import SimpleNamespace
from typing import Any

import pytest

from evadersim_py import mission_client
from evadersim_py.mission_client import (
    wait_clock,
)


class _Clock:
    def __init__(self, t: float = 0.0) -> None:
        self.t = t

    def now(self) -> SimpleNamespace:
        return SimpleNamespace(nanoseconds=int(self.t * 1e9))


class _Node:
    def __init__(self, t: float = 0.0) -> None:
        self.clock = _Clock(t)

    def get_clock(self) -> _Clock:
        return self.clock


def test_wait_clock_deadline_is_the_node_clock() -> None:
    """A fast node clock ends a one-second wait without waiting one second of wall time."""
    node = _Node()

    def pred() -> bool:
        node.clock.t += 0.25
        return False

    started = time.monotonic()
    assert wait_clock(node, pred, 1.0) is False
    assert time.monotonic() - started < 0.5


def test_wait_clock_stops_when_the_node_clock_stalls(monkeypatch: pytest.MonkeyPatch) -> None:
    """A frozen clock ends the wait instead of blocking for the full sim deadline."""
    monkeypatch.setattr(mission_client, "CLOCK_START_S", 0.05)
    node = _Node(10.0)
    started = time.monotonic()
    assert wait_clock(node, lambda: False, 100.0) is False
    assert time.monotonic() - started < 1.0


def test_follow_start_needs_follow_and_lock(monkeypatch: Any) -> None:
    """The start is the first feedback with phase FOLLOW and LOCKED together, and stays there."""
    clock = {"s": 0.0}
    monkeypatch.setattr(mission_client, "clock_s", lambda _node: clock["s"])
    client = object.__new__(mission_client.MissionClient)
    client.node, client.lock, client.follow_entered_sim_s = None, mission_client.LockHold(), None
    starts = []
    for t, phase, state in (
        (1.0, "TAKEOFF", 1),
        (2.0, "FOLLOW", 2),
        (3.0, "FOLLOW", 1),
        (4.0, "FOLLOW", 1),
    ):
        clock["s"] = t
        client._on_follow_feedback(
            SimpleNamespace(feedback=SimpleNamespace(phase=phase, track_state=state))
        )
        starts.append(client.follow_entered_sim_s)
    assert starts == [None, None, 3.0, 3.0]
