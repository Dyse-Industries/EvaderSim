"""Unit tests for ``evadersim_py.ros_flight``."""

from __future__ import annotations

from types import SimpleNamespace

from evadersim_py.ros_flight import (
    LockHold,
    stamp_s,
    wait_flag,
)

TRACK_LOCKED, TRACK_COASTING, TRACK_LOST = 1, 2, 3


def test_lock_hold_tracks_acquired_and_losses() -> None:
    """LockHold requires at least one LOCKED and zero transitions to LOST."""
    lh = LockHold()
    assert not lh.ok
    lh.observe(TRACK_LOCKED)
    assert lh.ok
    lh.observe(TRACK_COASTING)
    assert lh.ok
    lh.observe(TRACK_LOST)
    assert not lh.ok
    assert lh.snapshot() == {"lock_acquired": True, "lock_losses": 1, "locked_frac": 0.333}


def test_stamp_s_and_wait_flag() -> None:
    """stamp_s converts ROS Time and wait_flag polls until True."""
    assert stamp_s(SimpleNamespace(sec=12, nsec=500_000_000)) == 12.5
    calls = 0

    def pred() -> bool:
        nonlocal calls
        calls += 1
        return calls >= 2

    assert wait_flag(pred, 2.0)
    assert not wait_flag(lambda: False, 0.05)
