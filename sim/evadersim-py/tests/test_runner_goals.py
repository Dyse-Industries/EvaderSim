"""Runner goal steps cancel only their target and stop on a follow that already ended."""

from __future__ import annotations

from typing import Any

from evadersim_py import scenario_runner


class _FakeFlight:
    """Records which goals the runner cancels or starts."""

    def __init__(self, *, done: bool = False) -> None:
        """A flight with a finished drive and, when ``done``, a finished quad goal."""
        self.calls: list[str] = []
        self.done = done
        self.drive_done = True
        self.drive_status = 5
        self.has_drive = True
        self.follow_phase = "FOLLOW"
        self.node: Any = None
        self.lock = type("L", (), {"acquired": True})()

    def cancel_uav(self) -> None:
        """Record a quad cancel."""
        self.calls.append("uav")

    def cancel_drive(self) -> None:
        """Record a drive cancel."""
        self.calls.append("drive")

    def drive_canceled(self) -> bool:
        """The drive result is canceled."""
        return True

    def start(self, duration_s: float = 0.0) -> bool:
        """Record the follow duration and accept."""
        self.calls.append(f"start:{duration_s:g}")
        return True


def test_cancel_drive_leaves_the_follow() -> None:
    """``cancel {"goal": "drive"}`` cancels only the drive."""
    flight = _FakeFlight(done=True)
    run: dict[str, Any] = {}
    assert scenario_runner._cancel(None, flight, {"goal": "drive"}, run)
    assert flight.calls == ["drive"]


def test_cancel_uav_leaves_the_drive() -> None:
    """``cancel {"goal": "uav"}`` cancels only the quad goal."""
    flight = _FakeFlight(done=True)
    run: dict[str, Any] = {}
    assert scenario_runner._cancel(None, flight, {"goal": "uav"}, run)
    assert flight.calls == ["uav"]


def test_follow_that_already_ended_fails_the_step(monkeypatch: Any) -> None:
    """A follow that is done during the lock wait stops the goal loop. Duration comes from content."""
    monkeypatch.setattr(scenario_runner, "wait_clock", lambda _node, pred, _limit: bool(pred()))
    monkeypatch.setattr(scenario_runner, "arm_start", lambda _flight: True)
    flight = _FakeFlight(done=True)
    run: dict[str, Any] = {}
    assert not scenario_runner._follow(flight, {"duration_s": 30.0}, run)
    assert run["stopped_at"] == "follow_ended"
    assert flight.calls == ["start:30"]
