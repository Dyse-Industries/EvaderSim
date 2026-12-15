"""Runner goal steps cancel only their target and stop on a follow that already ended."""

from __future__ import annotations

from typing import Any

from evadersim_py import scenario_runner


class _FakeFlight:
    """Records which goals the runner cancels or starts."""

    def __init__(self, *, done: bool = False, armed: bool = False, land_ok: bool = True) -> None:
        """A flight with a finished drive and, when ``done``, a finished quad goal."""
        self.calls: list[str] = []
        self.done = done
        self.armed = armed
        self._land_ok = land_ok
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

    def land_uav(self, timeout_s: float = 60.0) -> bool:
        """Record a quad land request and return the configured outcome."""
        self.calls.append("land")
        if self._land_ok:
            self.armed = False
        return self._land_ok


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


def test_ensure_landed_skips_when_already_disarmed() -> None:
    """An already disarmed quad passes the landing check without calling land."""
    flight = _FakeFlight(armed=False)
    run: dict[str, Any] = {"stage": "done"}
    scenario_runner._ensure_landed(flight, run)
    assert run["disarmed"] is True
    assert flight.calls == []
    assert scenario_runner._status_code(run) == 0


def test_ensure_landed_lands_armed_quad() -> None:
    """An armed quad is landed and passes once disarmed."""
    flight = _FakeFlight(armed=True, land_ok=True)
    run: dict[str, Any] = {"stage": "done"}
    scenario_runner._ensure_landed(flight, run)
    assert flight.calls == ["land"]
    assert run["disarmed"] is True
    assert scenario_runner._status_code(run) == 0


def test_ensure_landed_fails_when_quad_stays_armed() -> None:
    """Negative control: a quad that does not disarm before exit fails the scenario."""
    flight = _FakeFlight(armed=True, land_ok=False)
    run: dict[str, Any] = {"stage": "done"}
    scenario_runner._ensure_landed(flight, run)
    assert flight.calls == ["land"]
    assert run["disarmed"] is False
    assert run["stopped_at"] == "land"
    assert scenario_runner._status_code(run) == 3
