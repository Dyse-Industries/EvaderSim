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


def test_finish_follow_freezes_lock_before_cancel(monkeypatch: Any) -> None:
    """``_finish_follow`` freezes LockHold before canceling FollowRover."""
    events: list[str] = []

    class _Lock:
        ok = True

        def freeze(self) -> None:
            events.append("freeze")

        def snapshot(self) -> dict[str, Any]:
            return {"lock_acquired": True, "lock_losses": 0, "locked_frac": 1.0}

    flight = _FakeFlight(done=True)
    flight.lock = _Lock()
    flight.cancel_uav = lambda: events.append("cancel_uav")  # type: ignore[method-assign]
    monkeypatch.setattr(scenario_runner, "wait_clock", lambda _n, pred, _l: bool(pred()))

    run: dict[str, Any] = {}
    scenario_runner._finish_follow(None, flight, run, ok=True)
    assert events == ["freeze", "cancel_uav"]
    assert run["stage"] == "done"


def test_drive_without_tracking_ignores_prior_uav_done(monkeypatch: Any) -> None:
    """A drive without active follow does not abort just because an earlier hover finished."""
    flight = _FakeFlight(done=True)
    flight.drive_done = False
    flight.lock = type("L", (), {"losses": 0})()
    flight.start_drive = lambda *_a: True  # type: ignore[attr-defined]
    flight.drive_succeeded = lambda: True  # type: ignore[attr-defined]

    def _wait(_node: Any, pred: Any, _limit: float) -> bool:
        assert not pred(), "drive wait should not exit early on prior uav done"
        flight.drive_done = True
        return bool(pred())

    times = iter([10.0, 15.0])
    monkeypatch.setattr(scenario_runner, "_publish_waypoints", lambda *_a: None)
    monkeypatch.setattr(scenario_runner, "clock_s", lambda _n: next(times))
    monkeypatch.setattr(scenario_runner, "wait_clock", _wait)

    run: dict[str, Any] = {}
    ok = scenario_runner._drive(
        None,
        flight,
        {"n": 0.0, "e": 0.0, "yaw_deg": 0.0},
        {"trajectory": [[3.0, 0.0, 1.0]]},
        "unused.jsonl",
        run,
        check_tracking=False,
    )
    assert ok
    assert "stopped_at" not in run
    assert run["drive_start_sim"] == 10.0 and run["drive_end_sim"] == 15.0


def test_hover_passes_only_when_the_goal_succeeded(monkeypatch: Any) -> None:
    """An aborted hover is done but fails the step."""
    monkeypatch.setattr(scenario_runner, "wait_clock", lambda _node, pred, _limit: bool(pred()))
    for succeeded in (True, False):
        flight: Any = _FakeFlight(done=True)
        flight.connected = True
        flight.uav_pose = object()
        flight.start_hover_at = lambda **_kw: True
        flight.uav_succeeded = lambda ok=succeeded: ok
        run: dict[str, Any] = {}
        assert scenario_runner._hover(None, flight, {"z": 2.0}, run) is succeeded
        assert run.get("stopped_at") == (None if succeeded else "hover_at")
