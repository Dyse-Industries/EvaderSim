"""Operator latch and stop rules shared by the quad and rover goal servers."""

from __future__ import annotations

import unittest
from types import SimpleNamespace

import pytest

pytest.importorskip("rclpy")

import rclpy

from evader_guidance.goal_server_base import (
    GoalServerBase as _Base,
)
from evader_guidance.goal_server_base import Outcome, Stop, admission_error, finish_action
from evader_guidance.mavros_core import battery_is_low
from evader_guidance.uav_goal_server import UavGoalServer, land_on_exit


class _Flags:
    """Stand-in for the guard hooks. ``stop_guards`` only calls these."""

    def __init__(
        self,
        *,
        latch: bool = False,
        land: bool = False,
        battery: str | None = None,
        lost: str | None = None,
    ) -> None:
        self._latch = latch
        self._land = land
        self._battery = battery
        self._lost = lost

    def operator_latch(self) -> bool:
        """Operator latch hook."""
        return self._latch

    def is_land_requested(self) -> bool:
        """Land-request hook."""
        return self._land

    def battery_which(self) -> str | None:
        """Battery hook."""
        return self._battery

    def vehicle_lost(self) -> str | None:
        """Vehicle-loss hook."""
        return self._lost


def _first(flags: _Flags, *, cancel: bool, server: type = UavGoalServer) -> Stop | None:
    goal = SimpleNamespace(is_cancel_requested=cancel)
    for guard in server.stop_guards(flags):
        stop = guard(goal)
        if stop is not None:
            return stop
    return None


class AdmissionTest(unittest.TestCase):
    """One goal at a time, and only when the operator latch is clear."""

    def test_admits_a_single_valid_goal(self) -> None:
        """A clear latch and an idle server accept a valid goal."""
        self.assertIsNone(admission_error(latch=False, busy=False, valid=True, why=""))

    def test_rejection_priority(self) -> None:
        """Latch, a running goal, then the validation reason."""
        self.assertEqual(
            admission_error(latch=True, busy=False, valid=True, why=""),
            "operator latch",
        )
        self.assertEqual(
            admission_error(latch=True, busy=True, valid=False, why="bad shape"),
            "operator latch",
        )
        self.assertEqual(
            admission_error(latch=False, busy=True, valid=False, why="bad shape"),
            "another goal is running",
        )
        self.assertEqual(
            admission_error(latch=False, busy=False, valid=False, why="bad shape"),
            "bad shape",
        )
        self.assertEqual(
            admission_error(latch=False, busy=False, valid=False, why=""),
            "invalid",
        )


class StopGuardTest(unittest.TestCase):
    """Guard order: operator latch, cancel, land request, battery, mode loss."""

    def test_operator_latch_beats_every_later_guard(self) -> None:
        """Cancel, land, battery, and mode loss are all set. The latch is still the stop."""
        self.assertEqual(
            _first(
                _Flags(latch=True, land=True, battery="uav", lost="quad left GUIDED or disarmed"),
                cancel=True,
            ),
            Stop(Outcome.PREEMPT, "operator latch"),
        )

    def test_cancel_beats_land_and_land_beats_battery(self) -> None:
        """A cancel is not a land abort. A land request is reported before the battery."""
        self.assertEqual(
            _first(_Flags(land=True, battery="uav", lost="ugv disarmed"), cancel=True),
            Stop(Outcome.CANCEL, "canceled"),
        )
        self.assertEqual(
            _first(_Flags(land=True, battery="uav"), cancel=False),
            Stop(Outcome.ABORT, "land requested"),
        )

    def test_rover_has_no_land_guard(self) -> None:
        """The shared guards carry no land request. Only the quad server adds it."""
        self.assertIsNone(_first(_Flags(land=True), cancel=False, server=_Base))
        self.assertEqual(
            _first(_Flags(land=True, battery="uav"), cancel=False, server=_Base),
            Stop(Outcome.ABORT, "battery low: uav"),
        )

    def test_battery_beats_mode_loss(self) -> None:
        """Battery is reported before mode loss."""
        self.assertEqual(
            _first(_Flags(battery="both", lost="ugv disarmed"), cancel=False),
            Stop(Outcome.ABORT, "battery low: both"),
        )


class _Goal:
    def __init__(self, cancel: bool) -> None:
        self.is_cancel_requested = cancel
        self.terminal = ""

    def succeed(self) -> None:
        """Record a success transition."""
        self.terminal = "succeed"

    def canceled(self) -> None:
        """Record a cancel transition."""
        self.terminal = "canceled"

    def abort(self) -> None:
        """Record an abort transition."""
        self.terminal = "abort"


class _Result:
    def __init__(self) -> None:
        self.success = False
        self.message = ""


class FinishActionTest(unittest.TestCase):
    """The outcome owns the goal-handle transition."""

    @classmethod
    def setUpClass(cls) -> None:
        """``finish_action`` checks ``rclpy.ok`` before it touches the handle."""
        cls._inited = not rclpy.ok()
        if cls._inited:
            rclpy.init()

    @classmethod
    def tearDownClass(cls) -> None:
        """Shut down only the context this class started."""
        if cls._inited and rclpy.ok():
            rclpy.shutdown()

    def test_preempt_aborts_when_a_cancel_arrives_during_teardown(self) -> None:
        """A late cancel request does not relabel an operator-latch preempt."""
        goal = _Goal(cancel=True)
        result = _Result()
        finish_action(goal, result, Outcome.PREEMPT, "operator latch")
        self.assertEqual(goal.terminal, "abort")
        self.assertFalse(result.success)
        self.assertEqual(result.message, "operator latch")

    def test_cancel_and_success(self) -> None:
        """Cancel and success each call their own handle method."""
        canceled = _Goal(cancel=True)
        finish_action(canceled, _Result(), Outcome.CANCEL, "canceled")
        self.assertEqual(canceled.terminal, "canceled")
        succeeded = _Goal(cancel=False)
        result = _Result()
        finish_action(succeeded, result, Outcome.SUCCESS, "complete")
        self.assertEqual(succeeded.terminal, "succeed")
        self.assertTrue(result.success)


class BatteryAndLandTest(unittest.TestCase):
    """Low battery is a finite non-negative percentage. Only a failsafe lands the quad."""

    def test_unknown_percentage_is_not_low(self) -> None:
        """Negative and non-finite percentages are unknown."""
        self.assertFalse(battery_is_low(float("nan"), 0.2))
        self.assertFalse(battery_is_low(-1.0, 0.2))
        self.assertTrue(battery_is_low(0.1, 0.2))
        self.assertFalse(battery_is_low(0.2, 0.2))

    def test_land_on_exit(self) -> None:
        """Land only for a battery failsafe or an explicit land request, and only in GUIDED."""
        self.assertFalse(land_on_exit("complete", True, "GUIDED"))
        self.assertTrue(land_on_exit("battery low: uav", True, "GUIDED"))
        self.assertTrue(land_on_exit("land requested", True, "GUIDED"))
        self.assertFalse(land_on_exit("battery low: uav", False, "GUIDED"))
        self.assertFalse(land_on_exit("battery low: uav", True, "LOITER"))
