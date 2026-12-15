"""DriveTrajectory admission, segment playback, and disarm."""

from __future__ import annotations

import unittest
from types import SimpleNamespace

import pytest

pytest.importorskip("rclpy")

import rclpy
from rclpy.action import GoalResponse
from rclpy.parameter import Parameter
from std_msgs.msg import Bool, String

from evader_guidance.goal_server_base import Outcome, Stop
from evader_guidance.mavros_core import VehicleMavrosClient
from evader_guidance.ugv_goal_server import UgvGoalServer
from evader_interfaces.action import DriveTrajectory
from evader_py.estimation.description import model_urdf_text
from evader_py.guidance.playback import playback_schedule


def _link(client: VehicleMavrosClient, *, connected: bool, armed: bool) -> None:
    with client._lock:
        client._connected = connected
        client._armed = armed


def _path(*points: tuple[float, float, float], course: float = 0.0) -> DriveTrajectory.Goal:
    goal = DriveTrajectory.Goal()
    goal.x = [point[0] for point in points]
    goal.y = [point[1] for point in points]
    goal.v = [point[2] for point in points]
    goal.initial_course_rad = course
    return goal


class _Handle:
    def __init__(self, request: DriveTrajectory.Goal) -> None:
        self.request = request
        self.terminal = ""

    def abort(self) -> None:
        """Record the abort transition."""
        self.terminal = "abort"


class UgvGoalTest(unittest.TestCase):
    """One trajectory at a time, then arm, play, and disarm."""

    @classmethod
    def setUpClass(cls) -> None:
        """One node. The tests call the goal hooks and do not spin."""
        cls._inited = not rclpy.ok()
        if cls._inited:
            rclpy.init()
        cls.node = UgvGoalServer()

    @classmethod
    def tearDownClass(cls) -> None:
        """Destroy the node, then the context this class started."""
        cls.node.destroy_node()
        if cls._inited and rclpy.ok():
            rclpy.shutdown()

    def setUp(self) -> None:
        """Clear the slot and record drive commands without publishing."""
        node = self.node
        node.release()
        node._on_latch(Bool(data=False))
        node._cancel_disarm_timer()
        node._driving = False
        node._segments = []
        node._t0 = 0.0
        node._on_description(String(data=model_urdf_text("evadersim_rover")))
        node.sleep = self._refuse_sleep
        self.drive: list[tuple[bool, float, float]] = []
        self.disarms: list[bool] = []
        node.controller.publish = lambda active, steer, throttle: self.drive.append(
            (active, float(steer), float(throttle))
        )
        node.ugv.disarm = lambda: self.disarms.append(True) or True
        _link(node.ugv, connected=False, armed=False)
        results = node.set_parameters(
            [Parameter("battery_low_fraction", Parameter.Type.DOUBLE, 0.2)]
        )
        self.assertTrue(all(item.successful for item in results))

    def _refuse_sleep(self, _seconds: float) -> None:
        raise AssertionError("goal wait slept")

    def test_drive_limits_follow_the_rover_description(self) -> None:
        """The heavy URDF gives its own limits. A bad description refuses every trajectory."""
        node = self.node
        node._on_description(String(data=model_urdf_text("evadersim_rover_heavy")))
        self.assertAlmostEqual(node._drive_params.top_speed_mps, 2.25)
        self.assertAlmostEqual(node._drive_params.max_steer_rad, 0.35)
        node._on_description(String(data="<robot name='x'/>"))
        self.assertIsNone(node._drive_params)
        self.assertEqual(
            node._on_goal(_path((0.0, 0.0, 1.0), (1.0, 0.0, 1.0))), GoalResponse.REJECT
        )

    def test_rejects_a_bad_trajectory_or_battery_limit(self) -> None:
        """Shape, speed, course, and the battery limit each reject before the slot is taken."""
        node = self.node
        node.set_parameters([Parameter("battery_low_fraction", Parameter.Type.DOUBLE, 0.0)])
        self.assertEqual(
            node._on_goal(_path((0.0, 0.0, 1.0), (1.0, 0.0, 1.0))), GoalResponse.REJECT
        )
        results = node.set_parameters(
            [Parameter("battery_low_fraction", Parameter.Type.DOUBLE, 0.2)]
        )
        self.assertTrue(all(item.successful for item in results))
        rejected = (
            _path((0.0, 0.0, 1.0)),
            _path((0.0, 0.0, 1.0), (1.0, 0.0, 0.0)),
            _path((0.0, 0.0, 1.0), (0.0, 0.0, 1.0)),
        )
        short = DriveTrajectory.Goal()
        short.x, short.y, short.v = [0.0, 1.0], [0.0], [1.0, 1.0]
        turned = _path((0.0, 0.0, 1.0), (1.0, 0.0, 1.0), course=float("nan"))
        for goal in (short, *rejected, turned):
            self.assertEqual(node._on_goal(goal), GoalResponse.REJECT)
            self.assertFalse(node.is_busy())
        good = _path((0.0, 0.0, 1.0), (10.0, 0.0, 1.0))
        self.assertEqual(node._on_goal(good), GoalResponse.ACCEPT)
        self.assertEqual(node.goal_name(), "DriveTrajectory")
        handle = _Handle(_path((0.0, 0.0, 1.0)))
        result = node._execute(handle)
        self.assertEqual(handle.terminal, "abort")
        self.assertFalse(result.success)
        self.assertFalse(node.is_busy())

    def test_rejects_the_latch_and_a_second_trajectory(self) -> None:
        """The latch wins over a valid path. A running trajectory keeps the slot."""
        node = self.node
        goal = _path((0.0, 0.0, 1.0), (10.0, 0.0, 1.0))
        node._on_latch(Bool(data=True))
        self.assertEqual(node._on_goal(goal), GoalResponse.REJECT)
        self.assertFalse(node.is_busy())
        node._on_latch(Bool(data=False))
        self.assertEqual(node._on_goal(goal), GoalResponse.ACCEPT)
        self.assertEqual(node._on_goal(goal), GoalResponse.REJECT)
        self.assertTrue(node.is_busy())

    def test_operator_latch_preempts_arm_and_a_running_trajectory(self) -> None:
        """A held latch stops startup before DRIVE, ahead of cancel."""
        node = self.node
        goal = _path((0.0, 0.0, 1.0), (10.0, 0.0, 1.0))
        self.assertEqual(node._on_goal(goal), GoalResponse.ACCEPT)
        node._on_latch(Bool(data=True))
        cancel = SimpleNamespace(is_cancel_requested=True)
        self.assertEqual(node.poll(cancel), Stop(Outcome.PREEMPT, "operator latch"))
        _link(node.ugv, connected=True, armed=True)
        self.assertEqual(node._startup(cancel), Stop(Outcome.PREEMPT, "operator latch"))
        self.assertFalse(node._driving)

    def test_startup_arms_when_the_link_is_up(self) -> None:
        """A down link aborts. Cancel during the arm wait ends the goal. An armed rover starts DRIVE."""
        node = self.node
        cancel = SimpleNamespace(is_cancel_requested=True)
        self.assertEqual(node._startup(cancel), Stop(Outcome.ABORT, "ugv arm failed"))
        self.assertFalse(node._driving)
        _link(node.ugv, connected=True, armed=False)
        self.assertEqual(node._startup(cancel), Stop(Outcome.CANCEL, "canceled"))
        self.assertFalse(node._driving)
        _link(node.ugv, connected=True, armed=True)
        self.assertIsNone(node._startup(SimpleNamespace(is_cancel_requested=False)))
        self.assertTrue(node._driving)
        self.assertEqual(node.goal_phase(), "DRIVE")
        self.assertAlmostEqual(node._t0, node.now_s(), delta=1.0)

    def test_plays_each_segment_then_goes_neutral(self) -> None:
        """Each step holds one segment. The last step finishes, and teardown clears the drive."""
        node = self.node
        node._segments = playback_schedule(
            [0.0, 10.0, 10.0], [0.0, 0.0, 10.0], [1.0, 1.0, 1.0], 0.0, node._drive_params
        )
        node._t0 = node.now_s()
        node._driving = True
        first = node._step(None)
        self.assertFalse(first.done)
        self.assertEqual(first.phase, "DRIVE")
        self.assertEqual(
            self.drive[-1], (True, node._segments[0].steer, node._segments[0].throttle)
        )
        node._t0 -= node._segments[0].duration_s
        self.assertFalse(node._step(None).done)
        self.assertEqual(
            self.drive[-1], (True, node._segments[1].steer, node._segments[1].throttle)
        )
        node._t0 -= node._segments[1].duration_s
        sent = len(self.drive)
        self.assertTrue(node._step(None).done)
        self.assertEqual(len(self.drive), sent)
        self.assertEqual(node._teardown(Outcome.SUCCESS, "complete"), "complete")
        self.assertEqual(self.drive[-1], (False, 0.0, 0.0))
        self.assertEqual(node.goal_phase(), "idle")
        self.assertIsNotNone(node._disarm_timer)

    def test_disarm_waits_and_a_new_goal_cancels_it(self) -> None:
        """The disarm timer fires only for the generation that scheduled it, and only while the slot is free."""
        node = self.node
        node._schedule_disarm()
        stale = node._disarm_gen
        self.assertEqual(
            node._on_goal(_path((0.0, 0.0, 1.0), (1.0, 0.0, 1.0))), GoalResponse.ACCEPT
        )
        node._on_disarm(stale)
        self.assertEqual(self.disarms, [])
        node.release()
        node._on_disarm(node._disarm_gen)
        self.assertEqual(self.disarms, [True])
        node._schedule_disarm()
        node._on_goal(_path((0.0, 0.0, 1.0), (2.0, 0.0, 1.0)))
        node._on_disarm(node._disarm_gen)
        self.assertEqual(self.disarms, [True])

    def test_a_zero_disarm_delay_is_not_a_zero_period_timer(self) -> None:
        """Period 0 would spin the executor. A non-positive delay waits one step instead."""
        node = self.node
        results = node.set_parameters([Parameter("disarm_delay_s", Parameter.Type.DOUBLE, 0.0)])
        self.assertTrue(all(item.successful for item in results))
        node._schedule_disarm()
        self.assertIsNotNone(node._disarm_timer)
        self.assertGreater(node._disarm_timer.timer_period_ns, 0)
        node._cancel_disarm_timer()

    def test_a_disarmed_rover_aborts_the_running_segment(self) -> None:
        """Loss of arming matters only while a segment is playing."""
        node = self.node
        self.assertIsNone(node.vehicle_lost())
        node._driving = True
        self.assertEqual(node.vehicle_lost(), "ugv disarmed")
        goal = SimpleNamespace(is_cancel_requested=False)
        self.assertEqual(node.poll(goal), Stop(Outcome.ABORT, "ugv disarmed"))
        _link(node.ugv, connected=True, armed=True)
        self.assertIsNone(node.vehicle_lost())
        goal.is_cancel_requested = True
        self.assertEqual(node.poll(goal), Stop(Outcome.CANCEL, "canceled"))

    def test_operator_latch_arms_when_healthy_and_disarms_on_release(self) -> None:
        """Taking the latch arms a connected, healthy rover; releasing it schedules disarm."""
        node = self.node
        armed_calls: list[bool] = []
        scheduled: list[bool] = []
        orig_cmd_arm = node.ugv.command_arm
        orig_sched = node._schedule_disarm
        node.ugv.command_arm = lambda v: armed_calls.append(bool(v))
        node._schedule_disarm = lambda: scheduled.append(True)
        try:
            _link(node.ugv, connected=True, armed=False)
            node._on_latch(Bool(data=True))
            self.assertEqual(armed_calls, [True])
            self.assertEqual(scheduled, [])

            node._on_latch(Bool(data=False))
            self.assertEqual(scheduled, [True])
        finally:
            node.ugv.command_arm = orig_cmd_arm
            node._schedule_disarm = orig_sched

    def test_preempt_teardown_resets_without_disarm(self) -> None:
        """Latch preempt resets drive state and leaves the rover armed for the operator."""
        node = self.node
        scheduled: list[bool] = []
        orig_sched = node._schedule_disarm
        node._schedule_disarm = lambda: scheduled.append(True)
        try:
            node._driving = True
            node._on_latch(Bool(data=True))
            reason = node._teardown(Outcome.PREEMPT, "operator latch")
            self.assertEqual(reason, "operator latch")
            self.assertFalse(node._driving)
            self.assertEqual(scheduled, [])
            node._on_latch(Bool(data=False))
            scheduled.clear()
            node._teardown(Outcome.PREEMPT, "operator latch")
            self.assertEqual(scheduled, [True])
        finally:
            node._schedule_disarm = orig_sched

    def test_health_tick_schedules_disarm_when_armed_and_idle(self) -> None:
        """An armed, idle rover with a clear latch schedules disarm on health tick."""
        node = self.node
        scheduled: list[bool] = []
        orig_sched = node._schedule_disarm
        node._schedule_disarm = lambda: scheduled.append(True)
        try:
            _link(node.ugv, connected=True, armed=True)
            node.on_health_tick()
            self.assertEqual(scheduled, [True])
            scheduled.clear()
            node._on_latch(Bool(data=True))
            node.on_health_tick()
            self.assertEqual(scheduled, [])
        finally:
            node._schedule_disarm = orig_sched
