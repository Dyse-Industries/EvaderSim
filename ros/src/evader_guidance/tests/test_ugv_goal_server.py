"""DriveTrajectory admission, segment playback, and disarm."""

from __future__ import annotations

import unittest
from types import SimpleNamespace

import pytest

pytest.importorskip("rclpy")

import rclpy
from mavros_msgs.msg import RCIn
from rclpy.action import GoalResponse
from rclpy.parameter import Parameter
from std_msgs.msg import Bool

from evader_guidance.goal_server_base import Outcome, Stop
from evader_guidance.mavros_core import VehicleMavrosClient
from evader_guidance.ugv_goal_server import UgvGoalServer
from evader_interfaces.action import DriveTrajectory
from evader_py.goals import GoalBuilder, enu_drive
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
        node._index = 0
        node.sleep = self._refuse_sleep
        self.drive: list[tuple[bool, float, float]] = []
        self.disarms: list[bool] = []
        node._publish = lambda active, steer, throttle: self.drive.append(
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
        """A held latch stops startup before DRIVE, ahead of cancel and a land request."""
        node = self.node
        goal = _path((0.0, 0.0, 1.0), (10.0, 0.0, 1.0))
        self.assertEqual(node._on_goal(goal), GoalResponse.ACCEPT)
        self.assertTrue(node.request_land())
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
        self.assertEqual(node._index, 0)

    def test_plays_each_segment_then_goes_neutral(self) -> None:
        """Each step holds one segment. The last step finishes, and teardown clears the drive."""
        node = self.node
        node._segments = playback_schedule(
            [0.0, 10.0, 10.0], [0.0, 0.0, 10.0], [1.0, 1.0, 1.0], 0.0
        )
        node._index = 0
        node._seg_t0 = node.now_s()
        node._driving = True
        first = node._step(None)
        self.assertFalse(first.done)
        self.assertEqual(first.phase, "DRIVE")
        self.assertEqual(
            self.drive[-1], (True, node._segments[0].steer, node._segments[0].throttle)
        )
        node._seg_t0 -= node._segments[0].duration_s
        self.assertFalse(node._step(None).done)
        self.assertEqual(node._index, 1)
        node._seg_t0 -= node._segments[1].duration_s
        self.assertTrue(node._step(None).done)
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

    def test_a_held_rudder_corner_arms_and_the_left_corner_does_not(self) -> None:
        """Full right with throttle at trim arms after the hold. Full left does not."""
        node = self.node
        results = node.set_parameters(
            [
                Parameter("steer_channel", Parameter.Type.INTEGER, 1),
                Parameter("throttle_channel", Parameter.Type.INTEGER, 3),
                Parameter("steer_rc", Parameter.Type.INTEGER_ARRAY, [1000, 1500, 2000, 30]),
                Parameter("throttle_rc", Parameter.Type.INTEGER_ARRAY, [1000, 1500, 2000, 30]),
            ]
        )
        self.assertTrue(all(item.successful for item in results))
        node._rc = None
        calls: list[bool] = []
        node.ugv.command_arm = lambda value: calls.append(bool(value))
        _link(node.ugv, connected=True, armed=False)
        held = _rc(2000, 1500)
        node._arm_hold_t0 = node.now_s()
        node._on_rc(held)
        self.assertEqual(calls, [])
        node._arm_hold_t0 = node.now_s() - 3.0
        node._on_rc(held)
        self.assertEqual(calls, [True])
        node._on_rc(_rc(1000, 1500))
        self.assertEqual(calls, [True])
        self.assertIsNone(node._arm_hold_t0)
        _link(node.ugv, connected=True, armed=True)
        node._on_rc(held)
        self.assertEqual(calls, [True])

    def test_track_rectangle_and_seed0_asterisk_are_accepted(self) -> None:
        """The default track paths are commands. The shape does not have to be exact."""
        node = self.node
        pose = {"n": 3.0, "e": 0.0, "yaw_deg": 0.0}
        for shape in ("rectangle", "asterisk"):
            goals = GoalBuilder.guidance(shape, "small", "nominal", pose=pose, seed=0)
            trajectory = next(
                goal["content"]["trajectory"] for goal in goals if goal["name"] == "drive_path"
            )
            east, north, speeds, course = enu_drive(pose, trajectory, float(trajectory[0][2]))
            goal = DriveTrajectory.Goal()
            goal.x, goal.y, goal.v = east, north, speeds
            goal.initial_course_rad = course
            with self.subTest(shape=shape):
                node.release()
                self.assertEqual(node._on_goal(goal), GoalResponse.ACCEPT)
                self.assertTrue(node.is_busy())


def _rc(steer: int, throttle: int) -> RCIn:
    msg = RCIn()
    msg.channels = [0] * 8
    msg.channels[0] = steer
    msg.channels[2] = throttle
    return msg
