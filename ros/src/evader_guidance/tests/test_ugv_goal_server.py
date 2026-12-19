"""DriveTrajectory admission, segment playback, and disarm."""

from __future__ import annotations

import unittest
from collections.abc import Callable

import pytest

pytest.importorskip("rclpy")

import rclpy
from rclpy.action import GoalResponse
from rclpy.parameter import Parameter
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

from evader_guidance.ugv_goal_server import UgvGoalServer
from evader_interfaces.action import DriveTrajectory
from evader_py.vehicles.rover import RoverParams
from evader_ros.mavros import VehicleMavrosClient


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
        self.is_cancel_requested = False
        self.terminal = ""

    def succeed(self) -> None:
        """Record the success transition."""
        self.terminal = "succeed"

    def canceled(self) -> None:
        """Record the cancel transition."""
        self.terminal = "canceled"

    def abort(self) -> None:
        """Record the abort transition."""
        self.terminal = "abort"

    def publish_feedback(self, _feedback: object) -> None:
        """Ignore feedback in unit tests."""


class UgvGoalTest(unittest.TestCase):
    """One trajectory at a time, then arm, play, and disarm."""

    @classmethod
    def setUpClass(cls) -> None:
        """One node. The tests call the goal hooks and do not spin."""
        cls._inited = not rclpy.ok()
        if cls._inited:
            rclpy.init(args=["--ros-args", "-p", "battery_low_fraction:=0.2"])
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
        node.disarm.cancel()
        node._playback = None
        node._last_cmd = None
        node.inputs._on_rover(RoverParams().to_json())
        node.inputs.pose = (0.0, 0.0, 0.0)
        node.sleep = self._refuse_sleep
        self.drive: list[tuple[bool, float, float]] = []
        self.disarms: list[bool] = []
        node.controller.publish = lambda active, steer, throttle: self.drive.append(
            (active, float(steer), float(throttle))
        )
        node.ugv.disarm = lambda: self.disarms.append(True) or True
        _link(node.ugv, connected=False, armed=False)

    def _refuse_sleep(self, _seconds: float) -> None:
        raise AssertionError("goal wait slept")

    def _run(
        self, goal: DriveTrajectory.Goal, on_sleep: Callable[[_Handle, float], None]
    ) -> tuple[_Handle, DriveTrajectory.Result, list[tuple[str, float]]]:
        """Admit and execute ``goal``. Each loop sleep records the phase, then runs ``on_sleep``."""
        node = self.node
        self.assertEqual(node._on_goal(goal), GoalResponse.ACCEPT)
        handle = _Handle(goal)
        sleeps: list[tuple[str, float]] = []

        def sleep(seconds: float) -> None:
            sleeps.append((node.goal_phase(), seconds))
            if len(sleeps) > 20:
                raise AssertionError("goal did not finish")
            on_sleep(handle, seconds)

        node.sleep = sleep
        result = node._execute(handle)
        node.sleep = self._refuse_sleep
        return handle, result, sleeps

    def test_drive_limits_follow_the_rover_description(self) -> None:
        """A new rover model updates limits. A bad model refuses every trajectory."""
        node = self.node
        node.inputs._on_rover(RoverParams(top_speed_mps=2.25, max_steer_rad=0.35).to_json())
        self.assertAlmostEqual(node.inputs.drive_params.top_speed_mps, 2.25)
        self.assertAlmostEqual(node.inputs.drive_params.max_steer_rad, 0.35)
        node.inputs._on_rover("not json")
        self.assertIsNone(node.inputs.drive_params)
        self.assertEqual(
            node._on_goal(_path((0.0, 0.0, 1.0), (1.0, 0.0, 1.0))), GoalResponse.REJECT
        )

    def test_rejects_a_bad_trajectory(self) -> None:
        """Empty, mismatched, non-positive speed, or non-finite samples reject before taking the slot."""
        node = self.node
        rejected = (
            _path(),
            _path((0.0, 0.0, 1.0), (1.0, 0.0, 0.0)),
            _path((float("nan"), 0.0, 1.0)),
        )
        short = DriveTrajectory.Goal()
        short.x, short.y, short.v = [0.0, 1.0], [0.0], [1.0, 1.0]
        for goal in (short, *rejected):
            self.assertEqual(node._on_goal(goal), GoalResponse.REJECT)
            self.assertFalse(node.is_busy())
        good = _path((0.0, 0.0, 1.0), (10.0, 0.0, 1.0))
        self.assertEqual(node._on_goal(good), GoalResponse.ACCEPT)
        self.assertEqual(node.goal_name(), "DriveTrajectory")
        handle = _Handle(_path())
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
        """A held latch stops the goal ahead of cancel, during the arm wait or while driving."""
        node = self.node
        goal = _path((0.0, 0.0, 1.0), (10.0, 0.0, 1.0))

        def latch_and_cancel(handle: _Handle, _seconds: float) -> None:
            node._on_latch(Bool(data=True))
            handle.is_cancel_requested = True

        _link(node.ugv, connected=True, armed=False)
        handle, result, sleeps = self._run(goal, latch_and_cancel)
        self.assertEqual((handle.terminal, result.message), ("abort", "operator latch"))
        self.assertEqual(sleeps, [("idle", 0.2)])
        node._on_latch(Bool(data=False))

        _link(node.ugv, connected=True, armed=True)
        handle, result, sleeps = self._run(goal, latch_and_cancel)
        self.assertEqual((handle.terminal, result.message), ("abort", "operator latch"))
        self.assertEqual(sleeps, [("DRIVE", node.step_period_s())])
        self.assertEqual(node.goal_phase(), "idle")

    def test_startup_arms_when_the_link_is_up(self) -> None:
        """A down link aborts. Cancel during the arm wait ends the goal. An armed rover drives."""
        node = self.node
        goal = _path((0.0, 0.0, 1.0), (10.0, 0.0, 1.0))
        armed: list[bool] = []
        node.ugv.command_arm = armed.append

        def cancel(handle: _Handle, _seconds: float) -> None:
            handle.is_cancel_requested = True

        handle, result, sleeps = self._run(goal, cancel)
        self.assertEqual((handle.terminal, result.message), ("abort", "ugv arm failed"))
        self.assertEqual((sleeps, armed), ([], []))

        _link(node.ugv, connected=True, armed=False)
        handle, result, sleeps = self._run(goal, cancel)
        self.assertEqual((handle.terminal, result.message), ("canceled", "canceled"))
        self.assertEqual((sleeps, armed), ([("idle", 0.2)], [True]))

        _link(node.ugv, connected=True, armed=True)
        handle, result, sleeps = self._run(goal, cancel)
        self.assertEqual(handle.terminal, "canceled")
        self.assertEqual(sleeps, [("DRIVE", node.step_period_s())])

    def test_plays_each_segment_then_goes_neutral(self) -> None:
        """Each step tracks the active waypoint from pose. Reaching the last finishes, and teardown clears drive."""
        node = self.node
        _link(node.ugv, connected=True, armed=True)
        poses = [(10.0, 0.0, 0.0), (10.0, 10.0, 0.0)]
        commands: list[tuple[bool, float, float]] = []
        indices: list[int] = []

        def advance(_handle: _Handle, _seconds: float) -> None:
            commands.append(self.drive[-1])
            indices.append(node._playback.index)
            node.inputs.pose = poses.pop(0)

        handle, result, sleeps = self._run(_path((10.0, 0.0, 1.0), (10.0, 10.0, 1.0)), advance)
        self.assertEqual(
            (handle.terminal, result.success, result.message), ("succeed", True, "complete")
        )
        self.assertEqual(len(sleeps), 2)
        self.assertTrue(commands[0][0])
        self.assertGreater(commands[0][2], 0.0)
        self.assertEqual(indices, [0, 1])
        self.assertEqual(self.drive[-1], (False, 0.0, 0.0))
        self.assertEqual(node.goal_phase(), "idle")
        self.assertTrue(node.disarm.pending())
        self.assertFalse(node.is_busy())

    def test_disarm_waits_and_a_new_goal_cancels_it(self) -> None:
        """The disarm timer fires only for the generation that scheduled it, and only while the slot is free."""
        node = self.node
        node.disarm.schedule()
        stale = node.disarm._gen
        self.assertEqual(
            node._on_goal(_path((0.0, 0.0, 1.0), (1.0, 0.0, 1.0))), GoalResponse.ACCEPT
        )
        node.disarm._fire(stale)
        self.assertEqual(self.disarms, [])
        node.release()
        node.disarm._fire(node.disarm._gen)
        self.assertEqual(self.disarms, [True])
        node.disarm.schedule()
        node._on_goal(_path((0.0, 0.0, 1.0), (2.0, 0.0, 1.0)))
        node.disarm._fire(node.disarm._gen)
        self.assertEqual(self.disarms, [True])

    def test_a_zero_disarm_delay_is_not_a_zero_period_timer(self) -> None:
        """Period 0 would spin the executor. A non-positive delay waits one step instead."""
        node = self.node
        results = node.set_parameters([Parameter("disarm_delay_s", Parameter.Type.DOUBLE, 0.0)])
        self.assertTrue(all(item.successful for item in results))
        node.disarm.schedule()
        self.assertIsNotNone(node.disarm._timer)
        self.assertGreater(node.disarm._timer.timer_period_ns, 0)
        node.disarm.cancel()

    def test_a_disarmed_rover_aborts_the_running_segment(self) -> None:
        """Loss of arming while driving aborts. A cancel on the same pass wins."""
        node = self.node
        goal = _path((0.0, 0.0, 1.0), (10.0, 0.0, 1.0))

        def disarm(_handle: _Handle, _seconds: float) -> None:
            _link(node.ugv, connected=True, armed=False)

        _link(node.ugv, connected=True, armed=True)
        handle, result, _ = self._run(goal, disarm)
        self.assertEqual((handle.terminal, result.message), ("abort", "ugv disarmed"))

        def disarm_and_cancel(handle: _Handle, _seconds: float) -> None:
            _link(node.ugv, connected=True, armed=False)
            handle.is_cancel_requested = True

        _link(node.ugv, connected=True, armed=True)
        handle, result, _ = self._run(goal, disarm_and_cancel)
        self.assertEqual((handle.terminal, result.message), ("canceled", "canceled"))

    def test_operator_latch_arms_when_healthy_and_disarms_on_release(self) -> None:
        """Taking the latch arms a connected, healthy rover; releasing it schedules disarm."""
        node = self.node
        armed_calls: list[bool] = []
        scheduled: list[bool] = []
        orig_cmd_arm = node.ugv.command_arm
        orig_sched = node.disarm.schedule
        node.ugv.command_arm = lambda v: armed_calls.append(bool(v))
        node.disarm.schedule = lambda: scheduled.append(True)
        try:
            _link(node.ugv, connected=True, armed=False)
            node._on_latch(Bool(data=True))
            self.assertEqual(armed_calls, [True])
            self.assertEqual(scheduled, [])

            node._on_latch(Bool(data=False))
            self.assertEqual(scheduled, [True])
        finally:
            node.ugv.command_arm = orig_cmd_arm
            node.disarm.schedule = orig_sched

    def test_preempt_teardown_resets_without_disarm(self) -> None:
        """Latch preempt neutrals the drive and leaves the rover armed for the operator."""
        node = self.node
        scheduled: list[bool] = []
        orig_sched = node.disarm.schedule
        node.disarm.schedule = lambda: scheduled.append(True)
        try:
            _link(node.ugv, connected=True, armed=True)
            _, result, _ = self._run(
                _path((0.0, 0.0, 1.0), (10.0, 0.0, 1.0)),
                lambda _handle, _seconds: node._on_latch(Bool(data=True)),
            )
            self.assertEqual(result.message, "operator latch")
            self.assertEqual(self.drive[-1], (False, 0.0, 0.0))
            self.assertEqual(node.goal_phase(), "idle")
            self.assertEqual(scheduled, [])
        finally:
            node.disarm.schedule = orig_sched

    def test_health_tick_schedules_disarm_when_armed_and_idle(self) -> None:
        """An armed, idle rover with a clear latch schedules disarm on health tick."""
        node = self.node
        scheduled: list[bool] = []
        orig_sched = node.disarm.schedule
        node.disarm.schedule = lambda: scheduled.append(True)
        try:
            _link(node.ugv, connected=True, armed=True)
            node.on_health_tick()
            self.assertEqual(scheduled, [True])
            scheduled.clear()
            node._on_latch(Bool(data=True))
            node.on_health_tick()
            self.assertEqual(scheduled, [])
        finally:
            node.disarm.schedule = orig_sched

    def test_low_power_stops_an_idle_rover_unless_latched(self) -> None:
        """Idle low power sends neutral drive and a disarm; a held latch refuses it."""
        node = self.node
        sent: list[bool] = []
        node.ugv.command_arm = sent.append
        node._on_latch(Bool(data=True))
        self.assertFalse(node._on_low_power(Trigger.Request(), Trigger.Response()).success)
        node._on_latch(Bool(data=False))
        self.assertTrue(node._on_low_power(Trigger.Request(), Trigger.Response()).success)
        self.assertEqual(sent[-1], False)
        self.assertEqual(self.drive[-1], (False, 0.0, 0.0))

    def test_controller_step_error_aborts_and_tears_down(self) -> None:
        """An exception from the controller step aborts the goal, neutrals drive, and frees the slot."""
        node = self.node
        goal = _path((0.0, 0.0, 1.0), (10.0, 0.0, 1.0))
        self.assertEqual(node._on_goal(goal), GoalResponse.ACCEPT)
        _link(node.ugv, connected=True, armed=True)
        orig_step = node.controller.step_feedback

        def boom(*_args: object) -> None:
            raise RuntimeError("controller boom")

        node.controller.step_feedback = boom
        try:
            handle = _Handle(goal)
            result = node._execute(handle)
        finally:
            node.controller.step_feedback = orig_step
        self.assertEqual(handle.terminal, "abort")
        self.assertFalse(result.success)
        self.assertEqual(result.message, "controller boom")
        self.assertEqual(self.drive[-1], (False, 0.0, 0.0))
        self.assertEqual(node.goal_phase(), "idle")
        self.assertTrue(node.disarm.pending())
        self.assertFalse(node.is_busy())

    def test_controller_teardown_error_still_aborts_and_releases_slot(self) -> None:
        """An exception during controller teardown appends the error, aborts, and still frees the slot."""
        node = self.node
        goal = _path((0.0, 0.0, 1.0), (10.0, 0.0, 1.0))
        self.assertEqual(node._on_goal(goal), GoalResponse.ACCEPT)
        _link(node.ugv, connected=True, armed=True)
        orig_step = node.controller.step_feedback
        orig_clear = node.controller.clear_debug

        def step_boom(*_args: object) -> None:
            raise RuntimeError("step boom")

        def clear_boom() -> None:
            raise RuntimeError("debug boom")

        node.controller.step_feedback = step_boom
        node.controller.clear_debug = clear_boom
        try:
            handle = _Handle(goal)
            result = node._execute(handle)
        finally:
            node.controller.step_feedback = orig_step
            node.controller.clear_debug = orig_clear
        self.assertEqual(handle.terminal, "abort")
        self.assertFalse(result.success)
        self.assertEqual(result.message, "step boom; teardown failed: debug boom")
        self.assertFalse(node.is_busy())
