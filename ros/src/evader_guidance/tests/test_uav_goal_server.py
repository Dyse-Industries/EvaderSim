"""HoverAt and FollowCar admission, phase changes, and teardown."""

from __future__ import annotations

import math
import unittest
from types import SimpleNamespace

import pytest

pytest.importorskip("rclpy")

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.action import GoalResponse
from rclpy.parameter import Parameter
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

from evader_guidance.goal_server_base import Outcome, Stop
from evader_guidance.mavros_core import VehicleMavrosClient
from evader_guidance.uav_goal_server import UavGoalServer
from evader_interfaces.action import FollowCar, HoverAt
from evader_interfaces.msg import TrackStatus


def _link(client: VehicleMavrosClient, *, connected: bool, armed: bool, mode: str) -> None:
    with client._lock:
        client._connected, client._armed, client._mode, client._percentage = (
            connected,
            armed,
            mode,
            None,
        )


def _pose(node: UavGoalServer, x: float, y: float, z: float) -> None:
    msg = PoseStamped()
    msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = x, y, z
    msg.pose.orientation.w = 1.0
    with node.uav._lock:
        node.uav._pose = msg


class _Handle:
    def __init__(self, request: object) -> None:
        self.request, self.terminal = request, ""

    def abort(self) -> None:
        """Record the abort transition."""
        self.terminal = "abort"


class UavGoalTest(unittest.TestCase):
    """One quad goal at a time, then GOTO, HOLD, or FOLLOW."""

    @classmethod
    def setUpClass(cls) -> None:
        """One node. The tests call the goal hooks and do not spin."""
        cls._inited = not rclpy.ok()
        if cls._inited:
            rclpy.init()
        cls.node = UavGoalServer()

    @classmethod
    def tearDownClass(cls) -> None:
        """Destroy the node, then the context this class started."""
        cls.node.destroy_node()
        if cls._inited and rclpy.ok():
            rclpy.shutdown()

    def setUp(self) -> None:
        """Clear the slot and stub the calls that would wait on MAVROS."""
        node = self.node
        node.release()
        node._on_latch(Bool(data=False))
        node._shutdown_done = False
        node._airborne = False
        node._phase = node._run_phase = ""
        node._landing = False
        node.sleep = self._refuse_sleep
        node.uav.request_pose_rates = lambda _hz: True
        node.uav.takeoff = lambda _h: True
        node._managed.up = lambda: None
        self.down, self.landed = [], []
        node._managed.down = lambda: self.down.append(True)
        node._land_now = lambda: self.landed.append(True) or True
        _link(node.uav, connected=False, armed=False, mode="")
        _link(node.ugv, connected=False, armed=False, mode="")
        self._params(0.2, 20.0, [0.0, 5.0])
        node._apply_fraction()

    def _refuse_sleep(self, _seconds: float) -> None:
        raise AssertionError("goal wait slept")

    def _params(self, fraction: float, height: float, trail: list[float]) -> None:
        results = self.node.set_parameters(
            [
                Parameter("battery_low_fraction", Parameter.Type.DOUBLE, fraction),
                Parameter("follow.height_m", Parameter.Type.DOUBLE, height),
                Parameter("follow.trail_m", Parameter.Type.DOUBLE_ARRAY, trail),
            ]
        )
        self.assertTrue(all(item.successful for item in results))

    def test_rejects_a_bad_fraction_or_follow_gains(self) -> None:
        """HoverAt and FollowCar need a battery limit. FollowCar also needs a trail and a height."""
        node = self.node
        self._params(0.0, 20.0, [0.0, 5.0])
        self.assertEqual(node._on_hover(HoverAt.Goal()), GoalResponse.REJECT)
        self.assertEqual(node._on_follow(FollowCar.Goal()), GoalResponse.REJECT)
        self.assertFalse(node.is_busy())
        self._params(0.2, 0.0, [1.0])
        self.assertEqual(node._on_follow(FollowCar.Goal()), GoalResponse.REJECT)
        self._params(0.2, 20.0, [0.0, 5.0])
        self.assertEqual(node._on_follow(FollowCar.Goal()), GoalResponse.ACCEPT)
        self._params(0.2, -1.0, [0.0, 5.0])
        handle = _Handle(FollowCar.Goal())
        result = node._execute_follow(handle)
        self.assertEqual(handle.terminal, "abort")
        self.assertFalse(result.success)
        self.assertIn("follow.height_m", result.message)
        self.assertFalse(node.is_busy())

    def test_rejects_the_latch_and_a_second_goal(self) -> None:
        """The latch blocks both goals. Either goal holds the slot against the other."""
        node = self.node
        node._on_latch(Bool(data=True))
        self.assertEqual(node._on_hover(HoverAt.Goal()), GoalResponse.REJECT)
        self.assertEqual(node._on_follow(FollowCar.Goal()), GoalResponse.REJECT)
        node._on_latch(Bool(data=False))
        self.assertEqual(node._on_hover(HoverAt.Goal()), GoalResponse.ACCEPT)
        self.assertEqual(node.goal_name(), "HoverAt")
        self.assertEqual(node._on_follow(FollowCar.Goal()), GoalResponse.REJECT)
        node.release()
        self.assertEqual(node._on_follow(FollowCar.Goal()), GoalResponse.ACCEPT)
        self.assertEqual(node.goal_name(), "FollowCar")
        self.assertEqual(node._on_hover(HoverAt.Goal()), GoalResponse.REJECT)
        response = Trigger.Response()
        node._on_land(Trigger.Request(), response)
        self.assertEqual(response.message, "land requested")
        self.assertTrue(node.is_land_requested())
        self.assertEqual(self.landed, [])

    def test_hover_reaches_hold_and_cancel_ends(self) -> None:
        """GOTO becomes HOLD inside the arrive radius. Cancel ends without waiting for that HOLD."""
        node = self.node
        _pose(node, 10.0, 0.0, 2.0)
        goal = HoverAt.Goal()
        goal.target.pose.position.z, goal.hold_s = 2.0, 1.0
        node._arm_hover(goal)
        node._phase, node._phase_t0 = "GOTO", node.now_s()
        moving = SimpleNamespace(is_cancel_requested=False)
        step = node._step_hover(moving)
        self.assertEqual((step.phase, step.done), ("GOTO", False))
        self.assertEqual(
            node.poll(SimpleNamespace(is_cancel_requested=True)), Stop(Outcome.CANCEL, "canceled")
        )
        _pose(node, 0.0, 0.0, 2.0)
        step = node._step_hover(moving)
        self.assertEqual((step.phase, step.done), ("HOLD", False))
        node._phase_t0 = node.now_s() - 1.0
        self.assertFalse(node._step_hover(SimpleNamespace(is_cancel_requested=True)).done)
        self.assertTrue(node._step_hover(moving).done)

    def test_land_stops_the_hover_stream_before_the_mode_change(self) -> None:
        """LAND is commanded only after the setpoint controller is stopped."""
        node = self.node
        order: list[str] = []
        saved = (node._set_idle, node._log, node._managed.down, node.uav.land, node._wait_disarm)
        node._set_idle = lambda: order.append("idle")
        node._log = lambda phase: order.append(phase)
        node._managed.down = lambda: order.append("down")
        node.uav.land = lambda: order.append("land") or True
        node._wait_disarm = lambda: order.append("disarm") or True
        try:
            self.assertTrue(UavGoalServer._land_now(node))
            self.assertEqual(order, ["idle", "LAND", "down", "land", "disarm"])
            self.assertFalse(node._airborne)
        finally:
            node._set_idle, node._log, node._managed.down, node.uav.land, node._wait_disarm = saved

    def test_follow_runs_until_its_duration_and_cancel_stops_it(self) -> None:
        """A zero duration follows until cancel. A positive duration ends the step."""
        node = self.node
        self.assertIsNone(node._load_gains())
        request = FollowCar.Goal()
        request.duration_s = 0.0
        node._arm_follow(request)
        node._phase, node._phase_t0 = "FOLLOW", node.now_s()
        self.assertFalse(node._step_follow(SimpleNamespace()).done)
        node._duration_s, node._phase_t0 = 4.0, node.now_s() - 4.0
        self.assertTrue(node._step_follow(SimpleNamespace()).done)
        self.assertEqual(node.goal_phase(), "FOLLOW")
        self.assertEqual(
            node.poll(SimpleNamespace(is_cancel_requested=True)), Stop(Outcome.CANCEL, "canceled")
        )

    def test_operator_latch_preempts_a_running_goal(self) -> None:
        """The held latch preempts GOTO, HOLD, and FOLLOW ahead of cancel, land, and battery."""
        node = self.node
        self.assertEqual(node._on_hover(HoverAt.Goal()), GoalResponse.ACCEPT)
        self.assertTrue(node.request_land())
        _link(node.uav, connected=True, armed=True, mode="GUIDED")
        with node.uav._lock:
            node.uav._percentage = 0.05
        node._on_latch(Bool(data=True))
        node._airborne = True
        cancel = SimpleNamespace(is_cancel_requested=True)
        stop = None
        for run_phase, phase in (("GOTO", "GOTO"), ("GOTO", "HOLD"), ("FOLLOW", "FOLLOW")):
            node._run_phase, node._phase = run_phase, phase
            stop = node.poll(cancel)
            self.assertEqual(stop, Stop(Outcome.PREEMPT, "operator latch"))
        self.assertEqual(node._teardown(stop.outcome, stop.reason), "operator latch")
        self.assertEqual(self.landed, [])
        self.assertEqual(node._phase, "idle")
        self.assertEqual(self.down, [True])
        self.assertFalse(node._airborne)

    def test_teardown_holds_a_cancel_and_lands_a_battery(self) -> None:
        """Cancel in GOTO, HOLD, or FOLLOW keeps the hover. A battery abort lands."""
        node = self.node
        _link(node.uav, connected=True, armed=True, mode="GUIDED")
        node._airborne, node._run_phase, node._phase = True, "GOTO", "GOTO"
        self.assertEqual(node._teardown(Outcome.CANCEL, "canceled"), "canceled")
        self.assertEqual(node._phase, "HOLD")
        self.assertEqual(self.landed, [])
        node._phase = "HOLD"
        self.assertEqual(node._teardown(Outcome.CANCEL, "canceled"), "canceled")
        self.assertEqual(self.landed, [])
        node._run_phase, node._phase = "FOLLOW", "FOLLOW"
        self.assertEqual(node._teardown(Outcome.CANCEL, "canceled"), "canceled")
        self.assertEqual(node._phase, "HOLD")
        self.assertEqual(
            node._teardown(Outcome.ABORT, "battery low: uav"), "battery low: uav; landed"
        )

    def test_startup_begins_in_the_air_or_aborts(self) -> None:
        """An airborne GUIDED quad skips takeoff. Takeoff, lifecycle, battery, or a FollowCar cancel ends it."""
        node = self.node
        goal = SimpleNamespace(is_cancel_requested=False)
        _link(node.uav, connected=True, armed=True, mode="GUIDED")
        _pose(node, 0.0, 0.0, 5.0)
        node._arm_hover(HoverAt.Goal())
        self.assertIsNone(node._startup(goal))
        self.assertEqual(node._phase, "GOTO")
        self.assertTrue(node._airborne)
        self.assertIsNone(node._load_gains())
        node._arm_follow(FollowCar.Goal())
        self.assertIsNone(node._startup(goal))
        self.assertEqual(node._phase, "FOLLOW")
        _pose(node, 0.0, 0.0, 0.0)
        node._arm_hover(HoverAt.Goal())
        node.uav.takeoff = lambda _h: False
        self.assertEqual(node._startup(goal), Stop(Outcome.ABORT, "TAKEOFF: rejected"))
        node._managed.up = lambda: "/uav/beacon_detector: configure failed"
        stop = node._startup(goal)
        self.assertEqual(
            (stop.outcome, stop.reason), (Outcome.ABORT, "/uav/beacon_detector: configure failed")
        )
        with node.uav._lock:
            node.uav._percentage = 0.05
        self.assertEqual(node._startup(goal), Stop(Outcome.ABORT, "battery low: uav"))
        with node.uav._lock:
            node.uav._percentage, node.uav._connected = None, False
        node._arm_follow(FollowCar.Goal())
        goal.is_cancel_requested = True
        self.assertEqual(node._startup(goal), Stop(Outcome.CANCEL, "canceled"))
        node.release()
        _link(node.uav, connected=False, armed=False, mode="")
        response = Trigger.Response()
        node._on_land(Trigger.Request(), response)
        self.assertEqual(response.message, "already on ground")
        _link(node.uav, connected=True, armed=True, mode="GUIDED")
        node._on_land(Trigger.Request(), response)
        self.assertEqual(response.message, "LAND: disarmed")

    def test_a_failed_takeoff_does_not_leave_the_hover_stream(self) -> None:
        """Takeoff rejected, or a climb that never arrives, idles the controller."""
        node = self.node
        goal = SimpleNamespace(is_cancel_requested=False, publish_feedback=lambda _fb: None)
        _link(node.uav, connected=True, armed=True, mode="GUIDED")
        _pose(node, 0.0, 0.0, 0.0)
        hover = HoverAt.Goal()
        hover.target.pose.position.z = 2.0
        node._arm_hover(hover)
        node.uav.takeoff = lambda _h: False
        stop = node._startup(goal)
        self.assertEqual(stop, Stop(Outcome.ABORT, "TAKEOFF: rejected"))
        node._teardown(stop.outcome, stop.reason)
        with self.subTest(case="rejected"):
            self.assertEqual(node._phase, "idle")
            self.assertEqual(self.down, [True])
            self.assertEqual(self.landed, [])
            self.assertFalse(node._airborne)

        self.down.clear()
        node.release()
        _pose(node, 0.0, 0.0, 0.0)
        _link(node.uav, connected=True, armed=True, mode="GUIDED")
        hover.target.pose.position.z = 20.0
        node._arm_hover(hover)
        node.uav.takeoff = lambda _h: True
        node.set_parameters([Parameter("phase_timeout_s", Parameter.Type.DOUBLE, 1.0)])
        clock = {"t": node.now_s()}
        node.now_s = lambda: clock["t"]
        node.sleep = lambda dt: clock.__setitem__("t", clock["t"] + max(0.0, float(dt)))
        try:
            stop = node._startup(goal)
        finally:
            del node.now_s
            del node.sleep
            node.set_parameters([Parameter("phase_timeout_s", Parameter.Type.DOUBLE, 120.0)])
        self.assertIsNotNone(stop)
        self.assertEqual(stop.outcome, Outcome.ABORT)
        self.assertIn("TAKEOFF", stop.reason)
        node._teardown(stop.outcome, stop.reason)
        with self.subTest(case="climb"):
            self.assertEqual(node._phase, "idle")
            self.assertEqual(self.down, [True])
            self.assertFalse(node._airborne)

    def test_low_altitude_still_takes_off_to_the_target(self) -> None:
        """A pose just above arrive_radius_m still takes off when the target is much higher."""
        node = self.node
        calls: list[float] = []
        node.uav.takeoff = lambda height: calls.append(float(height)) or True
        _link(node.uav, connected=True, armed=True, mode="GUIDED")
        _pose(node, 0.0, 0.0, 0.51)
        hover = HoverAt.Goal()
        hover.target.pose.position.z = 20.0
        node._arm_hover(hover)
        self.assertIsNone(node._startup(SimpleNamespace(is_cancel_requested=False)))
        self.assertEqual(calls, [20.0])

    def test_hover_rejects_a_bad_height_or_hold(self) -> None:
        """A positive finite height and a non-negative finite hold are required."""
        node = self.node
        good = HoverAt.Goal()
        good.target.pose.position.z = 2.0
        good.hold_s = 0.0
        self.assertEqual(node._on_hover(good), GoalResponse.ACCEPT)
        node.release()
        for z, hold in ((0.0, 0.0), (-3.0, 0.0), (math.nan, 0.0), (2.0, -1.0), (2.0, math.nan)):
            goal = HoverAt.Goal()
            goal.target.pose.position.z = z
            goal.hold_s = hold
            self.assertEqual(node._on_hover(goal), GoalResponse.REJECT, msg=f"z={z} hold={hold}")
            self.assertFalse(node.is_busy())

    def test_arrive_radius_boundary_ends_within_the_phase_timeout(self) -> None:
        """Distance equal to arrive_radius_m reaches HOLD, or GOTO times out."""
        node = self.node
        _link(node.uav, connected=True, armed=True, mode="GUIDED")
        _pose(node, 0.0, 0.0, 2.0)
        hover = HoverAt.Goal()
        hover.target.pose.position.x = 0.5
        hover.target.pose.position.z = 2.0
        hover.hold_s = 0.0
        node._arm_hover(hover)
        goal = SimpleNamespace(is_cancel_requested=False)
        self.assertIsNone(node._startup(goal))
        node.set_parameters([Parameter("phase_timeout_s", Parameter.Type.DOUBLE, 1.0)])
        clock = {"t": node.now_s()}
        node.now_s = lambda: clock["t"]
        node.sleep = lambda dt: clock.__setitem__("t", clock["t"] + max(0.0, float(dt)))
        sample = None
        stop = None
        try:
            limit = float(node.get_parameter("phase_timeout_s").value)
            t0 = node.now_s()
            while node.now_s() - t0 <= limit:
                stop = node.poll(goal)
                if stop is not None:
                    break
                sample = node._step_hover(goal)
                if sample.done:
                    break
                node.sleep(node.step_period_s())
        finally:
            del node.now_s
            del node.sleep
            node.set_parameters([Parameter("phase_timeout_s", Parameter.Type.DOUBLE, 120.0)])
        timed_out = stop is not None and stop.outcome is Outcome.ABORT and "timeout" in stop.reason
        self.assertTrue((sample is not None and sample.done) or timed_out)

    def test_follow_rejects_a_non_finite_duration_and_keeps_zero(self) -> None:
        """Zero duration follows until cancel. A negative or NaN duration is rejected."""
        node = self.node
        zero = FollowCar.Goal()
        zero.duration_s = 0.0
        self.assertEqual(node._on_follow(zero), GoalResponse.ACCEPT)
        node.release()
        for duration in (-1.0, math.nan):
            goal = FollowCar.Goal()
            goal.duration_s = duration
            self.assertEqual(node._on_follow(goal), GoalResponse.REJECT)
            self.assertFalse(node.is_busy())

    def test_track_loss_does_not_end_follow_and_cancel_holds(self) -> None:
        """LOST leaves FollowCar running. Cancel holds and does not land."""
        node = self.node
        _link(node.uav, connected=True, armed=True, mode="GUIDED")
        request = FollowCar.Goal()
        request.duration_s = 0.0
        node._arm_follow(request)
        node._phase = "FOLLOW"
        node._airborne = True
        lost = TrackStatus()
        lost.state = TrackStatus.LOST
        node._on_track(lost)
        self.assertFalse(node._step_follow(SimpleNamespace(is_cancel_requested=False)).done)
        stop = node.poll(SimpleNamespace(is_cancel_requested=True))
        self.assertEqual(stop, Stop(Outcome.CANCEL, "canceled"))
        self.assertEqual(node._teardown(stop.outcome, stop.reason), "canceled")
        self.assertEqual(node._phase, "HOLD")
        self.assertEqual(self.landed, [])
        self.assertEqual(self.down, [])

    def test_health_tick_keeps_the_battery_reason(self) -> None:
        """A low battery during a goal aborts as battery low, including after the health tick."""
        node = self.node
        self.assertEqual(node._on_hover(HoverAt.Goal()), GoalResponse.ACCEPT)
        _link(node.uav, connected=True, armed=True, mode="GUIDED")
        with node.uav._lock:
            node.uav._percentage = 0.05
        node.on_health_tick()
        stop = node.poll(SimpleNamespace(is_cancel_requested=False))
        self.assertIsNotNone(stop)
        self.assertTrue(stop.reason.startswith("battery low"))

    def test_land_while_disarmed_at_altitude_is_not_on_the_ground(self) -> None:
        """A disarmed quad at altitude is not reported as already on the ground."""
        node = self.node
        _pose(node, 0.0, 0.0, 20.0)
        _link(node.uav, connected=True, armed=False, mode="")
        response = Trigger.Response()
        node._on_land(Trigger.Request(), response)
        self.assertNotEqual(response.message, "already on ground")

    def test_shutdown_lands_before_managed_nodes_stop(self) -> None:
        """Process exit commands LAND and disarms before it deactivates managed nodes."""
        node = self.node
        order: list[str] = []
        armed_at_down: list[bool] = []
        saved = node.uav.command_mode

        def down() -> None:
            order.append("down")
            armed_at_down.append(node.uav.is_armed())

        def command_mode(mode: str) -> None:
            order.append(mode)
            with node.uav._lock:
                node.uav._mode = mode
                if mode == "LAND":
                    node.uav._armed = False

        node._managed.down = down
        node.uav.command_mode = command_mode
        _link(node.uav, connected=True, armed=True, mode="GUIDED")
        node._airborne = True
        node._shutdown_done = False
        try:
            node.shutdown_land()
        finally:
            node.uav.command_mode = saved
        self.assertEqual(order, ["LAND", "down"])
        self.assertEqual(armed_at_down, [False])

    def test_operator_latch_after_a_finished_hover_leaves_the_stream(self) -> None:
        """A hover that has already finished stays in HOLD when the latch is asserted."""
        node = self.node
        _link(node.uav, connected=True, armed=True, mode="GUIDED")
        _pose(node, 0.0, 0.0, 2.0)
        hover = HoverAt.Goal()
        hover.target.pose.position.z = 2.0
        hover.hold_s = 0.0
        node._arm_hover(hover)
        goal = SimpleNamespace(is_cancel_requested=False)
        self.assertIsNone(node._startup(goal))
        self.assertTrue(node._step_hover(goal).done)
        self.assertEqual(node._teardown(Outcome.SUCCESS, "complete"), "complete")
        self.assertEqual(node._phase, "HOLD")
        node._on_latch(Bool(data=True))
        self.assertEqual(node._phase, "HOLD")
        self.assertEqual(self.down, [])
        self.assertEqual(node.health_status()[1], "operator latch")
