"""HoverAt and FollowCar admission, phase changes, and teardown."""

from __future__ import annotations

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
