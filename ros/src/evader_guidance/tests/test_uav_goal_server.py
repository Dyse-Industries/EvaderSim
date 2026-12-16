"""HoverAt and FollowRover admission, phase changes, and teardown."""

from __future__ import annotations

import math
import unittest
from types import SimpleNamespace

import pytest

pytest.importorskip("rclpy")

import rclpy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import ExtendedState
from rclpy.action import GoalResponse
from rclpy.parameter import Parameter
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

from evader_guidance.goal_server_base import GoalOutcome, GoalStopReason, Step
from evader_guidance.uav_goal_server import UavGoalServer
from evader_interfaces.action import FollowRover, HoverAt
from evader_interfaces.msg import FlightPhase, TrackStatus
from evader_ros.mavros import VehicleMavrosClient

IN_AIR = ExtendedState.LANDED_STATE_IN_AIR


def _air(node: UavGoalServer, state: int | None) -> None:
    with node.uav._lock:
        node.uav._landed_state = state


def _link(client: VehicleMavrosClient, *, connected: bool, armed: bool, mode: str) -> None:
    with client._lock:
        client._connected, client._armed, client._mode = connected, armed, mode
    client.battery._percentage = None


def _arm_controller(node: UavGoalServer, ctrl: object, request: object) -> None:
    node._active = ctrl  # type: ignore[assignment]
    node._climb_m = ctrl.arm(request, default_height_m=node._last_goal_height_m)  # type: ignore[attr-defined]
    node._last_goal_height_m = ctrl.goal_height_m  # type: ignore[attr-defined]


def _pose(node: UavGoalServer, x: float, y: float, z: float) -> None:
    msg = PoseStamped()
    msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = x, y, z
    msg.pose.orientation.w = 1.0
    with node.uav._lock:
        node.uav._pose = msg


class _Handle:
    def __init__(self, request: object) -> None:
        self.request = request
        self.is_cancel_requested = False
        self.terminal = ""

    def abort(self) -> None:
        """Record the abort transition."""
        self.terminal = "abort"

    def publish_feedback(self, _feedback: object) -> None:
        """Ignore feedback in unit tests."""


class UavGoalTest(unittest.TestCase):
    """One quad goal at a time, then GOTO, HOLD, or FOLLOW."""

    @classmethod
    def setUpClass(cls) -> None:
        """One node. The tests call the goal hooks and do not spin."""
        cls._inited = not rclpy.ok()
        if cls._inited:
            rclpy.init(args=["--ros-args", "-p", "battery_low_fraction:=0.2"])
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
        node._shutting_down = False
        node._airborne = False
        _air(node, None)
        node.phases.phase = ""
        node._active = None
        node.hover._held = False
        node.hover.disarm()
        node.follow.disarm()
        self.poses: list[PoseStamped] = []
        self.vel_alts: list[tuple[float, float, float, float]] = []
        node.uav.send_pose = self.poses.append
        node.uav.send_vel_alt = lambda vx, vy, z, yr=0.0: self.vel_alts.append((vx, vy, z, yr))
        node.sleep = self._refuse_sleep
        node.uav.request_pose_rates = lambda _hz: True
        node.uav.takeoff = lambda _h: True
        node._managed.up = lambda: None
        self.down, self.landed = [], []
        node._managed.down = lambda: self.down.append(True)
        node._land_now = lambda timeout_s=None: self.landed.append(True) or True
        _link(node.uav, connected=False, armed=False, mode="")

    def _refuse_sleep(self, _seconds: float) -> None:
        raise AssertionError("goal wait slept")

    def test_battery_fraction_outside_0_1_is_refused(self) -> None:
        """ROS refuses a battery_low_fraction outside [0, 1]; the old value stays."""
        results = self.node.set_parameters(
            [Parameter("battery_low_fraction", Parameter.Type.DOUBLE, 1.5)]
        )
        self.assertFalse(results[0].successful)
        self.assertEqual(self.node.get_parameter("battery_low_fraction").value, 0.2)

    def test_rejects_the_latch_and_a_second_goal(self) -> None:
        """The latch blocks both goals. Either goal holds the slot against the other."""
        node = self.node
        node._on_latch(Bool(data=True))
        self.assertEqual(node._on_goal(node.hover, HoverAt.Goal()), GoalResponse.REJECT)
        self.assertEqual(node._on_goal(node.follow, FollowRover.Goal()), GoalResponse.REJECT)
        node._on_latch(Bool(data=False))
        self.assertEqual(node._on_goal(node.hover, HoverAt.Goal()), GoalResponse.ACCEPT)
        self.assertEqual(node.goal_name(), "HoverAt")
        self.assertEqual(node._on_goal(node.follow, FollowRover.Goal()), GoalResponse.REJECT)
        node.release()
        self.assertEqual(node._on_goal(node.follow, FollowRover.Goal()), GoalResponse.ACCEPT)
        self.assertEqual(node.goal_name(), "FollowRover")
        self.assertEqual(node._on_goal(node.hover, HoverAt.Goal()), GoalResponse.REJECT)
        response = Trigger.Response()
        node._on_low_power(Trigger.Request(), response)
        self.assertEqual(response.message, "low power requested")
        self.assertTrue(node.is_low_power_requested())
        self.assertEqual(self.landed, [])

    def test_hover_reaches_hold_and_cancel_ends(self) -> None:
        """GOTO becomes HOLD inside the arrive radius. Cancel ends without waiting for that HOLD."""
        node = self.node
        _pose(node, 10.0, 0.0, 2.0)
        goal = HoverAt.Goal()
        goal.target.pose.position.z, goal.hold_s = 2.0, 1.0
        _arm_controller(node, node.hover, goal)
        node.hover.begin_run(node.now_s())
        moving = SimpleNamespace(is_cancel_requested=False)
        step = node.hover.step(moving)
        self.assertEqual((step.phase, step.done), ("GOTO", False))
        self.assertEqual(
            node.poll(SimpleNamespace(is_cancel_requested=True)),
            GoalStopReason(GoalOutcome.CANCEL, "canceled"),
        )
        _pose(node, 0.0, 0.0, 2.0)
        step = node.hover.step(moving)
        self.assertEqual((step.phase, step.done), ("HOLD", False))
        node.hover._phase_t0 = node.now_s() - 1.0
        self.assertFalse(node.hover.step(SimpleNamespace(is_cancel_requested=True)).done)
        self.assertTrue(node.hover.step(moving).done)

    def test_land_stops_the_hover_stream_before_the_mode_change(self) -> None:
        """LAND is commanded after stopping setpoints; managed nodes deactivate after disarm."""
        node = self.node
        order: list[str] = []
        saved = (
            node.phases.publish,
            node.phases.idle,
            node.phases.log,
            node._managed.down,
            node.uav.land,
            node._wait_disarm,
        )
        node.phases.publish = lambda mode, *, phase, target=None: order.append(f"{mode}:{phase}")
        node.phases.idle = lambda: order.append("idle")
        node.phases.log = lambda phase: order.append(phase)
        node._managed.down = lambda: order.append("down")
        node.uav.land = lambda: order.append("land") or True
        node._wait_disarm = lambda *, timeout_s=None: order.append("disarm") or True
        try:
            self.assertTrue(UavGoalServer._land_now(node))
            self.assertEqual(
                order, [f"{FlightPhase.IDLE}:LAND", "LAND", "land", "disarm", "idle", "down"]
            )
            self.assertFalse(node._airborne)
            self.assertEqual(self.poses, [])
        finally:
            (
                node.phases.publish,
                node.phases.idle,
                node.phases.log,
                node._managed.down,
                node.uav.land,
                node._wait_disarm,
            ) = saved

    def test_follow_runs_until_its_duration_and_cancel_stops_it(self) -> None:
        """A zero duration follows until cancel. A positive duration ends the step."""
        node = self.node
        request = FollowRover.Goal()
        request.duration_s = 0.0
        _arm_controller(node, node.follow, request)
        node.follow.begin_run(node.now_s())
        self.assertFalse(node.follow.step(SimpleNamespace()).done)
        node.follow._duration_s, node.follow._phase_t0 = 4.0, node.now_s() - 4.0
        self.assertTrue(node.follow.step(SimpleNamespace()).done)
        self.assertEqual(node.goal_phase(), "FOLLOW")
        self.assertEqual(
            node.poll(SimpleNamespace(is_cancel_requested=True)),
            GoalStopReason(GoalOutcome.CANCEL, "canceled"),
        )

    def test_operator_latch_preempts_a_running_goal(self) -> None:
        """The held latch preempts GOTO, HOLD, and FOLLOW ahead of cancel and low power."""
        node = self.node
        self.assertEqual(node._on_goal(node.hover, HoverAt.Goal()), GoalResponse.ACCEPT)
        self.assertTrue(node.request_low_power())
        _link(node.uav, connected=True, armed=True, mode="GUIDED")
        node.battery._percentage = 0.05
        node._on_latch(Bool(data=True))
        node._airborne = True
        cancel = SimpleNamespace(is_cancel_requested=True)
        stop = None
        for phase in ("GOTO", "HOLD", "FOLLOW"):
            node.phases.phase = phase
            stop = node.poll(cancel)
            self.assertEqual(stop, GoalStopReason(GoalOutcome.PREEMPT, "operator latch"))
        self.assertEqual(node._teardown(stop.outcome, stop.reason), "operator latch")
        self.assertEqual(self.landed, [])
        self.assertEqual(node.phases.phase, "idle")
        self.assertEqual(self.down, [True])
        self.assertFalse(node._airborne)
        self.assertEqual(self.poses, [])

    def test_teardown_holds_a_cancel_and_lands_a_battery(self) -> None:
        """Cancel during GOTO or FOLLOW sends one hold pose; HOLD keeps target. Battery lands."""
        node = self.node
        _link(node.uav, connected=True, armed=True, mode="GUIDED")
        _pose(node, 1.0, 2.0, 3.0)
        node._airborne, node.phases.phase = True, "GOTO"
        node._active = node.hover
        node.hover._phase, node.hover._held, node.hover._goal_height_m = "GOTO", False, 3.0
        self.assertEqual(node._teardown(GoalOutcome.CANCEL, "canceled"), "canceled")
        self.assertEqual(node.phases.phase, "HOLD")
        self.assertEqual(len(self.poses), 1)
        self.assertEqual(self.poses[-1].pose.position.x, 1.0)
        self.assertEqual(self.landed, [])
        node._active = node.hover
        node.phases.phase = node.hover._phase = "HOLD"
        node.hover._held = True
        self.assertEqual(node._teardown(GoalOutcome.CANCEL, "canceled"), "canceled")
        self.assertEqual(len(self.poses), 1)
        self.assertEqual(self.landed, [])
        node._active = node.follow
        node.phases.phase = "FOLLOW"
        node.follow._goal_height_m = 20.0
        self.assertEqual(node._teardown(GoalOutcome.CANCEL, "canceled"), "canceled")
        self.assertEqual(node.phases.phase, "HOLD")
        self.assertEqual(len(self.poses), 2)
        self.assertEqual(self.poses[-1].pose.position.x, 1.0)
        self.assertEqual(self.poses[-1].pose.position.z, 20.0)
        self.assertEqual(node._teardown(GoalOutcome.ABORT, "low power"), "low power; landed")
        self.assertEqual(len(self.poses), 2)

    def test_startup_begins_in_the_air_or_aborts(self) -> None:
        """An airborne GUIDED quad skips takeoff. Takeoff, lifecycle, low power, or a FollowRover cancel ends it."""
        node = self.node
        goal = SimpleNamespace(is_cancel_requested=False)
        _link(node.uav, connected=True, armed=True, mode="GUIDED")
        _pose(node, 0.0, 0.0, 5.0)
        _air(node, IN_AIR)
        _arm_controller(node, node.hover, HoverAt.Goal())
        self.assertIsNone(node._startup(goal))
        self.assertEqual(node.phases.phase, "GOTO")
        self.assertTrue(node._airborne)
        _arm_controller(node, node.follow, FollowRover.Goal())
        self.assertIsNone(node._startup(goal))
        self.assertEqual(node.phases.phase, "FOLLOW")
        _pose(node, 0.0, 0.0, 0.0)
        _air(node, None)
        _arm_controller(node, node.hover, HoverAt.Goal())
        node.uav.takeoff = lambda _h: False
        self.assertEqual(
            node._startup(goal), GoalStopReason(GoalOutcome.ABORT, "TAKEOFF: rejected")
        )
        node._managed.up = lambda: "/uav/beacon_detector: configure failed"
        stop = node._startup(goal)
        self.assertEqual(
            (stop.outcome, stop.reason),
            (GoalOutcome.ABORT, "/uav/beacon_detector: configure failed"),
        )
        node._low_power_requested = True
        self.assertEqual(node._startup(goal), GoalStopReason(GoalOutcome.ABORT, "low power"))
        node._low_power_requested = False
        with node.uav._lock:
            node.uav._connected = False
        _arm_controller(node, node.follow, FollowRover.Goal())
        goal.is_cancel_requested = True
        self.assertEqual(node._startup(goal), GoalStopReason(GoalOutcome.CANCEL, "canceled"))
        node.release()
        _link(node.uav, connected=False, armed=False, mode="")
        response = Trigger.Response()
        node._on_low_power(Trigger.Request(), response)
        self.assertEqual(response.message, "already on ground")
        _link(node.uav, connected=True, armed=True, mode="GUIDED")
        node._on_low_power(Trigger.Request(), response)
        self.assertEqual(response.message, "LAND: disarmed")

    def test_a_failed_takeoff_does_not_leave_the_hover_stream(self) -> None:
        """Takeoff rejected, or a climb that never arrives, idles the controller."""
        node = self.node
        goal = SimpleNamespace(is_cancel_requested=False, publish_feedback=lambda _fb: None)
        _link(node.uav, connected=True, armed=True, mode="GUIDED")
        _pose(node, 0.0, 0.0, 0.0)
        hover = HoverAt.Goal()
        hover.target.pose.position.z = 2.0
        _arm_controller(node, node.hover, hover)
        node.uav.takeoff = lambda _h: False
        stop = node._startup(goal)
        self.assertEqual(stop, GoalStopReason(GoalOutcome.ABORT, "TAKEOFF: rejected"))
        node._teardown(stop.outcome, stop.reason)
        with self.subTest(case="rejected"):
            self.assertEqual(node.phases.phase, "idle")
            self.assertEqual(self.down, [True])
            self.assertEqual(self.landed, [])
            self.assertFalse(node._airborne)
            self.assertEqual(self.poses, [])

        self.down.clear()
        node.release()
        _pose(node, 0.0, 0.0, 0.0)
        _link(node.uav, connected=True, armed=True, mode="GUIDED")
        hover.target.pose.position.z = 20.0
        _arm_controller(node, node.hover, hover)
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
        self.assertEqual(stop.outcome, GoalOutcome.ABORT)
        self.assertIn("TAKEOFF", stop.reason)
        node._teardown(stop.outcome, stop.reason)
        with self.subTest(case="climb"):
            self.assertEqual(node.phases.phase, "idle")
            self.assertEqual(self.down, [True])
            self.assertFalse(node._airborne)

    def test_follow_takeoff_clears_the_ground(self) -> None:
        """Follow takes off to its goal height. Copter's IN_AIR ends TAKEOFF."""
        node = self.node
        calls: list[float] = []
        node.uav.takeoff = lambda h: calls.append(float(h)) or _air(node, IN_AIR) or True
        _link(node.uav, connected=True, armed=True, mode="GUIDED")
        _arm_controller(node, node.follow, FollowRover.Goal())
        self.assertIsNone(node._startup(SimpleNamespace(is_cancel_requested=False)))
        self.assertEqual(calls, [20.0])
        self.assertEqual(node.phases.phase, "FOLLOW")

    def test_low_altitude_still_takes_off_to_the_target(self) -> None:
        """A pose just above arrive_radius_m still takes off when the target is much higher."""
        node = self.node
        calls: list[float] = []
        node.uav.takeoff = lambda h: calls.append(float(h)) or _air(node, IN_AIR) or True
        _link(node.uav, connected=True, armed=True, mode="GUIDED")
        _pose(node, 0.0, 0.0, 0.51)
        hover = HoverAt.Goal()
        hover.target.pose.position.z = 20.0
        _arm_controller(node, node.hover, hover)
        self.assertIsNone(node._startup(SimpleNamespace(is_cancel_requested=False)))
        self.assertEqual(calls, [20.0])

    def test_hover_rejects_a_bad_height_or_hold(self) -> None:
        """Non-negative finite height (0 = builtin) and non-negative finite hold are required."""
        node = self.node
        for z in (0.0, 2.0):
            good = HoverAt.Goal()
            good.target.pose.position.z = z
            good.hold_s = 0.0
            self.assertEqual(node._on_goal(node.hover, good), GoalResponse.ACCEPT, msg=f"z={z}")
            node.release()
        for z, hold in ((-3.0, 0.0), (math.nan, 0.0), (2.0, -1.0), (2.0, math.nan)):
            goal = HoverAt.Goal()
            goal.target.pose.position.z = z
            goal.hold_s = hold
            self.assertEqual(
                node._on_goal(node.hover, goal), GoalResponse.REJECT, msg=f"z={z} hold={hold}"
            )
            self.assertFalse(node.is_busy())

    def test_arrive_radius_boundary_ends_within_the_phase_timeout(self) -> None:
        """Distance equal to arrive_radius_m reaches HOLD, or GOTO times out."""
        node = self.node
        _link(node.uav, connected=True, armed=True, mode="GUIDED")
        _pose(node, 0.0, 0.0, 2.0)
        _air(node, IN_AIR)
        hover = HoverAt.Goal()
        hover.target.pose.position.x = 0.5
        hover.target.pose.position.z = 2.0
        hover.hold_s = 0.0
        _arm_controller(node, node.hover, hover)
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
                sample = node.hover.step(goal)
                if sample.done:
                    break
                node.sleep(node.step_period_s())
        finally:
            del node.now_s
            del node.sleep
            node.set_parameters([Parameter("phase_timeout_s", Parameter.Type.DOUBLE, 120.0)])
        timed_out = (
            stop is not None and stop.outcome is GoalOutcome.ABORT and "timeout" in stop.reason
        )
        self.assertTrue((sample is not None and sample.done) or timed_out)

    def test_follow_rejects_a_non_finite_duration_and_keeps_zero(self) -> None:
        """Zero duration follows until cancel. Negative or NaN duration or altitude is rejected."""
        node = self.node
        zero = FollowRover.Goal()
        zero.duration_s = 0.0
        self.assertEqual(node._on_goal(node.follow, zero), GoalResponse.ACCEPT)
        node.release()
        for duration in (-1.0, math.nan):
            goal = FollowRover.Goal()
            goal.duration_s = duration
            self.assertEqual(node._on_goal(node.follow, goal), GoalResponse.REJECT)
            self.assertFalse(node.is_busy())
        for bad in (-2.0, math.nan):
            goal = SimpleNamespace(duration_s=0.0, height_m=bad, coast_height_m=0.0)
            self.assertEqual(node._on_goal(node.follow, goal), GoalResponse.REJECT)
            self.assertFalse(node.is_busy())
            goal = SimpleNamespace(duration_s=0.0, height_m=0.0, coast_height_m=bad)
            self.assertEqual(node._on_goal(node.follow, goal), GoalResponse.REJECT)
            self.assertFalse(node.is_busy())

    def test_follow_altitude_override_and_hover_inheritance(self) -> None:
        """Finished follow holds its goal altitude and sets the builtin altitude for the next hover."""
        node = self.node
        _link(node.uav, connected=True, armed=True, mode="GUIDED")
        _pose(node, 4.0, -3.0, 12.5)
        follow = SimpleNamespace(duration_s=0.0, height_m=14.0, coast_height_m=16.0)
        _arm_controller(node, node.follow, follow)
        node.phases.phase = "FOLLOW"
        node._airborne = True
        self.assertEqual(node.follow._goal_spectator.gains.height_m, 14.0)
        self.assertEqual(node.follow._spectator.gains.height_m, 20.0)
        node._teardown(GoalOutcome.SUCCESS, "complete")
        self.assertIsNone(node.follow._goal_spectator)
        self.assertEqual(len(self.poses), 1)
        self.assertEqual(self.poses[0].pose.position.x, 4.0)
        self.assertEqual(self.poses[0].pose.position.y, -3.0)
        self.assertEqual(self.poses[0].pose.position.z, 14.0)

        hover = HoverAt.Goal()
        hover.target.pose.position.x = 99.0
        hover.target.pose.position.y = 99.0
        hover.target.pose.position.z = 0.0
        hover.hold_s = 0.0
        hover.current_xy = True
        _arm_controller(node, node.hover, hover)
        self.assertEqual(node.hover._target.pose.position.x, 4.0)
        self.assertEqual(node.hover._target.pose.position.y, -3.0)
        self.assertEqual(node.hover._target.pose.position.z, 14.0)
        self.assertEqual(node._climb_m, 14.0)

    def test_track_loss_does_not_end_follow_and_cancel_holds(self) -> None:
        """LOST leaves FollowRover running. Cancel holds and does not land."""
        node = self.node
        _link(node.uav, connected=True, armed=True, mode="GUIDED")
        request = FollowRover.Goal()
        request.duration_s = 0.0
        _arm_controller(node, node.follow, request)
        node.follow.begin_run(node.now_s())
        node.phases.phase = "FOLLOW"
        node._airborne = True
        _pose(node, 0.0, 0.0, 20.0)
        lost = TrackStatus()
        lost.state = TrackStatus.LOST
        node.track._on_track(lost)
        sent: list = []
        node._feedback(SimpleNamespace(publish_feedback=sent.append), Step(phase="FOLLOW"))
        self.assertTrue(sent[0].track_lost)
        self.assertEqual(sent[0].track_state, TrackStatus.LOST)
        self.assertFalse(node.follow.step(SimpleNamespace(is_cancel_requested=False)).done)
        stop = node.poll(SimpleNamespace(is_cancel_requested=True))
        self.assertEqual(stop, GoalStopReason(GoalOutcome.CANCEL, "canceled"))
        self.assertEqual(node._teardown(stop.outcome, stop.reason), "canceled")
        self.assertEqual(node.phases.phase, "HOLD")
        self.assertEqual(len(self.poses), 1)
        self.assertEqual(self.landed, [])
        self.assertEqual(self.down, [])

    def test_low_battery_aborts_as_low_power_unless_latched(self) -> None:
        """The health tick turns this vehicle's low battery into a low-power abort; a held latch refuses it."""
        node = self.node
        self.assertEqual(node._on_goal(node.hover, HoverAt.Goal()), GoalResponse.ACCEPT)
        _link(node.uav, connected=True, armed=True, mode="GUIDED")
        node.battery._percentage = 0.05
        node._on_latch(Bool(data=True))
        node._on_health_timer()
        self.assertFalse(node.is_low_power_requested())
        node._on_latch(Bool(data=False))
        node._on_health_timer()
        stop = node.poll(SimpleNamespace(is_cancel_requested=False))
        self.assertEqual(stop, GoalStopReason(GoalOutcome.ABORT, "low power"))
        node.battery._percentage = None

    def test_land_while_disarmed_at_altitude_is_not_on_the_ground(self) -> None:
        """A disarmed quad at altitude is not reported as already on the ground."""
        node = self.node
        _pose(node, 0.0, 0.0, 20.0)
        _link(node.uav, connected=True, armed=False, mode="")
        response = Trigger.Response()
        node.low_power(response)
        self.assertNotEqual(response.message, "already on ground")

    def test_shutdown_lands_before_managed_nodes_stop(self) -> None:
        """Process exit commands LAND and disarms before it deactivates managed nodes."""
        node = self.node
        order: list[str] = []
        armed_at_down: list[bool] = []
        saved = (node.uav.land, node._land_now)

        def down() -> None:
            order.append("down")
            armed_at_down.append(node.uav.is_armed())

        def land() -> bool:
            order.append("LAND")
            with node.uav._lock:
                node.uav._mode = "LAND"
                node.uav._armed = False
            return True

        node._managed.down = down
        node.uav.land = land
        node._land_now = lambda timeout_s=None: UavGoalServer._land_now(node, timeout_s=timeout_s)
        _link(node.uav, connected=True, armed=True, mode="GUIDED")
        node._airborne = True
        node._shutting_down = False
        try:
            node.shutdown_land()
        finally:
            node.uav.land, node._land_now = saved
            node._shutting_down = False
        self.assertEqual(order, ["LAND", "down"])
        self.assertEqual(armed_at_down, [False])

    def test_shutdown_land_publishes_land_phase_and_rejects_new_goals(self) -> None:
        """shutdown_land uses the normal land path, reports LAND phase, and refuses new goals."""
        node = self.node
        phases_during_land: list[str] = []
        published: list[tuple[str, str]] = []
        saved = (node.uav.land, node._land_now, node.phases._pub.publish)

        def publish(mode: str, target: object = None, *, phase: str = "") -> None:
            published.append((mode, phase))
            saved[2](mode, target, phase=phase)

        def land() -> bool:
            phases_during_land.append(node.goal_phase())
            with node.uav._lock:
                node.uav._mode = "LAND"
                node.uav._armed = False
            return True

        node.phases._pub.publish = publish
        node.uav.land = land
        node._land_now = lambda timeout_s=None: UavGoalServer._land_now(node, timeout_s=timeout_s)
        _link(node.uav, connected=True, armed=True, mode="GUIDED")
        node._airborne = True
        node._shutting_down = False
        try:
            node.shutdown_land()
            rejected = node._on_goal(node.hover, HoverAt.Goal())
        finally:
            node.uav.land, node._land_now, node.phases._pub.publish = saved
            node._shutting_down = False
        self.assertEqual(phases_during_land, ["LAND"])
        self.assertEqual(published, [(FlightPhase.IDLE, "LAND"), (FlightPhase.IDLE, "idle")])
        self.assertEqual(node.goal_phase(), "idle")
        self.assertEqual(rejected, GoalResponse.REJECT)

    def test_operator_latch_after_a_finished_hover_stops_the_stream(self) -> None:
        """A latch asserted over a finished hover goes idle and deactivates, as a preempt does."""
        node = self.node
        _link(node.uav, connected=True, armed=True, mode="GUIDED")
        _pose(node, 0.0, 0.0, 2.0)
        _air(node, IN_AIR)
        hover = HoverAt.Goal()
        hover.target.pose.position.z = 2.0
        hover.hold_s = 0.0
        _arm_controller(node, node.hover, hover)
        goal = SimpleNamespace(is_cancel_requested=False)
        self.assertIsNone(node._startup(goal))
        self.assertTrue(node.hover.step(goal).done)
        self.assertEqual(node._teardown(GoalOutcome.SUCCESS, "complete"), "complete")
        self.assertEqual(node.phases.phase, "HOLD")
        self.assertEqual(self.poses, [hover.target])
        self.poses.clear()
        node._on_latch(Bool(data=True))
        self.assertEqual(node.phases.phase, "idle")
        self.assertEqual(self.down, [True])
        self.assertFalse(node._airborne)
        self.assertEqual(self.poses, [])
        self.assertEqual(node.health_status()[1], "operator latch")

    def test_controller_step_error_aborts_holds_and_releases_slot(self) -> None:
        """An exception from controller.step aborts the goal, holds the airborne quad, disarms the controller, and frees the slot."""
        node = self.node
        _link(node.uav, connected=True, armed=True, mode="GUIDED")
        _pose(node, 1.0, 2.0, 3.0)
        _air(node, IN_AIR)
        hover = HoverAt.Goal()
        hover.target.pose.position.z = 3.0
        self.assertEqual(node._on_goal(node.hover, hover), GoalResponse.ACCEPT)
        orig_step = node.hover.step

        def boom(_goal: object) -> Step:
            raise RuntimeError("controller boom")

        node.hover.step = boom
        try:
            handle = _Handle(hover)
            result = node._execute(node.hover, handle)
        finally:
            node.hover.step = orig_step
        self.assertEqual(handle.terminal, "abort")
        self.assertFalse(result.success)
        self.assertEqual(result.message, "controller boom")
        self.assertEqual(node.phases.phase, "HOLD")
        self.assertEqual(len(self.poses), 1)
        self.assertFalse(node.hover._running)
        self.assertIsNone(node._active)
        self.assertFalse(node.is_busy())

    def test_controller_teardown_error_still_aborts_and_releases_slot(self) -> None:
        """An exception from controller.hold_pose during teardown appends the error, aborts, and still frees the slot."""
        node = self.node
        _link(node.uav, connected=True, armed=True, mode="GUIDED")
        _pose(node, 1.0, 2.0, 3.0)
        _air(node, IN_AIR)
        hover = HoverAt.Goal()
        hover.target.pose.position.z = 3.0
        self.assertEqual(node._on_goal(node.hover, hover), GoalResponse.ACCEPT)
        orig_step = node.hover.step
        orig_hold = node.hover.hold_pose

        def step_boom(_goal: object) -> Step:
            raise RuntimeError("step boom")

        def hold_boom() -> tuple[PoseStamped | None, bool]:
            raise RuntimeError("hold boom")

        node.hover.step = step_boom
        node.hover.hold_pose = hold_boom
        try:
            handle = _Handle(hover)
            result = node._execute(node.hover, handle)
        finally:
            node.hover.step = orig_step
            node.hover.hold_pose = orig_hold
        self.assertEqual(handle.terminal, "abort")
        self.assertFalse(result.success)
        self.assertEqual(result.message, "step boom; teardown failed: hold boom")
        self.assertFalse(node.is_busy())
