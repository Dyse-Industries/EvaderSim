#!/usr/bin/env python
"""Companion mission client: sole FollowCar action owner.

Auto-starts FollowCar when ``mission`` is ``follow_car``, after both FCUs are
connected. Pose and arm wait live in the goal server CONNECT/ARM phases.
Exposes start and cancel-and-land services so the operator UI (and tests) share
the same handle.
"""

from __future__ import annotations

import threading
import time
from typing import Any

import rclpy
from mavros_msgs.msg import State
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger

from evader_interfaces.action import FollowCar

MISSION_NONE = "none"
MISSION_FOLLOW = "follow_car"
STATE_IDLE = "idle"
STATE_ACTIVE = "active"


class UavMission(Node):
    """One FollowCar client for auto-start and operator start / cancel-and-land."""

    def __init__(self) -> None:
        """Declare params, services, and the action client."""
        super().__init__("uav_mission")
        self.declare_parameter("mission", MISSION_FOLLOW)
        self.declare_parameter("follow_car.duration_s", 3600.0)
        self.declare_parameter("server_wait_s", 120.0)
        # Wall-clock budget for both FCUs connected (SITL heartbeats can flap at low RTF).
        self.declare_parameter("bringup_wait_s", 300.0)
        cb = ReentrantCallbackGroup()
        self._lock = threading.Lock()
        self._handle = None
        self._done = True
        self._message = ""
        self._state = STATE_IDLE
        self._goal_phase = ""
        self._uav_connected = False
        self._ugv_connected = False
        self._waiting_logged = False
        state_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self._state_pub = self.create_publisher(String, "~/state", state_qos)
        self._phase_pub = self.create_publisher(String, "~/goal_phase", state_qos)
        self._publish_state(STATE_IDLE)
        self._publish_goal_phase("")
        self._client = ActionClient(
            self, FollowCar, "/uav/goal_server/follow_car", callback_group=cb
        )
        self.create_subscription(State, "/uav/mavros/state", self._on_uav_state, 10)
        self.create_subscription(State, "/ugv/mavros/state", self._on_ugv_state, 10)
        self.create_service(Trigger, "~/start_follow_car", self._on_start, callback_group=cb)
        self.create_service(Trigger, "~/cancel_and_land", self._on_cancel, callback_group=cb)
        self._booted = False
        self._boot_timer = None
        self._boot_deadline = 0.0
        mission = str(self.get_parameter("mission").value).strip()
        if mission == MISSION_FOLLOW:
            wait_s = float(self.get_parameter("bringup_wait_s").value)
            self._boot_deadline = time.monotonic() + wait_s
            self._boot_timer = self.create_timer(0.5, self._boot_once, callback_group=cb)
            self.get_logger().info(
                f"mission=follow_car; waiting for UAV+UGV connected (timeout {wait_s:.0f} s)"
            )
        elif mission != MISSION_NONE:
            self.get_logger().error(
                f"unknown mission {mission!r}; expected {MISSION_FOLLOW!r} or {MISSION_NONE!r}"
            )
        else:
            self.get_logger().info("mission=none; waiting for start_follow_car")

    def _on_uav_state(self, msg: State) -> None:
        self._uav_connected = bool(msg.connected)

    def _on_ugv_state(self, msg: State) -> None:
        self._ugv_connected = bool(msg.connected)

    def _bringup_ready(self) -> bool:
        return self._uav_connected and self._ugv_connected

    def _boot_once(self) -> None:
        """Send FollowCar once both FCUs report connected."""
        if self._booted:
            return
        if not self._bringup_ready():
            if time.monotonic() >= self._boot_deadline:
                self._booted = True
                if self._boot_timer is not None:
                    self._boot_timer.cancel()
                    self._boot_timer = None
                self.get_logger().error(
                    "auto-start FollowCar failed: bring-up timed out "
                    f"(uav_connected={self._uav_connected} "
                    f"ugv_connected={self._ugv_connected})"
                )
                return
            if not self._waiting_logged:
                self._waiting_logged = True
                self.get_logger().info("waiting for bring-up: UAV connected, UGV connected")
            return
        self._booted = True
        if self._boot_timer is not None:
            self._boot_timer.cancel()
            self._boot_timer = None
        ok, message = self._start_follow("auto-start")
        if ok:
            self.get_logger().info(f"auto-start FollowCar: {message}")
        else:
            self.get_logger().error(f"auto-start FollowCar failed: {message}")

    def _publish_state(self, state: str) -> None:
        self._state = state
        self._state_pub.publish(String(data=state))

    def _publish_goal_phase(self, phase: str) -> None:
        """Latch the goal-server action feedback phase for the operator UI."""
        self._goal_phase = phase
        self._phase_pub.publish(String(data=phase))

    def _on_feedback(self, feedback_msg: Any) -> None:
        """Forward FollowCar feedback.phase (CONNECT/ARM/TAKEOFF/FOLLOW/LAND)."""
        feedback = getattr(feedback_msg, "feedback", None)
        phase = str(getattr(feedback, "phase", "") or "")
        if phase and phase != self._goal_phase:
            self._publish_goal_phase(phase)

    def _on_start(self, _req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        """Start FollowCar when idle."""
        ok, message = self._start_follow("operator")
        res.success, res.message = ok, message
        return res

    def _on_cancel(self, _req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        """Cancel the active goal so the server lands."""
        ok, message = self._cancel("operator cancel")
        res.success, res.message = ok, message
        return res

    def _start_follow(self, reason: str) -> tuple[bool, str]:
        """Send one FollowCar if idle. Returns (ok, message)."""
        with self._lock:
            if self._handle is not None and not self._done:
                return False, "goal already active"
        wait_s = float(self.get_parameter("server_wait_s").value)
        if not self._client.wait_for_server(timeout_sec=wait_s):
            return False, "action server did not appear"
        duration = float(self.get_parameter("follow_car.duration_s").value)
        goal = FollowCar.Goal()
        goal.duration_s = duration
        self.get_logger().info(f"sending FollowCar duration_s={duration:.1f} ({reason})")
        done = threading.Event()
        result: dict[str, object] = {}

        def on_goal(fut: Any) -> None:
            handle = fut.result()
            if handle is None or not handle.accepted:
                result["ok"] = False
                result["message"] = "goal rejected"
                with self._lock:
                    self._handle = None
                    self._done = True
                    self._message = "goal rejected"
                    self._publish_state(STATE_IDLE)
                    self._publish_goal_phase("")
                done.set()
                return
            with self._lock:
                self._handle = handle
                self._done = False
                self._message = ""
                self._publish_state(STATE_ACTIVE)
            result["ok"] = True
            result["message"] = "accepted"
            done.set()
            handle.get_result_async().add_done_callback(self._on_result)

        send_fut = self._client.send_goal_async(goal, feedback_callback=self._on_feedback)
        send_fut.add_done_callback(on_goal)
        if not done.wait(timeout=wait_s):
            return False, "goal accept timed out"
        return bool(result.get("ok")), str(result.get("message", ""))

    def _on_result(self, fut: Any) -> None:
        wrapped = fut.result()
        message = wrapped.result.message if wrapped and wrapped.result else ""
        with self._lock:
            self._handle = None
            self._done = True
            self._message = message
            self._publish_state(STATE_IDLE)
            self._publish_goal_phase("")
        self.get_logger().info(f"FollowCar finished: {message}")

    def _cancel(self, reason: str) -> tuple[bool, str]:
        """Cancel the in-flight goal handle."""
        with self._lock:
            handle = self._handle
            done = self._done
        if handle is None or done:
            return False, "no active goal"
        handle.cancel_goal_async()
        self.get_logger().info(f"FollowCar cancel ({reason})")
        return True, "cancel requested"


def main() -> None:
    """Run the mission client on a multithreaded executor."""
    rclpy.init()
    node = UavMission()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
