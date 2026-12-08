#!/usr/bin/env python
"""Companion mission client: FollowCar, HoverAt, and cancel-and-land owner."""

from __future__ import annotations

import threading
import time
from typing import Any

import rclpy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from std_msgs.msg import String
from std_srvs.srv import Trigger

from evader_interfaces.action import FollowCar, HoverAt

MISSION_NONE = "none"
MISSION_FOLLOW = "follow_car"
STATE_IDLE = "idle"
STATE_ACTIVE = "active"


class UavMission(Node):
    """Mission client for auto-start and operator Follow / Hover / Cancel-and-land."""

    def __init__(self) -> None:
        """Declare params, services, and the action clients."""
        super().__init__("uav_mission")
        self.declare_parameter("mission", MISSION_FOLLOW)
        self.declare_parameter("follow_car.duration_s", 3600.0)
        self.declare_parameter("follow.height_m", 20.0)
        self.declare_parameter("server_wait_s", 120.0)
        self.declare_parameter("bringup_wait_s", 300.0)
        cb = ReentrantCallbackGroup()
        self._lock = threading.Lock()
        self._handle = None
        self._req_gen = 0
        self._active_kind = ""
        self._done = True
        self._hover_parked = False
        self._message = ""
        self._state = STATE_IDLE
        self._goal_phase = ""
        self._uav_connected = False
        self._ugv_connected = False
        self._pose: PoseStamped | None = None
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
        self._hover_client = ActionClient(
            self, HoverAt, "/uav/goal_server/hover_at", callback_group=cb
        )
        self._land_client = self.create_client(Trigger, "/uav/goal_server/land", callback_group=cb)
        self.create_subscription(State, "/uav/mavros/state", self._on_uav_state, 10)
        self.create_subscription(State, "/ugv/mavros/state", self._on_ugv_state, 10)
        self.create_subscription(
            PoseStamped,
            "/uav/mavros/local_position/pose",
            self._on_pose,
            qos_profile_sensor_data,
        )
        self.create_service(Trigger, "~/start_follow_car", self._on_start, callback_group=cb)
        self.create_service(Trigger, "~/hover", self._on_hover, callback_group=cb)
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

    def _on_pose(self, msg: PoseStamped) -> None:
        with self._lock:
            self._pose = msg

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
        ok, message = self._start_follow("auto-start")
        if ok:
            self._booted = True
            if self._boot_timer is not None:
                self._boot_timer.cancel()
                self._boot_timer = None
            self.get_logger().info(f"auto-start FollowCar: {message}")
        elif time.monotonic() >= self._boot_deadline:
            self._booted = True
            if self._boot_timer is not None:
                self._boot_timer.cancel()
                self._boot_timer = None
            self.get_logger().error(f"auto-start FollowCar failed: {message}")
        else:
            self.get_logger().warning(f"auto-start FollowCar retry pending: {message}")

    def _publish_state(self, state: str) -> None:
        self._state = state
        self._state_pub.publish(String(data=state))

    def _publish_goal_phase(self, phase: str) -> None:
        """Latch the goal-server action feedback phase for the operator UI."""
        self._goal_phase = phase
        self._phase_pub.publish(String(data=phase))

    def _on_feedback(self, gen: int, feedback_msg: Any) -> None:
        """Forward action feedback.phase only for the latest goal generation."""
        with self._lock:
            if gen != self._req_gen:
                return
        feedback = getattr(feedback_msg, "feedback", None)
        phase = str(getattr(feedback, "phase", "") or "")
        if phase and phase != self._goal_phase:
            self._publish_goal_phase(phase)

    def _on_start(self, _req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        """Start FollowCar (preempting Hover if active)."""
        ok, message = self._start_follow("operator")
        res.success, res.message = ok, message
        return res

    def _on_hover(self, _req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        """Preempt or launch into stationary HoverAt at current pose."""
        ok, message = self._start_hover("operator")
        res.success, res.message = ok, message
        return res

    def _on_cancel(self, _req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        """Cancel the active goal (or post-goal hover) so the server lands."""
        ok, message = self._cancel("operator cancel")
        res.success, res.message = ok, message
        return res

    def _send_goal(
        self, kind: str, client: ActionClient, goal: Any, label: str
    ) -> tuple[bool, str]:
        wait_s = float(self.get_parameter("server_wait_s").value)
        if not client.wait_for_server(timeout_sec=wait_s):
            return False, "action server did not appear"
        self.get_logger().info(f"sending {label}")
        done = threading.Event()
        result: dict[str, object] = {}

        def on_goal(fut: Any) -> None:
            handle = fut.result()
            if handle is None or not handle.accepted:
                result["ok"] = False
                result["message"] = "goal rejected"
                with self._lock:
                    if self._handle is None:
                        self._done = True
                        self._active_kind = ""
                        self._message = "goal rejected"
                        self._publish_state(STATE_IDLE)
                        self._publish_goal_phase("")
                done.set()
                return
            with self._lock:
                self._handle = handle
                self._active_kind = kind
                self._done = False
                self._hover_parked = False
                self._message = ""
                self._publish_state(STATE_ACTIVE)
            result["ok"] = True
            result["message"] = "accepted"
            done.set()
            handle.get_result_async().add_done_callback(
                lambda r_fut: self._on_result(handle, r_fut)
            )

        with self._lock:
            self._req_gen += 1
            gen = self._req_gen
        send_fut = client.send_goal_async(
            goal, feedback_callback=lambda msg: self._on_feedback(gen, msg)
        )
        send_fut.add_done_callback(on_goal)
        if not done.wait(timeout=wait_s):
            return False, "goal accept timed out"
        return bool(result.get("ok")), str(result.get("message", ""))

    def _start_follow(self, reason: str) -> tuple[bool, str]:
        """Send FollowCar unless FollowCar is already the active running goal."""
        with self._lock:
            if self._handle is not None and not self._done and self._active_kind == "follow_car":
                return False, "goal already active"
        duration = float(self.get_parameter("follow_car.duration_s").value)
        goal = FollowCar.Goal()
        goal.duration_s = duration
        return self._send_goal(
            "follow_car",
            self._client,
            goal,
            f"FollowCar duration_s={duration:.1f} ({reason})",
        )

    def _start_hover(self, reason: str) -> tuple[bool, str]:
        """Send HoverAt at the current pose (or follow.height_m above ground if not airborne)."""
        with self._lock:
            pose = self._pose
        target = PoseStamped()
        target.header.frame_id = "map"
        default_z = float(self.get_parameter("follow.height_m").value)
        if pose is not None:
            target.pose = pose.pose
            if target.pose.position.z < 1.0:
                target.pose.position.z = default_z
        else:
            target.pose.position.z = default_z
        hold_s = float(self.get_parameter("follow_car.duration_s").value)
        goal = HoverAt.Goal()
        goal.target = target
        goal.hold_s = hold_s
        return self._send_goal(
            "hover",
            self._hover_client,
            goal,
            f"HoverAt z={target.pose.position.z:.1f} hold_s={hold_s:.1f} ({reason})",
        )

    def _on_result(self, handle: Any, fut: Any) -> None:
        wrapped = fut.result()
        res = wrapped.result if wrapped else None
        message = res.message if res else ""
        succeeded = bool(res and getattr(res, "success", False))
        with self._lock:
            if self._handle is not handle:
                # Preempted by a newer goal handle; do not overwrite active state.
                self.get_logger().info(f"Preempted goal finished: {message}")
                return
            self._handle = None
            self._done = True
            self._active_kind = ""
            self._message = message
            if succeeded:
                # Goal completed into stationary airborne HOVER; stay active until cancel_and_land.
                self._hover_parked = True
                self._publish_state(STATE_ACTIVE)
                self._publish_goal_phase("HOVER")
            else:
                self._hover_parked = False
                self._publish_state(STATE_IDLE)
                self._publish_goal_phase("")
        self.get_logger().info(f"Goal finished: {message}")

    def _cancel(self, reason: str) -> tuple[bool, str]:
        """Cancel the in-flight goal handle or land from post-goal HOVER."""
        with self._lock:
            handle = self._handle
            done = self._done
            hover_parked = self._hover_parked
        if handle is not None and not done:
            handle.cancel_goal_async()
            self.get_logger().info(f"Goal cancel ({reason})")
            return True, "cancel requested"
        if self._land_client.wait_for_service(timeout_sec=2.0):
            done_ev = threading.Event()
            fut = self._land_client.call_async(Trigger.Request())
            fut.add_done_callback(lambda _: done_ev.set())
            done_ev.wait(timeout=30.0)
            with self._lock:
                self._hover_parked = False
                self._publish_state(STATE_IDLE)
                self._publish_goal_phase("")
            if fut.done() and fut.result() is not None:
                r = fut.result()
                return bool(r.success), str(r.message)
        if hover_parked:
            with self._lock:
                self._hover_parked = False
                self._publish_state(STATE_IDLE)
                self._publish_goal_phase("")
            return True, "land requested"
        return False, "no active goal"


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
