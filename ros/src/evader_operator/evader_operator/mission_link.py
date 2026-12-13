"""Action client for the quad goal server. The page posts follow, hover, cancel, or land."""

from __future__ import annotations

import asyncio
import threading
from typing import Any


class MissionLink:
    """Sends FollowCar and HoverAt on /uav/goal_server. Cancel ends the goal. Land calls ``~/land``."""

    def __init__(self, node: Any) -> None:
        """Create the action clients and remember the latest quad pose."""
        from geometry_msgs.msg import PoseStamped
        from rclpy.action import ActionClient
        from std_srvs.srv import Trigger

        from evader_interfaces.action import FollowCar, HoverAt

        node.declare_parameter("follow_car.duration_s", 3600.0)
        node.declare_parameter("follow.height_m", 20.0)
        self._node = node
        self._FollowCar = FollowCar
        self._HoverAt = HoverAt
        self._PoseStamped = PoseStamped
        self._Trigger = Trigger
        self.state = "idle"
        self.goal_phase = ""
        self._pose: Any = None
        self._handle: Any = None
        self._done = True
        self._gen = 0
        self._lock = threading.Lock()
        self._follow = ActionClient(node, FollowCar, "/uav/goal_server/follow_car")
        self._hover = ActionClient(node, HoverAt, "/uav/goal_server/hover_at")
        self._land = node.create_client(Trigger, "/uav/goal_server/land")
        node.create_subscription(PoseStamped, "/uav/mavros/local_position/pose", self._on_pose, 10)

    def _on_pose(self, msg: Any) -> None:
        with self._lock:
            self._pose = msg

    async def call(self, action: str) -> tuple[bool, str]:
        """Start follow, start hover, cancel the active goal, or land. Returns (ok, message)."""
        if action == "start_follow_car":
            await self._finish_active()
            duration = float(self._node.get_parameter("follow_car.duration_s").value)
            goal = self._FollowCar.Goal(duration_s=duration)
            return await self._send(self._follow, goal, "follow")
        if action == "hover":
            # The car latch is not this server's latch. End the running goal first so
            # hover is not rejected, and do not leave that cancel to start a land.
            await self._finish_active()
            return await self._send(self._hover, self._hover_goal(), "hover")
        if action == "cancel":
            return await self._cancel()
        if action == "land":
            return await self._request_land()
        return False, f"unknown mission action {action!r}"

    def _hover_goal(self) -> Any:
        with self._lock:
            pose = self._pose
        target = self._PoseStamped()
        target.header.frame_id = "map"
        height = float(self._node.get_parameter("follow.height_m").value)
        if pose is not None:
            target.header = pose.header
            target.pose = pose.pose
            if target.pose.position.z < 1.0:
                target.pose.position.z = height
        else:
            target.pose.position.z = height
        hold = float(self._node.get_parameter("follow_car.duration_s").value)
        return self._HoverAt.Goal(target=target, hold_s=hold)

    async def _send(self, client: Any, goal: Any, kind: str) -> tuple[bool, str]:
        if not client.server_is_ready():
            ready = await asyncio.get_running_loop().run_in_executor(
                None, client.wait_for_server, 2.0
            )
            if not ready:
                return False, "goal server not ready"
        with self._lock:
            self._gen += 1
            gen = self._gen
        fut = client.send_goal_async(
            goal, feedback_callback=lambda msg: self._on_feedback(gen, msg)
        )
        accepted = await self._wait(fut, 30.0)
        if accepted is None or not accepted.accepted:
            return False, "goal rejected"
        with self._lock:
            if gen != self._gen:
                return True, "preempted"
            self._handle = accepted
            self._done = False
            self.state = "active"
            self.goal_phase = kind
        accepted.get_result_async().add_done_callback(lambda r: self._on_result(gen, r))
        return True, "accepted"

    def _on_feedback(self, gen: int, msg: Any) -> None:
        with self._lock:
            if gen != self._gen:
                return
        phase = str(getattr(getattr(msg, "feedback", None), "phase", "") or "")
        if phase:
            self.goal_phase = phase

    def _on_result(self, gen: int, fut: Any) -> None:
        fut.result()
        with self._lock:
            if gen != self._gen:
                return
            self._handle = None
            self._done = True
            self.state = "idle"
            self.goal_phase = ""

    async def _finish_active(self) -> None:
        """Cancel a running goal and wait until the server has released it."""
        with self._lock:
            active = self._handle is not None and not self._done
        if active:
            await self._cancel()

    async def _cancel(self) -> tuple[bool, str]:
        with self._lock:
            handle, done = self._handle, self._done
        if handle is None or done:
            with self._lock:
                self._handle = None
                self._done = True
                self.state = "idle"
                self.goal_phase = ""
            return True, "no goal"
        handle.cancel_goal_async()
        # The send path already owns the result future. Wait until that callback
        # marks the goal done, then drop the handle so the next goal can be sent.
        loop = asyncio.get_running_loop()
        end = loop.time() + 30.0
        while loop.time() < end:
            with self._lock:
                if self._done:
                    break
            await asyncio.sleep(0.05)
        with self._lock:
            self._gen += 1
            self._handle = None
            self._done = True
            self.state = "idle"
            self.goal_phase = ""
        return True, "cancel requested"

    async def _request_land(self) -> tuple[bool, str]:
        """Ask the goal server to land. Arrival at the hover point is not required."""
        if not self._land.service_is_ready():
            ready = await asyncio.get_running_loop().run_in_executor(
                None, self._land.wait_for_service, 2.0
            )
            if not ready:
                return False, "goal server not ready"
        fut = self._land.call_async(self._Trigger.Request())
        res = await self._wait(fut, 150.0)
        if res is None:
            return False, "land timed out"
        return bool(res.success), str(res.message or "")

    async def _wait(self, fut: Any, timeout_s: float) -> Any:
        loop = asyncio.get_running_loop()
        end = loop.time() + timeout_s
        while not fut.done() and loop.time() < end:
            await asyncio.sleep(0.05)
        return fut.result() if fut.done() else None
