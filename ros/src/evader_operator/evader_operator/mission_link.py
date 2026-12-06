"""ROS client for the companion mission start / cancel-and-land services."""

from __future__ import annotations

import asyncio
from typing import Any


class MissionLink:
    """Caches /uav/mission/state and calls the Trigger services."""

    def __init__(self, node: Any) -> None:
        """Subscribe to mission state and create service clients."""
        from std_msgs.msg import String
        from std_srvs.srv import Trigger

        self.state = "idle"
        self._node = node
        self._start = node.create_client(Trigger, "/uav/mission/start_follow_car")
        self._cancel = node.create_client(Trigger, "/uav/mission/cancel_and_land")
        node.create_subscription(String, "/uav/mission/state", self._on_state, 10)

    def _on_state(self, msg: Any) -> None:
        self.state = str(msg.data)

    async def call(self, action: str) -> tuple[bool, str]:
        """Call start_follow_car or cancel_and_land. Returns (ok, message)."""
        from std_srvs.srv import Trigger

        cli = self._start if action == "start_follow_car" else self._cancel
        if action not in {"start_follow_car", "cancel_and_land"}:
            return False, f"unknown mission action {action!r}"
        if not cli.service_is_ready():
            ready = await asyncio.get_running_loop().run_in_executor(
                None, cli.wait_for_service, 2.0
            )
            if not ready:
                return False, "mission service not ready"
        fut = cli.call_async(Trigger.Request())
        end = asyncio.get_running_loop().time() + 30.0
        while not fut.done() and asyncio.get_running_loop().time() < end:
            await asyncio.sleep(0.05)
        if not fut.done():
            return False, "mission service timed out"
        result = fut.result()
        if result is None:
            return False, "mission service failed"
        return bool(result.success), str(result.message)
