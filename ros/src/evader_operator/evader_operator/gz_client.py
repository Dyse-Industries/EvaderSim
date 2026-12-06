"""Sim-only client for the Gazebo controls helper.

The companion has no ``gz`` binary. It publishes ROS commands and, when a UDP
endpoint is configured, also forwards them to ``evadersim_py.gz_controls`` on
the Gazebo image (shared network namespace).
"""

from __future__ import annotations

import asyncio
import json
import socket
from typing import Any

from . import operator_logger as log


class WorldControl:
    """Pause/resume (and play/step) the Gazebo world through the sim helper.

    Requests go out one at a time so a resume cannot finish before an earlier
    pause. ``paused`` is the last state the helper confirmed. It starts unknown,
    so the first request is always sent.
    """

    def __init__(
        self,
        *,
        enabled: bool = False,
        udp_host: str = "127.0.0.1",
        udp_port: int = 8091,
        ros_pub: Any | None = None,
    ) -> None:
        """Wire optional UDP + ROS publishers. Disabled means field / no Gazebo."""
        self.enabled = enabled
        self.udp_host = udp_host
        self.udp_port = udp_port
        self.ros_pub = ros_pub
        self.paused = False
        self._confirmed = False
        self._lock = asyncio.Lock()
        self._udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM) if enabled else None

    async def set_paused(self, paused: bool) -> None:
        """Pause or resume, skipping a state already confirmed."""
        async with self._lock:
            if self._confirmed and paused == self.paused:
                return
            if not self.enabled:
                log.warning("gz controls disabled; not %s", "pausing" if paused else "resuming")
                self.paused, self._confirmed = paused, True
                return
            cmd = "pause" if paused else "play"
            if await self._send(cmd):
                self.paused, self._confirmed = paused, True
                log.info("world %s", "paused" if paused else "resumed")

    async def step(self) -> bool:
        """Advance one Gazebo iteration while paused."""
        async with self._lock:
            if not self.enabled:
                return False
            return await self._send("step")

    async def _send(self, command: str) -> bool:
        """Publish one command on ROS (if wired) and UDP."""
        payload = {"command": command}
        if self.ros_pub is not None:
            from std_msgs.msg import String

            msg = String()
            msg.data = command
            self.ros_pub.publish(msg)
        if self._udp is None:
            return True
        try:
            self._udp.sendto(json.dumps(payload).encode(), (self.udp_host, self.udp_port))
        except OSError as exc:
            log.error("gz controls udp failed: %s", exc)
            return False
        return True
