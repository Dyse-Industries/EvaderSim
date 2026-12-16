"""Latest rover track status from ``/ugv/track_status``."""

from __future__ import annotations

import threading

from rclpy.node import Node

from evader_interfaces.msg import TrackStatus


class TrackWatch:
    """Lost flag and state of the latest ``TrackStatus``. A change in the lost flag is logged."""

    def __init__(self, node: Node, callback_group: object | None = None) -> None:
        """Subscribe to ``/ugv/track_status``."""
        self._logger = node.get_logger()
        self._lock = threading.Lock()
        self._lost = False
        self._state = TrackStatus.ACQUIRING
        node.create_subscription(
            TrackStatus, "/ugv/track_status", self._on_track, 10, callback_group=callback_group
        )

    def snapshot(self) -> tuple[bool, int]:
        """``(lost, state)`` of the latest message."""
        with self._lock:
            return self._lost, self._state

    def _on_track(self, msg: TrackStatus) -> None:
        lost = msg.state == TrackStatus.LOST
        with self._lock:
            changed = lost != self._lost
            self._lost = lost
            self._state = int(msg.state)
        if changed:
            self._logger.info("track lost" if lost else "track held")
