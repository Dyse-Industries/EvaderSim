#!/usr/bin/env python
"""Companion health: required nodes are up, and required topics meet their rates.

Publishes a latched JSON snapshot on ``/companion/health``. Goal status stays on
each goal server's ``/diagnostics`` status.
"""

from __future__ import annotations

from collections import deque
from collections.abc import Callable
from typing import Any

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String

from evader_estimation.health_checks import (
    REQUIRED_NODES,
    REQUIRED_RATES,
    HealthSnapshot,
    evaluate,
    format_problems,
    fq_name,
)
from evader_interfaces.msg import TrackStatus
from evader_ros.qos import LATCHED

CHECK_PERIOD_S = 1.0
STARTUP_GRACE_S = 45.0
LOG_THROTTLE_S = 5.0
_WINDOW_S = 2.0
_TOPIC_TYPES = {
    "/ugv/track_status": TrackStatus,
}


class CompanionHealth(Node):
    """Watch the hardcoded node list and topic rates."""

    def __init__(self, **node_kwargs: object) -> None:
        """Subscribe to the rated topics and start the check timer."""
        super().__init__("companion_health", **node_kwargs)
        self._started: float | None = None
        self._last_log_level: str | None = None
        self._last_log_s = -LOG_THROTTLE_S
        self._arrivals: dict[str, deque[float]] = {topic: deque() for topic, _hz in REQUIRED_RATES}

        self._pub = self.create_publisher(String, "/companion/health", LATCHED)
        for topic, _min_hz in REQUIRED_RATES:
            self.create_subscription(_TOPIC_TYPES[topic], topic, self._make_rx(topic), 10)

        self.create_timer(CHECK_PERIOD_S, self._tick)
        self.get_logger().info(
            f"monitoring {len(REQUIRED_NODES)} nodes and {len(REQUIRED_RATES)} topic rates "
            f"(startup grace {STARTUP_GRACE_S:g} s)"
        )

    def _now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _make_rx(self, topic: str) -> Callable[[Any], None]:
        def _on_msg(_msg: Any) -> None:
            self._arrivals[topic].append(self._now_s())

        return _on_msg

    def _graph_names(self) -> set[str]:
        names = set()
        for name, namespace in self.get_node_names_and_namespaces():
            names.add(fq_name(name, namespace))
        return names

    def _rates(self) -> dict[str, float | None]:
        now = self._now_s()
        out: dict[str, float | None] = {}
        for topic, _min_hz in REQUIRED_RATES:
            q = self._arrivals[topic]
            cutoff = now - _WINDOW_S
            while q and q[0] < cutoff:
                q.popleft()
            if not q:
                out[topic] = None
            elif len(q) < 2:
                out[topic] = 0.0
            else:
                span = q[-1] - q[0]
                out[topic] = float("inf") if span <= 0.0 else (len(q) - 1) / span
        return out

    def _tick(self) -> None:
        now = self._now_s()
        if self._started is None and now > 0.0:
            self._started = now
        elapsed = 0.0 if self._started is None else max(0.0, now - self._started)
        grace = STARTUP_GRACE_S - elapsed
        snap = evaluate(self._graph_names(), self._rates(), grace_remaining_s=grace)
        msg = String()
        msg.data = snap.to_json()
        self._pub.publish(msg)
        self._log(snap)

    def _log(self, snap: HealthSnapshot) -> None:
        problems = format_problems(snap)
        if not problems:
            if self._last_log_level in ("error", "warn"):
                self.get_logger().info("all required nodes healthy")
            self._last_log_level = "ok"
            return
        now = self._now_s()
        changed = snap.level != self._last_log_level
        due = (now - self._last_log_s) >= LOG_THROTTLE_S
        if not changed and not due:
            return
        self._last_log_level = snap.level
        self._last_log_s = now
        if snap.level == "error":
            self.get_logger().error(f"required field stack failed: {problems}")
        else:
            self.get_logger().warn(f"waiting for field stack: {problems}")


def main(args: list[str] | None = None) -> None:
    """Spin the companion health node."""
    rclpy.init(args=args)
    node = CompanionHealth()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
