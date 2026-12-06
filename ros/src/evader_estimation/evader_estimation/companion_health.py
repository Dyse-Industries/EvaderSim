#!/usr/bin/env python
"""Companion field-node health: graph presence and topic heartbeats.

Publishes a latched JSON snapshot on ``/companion/health`` and logs ERROR/WARN when
required nodes are missing or required topics go silent. Algorithm quality stays on
track status and bag plots; this node only answers "is the field stack alive?".
"""

from __future__ import annotations

import time
from collections.abc import Callable
from typing import Any

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from evader_estimation.health_checks import (
    REQUIRED_NODES,
    HealthSnapshot,
    HeartbeatSpec,
    evaluate,
    format_problems,
    fq_name,
)
from evader_interfaces.msg import TrackStatus


class CompanionHealth(Node):
    """Watch required companion nodes and their heartbeat topics."""

    def __init__(self) -> None:
        """Declare check parameters and start the watch timer."""
        super().__init__("companion_health")
        self.declare_parameter("check_period_s", 1.0)
        self.declare_parameter("startup_grace_s", 30.0)
        self.declare_parameter("track_status_max_age_s", 1.0)
        self.declare_parameter("log_throttle_s", 5.0)

        period = float(self.get_parameter("check_period_s").value)
        self._grace_s = float(self.get_parameter("startup_grace_s").value)
        self._log_throttle_s = float(self.get_parameter("log_throttle_s").value)
        self._started = time.monotonic()
        self._last_log_level: str | None = None
        self._last_log_mono = 0.0
        self._last_rx: dict[str, float] = {}

        # track_status is published at a fixed rate as soon as the estimator is up.
        # flight_phase is goal-driven (often idle until FollowCar), so it is not a heartbeat.
        self._heartbeats = (
            HeartbeatSpec(
                "/ugv/track_status",
                float(self.get_parameter("track_status_max_age_s").value),
                ("ugv_estimator", "/ugv"),
            ),
        )
        self._hb_types = {
            "/ugv/track_status": TrackStatus,
        }

        latch = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._pub = self.create_publisher(String, "/companion/health", latch)
        for hb in self._heartbeats:
            self.create_subscription(
                self._hb_types[hb.topic], hb.topic, self._make_rx(hb.topic), 10
            )

        self.create_timer(period, self._tick)
        self.get_logger().info(
            f"monitoring {len(REQUIRED_NODES)} required nodes (startup grace {self._grace_s:g} s)"
        )

    def _make_rx(self, topic: str) -> Callable[[Any], None]:
        def _on_msg(_msg: Any) -> None:
            self._last_rx[topic] = time.monotonic()

        return _on_msg

    def _graph_names(self) -> set[str]:
        names = set()
        for name, namespace in self.get_node_names_and_namespaces():
            names.add(fq_name(name, namespace))
        return names

    def _ages(self) -> dict[str, float | None]:
        now = time.monotonic()
        out: dict[str, float | None] = {}
        for hb in self._heartbeats:
            t = self._last_rx.get(hb.topic)
            out[hb.topic] = None if t is None else now - t
        return out

    def _tick(self) -> None:
        grace = self._grace_s - (time.monotonic() - self._started)
        snap = evaluate(
            self._graph_names(),
            self._ages(),
            grace_remaining_s=grace,
            heartbeats=self._heartbeats,
        )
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
        now = time.monotonic()
        changed = snap.level != self._last_log_level
        due = (now - self._last_log_mono) >= self._log_throttle_s
        if not changed and not due:
            return
        self._last_log_level = snap.level
        self._last_log_mono = now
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
