#!/usr/bin/env python
"""Companion within-run estimand accumulator.

Publishes cumulative ``/companion/run_stats`` (``ModelParam``) for host cross-run
pooling. This is a first-class companion node, not debug instrumentation.
"""

from __future__ import annotations

import math

import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

from evader_interfaces.msg import BeaconObservation, ModelParam, TrackStatus
from evader_py.estimation.run_stats import RunStatsAccumulator, quat_to_rpy


class RunStatsNode(Node):
    """Accumulate phase-2 estimands and publish a low-rate summary."""

    def __init__(self) -> None:
        """Declare parameters and wire observation/attitude subscriptions."""
        super().__init__("run_stats")
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("uav_frame", "uav/base_link")
        self.declare_parameter("gate_px", 12.0)
        self.declare_parameter("publish_rate_hz", 1.0)
        self.declare_parameter("tf_rate_hz", 10.0)

        self._map = str(self.get_parameter("map_frame").value)
        self._uav = str(self.get_parameter("uav_frame").value)
        gate = float(self.get_parameter("gate_px").value)
        self._acc = RunStatsAccumulator()
        self._acc.set_gate_px(gate, source=f"node parameter gate_px={gate:g}")

        self._buffer = Buffer()
        self._listener = TransformListener(self._buffer, self)
        self._pub = self.create_publisher(ModelParam, "/companion/run_stats", 10)
        self.create_subscription(BeaconObservation, "/uav/beacon/observation", self._on_obs, 10)
        self.create_subscription(TrackStatus, "/ugv/track_status", self._on_track, 10)

        pub_hz = float(self.get_parameter("publish_rate_hz").value)
        tf_hz = float(self.get_parameter("tf_rate_hz").value)
        self.create_timer(1.0 / max(pub_hz, 1e-3), self._publish)
        self.create_timer(1.0 / max(tf_hz, 1e-3), self._on_tf_tick)
        self._saw_obs = False
        self._saw_track = False
        self._saw_tf = False
        self._start_s = self.get_clock().now().nanoseconds * 1e-9
        self._warned_inputs = False
        self.get_logger().info(
            f"map={self._map} uav={self._uav} gate_px={gate:g} publish_rate_hz={pub_hz:g}"
        )

    def _on_obs(self, msg: BeaconObservation) -> None:
        if not self._saw_obs:
            self._saw_obs = True
            self.get_logger().info("first beacon observation")
        t = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
        centroids = [[float(c.x), float(c.y)] for c in msg.centroids_px]
        self._acc.on_observation(t, centroids, bool(msg.pose_valid))

    def _on_track(self, msg: TrackStatus) -> None:
        if not self._saw_track:
            self._saw_track = True
            self.get_logger().info("first track status")
        self._acc.on_track_status(int(msg.state))

    def _on_tf_tick(self) -> None:
        try:
            tr: TransformStamped = self._buffer.lookup_transform(
                self._map, self._uav, rclpy.time.Time()
            )
        except TransformException:
            self._warn_missing_inputs()
            return
        if not self._saw_tf:
            self._saw_tf = True
            self.get_logger().info(f"first TF {self._map} -> {self._uav}")
        q = tr.transform.rotation
        roll, pitch, yaw = quat_to_rpy(float(q.x), float(q.y), float(q.z), float(q.w))
        self._acc.on_attitude(roll, pitch, yaw)
        self._acc.on_height_m(float(tr.transform.translation.z))

    def _warn_missing_inputs(self) -> None:
        """Warn once when required inputs stay missing after a short window."""
        if self._warned_inputs:
            return
        age = self.get_clock().now().nanoseconds * 1e-9 - self._start_s
        if age < 5.0:
            return
        missing = []
        if not self._saw_tf:
            missing.append(f"TF {self._map}->{self._uav}")
        if not self._saw_obs:
            missing.append("/uav/beacon/observation")
        if not self._saw_track:
            missing.append("/ugv/track_status")
        if not missing:
            return
        self._warned_inputs = True
        self.get_logger().warn(f"no input after {age:.0f}s: {', '.join(missing)}")

    def _publish(self) -> None:
        self._warn_missing_inputs()
        estimands, notes = self._acc.snapshot()
        msg = ModelParam()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self._map
        names: list[str] = []
        values: list[float] = []
        statuses: list[str] = []
        sources: list[str] = []
        for eid, value in estimands.items():
            names.append(eid)
            values.append(float(value) if math.isfinite(value) else float("nan"))
            note = notes.get(eid, "")
            if math.isfinite(value):
                statuses.append("observed")
            else:
                statuses.append("unavailable")
            sources.append(note)
        msg.name = names
        msg.value = values
        msg.status = statuses
        msg.source = sources
        self._pub.publish(msg)
        self.get_logger().debug("published run_stats", throttle_duration_sec=10.0)


def main(args: list[str] | None = None) -> None:
    """Spin the run_stats companion node."""
    rclpy.init(args=args)
    node = RunStatsNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
