#!/usr/bin/env python
"""Downstream UGV odometry fusion: Rover EKF3 pose/twist + companion EKF covariance -> /ugv/odom.

Strictly a downstream sink: ``/ugv/odom`` is never fed back into ``ugv_estimator`` or
ArduRover EKF3. When ArduRover EKF3 (``/ugv/mavros/local_position/odom``) is fresh and
finite, publishes Rover EKF3's IMU-smoothed pose and twist with the companion EKF's
calibrated covariance unless the companion EKF holds a visual lock (``TrackStatus.LOCKED``)
and disagrees past the agreement gate. A coasting, acquiring, or lost companion EKF
never vetoes a fresh Rover EKF3. Falls back to ``/ugv/ugv_estimator/odom`` when Rover
EKF3 is missing or stale (startup, link loss, or offline bag replay).
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from evader_py.vehicles.rover import wrap_pi

SOURCE_COMPANION = "companion"
SOURCE_ROVER_EKF3 = "rover_ekf3"


@dataclass(frozen=True)
class PoseSample:
    """Minimal planar pose snapshot for freshness and agreement gating."""

    stamp_s: float
    x: float
    y: float
    yaw_rad: float

    def is_finite(self) -> bool:
        """True when stamp, position, and yaw are all finite."""
        return (
            math.isfinite(self.stamp_s)
            and math.isfinite(self.x)
            and math.isfinite(self.y)
            and math.isfinite(self.yaw_rad)
        )


class OdomFusionCore:
    """Pure source-selection policy (no ROS imports)."""

    def __init__(
        self,
        *,
        rover_stale_s: float = 0.5,
        max_pos_diff_m: float = 2.0,
        max_yaw_diff_rad: float = 0.5,
    ) -> None:
        """Configure freshness and agreement gates."""
        self.rover_stale_s = float(rover_stale_s)
        self.max_pos_diff_m = float(max_pos_diff_m)
        self.max_yaw_diff_rad = float(max_yaw_diff_rad)
        self.companion: PoseSample | None = None
        self.rover: PoseSample | None = None
        self.companion_locked: bool = False

    def update_companion(self, sample: PoseSample) -> None:
        """Record the latest companion EKF sample."""
        if sample.is_finite():
            self.companion = sample

    def update_rover(self, sample: PoseSample) -> None:
        """Record the latest ArduRover EKF3 sample."""
        if sample.is_finite():
            self.rover = sample

    def update_companion_locked(self, locked: bool) -> None:
        """Record whether the companion EKF currently holds a visual lock."""
        self.companion_locked = bool(locked)

    def select_source(self, now_s: float) -> str:
        """Return ``SOURCE_ROVER_EKF3`` when fresh and not vetoed by a locked companion."""
        rover = self.rover
        if rover is None or not math.isfinite(now_s):
            return SOURCE_COMPANION
        if now_s - rover.stamp_s > self.rover_stale_s:
            return SOURCE_COMPANION
        comp = self.companion
        if comp is None or not self.companion_locked:
            return SOURCE_ROVER_EKF3
        pos_diff = math.hypot(rover.x - comp.x, rover.y - comp.y)
        yaw_diff = abs(float(wrap_pi(rover.yaw_rad - comp.yaw_rad)))
        if pos_diff <= self.max_pos_diff_m and yaw_diff <= self.max_yaw_diff_rad:
            return SOURCE_ROVER_EKF3
        return SOURCE_COMPANION


def _quat_yaw(qx: float, qy: float, qz: float, qw: float) -> float:
    return math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))


def _sample_from_odom(msg: object, stamp_s: float) -> PoseSample:
    p = msg.pose.pose.position  # type: ignore[attr-defined]
    q = msg.pose.pose.orientation  # type: ignore[attr-defined]
    return PoseSample(
        stamp_s=stamp_s,
        x=float(p.x),
        y=float(p.y),
        yaw_rad=_quat_yaw(float(q.x), float(q.y), float(q.z), float(q.w)),
    )


def _stamp_s(msg: object) -> float:
    stamp = msg.header.stamp  # type: ignore[attr-defined]
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


try:
    import rclpy
    from geometry_msgs.msg import TransformStamped
    from nav_msgs.msg import Odometry
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from tf2_ros import TransformBroadcaster

    from evader_interfaces.msg import TrackStatus

    class UgvOdomFusion(Node):
        """ROS 2 node publishing canonical ``/ugv/odom`` and TF ``map -> ugv/base_link``."""

        def __init__(self, **node_kwargs: object) -> None:
            """Declare parameters, subscriptions, publisher, and TF broadcaster."""
            super().__init__("odom_fusion", **node_kwargs)
            self.declare_parameter("map_frame", "map")
            self.declare_parameter("ugv_frame", "ugv/base_link")
            self.declare_parameter("companion_odom_topic", "/ugv/ugv_estimator/odom")
            self.declare_parameter("track_status_topic", "/ugv/track_status")
            self.declare_parameter("rover_odom_topic", "/ugv/mavros/local_position/odom")
            self.declare_parameter("output_odom_topic", "/ugv/odom")
            self.declare_parameter("rover_stale_s", 0.5)
            self.declare_parameter("max_pos_diff_m", 2.0)
            self.declare_parameter("max_yaw_diff_rad", 0.5)

            p = lambda n: self.get_parameter(n).value  # noqa: E731
            self.map_frame = str(p("map_frame"))
            self.ugv_frame = str(p("ugv_frame"))
            self.core = OdomFusionCore(
                rover_stale_s=float(p("rover_stale_s")),
                max_pos_diff_m=float(p("max_pos_diff_m")),
                max_yaw_diff_rad=float(p("max_yaw_diff_rad")),
            )
            self._last_companion: Odometry | None = None
            self._active_source: str | None = None

            self.odom_pub = self.create_publisher(Odometry, str(p("output_odom_topic")), 10)
            self.tf_broadcaster = TransformBroadcaster(self)
            self.create_subscription(
                Odometry, str(p("companion_odom_topic")), self._on_companion, 10
            )
            self.create_subscription(
                TrackStatus, str(p("track_status_topic")), self._on_track_status, 10
            )
            self.create_subscription(
                Odometry,
                str(p("rover_odom_topic")),
                self._on_rover,
                qos_profile_sensor_data,
            )

        def _now_s(self) -> float:
            return self.get_clock().now().nanoseconds * 1e-9

        def _record_source(self, source: str) -> None:
            if source != self._active_source:
                self._active_source = source
                self.get_logger().info(f"/ugv/odom source: {source}")

        def _on_track_status(self, msg: TrackStatus) -> None:
            self.core.update_companion_locked(int(msg.state) == TrackStatus.LOCKED)
            self._record_source(self.core.select_source(self._now_s()))

        def _on_companion(self, msg: Odometry) -> None:
            self._last_companion = msg
            self.core.update_companion(_sample_from_odom(msg, _stamp_s(msg)))
            source = self.core.select_source(self._now_s())
            self._record_source(source)
            if source == SOURCE_COMPANION:
                self._publish(msg)

        def _on_rover(self, msg: Odometry) -> None:
            now_s = self._now_s()
            self.core.update_rover(_sample_from_odom(msg, now_s))
            source = self.core.select_source(now_s)
            self._record_source(source)
            if source != SOURCE_ROVER_EKF3:
                return
            out = Odometry()
            out.header.stamp = msg.header.stamp
            out.header.frame_id = self.map_frame
            out.child_frame_id = self.ugv_frame
            out.pose.pose = msg.pose.pose
            out.twist.twist = msg.twist.twist
            if self._last_companion is not None:
                out.pose.covariance = list(self._last_companion.pose.covariance)
                out.twist.covariance = list(self._last_companion.twist.covariance)
            else:
                out.pose.covariance = list(msg.pose.covariance)
                out.twist.covariance = list(msg.twist.covariance)
            self._publish(out)

        def _publish(self, msg: Odometry) -> None:
            self.odom_pub.publish(msg)
            tf_msg = TransformStamped()
            tf_msg.header.stamp = msg.header.stamp
            tf_msg.header.frame_id = msg.header.frame_id or self.map_frame
            tf_msg.child_frame_id = msg.child_frame_id or self.ugv_frame
            tf_msg.transform.translation.x = float(msg.pose.pose.position.x)
            tf_msg.transform.translation.y = float(msg.pose.pose.position.y)
            tf_msg.transform.translation.z = float(msg.pose.pose.position.z)
            tf_msg.transform.rotation = msg.pose.pose.orientation
            self.tf_broadcaster.sendTransform(tf_msg)

    def main() -> None:
        """Run the UGV odometry fusion node until interrupted."""
        rclpy.init()
        node = UgvOdomFusion()
        try:
            rclpy.spin(node)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()

except ImportError:  # pragma: no cover - host unit tests without rclpy
    pass


if __name__ == "__main__":
    main()
