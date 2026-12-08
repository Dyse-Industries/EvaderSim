"""Publish where the quad and the rover have been, for the Foxglove 3D view.

Gazebo's world frame is ENU and is the companion map. The truth logger republishes
each model pose; ros_gz_bridge carries them as PoseStamped; this node turns those
into ``nav_msgs/Path`` on ``/uav/path_actual`` and ``/ugv/path_actual``. It runs in
the clock-bridge container, not in the companion, so the estimator never sees it.

    python3 -m evadersim_py.path_actual
"""

from __future__ import annotations

from functools import partial

from evadersim_py.path_trail import Sample, Trail


def main() -> None:
    """Publish both vehicle trails until the process is interrupted."""
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Path
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

    latched = QoSProfile(
        depth=1,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
        reliability=ReliabilityPolicy.RELIABLE,
    )

    class PathActual(Node):
        """One decimated path per bridged model pose."""

        def __init__(self) -> None:
            """Subscribe to the two model poses and publish their trails."""
            super().__init__("path_actual")
            self.declare_parameter("min_step_m", 0.05)
            self.declare_parameter("max_points", 4000)
            self.declare_parameter("publish_period_s", 0.2)
            self.declare_parameter("frame_id", "map")
            self.declare_parameter("ugv_pose", "/sim/ugv/pose")
            self.declare_parameter("uav_pose", "/sim/uav/pose")
            self.declare_parameter("ugv_path", "/ugv/path_actual")
            self.declare_parameter("uav_path", "/uav/path_actual")
            step = float(self.get_parameter("min_step_m").value)
            cap = int(self.get_parameter("max_points").value)
            self.frame_id = str(self.get_parameter("frame_id").value)
            self.sources: dict[str, tuple[Trail, object, bool]] = {}
            self._arm(
                str(self.get_parameter("ugv_pose").value),
                str(self.get_parameter("ugv_path").value),
                step,
                cap,
            )
            self._arm(
                str(self.get_parameter("uav_pose").value),
                str(self.get_parameter("uav_path").value),
                step,
                cap,
            )
            period = float(self.get_parameter("publish_period_s").value)
            self.create_timer(period, self.publish_due)
            self.get_logger().info("path_actual: /ugv/path_actual and /uav/path_actual")

        def _arm(self, pose_topic: str, path_topic: str, step: float, cap: int) -> None:
            """Subscribe to one pose topic and create its latched path publisher."""
            trail = Trail(step, cap)
            pub = self.create_publisher(Path, path_topic, latched)
            self.sources[pose_topic] = (trail, pub, False)
            self.create_subscription(PoseStamped, pose_topic, partial(self.on_pose, pose_topic), 50)

        def on_pose(self, topic: str, msg: PoseStamped) -> None:
            """Append this pose when it has moved far enough."""
            trail, pub, _dirty = self.sources[topic]
            p, q = msg.pose.position, msg.pose.orientation
            sample = Sample(
                int(msg.header.stamp.sec),
                int(msg.header.stamp.nanosec),
                float(p.x),
                float(p.y),
                float(p.z),
                float(q.x),
                float(q.y),
                float(q.z),
                float(q.w),
            )
            if trail.add(sample):
                self.sources[topic] = (trail, pub, True)

        def publish_due(self) -> None:
            """Publish each trail that gained a sample since the last period."""
            for topic, (trail, pub, dirty) in list(self.sources.items()):
                if not dirty:
                    continue
                pub.publish(self.to_path(trail))
                self.sources[topic] = (trail, pub, False)

        def to_path(self, trail: Trail) -> Path:
            """The whole trail as one path in ``frame_id``."""
            path = Path()
            last = trail.points[-1]
            path.header.frame_id = self.frame_id
            path.header.stamp.sec = last.sec
            path.header.stamp.nanosec = last.nsec
            for sample in trail.points:
                pose = PoseStamped()
                pose.header.frame_id = self.frame_id
                pose.header.stamp.sec = sample.sec
                pose.header.stamp.nanosec = sample.nsec
                pose.pose.position.x = sample.x
                pose.pose.position.y = sample.y
                pose.pose.position.z = sample.z
                pose.pose.orientation.x = sample.qx
                pose.pose.orientation.y = sample.qy
                pose.pose.orientation.z = sample.qz
                pose.pose.orientation.w = sample.qw
                path.poses.append(pose)
            return path

    rclpy.init()
    node = PathActual()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
