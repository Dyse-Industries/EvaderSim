#!/usr/bin/env python
"""Always-on UAV position controller.

Runs continuously in the companion stack. Subscribes to the car estimate on /ugv/odom
and /ugv/track_status, computes the viewing offset and velocity command via
evader_py.follow, and publishes ENU velocity commands to MAVROS whenever the quad is
connected, armed, and in GUIDED. Yields immediately (publishes nothing) when the quad
leaves GUIDED or disarms.
"""

import math
import threading

import rclpy
from evadersim_interfaces.msg import TrackStatus
from geometry_msgs.msg import PoseStamped, TwistStamped
from mavros_msgs.msg import State
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time

from evader_py import follow as law

FOLLOW_GAINS = ("kp", "kff", "kz", "height_m", "v_max", "vz_max", "k_yaw", "yaw_rate_max")


def yaw_of(q):
    """ENU yaw of a quaternion."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class UavPositionController(Node):
    def __init__(self):
        super().__init__("uav_position_controller")
        self.declare_parameter("mavros_ns", "/uav/mavros")
        self.declare_parameter("rate_hz", 20.0)
        for name in FOLLOW_GAINS + ("stale_s", "max_command_rate_hz"):
            self.declare_parameter(f"follow.{name}", Parameter.Type.DOUBLE)
        self.declare_parameter("follow.trail_m", Parameter.Type.DOUBLE_ARRAY)

        p = lambda n: self.get_parameter(n).value  # noqa: E731
        trail = list(p("follow.trail_m") or [])
        if len(trail) % 2:
            raise ValueError("follow.trail_m must hold (speed, distance) pairs")
        self.gains = law.FollowGains(**{n: float(p(f"follow.{n}")) for n in FOLLOW_GAINS},
                                     trail=tuple(zip(trail[0::2], trail[1::2])))
        self.stale_s = float(p("follow.stale_s"))
        self.max_rate_hz = float(p("follow.max_command_rate_hz"))
        rate_hz = float(p("rate_hz"))
        for name, val in (("stale_s", self.stale_s), ("max_command_rate_hz", self.max_rate_hz), ("rate_hz", rate_hz)):
            if not (math.isfinite(val) and val > 0.0):
                raise ValueError(f"{name} must be finite and positive")

        ns = p("mavros_ns")
        self.lock = threading.Lock()
        self.state = None
        self.pose = None
        self.velocity = None
        self.car = None       # (law.CarEstimate, stamp_s)
        self.track = None
        self.last_command_s = -math.inf
        self.last_decision = None
        self.tracking_active = False

        self.create_subscription(State, f"{ns}/state", self._on_state, 10)
        self.create_subscription(PoseStamped, f"{ns}/local_position/pose", self._on_pose, qos_profile_sensor_data)
        self.create_subscription(TwistStamped, f"{ns}/local_position/velocity_local", self._on_velocity,
                                 qos_profile_sensor_data)
        self.create_subscription(Odometry, "/ugv/odom", self._on_car, 10)
        self.create_subscription(TrackStatus, "/ugv/track_status", self._on_track, 10)
        self.vel_pub = self.create_publisher(TwistStamped, f"{ns}/setpoint_velocity/cmd_vel", 10)
        self.create_timer(1.0 / rate_hz, self._tick)

    def _now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_state(self, msg):
        with self.lock:
            self.state = msg

    def _on_pose(self, msg):
        with self.lock:
            self.pose = msg

    def _on_velocity(self, msg):
        with self.lock:
            self.velocity = msg

    def _on_track(self, msg):
        with self.lock:
            self.track = msg

    def _on_car(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        speed = msg.twist.twist.linear.x if msg.twist.covariance[0] >= 0.0 else math.nan
        car = law.CarEstimate(p.x, p.y, yaw_of(q), speed)
        with self.lock:
            self.car = (car, Time.from_msg(msg.header.stamp).nanoseconds * 1e-9)
        self._command_if_following()

    def _decision(self):
        with self.lock:
            st, car, track = self.state, self.car, self.track
        guided = bool(st and st.connected and st.mode == "GUIDED")
        armed = bool(st and st.armed)
        age = self._now_s() - car[1] if car is not None else math.inf
        locked = track is not None and track.state == TrackStatus.LOCKED
        return law.decide(guided, armed, locked, age, self.stale_s)

    def _publish(self, cmd):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        msg.twist.linear.x = cmd.vx
        msg.twist.linear.y = cmd.vy
        msg.twist.linear.z = cmd.vz
        msg.twist.angular.z = cmd.yaw_rate
        self.vel_pub.publish(msg)

    def _command_if_following(self):
        if self._decision() != law.FOLLOW:
            return
        now = self._now_s()
        with self.lock:
            pose, vel, car = self.pose, self.velocity, self.car
            if now - self.last_command_s < 1.0 / self.max_rate_hz:
                return
            if pose is None or vel is None or car is None:
                return
            self.last_command_s = now
            self.tracking_active = True
        p = pose.pose.position
        quad = law.QuadState(p.x, p.y, p.z, yaw_of(pose.pose.orientation),
                             vel.twist.linear.x, vel.twist.linear.y)
        self._publish(law.follow_command(car[0], quad, self.gains))

    def _tick(self):
        d = self._decision()
        if d != self.last_decision:
            self.last_decision = d
            self.get_logger().info(f"position_controller: {d}")
        if d == law.RELEASE:
            self.tracking_active = False
            return
        if d == law.HOLD and self.tracking_active:
            self._publish(law.STOP)


def main():
    rclpy.init()
    node = UavPositionController()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
