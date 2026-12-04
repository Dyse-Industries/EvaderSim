#!/usr/bin/env python
"""Quad setpoint controller.

The only publisher of /uav/mavros setpoint_position/local and setpoint_velocity/cmd_vel.
It streams only while this lifecycle node is active, the quad is armed in GUIDED, and
/uav/flight_phase asks for a pose or a follow. The goal server publishes that phase.
It does not arm, change mode, take off, or land.
"""

import math

import rclpy
from geometry_msgs.msg import PoseStamped, Quaternion, TwistStamped
from mavros_msgs.msg import State
from nav_msgs.msg import Odometry
from rclpy.lifecycle import LifecycleNode, LifecycleState, TransitionCallbackReturn
from rclpy.parameter import Parameter
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from rclpy.time import Time

from evader_py import follow as law
from evadersim_interfaces.msg import FlightPhase, TrackStatus

FOLLOW_GAINS = ("kp", "kff", "kz", "height_m", "v_max", "vz_max", "k_yaw", "yaw_rate_max")
PHASE_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)


def yaw_of(q: Quaternion) -> float:
    """ENU yaw of a quaternion."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class UavSetpointController(LifecycleNode):
    """Streams a position or a follow velocity while a goal has activated it."""

    def __init__(self) -> None:
        """Declare the follow gains. Interfaces are created on configure."""
        super().__init__("uav_setpoint_controller")
        self.declare_parameter("mavros_ns", "/uav/mavros")
        self.declare_parameter("setpoint_rate_hz", 10.0)
        for name in (*FOLLOW_GAINS, "stale_s", "max_command_rate_hz"):
            self.declare_parameter(f"follow.{name}", Parameter.Type.DOUBLE)
        self.declare_parameter("follow.trail_m", Parameter.Type.DOUBLE_ARRAY)
        self.active = False
        self.configured = False
        self.gains = None
        self.stale_s = 0.0
        self.max_rate_hz = 0.0
        self.state = None
        self.pose = None
        self.velocity = None
        self.car = None
        self.track = None
        self.phase = FlightPhase.IDLE
        self.target = None
        self.last_command_s = -math.inf
        self.timer = None
        self.pose_pub = None
        self.vel_pub = None

    def on_configure(self, state: LifecycleState) -> TransitionCallbackReturn:
        """Load the follow gains and create the setpoint publishers."""
        ret = super().on_configure(state)
        if ret != TransitionCallbackReturn.SUCCESS:
            return ret
        if self.configured:
            return TransitionCallbackReturn.SUCCESS
        try:
            self.gains = self._gains()
            self.stale_s = float(self.get_parameter("follow.stale_s").value)
            self.max_rate_hz = float(self.get_parameter("follow.max_command_rate_hz").value)
            rate = float(self.get_parameter("setpoint_rate_hz").value)
            for name, val in (
                ("stale_s", self.stale_s),
                ("max_command_rate_hz", self.max_rate_hz),
                ("setpoint_rate_hz", rate),
            ):
                if not (math.isfinite(val) and val > 0.0):
                    raise ValueError(f"{name} must be finite and positive")
        except (ValueError, TypeError) as exc:
            self.get_logger().error(f"configure: {exc}")
            return TransitionCallbackReturn.FAILURE
        ns = self.get_parameter("mavros_ns").value
        self.create_subscription(State, f"{ns}/state", self._on_state, 10)
        self.create_subscription(
            PoseStamped, f"{ns}/local_position/pose", self._on_pose, qos_profile_sensor_data
        )
        self.create_subscription(
            TwistStamped,
            f"{ns}/local_position/velocity_local",
            self._on_velocity,
            qos_profile_sensor_data,
        )
        self.create_subscription(Odometry, "/ugv/odom", self._on_car, 10)
        self.create_subscription(TrackStatus, "/ugv/track_status", self._on_track, 10)
        self.create_subscription(FlightPhase, "/uav/flight_phase", self._on_phase, PHASE_QOS)
        self.pose_pub = self.create_publisher(PoseStamped, f"{ns}/setpoint_position/local", 10)
        self.vel_pub = self.create_publisher(TwistStamped, f"{ns}/setpoint_velocity/cmd_vel", 10)
        self.configured = True
        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, state: LifecycleState) -> TransitionCallbackReturn:
        """Start the pose repeat timer."""
        ret = super().on_activate(state)
        if ret != TransitionCallbackReturn.SUCCESS:
            return ret
        self.active = True
        rate = float(self.get_parameter("setpoint_rate_hz").value)
        self.timer = self.create_timer(1.0 / rate, self._tick)
        return TransitionCallbackReturn.SUCCESS

    def on_deactivate(self, state: LifecycleState) -> TransitionCallbackReturn:
        """Stop streaming. The last setpoint is not replaced."""
        self.active = False
        if self.timer is not None:
            self.timer.cancel()
            self.destroy_timer(self.timer)
            self.timer = None
        return super().on_deactivate(state)

    def _gains(self) -> law.FollowGains:
        p = lambda n: self.get_parameter(f"follow.{n}").value  # noqa: E731
        trail = list(p("trail_m") or [])
        if len(trail) % 2:
            raise ValueError("follow.trail_m must hold (speed, distance) pairs")
        return law.FollowGains(
            **{n: float(p(n)) for n in FOLLOW_GAINS},
            trail=tuple(zip(trail[0::2], trail[1::2], strict=False)),
        )

    def _now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_state(self, msg: State) -> None:
        self.state = msg

    def _on_pose(self, msg: PoseStamped) -> None:
        self.pose = msg

    def _on_velocity(self, msg: TwistStamped) -> None:
        self.velocity = msg

    def _on_track(self, msg: TrackStatus) -> None:
        self.track = msg

    def _on_phase(self, msg: FlightPhase) -> None:
        self.phase = msg.phase
        self.target = msg.target

    def _on_car(self, msg: Odometry) -> None:
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        speed = msg.twist.twist.linear.x if msg.twist.covariance[0] >= 0.0 else math.nan
        self.car = (
            law.CarEstimate(p.x, p.y, yaw_of(q), speed),
            Time.from_msg(msg.header.stamp).nanoseconds * 1e-9,
        )
        if self.phase == FlightPhase.FOLLOW:
            self._command_follow()

    def _guided(self) -> bool:
        st = self.state
        return bool(st and st.connected and st.armed and st.mode == "GUIDED")

    def _decision(self) -> str:
        car = self.car
        age = self._now_s() - car[1] if car is not None else math.inf
        locked = self.track is not None and self.track.state == TrackStatus.LOCKED
        return law.decide(self._guided(), True, locked, age, self.stale_s)

    def _publish_velocity(self, cmd: law.Command) -> None:
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        msg.twist.linear.x, msg.twist.linear.y, msg.twist.linear.z = cmd.vx, cmd.vy, cmd.vz
        msg.twist.angular.z = cmd.yaw_rate
        self.vel_pub.publish(msg)

    def _publish_pose(self) -> None:
        target = self.target
        if target is None:
            return
        sp = PoseStamped()
        sp.header.stamp = self.get_clock().now().to_msg()
        sp.header.frame_id = target.header.frame_id or "map"
        sp.pose = target.pose
        self.pose_pub.publish(sp)

    def _command_follow(self) -> None:
        """One follow command per new car estimate, at most follow.max_command_rate_hz."""
        if not self.active or not self._guided() or self.gains is None:
            return
        if self._decision() != law.FOLLOW:
            return
        now = self._now_s()
        if now - self.last_command_s < 1.0 / self.max_rate_hz:
            return
        pose, vel, car = self.pose, self.velocity, self.car
        if pose is None or vel is None or car is None:
            return
        self.last_command_s = now
        p = pose.pose.position
        quad = law.QuadState(
            p.x, p.y, p.z, yaw_of(pose.pose.orientation), vel.twist.linear.x, vel.twist.linear.y
        )
        self._publish_velocity(law.follow_command(car[0], quad, self.gains))

    def _tick(self) -> None:
        """Repeat a pose, or command zero velocity for the whole time a follow track is lost."""
        if not self.active or not self._guided():
            return
        if self.phase in (FlightPhase.GOTO, FlightPhase.HOLD):
            self._publish_pose()
        elif self.phase == FlightPhase.FOLLOW and self._decision() == law.HOLD:
            self._publish_velocity(law.STOP)


def main() -> None:
    """Run the setpoint controller until the process is interrupted."""
    rclpy.init()
    node = UavSetpointController()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
