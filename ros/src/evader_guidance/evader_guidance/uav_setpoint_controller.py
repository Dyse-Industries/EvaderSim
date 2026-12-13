#!/usr/bin/env python
"""Quad setpoint controller.

The only publisher of /uav/mavros setpoint_position/local and setpoint_velocity/cmd_vel.
It streams only while this lifecycle node is active, the quad is armed in GUIDED, and
/uav/flight_phase asks for a pose or a follow. The goal server publishes that phase.
It does not arm, change mode, take off, or land.
"""

import math

import rclpy
from geometry_msgs.msg import PoseStamped, TwistStamped
from mavros_msgs.msg import State
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.lifecycle import LifecycleNode, LifecycleState, TransitionCallbackReturn
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data

from evader_interfaces.msg import FlightPhase, TrackStatus
from evader_msg_io import PHASE, Ros2PosePub, Ros2TwistPub, car_estimate_from_odom, yaw_of
from evader_py.guidance import viewing_follow as law

FOLLOW_GAINS = ("kp", "kff", "kz", "height_m", "v_max", "vz_max", "k_yaw", "yaw_rate_max")


class UavSetpointController(LifecycleNode):
    """Streams a position or a follow velocity while a goal has activated it."""

    def __init__(self) -> None:
        """Declare the follow gains. Interfaces are created on configure."""
        super().__init__("uav_setpoint_controller")
        self.declare_parameter("mavros_ns", "/uav/mavros")
        self.declare_parameter("setpoint_rate_hz", 10.0)
        for name in (*FOLLOW_GAINS, "stale_s", "max_command_rate_hz"):
            self.declare_parameter(f"follow.{name}", Parameter.Type.DOUBLE)
        # Stored for a later coast altitude. The velocity command uses follow.height_m.
        self.declare_parameter("follow.coast_height_m", Parameter.Type.DOUBLE)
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
        self.mode = FlightPhase.IDLE
        self.phase = FlightPhase.IDLE
        self.target = None
        self.velocity_cmd = None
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
            self.get_logger().error(f"{exc}")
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
        self.create_subscription(FlightPhase, "/uav/flight_phase", self._on_phase, PHASE)
        self.pose_pub = Ros2PosePub(self, f"{ns}/setpoint_position/local")
        self.vel_pub = Ros2TwistPub(self, f"{ns}/setpoint_velocity/cmd_vel")
        self.configured = True
        self.get_logger().info(f"configured (mavros_ns={ns}, setpoint_rate_hz={rate})")
        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, state: LifecycleState) -> TransitionCallbackReturn:
        """Start the pose repeat timer."""
        ret = super().on_activate(state)
        if ret != TransitionCallbackReturn.SUCCESS:
            return ret
        self.active = True
        rate = float(self.get_parameter("setpoint_rate_hz").value)
        self.timer = self.create_timer(1.0 / rate, self._tick)
        self.get_logger().info("activated")
        return TransitionCallbackReturn.SUCCESS

    def on_deactivate(self, state: LifecycleState) -> TransitionCallbackReturn:
        """Stop streaming. The last setpoint is not replaced."""
        self.active = False
        if self.timer is not None:
            self.timer.cancel()
            self.destroy_timer(self.timer)
            self.timer = None
        self.get_logger().info("deactivated")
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
        self.mode = msg.mode
        self.phase = msg.phase
        self.target = msg.target
        self.velocity_cmd = msg.velocity

    def _on_car(self, msg: Odometry) -> None:
        self.car = car_estimate_from_odom(msg)
        if self.mode == FlightPhase.FOLLOW:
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
        self.vel_pub.publish(
            self.get_clock().now().to_msg(),
            vx=cmd.vx,
            vy=cmd.vy,
            vz=cmd.vz,
            yaw_rate=cmd.yaw_rate,
        )

    def _publish_pose(self) -> None:
        target = self.target
        if target is None:
            return
        self.pose_pub.publish(
            self.get_clock().now().to_msg(),
            target.pose,
            frame_id=target.header.frame_id or "map",
        )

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

    def _log_idle(self, reason: str) -> None:
        """DEBUG when the timer runs but does not stream."""
        self.get_logger().debug(reason, throttle_duration_sec=5.0)

    def _tick(self) -> None:
        """Repeat a pose, re-issue follow on the last car estimate, or stop when stale."""
        if not self.active:
            return
        if not self._guided():
            self._log_idle("not_guided")
            return
        if self.mode == FlightPhase.POSE:
            if self.target is None or self.pose is None:
                self._log_idle("missing_pose" if self.pose is None else "missing_target")
                return
            self._publish_pose()
        elif self.mode == FlightPhase.VELOCITY:
            if self.velocity_cmd is None:
                self._log_idle("missing_velocity")
                return
            self.vel_pub.publish(
                self.get_clock().now().to_msg(),
                vx=float(self.velocity_cmd.linear.x),
                vy=float(self.velocity_cmd.linear.y),
                vz=float(self.velocity_cmd.linear.z),
                yaw_rate=float(self.velocity_cmd.angular.z),
            )
        elif self.mode == FlightPhase.FOLLOW:
            decision = self._decision()
            if decision == law.FOLLOW:
                if self.pose is None or self.velocity is None or self.car is None:
                    self._log_idle("missing_pose")
                    return
                # Odom may pause during a vision gap; keep streaming so GUIDED does not time out.
                self._command_follow()
            elif decision == law.HOLD:
                self._publish_velocity(law.STOP)
            else:
                self._log_idle(f"follow_decision={decision}")
        else:
            self._log_idle(f"phase={self.phase}")


def main() -> None:
    """Run the setpoint controller until the process is interrupted."""
    rclpy.init()
    node = UavSetpointController()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
