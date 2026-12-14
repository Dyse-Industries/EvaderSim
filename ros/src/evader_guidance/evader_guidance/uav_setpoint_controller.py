#!/usr/bin/env python
"""Quad setpoint controller.

The only publisher of /uav/mavros setpoint_position/local and setpoint_velocity/cmd_vel.
It streams only while this lifecycle node is active, the quad is armed in GUIDED, and
/uav/flight_phase asks for a pose or a follow. The goal server publishes that phase.
It does not arm, change mode, take off, or land.
"""

import math
from dataclasses import replace

import rclpy
from geometry_msgs.msg import PoseStamped, TwistStamped
from mavros_msgs.msg import State
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import SetParametersResult
from rclpy.executors import ExternalShutdownException
from rclpy.lifecycle import LifecycleNode, LifecycleState, TransitionCallbackReturn
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data

from evader_interfaces.msg import FlightPhase, TrackStatus
from evader_msg_io import PHASE, Ros2PosePub, Ros2TwistPub, rover_estimate_from_odom, yaw_of
from evader_py.guidance import viewing_follow as law

FOLLOW_GAINS = ("kp", "kff", "kz", "height_m", "v_max", "vz_max", "k_yaw", "yaw_rate_max")


class UavSetpointController(LifecycleNode):
    """Streams a position or a follow velocity while a goal has activated it."""

    def __init__(self) -> None:
        """Declare the follow gains. Interfaces are created on configure."""
        super().__init__("uav_setpoint_controller")
        self.declare_parameter("mavros_ns", "/uav/mavros")
        self.declare_parameter("setpoint_rate_hz", 10.0)
        for name in (*FOLLOW_GAINS, "coast_height_m", "stale_s", "max_command_rate_hz"):
            self.declare_parameter(f"follow.{name}", Parameter.Type.DOUBLE)
        self.declare_parameter("follow.trail_m", Parameter.Type.DOUBLE_ARRAY)
        self.add_on_set_parameters_callback(self._check_follow_params)
        self.add_post_set_parameters_callback(self._apply_follow_params)
        self.active = False
        self.configured = False
        self.gains = None
        self.coast_height_m = 0.0
        self.stale_s = 0.0
        self.max_rate_hz = 0.0
        self.state = None
        self.pose = None
        self.velocity = None
        self.rover = None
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
        self.create_subscription(Odometry, "/ugv/odom", self._on_rover, 10)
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
        coast = float(self.get_parameter("follow.coast_height_m").value)
        if not math.isfinite(coast) or coast <= 0.0:
            raise ValueError("coast_height_m must be finite and positive")
        self.coast_height_m = coast
        raw = list(self.get_parameter("follow.trail_m").value or [])
        if len(raw) % 2:
            raise ValueError("follow.trail_m must hold (speed, distance) pairs")
        return law.FollowGains(
            **{name: float(self.get_parameter(f"follow.{name}").value) for name in FOLLOW_GAINS},
            trail=tuple(zip(raw[0::2], raw[1::2], strict=False)),
        )

    def _check_follow_params(self, params: list[Parameter]) -> SetParametersResult:
        """Reject a follow height, coast, or trail that the law cannot use."""
        for param in params:
            if param.name in ("follow.height_m", "follow.coast_height_m"):
                value = float(param.value)
                if not math.isfinite(value) or value <= 0.0:
                    return SetParametersResult(
                        successful=False, reason=f"{param.name} must be finite and positive"
                    )
            elif param.name == "follow.trail_m":
                raw = list(param.value or [])
                if len(raw) % 2:
                    return SetParametersResult(
                        successful=False, reason="follow.trail_m must hold (speed, distance) pairs"
                    )
                try:
                    law.require_trail(tuple(zip(raw[0::2], raw[1::2], strict=False)))
                except ValueError as exc:
                    return SetParametersResult(successful=False, reason=str(exc))
        return SetParametersResult(successful=True)

    def _apply_follow_params(self, params: list[Parameter]) -> None:
        """A change on this node is what the next follow command uses."""
        if self.gains is None:
            return
        updates: dict = {}
        for param in params:
            if param.name == "follow.coast_height_m":
                self.coast_height_m = float(param.value)
            elif param.name == "follow.trail_m":
                raw = list(param.value or [])
                updates["trail"] = tuple(zip(raw[0::2], raw[1::2], strict=False))
            elif param.name == "follow.height_m":
                updates["height_m"] = float(param.value)
        if updates:
            self.gains = replace(self.gains, **updates)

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

    def _on_rover(self, msg: Odometry) -> None:
        self.rover = rover_estimate_from_odom(msg)
        if self.mode == FlightPhase.FOLLOW:
            self._command_follow()

    def _guided(self) -> bool:
        st = self.state
        return bool(st and st.connected and st.armed and st.mode == "GUIDED")

    def _decision(self) -> str:
        rover = self.rover
        age = self._now_s() - rover[1] if rover is not None else math.inf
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
        """One follow command per new rover estimate, at most follow.max_command_rate_hz."""
        if not self.active or not self._guided() or self.gains is None:
            return
        if self._decision() != law.FOLLOW:
            return
        now = self._now_s()
        if now - self.last_command_s < 1.0 / self.max_rate_hz:
            return
        pose, vel, rover = self.pose, self.velocity, self.rover
        if pose is None or vel is None or rover is None:
            return
        self.last_command_s = now
        p = pose.pose.position
        quad = law.QuadState(
            p.x, p.y, p.z, yaw_of(pose.pose.orientation), vel.twist.linear.x, vel.twist.linear.y
        )
        self._publish_velocity(law.follow_command(rover[0], quad, self.gains))

    def _log_idle(self, reason: str) -> None:
        """DEBUG when the timer runs but does not stream."""
        self.get_logger().debug(reason, throttle_duration_sec=5.0)

    def _tick(self) -> None:
        """Repeat a pose, re-issue follow on the last rover estimate, or stop when stale."""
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
                if self.pose is None or self.velocity is None or self.rover is None:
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
