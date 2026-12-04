#!/usr/bin/env python
"""UAV goal server: one goal at a time, HoverAt or FollowCar.

HoverAt: CONNECT -> ARM (GUIDED, arm) -> TAKEOFF (to target height) -> GOTO (position
setpoint) -> HOLD (hold_s on the ROS clock) -> LAND (until disarmed). A cancel or abort lands.

FollowCar: CONNECT -> ARM -> TAKEOFF (to follow.height_m) -> FOLLOW (duration_s) -> LAND.
The control law is evader_py.follow. A velocity command is sent once per new car estimate
on /ugv/odom, never faster than follow.max_command_rate_hz, so the controller runs at the
estimator's rate. When the track is not locked or the estimate is stale the quad is told
to stop. When the quad leaves GUIDED or disarms (the trainee or a failsafe has it) the
goal ends without landing and no more commands are sent.

All autopilot traffic goes through mavros under the `mavros` namespace prefix.
"""
import math
import threading

import rclpy
from evadersim_interfaces.action import FollowCar, HoverAt
from evadersim_interfaces.msg import TrackStatus
from geometry_msgs.msg import PoseStamped, TwistStamped
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, CommandTOL, MessageInterval, SetMode
from nav_msgs.msg import Odometry
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time

from evader_py import follow as law

LOCAL_POSITION_NED = 32
ATTITUDE_QUATERNION = 31
FOLLOW_GAINS = ("kp", "kff", "kz", "height_m", "v_max", "vz_max", "k_yaw", "yaw_rate_max")


class Aborted(Exception):
    pass


class Released(Exception):
    """The quad left GUIDED or disarmed during FOLLOW: the pilot or a failsafe has it."""


def yaw_of(q):
    """ENU yaw of a quaternion."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class UavGoalServer(Node):
    def __init__(self):
        super().__init__("uav_goal_server")
        self.declare_parameter("mavros_ns", "/uav/mavros")
        self.declare_parameter("pose_rate_hz", 50.0)       # architecture §2.1: attitude and local position at 50 Hz
        self.declare_parameter("setpoint_rate_hz", 10.0)
        self.declare_parameter("arrive_radius_m", 0.5)
        self.declare_parameter("arm_timeout_s", 300.0)
        self.declare_parameter("phase_timeout_s", 120.0)
        # Follow law values have no defaults: they are open and come from config/<sim|field>.yaml.
        for name in FOLLOW_GAINS + ("stale_s", "max_command_rate_hz"):
            self.declare_parameter(f"follow.{name}", Parameter.Type.DOUBLE)
        self.declare_parameter("follow.trail_m", Parameter.Type.DOUBLE_ARRAY)   # speed, distance pairs
        p = lambda n: self.get_parameter(n).value  # noqa: E731
        ns = p("mavros_ns")
        cb = ReentrantCallbackGroup()
        self.lock = threading.Lock()
        self.state = None
        self.pose = None
        self.rates_set = False
        self.velocity = None
        self.car = None          # (law.CarEstimate, stamp in s)
        self.track = None
        self.follow_gains = None # set only while FOLLOW runs; the car callback commands only then
        self.last_command_s = -math.inf
        self.last_phase = None
        self.last_decision = None
        self.create_subscription(State, f"{ns}/state", self._on_state, 10, callback_group=cb)
        self.create_subscription(PoseStamped, f"{ns}/local_position/pose", self._on_pose,
                                 qos_profile_sensor_data, callback_group=cb)
        self.create_subscription(TwistStamped, f"{ns}/local_position/velocity_local", self._on_velocity,
                                 qos_profile_sensor_data, callback_group=cb)
        self.create_subscription(Odometry, "/ugv/odom", self._on_car, 10, callback_group=cb)
        self.create_subscription(TrackStatus, "/ugv/track_status", self._on_track, 10, callback_group=cb)
        self.setpoint_pub = self.create_publisher(PoseStamped, f"{ns}/setpoint_position/local", 10)
        self.velocity_pub = self.create_publisher(TwistStamped, f"{ns}/setpoint_velocity/cmd_vel", 10)
        self.cli_mode = self.create_client(SetMode, f"{ns}/set_mode", callback_group=cb)
        self.cli_arm = self.create_client(CommandBool, f"{ns}/cmd/arming", callback_group=cb)
        self.cli_takeoff = self.create_client(CommandTOL, f"{ns}/cmd/takeoff", callback_group=cb)
        self.cli_interval = self.create_client(MessageInterval, f"{ns}/set_message_interval", callback_group=cb)
        self.busy = False
        ActionServer(self, HoverAt, "~/hover_at", execute_callback=self._execute,
                     goal_callback=self._on_goal, cancel_callback=lambda _: CancelResponse.ACCEPT,
                     callback_group=cb)
        ActionServer(self, FollowCar, "~/follow_car", execute_callback=self._execute_follow,
                     goal_callback=self._on_follow_goal, cancel_callback=lambda _: CancelResponse.ACCEPT,
                     callback_group=cb)

    # --- inputs ---------------------------------------------------------------------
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
        # The twist is in the car frame; covariance[0] < 0 means the estimator gives no velocity.
        speed = msg.twist.twist.linear.x if msg.twist.covariance[0] >= 0.0 else math.nan
        car = law.CarEstimate(p.x, p.y, yaw_of(q), speed)
        with self.lock:
            self.car = (car, Time.from_msg(msg.header.stamp).nanoseconds * 1e-9)
            gains = self.follow_gains
        if gains is not None:
            self._command(gains)

    def _snapshot(self):
        with self.lock:
            return self.state, self.pose

    def _on_goal(self, _):
        return GoalResponse.REJECT if self.busy else GoalResponse.ACCEPT

    def _on_follow_goal(self, _):
        if self.busy:
            return GoalResponse.REJECT
        try:
            self._gains()
        except (ValueError, TypeError) as exc:
            self.get_logger().error(f"follow_car: rejected, follow parameters: {exc}")
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    # --- helpers --------------------------------------------------------------------
    def _now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _call(self, cli, req, timeout_s=5.0):
        if not cli.wait_for_service(timeout_sec=timeout_s):
            return None
        fut = cli.call_async(req)
        done = threading.Event()
        fut.add_done_callback(lambda _: done.set())
        done.wait(timeout_s)
        return fut.result() if fut.done() else None

    def _sleep(self, s):
        self.get_clock().sleep_for(rclpy.duration.Duration(seconds=s))

    def _wait(self, goal, phase, pred, timeout_s, fb_dist=None, tick=None, fb_type=HoverAt.Feedback):
        """Wait on the ROS clock until pred() holds; publish feedback; raise on cancel or timeout."""
        fb = fb_type(phase=phase)
        self._log_phase(phase)
        t_end = self._now_s() + timeout_s
        while rclpy.ok():
            if goal.is_cancel_requested:
                raise Aborted(f"{phase}: canceled")
            if tick:
                tick()
            if pred():
                return
            if self._now_s() > t_end:
                raise Aborted(f"{phase}: timeout after {timeout_s:.0f} s")
            fb.distance_m = fb_dist() if fb_dist else float("nan")
            goal.publish_feedback(fb)
            self._sleep(1.0 / self.get_parameter("setpoint_rate_hz").value)
        raise Aborted(f"{phase}: shutdown")

    def _log_phase(self, phase):
        """Log a phase once when it starts; feedback carries the rest (the action topic, not the log)."""
        if phase != self.last_phase:
            self.last_phase = phase
            self.get_logger().info(f"phase {phase}")

    def _land(self, goal, fb_type=HoverAt.Feedback):
        self._log_phase("LAND")
        self._call(self.cli_mode, SetMode.Request(custom_mode="LAND"))
        t_end = self._now_s() + self.get_parameter("phase_timeout_s").value
        while rclpy.ok() and self._now_s() < t_end:
            st, _ = self._snapshot()
            if st and not st.armed:
                return True
            goal.publish_feedback(fb_type(phase="LAND", distance_m=float("nan")))
            self._sleep(0.5)
        return False

    def _connect(self, goal, t_phase, fb_type):
        self._wait(goal, "CONNECT", lambda: (self._snapshot()[0] or State()).connected, t_phase, fb_type=fb_type)
        if not self.rates_set:
            hz = self.get_parameter("pose_rate_hz").value
            self.rates_set = all(
                (r := self._call(self.cli_interval, MessageInterval.Request(message_id=m, message_rate=hz)))
                and r.success for m in (LOCAL_POSITION_NED, ATTITUDE_QUATERNION))
        self._wait(goal, "CONNECT", lambda: self._snapshot()[1] is not None, t_phase, fb_type=fb_type)

    def _arm(self, goal, fb_type):
        def try_arm():
            st, _ = self._snapshot()
            if st.mode != "GUIDED":
                self._call(self.cli_mode, SetMode.Request(custom_mode="GUIDED"))
            elif not st.armed:
                self._call(self.cli_arm, CommandBool.Request(value=True))
                self._sleep(2.0)   # arming waits for the EKF; do not flood the autopilot
        self._wait(goal, "ARM", lambda: self._snapshot()[0].armed and self._snapshot()[0].mode == "GUIDED",
                   self.get_parameter("arm_timeout_s").value, tick=try_arm, fb_type=fb_type)

    def _takeoff(self, goal, height_m, t_phase, fb_type, fb_dist=None):
        r = self._call(self.cli_takeoff, CommandTOL.Request(altitude=float(height_m)))
        if not (r and r.success):
            raise Aborted("TAKEOFF: rejected")
        radius = self.get_parameter("arrive_radius_m").value

        def height_reached():
            _, pose = self._snapshot()
            return pose is not None and pose.pose.position.z > height_m - radius
        self._wait(goal, "TAKEOFF", height_reached, t_phase, fb_dist=fb_dist, fb_type=fb_type)

    # --- hover goal -----------------------------------------------------------------
    def _execute(self, goal):
        self.busy = True
        self.last_phase = None
        target = goal.request.target
        hold_s = goal.request.hold_s
        radius = self.get_parameter("arrive_radius_m").value
        t_phase = self.get_parameter("phase_timeout_s").value
        result = HoverAt.Result()
        flying = False

        def dist():
            _, pose = self._snapshot()
            if pose is None:
                return float("inf")
            a, b = pose.pose.position, target.pose.position
            return math.dist((a.x, a.y, a.z), (b.x, b.y, b.z))

        def send_setpoint():
            sp = PoseStamped()
            sp.header.stamp = self.get_clock().now().to_msg()
            sp.header.frame_id = target.header.frame_id or "map"
            sp.pose = target.pose
            self.setpoint_pub.publish(sp)

        try:
            self._connect(goal, t_phase, HoverAt.Feedback)
            q = target.pose.orientation
            if q.x == q.y == q.z == q.w == 0.0:   # no orientation given: hold the launch yaw
                target.pose.orientation = self._snapshot()[1].pose.orientation
            self._arm(goal, HoverAt.Feedback)
            flying = True
            self._takeoff(goal, target.pose.position.z, t_phase, HoverAt.Feedback, fb_dist=dist)
            self._wait(goal, "GOTO", lambda: dist() < radius, t_phase, fb_dist=dist, tick=send_setpoint)
            t_hold = self._now_s() + hold_s
            self._wait(goal, "HOLD", lambda: self._now_s() >= t_hold, hold_s + t_phase, fb_dist=dist,
                       tick=send_setpoint)
            landed = self._land(goal)
            result.success, result.message = landed, "LAND: disarmed" if landed else "LAND: timeout"
            goal.succeed() if landed else goal.abort()
        except Aborted as exc:
            result.success, result.message = False, str(exc)
            if flying:
                landed = self._land(goal)
                result.message += "; landed" if landed else "; land timeout"
            goal.canceled() if goal.is_cancel_requested else goal.abort()
        finally:
            self.busy = False
        self.get_logger().info(f"hover_at: {result.message}")
        return result

    # --- follow goal ----------------------------------------------------------------
    def _gains(self):
        p = lambda n: self.get_parameter(f"follow.{n}").value  # noqa: E731
        trail = list(p("trail_m") or [])
        if len(trail) % 2:
            raise ValueError("follow.trail_m must hold (speed, distance) pairs")
        gains = law.FollowGains(**{n: float(p(n)) for n in FOLLOW_GAINS},
                                trail=tuple(zip(trail[0::2], trail[1::2])))
        for n in ("stale_s", "max_command_rate_hz"):
            if not (p(n) is not None and math.isfinite(p(n)) and p(n) > 0.0):
                raise ValueError(f"follow.{n} must be finite and positive")
        return gains

    def _decision(self):
        with self.lock:
            st, car, track = self.state, self.car, self.track
        age = self._now_s() - car[1] if car else math.inf
        locked = track is not None and track.state == TrackStatus.LOCKED
        return law.decide(bool(st and st.mode == "GUIDED"), bool(st and st.armed), locked, age,
                          self.get_parameter("follow.stale_s").value)

    def _publish(self, cmd):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        msg.twist.linear.x, msg.twist.linear.y, msg.twist.linear.z = cmd.vx, cmd.vy, cmd.vz
        msg.twist.angular.z = cmd.yaw_rate
        self.velocity_pub.publish(msg)

    def _command(self, gains):
        """One command per new car estimate, at most follow.max_command_rate_hz."""
        if self._decision() != law.FOLLOW:
            return   # the FOLLOW tick sends the stop or ends the goal
        now = self._now_s()
        with self.lock:
            pose, vel, car = self.pose, self.velocity, self.car
            if now - self.last_command_s < 1.0 / self.get_parameter("follow.max_command_rate_hz").value:
                return
            if pose is None or vel is None or car is None or self.follow_gains is not gains:
                return
            self.last_command_s = now
        p = pose.pose.position
        quad = law.QuadState(p.x, p.y, p.z, yaw_of(pose.pose.orientation),
                             vel.twist.linear.x, vel.twist.linear.y)
        self._publish(law.follow_command(car[0], quad, gains))

    def _execute_follow(self, goal):
        self.busy = True
        self.last_phase = self.last_decision = None
        t_phase = self.get_parameter("phase_timeout_s").value
        result = FollowCar.Result()
        fb = FollowCar.Feedback
        flying = False

        def dist():
            with self.lock:
                pose, car, gains = self.pose, self.car, self.follow_gains
            if pose is None or car is None or gains is None:
                return float("nan")
            sx, sy = law.viewing_setpoint(car[0], gains)
            return math.hypot(sx - pose.pose.position.x, sy - pose.pose.position.y)

        try:
            gains = self._gains()
            self._connect(goal, t_phase, fb)
            self._arm(goal, fb)
            flying = True
            self._takeoff(goal, gains.height_m, t_phase, fb)

            def tick():
                d = self._decision()
                if d != self.last_decision:
                    self.last_decision = d
                    self.get_logger().info(f"follow: {d}")
                if d == law.RELEASE:
                    raise Released("FOLLOW: quad left GUIDED or disarmed; left to the pilot")
                if d == law.HOLD:
                    self._publish(law.STOP)
            with self.lock:
                self.follow_gains = gains
            t_end = self._now_s() + goal.request.duration_s
            self._wait(goal, "FOLLOW", lambda: self._now_s() >= t_end, goal.request.duration_s + t_phase,
                       fb_dist=dist, tick=tick, fb_type=fb)
            with self.lock:
                self.follow_gains = None
            landed = self._land(goal, fb)
            result.success, result.message = landed, "LAND: disarmed" if landed else "LAND: timeout"
            goal.succeed() if landed else goal.abort()
        except Released as exc:
            result.success, result.message = False, str(exc)
            goal.abort()
        except (Aborted, ValueError) as exc:
            with self.lock:
                self.follow_gains = None
            result.success, result.message = False, str(exc)
            if flying:
                landed = self._land(goal, fb)
                result.message += "; landed" if landed else "; land timeout"
            goal.canceled() if goal.is_cancel_requested else goal.abort()
        finally:
            with self.lock:
                self.follow_gains = None
            self.busy = False
        self.get_logger().info(f"follow_car: {result.message}")
        return result


def main():
    rclpy.init()
    node = UavGoalServer()
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    try:
        ex.spin()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
