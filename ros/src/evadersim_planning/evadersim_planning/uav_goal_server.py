"""UAV goal server: one HoverAt goal at a time.

CONNECT -> ARM (GUIDED, arm) -> TAKEOFF (to target height) -> GOTO (position setpoint)
-> HOLD (hold_s on the ROS clock) -> LAND (until disarmed). A cancel or abort lands.
All autopilot traffic goes through mavros under the `mavros` namespace prefix.
"""
import math
import threading

import rclpy
from evadersim_interfaces.action import HoverAt
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, CommandTOL, MessageInterval, SetMode
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

LOCAL_POSITION_NED = 32
ATTITUDE_QUATERNION = 31


class Aborted(Exception):
    pass


class UavGoalServer(Node):
    def __init__(self):
        super().__init__("uav_goal_server")
        self.declare_parameter("mavros_ns", "/uav/mavros")
        self.declare_parameter("pose_rate_hz", 50.0)       # architecture §2.1: attitude and local position at 50 Hz
        self.declare_parameter("setpoint_rate_hz", 10.0)
        self.declare_parameter("arrive_radius_m", 0.5)
        self.declare_parameter("arm_timeout_s", 300.0)
        self.declare_parameter("phase_timeout_s", 120.0)
        p = lambda n: self.get_parameter(n).value  # noqa: E731
        ns = p("mavros_ns")
        cb = ReentrantCallbackGroup()
        self.lock = threading.Lock()
        self.state = None
        self.pose = None
        self.rates_set = False
        self.create_subscription(State, f"{ns}/state", self._on_state, 10, callback_group=cb)
        self.create_subscription(PoseStamped, f"{ns}/local_position/pose", self._on_pose,
                                 qos_profile_sensor_data, callback_group=cb)
        self.setpoint_pub = self.create_publisher(PoseStamped, f"{ns}/setpoint_position/local", 10)
        self.cli_mode = self.create_client(SetMode, f"{ns}/set_mode", callback_group=cb)
        self.cli_arm = self.create_client(CommandBool, f"{ns}/cmd/arming", callback_group=cb)
        self.cli_takeoff = self.create_client(CommandTOL, f"{ns}/cmd/takeoff", callback_group=cb)
        self.cli_interval = self.create_client(MessageInterval, f"{ns}/set_message_interval", callback_group=cb)
        self.busy = False
        ActionServer(self, HoverAt, "~/hover_at", execute_callback=self._execute,
                     goal_callback=self._on_goal, cancel_callback=lambda _: CancelResponse.ACCEPT,
                     callback_group=cb)

    # --- inputs ---------------------------------------------------------------------
    def _on_state(self, msg):
        with self.lock:
            self.state = msg

    def _on_pose(self, msg):
        with self.lock:
            self.pose = msg

    def _snapshot(self):
        with self.lock:
            return self.state, self.pose

    def _on_goal(self, _):
        return GoalResponse.REJECT if self.busy else GoalResponse.ACCEPT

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

    def _wait(self, goal, phase, pred, timeout_s, fb_dist=None, tick=None):
        """Wait on the ROS clock until pred() holds; publish feedback; raise on cancel or timeout."""
        fb = HoverAt.Feedback(phase=phase)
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

    def _land(self, goal):
        self._call(self.cli_mode, SetMode.Request(custom_mode="LAND"))
        t_end = self._now_s() + self.get_parameter("phase_timeout_s").value
        while rclpy.ok() and self._now_s() < t_end:
            st, _ = self._snapshot()
            if st and not st.armed:
                return True
            goal.publish_feedback(HoverAt.Feedback(phase="LAND", distance_m=float("nan")))
            self._sleep(0.5)
        return False

    # --- goal -----------------------------------------------------------------------
    def _execute(self, goal):
        self.busy = True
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

        def height_reached():
            _, pose = self._snapshot()
            return pose is not None and pose.pose.position.z > target.pose.position.z - radius

        def send_setpoint():
            sp = PoseStamped()
            sp.header.stamp = self.get_clock().now().to_msg()
            sp.header.frame_id = target.header.frame_id or "map"
            sp.pose = target.pose
            self.setpoint_pub.publish(sp)

        try:
            self._wait(goal, "CONNECT", lambda: (self._snapshot()[0] or State()).connected, t_phase)
            if not self.rates_set:
                hz = self.get_parameter("pose_rate_hz").value
                self.rates_set = all(
                    (r := self._call(self.cli_interval, MessageInterval.Request(message_id=m, message_rate=hz)))
                    and r.success for m in (LOCAL_POSITION_NED, ATTITUDE_QUATERNION))
            self._wait(goal, "CONNECT", lambda: self._snapshot()[1] is not None, t_phase)
            q = target.pose.orientation
            if q.x == q.y == q.z == q.w == 0.0:   # no orientation given: hold the launch yaw
                target.pose.orientation = self._snapshot()[1].pose.orientation

            def try_arm():
                st, _ = self._snapshot()
                if st.mode != "GUIDED":
                    self._call(self.cli_mode, SetMode.Request(custom_mode="GUIDED"))
                elif not st.armed:
                    self._call(self.cli_arm, CommandBool.Request(value=True))
                    self._sleep(2.0)   # arming waits for the EKF; do not flood the autopilot
            self._wait(goal, "ARM", lambda: self._snapshot()[0].armed and self._snapshot()[0].mode == "GUIDED",
                       self.get_parameter("arm_timeout_s").value, tick=try_arm)
            flying = True

            r = self._call(self.cli_takeoff, CommandTOL.Request(altitude=float(target.pose.position.z)))
            if not (r and r.success):
                raise Aborted("TAKEOFF: rejected")
            self._wait(goal, "TAKEOFF", height_reached, t_phase, fb_dist=dist)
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
