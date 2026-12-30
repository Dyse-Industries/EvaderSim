#!/usr/bin/env python
"""Vehicle-, measurement-, and terrain-independent ROS 2 estimator node.

Wraps ``EvaderTracker(EvaderEstimator(VelocityBody(...)))``. Subscribes to a
stamp-preserving body-frame ``TwistStamped`` velocity command stream and beacon
pose observations paired with TF.
"""

from __future__ import annotations

import math
from collections import deque
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from builtin_interfaces.msg import Time as StampMsg

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener

from evader_interfaces.msg import BeaconObservation, TrackStatus
from evader_py.estimation.evader_estimator import (
    IPITCH,
    IROLL,
    IVX,
    IVY,
    IWZ,
    IX,
    IY,
    IYAW,
    IZ,
    EvaderEstimator,
    Pose6Measurement,
    VelocityBody,
    VelocityBodyParams,
)
from evader_py.estimation.evader_tracker import EvaderTracker, TrackerConfig


def _stamp_ns(stamp: StampMsg) -> int:
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


class EvaderEstimatorNode(Node):
    """ROS node wrapping ``EvaderTracker`` with stamp-ordered command buffering.

    Subscriptions:
        * ``cmd_vel_topic`` (``geometry_msgs/TwistStamped``, depth 50): non-monotonic stamps
          are dropped with a warning.
        * ``obs_topic`` (``evader_interfaces/BeaconObservation``, depth 20): ignored when
          ``pose_valid`` is false or TF lookup fails.

    Publications:
        * ``odom_topic`` (``nav_msgs/Odometry``, depth 10): pose covariance off-diagonals
          are filled with ``-1.0``.
        * ``status_topic`` (``evader_interfaces/TrackStatus``, depth 10):
          ``height_above_beacon_m`` is ``NaN`` and ``height_variance_m2`` is ``-1.0``.

    Parameters:
        * ``process_dt_s`` (double, required): prediction timer period (s); raises
          ``ParameterUninitializedException`` if omitted.
        * ``nis_gate`` (double, default ``16.81``): ``<= 0.0`` disables NIS gating.
        * ``cmd_timeout_s`` (double, default ``0.5``): stale commands fall back to zero.

    Blocking / timing:
        TF lookups are non-blocking (no timeout). Observation callbacks run rewind and
        tail re-prediction synchronously on the callback thread.
    """

    def __init__(self, *, tf_buffer: Buffer | None = None, **node_kwargs: object) -> None:
        """Initialize parameters, tracker, subscriptions, publishers, and timers."""
        super().__init__("evader_estimator", **node_kwargs)
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("evader_frame", "ugv/base_link")
        self.declare_parameter("cmd_vel_topic", "/ugv/cmd_vel")
        self.declare_parameter("obs_topic", "/uav/beacon/observation")
        self.declare_parameter("odom_topic", "/ugv/odom")
        self.declare_parameter("status_topic", "/ugv/track_status")
        self.declare_parameter("process_dt_s", Parameter.Type.DOUBLE)
        self.declare_parameter("status_rate_hz", 10.0)
        self.declare_parameter("cmd_timeout_s", 0.5)
        self.declare_parameter("history_s", 1.0)
        self.declare_parameter("locked_hold_s", 1.5)
        self.declare_parameter("lost_after_s", 0.5)
        self.declare_parameter("correction_fade_s", 0.0)
        self.declare_parameter("nis_gate", 16.81)
        self.declare_parameter(
            "q_std_per_sqrt_s", [0.05, 0.05, 0.03, 0.03, 0.03, 0.08, 0.35, 0.35, 0.15]
        )
        self.declare_parameter("r_pose_std", [0.12, 0.12, 0.20, 0.08, 0.08, 0.09])
        self.declare_parameter("p0_std", [0.25, 0.25, 0.25, 0.10, 0.10, 0.20, 0.50, 0.50, 0.20])
        self.declare_parameter("yaw_rate_time_constant_s", 0.0506)

        p = lambda n: self.get_parameter(n).value  # noqa: E731
        self._map_frame = str(p("map_frame"))
        self._evader_frame = str(p("evader_frame"))
        self._process_dt_s = float(p("process_dt_s"))
        self._cmd_timeout_ns = int(float(p("cmd_timeout_s")) * 1e9)
        self._nis_gate = float(p("nis_gate")) if float(p("nis_gate")) > 0.0 else None
        self._R_pose = np.diag(np.asarray(p("r_pose_std"), dtype=float) ** 2)

        model = VelocityBody(
            VelocityBodyParams(yaw_rate_time_constant_s=float(p("yaw_rate_time_constant_s")))
        )
        Q_rate = np.diag(np.asarray(p("q_std_per_sqrt_s"), dtype=float) ** 2)
        P0 = np.diag(np.asarray(p("p0_std"), dtype=float) ** 2)
        estimator = EvaderEstimator(model, Q_rate, P0)
        cfg = TrackerConfig(
            history_s=float(p("history_s")),
            locked_hold_s=float(p("locked_hold_s")),
            lost_after_s=float(p("lost_after_s")),
            correction_fade_s=float(p("correction_fade_s")),
        )
        self.tracker = EvaderTracker(estimator, cfg)

        # Stamp-ordered command buffer: (t_ns, [vx, vy, wz])
        self._cmd_buf: deque[tuple[int, np.ndarray]] = deque()
        self._history_ns = int(float(p("history_s")) * 1e9)
        self._last_cmd_ns: int | None = None

        self._tf_buffer = tf_buffer if tf_buffer is not None else Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self) if tf_buffer is None else None

        self._odom_pub = self.create_publisher(Odometry, str(p("odom_topic")), 10)
        self._tf_broadcaster = TransformBroadcaster(self)
        self._status_pub = self.create_publisher(TrackStatus, str(p("status_topic")), 10)

        self.create_subscription(TwistStamped, str(p("cmd_vel_topic")), self._on_cmd_vel, 50)
        self.create_subscription(BeaconObservation, str(p("obs_topic")), self._on_obs, 20)
        self.create_timer(self._process_dt_s, self._on_predict_timer)
        self.create_timer(1.0 / float(p("status_rate_hz")), self._on_status_timer)

    def _on_cmd_vel(self, msg: TwistStamped) -> None:
        t_ns = _stamp_ns(msg.header.stamp)
        if self._last_cmd_ns is not None and t_ns < self._last_cmd_ns:
            self.get_logger().warning(
                f"dropping non-monotonic cmd_vel stamp ({t_ns} < {self._last_cmd_ns})"
            )
            return
        self._last_cmd_ns = t_ns
        u = np.array([msg.twist.linear.x, msg.twist.linear.y, msg.twist.angular.z], dtype=float)
        self._cmd_buf.append((t_ns, u))
        cutoff = t_ns - self._history_ns
        while len(self._cmd_buf) > 1 and self._cmd_buf[0][0] < cutoff:
            self._cmd_buf.popleft()

    def _command_at(self, now_ns: int) -> np.ndarray:
        if not self._cmd_buf:
            return np.zeros(3, dtype=float)
        last_t, last_u = self._cmd_buf[-1]
        if (now_ns - last_t) > self._cmd_timeout_ns:
            return np.zeros(3, dtype=float)
        u = last_u
        for t_ns, cmd in reversed(self._cmd_buf):
            if t_ns <= now_ns:
                u = cmd
                break
        return u

    def _on_obs(self, msg: BeaconObservation) -> None:
        if not msg.pose_valid:
            return
        t_ns = _stamp_ns(msg.header.stamp)
        try:
            tf = self._tf_buffer.lookup_transform(
                self._map_frame,
                msg.header.frame_id,
                Time(nanoseconds=t_ns),
            )
        except TransformException:
            return

        t_cam = np.array(
            [
                tf.transform.translation.x,
                tf.transform.translation.y,
                tf.transform.translation.z,
            ],
            dtype=float,
        )
        r_cam = Rotation.from_quat(
            [
                tf.transform.rotation.x,
                tf.transform.rotation.y,
                tf.transform.rotation.z,
                tf.transform.rotation.w,
            ]
        )
        p_obs = np.array(
            [msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.position.z],
            dtype=float,
        )
        r_obs = Rotation.from_quat(
            [
                msg.pose.pose.orientation.x,
                msg.pose.pose.orientation.y,
                msg.pose.pose.orientation.z,
                msg.pose.pose.orientation.w,
            ]
        )
        p_map = t_cam + r_cam.apply(p_obs)
        rpy = (r_cam * r_obs).as_euler("xyz")
        pose6 = np.array([p_map[0], p_map[1], p_map[2], rpy[0], rpy[1], rpy[2]], dtype=float)
        reset_pose6 = pose6.copy()
        reset_pose6[3] = 0.0
        reset_pose6[4] = 0.0

        meas = Pose6Measurement(pose6, self._R_pose, nis_gate=self._nis_gate)
        self.tracker.update(t_ns, meas, reset_pose6=reset_pose6)

    def _on_predict_timer(self) -> None:
        now = self.get_clock().now()
        now_ns = int(now.nanoseconds)
        u = self._command_at(now_ns)
        self.tracker.predict(now_ns, u)
        out = self.tracker.output(now_ns)
        if out is None:
            return
        x, P = out
        self._publish_odom(now.to_msg(), x, P)

    def _publish_odom(self, stamp_msg: StampMsg, x: np.ndarray, P: np.ndarray) -> None:
        msg = Odometry()
        msg.header.stamp = stamp_msg
        msg.header.frame_id = self._map_frame
        msg.child_frame_id = self._evader_frame
        msg.pose.pose.position.x = float(x[IX])
        msg.pose.pose.position.y = float(x[IY])
        msg.pose.pose.position.z = float(x[IZ])
        q = Rotation.from_euler("xyz", [x[IROLL], x[IPITCH], x[IYAW]]).as_quat()
        msg.pose.pose.orientation.x = float(q[0])
        msg.pose.pose.orientation.y = float(q[1])
        msg.pose.pose.orientation.z = float(q[2])
        msg.pose.pose.orientation.w = float(q[3])
        msg.twist.twist.linear.x = float(x[IVX])
        msg.twist.twist.linear.y = float(x[IVY])
        msg.twist.twist.angular.z = float(x[IWZ])
        cov = np.full((6, 6), -1.0, dtype=float)
        for i in (0, 1, 2, 3, 4, 5):
            cov[i, i] = float(P[i, i])
        msg.pose.covariance = cov.flatten().tolist()
        if not np.isfinite(
            (x[IX], x[IY], x[IZ], q[0], q[1], q[2], q[3], x[IVX], x[IVY], x[IWZ])
        ).all():
            return
        self._odom_pub.publish(msg)
        tf_msg = TransformStamped()
        tf_msg.header.stamp = stamp_msg
        tf_msg.header.frame_id = self._map_frame
        tf_msg.child_frame_id = self._evader_frame
        tf_msg.transform.translation.x = msg.pose.pose.position.x
        tf_msg.transform.translation.y = msg.pose.pose.position.y
        tf_msg.transform.translation.z = msg.pose.pose.position.z
        tf_msg.transform.rotation = msg.pose.pose.orientation
        self._tf_broadcaster.sendTransform(tf_msg)

    def _on_status_timer(self) -> None:
        now = self.get_clock().now()
        status = TrackStatus()
        status.header.stamp = now.to_msg()
        status.state = int(self.tracker.status(int(now.nanoseconds)))
        status.height_above_beacon_m = math.nan
        status.height_variance_m2 = -1.0
        self._status_pub.publish(status)


def main(args: list[str] | None = None) -> None:
    """Entry point for the ``evader_estimator`` node."""
    rclpy.init(args=args)
    node = EvaderEstimatorNode()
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
