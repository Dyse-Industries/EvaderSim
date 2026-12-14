"""ROS message builders and publishers for the companion nodes.

Installed by the ``evader_interfaces`` package. Nodes import ``evader_msg_io``.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass

import numpy as np
from builtin_interfaces.msg import Duration, Time
from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import (
    Point,
    Pose,
    PoseStamped,
    Quaternion,
    TransformStamped,
    Twist,
    TwistStamped,
)
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time as RclTime
from tf2_ros import TransformBroadcaster

from evader_interfaces.msg import BeaconObservation, FlightPhase, TrackStatus
from evader_py.guidance.viewing_follow import RoverEstimate

PHASE = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)
"""Latching profile for ``/uav/flight_phase``."""


def yaw_of(q: Quaternion) -> float:
    """ENU yaw of a quaternion."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def quat_from_yaw(yaw: float) -> Quaternion:
    """Yaw-only ENU quaternion (z-up)."""
    return Quaternion(x=0.0, y=0.0, z=math.sin(yaw / 2.0), w=math.cos(yaw / 2.0))


def stamp_to_s(stamp: TimeMsg) -> float:
    """Stamp as seconds since the clock epoch."""
    return RclTime.from_msg(stamp).nanoseconds * 1e-9


def rover_estimate_from_odom(msg: Odometry) -> tuple[RoverEstimate, float]:
    """Map-frame rover estimate and stamp in seconds.

    Speed is NaN when ``twist.covariance[0] < 0`` (estimator marks velocity unknown).
    """
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    speed = msg.twist.twist.linear.x if msg.twist.covariance[0] >= 0.0 else math.nan
    return RoverEstimate(p.x, p.y, yaw_of(q), speed), stamp_to_s(msg.header.stamp)


@dataclass(frozen=True)
class YawOdom:
    """Yaw-only map pose and body-forward speed for ``Ros2OdomPub``."""

    x: float
    y: float
    z: float
    yaw: float
    pose_cov_xy_yaw: np.ndarray | None = None  # 3×3 on (x, y, yaw)
    vx: float = 0.0
    vx_var: float | None = None


def build_odometry(
    stamp: TimeMsg,
    sample: YawOdom,
    *,
    frame_id: str,
    child_frame_id: str,
) -> Odometry:
    """Build a yaw-only odometry message with the estimator covariance convention."""
    od = Odometry()
    od.header.stamp = stamp
    od.header.frame_id = frame_id
    od.child_frame_id = child_frame_id
    od.pose.pose.position.x = sample.x
    od.pose.pose.position.y = sample.y
    od.pose.pose.position.z = sample.z
    od.pose.pose.orientation = quat_from_yaw(sample.yaw)
    pc = np.zeros((6, 6))
    pc[2, 2] = pc[3, 3] = pc[4, 4] = -1.0
    if sample.pose_cov_xy_yaw is not None:
        pc[np.ix_([0, 1, 5], [0, 1, 5])] = sample.pose_cov_xy_yaw
    od.pose.covariance = pc.reshape(-1).tolist()
    od.twist.twist.linear.x = sample.vx
    tc = np.zeros((6, 6))
    for k in range(6):
        tc[k, k] = -1.0
    if sample.vx_var is not None:
        tc[0, 0] = sample.vx_var
    od.twist.covariance = tc.reshape(-1).tolist()
    return od


def build_odom_tf(od: Odometry) -> TransformStamped:
    """TF matching an odometry pose (same stamp, frames, translation, orientation)."""
    tf = TransformStamped()
    tf.header = od.header
    tf.child_frame_id = od.child_frame_id
    p = od.pose.pose.position
    tf.transform.translation.x = p.x
    tf.transform.translation.y = p.y
    tf.transform.translation.z = p.z
    tf.transform.rotation = od.pose.pose.orientation
    return tf


class Ros2OdomPub:
    """Publishes odometry and optionally the matching parent→child TF."""

    def __init__(
        self,
        node: Node,
        topic: str,
        *,
        frame_id: str,
        child_frame_id: str,
        qos: int | QoSProfile = 10,
        broadcast_tf: bool = False,
    ) -> None:
        """Create the odometry publisher and optional TF broadcaster."""
        self._frame_id = frame_id
        self._child_frame_id = child_frame_id
        self._pub = node.create_publisher(Odometry, topic, qos)
        self._tf = TransformBroadcaster(node) if broadcast_tf else None

    def publish(
        self,
        stamp: TimeMsg,
        sample: YawOdom,
        *,
        frame_id: str | None = None,
        child_frame_id: str | None = None,
    ) -> None:
        """Publish one odometry sample and, when configured, its TF."""
        od = build_odometry(
            stamp,
            sample,
            frame_id=frame_id if frame_id is not None else self._frame_id,
            child_frame_id=child_frame_id if child_frame_id is not None else self._child_frame_id,
        )
        self._pub.publish(od)
        if self._tf is not None:
            self._tf.sendTransform(build_odom_tf(od))


class Ros2PosePub:
    """Publishes a stamped pose."""

    def __init__(self, node: Node, topic: str, *, qos: int | QoSProfile = 10) -> None:
        """Create the pose publisher."""
        self._pub = node.create_publisher(PoseStamped, topic, qos)

    def publish(self, stamp: TimeMsg, pose: Pose, *, frame_id: str = "map") -> None:
        """Publish one stamped pose."""
        msg = PoseStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = frame_id
        msg.pose = pose
        self._pub.publish(msg)


class Ros2TwistPub:
    """Publishes a stamped twist (ENU velocity and yaw rate)."""

    def __init__(self, node: Node, topic: str, *, qos: int | QoSProfile = 10) -> None:
        """Create the twist publisher."""
        self._pub = node.create_publisher(TwistStamped, topic, qos)

    def publish(
        self,
        stamp: TimeMsg,
        *,
        vx: float = 0.0,
        vy: float = 0.0,
        vz: float = 0.0,
        yaw_rate: float = 0.0,
        frame_id: str = "map",
    ) -> None:
        """Publish one stamped velocity command."""
        msg = TwistStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = frame_id
        msg.twist.linear.x = vx
        msg.twist.linear.y = vy
        msg.twist.linear.z = vz
        msg.twist.angular.z = yaw_rate
        self._pub.publish(msg)


class Ros2TrackStatusPub:
    """Publishes rover track status."""

    def __init__(
        self,
        node: Node,
        topic: str,
        *,
        frame_id: str,
        qos: int | QoSProfile = 10,
    ) -> None:
        """Create the track-status publisher."""
        self._frame_id = frame_id
        self._pub = node.create_publisher(TrackStatus, topic, qos)

    def publish(
        self,
        stamp: Time,
        *,
        state: int,
        time_since_fix: Duration | None = None,
        height_above_beacon_m: float = float("nan"),
        height_variance_m2: float = -1.0,
        frame_id: str | None = None,
    ) -> None:
        """Publish one track-status sample."""
        msg = TrackStatus()
        msg.header.stamp = stamp
        msg.header.frame_id = frame_id if frame_id is not None else self._frame_id
        msg.state = state
        if time_since_fix is not None:
            msg.time_since_fix = time_since_fix
        msg.height_above_beacon_m = height_above_beacon_m
        msg.height_variance_m2 = height_variance_m2
        self._pub.publish(msg)


class Ros2FlightPhasePub:
    """Publishes the latching flight phase the setpoint controller reads."""

    def __init__(
        self,
        node: Node,
        topic: str,
        *,
        qos: QoSProfile | None = None,
    ) -> None:
        """Create the flight-phase publisher (transient-local by default)."""
        self._pub = node.create_publisher(FlightPhase, topic, PHASE if qos is None else qos)

    def publish(
        self,
        mode: str,
        target: PoseStamped | None = None,
        *,
        phase: str = "",
        velocity: Twist | None = None,
    ) -> None:
        """Publish the setpoint mode, custom goal phase, and optional target/velocity."""
        msg = FlightPhase()
        msg.mode = mode
        msg.phase = phase or mode
        if target is not None:
            msg.target = target
        if velocity is not None:
            msg.velocity = velocity
        self._pub.publish(msg)


class Ros2BeaconObservationPub:
    """Publishes one beacon observation per camera frame."""

    def __init__(self, node: Node, topic: str, *, qos: int | QoSProfile = 10) -> None:
        """Create the beacon-observation publisher."""
        self._pub = node.create_publisher(BeaconObservation, topic, qos)

    def publish(
        self,
        stamp: TimeMsg,
        *,
        frame_id: str,
        centroids_px: Sequence[tuple[float, float]],
        led_ids: Sequence[int] | None = None,
        position_xyz: tuple[float, float, float] | None = None,
        orientation_xyzw: tuple[float, float, float, float] | None = None,
        reprojection_rms_px: float = 0.0,
        pose_covariance_0: float = -1.0,
    ) -> None:
        """Publish one frame's blobs and optional optical-frame pose."""
        obs = BeaconObservation()
        obs.header.stamp = stamp
        obs.header.frame_id = frame_id
        obs.n_blobs = len(centroids_px)
        obs.centroids_px = [Point(x=float(u), y=float(v)) for u, v in centroids_px]
        obs.led_ids = list(led_ids) if led_ids is not None else [-1] * len(centroids_px)
        if position_xyz is not None and orientation_xyzw is not None:
            x, y, z = position_xyz
            qx, qy, qz, qw = orientation_xyzw
            obs.pose_valid = True
            obs.pose.pose.position = Point(x=float(x), y=float(y), z=float(z))
            obs.pose.pose.orientation.x = float(qx)
            obs.pose.pose.orientation.y = float(qy)
            obs.pose.pose.orientation.z = float(qz)
            obs.pose.pose.orientation.w = float(qw)
            obs.pose.covariance[0] = pose_covariance_0
            obs.reprojection_rms_px = float(reprojection_rms_px)
        self._pub.publish(obs)


__all__ = [
    "PHASE",
    "Ros2BeaconObservationPub",
    "Ros2FlightPhasePub",
    "Ros2OdomPub",
    "Ros2PosePub",
    "Ros2TrackStatusPub",
    "Ros2TwistPub",
    "YawOdom",
    "build_odom_tf",
    "build_odometry",
    "quat_from_yaw",
    "rover_estimate_from_odom",
    "stamp_to_s",
    "yaw_of",
]
