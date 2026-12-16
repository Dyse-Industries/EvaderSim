"""Unit tests for odometry message packing (no DDS graph)."""

from __future__ import annotations

import math

import numpy as np
import pytest

pytest.importorskip("rclpy")
pytest.importorskip("builtin_interfaces")

from builtin_interfaces.msg import Time as TimeMsg

from evader_ros.msg_io import YawOdom, build_odom_tf, build_odometry, quat_from_yaw, yaw_of


def test_yaw_quat_round_trip() -> None:
    """Yaw survives a quaternion round trip within a small tolerance."""
    for yaw in (-2.5, -0.1, 0.0, 0.7, math.pi):
        assert abs(yaw_of(quat_from_yaw(yaw)) - yaw) < 1e-9


def test_build_odometry_covariance() -> None:
    """Estimated axes carry the 3×3 block; unestimated axes are -1 on the diagonal."""
    cov = np.array([[0.01, 0.0, 0.0], [0.0, 0.02, 0.0], [0.0, 0.0, 0.03]])
    stamp = TimeMsg(sec=1, nanosec=0)
    od = build_odometry(
        stamp,
        YawOdom(
            x=1.0,
            y=2.0,
            z=0.5,
            yaw=0.25,
            pose_cov_xy_yaw=cov,
            vx=1.5,
            vx_var=0.04,
        ),
        frame_id="map",
        child_frame_id="ugv/base_link",
    )
    pc = np.array(od.pose.covariance).reshape(6, 6)
    assert pc[0, 0] == 0.01
    assert pc[1, 1] == 0.02
    assert pc[5, 5] == 0.03
    assert pc[2, 2] == pc[3, 3] == pc[4, 4] == -1.0
    tc = np.array(od.twist.covariance).reshape(6, 6)
    assert tc[0, 0] == 0.04
    assert all(tc[k, k] == -1.0 for k in range(1, 6))
    assert od.twist.twist.linear.x == 1.5
    q = od.pose.pose.orientation
    assert abs(yaw_of(q) - 0.25) < 1e-9


def test_build_odom_tf_matches_pose() -> None:
    """TF copies the odometry stamp, frames, and pose."""
    od = build_odometry(
        TimeMsg(sec=2, nanosec=5),
        YawOdom(x=3.0, y=4.0, z=0.1, yaw=1.0),
        frame_id="map",
        child_frame_id="rover",
    )
    tf = build_odom_tf(od)
    assert tf.header.frame_id == "map"
    assert tf.child_frame_id == "rover"
    assert tf.transform.translation.x == 3.0
    assert tf.transform.translation.y == 4.0
    assert tf.transform.translation.z == 0.1
    assert tf.transform.rotation == od.pose.pose.orientation
