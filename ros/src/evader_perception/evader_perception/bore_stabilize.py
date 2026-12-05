#!/usr/bin/env python
"""Bore attitude stabilize: derotate downward IR/RGB before detector and FPV.

Subscribes to raw bore images and quad odometry, publishes attitude-stabilized
images plus matching virtual optical TFs so PnP/EKF stay pose-consistent.
Raw topics are left unchanged. Companion remaps are out of scope for isolation
tests — run this node alone against bag-played topics.
"""

from __future__ import annotations

import math
from typing import Any

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import TransformBroadcaster

from evader_py.estimation.attitude_warp import (
    K_from_size,
    attitude_warp,
    correction_from_base,
    quat_to_R,
    stabilized_mount_R,
)
from evader_py.estimation.beacon import quat_xyzw


def _decode_mono(msg: Image) -> np.ndarray | None:
    if msg.encoding not in ("mono8", "8UC1"):
        return None
    return (
        np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)[:, : msg.width].copy()
    )


def _decode_rgb(msg: Image) -> np.ndarray | None:
    buf = np.frombuffer(bytes(msg.data), dtype=np.uint8)
    if msg.encoding in ("rgb8", "8UC3"):
        return buf.reshape(msg.height, msg.width, 3).copy()
    if msg.encoding == "bgr8":
        import cv2

        return cv2.cvtColor(buf.reshape(msg.height, msg.width, 3), cv2.COLOR_BGR2RGB)
    return None


def _encode_mono(img: np.ndarray, stamp: Any, frame_id: str) -> Image:
    """Build a mono8 Image message from a uint8 array."""
    out = Image()
    out.header.stamp = stamp
    out.header.frame_id = frame_id
    out.height, out.width = img.shape[:2]
    out.encoding = "mono8"
    out.is_bigendian = 0
    out.step = out.width
    out.data = img.tobytes()
    return out


def _encode_rgb(img: np.ndarray, stamp: Any, frame_id: str) -> Image:
    """Build an rgb8 Image message from an HxWx3 array."""
    out = Image()
    out.header.stamp = stamp
    out.header.frame_id = frame_id
    out.height, out.width = img.shape[:2]
    out.encoding = "rgb8"
    out.is_bigendian = 0
    out.step = out.width * 3
    out.data = np.ascontiguousarray(img).tobytes()
    return out


class BoreStabilize(Node):
    """Attitude-derotate bore IR and RGB; broadcast stabilized optical TFs."""

    def __init__(self) -> None:
        """Declare parameters and wire image, camera-info, and odometry I/O."""
        super().__init__("bore_stabilize")
        p = self.declare_parameter
        p("attitude_stabilize", True)
        p("attitude_ref", "nadir")
        p("attitude_clamp_deg", 25.0)
        p("smooth_alpha", 0.1)
        p("enable_ir", True)
        p("enable_rgb", True)
        p("base_frame", "uav/base_link")
        p("ir_optical_frame", "uav/bore_ir_optical")
        p("ir_stabilized_frame", "uav/bore_ir_stabilized_optical")
        p("rgb_optical_frame", "uav/bore_rgb_optical")
        p("rgb_stabilized_frame", "uav/bore_rgb_stabilized_optical")
        p("ir_image_topic", "/uav/bore_ir/image_raw")
        p("ir_info_topic", "/uav/bore_ir/camera_info")
        p("ir_out_image_topic", "/uav/bore_ir/image_stabilized")
        p("ir_out_info_topic", "/uav/bore_ir/camera_info_stabilized")
        p("rgb_image_topic", "/uav/bore_rgb/image_raw")
        p("rgb_out_image_topic", "/uav/bore_rgb/image_stabilized")
        p("rgb_hfov_deg", 60.0)
        p("odom_topic", "/uav/mavros/local_position/odom")
        # Mount: base_from_optical (same convention as mounts/sim.yaml).
        p("ir_mount_xyz", [0.0, 0.0, -0.05])
        p("ir_mount_quat_xyzw", [0.70710678, -0.70710678, 0.0, 0.0])
        p("rgb_mount_xyz", [0.0, 0.03, -0.05])
        p("rgb_mount_quat_xyzw", [0.70710678, -0.70710678, 0.0, 0.0])

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.enabled = bool(g("attitude_stabilize"))
        self.ref = str(g("attitude_ref"))
        self.clamp_rad = math.radians(float(g("attitude_clamp_deg")))
        self.smooth_alpha = float(g("smooth_alpha"))
        self.base_frame = str(g("base_frame"))
        self.ir_stab_frame = str(g("ir_stabilized_frame"))
        self.rgb_stab_frame = str(g("rgb_stabilized_frame"))
        self.rgb_hfov = math.radians(float(g("rgb_hfov_deg")))

        self.ir_mount_xyz = [float(v) for v in g("ir_mount_xyz")]
        self.rgb_mount_xyz = [float(v) for v in g("rgb_mount_xyz")]
        iq = [float(v) for v in g("ir_mount_quat_xyzw")]
        rq = [float(v) for v in g("rgb_mount_quat_xyzw")]
        self.ir_mount_R = quat_to_R(*iq)
        self.rgb_mount_R = quat_to_R(*rq)

        self._odom_R: np.ndarray | None = None
        self._ir_K: tuple[float, float, float, float] | None = None
        self._ir_info: CameraInfo | None = None
        self._smooth_ir: np.ndarray | None = None
        self._smooth_rgb: np.ndarray | None = None
        self._frames = 0

        self._tf = TransformBroadcaster(self)
        self._pub_ir = self.create_publisher(Image, str(g("ir_out_image_topic")), 10)
        self._pub_ir_info = self.create_publisher(CameraInfo, str(g("ir_out_info_topic")), 10)
        self._pub_rgb = self.create_publisher(Image, str(g("rgb_out_image_topic")), 10)

        self.create_subscription(Odometry, str(g("odom_topic")), self._on_odom, 10)
        if bool(g("enable_ir")):
            self.create_subscription(CameraInfo, str(g("ir_info_topic")), self._on_ir_info, 10)
            self.create_subscription(
                Image, str(g("ir_image_topic")), self._on_ir, qos_profile_sensor_data
            )
        if bool(g("enable_rgb")):
            self.create_subscription(
                Image, str(g("rgb_image_topic")), self._on_rgb, qos_profile_sensor_data
            )
        self.get_logger().info(
            f"stabilize={self.enabled} ref={self.ref} "
            f"ir->{g('ir_out_image_topic')} rgb->{g('rgb_out_image_topic')}"
        )

    def _on_odom(self, msg: Odometry) -> None:
        o = msg.pose.pose.orientation
        self._odom_R = quat_to_R(o.x, o.y, o.z, o.w)

    def _on_ir_info(self, msg: CameraInfo) -> None:
        self._ir_info = msg
        k = msg.k
        self._ir_K = (float(k[0]), float(k[4]), float(k[2]), float(k[5]))

    def _on_ir(self, msg: Image) -> None:
        img = _decode_mono(msg)
        if img is None:
            self.get_logger().error(
                f"IR expected mono8, got {msg.encoding}", throttle_duration_sec=5.0
            )
            return
        if self._ir_K is None:
            return
        fx, fy, cx, cy = self._ir_K
        out, R_mount = self._stabilize(img, fx, fy, cx, cy, self.ir_mount_R, "ir")
        self._broadcast(msg.header.stamp, self.ir_mount_xyz, R_mount, self.ir_stab_frame)
        self._pub_ir.publish(_encode_mono(out, msg.header.stamp, self.ir_stab_frame))
        if self._ir_info is not None:
            info = CameraInfo()
            info.header.stamp = msg.header.stamp
            info.header.frame_id = self.ir_stab_frame
            info.height = self._ir_info.height
            info.width = self._ir_info.width
            info.distortion_model = self._ir_info.distortion_model
            info.d = list(self._ir_info.d)
            info.k = list(self._ir_info.k)
            info.r = list(self._ir_info.r)
            info.p = list(self._ir_info.p)
            info.binning_x = self._ir_info.binning_x
            info.binning_y = self._ir_info.binning_y
            info.roi = self._ir_info.roi
            self._pub_ir_info.publish(info)
        self._note_frame()

    def _on_rgb(self, msg: Image) -> None:
        img = _decode_rgb(msg)
        if img is None:
            self.get_logger().error(
                f"RGB unsupported encoding {msg.encoding}", throttle_duration_sec=5.0
            )
            return
        fx, fy, cx, cy = K_from_size(msg.width, msg.height, self.rgb_hfov)
        out, R_mount = self._stabilize(img, fx, fy, cx, cy, self.rgb_mount_R, "rgb")
        self._broadcast(msg.header.stamp, self.rgb_mount_xyz, R_mount, self.rgb_stab_frame)
        self._pub_rgb.publish(_encode_rgb(out, msg.header.stamp, self.rgb_stab_frame))
        self._note_frame()

    def _stabilize(
        self,
        img: np.ndarray,
        fx: float,
        fy: float,
        cx: float,
        cy: float,
        mount_R: np.ndarray,
        stream: str,
    ) -> tuple[np.ndarray, np.ndarray]:
        """Return warped image and base-from-stabilized-optical rotation."""
        if not self.enabled or self._odom_R is None:
            return img, mount_R
        smooth = self._smooth_ir if stream == "ir" else self._smooth_rgb
        try:
            R_corr, R_ref, smooth_next = correction_from_base(
                self._odom_R,
                mount_R,
                ref=self.ref,
                R_smooth=smooth,
                clamp_rad=self.clamp_rad,
                smooth_alpha=self.smooth_alpha,
            )
        except ValueError as exc:
            self.get_logger().error(f"{exc}", throttle_duration_sec=5.0)
            return img, mount_R
        if stream == "ir":
            self._smooth_ir = smooth_next
        else:
            self._smooth_rgb = smooth_next
        warped = attitude_warp(img, R_corr, fx, fy, cx, cy)
        return warped, stabilized_mount_R(self._odom_R, R_ref)

    def _broadcast(
        self, stamp: Any, xyz: list[float], R_base_from_optical: np.ndarray, child: str
    ) -> None:
        """Publish one stabilized optical TF at ``stamp``."""
        msg = TransformStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = self.base_frame
        msg.child_frame_id = child
        msg.transform.translation.x = float(xyz[0])
        msg.transform.translation.y = float(xyz[1])
        msg.transform.translation.z = float(xyz[2])
        qx, qy, qz, qw = quat_xyzw(R_base_from_optical)
        msg.transform.rotation.x = qx
        msg.transform.rotation.y = qy
        msg.transform.rotation.z = qz
        msg.transform.rotation.w = qw
        self._tf.sendTransform(msg)

    def _note_frame(self) -> None:
        self._frames += 1
        if self._frames == 1:
            self.get_logger().info("first stabilized frame published")


def main(argv: list[str] | None = None) -> None:
    """Spin bore_stabilize until interrupted."""
    rclpy.init(args=argv)
    node = BoreStabilize()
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
