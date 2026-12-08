"""FPV streams for the drive page: bore-only and forward+down mux.

Publishes two ROS Image topics:

- /uav/fpv/bore_rgb: downward RGB after attitude derotation, LED-CoM crop, smooth
- /uav/fpv/mux_rgb: forward RGB stacked above that downward view

Pipeline on each downward frame: attitude warp (display-only) → LED CoM →
ZoomCenter EMA + relative-velocity lead → center_crop → smooth → annotate.
Estimation cameras stay on raw topics; this node does not feed the detector.

    ros2 run evader_operator fpv
"""

from __future__ import annotations

import math
import threading
import time
from typing import Any

import numpy as np

from evader_py.estimation.camera_attitude import (
    attitude_warp,
    correction_from_base,
    quat_to_R,
)
from evader_py.geom.pinhole_frames import optical_mount

# Re-export for tests and callers that imported HUD helpers from this module.
from .fpv_hud import (
    fetch_status,
    hud_from_status,
    hud_stamp,  # noqa: F401
)
from .fpv_led_zoom import (
    ZoomCenter,
    center_crop,
    focal_px,
    image_rate_from_rel_enu,
    led_com,
    yaw_of_quat,
)
from .fpv_overlay import annotate

# Default bore RGB mount: optical -> base_link, pitch +90 deg (sim iris_downcam).
_DEFAULT_MOUNT_QUAT_XYZW = (0.70710678, -0.70710678, 0.0, 0.0)


def smooth(img: np.ndarray, sigma: float) -> np.ndarray:
    """Blur an image by sigma pixels, or return it when sigma is not positive."""
    import cv2

    if sigma <= 0.0:
        return img
    return cv2.GaussianBlur(img, (0, 0), sigma)


def stack_views(
    down_img: np.ndarray, fwd_img: np.ndarray, trim_bottom_frac: float
) -> tuple[np.ndarray, int]:
    """Stack trimmed forward RGB above downward RGB. Returns (frame, seam_y)."""
    import cv2

    h, w = down_img.shape[:2]
    fwd = cv2.resize(fwd_img, (w, h), interpolation=cv2.INTER_LINEAR)
    trim = max(0.0, min(trim_bottom_frac, 0.9))
    keep_h = max(1, round((1.0 - trim) * h))
    return np.vstack([fwd[:keep_h, :, :], down_img]), keep_h


def decode_image(msg: Any) -> np.ndarray:
    """Decode one ROS Image to HxWx3 RGB uint8."""
    encoding = (msg.encoding or "").lower()
    buf = np.frombuffer(bytes(msg.data), dtype=np.uint8)
    if encoding in ("mono8", "8uc1"):
        gray = buf.reshape(msg.height, msg.width)
        return np.stack([gray, gray, gray], axis=-1)
    if encoding in ("bgr8",):
        import cv2

        return cv2.cvtColor(buf.reshape(msg.height, msg.width, 3), cv2.COLOR_BGR2RGB)
    return buf.reshape(msg.height, msg.width, 3)


def to_image_msg(src: Any, frame: np.ndarray) -> Any:
    """Build an RGB8 Image with the source stamp."""
    out = type(src)()
    out.header = src.header
    out.height = frame.shape[0]
    out.width = frame.shape[1]
    out.encoding = "rgb8"
    out.is_bigendian = 0
    out.step = frame.shape[1] * 3
    out.data = np.ascontiguousarray(frame).tobytes()
    return out


class OdomRates:
    """Hold latest ENU pose/velocity from odometry for attitude warp and lead."""

    def __init__(self) -> None:
        """Allocate empty pose and velocity caches."""
        self.pose: dict[str, tuple[float, float, float, float]] = {}
        self.vel: dict[str, tuple[float, float]] = {}
        self.base_R: dict[str, np.ndarray] = {}
        self._lock = threading.Lock()

    def on_odom(self, name: str, msg: Any) -> None:
        """Cache one vehicle's ENU pose, attitude, and horizontal velocity."""
        p = msg.pose.pose.position
        o = msg.pose.pose.orientation
        t = msg.twist.twist.linear
        with self._lock:
            self.pose[name] = (p.x, p.y, p.z, yaw_of_quat(o.x, o.y, o.z, o.w))
            self.vel[name] = (t.x, t.y)
            self.base_R[name] = quat_to_R(o.x, o.y, o.z, o.w)

    def base_rotation(self, name: str) -> np.ndarray | None:
        """Latest map-from-base rotation for ``name``, or None."""
        with self._lock:
            r = self.base_R.get(name)
            return None if r is None else r.copy()

    def rel_image_rate(
        self, quad: str, car: str, fx: float, fy: float
    ) -> tuple[float, float] | None:
        """Return the car-relative image rate in the quad frame, or None if incomplete."""
        with self._lock:
            qp = self.pose.get(quad)
            qv = self.vel.get(quad)
            cv = self.vel.get(car)
        if qp is None or qv is None or cv is None:
            return None
        return image_rate_from_rel_enu(cv[0] - qv[0], cv[1] - qv[1], qp[3], qp[2], fx, fy)


def derotate_downward(  # noqa: PLR0913
    img: np.ndarray,
    R_world_from_base: np.ndarray | None,
    R_base_from_optical: np.ndarray,
    fx: float,
    fy: float,
    cx: float,
    cy: float,
    *,
    enabled: bool = True,
    ref: str = "nadir",
    R_smooth: np.ndarray | None = None,
    smooth_alpha: float = 0.15,
) -> tuple[np.ndarray, np.ndarray | None]:
    """Attitude-derotate a downward frame for display. Returns (image, R_smooth_next).

    When disabled or attitude is missing, returns ``img`` and the prior smooth state.
    """
    if not enabled or R_world_from_base is None:
        return img, R_smooth
    R_corr, _, smooth_next = correction_from_base(
        R_world_from_base,
        R_base_from_optical,
        ref=ref,
        R_smooth=R_smooth,
        smooth_alpha=smooth_alpha,
    )
    return attitude_warp(img, R_corr, fx, fy, cx, cy), smooth_next


def main(argv: list[str] | None = None) -> None:
    """Spin the FPV node."""
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from sensor_msgs.msg import Image

    class FpvNode(Node):
        """Subscribe to raw cameras and odom; publish bore and mux FPV images."""

        def __init__(self) -> None:
            super().__init__("fpv")
            self.declare_parameter("down_topic", "/uav/bore_rgb/image_raw")
            self.declare_parameter("forward_topic", "/uav/fwd_rgb/image_raw")
            self.declare_parameter("out_bore_topic", "/uav/fpv/bore_rgb")
            self.declare_parameter("out_mux_topic", "/uav/fpv/mux_rgb")
            self.declare_parameter("quad_odom_topic", "/uav/mavros/local_position/odom")
            self.declare_parameter("car_odom_topic", "/ugv/odom")
            self.declare_parameter("crop_frac", 0.75)
            self.declare_parameter("led_threshold", 220)
            # Sim LED disks are ~4 px on 1280×800 IR at 20 m; bore RGB is 640×360 with the
            # same HFOV, so a disk is ~1 px radius (~3 px area). min_area=4 drops CoM there.
            self.declare_parameter("led_min_area", 1)
            self.declare_parameter("zoom_alpha", 0.12)
            self.declare_parameter("zoom_lead_s", 0.25)
            self.declare_parameter("zoom_hold_s", 1.0)  # keep crop after a brief LED CoM miss
            self.declare_parameter("hfov_deg", 60.0)
            self.declare_parameter("status_url", "http://127.0.0.1:8090/status.json")
            self.declare_parameter("status_period", 0.5)
            self.declare_parameter("forward_trim_bottom_frac", 0.0)
            self.declare_parameter("sigma", 0.8)
            # Display-only attitude derotation before LED CoM / crop (fpv-design §4.3).
            self.declare_parameter("attitude_stabilize", True)
            self.declare_parameter("attitude_ref", "nadir")
            self.declare_parameter("attitude_alpha", 0.15)
            self.declare_parameter("down_mount_quat_xyzw", list(_DEFAULT_MOUNT_QUAT_XYZW))
            # Reliable bore camera subscription, for when an operator flies from this feed and
            # the publisher is reliable too (sim operator session). Best-effort loses whole
            # frames when any UDP fragment drops.
            self.declare_parameter("down_reliable", False)

            g = self.get_parameter
            self.crop_frac = float(g("crop_frac").value)
            self.led_threshold = int(g("led_threshold").value)
            self.led_min_area = int(g("led_min_area").value)
            self.hfov_deg = float(g("hfov_deg").value)
            self.status_url = str(g("status_url").value)
            self.status_period = float(g("status_period").value)
            self.forward_trim = float(g("forward_trim_bottom_frac").value)
            self.sigma = float(g("sigma").value)
            self.attitude_stabilize = bool(g("attitude_stabilize").value)
            self.attitude_ref = str(g("attitude_ref").value)
            self.attitude_alpha = float(g("attitude_alpha").value)
            mq = [float(v) for v in g("down_mount_quat_xyzw").value]
            self.mount_R = (
                quat_to_R(*mq) if len(mq) == 4 else optical_mount(0.0, math.pi / 2.0, 0.0)
            )
            self._R_smooth: np.ndarray | None = None
            self.zoom = ZoomCenter(
                alpha=float(g("zoom_alpha").value),
                lead_s=float(g("zoom_lead_s").value),
                hold_s=float(g("zoom_hold_s").value),
            )
            self.rates = OdomRates()
            self._fwd: Image | None = None
            self._lines, self._health = hud_from_status(None)
            self._last_status = 0.0
            self._frames = 0
            self._status_fail_logged = False

            # Cameras and MAVROS odom are best-effort; default reliable rejects them (bag log).
            sensor_qos = qos_profile_sensor_data
            down_qos = (
                QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE)
                if bool(g("down_reliable").value)
                else sensor_qos
            )
            self.pub_bore = self.create_publisher(Image, str(g("out_bore_topic").value), 10)
            self.pub_mux = self.create_publisher(Image, str(g("out_mux_topic").value), 10)
            self.create_subscription(Image, str(g("down_topic").value), self._on_down, down_qos)
            self.create_subscription(Image, str(g("forward_topic").value), self._on_fwd, sensor_qos)
            self.create_subscription(
                Odometry,
                str(g("quad_odom_topic").value),
                lambda m: self.rates.on_odom("quad", m),
                sensor_qos,
            )
            self.create_subscription(
                Odometry,
                str(g("car_odom_topic").value),
                lambda m: self.rates.on_odom("car", m),
                10,
            )
            self.get_logger().info(
                f"{g('down_topic').value} + {g('forward_topic').value} -> "
                f"{g('out_bore_topic').value}, {g('out_mux_topic').value} "
                f"attitude_stabilize={self.attitude_stabilize} ref={self.attitude_ref} "
                f"led_min_area={self.led_min_area} zoom_hold_s={g('zoom_hold_s').value}"
            )

        def _on_fwd(self, msg: Image) -> None:
            self._fwd = msg

        def _on_down(self, msg: Image) -> None:
            now = time.monotonic()
            if now - self._last_status >= self.status_period:
                status = fetch_status(self.status_url)
                if status is None and not self._status_fail_logged:
                    self.get_logger().warn(
                        f"status poll failed ({self.status_url})",
                        throttle_duration_sec=10.0,
                    )
                    self._status_fail_logged = True
                elif status is not None:
                    self._status_fail_logged = False
                self._lines, self._health = hud_from_status(status)
                self._last_status = now
            try:
                self._publish(msg)
                self._frames += 1
                if self._frames == 1:
                    self.get_logger().info("first FPV frame published")
                elif self._frames % 300 == 0:
                    self.get_logger().debug(f"published {self._frames} frames")
            except Exception as exc:
                self.get_logger().error(f"frame publish failed: {exc}")

        def _publish(self, down: Image) -> None:
            d = decode_image(down)
            fx = fy = focal_px(down.width, math.radians(self.hfov_deg))
            cx = 0.5 * (down.width - 1)
            cy = 0.5 * (down.height - 1)
            d, self._R_smooth = derotate_downward(
                d,
                self.rates.base_rotation("quad"),
                self.mount_R,
                fx,
                fy,
                cx,
                cy,
                enabled=self.attitude_stabilize,
                ref=self.attitude_ref,
                R_smooth=self._R_smooth,
                smooth_alpha=self.attitude_alpha,
            )
            measured = led_com(d, threshold=self.led_threshold, min_area=self.led_min_area)
            uv_rate = self.rates.rel_image_rate("quad", "car", fx, fy)
            center = self.zoom.update(measured, uv_rate=uv_rate)
            cropped = center_crop(d, center, self.crop_frac)
            mark = None
            if center is not None:
                mark = [(0.5 * (cropped.shape[1] - 1), 0.5 * (cropped.shape[0] - 1))]
            bore = annotate(
                smooth(cropped, self.sigma),
                label="fpv bore",
                lines=self._lines,
                health=self._health,
                points=mark,
            )
            self.pub_bore.publish(to_image_msg(down, bore))
            fwd = self._fwd
            if fwd is not None:
                mux, seam_y = stack_views(cropped, decode_image(fwd), self.forward_trim)
            else:
                mux, seam_y = cropped, None
            mux = annotate(
                smooth(mux, self.sigma),
                label="fpv mux",
                lines=self._lines,
                health=self._health,
                seam_y=seam_y,
            )
            self.pub_mux.publish(to_image_msg(down, mux))

    rclpy.init(args=argv)
    node = FpvNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        # Launch may already have shut the context down on SIGINT.
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
