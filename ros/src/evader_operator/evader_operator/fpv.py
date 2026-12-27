"""Bore and mux FPV on ``/uav/fpv/*``.

Downward frames are attitude-derotated, cropped on the detector's beacon crop region
(``/uav/beacon/crop``), and blurred. Mux stacks forward RGB above that view. The zoom
lead filter is ``evader_py.guidance.fpv_zoom_center``. Estimation stays on the raw
camera topics.

    ros2 run evader_operator fpv
"""

from __future__ import annotations

import json
import math
import threading
import time
import urllib.error
import urllib.request
from collections.abc import Iterable, Sequence
from typing import Any

import cv2
import numpy as np

from evader_py.estimation.camera_attitude import attitude_warp, correction_from_base, quat_to_R
from evader_py.geom.pinhole_frames import optical_mount
from evader_py.guidance.fpv_zoom_center import ZoomCenter, focal_px, image_rate_from_rel_enu

# Gazebo iris_downcam: optical -> base_link, pitch +90 deg.
_MOUNT = (0.70710678, -0.70710678, 0.0, 0.0)
_CYAN = (255, 255, 0)
_LIME = (0, 255, 0)
_YELLOW = (0, 255, 255)
_WHITE = (240, 240, 240)
_STATE_BGR = {"LOCKED": _LIME, "LOST": (0, 0, 255), "COASTING": _YELLOW, "ACQUIRING": _WHITE}

# down_reliable is for a reliable bore publisher (sim operator); best-effort drops
# whole frames. The bore RGB camera shares the bore IR boresight, so the detector's
# normalized crop region maps into it with hfov_deg.
_PARAMS: dict[str, Any] = {
    "camera_transport": "gz",
    "gz_down_topic": "/borecam_rgb/image",
    "gz_forward_topic": "/fwdcam_rgb/image",
    "down_topic": "/uav/bore_rgb/image_raw",
    "forward_topic": "/uav/fwd_rgb/image_raw",
    "out_bore_topic": "/uav/fpv/bore_rgb",
    "out_mux_topic": "/uav/fpv/mux_rgb",
    "quad_odom_topic": "/uav/mavros/local_position/odom",
    "rover_odom_topic": "/ugv/odom",
    "crop_topic": "/uav/beacon/crop",
    "zoom_alpha": 0.12,
    "zoom_lead_s": 0.25,
    "zoom_hold_s": 1.0,
    "hfov_deg": 60.0,
    "status_url": "http://127.0.0.1:8090/status.json",
    "status_period": 0.5,
    "forward_trim_bottom_frac": 0.0,
    "sigma": 0.8,
    "attitude_stabilize": True,
    "attitude_ref": "nadir",
    "attitude_alpha": 0.15,
    "down_mount_quat_xyzw": list(_MOUNT),
    "down_reliable": False,
    "max_fps": 30.0,
}


def fetch_status(url: str) -> dict[str, Any] | None:
    """Read one bridge status snapshot, or None when the bridge is not up."""
    try:
        with urllib.request.urlopen(url, timeout=0.2) as resp:
            return json.loads(resp.read().decode())
    except (urllib.error.URLError, TimeoutError, json.JSONDecodeError, OSError):
        return None


def hud_from_status(status: dict[str, Any] | None) -> str:
    """Active track word. Empty when the bridge has not published one."""
    if not status:
        return ""
    track = status.get("track")
    return track.strip() if isinstance(track, str) else ""


def crop_view_px(
    crop: tuple[float, float, float, float],
    R_corr: np.ndarray | None,
    f_px: float,
    width: int,
    height: int,
) -> tuple[tuple[float, float], float] | None:
    """Pixel centre and frame fraction that hold a normalized crop region after derotation."""
    x0, y0, x1, y1 = crop
    rays = np.array([[x0, y0, 1.0], [x1, y0, 1.0], [x1, y1, 1.0], [x0, y1, 1.0]])
    if R_corr is not None:
        rays = rays @ R_corr.T
    if rays[:, 2].min() <= 1e-6:
        return None
    uv = f_px * rays[:, :2] / rays[:, 2:] + 0.5 * np.array([width - 1, height - 1])
    lo, hi = uv.min(axis=0), uv.max(axis=0)
    center = 0.5 * (lo + hi)
    size = hi - lo
    return (float(center[0]), float(center[1])), float(max(size[0] / width, size[1] / height))


def center_crop(
    img: np.ndarray, center_uv: tuple[float, float] | None, crop_frac: float
) -> np.ndarray:
    """Full-size frame with ``center_uv`` at the image centre, black outside the source."""
    h, w = img.shape[:2]
    if center_uv is None:
        return img
    cu, cv = float(center_uv[0]), float(center_uv[1])
    if not (math.isfinite(cu) and math.isfinite(cv)):
        return img
    frac = max(0.2, min(float(crop_frac), 1.0))
    ch, cw = max(1, round(h * frac)), max(1, round(w * frac))
    x0, y0 = round(cu - cw * 0.5), round(cv - ch * 0.5)
    canvas = np.zeros((ch, cw, *img.shape[2:]), dtype=img.dtype)
    src_x0, src_y0 = max(0, x0), max(0, y0)
    src_x1, src_y1 = min(w, x0 + cw), min(h, y0 + ch)
    if src_x1 > src_x0 and src_y1 > src_y0:
        canvas[
            src_y0 - y0 : src_y0 - y0 + (src_y1 - src_y0),
            src_x0 - x0 : src_x0 - x0 + (src_x1 - src_x0),
        ] = img[src_y0:src_y1, src_x0:src_x1]
    return cv2.resize(canvas, (w, h), interpolation=cv2.INTER_LINEAR)


def annotate(
    img: np.ndarray,
    *,
    label: str | None = None,
    points: Iterable[Sequence[float]] | None = None,
    boxes: Iterable[Sequence[float]] | None = None,
    seam_y: int | None = None,
) -> np.ndarray:
    """Copy of an HxWx3 RGB frame with an optional track word, marks, and seam."""
    if img.ndim != 3 or img.shape[2] != 3:
        raise ValueError("annotate expects an HxWx3 RGB image")
    bgr = cv2.cvtColor(np.ascontiguousarray(img), cv2.COLOR_RGB2BGR)
    if seam_y is not None:
        y = int(np.clip(seam_y, 0, max(0, bgr.shape[0] - 1)))
        cv2.line(bgr, (0, y), (bgr.shape[1] - 1, y), _YELLOW, 1, cv2.LINE_8)
    for box in boxes or ():
        x0, y0, x1, y1 = (round(v) for v in box[:4])
        cv2.rectangle(bgr, (x0, y0), (x1, y1), _LIME, 1, cv2.LINE_8)
    for pt in points or ():
        cv2.circle(bgr, (round(pt[0]), round(pt[1])), 2, _CYAN, -1, cv2.LINE_8)
    if label:
        color = _STATE_BGR.get(label, _WHITE)
        cv2.putText(bgr, label, (5, 15), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 1, cv2.LINE_8)
        cv2.putText(bgr, label, (4, 14), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1, cv2.LINE_8)
    return cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)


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
) -> tuple[np.ndarray, np.ndarray | None, np.ndarray | None]:
    """Attitude-derotate a downward frame. Returns the image, next smooth state, and correction.

    Disabled, or with no attitude, returns ``img``, the prior smooth state, and None.
    """
    if not enabled or R_world_from_base is None:
        return img, R_smooth, None
    correction, _, smooth_next = correction_from_base(
        R_world_from_base,
        R_base_from_optical,
        ref=ref,
        R_smooth=R_smooth,
        smooth_alpha=smooth_alpha,
    )
    return attitude_warp(img, correction, fx, fy, cx, cy), smooth_next, correction


class OdomRates:
    """Latest ENU pose and velocity for the attitude warp and the zoom lead."""

    def __init__(self) -> None:
        """Allocate empty pose and velocity caches."""
        self.pose: dict[str, tuple[float, float, float, float]] = {}
        self.vel: dict[str, tuple[float, float]] = {}
        self.base_R: dict[str, np.ndarray] = {}
        self._lock = threading.Lock()

    def on_odom(self, name: str, msg: Any) -> None:
        """Cache one vehicle's ENU position, yaw, attitude, and horizontal velocity.

        An odometry twist is in the vehicle's own frame, so it is rotated into ENU.
        """
        position = msg.pose.pose.position
        orientation = msg.pose.pose.orientation
        linear = msg.twist.twist.linear
        rotation = quat_to_R(orientation.x, orientation.y, orientation.z, orientation.w)
        yaw = math.atan2(
            2.0 * (orientation.w * orientation.z + orientation.x * orientation.y),
            1.0 - 2.0 * (orientation.y * orientation.y + orientation.z * orientation.z),
        )
        velocity = rotation @ np.array([linear.x, linear.y, linear.z], dtype=float)
        with self._lock:
            self.pose[name] = (position.x, position.y, position.z, yaw)
            self.vel[name] = (float(velocity[0]), float(velocity[1]))
            self.base_R[name] = rotation

    def base_rotation(self, name: str) -> np.ndarray | None:
        """Latest map-from-base rotation for ``name``, or None."""
        with self._lock:
            rotation = self.base_R.get(name)
            return None if rotation is None else rotation.copy()

    def rel_image_rate(
        self, quad: str, rover: str, fx: float, fy: float
    ) -> tuple[float, float] | None:
        """Rover-relative image rate in the quad frame, or None when either odom is missing."""
        with self._lock:
            quad_pose = self.pose.get(quad)
            quad_vel = self.vel.get(quad)
            rover_vel = self.vel.get(rover)
        if quad_pose is None or quad_vel is None or rover_vel is None:
            return None
        return image_rate_from_rel_enu(
            rover_vel[0] - quad_vel[0],
            rover_vel[1] - quad_vel[1],
            quad_pose[3],
            quad_pose[2],
            fx,
            fy,
        )


def _blur(img: np.ndarray, sigma: float) -> np.ndarray:
    if sigma <= 0.0:
        return img
    return cv2.GaussianBlur(img, (0, 0), sigma)


def _stack(
    down_img: np.ndarray, fwd_img: np.ndarray, trim_bottom_frac: float
) -> tuple[np.ndarray, int]:
    height, width = down_img.shape[:2]
    forward = cv2.resize(fwd_img, (width, height), interpolation=cv2.INTER_LINEAR)
    trim = max(0.0, min(trim_bottom_frac, 0.9))
    keep = max(1, round((1.0 - trim) * height))
    return np.vstack([forward[:keep], down_img]), keep


def _decode(msg: Any) -> np.ndarray:
    encoding = (msg.encoding or "").lower()
    buf = np.frombuffer(bytes(msg.data), dtype=np.uint8)
    if encoding in ("mono8", "8uc1"):
        gray = buf.reshape(msg.height, msg.width)
        return np.stack([gray, gray, gray], axis=-1)
    if encoding == "bgr8":
        return cv2.cvtColor(buf.reshape(msg.height, msg.width, 3), cv2.COLOR_BGR2RGB)
    return buf.reshape(msg.height, msg.width, 3)


def _encode(src: Any, frame: np.ndarray, *, out_cls: type[Any] | None = None) -> Any:
    cls = out_cls if out_cls is not None else type(src)
    out = cls()
    if out_cls is None and hasattr(src, "header"):
        out.header = src.header
    out.height, out.width = frame.shape[0], frame.shape[1]
    out.encoding, out.is_bigendian, out.step = "rgb8", 0, frame.shape[1] * 3
    out.data = np.ascontiguousarray(frame).tobytes()
    return out


class Fpv:
    """Bore and mux publishers on one ROS node."""

    def __init__(self, node: Any) -> None:
        """Declare parameters and the camera and odometry subscriptions."""
        from nav_msgs.msg import Odometry
        from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
        from sensor_msgs.msg import Image

        self.node = node
        for name, default in _PARAMS.items():
            value = list(default) if isinstance(default, list) else default
            node.declare_parameter(name, value)
        get = node.get_parameter
        self.hfov_deg = float(get("hfov_deg").value)
        self.status_url = str(get("status_url").value)
        self.status_period = float(get("status_period").value)
        self.forward_trim = float(get("forward_trim_bottom_frac").value)
        self.sigma = float(get("sigma").value)
        self.attitude_stabilize = bool(get("attitude_stabilize").value)
        self.attitude_ref = str(get("attitude_ref").value)
        self.attitude_alpha = float(get("attitude_alpha").value)
        mount = [float(v) for v in get("down_mount_quat_xyzw").value]
        self.mount_R = (
            quat_to_R(*mount) if len(mount) == 4 else optical_mount(0.0, math.pi / 2.0, 0.0)
        )
        self._smooth_state: np.ndarray | None = None
        self.zoom = ZoomCenter(
            alpha=float(get("zoom_alpha").value),
            lead_s=float(get("zoom_lead_s").value),
            hold_s=float(get("zoom_hold_s").value),
        )
        self.rates = OdomRates()
        self._fwd: Any = None
        self._crop: tuple[float, float, float, float] | None = None
        self._crop_lock = threading.Lock()
        self._crop_frac = 1.0  # size of the last region, held with the zoom centre
        self._track = ""
        self._last_status = 0.0
        self._last_frame = 0.0
        self._max_fps = float(get("max_fps").value)
        self._frames = 0
        self._status_fail_logged = False
        self._status_thread = threading.Thread(target=self._poll_status, daemon=True)
        self._status_thread.start()
        sensor_qos = qos_profile_sensor_data
        down_qos = (
            QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE)
            if bool(get("down_reliable").value)
            else sensor_qos
        )
        self._image_cls = Image
        self.pub_bore = node.create_publisher(Image, str(get("out_bore_topic").value), 10)
        self.pub_mux = node.create_publisher(Image, str(get("out_mux_topic").value), 10)
        self.camera_transport = str(get("camera_transport").value)
        self._gz_cam: Any = None
        if self.camera_transport == "gz":
            from .gz_camera_feed import GzCameraSubscriber

            down_src = str(get("gz_down_topic").value)
            fwd_src = str(get("gz_forward_topic").value)
            self._gz_cam = GzCameraSubscriber()
            self._gz_cam.subscribe(down_src, self._on_down)
            self._gz_cam.subscribe(fwd_src, self._on_fwd)
        else:
            down_src = str(get("down_topic").value)
            fwd_src = str(get("forward_topic").value)
            node.create_subscription(Image, down_src, self._on_down, down_qos)
            node.create_subscription(Image, fwd_src, self._on_fwd, sensor_qos)
        node.create_subscription(
            Odometry,
            str(get("quad_odom_topic").value),
            lambda msg: self.rates.on_odom("quad", msg),
            sensor_qos,
        )
        node.create_subscription(
            Odometry,
            str(get("rover_odom_topic").value),
            lambda msg: self.rates.on_odom("rover", msg),
            10,
        )
        from evader_interfaces.msg import CropRegion

        node.create_subscription(CropRegion, str(get("crop_topic").value), self._on_crop, 10)
        node.get_logger().info(
            f"[{self.camera_transport}] {down_src} + {fwd_src} -> "
            f"{get('out_bore_topic').value}, {get('out_mux_topic').value} "
            f"attitude_stabilize={self.attitude_stabilize} ref={self.attitude_ref} "
            f"crop={get('crop_topic').value} zoom_hold_s={get('zoom_hold_s').value}"
        )

    def _on_crop(self, msg: Any) -> None:
        crop = (msg.x_min, msg.y_min, msg.x_max, msg.y_max) if msg.valid else None
        with self._crop_lock:
            self._crop = crop

    def _take_crop(self) -> tuple[float, float, float, float] | None:
        """Latest crop region, used once: a frame without a new region holds the zoom."""
        with self._crop_lock:
            crop, self._crop = self._crop, None
        return crop

    def _on_fwd(self, msg: Any) -> None:
        self._fwd = msg

    def _poll_status(self) -> None:
        while True:
            status = fetch_status(self.status_url)
            if status is None and not self._status_fail_logged:
                self.node.get_logger().warn(
                    f"status poll failed ({self.status_url})", throttle_duration_sec=10.0
                )
                self._status_fail_logged = True
            elif status is not None:
                self._status_fail_logged = False
                self._track = hud_from_status(status)
            time.sleep(max(self.status_period, 0.05))

    def _on_down(self, msg: Any) -> None:
        now = time.monotonic()
        if self._max_fps > 0.0 and (now - self._last_frame) < (1.0 / self._max_fps):
            return
        self._last_frame = now
        try:
            self._publish(msg)
        except Exception as exc:
            self.node.get_logger().error(f"frame publish failed: {exc}")
            return
        self._frames += 1
        if self._frames == 1:
            self.node.get_logger().info("first FPV frame published")
        elif self._frames % 300 == 0:
            self.node.get_logger().debug(f"published {self._frames} frames")

    def _publish(self, down: Any) -> None:
        frame = _decode(down)
        fx = fy = focal_px(down.width, math.radians(self.hfov_deg))
        cx, cy = 0.5 * (down.width - 1), 0.5 * (down.height - 1)
        frame, self._smooth_state, correction = derotate_downward(
            frame,
            self.rates.base_rotation("quad"),
            self.mount_R,
            fx,
            fy,
            cx,
            cy,
            enabled=self.attitude_stabilize,
            ref=self.attitude_ref,
            R_smooth=self._smooth_state,
            smooth_alpha=self.attitude_alpha,
        )
        crop = self._take_crop()
        view = None if crop is None else crop_view_px(crop, correction, fx, down.width, down.height)
        if view is not None:
            self._crop_frac = view[1]
        center = self.zoom.update(
            None if view is None else view[0],
            uv_rate=self.rates.rel_image_rate("quad", "rover", fx, fy),
        )
        cropped = center_crop(frame, center, self._crop_frac)
        mark = None
        if center is not None:
            mark = [(0.5 * (cropped.shape[1] - 1), 0.5 * (cropped.shape[0] - 1))]
        label = self._track or None
        bore = annotate(_blur(cropped, self.sigma), label=label, points=mark)
        self.pub_bore.publish(_encode(down, bore, out_cls=self._image_cls))
        if self.pub_mux.get_subscription_count() == 0:
            return
        forward = self._fwd
        if forward is None:
            mux, seam_y = cropped, None
        else:
            mux, seam_y = _stack(cropped, _decode(forward), self.forward_trim)
        self.pub_mux.publish(
            _encode(
                down,
                annotate(_blur(mux, self.sigma), label=label, seam_y=seam_y),
                out_cls=self._image_cls,
            )
        )


def main(argv: list[str] | None = None) -> None:
    """Spin the FPV node."""
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node

    rclpy.init(args=argv)
    node = Node("fpv")
    Fpv(node)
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
