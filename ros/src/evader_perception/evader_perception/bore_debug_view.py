#!/usr/bin/env python
"""Bore debug views: the IR reproduction and the semantic image.

Publishes two images, each only while something subscribes to it:

- ``/uav/bore_ir/reproduction`` (mono8): the bore IR frame as the measurement model predicts
  it at the rover estimator's post-update pose (``evader_py.estimation.ir_reproduction``).
  Same size, encoding and stamp as ``/uav/bore_ir/image_raw``, so ``image_raw - reproduction``
  is the measurement model's pixel residual. It needs no camera frame, only the estimator's
  reprojection and the camera pose from tf at that stamp.
- ``/uav/bore_ir/semantic_image`` (bgr8): the real frame annotated with the detector's blobs
  by LED id, the estimate's LEDs, and the update's pairs
  (``evader_py.estimation.reprojection.draw_bore_semantic``). A frame is drawn when the
  estimator's reprojection for its stamp arrives, or after ``wait_s`` with the detections
  alone.

Both are generated data: the bag leaves them out, and replay can draw them again.
"""

from __future__ import annotations

import collections

import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.subscription import Subscription
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformException, TransformListener

from evader_interfaces.msg import BeaconObservation, RoverReprojection, TrackStatus
from evader_msg_io.urdf_config import beacon_params_from_urdf, installed_urdf_text
from evader_perception.beacon_detector import optional_parameter
from evader_py.estimation.beacon_detector import quat_to_matrix
from evader_py.estimation.defaults import SIM_LED_RADIUS_M, BoreCamera
from evader_py.estimation.reprojection import FrameReprojection, draw_bore_semantic
from evader_py.estimation.rover_config import resolve_rover
from evader_py.perception.model import BeaconParams, CameraModel, CameraParams

TRACK_NAMES = {
    TrackStatus.ACQUIRING: "ACQUIRING",
    TrackStatus.LOCKED: "LOCKED",
    TrackStatus.COASTING: "COASTING",
    TrackStatus.LOST: "LOST",
}


def _key(stamp: object) -> tuple[int, int]:
    return (stamp.sec, stamp.nanosec)  # type: ignore[attr-defined]


def _xy(points: list) -> np.ndarray:
    return np.array([[p.x, p.y] for p in points], dtype=float).reshape(-1, 2)


def to_frame(msg: RoverReprojection) -> FrameReprojection:
    """The message back into the drawing's input."""
    return FrameReprojection(
        updated=msg.updated,
        pose_xy_yaw=(msg.x_m, msg.y_m, msg.yaw_rad),
        led_ids=np.asarray(msg.led_ids, dtype=int),
        reprojected_px=_xy(msg.reprojected_px),
        depth_m=np.array([p.z for p in msg.reprojected_px], dtype=float),
        matched_led_ids=np.asarray(msg.matched_led_ids, dtype=int),
        predicted_px=_xy(msg.predicted_px),
        centroids_px=_xy(msg.centroids_px),
    )


class BoreDebugView(Node):
    """Draws the reproduction and the semantic image while each has a subscriber."""

    def __init__(self) -> None:
        """Declare parameters and publishers; the camera subscription starts on demand."""
        super().__init__("bore_debug_view")
        self.declare_parameter("image_topic", "/uav/bore_ir/image_raw")
        self.declare_parameter("camera_info_topic", "/uav/bore_ir/camera_info")
        self.declare_parameter("map_frame", "map")
        # LED disk radius. Same value as the disk radius in
        # evader_description/urdf/rover.urdf.xacro (a sim stand-in, not a measured lamp).
        self.declare_parameter("led_radius_m", SIM_LED_RADIUS_M)
        # How long a frame waits for the estimator's reprojection before it is drawn without it.
        self.declare_parameter("wait_s", 0.3)
        # The same rover as the estimator: registry name and optional overrides.
        self.declare_parameter("rover_model", Parameter.Type.STRING)
        self.declare_parameter("led_layout_m", Parameter.Type.DOUBLE_ARRAY)
        self.declare_parameter("beacon_height_m", Parameter.Type.DOUBLE)
        p = lambda n: self.get_parameter(n).value  # noqa: E731
        urdf_text = installed_urdf_text(p("rover_model"))
        led_override = optional_parameter(self, "led_layout_m")
        rover = resolve_rover(
            p("rover_model"),
            description=urdf_text,
            led_layout_m=led_override,
            beacon_height_m=optional_parameter(self, "beacon_height_m"),
        )
        if urdf_text is not None:
            self.beacon, urdf_height = beacon_params_from_urdf(
                urdf_text,
                led_layout_override=list(led_override) if led_override is not None else None,
            )
            self.beacon_height = (
                float(optional_parameter(self, "beacon_height_m"))
                if optional_parameter(self, "beacon_height_m") is not None
                else urdf_height
            )
        else:
            self.beacon = BeaconParams(
                leds_beacon_m=tuple(tuple(float(v) for v in row) for row in rover.led_layout_body),
                led_radius_m=float(p("led_radius_m")),
            )
            self.beacon_height = rover.beacon_height_m
        self.layout = self.beacon.points
        self.image_topic = p("image_topic")
        self.map = p("map_frame")
        self.led_radius_m = float(p("led_radius_m"))
        self.wait_ns = int(float(p("wait_s")) * 1e9)
        self.reproduction_pub = self.create_publisher(Image, "/uav/bore_ir/reproduction", 2)
        self.residual_pub = self.create_publisher(Image, "/_debug/bore_ir/residual", 2)
        self.semantic_pub = self.create_publisher(Image, "/uav/bore_ir/semantic_image", 2)
        self.cam_model: CameraModel | None = None
        self.tf = Buffer(cache_time=Duration(seconds=10.0))
        self.listener = TransformListener(self.tf, self, spin_thread=True)
        self.create_subscription(CameraInfo, p("camera_info_topic"), self.on_info, 10)
        self.create_subscription(BeaconObservation, "/uav/beacon/observation", self.on_obs, 10)
        self.create_subscription(
            RoverReprojection, "/ugv/ugv_estimator/reprojection", self.on_reprojection, 10
        )
        self.create_subscription(TrackStatus, "/ugv/track_status", self.on_status, 10)
        self.geometry = None
        self.track = "NO TRACK"
        self.image_sub: Subscription | None = None
        self.images: collections.OrderedDict = collections.OrderedDict()
        self.observations: collections.OrderedDict = collections.OrderedDict()
        self.reprojections: collections.OrderedDict = collections.OrderedDict()
        self.create_timer(1.0, self.follow_subscribers)
        self.create_timer(0.1, self.flush)

    def follow_subscribers(self) -> None:
        """Subscribe to the camera only while the semantic or residual image has a subscriber."""
        watched = (
            self.semantic_pub.get_subscription_count() > 0
            or self.residual_pub.get_subscription_count() > 0
        )
        if watched and self.image_sub is None:
            self.image_sub = self.create_subscription(
                Image, self.image_topic, self.on_image, qos_profile_sensor_data
            )
            self.get_logger().info("semantic image watched: drawing")
        elif not watched and self.image_sub is not None:
            self.destroy_subscription(self.image_sub)
            self.image_sub = None
            self.images.clear()
            self.get_logger().info("semantic image not watched: stopped")

    def on_info(self, msg: CameraInfo) -> None:
        """Intrinsics, distortion and image size for the reproduction."""
        k = msg.k
        self.geometry = BoreCamera(
            width=int(msg.width),
            height=int(msg.height),
            f_px=float(k[0]),
            cx=float(k[2]),
            cy=float(k[5]),
            dist=np.asarray(msg.d, dtype=float) if len(msg.d) else None,
            source="camera_info",
        )
        self.cam_model = CameraModel(
            CameraParams(
                width_px=int(msg.width),
                height_px=int(msg.height),
                fx=float(k[0]),
                fy=float(k[4]),
                cx=float(k[2]),
                cy=float(k[5]),
            )
        )

    def on_status(self, msg: TrackStatus) -> None:
        """Track state for the text line."""
        self.track = TRACK_NAMES.get(msg.state, str(msg.state))

    @staticmethod
    def _remember(store: collections.OrderedDict, key: tuple[int, int], value: object) -> None:
        store[key] = value
        while len(store) > 30:
            store.popitem(last=False)

    def on_image(self, msg: Image) -> None:
        """Hold the frame until its reprojection arrives."""
        if msg.encoding not in ("mono8", "8UC1"):
            self.get_logger().error(
                f"expected mono8, got {msg.encoding}", throttle_duration_sec=5.0
            )
            return
        self._remember(self.images, _key(msg.header.stamp), msg)

    def on_obs(self, msg: BeaconObservation) -> None:
        """Hold the detections for their frame."""
        self._remember(self.observations, _key(msg.header.stamp), msg)

    def on_reprojection(self, msg: RoverReprojection) -> None:
        """Draw the reproduction/residual for this stamp, and the semantic frame if held."""
        key = _key(msg.header.stamp)
        self._remember(self.reprojections, key, msg)
        need_repro = self.reproduction_pub.get_subscription_count() > 0
        need_resid = self.residual_pub.get_subscription_count() > 0 and key in self.images
        if need_repro or need_resid:
            self.reproduce(msg, raw_msg=self.images.get(key) if need_resid else None)
        if key in self.images:
            self.draw_semantic(key)

    def reproduce(self, msg: RoverReprojection, raw_msg: Image | None = None) -> None:
        """Publish the CameraModel reproduction (and optional residual) at the post-update 3D pose."""
        if self.cam_model is None:
            return
        try:
            cam = self.tf.lookup_transform(
                self.map, msg.header.frame_id, Time.from_msg(msg.header.stamp)
            )
        except TransformException as e:
            self.get_logger().error(
                f"no camera pose for the reproduction: {e}", throttle_duration_sec=5.0
            )
            return
        r, t = cam.transform.rotation, cam.transform.translation
        R_mc = quat_to_matrix(r.x, r.y, r.z, r.w)
        t_mc = np.array([t.x, t.y, t.z], dtype=float)
        R_wr = Rotation.from_euler("xyz", [msg.roll_rad, msg.pitch_rad, msg.yaw_rad]).as_matrix()
        pts_w = self.layout @ R_wr.T + np.array([msg.x_m, msg.y_m, msg.z_m], dtype=float)
        pts_cam = (pts_w - t_mc) @ R_mc
        image = self.cam_model.project_image(
            pts_cam,
            beacon=self.beacon,
            led_radius_m=self.led_radius_m,
        )
        if self.reproduction_pub.get_subscription_count() > 0:
            out = Image(header=msg.header, height=image.shape[0], width=image.shape[1])
            out.encoding = "mono8"
            out.step = image.shape[1]
            out.data = image.tobytes()
            self.reproduction_pub.publish(out)
        if raw_msg is not None and self.residual_pub.get_subscription_count() > 0:
            raw = np.frombuffer(raw_msg.data, dtype=np.uint8).reshape(raw_msg.height, raw_msg.step)[
                :, : raw_msg.width
            ]
            resid = np.abs(raw.astype(np.int16) - image.astype(np.int16)).astype(np.uint8)
            rout = Image(header=msg.header, height=resid.shape[0], width=resid.shape[1])
            rout.encoding = "mono8"
            rout.step = resid.shape[1]
            rout.data = resid.tobytes()
            self.residual_pub.publish(rout)

    def flush(self) -> None:
        """Draw frames that waited ``wait_s`` without a reprojection (estimate not running)."""
        if not self.images:
            return
        newest = max(sec * 10**9 + nsec for sec, nsec in self.images)
        for key in [k for k in self.images if newest - (k[0] * 10**9 + k[1]) > self.wait_ns]:
            self.draw_semantic(key)

    def draw_semantic(self, key: tuple[int, int]) -> None:
        """Publish one semantic frame and forget it."""
        msg = self.images.pop(key)
        if self.geometry is None:
            return
        gray = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)[:, : msg.width]
        obs = self.observations.get(key)
        reprojection = self.reprojections.get(key)
        drawn = draw_bore_semantic(
            gray,
            blobs_px=_xy(obs.centroids_px) if obs is not None else np.zeros((0, 2)),
            blob_led_ids=list(obs.led_ids) if obs is not None else None,
            reprojection=to_frame(reprojection) if reprojection is not None else None,
            f_px=self.geometry.f_px,
            led_radius_m=self.led_radius_m,
            status=self.track,
        )
        out = Image(header=msg.header, height=msg.height, width=msg.width, encoding="bgr8")
        out.step = 3 * msg.width
        out.data = drawn.tobytes()
        self.semantic_pub.publish(out)


def main() -> None:
    """Run the bore debug views until interrupted."""
    rclpy.init()
    node = BoreDebugView()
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
