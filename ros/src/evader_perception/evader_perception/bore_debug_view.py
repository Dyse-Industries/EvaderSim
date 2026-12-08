#!/usr/bin/env python
"""Bore debug view: the bore IR frame with what the detector found and what the estimate predicts.

Publishes ``/uav/bore_ir/debug_image`` (bgr8) for rqt, Foxglove or RViz. On each frame it draws
the detector's blobs (coloured by LED id), the LED disks the rover estimate says the camera
should see, and the residual of each pair the estimator's update used
(``evader_py.estimation.reprojection.draw_bore_debug``).

It subscribes to the camera only while something subscribes to the debug image, so it costs
nothing in flight when nobody is watching. A frame is drawn when the estimator's reprojection
for its stamp arrives, or after ``wait_s`` with the detections alone.
"""

from __future__ import annotations

import collections

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.subscription import Subscription
from sensor_msgs.msg import CameraInfo, Image

from evader_interfaces.msg import BeaconObservation, RoverReprojection, TrackStatus
from evader_py.estimation.reprojection import FrameReprojection, draw_bore_debug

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
    """Draws the bore debug image while something subscribes to it."""

    def __init__(self) -> None:
        """Declare parameters and publishers; the camera subscription starts on demand."""
        super().__init__("bore_debug_view")
        self.declare_parameter("image_topic", "/uav/bore_ir/image_raw")
        self.declare_parameter("camera_info_topic", "/uav/bore_ir/camera_info")
        # LED disk radius for the predicted rings. Same value as the disk radius in
        # evader_description/urdf/rover.urdf.xacro (a sim stand-in, not a measured lamp).
        self.declare_parameter("led_radius_m", 0.035)
        # How long a frame waits for the estimator's reprojection before it is drawn without it.
        self.declare_parameter("wait_s", 0.3)
        p = lambda n: self.get_parameter(n).value  # noqa: E731
        self.image_topic = p("image_topic")
        self.led_radius_m = float(p("led_radius_m"))
        self.wait_ns = int(float(p("wait_s")) * 1e9)
        self.pub = self.create_publisher(Image, "/uav/bore_ir/debug_image", 2)
        self.create_subscription(CameraInfo, p("camera_info_topic"), self.on_info, 10)
        self.create_subscription(BeaconObservation, "/uav/beacon/observation", self.on_obs, 10)
        self.create_subscription(
            RoverReprojection, "/ugv/ugv_estimator/reprojection", self.on_reprojection, 10
        )
        self.create_subscription(TrackStatus, "/ugv/track_status", self.on_status, 10)
        self.f_px = None
        self.track = "NO TRACK"
        self.image_sub: Subscription | None = None
        self.images: collections.OrderedDict = collections.OrderedDict()
        self.observations: collections.OrderedDict = collections.OrderedDict()
        self.reprojections: collections.OrderedDict = collections.OrderedDict()
        self.create_timer(1.0, self.follow_subscribers)
        self.create_timer(0.1, self.flush)

    def follow_subscribers(self) -> None:
        """Subscribe to the camera only while the debug image has a subscriber."""
        watched = self.pub.get_subscription_count() > 0
        if watched and self.image_sub is None:
            self.image_sub = self.create_subscription(
                Image, self.image_topic, self.on_image, qos_profile_sensor_data
            )
            self.get_logger().info("debug image watched: drawing")
        elif not watched and self.image_sub is not None:
            self.destroy_subscription(self.image_sub)
            self.image_sub = None
            self.images.clear()
            self.get_logger().info("debug image not watched: stopped")

    def on_info(self, msg: CameraInfo) -> None:
        """Focal length for the predicted disk size."""
        self.f_px = float(msg.k[0])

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
        """Draw the frame this reprojection belongs to, if it is held."""
        key = _key(msg.header.stamp)
        self._remember(self.reprojections, key, msg)
        if key in self.images:
            self.draw(key)

    def flush(self) -> None:
        """Draw frames that waited ``wait_s`` without a reprojection (estimate not running)."""
        if not self.images:
            return
        newest = max(sec * 10**9 + nsec for sec, nsec in self.images)
        for key in [k for k in self.images if newest - (k[0] * 10**9 + k[1]) > self.wait_ns]:
            self.draw(key)

    def draw(self, key: tuple[int, int]) -> None:
        """Publish one debug frame and forget it."""
        msg = self.images.pop(key)
        if self.f_px is None:
            return
        gray = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)[:, : msg.width]
        obs = self.observations.get(key)
        reprojection = self.reprojections.get(key)
        drawn = draw_bore_debug(
            gray,
            blobs_px=_xy(obs.centroids_px) if obs is not None else np.zeros((0, 2)),
            blob_led_ids=list(obs.led_ids) if obs is not None else None,
            reprojection=to_frame(reprojection) if reprojection is not None else None,
            f_px=self.f_px,
            led_radius_m=self.led_radius_m,
            status=self.track,
        )
        out = Image(header=msg.header, height=msg.height, width=msg.width, encoding="bgr8")
        out.step = 3 * msg.width
        out.data = drawn.tobytes()
        self.pub.publish(out)


def main() -> None:
    """Run the bore debug view until interrupted."""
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
