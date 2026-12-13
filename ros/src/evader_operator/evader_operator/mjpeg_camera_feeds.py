"""Downward FPV frames from ROS, re-encoded as JPEG for the page.

The bridge serves that one view as ``/camera/fpv.mjpg``. The subscription starts
on the first request.
"""

from __future__ import annotations

import threading
from typing import Any

from . import operator_logger as log

# The page's only picture: attitude-stabilized, LED-centered downward FPV.
CAMERAS = {"fpv": "/uav/fpv/bore_rgb"}
JPEG_QUALITY = 80


class CameraFeed:
    """Latest JPEG frame of one ROS image topic."""

    def __init__(self, node: Any, topic: str) -> None:
        """Subscribe to one Image topic and keep its latest JPEG."""
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import Image

        self.topic = topic
        self.jpeg: bytes | None = None
        self.count = 0
        self.changed = threading.Condition()
        node.create_subscription(Image, topic, self._on_image, qos_profile_sensor_data)
        log.info("camera %s subscribed", topic)

    def _on_image(self, msg: Any) -> None:
        import cv2
        import numpy as np

        encoding = (msg.encoding or "").lower()
        buf = np.frombuffer(msg.data, dtype=np.uint8)
        if encoding in ("mono8", "8uc1"):
            img = buf.reshape(msg.height, msg.width)
        elif encoding in ("rgb8", "8uc3"):
            img = cv2.cvtColor(buf.reshape(msg.height, msg.width, 3), cv2.COLOR_RGB2BGR)
        elif encoding in ("bgr8",):
            img = buf.reshape(msg.height, msg.width, 3)
        else:
            # Gazebo bridge often leaves encoding empty for RGB.
            if msg.step >= msg.width * 3:
                img = cv2.cvtColor(buf.reshape(msg.height, msg.width, 3), cv2.COLOR_RGB2BGR)
            else:
                img = buf.reshape(msg.height, msg.width)
        ok, enc = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY])
        if ok:
            with self.changed:
                self.jpeg = enc.tobytes()
                self.count += 1
                self.changed.notify_all()

    def wait_next(self, last_count: int, timeout: float) -> tuple[int, bytes | None]:
        """Wait for a newer frame, or return the current one when the wait runs out."""
        with self.changed:
            self.changed.wait_for(lambda: self.count != last_count, timeout)
            return self.count, self.jpeg


class Cameras:
    """Lazily created feeds from a shared rclpy node."""

    def __init__(self, node: Any, topics: dict[str, str] | None = None) -> None:
        """Bind to a ROS node; ``topics`` overrides the default name→topic map."""
        self.node = node
        self.topics = dict(topics or CAMERAS)
        self.feeds: dict[str, CameraFeed] = {}

    def feed(self, name: str) -> CameraFeed | None:
        """Return the named camera, creating the subscription on the first request."""
        if self.node is None or name not in self.topics:
            return None
        if name not in self.feeds:
            self.feeds[name] = CameraFeed(self.node, self.topics[name])
        return self.feeds[name]
