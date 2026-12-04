"""Drone camera frames from Gazebo, re-encoded as JPEG for the control page.

The bridge serves each camera as an MJPEG stream (/camera/<name>.mjpg). A camera
is subscribed on the first request; Gazebo renders a camera only while
something subscribes, so unwatched cameras cost nothing.
"""

from __future__ import annotations

import logging
import threading
from typing import Any

log = logging.getLogger("evader_web_ui")

# Driver-view streams: selectable FPV implementations and the Gazebo sim camera.
DRIVER_CAMERAS = {
    "fpv_bore": "/fpv/bore_rgb",
    "fpv_mux": "/fpv/mux_rgb",
    "gazebo_sim": "/simcam/image",
}

# Raw quad cameras shown in the optional windows below the driver view.
RAW_CAMERAS = {
    "bore_rgb": "/borecam_rgb/image",
    "bore_ir": "/downcam/image",
    "forward_rgb": "/fwdcam_rgb/image",
    "forward_ir": "/fwdcam_ir/image",
}

# All streamable names for /camera/<name>.mjpg.
CAMERAS = {**DRIVER_CAMERAS, **RAW_CAMERAS}

JPEG_QUALITY = 80


class CameraFeed:
    """Latest JPEG frame of one Gazebo camera topic."""

    def __init__(self, node: Any, topic: str) -> None:
        """Subscribe to one Gazebo image topic and keep its latest JPEG."""
        self.topic = topic
        self.jpeg: bytes | None = None
        self.count = 0
        self.changed = threading.Condition()
        from gz.msgs10.image_pb2 import Image

        if not node.subscribe(Image, topic, self._on_image):
            raise RuntimeError(f"cannot subscribe to {topic}")
        log.info("camera %s subscribed", topic)

    def _on_image(self, msg: Any) -> None:
        import cv2
        import numpy as np

        buf = np.frombuffer(msg.data, dtype=np.uint8)
        if msg.pixel_format_type == 1:  # L_INT8 (mono IR)
            img = buf.reshape(msg.height, msg.width)
        else:  # RGB_INT8
            img = cv2.cvtColor(buf.reshape(msg.height, msg.width, 3), cv2.COLOR_RGB2BGR)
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
    """Lazily created feeds; None when the Gazebo Python bindings are missing."""

    def __init__(self) -> None:
        """Open a Gazebo node, or leave the feeds empty when the bindings are missing."""
        self.feeds: dict[str, CameraFeed] = {}
        self.node = None
        try:
            from gz.transport13 import Node

            self.node = Node()
        except ImportError:
            log.warning("gz.transport13 not available; camera streams disabled")

    def feed(self, name: str) -> CameraFeed | None:
        """Return the named camera, creating the subscription on the first request."""
        if self.node is None or name not in CAMERAS:
            return None
        if name not in self.feeds:
            self.feeds[name] = CameraFeed(self.node, CAMERAS[name])
        return self.feeds[name]
