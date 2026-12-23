"""Direct Gazebo transport camera subscription for sim-only FPV.

Bypasses ``ros_gz_bridge`` and Fast DDS UDPv4 fragmentation by reading
``gz.msgs.Image`` directly from Gazebo transport.
"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass, field
from typing import Any

# Common gz.msgs.Image.PixelFormatType enum values (protobuf).
_PIXEL_FORMAT_ENCODING = {
    1: "mono8",  # L_INT8
    3: "rgb8",  # RGB_INT8
    4: "rgba8",  # RGBA_INT8
    5: "bgra8",  # BGRA_INT8
    7: "rgb16",  # RGB_INT16
    8: "mono16",  # L_INT16
    9: "bgr8",  # BGR_INT8
}


@dataclass
class _StubHeader:
    """Minimal header carrying an optional timestamp for ``fpv._encode``."""

    stamp: Any = None
    frame_id: str = ""


@dataclass
class GzImageFrame:
    """ROS-Image-compatible view of a decoded ``gz.msgs.Image``."""

    width: int
    height: int
    step: int
    encoding: str
    data: bytes
    header: _StubHeader = field(default_factory=_StubHeader)


def decode_gz_image(msg: Any) -> GzImageFrame:
    """Convert a ``gz.msgs.Image`` message to a ``GzImageFrame``."""
    width = int(msg.width)
    height = int(msg.height)
    step = int(msg.step)
    fmt = int(getattr(msg, "pixel_format_type", 0))
    encoding = _PIXEL_FORMAT_ENCODING.get(fmt, "")
    if not encoding:
        encoding = "rgb8" if step >= width * 3 else "mono8"
    return GzImageFrame(
        width=width,
        height=height,
        step=step,
        encoding=encoding,
        data=bytes(msg.data),
    )


class GzCameraSubscriber:
    """Subscribe to one or more Gazebo image topics without ROS DDS."""

    def __init__(self) -> None:
        """Create a Gazebo transport node for image subscriptions."""
        from gz.msgs10.image_pb2 import Image as GzImage
        from gz.transport13 import Node as GzNode

        self._node = GzNode()
        self._msg_type = GzImage

    def subscribe(self, topic: str, callback: Callable[[GzImageFrame], None]) -> bool:
        """Register a callback for ``topic``; returns True on success."""

        def _on_msg(msg: Any) -> None:
            callback(decode_gz_image(msg))

        return bool(self._node.subscribe(self._msg_type, topic, _on_msg))
