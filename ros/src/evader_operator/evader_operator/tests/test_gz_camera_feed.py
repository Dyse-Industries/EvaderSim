"""Tests for direct Gazebo image decoding."""

from types import SimpleNamespace

from evader_operator.gz_camera_feed import decode_gz_image


def test_decode_rgb_pixel_format() -> None:
    """RGB_INT8 (enum 3) decodes to rgb8."""
    raw = bytes(range(12))
    msg = SimpleNamespace(width=2, height=2, step=6, pixel_format_type=3, data=raw)
    frame = decode_gz_image(msg)
    assert frame.width == 2
    assert frame.height == 2
    assert frame.step == 6
    assert frame.encoding == "rgb8"
    assert frame.data == raw


def test_decode_fallback_by_step() -> None:
    """Unknown pixel_format_type falls back to step vs width * 3."""
    msg_rgb = SimpleNamespace(width=2, height=1, step=6, pixel_format_type=0, data=b"\x00" * 6)
    msg_mono = SimpleNamespace(width=2, height=1, step=2, pixel_format_type=0, data=b"\x00" * 2)
    assert decode_gz_image(msg_rgb).encoding == "rgb8"
    assert decode_gz_image(msg_mono).encoding == "mono8"
