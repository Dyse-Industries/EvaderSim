"""Tests for the FPV crop on the detector's beacon region."""

import math
from types import SimpleNamespace

import numpy as np
import pytest

from evader_operator.fpv import OdomRates, center_crop, crop_view_px
from evader_py.estimation.camera_attitude import rpy_to_R

F_PX, WIDTH, HEIGHT = 500.0, 640, 360


def test_region_sets_center_and_size() -> None:
    """The region's midpoint is the crop centre and its larger side sets the crop size."""
    view = crop_view_px((0.0, -0.09, 0.32, 0.09), None, F_PX, WIDTH, HEIGHT)
    assert view is not None
    center, frac = view
    assert center == pytest.approx((319.5 + 80.0, 179.5))
    assert frac == pytest.approx(0.25)


def test_region_follows_derotation() -> None:
    """The view holds every corner of the region after the frame is derotated."""
    crop = (0.05, -0.1, 0.25, 0.1)
    rotation = rpy_to_R(0.1, -0.15, 0.0)
    view = crop_view_px(crop, rotation, F_PX, WIDTH, HEIGHT)
    assert view is not None
    (cu, cv), frac = view
    for x in crop[::2]:
        for y in crop[1::2]:
            ray = rotation @ np.array([x, y, 1.0])
            u, v = F_PX * ray[:2] / ray[2] + np.array([319.5, 179.5])
            assert abs(u - cu) <= 0.5 * frac * WIDTH + 1e-6
            assert abs(v - cv) <= 0.5 * frac * HEIGHT + 1e-6


def test_region_behind_camera_is_rejected() -> None:
    """A region rotated behind the image plane gives no view."""
    assert crop_view_px((0, 0, 1, 1), np.diag([1.0, -1.0, -1.0]), F_PX, WIDTH, HEIGHT) is None


def test_crop_size_changes_the_view() -> None:
    """A smaller region magnifies the same mark more."""
    img = np.zeros((HEIGHT, WIDTH, 3), np.uint8)
    img[170:190, 310:330] = 255
    small = center_crop(img, (319.5, 179.5), 0.25)
    large = center_crop(img, (319.5, 179.5), 0.75)
    assert small.shape == large.shape == img.shape
    assert np.count_nonzero(small) > 4 * np.count_nonzero(large)


def test_odom_velocity_is_rotated_into_enu() -> None:
    """A vehicle heading north at 2 m/s forward has ENU velocity (0, 2)."""
    msg = SimpleNamespace(
        pose=SimpleNamespace(
            pose=SimpleNamespace(
                position=SimpleNamespace(x=0.0, y=0.0, z=0.0),
                orientation=SimpleNamespace(
                    x=0.0, y=0.0, z=math.sin(math.pi / 4), w=math.cos(math.pi / 4)
                ),
            )
        ),
        twist=SimpleNamespace(twist=SimpleNamespace(linear=SimpleNamespace(x=2.0, y=0.0, z=0.0))),
    )
    rates = OdomRates()
    rates.on_odom("rover", msg)
    np.testing.assert_allclose(rates.vel["rover"], (0.0, 2.0), atol=1e-12)
