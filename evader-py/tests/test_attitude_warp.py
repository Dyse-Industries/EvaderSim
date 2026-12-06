"""Attitude derotation: identity and lean recovery."""

from __future__ import annotations

import math

import numpy as np
import pytest

from evader_py.estimation.attitude_warp import (
    attitude_warp,
    correction_from_base,
    rpy_to_R,
    stabilized_mount_R,
)
from evader_py.estimation.stabilizer import warp_centroids
from evader_py.geom.pinhole_frames import optical_mount

MOUNT = optical_mount(0.0, math.pi / 2.0, 0.0)


def test_identity_corr_when_level() -> None:
    """Level base + mount yields identity correction."""
    R_base = rpy_to_R(0.0, 0.0, 0.4)
    R_corr, R_ref, smooth = correction_from_base(R_base, MOUNT, ref="nadir")
    assert smooth is None
    assert np.allclose(R_corr, np.eye(3), atol=1e-9)
    assert np.allclose(stabilized_mount_R(R_base, R_ref), MOUNT, atol=1e-9)


def test_attitude_warp_identity_is_noop() -> None:
    """Identity R_corr returns the same array object path (unchanged pixels)."""
    img = np.arange(20 * 30, dtype=np.uint8).reshape(20, 30)
    out = attitude_warp(img, np.eye(3), 40.0, 40.0, 14.5, 9.5)
    assert out is img or np.array_equal(out, img)


def test_warp_undoes_known_roll() -> None:
    """A bright point shifted by lean moves back toward the principal point after warp."""
    h, w = 80, 120
    fx = fy = 100.0
    cx, cy = 0.5 * (w - 1), 0.5 * (h - 1)
    R_base = rpy_to_R(math.radians(10.0), 0.0, 0.0)
    R_corr, _, _ = correction_from_base(R_base, MOUNT, ref="nadir")
    nadir = np.zeros((h, w), dtype=np.uint8)
    ui, vi = round(cx), round(cy)
    nadir[vi, ui] = 255
    k = np.array([[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]])
    import cv2

    leaned = cv2.warpPerspective(
        nadir, k @ R_corr.T @ np.linalg.inv(k), (w, h), flags=cv2.INTER_NEAREST
    )
    recovered = attitude_warp(leaned, R_corr, fx, fy, cx, cy)
    v, u = np.unravel_index(int(np.argmax(recovered)), recovered.shape)
    assert abs(u - ui) <= 1
    assert abs(v - vi) <= 1


def test_smooth_ref_tracks_cam() -> None:
    """Smooth reference updates and starts at the first sample."""
    R0 = rpy_to_R(0.0, 0.0, 0.0)
    R1 = rpy_to_R(math.radians(5.0), 0.0, 0.0)
    c0, _, s0 = correction_from_base(R0, MOUNT, ref="smooth", smooth_alpha=0.5)
    assert s0 is not None
    assert np.allclose(c0, np.eye(3), atol=1e-9)
    c1, ref1, s1 = correction_from_base(R1, MOUNT, ref="smooth", R_smooth=s0, smooth_alpha=0.5)
    assert s1 is not None
    full, _, _ = correction_from_base(R1, MOUNT, ref="nadir")
    assert float(np.linalg.norm(c1 - np.eye(3))) < float(np.linalg.norm(full - np.eye(3)))
    assert ref1 is s1


def test_unknown_ref_raises() -> None:
    """Unknown ref raises."""
    with pytest.raises(ValueError, match="unknown attitude ref"):
        correction_from_base(np.eye(3), MOUNT, ref="gimbal")


def test_warp_centroids_accepts_ndarray() -> None:
    """ugv_estimator passes an (N, 2) ndarray; empty check must not use truthiness."""
    pts = np.array([[10.0, 20.0], [30.0, 40.0]], dtype=float)
    assert warp_centroids(pts, np.eye(3), 100.0, 100.0, 50.0, 50.0) == [
        [10.0, 20.0],
        [30.0, 40.0],
    ]
    assert warp_centroids(np.zeros((0, 2)), np.eye(3), 100.0, 100.0, 50.0, 50.0) == []
