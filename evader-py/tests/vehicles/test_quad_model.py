"""Unit tests for the analytical Quad vehicle model."""

from __future__ import annotations

import numpy as np

from evader_py.vehicles import (
    QNU,
    QNX,
    QPITCH,
    QPX,
    QPY,
    QPZ,
    QROLL,
    QVX,
    QVY,
    QVZ,
    QYAW,
    Quad,
    QuadParams,
)


def test_quad_hover_equilibrium() -> None:
    """Verify hover equilibrium."""
    quad = Quad()
    x = np.zeros(QNX, dtype=float)
    x[QPZ] = 5.0
    u = np.zeros(QNU, dtype=float)
    dx = quad.dynamics(x, u)
    np.testing.assert_allclose(dx, 0.0, atol=1e-12)
    xn = quad.step(x, u, 0.02)
    np.testing.assert_allclose(xn, x, atol=1e-12)


def test_quad_tilt_cap_and_velocity_tracking() -> None:
    """Verify tilt cap and velocity tracking."""
    params = QuadParams(max_tilt_rad=0.25)
    quad = Quad(params)
    x = np.zeros(QNX, dtype=float)
    u = np.array([10.0, -10.0, 1.5, 0.5], dtype=float)

    for _ in range(100):
        x = quad.step(x, u, 0.02)

    assert abs(x[QROLL]) <= params.max_tilt_rad + 1e-6
    assert abs(x[QPITCH]) <= params.max_tilt_rad + 1e-6
    assert x[QVX] > 0.0
    assert x[QVY] < 0.0
    assert x[QVZ] > 0.0
    assert x[QPX] > 0.0
    assert x[QPY] < 0.0
    assert x[QYAW] != 0.0


def test_quad_camera_pose_mount() -> None:
    """Verify camera pose mount transform."""
    params = QuadParams(
        cam_offset_body_m=(0.0, 0.0, -0.05),
        cam_rpy_body_rad=(0.0, -np.pi / 2, 0.0),
    )
    quad = Quad(params)
    x = np.zeros(QNX, dtype=float)
    x[QPX], x[QPY], x[QPZ] = 1.0, 2.0, 5.0
    R_wc, t_wc = quad.camera_pose(x)

    assert R_wc.shape == (3, 3)
    np.testing.assert_allclose(R_wc @ R_wc.T, np.eye(3), atol=1e-12)
    np.testing.assert_allclose(t_wc, np.array([1.0, 2.0, 4.95]), atol=1e-12)
