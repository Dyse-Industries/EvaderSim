"""The detector pose placed in the map."""

from __future__ import annotations

import numpy as np

from evader_py.estimation.beacon_detector import body_in_map, quat_xyzw


def test_identity_leaves_the_body_where_it_is() -> None:
    """A body at the camera, and the camera at the map origin, is the identity."""
    eye = np.eye(3)
    points = np.array([[0.2, 0.0, 0.0], [0.0, 0.1, 0.05]])
    origin, rotation, placed = body_in_map(eye, np.zeros(3), eye, np.zeros(3), points)
    assert np.allclose(origin, 0.0)
    assert np.allclose(rotation, eye)
    assert np.allclose(placed, points)


def test_camera_translation_and_body_yaw() -> None:
    """Yaw in the camera, then the camera's translation, both land in the map."""
    yaw = np.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])
    origin, rotation, placed = body_in_map(
        yaw,
        np.array([0.0, 0.0, 5.0]),
        np.eye(3),
        np.array([1.0, 2.0, 3.0]),
        np.array([[1.0, 0.0, 0.0]]),
    )
    assert np.allclose(origin, [1.0, 2.0, 8.0])
    assert np.allclose(rotation, yaw)
    assert np.allclose(placed, [[1.0, 3.0, 8.0]])
    assert np.allclose(quat_xyzw(rotation)[3], np.cos(np.pi / 4))
