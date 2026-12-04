"""Pinhole and frame conventions (evader_py.geometry)."""

import math

import numpy as np

from evader_py.geometry import body_rotation, project_points, sdf_rotation

INTRINSICS = np.array([[100.0, 0.0, 50.0], [0.0, 100.0, 40.0], [0.0, 0.0, 1.0]])


def test_pinhole() -> None:
    """An on-axis point is the principal point and an off-axis point scales by f/Z."""
    on_axis = project_points(np.array([[0.0, 0.0, 5.0]]), INTRINSICS)
    assert np.allclose(on_axis, [[50.0, 40.0]]), "an on-axis point is not the principal point"
    off_axis = project_points(np.array([[1.0, 0.0, 10.0]]), INTRINSICS)
    assert np.allclose(off_axis, [[60.0, 40.0]]), "pinhole scale"


def test_distortion() -> None:
    """A zero distortion polynomial is a no-op and negative k1 pulls the pixel inward."""
    point = np.array([[1.0, 0.0, 10.0]])
    plain = project_points(point, INTRINSICS)
    assert np.allclose(project_points(point, INTRINSICS, np.zeros(4)), plain), (
        "a zero distortion polynomial changed the pixel"
    )
    distorted = project_points(point, INTRINSICS, np.array([-0.2, 0.0, 0.0, 0.0]))
    assert distorted[0, 0] < plain[0, 0], "negative k1 did not pull the pixel inward"


def test_rotation_conventions() -> None:
    """SDF pitch points link +X down and positive body pitch raises the nose."""
    look = sdf_rotation(0.0, math.pi / 2.0, 0.0) @ np.array([1.0, 0.0, 0.0])
    assert np.allclose(look, [0.0, 0.0, -1.0], atol=1e-12), (
        "SDF +90° pitch does not point link +X down"
    )
    nose = body_rotation(0.0, 0.2, 0.0) @ np.array([1.0, 0.0, 0.0])
    assert nose[2] > 0.0, "positive body pitch does not raise the nose"


def test_rodrigues_inverse_near_180_degrees() -> None:
    """Round trip at and next to 180°, where the skew part of R vanishes."""
    import math

    from evader_py.geometry import rodrigues, rodrigues_inverse

    rng = np.random.default_rng(1)
    for angle in (math.pi, math.pi - 1e-6, math.pi - 1e-3, math.pi - 0.05):
        for _ in range(20):
            axis = rng.normal(size=3)
            axis /= np.linalg.norm(axis)
            rotation = rodrigues(axis * angle)
            assert np.allclose(rodrigues(rodrigues_inverse(rotation)), rotation, atol=1e-6), (
                f"rodrigues_inverse does not round-trip at {angle:.6f} rad"
            )
