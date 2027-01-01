"""Our math against the library equivalent: same answer, then the time of each."""

from typing import Any

import cv2
import numpy as np
import pytest
from scipy import ndimage
from scipy.optimize import lsq_linear
from scipy.spatial.transform import Rotation

from evader_py.estimation.camera_attitude import _quat_to_rpy
from evader_py.guidance.local_solver import solve_box_qp
from evader_py.perception.beacon_detector import quat_to_matrix, quat_xyzw
from evader_py.perception.solvers import detect_led_centroids

RPY = (0.2, -0.3, 1.1)
ROT = Rotation.from_euler("xyz", RPY)
QUAT, MATRIX = ROT.as_quat(), ROT.as_matrix()

H, G = np.array([[2.0, 0.3], [0.3, 1.0]]), np.array([-3.0, 0.4])
LO, HI = np.array([-0.5, -1.0]), np.array([0.6, 1.0])
CHOL = np.linalg.cholesky(H).T

IMAGE = np.zeros((800, 1280), np.uint8)
for center in ((300, 200), (330, 210), (310, 240), (350, 250)):
    cv2.circle(IMAGE, center, 4, 220, -1)


def _scipy_centroids() -> np.ndarray:
    """Detect connected-component intensity centroids with ``scipy.ndimage``."""
    labels, n = ndimage.label(IMAGE >= 120, np.ones((3, 3)))
    return np.array(ndimage.center_of_mass(IMAGE, labels, range(1, n + 1)))[:, ::-1]


# name: (ours, library, largest allowed difference)
CASES = {
    "quat to matrix": (
        lambda: quat_to_matrix(*QUAT),
        lambda: Rotation.from_quat(QUAT).as_matrix(),
        1e-12,
    ),
    "matrix to quat": (
        lambda: quat_xyzw(MATRIX),
        lambda: Rotation.from_matrix(MATRIX).as_quat(canonical=True),
        1e-12,
    ),
    "quat to rpy": (
        lambda: _quat_to_rpy(*QUAT),
        lambda: Rotation.from_quat(QUAT).as_euler("xyz"),
        1e-12,
    ),
    "box qp": (
        lambda: solve_box_qp(H, G, LO, HI)[0],
        lambda: lsq_linear(CHOL, -np.linalg.solve(CHOL.T, G), (LO, HI), method="bvls").x,
        1e-9,
    ),
    "led centroids": (lambda: detect_led_centroids(IMAGE), _scipy_centroids, 1e-9),
}


@pytest.mark.parametrize("name", CASES)
def test_same_answer(name: str) -> None:
    """Ours and the library agree within the case's tolerance."""
    ours, library, tol = CASES[name]
    np.testing.assert_allclose(ours(), library(), rtol=0, atol=tol)


@pytest.mark.parametrize(
    "axis", [(1, 0, 0), (0, 1, 0), (0, 0, 1), (0.6, -0.8, 0), (0.36, 0.48, -0.8)]
)
@pytest.mark.parametrize("short_of_pi", [0.0, 1e-9, 1e-3])
def test_quaternions_near_half_turn(axis: tuple[float, float, float], short_of_pi: float) -> None:
    """Near 180 degrees the quaternion matches scipy up to sign and converts back."""
    rot = Rotation.from_rotvec((np.pi - short_of_pi) * np.array(axis))
    quat = np.array(quat_xyzw(rot.as_matrix()))
    assert abs(quat @ rot.as_quat()) == pytest.approx(1.0, abs=1e-12)
    np.testing.assert_allclose(quat_to_matrix(*quat), rot.as_matrix(), atol=1e-12)


def test_quaternions_stay_finite_without_a_rotation() -> None:
    """A zero matrix or zero quaternion, as in an unset message, gives no NaN."""
    assert np.linalg.norm(quat_xyzw(np.zeros((3, 3)))) == pytest.approx(1.0)
    np.testing.assert_array_equal(quat_to_matrix(0.0, 0.0, 0.0, 0.0), np.eye(3))


@pytest.mark.parametrize("side", ["ours", "library"])
@pytest.mark.parametrize("name", CASES)
def test_speed(benchmark: Any, name: str, side: str) -> None:
    """Time one side of the case."""
    benchmark.group = name
    benchmark(CASES[name][side == "library"])
