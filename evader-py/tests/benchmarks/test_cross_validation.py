"""Our math against the library equivalent: same answer, then the time of each."""

from typing import Any

import cv2
import numpy as np
import pytest
from scipy import ndimage
from scipy.optimize import approx_fprime, lsq_linear
from scipy.spatial.transform import Rotation

from evader_py.estimation.camera_attitude import _quat_to_rpy
from evader_py.guidance.ilqr import _solve_box_qp_2d
from evader_py.perception.beacon_detector import quat_to_matrix, quat_xyzw
from evader_py.perception.solvers import detect_led_centroids
from evader_py.vehicles.rover import NX, Rover
from evader_py.vehicles.rover_dynamics import _batch_linearize, _rk4_step, _vec_rk4_step

RPY = (0.2, -0.3, 1.1)
ROT = Rotation.from_euler("xyz", RPY)
QUAT, MATRIX = ROT.as_quat(), ROT.as_matrix()

ROVER, DT = Rover(), 0.1
X = np.array([0.0, 0.0, 0.0, 0.0, 0.05, 0.4, 1.5, 0.1, 0.0])
U = np.array([0.6, 0.7])
XS, US = np.tile(X, (21, 1)), np.tile(U, (20, 1))

H, G = np.array([[2.0, 0.3], [0.3, 1.0]]), np.array([-3.0, 0.4])
LO, HI = np.array([-0.5, -1.0]), np.array([0.6, 1.0])
CHOL = np.linalg.cholesky(H).T

IMAGE = np.zeros((800, 1280), np.uint8)
for center in ((300, 200), (330, 210), (310, 240), (350, 250)):
    cv2.circle(IMAGE, center, 4, 220, -1)


def _scipy_jacobian() -> np.ndarray:
    """Finite-difference ``Rover.step`` Jacobian with ``scipy.optimize.approx_fprime``."""
    return approx_fprime(np.r_[X, U], lambda z: ROVER.step(z[:NX], z[NX:], DT), 1e-6)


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
    "rover step": (lambda: _rk4_step(ROVER, X, U, DT), lambda: ROVER.step(X, U, DT), 1e-4),
    "rover step, 20 states": (
        lambda: _vec_rk4_step(ROVER, XS[:20], US, 0.01),
        lambda: [ROVER.step(x, u, 0.01) for x, u in zip(XS[:20], US, strict=True)],
        1e-4,
    ),
    "planner jacobian": (
        lambda: np.hstack([m[0] for m in _batch_linearize(ROVER, XS[:2], US[:1], DT)]),
        _scipy_jacobian,
        5e-3,
    ),
    "box qp": (
        lambda: _solve_box_qp_2d(H, G, np.zeros((2, NX)), LO, HI)[0],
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
