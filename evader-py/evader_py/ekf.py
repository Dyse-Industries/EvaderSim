#!/usr/bin/env python
"""Discrete extended Kalman filter for the car.

The process is ``evader_py.process.Model``. A predict adds no process
noise. A pixel update uses the centroids that associate, with independent
centroid noise. A pose update uses one 6×6 measurement covariance. The
bring-up values are guesses. None of them is a measurement of this car.

The ROS node lives in ``evadersim_estimation``. This module does not import it.
"""

from __future__ import annotations

import warnings
from collections.abc import Sequence
from dataclasses import dataclass, replace

import numpy as np

from evader_py.geometry import CameraGeometry, numerical_jacobian, rodrigues, rodrigues_inverse
from evader_py.measurement import (
    NoMeasurement,
    PixelUpdate,
    associate,
    beacon_pose,
    pixel_measurement,
    pose_jacobian,
)
from evader_py.measurement import (
    _body_in_optical as beacon_rotation,
)
from evader_py.process import Model, State
from evader_py.record import Record

# Sizing-note centroid std used by the measurement notebook. Bring-up value.
BRINGUP_SIGMA_C_PX = 0.3
SIGMA_SOURCE = (
    "camera-localization-sizing.md via the measurement notebook; "
    "bring-up centroid std, tune on field and sim runs"
)
GUESS_SOURCE = "bring-up scale; tune on field and sim runs; not a measurement"

# Initial standard deviation of a calibration name. Not added on a predict.
_PRIOR_STD = {
    "dist_k1": 1e-5,
    "dist_k2": 1e-5,
    "dist_p1": 1e-5,
    "dist_p2": 1e-5,
    "dist_k3": 1e-5,
    "cam_sigma_px": 0.01,
    "gyro_bias_x": 1e-4,
    "gyro_bias_y": 1e-4,
    "gyro_bias_z": 1e-4,
    "accel_bias_x": 1e-3,
    "accel_bias_y": 1e-3,
    "accel_bias_z": 1e-3,
    "gyro_noise": 1e-4,
    "accel_noise": 1e-3,
}

# Process noise: white noise std per square-root second on these motion names, added on
# every predict as std² · dt. Small on purpose (Mr Scott, 2026-12-04: "only a little"), so the
# covariance does not collapse to a millimetre. Guesses, not a measurement of this car.
PROCESS_NOISE_STD = {
    "X": 0.02,  # m/√s
    "Y": 0.02,  # m/√s
    "phi": 0.02,  # rad/√s
    "v": 0.2,  # (m/s)/√s
}

# Detector pose, translation then Rodrigues, metres and radians.
_POSE_STD = np.array([0.05, 0.05, 0.05, 0.02, 0.02, 0.02])

# Retained calibration. Value, unit, meaning. Distortion starts unset.
CALIBRATION = (
    ("dist_k1", 0.0, "1", "OpenCV k1"),
    ("dist_k2", 0.0, "1", "OpenCV k2"),
    ("dist_p1", 0.0, "1", "OpenCV p1"),
    ("dist_p2", 0.0, "1", "OpenCV p2"),
    ("dist_k3", 0.0, "1", "OpenCV k3"),
    ("cam_sigma_px", BRINGUP_SIGMA_C_PX, "px", "centroid std"),
    ("gyro_bias_x", 0.0, "rad/s", "gyro bias"),
    ("gyro_bias_y", 0.0, "rad/s", "gyro bias"),
    ("gyro_bias_z", 0.0, "rad/s", "gyro bias"),
    ("accel_bias_x", 0.0, "m/s^2", "accelerometer bias"),
    ("accel_bias_y", 0.0, "m/s^2", "accelerometer bias"),
    ("accel_bias_z", 0.0, "m/s^2", "accelerometer bias"),
    ("gyro_noise", 1e-2, "rad/s", "gyro noise scale"),
    ("accel_noise", 1e-1, "m/s^2", "accelerometer noise scale"),
)
DISTORTION = ("dist_k1", "dist_k2", "dist_p1", "dist_p2", "dist_k3")


@dataclass(frozen=True)
class Estimate:
    """Filter state. The leading names are the process model's names."""

    names: tuple[str, ...]
    mean: np.ndarray
    covariance: np.ndarray

    def __post_init__(self) -> None:
        """Require a finite mean and covariance shaped to the names, and store them."""
        mean = np.asarray(self.mean, dtype=float).reshape(-1).copy()
        covariance = np.asarray(self.covariance, dtype=float).copy()
        if mean.size != len(self.names) or covariance.shape != (mean.size, mean.size):
            raise ValueError("mean and covariance must match the names")
        if not np.isfinite(mean).all() or not np.isfinite(covariance).all():
            raise ValueError("mean and covariance must be finite")
        object.__setattr__(self, "names", tuple(self.names))
        object.__setattr__(self, "mean", mean)
        object.__setattr__(self, "covariance", _sym(covariance))

    def index(self, name: str) -> int:
        """Index of one name in the state."""
        try:
            return self.names.index(name)
        except ValueError as exc:
            raise KeyError(name) from exc

    def get(self, name: str) -> float:
        """Mean of one name."""
        return float(self.mean[self.index(name)])


def pose_sensor_covariance() -> np.ndarray:
    """The one measurement covariance of the beacon pose, shape (6, 6).

    Additive white Gaussian noise on translation, then the Rodrigues vector.
    Diagonal. Status is ``guess``.
    """
    return np.diag(_POSE_STD**2)


def with_calibration(estimate: Estimate) -> Estimate:
    """Append the camera and IMU calibration names that are not already present."""
    extra = [row for row in CALIBRATION if row[0] not in estimate.names]
    if not extra:
        return estimate
    names = estimate.names + tuple(row[0] for row in extra)
    mean = np.concatenate([estimate.mean, [row[1] for row in extra]])
    covariance = np.zeros((len(names), len(names)))
    n = len(estimate.names)
    covariance[:n, :n] = estimate.covariance
    for i, row in enumerate(extra):
        covariance[n + i, n + i] = _PRIOR_STD[row[0]] ** 2
    return Estimate(names, mean, covariance)


def geometry_for(estimate: Estimate, geometry: CameraGeometry) -> CameraGeometry:
    """Use the state's distortion coefficients when all five names are present."""
    if not all(name in estimate.names for name in DISTORTION):
        return geometry
    dist = np.array([estimate.get(name) for name in DISTORTION], dtype=float)
    return replace(geometry, dist=dist)


def sigma_for(estimate: Estimate, fallback: float = BRINGUP_SIGMA_C_PX) -> float:
    """Centroid std from ``cam_sigma_px`` when that name is in the state."""
    if "cam_sigma_px" in estimate.names:
        return estimate.get("cam_sigma_px")
    return float(fallback)


def predict(
    estimate: Estimate,
    command: Sequence[float],
    process: Model,
    longitudinal_accel: float | None = None,
    process_noise_std: dict | None = None,
) -> Estimate:
    """Time update. A raised ``Model.step`` leaves the estimate as it stands.

    ``command`` is the car's manual command, ``evader_py.rc.manual_command``. The covariance
    is propagated with the Jacobian, then ``process_noise(...)`` is added. ``process_noise_std``
    defaults to ``PROCESS_NOISE_STD``; pass ``{}`` for none.
    """
    _aligned(estimate, process)
    motion_n = process.n
    motion = State(process.names, estimate.mean[:motion_n])
    try:
        stepped = process.step(motion, command, longitudinal_accel)
        jacobian = process.jacobian_step(motion, command, longitudinal_accel)
    except ValueError as exc:
        warnings.warn(str(exc), RuntimeWarning, stacklevel=2)
        return estimate
    transition = np.eye(len(estimate.names))
    transition[:motion_n, :motion_n] = jacobian
    mean = estimate.mean.copy()
    mean[:motion_n] = stepped.values
    covariance = transition @ estimate.covariance @ transition.T
    covariance += process_noise(estimate.names, process.dt, process_noise_std)
    return Estimate(estimate.names, mean, covariance)


def process_noise(names: Sequence[str], dt: float, std: dict | None = None) -> np.ndarray:
    """Diagonal process noise for one step: std² · dt on each listed name that is in ``names``."""
    std = PROCESS_NOISE_STD if std is None else std
    q = np.zeros((len(names), len(names)))
    for i, name in enumerate(names):
        if name in std:
            q[i, i] = std[name] ** 2 * dt
    return q


@dataclass(frozen=True)
class Innovation:
    """One measurement before it is applied.

    ``residual`` is ``z - h``. ``covariance`` is ``H P Hᵀ + R``. ``pairs`` is
    the (LED, centroid) association for a pixel update and empty for a pose
    update. NIS is ``residualᵀ covariance⁻¹ residual``.
    """

    measured: np.ndarray
    predicted: np.ndarray
    jacobian: np.ndarray
    noise: np.ndarray
    covariance: np.ndarray
    pairs: tuple[tuple[int, int], ...] = ()

    @property
    def residual(self) -> np.ndarray:
        """Measured minus predicted."""
        return self.measured - self.predicted


def innovation(
    estimate: Estimate,
    measurement: np.ndarray,
    predicted: np.ndarray,
    measurement_noise: np.ndarray,
    measurement_jacobian: np.ndarray,
    pairs: Sequence[tuple[int, int]] = (),
) -> Innovation:
    """Residual and its covariance. ``measurement_noise`` is ``R``."""
    z = np.asarray(measurement, dtype=float).reshape(-1)
    h = np.asarray(predicted, dtype=float).reshape(-1)
    if z.shape != h.shape or z.size == 0:
        raise ValueError("measurement and prediction need the same non-empty shape")
    jacobian = np.asarray(measurement_jacobian, dtype=float).reshape(z.size, estimate.mean.size)
    noise = _square(measurement_noise, z.size, "measurement_noise")
    covariance = _sym(jacobian @ estimate.covariance @ jacobian.T + noise)
    return Innovation(z, h, jacobian, noise, covariance, tuple(pairs))


def apply(estimate: Estimate, innov: Innovation) -> Estimate:
    """Measurement update from an innovation formed on this estimate."""
    gain = np.linalg.solve(innov.covariance, innov.jacobian @ estimate.covariance).T
    corrected = estimate.mean + gain @ innov.residual
    posterior = (np.eye(estimate.mean.size) - gain @ innov.jacobian) @ estimate.covariance
    return Estimate(estimate.names, corrected, posterior)


def update(
    estimate: Estimate,
    measurement: np.ndarray,
    predicted: np.ndarray,
    measurement_noise: np.ndarray,
    measurement_jacobian: np.ndarray,
) -> Estimate:
    """Measurement update. ``measurement_noise`` is ``R``, not ``H P Hᵀ + R``."""
    return apply(
        estimate,
        innovation(estimate, measurement, predicted, measurement_noise, measurement_jacobian),
    )


def pixel_draft(
    estimate: Estimate,
    points_body: np.ndarray,
    camera_position_m: np.ndarray | None,
    rotation_map_from_optical: np.ndarray | None,
    geometry: CameraGeometry,
    cg_height_m: float,
) -> PixelUpdate | NoMeasurement:
    """One frame from the measurement module, using the retained calibration."""
    return pixel_measurement(
        State(estimate.names, estimate.mean),
        points_body,
        camera_position_m,
        rotation_map_from_optical,
        geometry_for(estimate, geometry),
        cg_height_m,
        sigma_for(estimate),
    )


def pixel_innovation(
    estimate: Estimate,
    centroids_px: np.ndarray,
    draft: PixelUpdate | NoMeasurement,
    gate_px: float,
) -> Innovation | None:
    """Innovation on the centroids that associate inside ``gate_px``.

    ``None`` for ``NoMeasurement`` or a frame in which nothing associates.
    """
    if isinstance(draft, NoMeasurement):
        return None
    if tuple(draft.names) != estimate.names:
        raise ValueError("pixel Jacobian names do not match the estimate")
    centroids = np.asarray(centroids_px, dtype=float).reshape(-1, 2)
    pairs = associate(draft.predicted_px, centroids, gate_px)
    if not pairs:
        return None
    rows = []
    measured = []
    predicted_px = []
    for led, blob in pairs:
        rows.extend((2 * led, 2 * led + 1))
        measured.append(centroids[blob])
        predicted_px.append(draft.predicted_px[led])
    index = np.asarray(rows, dtype=int)
    return innovation(
        estimate,
        np.asarray(measured).reshape(-1),
        np.asarray(predicted_px).reshape(-1),
        draft.covariance[np.ix_(index, index)],
        draft.jacobian[index],
        pairs,
    )


def correct_pixels(
    estimate: Estimate,
    centroids_px: np.ndarray,
    draft: PixelUpdate | NoMeasurement,
    gate_px: float,
) -> Estimate:
    """Update on the centroids that associate inside ``gate_px``.

    A predicted LED with no centroid, and a centroid with no LED, are omitted.
    ``NoMeasurement``, or a frame in which nothing associates, leaves the estimate.
    """
    innov = pixel_innovation(estimate, centroids_px, draft, gate_px)
    return estimate if innov is None else apply(estimate, innov)


def correct_pose(
    estimate: Estimate,
    measured: np.ndarray,
    camera_position_m: np.ndarray | None,
    rotation_map_from_optical: np.ndarray | None,
    cg_height_m: float,
    measurement_noise: np.ndarray | None = None,
) -> Estimate:
    """Update from one detector pose. A missing camera pose leaves the estimate.

    ``measured`` is translation then a Rodrigues vector, the layout of
    ``beacon_pose``. ``measurement_noise`` is the one 6×6 pose covariance.
    The default is ``pose_sensor_covariance``. ``pose_correction`` is not called.
    """
    innov = pose_innovation(
        estimate,
        measured,
        camera_position_m,
        rotation_map_from_optical,
        cg_height_m,
        measurement_noise,
    )
    return estimate if innov is None else apply(estimate, innov)


def pose_innovation(
    estimate: Estimate,
    measured: np.ndarray,
    camera_position_m: np.ndarray | None,
    rotation_map_from_optical: np.ndarray | None,
    cg_height_m: float,
    measurement_noise: np.ndarray | None = None,
) -> Innovation | None:
    """Innovation for one detector pose. ``None`` when the camera pose is missing.

    The rotation part is compared on SO(3), not by subtracting Rodrigues vectors: the residual
    is the rotation vector of ``R_measured · R_predictedᵀ``. With the camera looking down the
    beacon rotation in the optical frame is near 180°, where two Rodrigues vectors of nearly
    the same rotation can point opposite ways. ``measured`` and ``predicted`` in the returned
    innovation carry that residual as ``measured`` and zero as ``predicted`` in the last three
    entries, so ``residual`` is still ``measured - predicted``.
    """
    if camera_position_m is None or rotation_map_from_optical is None:
        return None
    state = State(estimate.names, estimate.mean)
    predicted = beacon_pose(state, camera_position_m, rotation_map_from_optical, cg_height_m)
    jacobian = pose_jacobian(state, camera_position_m, rotation_map_from_optical, cg_height_m)
    noise = pose_sensor_covariance() if measurement_noise is None else measurement_noise
    if np.asarray(noise).shape != (6, 6):
        raise ValueError("the pose measurement covariance is 6x6")
    measured = np.asarray(measured, dtype=float).reshape(6)
    r_predicted, _ = beacon_rotation(
        state, camera_position_m, rotation_map_from_optical, cg_height_m
    )
    r_error = rodrigues_inverse(rodrigues(measured[3:]) @ r_predicted.T)

    def rotation_of(point: np.ndarray) -> np.ndarray:
        r, _ = beacon_rotation(
            State(state.names, point), camera_position_m, rotation_map_from_optical, cg_height_m
        )
        return rodrigues_inverse(r @ r_predicted.T)

    jacobian = jacobian.copy()
    jacobian[3:] = numerical_jacobian(rotation_of, state.values)
    return innovation(
        estimate,
        np.concatenate([measured[:3], r_error]),
        np.concatenate([predicted[:3], np.zeros(3)]),
        noise,
        jacobian,
    )


def review_records(estimate: Estimate, fixed: Sequence[Record] = ()) -> tuple[Record, ...]:
    """State means, then the fixed inputs the caller supplies."""
    rows = [
        Record(name, f"{value:g}", "", "state", "", "filter mean")
        for name, value in zip(estimate.names, estimate.mean, strict=False)
    ]
    return tuple(rows) + tuple(fixed)


def _aligned(estimate: Estimate, process: Model) -> None:
    if estimate.names[: process.n] != process.names:
        raise ValueError("estimate names must start with the process names")


def _square(matrix: np.ndarray, n: int, label: str) -> np.ndarray:
    out = np.asarray(matrix, dtype=float)
    if out.shape != (n, n) or not np.isfinite(out).all():
        raise ValueError(f"{label} must be a finite {n}x{n} matrix")
    return out


def _sym(matrix: np.ndarray) -> np.ndarray:
    return 0.5 * (matrix + matrix.T)
