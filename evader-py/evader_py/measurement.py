#!/usr/bin/env python
"""Beacon measurement for the EvaderSim estimator.

One camera frame is one measurement. The pixel measurement is the pinhole
image of the LEDs. The pose measurement is the beacon pose in the optical
frame, from the same car pose and the same camera pose. The camera pose at
the capture stamp is an input.

The car state that enters the projection is ``X``, ``Y``, and ``phi``.
``cg_height`` is an argument unless the state has a column of that name.
Velocity, steer, and throttle do not move this frame's pixels.

The pixel covariance is the centroid variance on each image coordinate.
The pose measurement has one 6×6 covariance, owned by the filter.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from enum import Enum, auto
from typing import Optional, Sequence, Tuple, Union

import numpy as np

from evader_py.geometry import (
    CameraGeometry,
    numerical_jacobian,
    project_points,
    rodrigues,
    rodrigues_inverse,
    yaw_rotation,
)
from evader_py.process import State


class NoMeasurement(Enum):
    NO_ASSOCIATION = auto()
    CAMERA_POSE_UNAVAILABLE = auto()


@dataclass(frozen=True)
class Prediction:
    """One predicted frame. ``pixels`` is nan where the LED is behind the camera."""

    pixels: np.ndarray
    optical_z_m: np.ndarray
    in_front: np.ndarray
    in_image: np.ndarray


@dataclass(frozen=True)
class PixelUpdate:
    """Predicted LEDs that fall inside the image.

    This is the projection. The filter update keeps the rows whose predicted
    pixel associates with a detector centroid, and drops the rest.
    ``jacobian`` columns follow ``names``. ``covariance`` is the centroid
    variance on each image coordinate.
    """

    led_index: np.ndarray
    predicted_px: np.ndarray
    jacobian: np.ndarray
    covariance: np.ndarray
    names: Tuple[str, ...]


def led_metrics(points: np.ndarray) -> dict:
    """Closest spacing and the sizing note's planar rho, from the x, y columns."""
    xy = np.asarray(points, dtype=float)[:, :2]
    if xy.shape[0] < 2:
        raise ValueError("the beacon needs at least two LEDs")
    spacing = math.inf
    for i in range(len(xy)):
        for j in range(i + 1, len(xy)):
            spacing = min(spacing, float(np.hypot(*(xy[i] - xy[j]))))
    centered = xy - xy.mean(axis=0)
    rho = float(np.sqrt(np.sum(centered * centered)))
    return {"d_min": spacing, "rho_rms": rho, "N": int(len(xy))}


def range_sigma(range_m: float, f_px: float, sigma_c_px: float, rho_rms: float) -> float:
    """Sizing-note range output, metres. Not a row of the pixel covariance."""
    return (range_m ** 2) * sigma_c_px / (f_px * rho_rms)


def bearing_sigma(range_m: float, f_px: float, sigma_c_px: float, n: int) -> float:
    """Sizing-note √T1, metres, for a nadir bearing with height held."""
    return (range_m / f_px) * sigma_c_px / math.sqrt(n)


def pose_redundancy(n_points: int) -> int:
    """Redundancy of a 6-dof pose from ``n_points`` image points."""
    return 2 * n_points - 6


def camera_in_map(
    body_position_m: np.ndarray,
    rotation_map_from_body: np.ndarray,
    geometry: CameraGeometry,
) -> Tuple[np.ndarray, np.ndarray]:
    """Optical center in the map, and the rotation that maps optical vectors into the map."""
    position = np.asarray(body_position_m, dtype=float).reshape(3)
    rotation = np.asarray(rotation_map_from_body, dtype=float).reshape(3, 3)
    center = position + rotation @ geometry.position_body_m
    return center, rotation @ geometry.rotation_body_from_optical


def predict_pixels(
    state: State,
    points_body: np.ndarray,
    camera_position_m: np.ndarray,
    rotation_map_from_optical: np.ndarray,
    geometry: CameraGeometry,
    cg_height_m: float,
) -> Prediction:
    """Predicted centroids. A LED behind the camera is marked and left out of the image test."""
    points_body = np.asarray(points_body, dtype=float).reshape(-1, 3)
    optical = _points_optical(state, points_body, camera_position_m, rotation_map_from_optical, cg_height_m)
    in_front = optical[:, 2] > 0.0
    pixels = np.full((len(points_body), 2), np.nan)
    if np.any(in_front):
        pixels[in_front] = project_points(optical[in_front], geometry.matrix(), geometry.dist)
    in_image = in_front & _inside(pixels, geometry)
    return Prediction(pixels, optical[:, 2].copy(), in_front, in_image)


def pixel_jacobian(
    state: State,
    points_body: np.ndarray,
    camera_position_m: np.ndarray,
    rotation_map_from_optical: np.ndarray,
    geometry: CameraGeometry,
    cg_height_m: float,
) -> np.ndarray:
    """Jacobian of every LED, shape (N, 2, n). Rows for LEDs behind the camera are zero."""
    points_body = np.asarray(points_body, dtype=float).reshape(-1, 3)
    pose = _pose_jacobian(state, points_body, camera_position_m, rotation_map_from_optical, geometry, cg_height_m)
    jacobian = np.zeros((len(points_body), 2, len(state.names)))
    for name, column in _pose_columns(state).items():
        jacobian[:, :, state.index(name)] = pose[:, :, column]
    return jacobian


def pixel_measurement(
    state: State,
    points_body: np.ndarray,
    camera_position_m: Optional[np.ndarray],
    rotation_map_from_optical: Optional[np.ndarray],
    geometry: CameraGeometry,
    cg_height_m: float,
    sigma_c_px: float,
) -> Union[PixelUpdate, NoMeasurement]:
    """LEDs inside the image, their Jacobian, and the centroid variance.

    The covariance is ``sigma_c_px²`` on each image coordinate, independent.
    A LED the detector did not report is not removed here. ``correct_pixels``
    drops every predicted LED that does not associate with a centroid.
    """
    if camera_position_m is None or rotation_map_from_optical is None:
        return NoMeasurement.CAMERA_POSE_UNAVAILABLE
    if not np.isfinite(sigma_c_px) or sigma_c_px <= 0.0:
        raise ValueError("sigma_c_px has to be a positive finite centroid std, in pixels")
    prediction = predict_pixels(
        state, points_body, camera_position_m, rotation_map_from_optical, geometry, cg_height_m
    )
    index = np.flatnonzero(prediction.in_image)
    if index.size == 0:
        return NoMeasurement.NO_ASSOCIATION
    full = pixel_jacobian(state, points_body, camera_position_m, rotation_map_from_optical, geometry, cg_height_m)
    rows = full[index].reshape(-1, full.shape[-1])
    covariance = (float(sigma_c_px) ** 2) * np.eye(2 * int(index.size))
    return PixelUpdate(
        led_index=index.astype(int),
        predicted_px=prediction.pixels[index],
        jacobian=rows,
        covariance=covariance,
        names=state.names,
    )


def associate(predicted_px: np.ndarray, centroids_px: np.ndarray, gate_px: float) -> list:
    """Greedy pairs inside ``gate_px``. Each LED and each centroid is used once.

    ``gate_px`` is a caller knob. Unmatched predictions and extra centroids are omitted.
    """
    predicted_px = np.asarray(predicted_px, dtype=float).reshape(-1, 2)
    centroids_px = np.asarray(centroids_px, dtype=float).reshape(-1, 2)
    if not np.isfinite(gate_px) or gate_px <= 0.0:
        raise ValueError("gate_px has to be a positive finite pixel distance")
    candidates = []
    for i in range(len(predicted_px)):
        if not np.isfinite(predicted_px[i]).all():
            continue
        for j in range(len(centroids_px)):
            distance = float(np.linalg.norm(predicted_px[i] - centroids_px[j]))
            if distance <= gate_px:
                candidates.append((distance, i, j))
    candidates.sort()
    used_led = set()
    used_centroid = set()
    pairs = []
    for _distance, i, j in candidates:
        if i in used_led or j in used_centroid:
            continue
        used_led.add(i)
        used_centroid.add(j)
        pairs.append((i, j))
    return pairs


def beacon_pose(
    state: State,
    camera_position_m: np.ndarray,
    rotation_map_from_optical: np.ndarray,
    cg_height_m: float,
) -> np.ndarray:
    """Beacon origin in the optical frame: translation, then a Rodrigues vector. Shape (6,)."""
    rotation, translation = _body_in_optical(state, camera_position_m, rotation_map_from_optical, cg_height_m)
    return np.concatenate([translation, rodrigues_inverse(rotation)])


def pose_jacobian(
    state: State,
    camera_position_m: np.ndarray,
    rotation_map_from_optical: np.ndarray,
    cg_height_m: float,
    eps: float = 1e-6,
) -> np.ndarray:
    """Central-difference Jacobian of ``beacon_pose``, shape (6, n)."""

    def call(point: np.ndarray) -> np.ndarray:
        return beacon_pose(State(state.names, point), camera_position_m, rotation_map_from_optical, cg_height_m)

    return numerical_jacobian(call, state.values, eps)


def pose_correction(
    n_points: int,
    reprojection_rms_px: Sequence[float],
    separation_px: Optional[float],
) -> Optional[int]:
    """Index of the accepted candidate, or None.

    Fewer than four points has redundancy ``2N - 6`` of zero, so there is
    no pose correction. ``separation_px`` is the caller's bound between the
    best reprojection RMS and the next one. None leaves the bound unset and
    accepts nothing.
    """
    if n_points < 4 or separation_px is None:
        return None
    rms = np.asarray(tuple(reprojection_rms_px), dtype=float)
    if rms.size == 0 or not np.isfinite(rms).all():
        return None
    if not np.isfinite(separation_px) or separation_px < 0.0:
        raise ValueError("separation_px has to be finite and non-negative")
    order = np.argsort(rms)
    best = int(order[0])
    if rms.size == 1 or float(rms[order[1]] - rms[best]) > separation_px:
        return best
    return None


def pose_covariance(update: PixelUpdate, columns: Sequence[str] = ("X", "Y", "phi")) -> np.ndarray:
    """Covariance of ``columns`` from this frame's pixels alone.

    This is the inverse of Hᵀ R⁻¹ H for those columns. It is this frame's
    information, not a filter covariance.
    """
    index = [update.names.index(name) for name in columns]
    block = update.jacobian[:, index]
    solved = np.linalg.solve(update.covariance, block)
    return np.linalg.inv(block.T @ solved)


def fov_on_plane(
    camera_position_m: np.ndarray,
    rotation_map_from_optical: np.ndarray,
    geometry: CameraGeometry,
    plane_z_m: float,
) -> np.ndarray:
    """Four ground corners of the pinhole field, in map metres, shape (4, 3).

    The rays pass through the image corners. Distortion is not applied.
    """
    corners = (
        (0.0, 0.0),
        (float(geometry.width), 0.0),
        (float(geometry.width), float(geometry.height)),
        (0.0, float(geometry.height)),
    )
    return np.vstack(
        [
            _ray_on_plane(u, v, camera_position_m, rotation_map_from_optical, geometry, plane_z_m)
            for u, v in corners
        ]
    )


def self_check() -> None:
    """Algebra and the sizing note's rounded figures. Not a vehicle trial."""
    from evader_py.geometry import focal_px
    from evader_py.process import KINEMATIC, RK2, Model
    from evader_py.scenes import SIM_LED_LAYOUT_BODY, SIZING_NOTE_LAYOUT_BODY, bore_camera, example_parameters, forward_ir_camera

    bore = bore_camera()
    _agree("f 60", bore.f_px, 1108.5, 1)
    _agree("f 50", focal_px(1280, math.radians(50.0)), 1372.5, 1)
    metrics = led_metrics(SIZING_NOTE_LAYOUT_BODY)
    _agree("d_min", metrics["d_min"], 0.156, 3)
    _agree("rho_rms", metrics["rho_rms"], 0.304, 3)
    _agree("sigma_Z 15 m", range_sigma(15.0, bore.f_px, 0.3, metrics["rho_rms"]), 0.20, 2)
    _agree("sqrt(T1) 15 m", bearing_sigma(15.0, bore.f_px, 0.3, metrics["N"]) * 1e3, 2.0, 1)
    _agree("1 deg at 15 m", 15.0 * math.radians(1.0), 0.26, 2)

    if abs(np.linalg.det(bore.rotation_body_from_optical) - 1.0) > 1e-12:
        raise AssertionError("bore mount is not a rotation")
    forward = forward_ir_camera()
    if abs(np.linalg.det(forward.rotation_body_from_optical) - 1.0) > 1e-12:
        raise AssertionError("forward mount is not a rotation")

    origin = State(("X", "Y", "phi"), np.zeros(3))
    optical_R = bore.rotation_body_from_optical
    camera_at = np.array([0.0, 0.0, 15.0])
    on_axis = np.zeros((1, 3))
    prediction = predict_pixels(origin, on_axis, camera_at, optical_R, bore, 0.0)
    if not np.allclose(prediction.pixels, [[bore.cx, bore.cy]]):
        raise AssertionError("a point on the bore axis is not the principal point")
    jacobian = pixel_jacobian(origin, on_axis, camera_at, optical_R, bore, 0.0)[0]
    expected = np.array(
        [
            [0.0, -bore.f_px / 15.0, 0.0],
            [-bore.f_px / 15.0, 0.0, 0.0],
        ]
    )
    if not np.allclose(jacobian, expected, atol=1e-9):
        raise AssertionError("nadir translation Jacobian does not match f/Z")

    distorted = CameraGeometry(
        name="check",
        width=bore.width,
        height=bore.height,
        theta_h_rad=bore.theta_h_rad,
        f_px=bore.f_px,
        cx=bore.cx,
        cy=bore.cy,
        dist=np.array([-0.2, 0.05, 0.001, -0.002, 0.01, 0.0, 0.0, 0.0]),
        position_body_m=bore.position_body_m,
        rotation_body_from_optical=bore.rotation_body_from_optical,
        source="self_check polynomial",
    )
    sample = State(("X", "Y", "phi"), np.array([1.5, -0.4, 0.3]))
    leds = SIM_LED_LAYOUT_BODY
    analytic = pixel_jacobian(sample, leds, camera_at, optical_R, distorted, 0.12)
    numeric = numerical_jacobian(
        lambda point: predict_pixels(
            State(sample.names, point), leds, camera_at, optical_R, distorted, 0.12
        ).pixels.ravel(),
        sample.values,
        1e-6,
    )
    if not np.allclose(analytic.reshape(-1, 3), numeric, atol=1e-6):
        raise AssertionError("pixel Jacobian disagrees with a central difference")

    level = State(("X", "Y", "phi"), np.array([1.0, 0.0, 0.3]))
    pose = beacon_pose(level, np.zeros(3), np.eye(3), 2.0)
    if not np.allclose(pose[:3], [1.0, 0.0, 2.0]):
        raise AssertionError("beacon translation in a map-aligned camera")
    if not np.allclose(pose[3:], [0.0, 0.0, 0.3], atol=1e-12):
        raise AssertionError("beacon yaw in a map-aligned camera")

    process = Model(example_parameters(), 0.05, KINEMATIC, RK2)
    full = process.initial(X=1.0, Y=-0.2, phi=0.3, v=2.0)
    center, rotation = camera_in_map(np.array([0.0, 0.0, 15.17]), np.eye(3), bore)
    pixels = predict_pixels(full, leds, center, rotation, bore, 0.0).pixels
    bumped = full.values.copy()
    bumped[full.index("v")] += 1.0
    if not np.allclose(predict_pixels(State(full.names, bumped), leds, center, rotation, bore, 0.0).pixels, pixels):
        raise AssertionError("speed changed a pixel")

    angle = 1e-6
    for axis in range(2):
        turn = np.zeros(3)
        turn[axis] = angle
        hi = predict_pixels(origin, on_axis, camera_at, rodrigues(turn) @ optical_R, bore, 0.0).pixels
        lo = predict_pixels(origin, on_axis, camera_at, rodrigues(-turn) @ optical_R, bore, 0.0).pixels
        pixels_per_rad = float(np.linalg.norm((hi - lo) / (2.0 * angle)))
        if abs(pixels_per_rad - bore.f_px) / bore.f_px > 1e-4:
            raise AssertionError("a nadir tilt does not move the image by f pixels per radian")
    turn = np.array([0.0, 0.0, angle])
    hi = predict_pixels(origin, on_axis, camera_at, rodrigues(turn) @ optical_R, bore, 0.0).pixels
    lo = predict_pixels(origin, on_axis, camera_at, rodrigues(-turn) @ optical_R, bore, 0.0).pixels
    if np.linalg.norm((hi - lo) / (2.0 * angle)) > 1e-4:
        raise AssertionError("camera yaw moves an on-axis point")

    pairs = associate(
        np.array([[10.0, 10.0], [40.0, 12.0]]),
        np.array([[10.2, 9.7], [80.0, 80.0], [41.0, 12.5]]),
        5.0,
    )
    if pairs != [(0, 0), (1, 2)]:
        raise AssertionError(f"association pairs {pairs}")
    if pose_correction(3, [0.1, 0.4], 0.2) is not None:
        raise AssertionError("three points must not produce a pose correction")
    if pose_correction(4, [0.2, 0.9], None) is not None:
        raise AssertionError("an unset separation bound must not accept a pose")
    if pose_correction(4, [0.2, 0.9], 0.5) != 0:
        raise AssertionError("a separated candidate was not accepted")
    if pose_correction(4, [0.20, 0.21], 0.05) is not None:
        raise AssertionError("an unseparated pair was accepted")

    update = pixel_measurement(sample, leds, camera_at, optical_R, bore, 0.12, sigma_c_px=0.3)
    if isinstance(update, NoMeasurement):
        raise AssertionError("the sample LEDs are outside the image")
    if update.covariance.shape != (2 * len(update.led_index), 2 * len(update.led_index)):
        raise AssertionError("covariance shape")
    if abs(math.sqrt(update.covariance[0, 0]) - 0.3) > 1e-12:
        raise AssertionError("the image term is not sigma_c")
    if not np.allclose(update.covariance, (0.3 ** 2) * np.eye(update.covariance.shape[0])):
        raise AssertionError("the pixel covariance is not independent centroid noise")
    if pixel_measurement(sample, leds, None, optical_R, bore, 0.12, 0.3) is not NoMeasurement.CAMERA_POSE_UNAVAILABLE:
        raise AssertionError("a missing camera pose must return CAMERA_POSE_UNAVAILABLE")
    named = State(("X", "Y", "cg_height", "phi"), np.array([sample.get("X"), sample.get("Y"), 0.12, sample.get("phi")]))
    by_name = predict_pixels(named, leds, camera_at, optical_R, bore, 0.0)
    by_arg = predict_pixels(sample, leds, camera_at, optical_R, bore, 0.12)
    if not np.allclose(by_name.pixels, by_arg.pixels):
        raise AssertionError("a cg_height state did not replace the height argument")


def _height(state: State, cg_height_m: float) -> float:
    if "cg_height" in state.names:
        return state.get("cg_height")
    return float(cg_height_m)


def _origin(state: State, cg_height_m: float) -> Tuple[np.ndarray, float]:
    try:
        east = state.get("X")
        north = state.get("Y")
        phi = state.get("phi")
    except KeyError as exc:
        raise KeyError("the state names have to include X, Y, and phi") from exc
    return np.array([east, north, _height(state, cg_height_m)]), phi


def _points_optical(state, points_body, camera_position, rotation, cg_height) -> np.ndarray:
    origin, phi = _origin(state, cg_height)
    points_map = origin + (yaw_rotation(phi) @ points_body.T).T
    camera_position = np.asarray(camera_position, dtype=float).reshape(3)
    rotation = np.asarray(rotation, dtype=float).reshape(3, 3)
    return (rotation.T @ (points_map - camera_position).T).T


def _body_in_optical(state, camera_position, rotation, cg_height):
    origin, phi = _origin(state, cg_height)
    camera_position = np.asarray(camera_position, dtype=float).reshape(3)
    rotation = np.asarray(rotation, dtype=float).reshape(3, 3)
    translation = rotation.T @ (origin - camera_position)
    return rotation.T @ yaw_rotation(phi), translation


def _inside(pixels: np.ndarray, geometry: CameraGeometry) -> np.ndarray:
    finite = np.isfinite(pixels).all(axis=1)
    return (
        finite
        & (pixels[:, 0] >= 0.0)
        & (pixels[:, 0] < geometry.width)
        & (pixels[:, 1] >= 0.0)
        & (pixels[:, 1] < geometry.height)
    )


def _pose_columns(state: State) -> dict:
    columns = {"X": 0, "Y": 1, "phi": 3}
    if "cg_height" in state.names:
        columns["cg_height"] = 2
    return columns


def _pose_jacobian(state, points_body, camera_position, rotation, geometry, cg_height) -> np.ndarray:
    """Shape (N, 2, 4), columns X, Y, cg_height, phi."""
    _origin_point, phi = _origin(state, cg_height)
    optical = _points_optical(state, points_body, camera_position, rotation, cg_height)
    rotation = np.asarray(rotation, dtype=float).reshape(3, 3)
    out = np.zeros((len(points_body), 2, 4))
    coeff = _coeff(geometry.dist)
    c, s = math.cos(phi), math.sin(phi)
    d_yaw = np.array([[-s, -c, 0.0], [c, -s, 0.0], [0.0, 0.0, 0.0]])
    for i, point in enumerate(points_body):
        if optical[i, 2] <= 0.0:
            continue
        j_pixel = _pixel_from_optical(optical[i], geometry.f_px, coeff)
        j_map = np.zeros((3, 4))
        j_map[0, 0] = 1.0
        j_map[1, 1] = 1.0
        j_map[2, 2] = 1.0
        j_map[:, 3] = d_yaw @ point
        out[i] = j_pixel @ rotation.T @ j_map
    return out


def _pixel_from_optical(point: np.ndarray, f_px: float, coeff: np.ndarray) -> np.ndarray:
    x, y, z = (float(v) for v in point)
    xn, yn = x / z, y / z
    j_norm = np.array(
        [
            [1.0 / z, 0.0, -x / (z * z)],
            [0.0, 1.0 / z, -y / (z * z)],
        ]
    )
    return (f_px * _distortion_jacobian(xn, yn, coeff)) @ j_norm


def _coeff(dist: Optional[np.ndarray]) -> np.ndarray:
    coeff = np.zeros(8)
    if dist is None:
        return coeff
    dist = np.asarray(dist, dtype=float).reshape(-1)
    if dist.size not in (4, 5, 8):
        raise ValueError("dist must have 4, 5, or 8 OpenCV coefficients")
    coeff[: dist.size] = dist
    return coeff


def _distortion_jacobian(x: float, y: float, coeff: np.ndarray) -> np.ndarray:
    k1, k2, p1, p2, k3, k4, k5, k6 = (float(v) for v in coeff)
    r2 = x * x + y * y
    r4 = r2 * r2
    num = 1.0 + k1 * r2 + k2 * r4 + k3 * r4 * r2
    den = 1.0 + k4 * r2 + k5 * r4 + k6 * r4 * r2
    radial = num / den
    g_num = k1 + 2.0 * k2 * r2 + 3.0 * k3 * r4
    g_den = k4 + 2.0 * k5 * r2 + 3.0 * k6 * r4

    def d_radial(axis: float) -> float:
        dnum = g_num * 2.0 * axis
        dden = g_den * 2.0 * axis
        return (dnum * den - num * dden) / (den * den)

    dr_dx = d_radial(x)
    dr_dy = d_radial(y)
    return np.array(
        [
            [
                radial + x * dr_dx + 2.0 * p1 * y + 6.0 * p2 * x,
                x * dr_dy + 2.0 * p1 * x + 2.0 * p2 * y,
            ],
            [
                y * dr_dx + 2.0 * p1 * x + 2.0 * p2 * y,
                radial + y * dr_dy + 6.0 * p1 * y + 2.0 * p2 * x,
            ],
        ]
    )


def _ray_on_plane(u, v, camera_position, rotation, geometry, plane_z) -> np.ndarray:
    direction = np.asarray(rotation, dtype=float).reshape(3, 3) @ np.array(
        [(u - geometry.cx) / geometry.f_px, (v - geometry.cy) / geometry.f_px, 1.0]
    )
    if abs(direction[2]) < 1e-12:
        raise ValueError("the corner ray is parallel to the plane")
    scale = (plane_z - float(camera_position[2])) / direction[2]
    if scale <= 0.0:
        raise ValueError("the corner ray does not meet the plane in front of the camera")
    return np.asarray(camera_position, dtype=float).reshape(3) + scale * direction


def _agree(name: str, got: float, expected: float, digits: int) -> None:
    rounded = round(got, digits)
    target = round(float(expected), digits)
    if rounded != target:
        raise AssertionError(f"{name}: formula gives {got}, which rounds to {rounded}; the note shows {expected}")
