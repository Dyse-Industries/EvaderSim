#!/usr/bin/env python
"""IR beacon detection and pose in the camera optical frame. Pure library, no ROS.

Blob centroids -> P3P on one LED triangle -> every LED projected and matched to a blob
-> the pose the most LEDs agree on.
Nothing here knows about the UAV pose or NED.
"""

import itertools
from collections.abc import Sequence
from dataclasses import dataclass

import cv2
import numpy as np


def detect_leds(img: np.ndarray, threshold: float, min_area: int, max_area: int) -> np.ndarray:
    """Intensity-weighted centroids (u, v) of bright blobs in a mono8 image."""
    _, mask = cv2.threshold(img, threshold, 255, cv2.THRESH_BINARY)
    n, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
    out = []
    for i in range(1, n):
        area = stats[i, cv2.CC_STAT_AREA]
        if not (min_area <= area <= max_area):
            continue
        x, y, w, h = stats[i, :4]
        patch = img[y : y + h, x : x + w].astype(np.float64) * (labels[y : y + h, x : x + w] == i)
        s = patch.sum()
        vs, us = np.mgrid[y : y + h, x : x + w]
        out.append(((us * patch).sum() / s, (vs * patch).sum() / s))
    return np.array(out, dtype=np.float64).reshape(-1, 2)


@dataclass(frozen=True)
class SolveLimits:
    """Blob gate, RMS cap, and minimum matches for one solve."""

    gate_px: float
    max_rms_px: float
    min_matched: int


def solve_beacon(
    points: np.ndarray,
    layout: np.ndarray,
    K: np.ndarray,
    dist: np.ndarray,
    triangles: Sequence[Sequence[int]],
    limits: SolveLimits,
) -> tuple[np.ndarray, np.ndarray, list[int], float] | None:
    """Match the image points to the LED layout and solve the beacon pose.

    For each LED triangle in ``triangles`` and each ordered choice of three blobs, P3P
    gives up to four poses. Each pose with the beacon in front of the camera and facing
    the camera (``R[2, 2] < 0``) projects every LED; each projected LED takes the nearest
    unused blob within ``gate_px``. A pose is a candidate when at least ``min_matched``
    LEDs match with an RMS error of at most ``max_rms_px``: the LEDs outside the solved
    triangle are the check on it. The best candidate has the most matches, then the
    lowest RMS.

    Returns (R, t, ids, rms_px) or None. R, t: beacon frame in the camera optical frame.
    ids[i]: LED index of points[i], or -1 for a blob no LED matched.
    """
    points = np.asarray(points, dtype=np.float64).reshape(-1, 2)
    layout = np.asarray(layout, dtype=np.float64).reshape(-1, 3)
    if len(points) < 3:
        return None
    best = None
    for tri in triangles:
        tri_layout = layout[list(tri)]
        for blobs in itertools.permutations(range(len(points)), 3):
            try:
                _, rvecs, tvecs = cv2.solveP3P(
                    tri_layout,
                    points[list(blobs)].reshape(-1, 1, 2),
                    K,
                    dist,
                    flags=cv2.SOLVEPNP_P3P,
                )
            except cv2.error:
                continue
            for rvec, tvec in zip(rvecs, tvecs, strict=False):
                R, _ = cv2.Rodrigues(rvec)
                if tvec[2, 0] <= 0 or R[2, 2] >= 0:
                    continue
                proj, _ = cv2.projectPoints(layout, rvec, tvec, K, dist)
                d = np.linalg.norm(proj.reshape(-1, 1, 2) - points[None, :, :], axis=2)
                ids = [-1] * len(points)
                errs = []
                for led in np.argsort(d.min(axis=1)):
                    blob = int(np.argmin(np.where(np.array(ids) < 0, d[led], np.inf)))
                    if ids[blob] < 0 and d[led, blob] <= limits.gate_px:
                        ids[blob] = int(led)
                        errs.append(d[led, blob])
                if len(errs) < limits.min_matched:
                    continue
                rms = float(np.sqrt(np.mean(np.square(errs))))
                if rms > limits.max_rms_px:
                    continue
                key = (-len(errs), rms)
                if best is None or key < best[0]:
                    best = (key, R, tvec.ravel(), ids, rms)
    return None if best is None else best[1:]


def quat_xyzw(R: np.ndarray) -> tuple[float, float, float, float]:
    """Unit quaternion (x, y, z, w) of a rotation matrix."""
    m = np.asarray(R, dtype=np.float64)
    tr = m[0, 0] + m[1, 1] + m[2, 2]
    if tr > 0:
        s = 2.0 * np.sqrt(tr + 1.0)
        q = ((m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s, 0.25 * s)
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = 2.0 * np.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2])
        q = (0.25 * s, (m[0, 1] + m[1, 0]) / s, (m[0, 2] + m[2, 0]) / s, (m[2, 1] - m[1, 2]) / s)
    elif m[1, 1] > m[2, 2]:
        s = 2.0 * np.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2])
        q = ((m[0, 1] + m[1, 0]) / s, 0.25 * s, (m[1, 2] + m[2, 1]) / s, (m[0, 2] - m[2, 0]) / s)
    else:
        s = 2.0 * np.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1])
        q = ((m[0, 2] + m[2, 0]) / s, (m[1, 2] + m[2, 1]) / s, 0.25 * s, (m[1, 0] - m[0, 1]) / s)
    q = np.array(q)
    return tuple(float(v) for v in q / np.linalg.norm(q))


def quat_to_matrix(x: float, y: float, z: float, w: float) -> np.ndarray:
    """Rotation matrix of a unit quaternion (x, y, z, w)."""
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


def body_in_map(
    rotation_body_in_camera: np.ndarray,
    translation_body_in_camera: np.ndarray,
    rotation_camera_in_map: np.ndarray,
    translation_camera_in_map: np.ndarray,
    points_body: np.ndarray,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Body origin, body rotation, and body points, expressed in the map.

    The body rotation and translation are the detector pose: the beacon frame in the
    camera optical frame. The camera rotation and translation are that optical frame
    in the map. ``points_body`` is (n, 3) in the beacon frame; n may be 0.
    """
    rotation = rotation_camera_in_map @ rotation_body_in_camera
    origin = rotation_camera_in_map @ np.asarray(
        translation_body_in_camera, dtype=float
    ) + np.asarray(translation_camera_in_map, dtype=float)
    points = np.asarray(points_body, dtype=float).reshape(-1, 3)
    placed = points @ rotation.T + origin
    return origin, rotation, placed


DETECTOR_DEFAULT_BASE = "beacon_pnp_v1"


def detector_descriptor(
    *,
    min_matched: int,
    centroid_std_px: float,
    pose_std: list[float] | np.ndarray,
    base: str = DETECTOR_DEFAULT_BASE,
) -> dict:
    """Build the ``detector`` descriptor (match settings + centroid/pose noise)."""
    ps = np.asarray(pose_std, dtype=float)
    return {
        "name": "detector",
        "base": base,
        "params": {
            "min_matched": int(min_matched),
        },
        "noise": {
            "centroid_std_px": float(centroid_std_px),
            "pose_std": {
                "tx_m": float(ps[0]),
                "ty_m": float(ps[1]),
                "tz_m": float(ps[2]),
                "rx_rad": float(ps[3]),
                "ry_rad": float(ps[4]),
                "rz_rad": float(ps[5]),
            },
        },
    }


def save_detector(
    path: object,
    *,
    min_matched: int,
    centroid_std_px: float,
    pose_std: list[float] | np.ndarray,
    base: str = DETECTOR_DEFAULT_BASE,
) -> dict:
    """Write ``models/detector.json`` to ``path``."""
    from pathlib import Path

    from evader_py.host.descriptors import write_descriptor

    desc = detector_descriptor(
        min_matched=min_matched, centroid_std_px=centroid_std_px, pose_std=pose_std, base=base
    )
    write_descriptor(desc, Path(path))
    return desc


def load_detector(path: object) -> dict:
    """Read and validate the ``detector`` descriptor from ``models/detector.json``."""
    from pathlib import Path

    from evader_py.host.descriptors import read_descriptor

    desc = read_descriptor(Path(path))
    _ = int(desc["params"]["min_matched"])
    return desc
