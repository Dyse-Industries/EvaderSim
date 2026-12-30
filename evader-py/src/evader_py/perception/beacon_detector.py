#!/usr/bin/env python
"""Beacon pose helpers: quaternion conversions, the beacon placed in the map, and the
detector descriptor. Pure library, no ROS. Detection and the pose solve are in
``evader_py.perception.solvers``.
"""

import numpy as np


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
