"""IR beacon detection and pose in the camera optical frame. Pure library, no ROS.

Same math as sim/companion/beacon.py (blob centroids -> LED identification by trying
every assignment -> IPPE PnP). Nothing here knows about the UAV pose or NED.
"""
import itertools

import cv2
import numpy as np


def detect_leds(img, threshold, min_area, max_area):
    """Intensity-weighted centroids (u, v) of bright blobs in a mono8 image."""
    _, mask = cv2.threshold(img, threshold, 255, cv2.THRESH_BINARY)
    n, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
    out = []
    for i in range(1, n):
        area = stats[i, cv2.CC_STAT_AREA]
        if not (min_area <= area <= max_area):
            continue
        x, y, w, h = stats[i, :4]
        patch = img[y:y + h, x:x + w].astype(np.float64) * (labels[y:y + h, x:x + w] == i)
        s = patch.sum()
        vs, us = np.mgrid[y:y + h, x:x + w]
        out.append(((us * patch).sum() / s, (vs * patch).sum() / s))
    return np.array(out, dtype=np.float64).reshape(-1, 2)


def solve_beacon(points, layout, K, dist):
    """Match the image points to the LED layout and solve the beacon pose.

    Tries every assignment with IPPE, keeps solutions with the beacon in front of the
    camera and its up-axis facing the camera. Returns (R, t, ids, reproj_err_px) or None.
    R, t: beacon frame in the camera optical frame. ids[i]: LED index of points[i].
    """
    if len(points) != len(layout):
        return None
    best = None
    for perm in itertools.permutations(range(len(points))):
        img_pts = points[list(perm)].reshape(-1, 1, 2)
        ok, rvecs, tvecs, errs = cv2.solvePnPGeneric(layout, img_pts, K, dist, flags=cv2.SOLVEPNP_IPPE)
        if not ok:
            continue
        for rvec, tvec, err in zip(rvecs, tvecs, errs):
            R, _ = cv2.Rodrigues(rvec)
            if tvec[2, 0] <= 0 or R[2, 2] >= 0:
                continue
            e = float(np.ravel(err)[0])
            if best is None or e < best[3]:
                ids = [0] * len(points)
                for led, pt in enumerate(perm):
                    ids[pt] = led
                best = (R, tvec.ravel(), ids, e)
    return best


def quat_xyzw(R):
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


def quat_to_matrix(x, y, z, w):
    """Rotation matrix of a unit quaternion (x, y, z, w)."""
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])
