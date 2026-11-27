"""Beacon detection and pose: IR blob centroids -> IPPE PnP -> car position in local NED.

Inputs are a mono image, camera intrinsics, the quad's attitude and local NED position.
"""
import itertools
import math

import cv2
import numpy as np

# LED positions in the beacon frame (x forward, y left, z up), metres. Coplanar (z = 0).
# The beacon origin sits directly above the car's reference point.
LED_LAYOUT = np.array([
    [0.18, 0.00, 0.0],    # front
    [-0.15, 0.10, 0.0],   # rear left
    [-0.15, -0.10, 0.0],  # rear right
    [-0.03, 0.00, 0.0],   # centre
], dtype=np.float64)
BEACON_HEIGHT_M = 0.25  # beacon plane above ground

# Camera mount: optical axis along body +Z (down), image right = body right, image down = body back.
# Camera origin 0.05 m below the body origin.
CAM_OFFSET_FRD = np.array([0.0, 0.0, 0.05])
R_FRD_FROM_OPT = np.array([[0.0, -1.0, 0.0],
                           [1.0, 0.0, 0.0],
                           [0.0, 0.0, 1.0]])


def detect_leds(img, threshold=200, min_area=1, max_area=400):
    """Return intensity-weighted centroids (u, v) of bright blobs."""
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
    return np.array(out, dtype=np.float64)


def solve_beacon(points, K, dist=None):
    """Match 4 image points to LED_LAYOUT and solve the pose.

    Tries every assignment with IPPE, keeps solutions with the beacon in front of the
    camera and its up-axis facing the camera, returns (R, t, reproj_err_px) or None.
    """
    if len(points) != 4:
        return None
    dist = np.zeros(5) if dist is None else dist
    best = None
    for perm in itertools.permutations(range(4)):
        img_pts = points[list(perm)].reshape(-1, 1, 2)
        ok, rvecs, tvecs, errs = cv2.solvePnPGeneric(
            LED_LAYOUT, img_pts, K, dist, flags=cv2.SOLVEPNP_IPPE)
        if not ok:
            continue
        for rvec, tvec, err in zip(rvecs, tvecs, errs):
            R, _ = cv2.Rodrigues(rvec)
            if tvec[2, 0] <= 0 or R[2, 2] >= 0:
                continue
            e = float(np.ravel(err)[0])
            if best is None or e < best[2]:
                best = (R, tvec.ravel(), e)
    return best


def rot_ned_from_frd(roll, pitch, yaw):
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([
        [cp * cy, sr * sp * cy - cr * sy, cr * sp * cy + sr * sy],
        [cp * sy, sr * sp * sy + cr * cy, cr * sp * sy - sr * cy],
        [-sp, sr * cp, cr * cp],
    ])


def car_in_ned(R_cb, t_cb, attitude, quad_ned):
    """Beacon pose in the camera optical frame -> car ground position and heading in local NED."""
    R_nb = rot_ned_from_frd(*attitude)
    p_frd = R_FRD_FROM_OPT @ t_cb + CAM_OFFSET_FRD
    beacon_ned = np.asarray(quad_ned) + R_nb @ p_frd
    x_axis_ned = R_nb @ R_FRD_FROM_OPT @ R_cb[:, 0]
    heading = math.atan2(x_axis_ned[1], x_axis_ned[0])
    return beacon_ned, heading
