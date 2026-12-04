"""Center an FPV image on the car LED pixel centre-of-mass.

Finds bright LED pixels in the source frame, crops a large window around their
CoM, and pads outside the source so the CoM stays at the image centre. Uses only
image data (no ground-truth pose), so the same path works in the field.
"""

from __future__ import annotations

import numpy as np


def led_com(
    img: np.ndarray,
    *,
    threshold: int = 220,
    min_area: int = 4,
) -> tuple[float, float] | None:
    """Return the LED pixel centre-of-mass (u, v), or None when none are found."""
    import cv2

    if img.ndim == 2:
        gray = img
    elif img.ndim == 3 and img.shape[2] == 3:
        gray = cv2.cvtColor(img, cv2.COLOR_RGB2GRAY)
    else:
        raise ValueError("led_com expects HxW or HxWx3")
    _, mask = cv2.threshold(gray, threshold, 255, cv2.THRESH_BINARY)
    n, _labels, stats, cents = cv2.connectedComponentsWithStats(mask, connectivity=8)
    us: list[float] = []
    vs: list[float] = []
    areas: list[float] = []
    for i in range(1, n):
        area = float(stats[i, cv2.CC_STAT_AREA])
        if area < min_area:
            continue
        us.append(float(cents[i, 0]))
        vs.append(float(cents[i, 1]))
        areas.append(area)
    if not areas:
        return None
    w = np.asarray(areas, dtype=float)
    return float(np.average(us, weights=w)), float(np.average(vs, weights=w))


def center_crop(
    img: np.ndarray,
    center_uv: tuple[float, float] | None,
    crop_frac: float = 0.75,
) -> np.ndarray:
    """Return a full-size frame with ``center_uv`` mapped to the image centre.

    Uses a large crop (``crop_frac`` of the source) and pads with black outside
    the source so the target stays centred even near the border.
    """
    import cv2

    h, w = img.shape[:2]
    if center_uv is None:
        return img
    frac = max(0.2, min(float(crop_frac), 1.0))
    ch = max(1, round(h * frac))
    cw = max(1, round(w * frac))
    cu, cv = center_uv
    x0 = round(cu - cw * 0.5)
    y0 = round(cv - ch * 0.5)
    canvas = np.zeros((ch, cw, *img.shape[2:]), dtype=img.dtype)
    src_x0 = max(0, x0)
    src_y0 = max(0, y0)
    src_x1 = min(w, x0 + cw)
    src_y1 = min(h, y0 + ch)
    dst_x0 = src_x0 - x0
    dst_y0 = src_y0 - y0
    if src_x1 > src_x0 and src_y1 > src_y0:
        canvas[dst_y0 : dst_y0 + (src_y1 - src_y0), dst_x0 : dst_x0 + (src_x1 - src_x0)] = img[
            src_y0:src_y1, src_x0:src_x1
        ]
    return cv2.resize(canvas, (w, h), interpolation=cv2.INTER_LINEAR)
