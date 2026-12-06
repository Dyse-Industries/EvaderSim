"""Center an FPV image on the car LED pixel centre-of-mass.

Finds bright LED pixels in the source frame, crops a large window around their
CoM, and pads outside the source so the CoM stays at the image centre. LED
detection stays image-only. An optional ENU relative-velocity term
(``v_car - v_quad``) advances the returned centre so the view leads like the
follow law.
"""

from __future__ import annotations

import math
import time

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


def yaw_of_quat(x: float, y: float, z: float, w: float) -> float:
    """ENU yaw (rad) of a unit quaternion."""
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def focal_px(width: int, hfov_rad: float) -> float:
    """Pinhole fx for a sensor ``width`` and horizontal FOV."""
    return 0.5 * float(width) / math.tan(0.5 * float(hfov_rad))


def image_rate_from_rel_enu(
    v_rel_e: float,
    v_rel_n: float,
    yaw: float,
    height_m: float,
    fx: float,
    fy: float,
) -> tuple[float, float]:
    """Pixel rates (du/dt, dv/dt) for a nadir Gazebo camera from ENU ``v_car - v_quad``.

    Assumes a body-fixed downward camera (Gazebo pitch +90 deg: optical +X down,
    +Y left, +Z forward) and a ground target near the optical axis.
    """
    h = float(height_m)
    if not math.isfinite(h) or h <= 1e-3:
        return 0.0, 0.0
    if not all(math.isfinite(x) for x in (v_rel_e, v_rel_n, yaw, fx, fy)):
        return 0.0, 0.0
    c, s = math.cos(yaw), math.sin(yaw)
    v_fwd = float(v_rel_e) * c + float(v_rel_n) * s
    v_left = -float(v_rel_e) * s + float(v_rel_n) * c
    du = (-float(fx) / h) * v_left
    dv = (-float(fy) / h) * v_fwd
    return du, dv


class ZoomCenter:
    """EMA zoom centre with relative-velocity lead.

    Fresh CoM measurements blend with a small alpha. The optional image-plane
    rate from ``v_car - v_quad`` advances the returned centre by ``lead_s`` so
    the crop leads like a PD follower. A miss holds the last centre for
    ``hold_s``, then clears (wide view).
    """

    def __init__(
        self,
        *,
        alpha: float = 0.12,
        lead_s: float = 0.25,
        hold_s: float = 0.5,
    ) -> None:
        """Configure EMA alpha, relative-velocity lead, and miss hold."""
        self.alpha = max(0.0, min(float(alpha), 1.0))
        self.lead_s = max(0.0, float(lead_s))
        self.hold_s = max(0.0, float(hold_s))
        self._uv: tuple[float, float] | None = None
        self._rate: tuple[float, float] = (0.0, 0.0)
        self._last_t: float | None = None
        self._last_meas_t: float | None = None

    def update(
        self,
        measured: tuple[float, float] | None,
        now: float | None = None,
        uv_rate: tuple[float, float] | None = None,
    ) -> tuple[float, float] | None:
        """Blend ``measured`` and return the led centre with lead, or None."""
        t = time.monotonic() if now is None else float(now)
        if uv_rate is not None:
            self._rate = (float(uv_rate[0]), float(uv_rate[1]))
        ru, rv = self._rate
        self._last_t = t

        if measured is None:
            if (
                self._uv is None
                or self._last_meas_t is None
                or (t - self._last_meas_t) >= self.hold_s
            ):
                self._uv = None
                self._rate = (0.0, 0.0)
                self._last_meas_t = None
                return None
            u, v = self._uv
        else:
            self._last_meas_t = t
            u, v = float(measured[0]), float(measured[1])
            if self._uv is None:
                self._uv = (u, v)
            else:
                a = self.alpha
                pu, pv = self._uv
                self._uv = (a * u + (1.0 - a) * pu, a * v + (1.0 - a) * pv)
            u, v = self._uv

        lead = self.lead_s
        if not (math.isfinite(ru) and math.isfinite(rv)):
            ru, rv = 0.0, 0.0
            self._rate = (0.0, 0.0)
        return (u + lead * ru, v + lead * rv)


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
    cu, cv = float(center_uv[0]), float(center_uv[1])
    if not (math.isfinite(cu) and math.isfinite(cv)):
        return img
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
