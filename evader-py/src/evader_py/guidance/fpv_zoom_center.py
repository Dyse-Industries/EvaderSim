"""EMA zoom centre with relative-velocity lead.

Same filter the FPV page uses (``evader_operator.fpv_led_zoom``). Kept here so
host analysis can replay it without importing the web UI package.
"""

from __future__ import annotations

import math
import time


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
