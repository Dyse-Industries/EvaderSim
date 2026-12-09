"""The bore IR frame as the measurement model predicts it, and its comparison with a real frame.

:func:`render_ir` draws a mono8 frame from a rover pose and the camera pose alone: a flat
background and one LED disk per layout point, projected through the same pinhole and
distortion as the estimator's pixel prediction. It has the size and encoding of
``/uav/bore_ir/image_raw``, so ``real - reproduction`` is a pixel residual.

:func:`compare_leds` checks a real frame against the reproduction, one LED at a time: the
location (centroid offset) and the brightness, as the equivalent saturated area. A disk's
area falls as one over depth squared, so the area ratio across depths is the check that
intensity and distance follow the model.

The LED model is the sim stand-in in ``evader_description/urdf/rover.urdf.xacro``: a flat
emissive disk on the beacon's up axis, saturated in the image. It is not a measured lamp.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from evader_py.estimation.defaults import SIM_LED_RADIUS_M
from evader_py.geom.pinhole_frames import CameraGeometry, project_points, yaw_rotation


@dataclass(frozen=True)
class LedSpotModel:
    """How one LED looks in the bore IR image.

    ``radius_m``: disk radius, the URDF stand-in. ``spot_dn``: level inside the disk
    (saturated). ``background_dn``: level everywhere else. ``supersample``: subpixels per
    pixel edge for the disk's edge coverage. ``rim_points``: polygon points on the rim.
    """

    radius_m: float = SIM_LED_RADIUS_M
    spot_dn: float = 255.0
    background_dn: float = 1.0
    supersample: int = 8
    rim_points: int = 32


@dataclass(frozen=True)
class RenderedLed:
    """One LED drawn into the reproduction. Pixels are (u, v).

    ``area_px``: summed edge coverage, the disk's area in pixels. ``box``: the
    ``(u0, v0, u1, v1)`` pixel window it was drawn in (end exclusive).
    """

    led_id: int
    depth_m: float
    centroid_px: tuple[float, float]
    area_px: float
    box: tuple[int, int, int, int]


@dataclass(frozen=True)
class LedComparison:
    """One LED of a real frame against its reproduction.

    ``area_ratio``: measured over predicted equivalent saturated area; 1 when the brightness
    matches the model at this depth. ``offset_px``: measured minus predicted centroid,
    NaN when nothing bright is in the window.
    """

    led_id: int
    depth_m: float
    predicted_area_px: float
    measured_area_px: float
    area_ratio: float
    predicted_centroid_px: tuple[float, float]
    measured_centroid_px: tuple[float, float]
    offset_px: tuple[float, float]

    @property
    def offset_norm_px(self) -> float:
        """Length of the centroid offset; NaN when the LED was not seen."""
        return float(math.hypot(*self.offset_px))


def led_disks_optical(
    pose_xy_yaw: tuple[float, float, float],
    layout_body: np.ndarray,
    beacon_height_m: float,
    camera_position_m: np.ndarray,
    rotation_map_from_optical: np.ndarray,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """LED centres and the two disk axes, in the optical frame.

    The beacon frame sits at ``(x, y, beacon_height_m)`` with yaw only, as in the estimator's
    pixel prediction. The disks lie in the beacon's horizontal plane. Returns ``centres``
    (n, 3), ``axis_a`` and ``axis_b`` (3,): unit vectors spanning the disk plane.
    """
    x, y, yaw = (float(v) for v in pose_xy_yaw)
    rotation = np.asarray(rotation_map_from_optical, dtype=float).reshape(3, 3)
    camera = np.asarray(camera_position_m, dtype=float).reshape(3)
    yaw_r = yaw_rotation(yaw)
    layout = np.asarray(layout_body, dtype=float).reshape(-1, 3)
    points_map = np.array([x, y, float(beacon_height_m)]) + layout @ yaw_r.T
    centres = (points_map - camera) @ rotation
    axis_a = rotation.T @ yaw_r[:, 0]
    axis_b = rotation.T @ yaw_r[:, 1]
    return centres, axis_a, axis_b


def render_ir(
    pose_xy_yaw: tuple[float, float, float],
    layout_body: np.ndarray,
    beacon_height_m: float,
    camera_position_m: np.ndarray,
    rotation_map_from_optical: np.ndarray,
    geometry: CameraGeometry,
    model: LedSpotModel | None = None,
) -> tuple[np.ndarray, list[RenderedLed]]:
    """The mono8 frame the measurement model predicts, and the LEDs drawn into it.

    An LED is drawn when its whole rim is in front of the camera, its disk faces the camera,
    and some of it falls inside the image. Disk edges are anti-aliased by area coverage.
    """
    model = model or LedSpotModel()
    image = np.full((geometry.height, geometry.width), float(model.background_dn), np.float32)
    centres, axis_a, axis_b = led_disks_optical(
        pose_xy_yaw, layout_body, beacon_height_m, camera_position_m, rotation_map_from_optical
    )
    normal = np.cross(axis_a, axis_b)
    angles = np.linspace(0.0, 2.0 * math.pi, model.rim_points, endpoint=False)
    ring = np.outer(np.cos(angles), axis_a) + np.outer(np.sin(angles), axis_b)
    leds: list[RenderedLed] = []
    for led_id, centre in enumerate(centres):
        rim = centre + model.radius_m * ring
        if np.any(rim[:, 2] <= 0.0) or float(normal @ centre) >= 0.0:
            continue  # behind the camera, or the disk faces away
        rim_px = project_points(rim, geometry.matrix(), geometry.dist)
        drawn = _draw_disk(image, rim_px, model)
        if drawn is not None:
            centroid, area, box = drawn
            leds.append(RenderedLed(led_id, float(centre[2]), centroid, area, box))
    return np.clip(np.rint(image), 0, 255).astype(np.uint8), leds


def _draw_disk(
    image: np.ndarray, rim_px: np.ndarray, model: LedSpotModel
) -> tuple[tuple[float, float], float, tuple[int, int, int, int]] | None:
    """Fill one projected rim into ``image``; None when it misses the image."""
    height, width = image.shape
    u0 = max(0, math.floor(rim_px[:, 0].min()) - 1)
    v0 = max(0, math.floor(rim_px[:, 1].min()) - 1)
    u1 = min(width, math.ceil(rim_px[:, 0].max()) + 2)
    v1 = min(height, math.ceil(rim_px[:, 1].max()) + 2)
    if u1 <= u0 or v1 <= v0:
        return None
    s = int(model.supersample)
    # Subpixel centres; pixel u spans [u - 0.5, u + 0.5].
    offsets = (np.arange(s) + 0.5) / s - 0.5
    us = (np.arange(u0, u1)[:, None] + offsets).ravel()
    vs = (np.arange(v0, v1)[:, None] + offsets).ravel()
    grid_u, grid_v = np.meshgrid(us, vs)
    inside = _inside_convex(rim_px, grid_u.ravel(), grid_v.ravel()).reshape(grid_u.shape)
    coverage = inside.reshape(v1 - v0, s, u1 - u0, s).mean(axis=(1, 3))
    area = float(coverage.sum())
    if area <= 0.0:
        return None
    level = model.background_dn + (model.spot_dn - model.background_dn) * coverage
    patch = image[v0:v1, u0:u1]
    np.maximum(patch, level, out=patch)
    pv, pu = np.mgrid[v0:v1, u0:u1]
    centroid = (float((pu * coverage).sum() / area), float((pv * coverage).sum() / area))
    return centroid, area, (u0, v0, u1, v1)


def _inside_convex(polygon: np.ndarray, u: np.ndarray, v: np.ndarray) -> np.ndarray:
    """True for points inside a convex polygon of either winding."""
    a = polygon
    b = np.roll(polygon, -1, axis=0)
    cross = (b[:, 0, None] - a[:, 0, None]) * (v[None] - a[:, 1, None]) - (
        b[:, 1, None] - a[:, 1, None]
    ) * (u[None] - a[:, 0, None])
    return np.all(cross >= 0.0, axis=0) | np.all(cross <= 0.0, axis=0)


def ir_difference(real: np.ndarray, reproduction: np.ndarray) -> np.ndarray:
    """``real - reproduction`` as int16, the pixel residual of the measurement model."""
    return real.astype(np.int16) - reproduction.astype(np.int16)


def compare_leds(
    real: np.ndarray,
    leds: list[RenderedLed],
    model: LedSpotModel | None = None,
    margin_px: int = 3,
) -> list[LedComparison]:
    """Each rendered LED against the real frame, in its window grown by ``margin_px``.

    The local background is the median of the window's border, so the rover body around the
    LEDs (not in the model) does not count as LED light. The measured area is
    ``sum(clip((I - background) / (spot_dn - background), 0, 1))``, the same quantity as the
    rendered coverage, and the measured centroid is weighted by it. A pixel counts only for
    the LED whose predicted centroid is nearest, so close neighbours do not leak in.
    """
    model = model or LedSpotModel()
    height, width = real.shape[:2]
    out = []
    for led in leds:
        u0, v0, u1, v1 = led.box
        u0, v0 = max(0, u0 - margin_px), max(0, v0 - margin_px)
        u1, v1 = min(width, u1 + margin_px), min(height, v1 + margin_px)
        window = real[v0:v1, u0:u1].astype(np.float64)
        border = np.concatenate([window[0], window[-1], window[1:-1, 0], window[1:-1, -1]])
        background = float(np.median(border))
        span = max(model.spot_dn - background, 1.0)
        weight = np.clip((window - background) / span, 0.0, 1.0)
        vs, us = np.mgrid[v0:v1, u0:u1]
        weight[~_nearest_to(led, leds, us, vs)] = 0.0
        measured = float(weight.sum())
        if measured > 0.0:
            centroid = (
                float((us * weight).sum() / measured),
                float((vs * weight).sum() / measured),
            )
        else:
            centroid = (math.nan, math.nan)
        out.append(
            LedComparison(
                led_id=led.led_id,
                depth_m=led.depth_m,
                predicted_area_px=led.area_px,
                measured_area_px=measured,
                area_ratio=measured / led.area_px,
                predicted_centroid_px=led.centroid_px,
                measured_centroid_px=centroid,
                offset_px=(centroid[0] - led.centroid_px[0], centroid[1] - led.centroid_px[1]),
            )
        )
    return out


def _nearest_to(
    led: RenderedLed, leds: list[RenderedLed], us: np.ndarray, vs: np.ndarray
) -> np.ndarray:
    """Pixels nearer to ``led``'s predicted centroid than to any other LED's."""
    own = np.hypot(us - led.centroid_px[0], vs - led.centroid_px[1])
    keep = np.ones(us.shape, bool)
    for other in leds:
        if other.led_id != led.led_id:
            keep &= own <= np.hypot(us - other.centroid_px[0], vs - other.centroid_px[1])
    return keep
