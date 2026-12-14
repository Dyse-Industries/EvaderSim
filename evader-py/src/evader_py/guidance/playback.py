"""Open-loop steer and throttle for a map-frame [x, y, v] polyline.

Pure function. No ROS. x is east and y is north, the map frame of
``/ugv/odom``. Course is atan2(dy, dx), zero along +x, the yaw convention of
:class:`evader_py.vehicles.rover.Rover`.

Each leg is the straight chord to the next sample. ``v`` is the speed on that
leg and the chord is its direction. Steer is the heading change onto that
direction. A chord behind the nose is a straight reverse, steer zero and a
negative throttle. The rover is not required to pass through the samples.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass, replace

from evader_py.estimation.description import rover_drive_limits
from evader_py.vehicles.rover import RoverParams


@dataclass(frozen=True)
class DriveSegment:
    """One piecewise-constant command held for ``duration_s``."""

    index: int
    course_rad: float
    speed_mps: float
    steer: float
    throttle: float
    duration_s: float


def _wrap_pi(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def _clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def playback_params(urdf: str) -> RoverParams:
    """``RoverParams`` with the top speed and steer limit of the rover that ``urdf`` describes."""
    top_speed_mps, max_steer_rad = rover_drive_limits(urdf)
    return replace(RoverParams(), top_speed_mps=top_speed_mps, max_steer_rad=max_steer_rad)


def playback_schedule(
    x: Sequence[float],
    y: Sequence[float],
    v: Sequence[float],
    initial_course_rad: float,
    params: RoverParams | None = None,
) -> list[DriveSegment]:
    """One command per chord: its direction, its speed, and the steer onto it.

    ``course_rad`` is the chord direction. A heading change of more than a
    right angle backs up that chord with zero steer. The nose heading used for
    the next leg is the direction just driven, and stays put on a reverse.
    """
    if not (len(x) == len(y) == len(v)):
        raise ValueError("x, y, and v must have equal length")
    if len(x) < 2:
        raise ValueError("trajectory needs at least two samples")
    if not math.isfinite(initial_course_rad):
        raise ValueError("initial course must be finite")
    samples: list[tuple[float, float, float]] = []
    for xi, yi, vi in zip(x, y, v, strict=True):
        if not (math.isfinite(xi) and math.isfinite(yi) and math.isfinite(vi)) or vi <= 0.0:
            raise ValueError("samples must be finite and v must be positive")
        samples.append((float(xi), float(yi), float(vi)))

    p = params or RoverParams()
    segments: list[DriveSegment] = []
    heading = float(initial_course_rad)
    for i in range(len(samples) - 1):
        x0, y0, _v0 = samples[i]
        x1, y1, speed = samples[i + 1]
        chord = math.hypot(x1 - x0, y1 - y0)
        if chord < 1e-6:
            continue
        bearing = math.atan2(y1 - y0, x1 - x0)
        half = _wrap_pi(bearing - heading)
        throttle = _clamp(speed / p.top_speed_mps, 0.0, 1.0)
        if abs(half) > math.pi / 2.0:
            steer = 0.0
            throttle = -throttle
        else:
            steer = _clamp(half / p.max_steer_rad, -1.0, 1.0)
            heading = bearing
        segments.append(
            DriveSegment(
                index=i + 1,
                course_rad=bearing,
                speed_mps=speed,
                steer=steer,
                throttle=throttle,
                duration_s=chord / speed,
            )
        )
    if not segments:
        raise ValueError("trajectory has no positive-length segment")
    return segments


def active_segment(segments: Sequence[DriveSegment], t_s: float) -> DriveSegment | None:
    """The segment playing ``t_s`` seconds after the first one started. None before 0 or past the end."""
    if not math.isfinite(t_s) or t_s < 0.0:
        return None
    end = 0.0
    for seg in segments:
        end += seg.duration_s
        if t_s < end:
            return seg
    return None
