"""Open-loop steer/throttle schedule for a map-frame [x, y, v] polyline.

Pure function. No ROS. x is east and y is north, the map frame of
``/ugv/odom``. Course is atan2(dy, dx), zero along +x, the yaw convention of
:class:`evader_py.vehicles.rover.Rover`.

Each segment is the constant-curvature arc that leaves the previous exit
heading and ends on the next sample. The stick commands are the rover model's
steady-state inverse for that arc and speed: steer and speed lags are ignored.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass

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


def playback_schedule(
    x: Sequence[float],
    y: Sequence[float],
    v: Sequence[float],
    initial_course_rad: float,
    params: RoverParams | None = None,
) -> list[DriveSegment]:
    """Build segment commands from the samples and the spawn course.

    ``course_rad`` is the segment's exit heading. Steer saturates when the arc
    is tighter than the model's maximum steer angle; the car then misses the
    sample and the schedule does not correct it.
    """
    p = params or RoverParams()
    if not (len(x) == len(y) == len(v)):
        raise ValueError("x, y, and v must have equal length")
    if len(x) < 2:
        raise ValueError("trajectory needs at least two samples")
    if not math.isfinite(initial_course_rad):
        raise ValueError("initial course must be finite")
    samples = []
    for xi, yi, vi in zip(x, y, v, strict=True):
        if not (math.isfinite(xi) and math.isfinite(yi) and math.isfinite(vi)) or vi <= 0.0:
            raise ValueError("samples must be finite and v must be positive")
        samples.append((float(xi), float(yi), float(vi)))

    segments: list[DriveSegment] = []
    heading = float(initial_course_rad)
    for i in range(len(samples) - 1):
        x0, y0, _v0 = samples[i]
        x1, y1, speed = samples[i + 1]
        chord = math.hypot(x1 - x0, y1 - y0)
        if chord < 1e-6:
            continue
        half = _wrap_pi(math.atan2(y1 - y0, x1 - x0) - heading)
        if abs(half) > math.pi - 1e-3:
            raise ValueError(f"sample {i + 1} is directly behind the car")
        turn = 2.0 * half
        arc = chord if abs(half) < 1e-9 else chord * half / math.sin(half)
        curvature = turn / arc
        steer_rad = math.atan(curvature * p.wheelbase_m)
        heading = _wrap_pi(heading + turn)
        segments.append(
            DriveSegment(
                index=i + 1,
                course_rad=heading,
                speed_mps=speed,
                steer=_clamp(steer_rad / p.max_steer_rad, -1.0, 1.0),
                throttle=_clamp(speed / p.top_speed_mps, 0.0, 1.0),
                duration_s=arc / speed,
            )
        )
    if not segments:
        raise ValueError("trajectory has no positive-length segment")
    return segments
