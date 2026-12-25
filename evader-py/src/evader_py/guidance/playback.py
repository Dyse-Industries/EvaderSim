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


# Ray from rover pose to the endpoint (R_min, +-R_min) of a 90 deg full-lock turn:
# atan2(R_min, R_min) = pi / 4, independent of turning radius.
REVERSE_THRESHOLD_RAD = math.pi / 2.0


@dataclass(frozen=True)
class Waypoint:
    """One map-frame ENU waypoint and its feed-through speed."""

    index: int
    x: float
    y: float
    speed_mps: float


@dataclass(frozen=True)
class DriveCommand:
    """One pose-feedback drive command for the active waypoint."""

    index: int
    course_rad: float
    speed_mps: float
    steer: float
    throttle: float
    reversing: bool


class KTurnController:
    """Pose-feedback waypoint playback with reverse-and-turn outside the 90 deg turn ray."""

    def __init__(
        self,
        x: Sequence[float],
        y: Sequence[float],
        v: Sequence[float],
        params: RoverParams | None = None,
        *,
        arrival_radius_m: float = 1.25,
        reverse_threshold_rad: float = REVERSE_THRESHOLD_RAD,
        reverse_hysteresis_rad: float = 0.05,
    ) -> None:
        """Initialize waypoint playback from ENU positions and target speeds."""
        if not (len(x) == len(y) == len(v)):
            raise ValueError("x, y, and v must have equal length")
        if len(x) < 1:
            raise ValueError("trajectory needs at least one waypoint")
        waypoints: list[Waypoint] = []
        for i, (xi, yi, vi) in enumerate(zip(x, y, v, strict=True)):
            if not (math.isfinite(xi) and math.isfinite(yi) and math.isfinite(vi)) or vi <= 0.0:
                raise ValueError("samples must be finite and v must be positive")
            waypoints.append(Waypoint(index=i, x=float(xi), y=float(yi), speed_mps=float(vi)))
        self._waypoints = tuple(waypoints)
        self._params = params or RoverParams()
        self._arrival_radius_m = float(arrival_radius_m)
        self._reverse_threshold_rad = float(reverse_threshold_rad)
        self._reverse_hysteresis_rad = float(reverse_hysteresis_rad)
        self._idx = 0
        self._reversing = False

    @property
    def waypoints(self) -> tuple[Waypoint, ...]:
        """Ordered sequence of playback waypoints."""
        return self._waypoints

    @property
    def index(self) -> int:
        """Index of the current active waypoint."""
        return self._idx

    @property
    def params(self) -> RoverParams:
        """Rover model parameters used to compute commands."""
        return self._params

    def step(self, x: float, y: float, yaw_rad: float) -> DriveCommand | None:
        """Compute steer and throttle from rover ENU pose ``(x, y, yaw_rad)``.

        Advances through waypoints within ``arrival_radius_m`` and returns None
        once the final waypoint is reached.
        """
        while self._idx < len(self._waypoints):
            wp = self._waypoints[self._idx]
            if math.hypot(wp.x - x, wp.y - y) <= self._arrival_radius_m:
                self._idx += 1
                self._reversing = False
            else:
                break
        if self._idx >= len(self._waypoints):
            return None

        wp = self._waypoints[self._idx]
        bearing = math.atan2(wp.y - y, wp.x - x)
        err = _wrap_pi(bearing - yaw_rad)
        if not self._reversing and abs(err) > self._reverse_threshold_rad:
            self._reversing = True
        elif self._reversing and abs(err) < max(
            0.0, self._reverse_threshold_rad - self._reverse_hysteresis_rad
        ):
            self._reversing = False

        mag = _clamp(wp.speed_mps / self._params.top_speed_mps, 0.0, 1.0)
        if self._reversing:
            throttle = -mag
            rear_err = _wrap_pi(err - math.pi)
            g_rev = (
                self._params.steer_gain_rev_left
                if -rear_err >= 0.0
                else self._params.steer_gain_rev_right
            )
            steer = _clamp(-rear_err / (self._params.max_steer_rad * g_rev), -1.0, 1.0)
        else:
            throttle = mag
            g_fwd = (
                self._params.steer_gain_fwd_left
                if err >= 0.0
                else self._params.steer_gain_fwd_right
            )
            steer = _clamp(err / (self._params.max_steer_rad * g_fwd), -1.0, 1.0)

        return DriveCommand(
            index=wp.index,
            course_rad=bearing,
            speed_mps=wp.speed_mps,
            steer=steer,
            throttle=throttle,
            reversing=self._reversing,
        )
