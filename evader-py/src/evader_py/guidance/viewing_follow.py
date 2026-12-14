#!/usr/bin/env python
"""Quad follow controller: where the quad should be to view the rover, and the
velocity and yaw-rate command that takes it there.

Pure functions, no ROS. The ROS setpoint controller imports this module and
calls ``follow_command`` once per new rover estimate, so the command never runs
faster than the estimator (Mr Scott, 2026-12-03).

Frames: the map is ENU (x east, y north, z up), the frame of ``/ugv/odom`` and
of mavros ``local_position``. Headings are from +x toward +y. The command is
the ENU velocity and the ENU yaw rate that mavros ``setpoint_velocity/cmd_vel``
takes.

The law, from ``Proposal: quad follow controller``:

- viewing setpoint: the rover's position, moved back along its direction of
  travel by ``trail(speed)``, a table the caller supplies (the curve is open);
- horizontal velocity = kp (setpoint - quad) + kff (rover velocity), capped;
- vertical velocity = kz (height_m - quad z), capped. The height is above the
  map origin, not above the rover's PnP height, because the PnP range is the
  noisy part of a fix (about 1.4 m at the 95th percentile at 20 m in the host
  study of the dual triangle);
- yaw rate = k_yaw x quad ground speed x wrap(course - heading), capped.

No gain here is tuned. Every value comes from the caller.
"""

from __future__ import annotations

import itertools
import math
from collections.abc import Sequence
from dataclasses import dataclass

FOLLOW = "follow"
HOLD = "hold"
RELEASE = "release"


@dataclass(frozen=True)
class FollowGains:
    """Gains, speed caps, and the trail table of rover speed against distance."""

    kp: float  # 1/s, horizontal position gain
    kff: float  # rover-velocity feed-forward, 0..1
    kz: float  # 1/s, height gain
    height_m: float  # follow height above the map origin
    v_max: float  # m/s, horizontal speed cap
    vz_max: float  # m/s, vertical speed cap
    k_yaw: float  # 1/m, yaw rate per (m/s of ground speed x rad of course error)
    yaw_rate_max: float  # rad/s
    trail: tuple[tuple[float, float], ...]  # (rover speed m/s, trail distance m), speeds ascending

    def __post_init__(self) -> None:
        """Require positive finite gains and caps, feed-forward in 0..1, and an ascending trail."""
        for name in ("kp", "kz", "height_m", "v_max", "vz_max", "yaw_rate_max"):
            value = getattr(self, name)
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(f"{name} must be finite and positive")
        if not (0.0 <= self.kff <= 1.0):
            raise ValueError("kff must be in 0..1")
        if not math.isfinite(self.k_yaw) or self.k_yaw < 0.0:
            raise ValueError("k_yaw must be finite and non-negative")
        require_trail(self.trail)


@dataclass(frozen=True)
class RoverEstimate:
    """Rover position and heading in the map. ``speed`` is signed along the heading; nan when the
    estimator gives none (it publishes no velocity until the filter is wired).
    """

    x: float
    y: float
    heading: float
    speed: float = math.nan


@dataclass(frozen=True)
class QuadState:
    """Map position, heading, and horizontal velocity of the quad."""

    x: float
    y: float
    z: float
    heading: float
    vx: float
    vy: float


@dataclass(frozen=True)
class Command:
    """ENU velocity and ENU yaw rate."""

    vx: float
    vy: float
    vz: float
    yaw_rate: float


STOP = Command(0.0, 0.0, 0.0, 0.0)


def wrap(angle: float) -> float:
    """Angle folded into (-pi, pi]."""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def require_trail(trail: Sequence[tuple[float, float]]) -> tuple[tuple[float, float], ...]:
    """The trail table, or a ``ValueError`` when it is empty or not ascending."""
    table = tuple((float(speed), float(distance)) for speed, distance in trail)
    if not table:
        raise ValueError("trail needs at least one (speed, distance) point")
    speeds = [speed for speed, _ in table]
    if any(b <= a for a, b in itertools.pairwise(speeds)) or any(speed < 0.0 for speed in speeds):
        raise ValueError("trail speeds must be non-negative and strictly ascending")
    if any(not math.isfinite(distance) or distance < 0.0 for _, distance in table):
        raise ValueError("trail distances must be finite and non-negative")
    return table


def trail_distance(speed: float, table: Sequence[tuple[float, float]]) -> float:
    """Linear in |speed| between table points, held flat past either end."""
    s = abs(speed)
    if s <= table[0][0]:
        return table[0][1]
    for (s0, d0), (s1, d1) in itertools.pairwise(table):
        if s <= s1:
            return d0 + (d1 - d0) * (s - s0) / (s1 - s0)
    return table[-1][1]


def viewing_point(
    rover: RoverEstimate, trail: Sequence[tuple[float, float]]
) -> tuple[float, float]:
    """Horizontal point behind the rover along its direction of travel. Unknown speed counts as zero."""
    speed = rover.speed if math.isfinite(rover.speed) else 0.0
    travel = rover.heading + (math.pi if speed < 0.0 else 0.0)
    distance = trail_distance(speed, trail)
    return rover.x - distance * math.cos(travel), rover.y - distance * math.sin(travel)


def viewing_setpoint(rover: RoverEstimate, gains: FollowGains) -> tuple[float, float]:
    """``viewing_point`` for a command that already carries a trail table."""
    return viewing_point(rover, gains.trail)


def follow_command(rover: RoverEstimate, quad: QuadState, gains: FollowGains) -> Command:
    """Velocity and yaw-rate command that takes the quad to the viewing setpoint."""
    sx, sy = viewing_setpoint(rover, gains)
    vx = gains.kp * (sx - quad.x)
    vy = gains.kp * (sy - quad.y)
    if math.isfinite(rover.speed):
        vx += gains.kff * rover.speed * math.cos(rover.heading)
        vy += gains.kff * rover.speed * math.sin(rover.heading)
    norm = math.hypot(vx, vy)
    if norm > gains.v_max:
        vx, vy = vx * gains.v_max / norm, vy * gains.v_max / norm
    vz = max(-gains.vz_max, min(gains.vz_max, gains.kz * (gains.height_m - quad.z)))
    return Command(vx, vy, vz, yaw_rate(quad, gains))


def yaw_rate(quad: QuadState, gains: FollowGains) -> float:
    """Turn toward the quad's own course, harder the faster it moves. Zero at hover."""
    speed = math.hypot(quad.vx, quad.vy)
    if speed == 0.0:
        return 0.0
    rate = gains.k_yaw * speed * wrap(math.atan2(quad.vy, quad.vx) - quad.heading)
    return max(-gains.yaw_rate_max, min(gains.yaw_rate_max, rate))


def decide(
    guided: bool, armed: bool, track_locked: bool, estimate_age_s: float, stale_s: float
) -> str:
    """RELEASE when the quad is not armed in GUIDED (the trainee or a failsafe has it); HOLD
    when the last rover estimate is older than ``stale_s``; else FOLLOW.

    ``track_locked`` is accepted for callers that still publish lock state, but a brief
    vision gap must not zero the velocity command while a fresh ``/ugv/odom`` remains.
    """
    if not (guided and armed):
        return RELEASE
    _ = track_locked
    if not math.isfinite(estimate_age_s) or estimate_age_s > stale_s:
        return HOLD
    return FOLLOW


FOLLOW_DEFAULT_BASE = "viewing_follow_v1"


def follow_descriptor(gains: FollowGains, *, base: str = FOLLOW_DEFAULT_BASE) -> dict:
    """Build the ``follow`` controller descriptor (omits ``noise``)."""
    return {
        "name": "follow",
        "base": base,
        "params": {
            "kp_per_s": float(gains.kp),
            "kff": float(gains.kff),
            "kz_per_s": float(gains.kz),
            "height_m": float(gains.height_m),
            "v_max_mps": float(gains.v_max),
            "vz_max_mps": float(gains.vz_max),
            "k_yaw_per_m": float(gains.k_yaw),
            "yaw_rate_max_radps": float(gains.yaw_rate_max),
            "trail": [{"speed_mps": float(s), "trail_m": float(d)} for s, d in gains.trail],
        },
    }


def follow_from_descriptor(desc: dict) -> FollowGains:
    """Validate and convert a ``follow`` descriptor to ``FollowGains``."""
    p = desc["params"]
    trail = tuple((float(pt["speed_mps"]), float(pt["trail_m"])) for pt in p["trail"])
    return FollowGains(
        kp=float(p["kp_per_s"]),
        kff=float(p["kff"]),
        kz=float(p["kz_per_s"]),
        height_m=float(p["height_m"]),
        v_max=float(p["v_max_mps"]),
        vz_max=float(p["vz_max_mps"]),
        k_yaw=float(p["k_yaw_per_m"]),
        yaw_rate_max=float(p["yaw_rate_max_radps"]),
        trail=trail,
    )


def save_follow(gains: FollowGains, path: object, *, base: str = FOLLOW_DEFAULT_BASE) -> dict:
    """Write ``models/follow.json`` to ``path``."""
    from pathlib import Path

    from evader_py.host.descriptors import write_descriptor

    desc = follow_descriptor(gains, base=base)
    write_descriptor(desc, Path(path))
    return desc


def load_follow(path: object) -> tuple[FollowGains, dict]:
    """Read and validate ``(FollowGains, descriptor)`` from ``models/follow.json``."""
    from pathlib import Path

    from evader_py.host.descriptors import read_descriptor

    desc = read_descriptor(Path(path))
    return follow_from_descriptor(desc), desc
