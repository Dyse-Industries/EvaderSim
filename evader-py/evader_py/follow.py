#!/usr/bin/env python
"""Quad follow controller: where the quad should be to view the car, and the
velocity and yaw-rate command that takes it there.

Pure functions, no ROS. The ROS goal server imports this module and calls
``follow_command`` once per new car estimate, so the controller never runs
faster than the estimator (Mr Scott, 2026-12-03).

Frames: the map is ENU (x east, y north, z up), the frame of ``/ugv/odom`` and
of mavros ``local_position``. Headings are from +x toward +y. The command is
the ENU velocity and the ENU yaw rate that mavros ``setpoint_velocity/cmd_vel``
takes.

The law, from ``Proposal: quad follow controller``:

- viewing setpoint: the car's position, moved back along its direction of
  travel by ``trail(speed)``, a table the caller supplies (the curve is open);
- horizontal velocity = kp (setpoint - quad) + kff (car velocity), capped;
- vertical velocity = kz (height_m - quad z), capped. The height is above the
  map origin, not above the car's PnP height, because the PnP range is the
  noisy part of a fix (about 1.4 m at the 95th percentile at 20 m in the host
  study of the dual triangle);
- yaw rate = k_yaw x quad ground speed x wrap(course - heading), capped.

No gain here is tuned. Every value comes from the caller.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Sequence, Tuple

FOLLOW = "follow"
HOLD = "hold"
RELEASE = "release"


@dataclass(frozen=True)
class FollowGains:
    kp: float                 # 1/s, horizontal position gain
    kff: float                # car-velocity feed-forward, 0..1
    kz: float                 # 1/s, height gain
    height_m: float           # follow height above the map origin
    v_max: float              # m/s, horizontal speed cap
    vz_max: float             # m/s, vertical speed cap
    k_yaw: float              # 1/m, yaw rate per (m/s of ground speed x rad of course error)
    yaw_rate_max: float       # rad/s
    trail: Tuple[Tuple[float, float], ...]   # (car speed m/s, trail distance m), speeds ascending

    def __post_init__(self) -> None:
        for name in ("kp", "kz", "height_m", "v_max", "vz_max", "yaw_rate_max"):
            value = getattr(self, name)
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(f"{name} must be finite and positive")
        if not (0.0 <= self.kff <= 1.0):
            raise ValueError("kff must be in 0..1")
        if not math.isfinite(self.k_yaw) or self.k_yaw < 0.0:
            raise ValueError("k_yaw must be finite and non-negative")
        if not self.trail:
            raise ValueError("trail needs at least one (speed, distance) point")
        speeds = [s for s, _ in self.trail]
        if any(b <= a for a, b in zip(speeds, speeds[1:])) or any(s < 0.0 for s in speeds):
            raise ValueError("trail speeds must be non-negative and strictly ascending")
        if any(not math.isfinite(d) or d < 0.0 for _, d in self.trail):
            raise ValueError("trail distances must be finite and non-negative")


@dataclass(frozen=True)
class CarEstimate:
    """Car position and heading in the map. ``speed`` is signed along the heading; nan when the
    estimator gives none (it publishes no velocity until the filter is wired)."""

    x: float
    y: float
    heading: float
    speed: float = math.nan


@dataclass(frozen=True)
class QuadState:
    x: float
    y: float
    z: float
    heading: float
    vx: float
    vy: float


@dataclass(frozen=True)
class Command:
    vx: float
    vy: float
    vz: float
    yaw_rate: float


STOP = Command(0.0, 0.0, 0.0, 0.0)


def wrap(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def trail_distance(speed: float, table: Sequence[Tuple[float, float]]) -> float:
    """Linear in |speed| between table points, held flat past either end."""
    s = abs(speed)
    if s <= table[0][0]:
        return table[0][1]
    for (s0, d0), (s1, d1) in zip(table, table[1:]):
        if s <= s1:
            return d0 + (d1 - d0) * (s - s0) / (s1 - s0)
    return table[-1][1]


def viewing_setpoint(car: CarEstimate, gains: FollowGains) -> Tuple[float, float]:
    """Horizontal point behind the car along its direction of travel. Unknown speed counts as zero."""
    speed = car.speed if math.isfinite(car.speed) else 0.0
    travel = car.heading + (math.pi if speed < 0.0 else 0.0)
    d = trail_distance(speed, gains.trail)
    return car.x - d * math.cos(travel), car.y - d * math.sin(travel)


def follow_command(car: CarEstimate, quad: QuadState, gains: FollowGains) -> Command:
    sx, sy = viewing_setpoint(car, gains)
    vx = gains.kp * (sx - quad.x)
    vy = gains.kp * (sy - quad.y)
    if math.isfinite(car.speed):
        vx += gains.kff * car.speed * math.cos(car.heading)
        vy += gains.kff * car.speed * math.sin(car.heading)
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


def decide(guided: bool, armed: bool, track_locked: bool, estimate_age_s: float, stale_s: float) -> str:
    """RELEASE when the quad is not armed in GUIDED (the trainee or a failsafe has it); HOLD
    when the track is not locked or the last estimate is older than ``stale_s``; else FOLLOW."""
    if not (guided and armed):
        return RELEASE
    if not track_locked or not math.isfinite(estimate_age_s) or estimate_age_s > stale_s:
        return HOLD
    return FOLLOW


def self_check() -> None:
    """Algebra on round numbers. Not a flight trial and not a tuning."""
    g = FollowGains(kp=0.5, kff=0.0, kz=0.5, height_m=20.0, v_max=5.0, vz_max=1.0,
                    k_yaw=0.5, yaw_rate_max=1.0, trail=((0.0, 0.0), (10.0, 20.0)))
    if trail_distance(5.0, g.trail) != 10.0 or trail_distance(-5.0, g.trail) != 10.0:
        raise AssertionError("trail interpolation")
    if trail_distance(20.0, g.trail) != 20.0 or trail_distance(0.0, g.trail) != 0.0:
        raise AssertionError("trail ends")
    car = CarEstimate(10.0, 0.0, 0.0, 5.0)
    if viewing_setpoint(car, g) != (0.0, 0.0):
        raise AssertionError("setpoint is not behind the car")
    back = viewing_setpoint(CarEstimate(10.0, 0.0, 0.0, -5.0), g)
    if abs(back[0] - 20.0) > 1e-12:
        raise AssertionError("reversing car: setpoint should be behind its motion")
    if viewing_setpoint(CarEstimate(1.0, 2.0, 0.3), g) != (1.0, 2.0):
        raise AssertionError("unknown speed should put the setpoint over the car")
    quad = QuadState(0.0, 0.0, 20.0, 0.0, 0.0, 0.0)
    if follow_command(car, quad, g) != STOP:
        raise AssertionError("quad on the setpoint at height should be told to stop")
    c = follow_command(CarEstimate(4.0, 0.0, 0.0), quad, g)
    if abs(c.vx - 2.0) > 1e-12 or c.vy != 0.0:
        raise AssertionError("proportional term")
    c = follow_command(CarEstimate(100.0, 0.0, 0.0), quad, g)
    if abs(math.hypot(c.vx, c.vy) - g.v_max) > 1e-12:
        raise AssertionError("speed cap")
    ff = FollowGains(**{**g.__dict__, "kff": 1.0})
    c = follow_command(CarEstimate(10.0, 0.0, math.pi / 2, 5.0), QuadState(10.0, -10.0, 20.0, 0.0, 0.0, 0.0), ff)
    if abs(c.vx) > 1e-12 or abs(c.vy - 5.0) > 1e-12:
        raise AssertionError("feed-forward along the car's heading")
    c = follow_command(CarEstimate(0.0, 0.0, 0.0), QuadState(0.0, 0.0, 10.0, 0.0, 0.0, 0.0), g)
    if c.vz != g.vz_max:
        raise AssertionError("climb is capped")
    if yaw_rate(QuadState(0, 0, 20, 0.0, 0.0, 0.0), g) != 0.0:
        raise AssertionError("no yaw at hover")
    if abs(yaw_rate(QuadState(0, 0, 20, 0.0, 0.0, 0.2), g) - 0.5 * 0.2 * math.pi / 2) > 1e-12:
        raise AssertionError("yaw rate scales with speed and course error")
    if yaw_rate(QuadState(0, 0, 20, 0.0, 0.0, 8.0), g) != g.yaw_rate_max:
        raise AssertionError("yaw rate cap")
    if yaw_rate(QuadState(0, 0, 20, math.radians(170), -1.0, -0.1), g) <= 0.0:
        raise AssertionError("yaw should take the short way across +-180")
    if decide(False, True, True, 0.0, 0.5) != RELEASE or decide(True, False, True, 0.0, 0.5) != RELEASE:
        raise AssertionError("not GUIDED or not armed must release")
    if decide(True, True, False, 0.0, 0.5) != HOLD or decide(True, True, True, 0.6, 0.5) != HOLD:
        raise AssertionError("lost or stale must hold")
    if decide(True, True, True, math.nan, 0.5) != HOLD or decide(True, True, True, 0.1, 0.5) != FOLLOW:
        raise AssertionError("decide")
    print("follow self_check passed")
