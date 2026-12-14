#!/usr/bin/env python
"""Quad spectator controller: viewing setpoint and horizontal velocity + altitude + yaw-rate command.

Pure Python, no ROS. Frames are map ENU (x east, y north, z up); headings are from +x toward +y.
"""

from __future__ import annotations

import itertools
import math
from collections.abc import Sequence
from dataclasses import dataclass


def _wrap(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def _require_trail(trail: Sequence[tuple[float, float]]) -> tuple[tuple[float, float], ...]:
    table = tuple((float(speed), float(distance)) for speed, distance in trail)
    if not table:
        raise ValueError("trail needs at least one (speed, distance) point")
    speeds = [speed for speed, _ in table]
    if any(b <= a for a, b in itertools.pairwise(speeds)) or any(speed < 0.0 for speed in speeds):
        raise ValueError("trail speeds must be non-negative and strictly ascending")
    if any(not math.isfinite(distance) or distance < 0.0 for _, distance in table):
        raise ValueError("trail distances must be finite and non-negative")
    return table


def _trail_distance(speed: float, table: Sequence[tuple[float, float]]) -> float:
    s = abs(speed)
    if s <= table[0][0]:
        return table[0][1]
    for (s0, d0), (s1, d1) in itertools.pairwise(table):
        if s <= s1:
            return d0 + (d1 - d0) * (s - s0) / (s1 - s0)
    return table[-1][1]


@dataclass(frozen=True)
class FollowGains:
    """Gains, speed caps, follow altitude, and the trail table of rover speed against distance."""

    kp: float  # 1/s, horizontal position gain
    kff: float  # rover-velocity feed-forward, 0..1
    kz: float  # 1/s, vertical gain (retained for host velocity-only consumers)
    height_m: float  # follow altitude above the map origin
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
        _require_trail(self.trail)


@dataclass(frozen=True)
class RoverEstimate:
    """Rover position and heading in the map. ``speed`` is signed along the heading; nan if unknown."""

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
    """ENU horizontal velocity, vertical velocity / altitude target, and ENU yaw rate."""

    vx: float
    vy: float
    vz: float
    yaw_rate: float
    z_m: float = math.nan


class SpectatorController:
    """Computes quad velocity + altitude setpoints from rover estimate and quad state."""

    def __init__(self, gains: FollowGains, *, stale_s: float = 30.0) -> None:
        """Store gains and the estimate staleness limit."""
        if not math.isfinite(stale_s) or stale_s <= 0.0:
            raise ValueError("stale_s must be finite and positive")
        self.gains = gains
        self.stale_s = float(stale_s)

    def viewing_setpoint(self, rover: RoverEstimate) -> tuple[float, float]:
        """Horizontal point behind the rover along its direction of travel."""
        speed = rover.speed if math.isfinite(rover.speed) else 0.0
        travel = rover.heading + (math.pi if speed < 0.0 else 0.0)
        distance = _trail_distance(speed, self.gains.trail)
        return rover.x - distance * math.cos(travel), rover.y - distance * math.sin(travel)

    def command(self, rover: RoverEstimate, quad: QuadState) -> Command:
        """Velocity, altitude, and yaw-rate command toward the viewing setpoint."""
        g = self.gains
        sx, sy = self.viewing_setpoint(rover)
        vx = g.kp * (sx - quad.x)
        vy = g.kp * (sy - quad.y)
        if math.isfinite(rover.speed):
            vx += g.kff * rover.speed * math.cos(rover.heading)
            vy += g.kff * rover.speed * math.sin(rover.heading)
        norm = math.hypot(vx, vy)
        if norm > g.v_max:
            vx, vy = vx * g.v_max / norm, vy * g.v_max / norm
        vz = max(-g.vz_max, min(g.vz_max, g.kz * (g.height_m - quad.z)))
        speed = math.hypot(quad.vx, quad.vy)
        yr = 0.0
        if speed > 0.0:
            rate = g.k_yaw * speed * _wrap(math.atan2(quad.vy, quad.vx) - quad.heading)
            yr = max(-g.yaw_rate_max, min(g.yaw_rate_max, rate))
        return Command(vx, vy, vz, yr, z_m=g.height_m)

    def step(self, rover: RoverEstimate, quad: QuadState, estimate_age_s: float) -> Command:
        """One follow command, or zero horizontal velocity at ``height_m`` when stale."""
        if not math.isfinite(estimate_age_s) or estimate_age_s > self.stale_s:
            return Command(0.0, 0.0, 0.0, 0.0, z_m=self.gains.height_m)
        return self.command(rover, quad)
