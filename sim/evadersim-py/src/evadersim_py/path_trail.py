"""Decimated pose trail for a Foxglove path.

A new sample is kept when it has moved at least ``min_step_m`` from the previous
one. The trail drops the oldest samples past ``max_points``.
"""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class Sample:
    """One pose on a trail, in the path frame."""

    sec: int
    nsec: int
    x: float
    y: float
    z: float
    qx: float
    qy: float
    qz: float
    qw: float


class Trail:
    """Pose history decimated by distance and capped in length."""

    def __init__(self, min_step_m: float, max_points: int) -> None:
        """Keep samples at least ``min_step_m`` apart, at most ``max_points`` of them."""
        if min_step_m < 0.0 or max_points < 1:
            raise ValueError("min_step_m must be >= 0 and max_points must be >= 1")
        self.min_step_m = min_step_m
        self.max_points = max_points
        self.points: list[Sample] = []

    def add(self, sample: Sample) -> bool:
        """Append ``sample`` when it clears the step. True when the trail changed."""
        if self.points:
            last = self.points[-1]
            step = (sample.x - last.x) ** 2 + (sample.y - last.y) ** 2 + (sample.z - last.z) ** 2
            if step < self.min_step_m**2:
                return False
        self.points.append(sample)
        extra = len(self.points) - self.max_points
        if extra > 0:
            del self.points[:extra]
        return True
