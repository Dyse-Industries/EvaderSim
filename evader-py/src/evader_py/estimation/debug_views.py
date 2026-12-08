"""Pure helpers for the companion's Foxglove debug node.

:class:`Trail` is a pose history decimated by distance and capped in length, drawn as a
``nav_msgs/Path``. :func:`drawable_covariance` turns a ROS 6x6 covariance, where ``-1``
on the diagonal marks an unmeasured axis, into one a viewer can draw an ellipse from.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Sample:
    """One pose on a trail, in the path frame."""

    stamp_ns: int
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


def drawable_covariance(covariance: object) -> list[float]:
    """A row-major 6x6 covariance with every unmeasured axis set to 0.

    An axis is unmeasured when its diagonal entry is negative (the ``-1`` convention).
    Its row and column become 0, so a viewer draws a flat ellipse along it instead of
    taking the root of a negative variance. Measured axes keep their values.
    """
    c = np.array(covariance, dtype=float).reshape(6, 6)
    unmeasured = np.diag(c) < 0.0
    c[unmeasured, :] = 0.0
    c[:, unmeasured] = 0.0
    return c.reshape(-1).tolist()
