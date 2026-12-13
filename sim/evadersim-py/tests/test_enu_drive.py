"""North/east trajectory samples become an ENU DriveTrajectory."""

from __future__ import annotations

import math

from evadersim_py.ros_flight import enu_drive


def test_north_leg_matches_spawn_course() -> None:
    """A due-north leg from a north-facing spawn has ENU course pi/2 and zero cross-track."""
    x, y, v, course = enu_drive({"n": 1.0, "e": 2.0, "yaw_deg": 0.0}, [(3.0, 2.0, 1.5)], 1.5)
    assert x == [2.0, 2.0]
    assert y == [1.0, 3.0]
    assert v == [1.5, 1.5]
    assert course == math.pi / 2.0


def test_empty_trajectory_is_a_four_meter_leg() -> None:
    """No samples means one leg of distance_m along the spawn heading."""
    x, y, v, _course = enu_drive({"n": 0.0, "e": 0.0, "yaw_deg": 0.0}, [], 1.5, 4.0)
    assert x == [0.0, 0.0]
    assert y == [0.0, 4.0]
    assert v == [1.5, 1.5]
