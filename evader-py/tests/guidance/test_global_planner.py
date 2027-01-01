"""Tests for the path primitives, short turns and input checks of the global planner."""

from __future__ import annotations

import math

import numpy as np
import pytest

from evader_py.guidance.global_planner import GlobalPlanner, _candidate_se2_paths
from evader_py.guidance.plan import IlqrConfig
from evader_py.guidance.planning_model import RoverPlanningModel


@pytest.fixture(params=("rover", "rover_heavy"))
def planner(request: pytest.FixtureRequest) -> GlobalPlanner:
    """A planner for each rover on flat ground."""
    return GlobalPlanner(RoverPlanningModel.load(request.param, "flat", 1.0), IlqrConfig())


@pytest.mark.parametrize(
    "q1",
    [
        (4.0, 0.0, 0.0),
        (-4.0, 0.0, 0.0),
        (0.0, 1.0, 0.0),
        (0.0, -1.0, math.pi / 2.0),
        (-1.5, -1.5, -2.2),
        (2.5, 3.0, math.pi),
    ],
)
@pytest.mark.parametrize("allow_reverse", [True, False])
def test_se2_primitive_candidates_hit_exact_target_pose(
    q1: tuple[float, float, float], allow_reverse: bool
) -> None:
    """Every Pareto-pruned Reeds-Shepp / Dubins primitive sequence integrates to ``q1``."""
    r_fwd, r_rev = 0.9, 1.1
    paths = _candidate_se2_paths(
        (0.0, 0.0, 0.0),
        q1,
        r_fwd,
        r_rev,
        1.5,
        1.2,
        allow_reverse=allow_reverse,
    )
    assert len(paths) >= 1
    for prims in paths:
        x, y, yaw = 0.0, 0.0, 0.0
        for p in prims:
            if not allow_reverse:
                assert p.length_m >= -1e-9
                assert math.isclose(p.radius_m, r_fwd)
            if p.steer_sign == 0:
                x += p.length_m * math.cos(yaw)
                y += p.length_m * math.sin(yaw)
            else:
                nyaw = yaw + p.steer_sign * p.length_m / p.radius_m
                x += p.steer_sign * p.radius_m * (math.sin(nyaw) - math.sin(yaw))
                y -= p.steer_sign * p.radius_m * (math.cos(nyaw) - math.cos(yaw))
                yaw = nyaw
        assert math.isclose(x, q1[0], abs_tol=1e-4)
        assert math.isclose(y, q1[1], abs_tol=1e-4)
        dyaw = (yaw - q1[2] + math.pi) % (2.0 * math.pi) - math.pi
        assert abs(dyaw) < 1e-4


def test_target_beside_the_rover_needs_a_k_turn(planner: GlobalPlanner) -> None:
    """A point inside the turning circle is reached with both gears."""
    plan = planner.plan(np.zeros(5), [(0.0, 0.5 * planner.model.turn_radius(1.0))], 1.0)
    assert {gear for *_, gear in plan.segments} == {-1.0, 1.0}


def test_duplicate_and_coincident_waypoints(planner: GlobalPlanner) -> None:
    """Adjacent duplicates collapse, and a goal at the path point gives one still step."""
    plan = planner.plan(np.zeros(5), [(0.0, 3.0), (0.0, 3.0), (3.0, 3.0)], 1.0)
    assert len(plan.waypoints) == 2
    still = planner.plan(np.zeros(5), [(-planner.model.cog_offset(0.0), 0.0)], 1.0)
    np.testing.assert_array_equal(still.controls, np.zeros((1, 2)))


@pytest.mark.parametrize(
    ("waypoints", "speed", "match"),
    [
        ([], 1.0, "non-empty"),
        ([(1.0, math.nan)], 1.0, "finite"),
        ([(2.0, 0.0)], -1.0, "non-negative"),
    ],
)
def test_rejects_bad_inputs(
    planner: GlobalPlanner, waypoints: list[tuple[float, float]], speed: float, match: str
) -> None:
    """Negative controls: no waypoints, a NaN waypoint and a negative speed all raise."""
    with pytest.raises(ValueError, match=match):
        planner.plan(np.zeros(5), waypoints, speed)
