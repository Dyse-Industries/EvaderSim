"""Isolated unit tests for the Tier-1 Reeds-Shepp / Dubins global planner (`global_planner.py`)."""

from __future__ import annotations

import math
import time

import numpy as np
import pytest

from evader_py.goals import SWEEP_SHAPES, SWEEP_SPEEDS, shape_enu_waypoints
from evader_py.guidance.global_planner import (
    _candidate_se2_paths,
    _planning_radii,
    plan_global,
)
from evader_py.guidance.plan import IlqrConfig, _plan_segments
from evader_py.vehicles.rover import ISTEER, IV, IV_LAG, IX, IY, IYAW, NU, NX, RoverParams

HEAVY_ROVER = RoverParams(
    wheelbase_m=0.328,
    track_m=0.26,
    beacon_height_m=0.14,
    max_steer_rad=0.1801,
    steer_gain_fwd_left=1.1844,
    steer_gain_fwd_right=1.105,
    steer_gain_rev_left=1.1821,
    steer_gain_rev_right=1.1463,
    steer_time_constant_s=0.0331,
    top_speed_mps=2.2425,
    speed_time_constant_s=0.648,
)

LIGHT_ROVER = RoverParams(
    wheelbase_m=0.328,
    track_m=0.26,
    beacon_height_m=0.13,
    max_steer_rad=0.1801,
    steer_gain_fwd_left=2.7344,
    steer_gain_fwd_right=2.8402,
    steer_gain_rev_left=1.4031,
    steer_gain_rev_right=1.5917,
    steer_time_constant_s=0.0315,
    top_speed_mps=4.1146,
    speed_time_constant_s=0.648,
)


def _state(x: float = 0.0, y: float = 0.0, yaw: float = 0.0, v: float = 0.0) -> np.ndarray:
    s = np.zeros(NX, dtype=float)
    s[IX], s[IY], s[IYAW], s[IV] = x, y, yaw, v
    return s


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
    r_fwd, r_rev = _planning_radii(LIGHT_ROVER)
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


def test_global_plan_structural_and_boundary_invariants() -> None:
    """Plan dimensions, control bounds, segment continuity, and TVLQR gains are valid."""
    square = ((6.0, 0.0), (6.0, 6.0), (0.0, 6.0))
    plan = plan_global(_state(), square, LIGHT_ROVER, speed_mps=1.5)

    assert len(plan.states) == len(plan.controls) + 1
    assert plan.gains.shape == (len(plan.controls), NU, NX)
    assert np.all(np.isfinite(plan.states))
    assert np.all(np.isfinite(plan.controls))
    assert np.all(np.isfinite(plan.gains))
    assert np.all(np.abs(plan.controls) <= 1.0 + 1e-12)
    assert np.max(np.abs(plan.controls[:, 0])) > 0.0
    assert np.max(np.abs(plan.gains)) > 0.0
    assert abs(float(plan.states[-1, IV])) <= 1e-9

    segs = _plan_segments(plan)
    assert segs[0][0] == 0
    assert segs[-1][1] == len(plan.controls)
    for idx in range(len(segs) - 1):
        assert segs[idx][1] == segs[idx + 1][0]
        assert segs[idx][2] == -segs[idx + 1][2]
        assert abs(float(plan.states[segs[idx][1], IV])) <= 1e-9


def test_cusp_waypoints_are_exact_segment_endpoints_without_early_truncation() -> None:
    """A 180 deg out-and-back spoke stops at v=0 right at the spoke apex without 0.5 m truncation."""
    plan = plan_global(_state(), ((4.0, 0.0), (0.0, 0.0)), HEAVY_ROVER, speed_mps=1.5)
    segs = _plan_segments(plan)
    assert len(segs) == 2
    assert segs[0][2] == 1.0 and segs[1][2] == -1.0
    cusp_idx = segs[0][1]
    assert segs[1][0] == cusp_idx
    assert np.allclose(plan.states[cusp_idx, [IX, IY]], (4.0, 0.0), atol=1e-3)
    assert abs(float(plan.states[cusp_idx, IV])) <= 1e-9
    assert np.allclose(plan.states[-1, [IX, IY]], (0.0, 0.0), atol=1e-3)


def test_unreachable_disk_target_synthesizes_reeds_shepp_k_turn() -> None:
    """Target 1.0 m directly abeam of heavy rover (inside 2*R_min ~ 3.12 m) produces a K-turn."""
    plan = plan_global(_state(), [(0.0, 1.0)], HEAVY_ROVER, speed_mps=1.0)
    segs = _plan_segments(plan)
    assert len(segs) >= 2
    assert {s[2] for s in segs} == {-1.0, 1.0}
    assert np.allclose(plan.states[-1, [IX, IY]], (0.0, 1.0), atol=1e-3)
    assert abs(float(plan.states[-1, IV])) <= 1e-9


def test_forward_only_rover_plans_strictly_forward_dubins_paths() -> None:
    """When ``params.reverse=False``, global plans never command negative velocity or throttle."""
    fwd_only = RoverParams(reverse=False)
    plan = plan_global(_state(), [(-2.0, 0.4), (1.0, -2.0)], fwd_only, speed_mps=1.4)
    assert np.all(plan.states[:, IV] >= -1e-12)
    assert np.all(plan.controls[:, 1] >= -1e-12)
    assert all(seg[2] == 1.0 for seg in _plan_segments(plan))
    assert np.allclose(plan.states[-1, [IX, IY]], (1.0, -2.0), atol=1e-3)


@pytest.mark.parametrize("params", [HEAVY_ROVER, LIGHT_ROVER])
@pytest.mark.parametrize("shape", SWEEP_SHAPES)
def test_sweep_shapes_visit_waypoints_in_order_within_corridor_and_time_budget(
    params: RoverParams, shape: str
) -> None:
    """All sweep shapes visit waypoints in monotonic step order within corridor and < 150 ms."""
    cfg = IlqrConfig()
    xs, ys, _ = shape_enu_waypoints(shape, "medium", "nominal")
    x0 = _state(xs[0], ys[0], math.pi / 2.0)
    wps = list(zip(xs[1:], ys[1:], strict=True))

    t0 = time.perf_counter()
    plan = plan_global(x0, wps, params, cfg, speed_mps=SWEEP_SPEEDS["nominal"])
    elapsed_s = time.perf_counter() - t0
    assert elapsed_s < 0.15

    assert len(plan.waypoints) == len(wps)
    corridor_tol = 0.45 * cfg.arrival_radius_m + 0.05
    prev_step = 0
    for step, wx, wy in plan.waypoints:
        assert step >= prev_step
        prev_step = step
        dist = math.hypot(float(plan.states[step, IX]) - wx, float(plan.states[step, IY]) - wy)
        assert dist <= corridor_tol

    # Gerono figure8 lobe apex curvature radius is size_m / 8 = 1.0 m on "medium":
    # rovers with R_plan <= 1.0 m sweep it in 1 forward segment, while wider-turning
    # rovers shortcut smooth arcs into <= 6 segments with cusps only at the 4 tight lobes.
    if shape == "figure8":
        r_fwd, _ = _planning_radii(params)
        n_segs = len(_plan_segments(plan))
        if r_fwd <= 1.0:
            assert n_segs == 1
        else:
            assert 1 < n_segs <= 6


def test_longitudinal_speed_profile_respects_cruise_cap_initial_speed_and_curvature() -> None:
    """Speed profile starts from aligned v0, caps at speed_mps, and matches steer/lag states."""
    x0 = _state(v=1.1)
    plan = plan_global(x0, [(8.0, 0.0), (12.0, 4.0)], LIGHT_ROVER, speed_mps=1.2)
    assert math.isclose(float(plan.states[0, IV]), 1.1, abs_tol=1e-6)
    assert float(np.max(np.abs(plan.states[:, IV]))) <= 1.2 + 1e-6
    assert abs(float(plan.states[-1, IV])) <= 1e-9

    r_fwd, r_rev = _planning_radii(LIGHT_ROVER)
    max_plan_steer = math.atan(LIGHT_ROVER.wheelbase_m / min(r_fwd, r_rev)) + 1e-4
    assert float(np.max(np.abs(plan.states[:, ISTEER]))) <= max_plan_steer
    assert np.allclose(plan.states[:-1, IV_LAG], plan.controls[:, 1])


def test_leading_spawn_duplicate_adjacent_duplicates_and_coincident_goal() -> None:
    """Leading spawn point and consecutive duplicates collapse; coincident single goal stays valid."""
    plan = plan_global(
        _state(), ((0.0, 0.0), (0.0, 3.0), (0.0, 3.0), (3.0, 3.0)), LIGHT_ROVER, speed_mps=1.0
    )
    assert len(plan.waypoints) == 2
    assert np.allclose(plan.states[-1, [IX, IY]], (3.0, 3.0), atol=1e-3)

    # Single waypoint already at start pose returns a clean 1-step zero-velocity plan
    at_goal = plan_global(_state(1.0, -2.0, 0.4), [(1.0, -2.0)], LIGHT_ROVER, speed_mps=1.0)
    assert len(at_goal.controls) == 1
    assert len(at_goal.states) == 2
    assert np.allclose(at_goal.controls, 0.0)


def test_global_planner_rejects_invalid_inputs() -> None:
    """Negative controls: empty, non-finite, or negative speed inputs raise ValueError."""
    with pytest.raises(ValueError, match="non-empty"):
        plan_global(_state(), [], LIGHT_ROVER)
    with pytest.raises(ValueError, match="finite"):
        plan_global(_state(), [(1.0, math.nan)], LIGHT_ROVER)
    with pytest.raises(ValueError, match="non-negative"):
        plan_global(_state(), [(2.0, 0.0)], LIGHT_ROVER, speed_mps=-1.0)
