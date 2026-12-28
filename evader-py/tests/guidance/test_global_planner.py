"""The global plan is evenly spaced points on the straight legs between waypoints."""

from __future__ import annotations

import math

import numpy as np
import pytest

from evader_py.goals import shape_enu_waypoints
from evader_py.guidance.global_planner import upsample_waypoints
from evader_py.guidance.plan import IlqrConfig, _direction_segments
from evader_py.guidance.plan_tracker import PlanTracker
from evader_py.vehicles.rover import IV, IX, IY, IYAW, NX, Rover, RoverParams

SQUARE = ((6.0, 0.0, 1.0), (6.0, 6.0, 1.0), (0.0, 6.0, 1.0))


def test_points_are_evenly_spaced_and_include_every_waypoint() -> None:
    """Gaps match the spacing, each waypoint is a point, and each point faces along its leg."""
    plan = upsample_waypoints(np.zeros(NX), SQUARE, RoverParams(), 0.5)
    xy = plan.states[:, [IX, IY]]
    np.testing.assert_allclose(np.hypot(*np.diff(xy, axis=0).T), 0.5)
    for step, wx, wy, _ in plan.waypoints:
        np.testing.assert_allclose(xy[step], (wx, wy))
    np.testing.assert_allclose(plan.states[[0, 12, 24], IYAW], [0.0, math.pi / 2, math.pi])
    np.testing.assert_allclose(plan.states[:, IV] * plan.dt, 0.5)


def test_slower_leg_gets_closer_points() -> None:
    """One time step covers mixed speeds, so a half-speed leg has half the gap."""
    plan = upsample_waypoints(np.zeros(NX), ((4.0, 0.0, 1.0), (8.0, 0.0, 0.5)), RoverParams(), 0.5)
    gaps = np.diff(plan.states[:, IX])
    np.testing.assert_allclose(gaps[:8], 0.5)
    np.testing.assert_allclose(gaps[8:], 0.25)


def test_repeated_waypoint_keeps_the_last_heading() -> None:
    """A zero-length leg adds a finite point that does not turn the plan."""
    plan = upsample_waypoints(np.zeros(NX), ((0.0, 3.0, 1.0), (0.0, 3.0, 1.0)), RoverParams(), 0.5)
    assert np.isfinite(plan.states).all()
    np.testing.assert_allclose(plan.states[:, IYAW], math.pi / 2)


@pytest.mark.parametrize("lost_steps", [range(0), range(100, 160)])
def test_tracker_follows_points_round_corners(lost_steps: range) -> None:
    """The local plan rounds square corners, also while the rover track is lost."""
    params = RoverParams()
    rover, x = Rover(params), np.zeros(NX)
    tracker = PlanTracker.from_waypoints(x, *zip(*SQUARE, strict=True), params, config=IlqrConfig())
    path = [x]
    for k in range(800):
        if k in lost_steps:
            cmd = tracker.step_open_loop(0.05)
        else:
            cmd = tracker.step(x[IX], x[IY], x[IYAW], x[IV], 0.05)
        if cmd is None:
            break
        x = rover.step(x, np.array([cmd.steer, cmd.throttle]), 0.05)
        path.append(x)
    assert cmd is None
    xy = np.array(path)[:, [IX, IY]]
    for wx, wy, _ in SQUARE:
        # The tracker's own arrival radius
        assert np.hypot(*(xy - (wx, wy)).T).min() <= IlqrConfig().arrival_radius_m


@pytest.mark.parametrize(("speed_mps", "expected"), [(0.0, True), (0.5, False)])
def test_only_a_rover_that_stays_put_is_stalled(speed_mps: float, expected: bool) -> None:
    """A parked rover trips the check after the timeout; one driving the route never does."""
    cfg = IlqrConfig(progress_timeout_s=2.0)
    tracker = PlanTracker.from_waypoints(
        np.zeros(NX), [6.0], [0.0], [1.0], RoverParams(), config=cfg
    )
    tripped = [tracker.stalled(speed_mps * 0.05 * k, 0.0, 0.05) for k in range(100)]
    assert any(tripped) is expected
    assert not any(tripped[:40])


def _drive_heavy_rover(shape: str, size: str) -> tuple[bool, int, int]:
    """Return whether the drive finished, its direction changes, and the route's."""
    params = RoverParams(
        max_steer_rad=0.1801,
        steer_gain_fwd_left=1.1844,
        steer_gain_fwd_right=1.105,
        steer_gain_rev_left=1.1821,
        steer_gain_rev_right=1.1463,
        top_speed_mps=2.2425,
        speed_time_constant_s=0.648,
    )
    xs, ys, vs = shape_enu_waypoints(shape, size, "nominal")
    rover, x = Rover(params), np.zeros(NX)
    x[IYAW] = math.pi / 2
    config = IlqrConfig(track_r_steer=0.2)
    tracker = PlanTracker.from_waypoints(x, xs[1:], ys[1:], vs[1:], params, config=config)
    planned = len(_direction_segments(tracker.plan.states)) - 1
    signs = []
    for _ in range(850):
        cmd = tracker.step(x[IX], x[IY], x[IYAW], x[IV])
        if cmd is None:
            break
        x = rover.step(x, np.array([cmd.steer, cmd.throttle]), config.dt)
        if abs(x[IV]) > 0.1:
            signs.append(np.sign(x[IV]))
    return cmd is None, int(np.count_nonzero(np.diff(signs))), planned


def test_does_not_park_at_a_sharp_corner() -> None:
    """The first corner turns 135 degrees, tighter than the heavy rover can drive forward."""
    finished, _, _ = _drive_heavy_rover("rectangle", "small")
    assert finished


def test_does_not_shuttle_at_a_u_turn() -> None:
    """The rover changes direction only where the route does."""
    finished, driven, planned = _drive_heavy_rover("asterisk", "medium")
    assert finished
    assert driven <= planned
