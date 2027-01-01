"""Tests for ``RoverPlanningModel`` and the ``GlobalPlanner`` that drives through it."""

from __future__ import annotations

import math

import numpy as np
import pytest

from evader_py.goals import SWEEP_SHAPES, GoalBuilder, enu_drive
from evader_py.guidance.global_planner import GlobalPlan, GlobalPlanner
from evader_py.guidance.plan import IlqrConfig
from evader_py.guidance.planning_model import (
    PSTEER,
    PV,
    PX,
    PY,
    STEER_HEADROOM,
    RoverPlanningModel,
)
from evader_py.vehicles.terrain_rover import IOMEGA, IV, TerrainRover

ROBOTS = ("rover", "rover_heavy")
CFG = IlqrConfig()


@pytest.fixture(params=ROBOTS)
def model(request: pytest.FixtureRequest) -> RoverPlanningModel:
    """Each rover on flat ground with no grip reserve."""
    return RoverPlanningModel.load(request.param, "flat", 1.0)


def _step(model: RoverPlanningModel, x: np.ndarray, u: np.ndarray, dt: float) -> np.ndarray:
    h = dt / 10
    for _ in range(10):
        k1 = model.dynamics(x, u)
        k2 = model.dynamics(x + 0.5 * h * k1, u)
        k3 = model.dynamics(x + 0.5 * h * k2, u)
        k4 = model.dynamics(x + h * k3, u)
        x = x + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
    return x


def _final_error(model: RoverPlanningModel, plan: GlobalPlan, scale: float) -> float:
    """Position error at the end of ``plan`` after starting 0.2 m to the side."""
    x = plan.states[0] + np.array([0.0, 0.2, 0.0, 0.0, 0.0])
    for k, u_plan in enumerate(plan.controls):
        u = np.clip(u_plan - scale * plan.gains[k] @ (x - plan.states[k]), -1.0, 1.0)
        x = _step(model, x, u, plan.dt)
    return math.dist(x[:2], plan.states[-1, :2])


@pytest.mark.parametrize("robot", ROBOTS)
@pytest.mark.parametrize("sticks", [(0.0, 0.5), (0.5, 0.3), (-1.0, 0.15), (0.5, -0.3)])
def test_body_velocity_matches_the_35_state_rover(robot: str, sticks: tuple[float, float]) -> None:
    """Held sticks settle the full rover at the predicted forward, side and yaw velocity."""
    rover = TerrainRover(robot, "flat")
    for _ in range(200):
        state = rover.step(*sticks)
    settled = np.array([state[IV][0], state[IV][1], state[IOMEGA][2]])
    want = RoverPlanningModel.load(robot, "flat", 1.0).body_velocity(*sticks)
    np.testing.assert_allclose(want, settled, atol=0.05)


def test_body_velocity_is_zero_at_neutral_throttle(model: RoverPlanningModel) -> None:
    """Steering alone does not move the rover."""
    np.testing.assert_allclose(model.body_velocity(1.0, 0.0), 0.0, atol=1e-9)


def test_jacobian_matches_finite_differences(model: RoverPlanningModel) -> None:
    """The analytic ``A`` and ``B`` agree with central differences, forward and reverse."""
    rng = np.random.default_rng(0)
    eps = 1e-6
    for _ in range(100):
        v = rng.choice([-1, 1]) * rng.uniform(0.05, model.top_speed_mps)
        x = np.array([0.0, 0.0, rng.uniform(-3, 3), v, rng.uniform(-0.3, 0.3)])
        u = rng.uniform(-0.8, 0.8, model.nu)
        a_mat, b_mat = model.jacobian(x, u)
        a_fd = np.column_stack(
            [
                (model.dynamics(x + d, u) - model.dynamics(x - d, u)) / (2 * eps)
                for d in eps * np.eye(model.nx)
            ]
        )
        b_fd = np.column_stack(
            [
                (model.dynamics(x, u + d) - model.dynamics(x, u - d)) / (2 * eps)
                for d in eps * np.eye(model.nu)
            ]
        )
        a_fd[PSTEER, PV] = 0.0  # the model holds the steering delay fixed
        np.testing.assert_allclose(a_mat, a_fd, atol=1e-6 * np.abs(a_fd).max())
        np.testing.assert_allclose(b_mat, b_fd, atol=1e-6 * np.abs(b_fd).max())


def test_turn_radius_uses_the_steering_left_after_the_reserve(model: RoverPlanningModel) -> None:
    """Steering for the planned radius lands exactly on the reserved angle."""
    for v in (0.0, 1.0, -1.0):
        steer = model.steer_for(v, 1.0 / model.turn_radius(v))
        assert steer == pytest.approx(STEER_HEADROOM * model.steer_full)


def test_less_grip_tightens_every_limit() -> None:
    """Halving the grip fraction slows corners and weakens acceleration and braking."""
    full, half = (RoverPlanningModel.load("rover", "flat", g) for g in (1.0, 0.5))
    rho = 1.0 / full.turn_radius(1.0)
    assert half.corner_speed(rho) < full.corner_speed(rho)
    back_full, fwd_full = full.accel_limits(0.0, 0.0)
    back_half, fwd_half = half.accel_limits(0.0, 0.0)
    assert back_full < back_half < 0.0 < fwd_half < fwd_full


@pytest.mark.parametrize("grip", [0.0, 1.1, math.nan])
def test_rejects_bad_grip_fraction(grip: float) -> None:
    """Grip must be a fraction of the tire limit."""
    with pytest.raises(ValueError, match="grip_fraction"):
        RoverPlanningModel.load("rover", "flat", grip)


def test_rejects_ground_that_is_not_flat() -> None:
    """Slope and height are outside the model, so they are refused instead of ignored."""
    with pytest.raises(ValueError, match="flat"):
        RoverPlanningModel.load("rover", "slope", 1.0)


@pytest.mark.parametrize("shape", SWEEP_SHAPES)
def test_plan_is_consistent(model: RoverPlanningModel, shape: str) -> None:
    """Every sweep shape starts at the rover, visits all waypoints and stops at each cusp."""
    pose = {"n": 0.0, "e": 0.0, "yaw_deg": 0.0}
    goal = GoalBuilder.guidance(shape, "medium", "nominal", pose=pose, seed=0)[1]["content"]
    xs, ys, *_ = enu_drive(pose, goal["trajectory"], goal["speed_mps"])
    x0 = np.array([xs[0], ys[0], math.atan2(ys[1] - ys[0], xs[1] - xs[0]), 0.0, 0.0])
    wps = list(zip(xs[1:], ys[1:], strict=True))
    speed = float(goal["speed_mps"])
    plan = GlobalPlanner(model, CFG).plan(x0, wps, speed)

    n = len(plan.controls)
    assert plan.states.shape == (n + 1, model.nx)
    assert plan.gains.shape == (n, model.nu, model.nx)
    assert all(np.isfinite(a).all() for a in (plan.states, plan.controls, plan.gains))
    np.testing.assert_allclose(plan.states[0], x0, atol=1e-9)
    assert np.abs(plan.states[:, PV]).max() <= speed + 1e-9
    assert np.abs(plan.controls).max() <= 1.0

    assert [(wx, wy) for _, wx, wy in plan.waypoints] == wps
    for k, wx, wy in plan.waypoints:
        assert math.dist(plan.states[k, [PX, PY]], (wx, wy)) <= CFG.arrival_radius_m

    assert plan.segments[0][0] == 0
    assert plan.segments[-1][1] == n
    for i0, i1, gear in plan.segments:
        assert plan.states[i1, PV] == 0.0
        assert (gear * plan.states[i0 : i1 + 1, PV] >= 0.0).all()


def test_forward_only_plan_never_reverses(model: RoverPlanningModel) -> None:
    """``allow_reverse=False`` loops around to a target behind the rover."""
    plan = GlobalPlanner(model, CFG, allow_reverse=False).plan(np.zeros(5), [(-2.0, 0.6)], 1.0)
    assert len(plan.segments) == 1
    assert (plan.states[:, PV] >= 0.0).all()


@pytest.mark.parametrize("target", [(5.0, 0.0), (-5.0, 0.0)])
def test_gains_have_the_right_sign(model: RoverPlanningModel, target: tuple[float, float]) -> None:
    """Feedback beats no feedback, and reversed feedback (negative control) is worse than none."""
    plan = GlobalPlanner(model, CFG).plan(np.zeros(5), [target], 1.0)
    with_gains, none, reversed_gains = (_final_error(model, plan, s) for s in (1.0, 0.0, -1.0))
    assert with_gains < none < reversed_gains
