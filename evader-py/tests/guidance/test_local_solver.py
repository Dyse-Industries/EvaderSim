"""Tests for the control model, its linearization, and the box-constrained iLQR."""

from __future__ import annotations

import numpy as np
import pytest

from evader_py.guidance.global_planner import GlobalPlan, GlobalPlanner
from evader_py.guidance.local_solver import (
    IlqrSolver,
    RoverControlModel,
    linearize_step,
    solve_box_qp,
    step_model,
)
from evader_py.guidance.plan import IlqrConfig
from evader_py.guidance.planning_model import PSTEER, PV, PY, RoverPlanningModel

CFG = IlqrConfig()
HORIZON = np.arange(CFG.horizon_steps + 1)


@pytest.fixture(params=("rover", "rover_heavy"))
def solver(request: pytest.FixtureRequest) -> IlqrSolver:
    """The iLQR for each rover on flat ground with no grip reserve."""
    return IlqrSolver(RoverControlModel.load(request.param, "flat", 1.0), CFG)


@pytest.fixture
def plan(solver: IlqrSolver) -> GlobalPlan:
    """A straight start followed by a turn."""
    return GlobalPlanner(solver.model, CFG).plan(np.zeros(5), [(8.0, 0.0), (12.0, 4.0)], 2.0)


def test_grip_limit_caps_acceleration(solver: IlqrSolver) -> None:
    """Full throttle from rest exceeds tire grip without the limit and equals it with the limit."""
    model = solver.model
    x, u = np.zeros(5), np.array([0.0, 1.0])
    _, a_max = model.accel_limits(0.0, 0.0)
    free = RoverPlanningModel.dynamics(model, x, u)[PV]
    assert free > a_max
    assert model.dynamics(x, u)[PV] == pytest.approx(a_max)


def test_linearization_matches_finite_differences(solver: IlqrSolver, plan: GlobalPlan) -> None:
    """``F`` and ``G`` agree with differences of the integrator away from the grip limit.

    The change of steering delay with speed is left out of the Jacobian, hence the tolerance.
    """
    model, eps, checked = solver.model, 1e-6, 0
    for x, u in zip(plan.states[2:-2:5], plan.controls[2:-1:5], strict=False):
        ends = (x, step_model(model, x, u, CFG.dt))
        free = [RoverPlanningModel.dynamics(model, s, u)[PV] for s in ends]
        if any(model._over_grip(s[PV], s[PSTEER], a) for s, a in zip(ends, free, strict=True)):
            continue
        checked += 1
        numeric = [
            (
                step_model(model, x + d[:5], u + d[5:], CFG.dt)
                - step_model(model, x - d[:5], u - d[5:], CFG.dt)
            )
            / (2 * eps)
            for d in eps * np.eye(7)
        ]
        exact = np.hstack(linearize_step(model, x, u, CFG.dt))
        np.testing.assert_allclose(exact, np.transpose(numeric), atol=2e-3)
    assert checked >= 5


def test_cost_gradient_points_the_right_way(solver: IlqrSolver, plan: GlobalPlan) -> None:
    """The gradient used by the solver aligns with the true one while launching across the grip limit."""
    model = solver.model
    ref_x, ref_u = plan.sample(HORIZON, 0)
    x0, us = ref_x[0] + np.array([0.05, 0.1, 0.05, 0.0, 0.0]), 0.8 * ref_u
    xs, _ = solver._rollout(x0, us)
    p = solver._state_cost(xs[-1], ref_x[-1], solver._term_q)[1]
    grad = np.zeros_like(us)
    for k in reversed(range(len(us))):
        f_mat, g_mat = linearize_step(model, xs[k], us[k], CFG.dt)
        grad[k] = solver._Ru @ (us[k] - ref_u[k]) + g_mat.T @ p
        p = solver._state_cost(xs[k], ref_x[k], solver._stage_q)[1] + f_mat.T @ p
    true, eps = np.zeros_like(us), 1e-5
    for i in np.ndindex(us.shape):
        d = np.zeros_like(us)
        d[i] = eps
        up, down = (solver._cost(*solver._rollout(x0, us + s), ref_x, ref_u) for s in (d, -d))
        true[i] = (up - down) / (2 * eps)
    cosine = np.sum(grad * true) / (np.linalg.norm(grad) * np.linalg.norm(true))
    assert cosine > 0.99


def test_box_qp_beats_every_grid_point() -> None:
    """The exact two-stick solution costs no more than any point on a grid over the box."""
    rng = np.random.default_rng(0)
    for _ in range(50):
        root = rng.normal(size=(2, 2))
        h_mat, g = root @ root.T + 0.1 * np.eye(2), rng.normal(size=2) * 3
        lo, hi = -rng.uniform(0, 1, 2), rng.uniform(0, 1, 2)
        k = solve_box_qp(h_mat, g, lo, hi)[0]
        grid = np.stack(np.meshgrid(*np.linspace(lo, hi, 41).T), axis=-1).reshape(-1, 2)
        cost = 0.5 * np.einsum("ni,ij,nj->n", grid, h_mat, grid) + grid @ g
        assert np.all(k >= lo) and np.all(k <= hi)
        assert 0.5 * k @ h_mat @ k + g @ k <= cost.min() + 1e-12


def test_solve_from_the_side_returns_to_the_plan(solver: IlqrSolver, plan: GlobalPlan) -> None:
    """From 0.3 m off, the solve ends closer, stays in the stick box, and beats the plan's sticks."""
    ref_x, ref_u = plan.sample(HORIZON, 0)
    x0 = ref_x[0] + np.array([0.0, 0.3, 0.0, 0.0, 0.0])
    local = solver.solve(x0, ref_x, ref_u)
    assert abs(local.states[-1, PY] - ref_x[-1, PY]) < 0.3
    assert np.all(local.controls >= solver.model.stick_min)
    assert np.all(local.controls <= solver.model.stick_max)

    x = x0
    for u in ref_u:
        x = step_model(solver.model, x, u, CFG.dt)
    assert np.linalg.norm((local.states[-1] - ref_x[-1])[:2]) < np.linalg.norm((x - ref_x[-1])[:2])
