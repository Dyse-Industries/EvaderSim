"""Isolated unit tests for plant discretization (`rover_dynamics.py`) and 2D Box-DDP (`ilqr.py`)."""

from __future__ import annotations

import math

import numpy as np
import pytest

from evader_py.guidance.ilqr import (
    RoverPlanner,
    _backward_pass,
    _rollout,
    _solve_box_qp_2d,
    _stage_cost_breakdown,
    _total_cost,
    _tracking_costs,
)
from evader_py.guidance.plan import IlqrConfig
from evader_py.vehicles.rover import IPITCH, ISTEER, IV, IX, IY, IYAW, NU, NX, Rover, RoverParams
from evader_py.vehicles.rover_dynamics import _batch_linearize, _rk4_step, _vec_rk4_step


def _state(x: float = 0.0, y: float = 0.0, yaw: float = 0.0, v: float = 0.0) -> np.ndarray:
    s = np.zeros(NX, dtype=float)
    s[IX], s[IY], s[IYAW], s[IV] = x, y, yaw, v
    return s


def test_rk4_and_vec_rk4_match_scipy_rover_step() -> None:
    """Sub-stepped scalar and vectorized RK4 match ``Rover.step`` across nonlinear features."""
    for params in (
        RoverParams(),
        RoverParams(
            speed_delay_s=0.30,
            max_accel_mps2=2.0,
            steer_rate_max_rad_s=1.5,
            steer_deadzone=0.1,
            steer_gain_fwd_left=2.4,
            steer_gain_fwd_right=2.1,
            steer_gain_rev_left=1.3,
            steer_gain_rev_right=1.5,
        ),
    ):
        rover = Rover(params)
        x = _state(1.0, -2.0, 0.4, 1.2)
        x[IPITCH] = 0.08
        x[ISTEER] = 0.08
        u = np.array([0.6, 0.7], dtype=float)
        assert np.allclose(_rk4_step(rover, x, u, 0.1), rover.step(x, u, 0.1), atol=1e-6)
        assert np.allclose(
            _vec_rk4_step(rover, x[None, :], u[None, :], 0.005)[0],
            rover.step(x, u, 0.005),
            atol=1e-6,
        )
        assert np.allclose(_rk4_step(rover, x, u, 0.0), x)


@pytest.mark.parametrize(("dt", "v0"), [(0.02, 1.0), (0.1, 0.0), (0.1, 1.4), (0.4, 1.4)])
def test_batch_linearize_matches_finite_difference_including_from_rest(
    dt: float, v0: float
) -> None:
    """Vectorized midpoint ``_batch_linearize`` resolves steering->yaw coupling even at ``v0=0``."""
    params = RoverParams(
        steer_time_constant_s=0.0315,
        speed_time_constant_s=0.648,
        top_speed_mps=4.11,
        steer_gain_fwd_left=2.7,
        steer_gain_fwd_right=2.8,
        steer_gain_rev_left=1.4,
        steer_gain_rev_right=1.6,
        speed_delay_s=0.15,
        max_accel_mps2=3.0,
        steer_rate_max_rad_s=2.5,
        steer_deadzone=0.05,
    )
    rover = Rover(params)
    x0 = _state(1.0, -0.5, 0.3, v0)
    x0[ISTEER] = 0.10
    u0 = np.array([0.45, 0.7], dtype=float)
    x1 = _rk4_step(rover, x0, u0, dt)
    f_jac, g_jac = _batch_linearize(rover, np.vstack((x0, x1)), u0[None, :], dt)

    if v0 == 0.0 and dt >= 0.1:
        assert abs(float(g_jac[0, IYAW, 0])) > 1e-5

    eps = 1e-6
    for i in range(NX):
        xp, xm = x0.copy(), x0.copy()
        xp[i] += eps
        xm[i] -= eps
        fd = (_rk4_step(rover, xp, u0, dt) - _rk4_step(rover, xm, u0, dt)) / (2.0 * eps)
        assert np.allclose(f_jac[0, :, i], fd, atol=2e-3)
    for j in range(NU):
        up, um = u0.copy(), u0.copy()
        up[j] += eps
        um[j] -= eps
        fd = (_rk4_step(rover, x0, up, dt) - _rk4_step(rover, x0, um, dt)) / (2.0 * eps)
        assert np.allclose(g_jac[0, :, j], fd, atol=2e-3)


def test_box_qp_2d_kkt_optimality_across_interior_edges_and_vertices() -> None:
    """``_solve_box_qp_2d`` satisfies KKT complementarity on all active sets and rejects non-SPD."""
    h_mat = np.array([[2.5, 0.6], [0.6, 1.8]], dtype=float)
    qux = np.arange(1, 1 + NU * NX, dtype=float).reshape(NU, NX)
    lo = np.array([-0.3, -0.5], dtype=float)
    hi = np.array([0.2, 0.4], dtype=float)

    test_gradients = (
        np.array([-0.1, 0.1]),  # interior
        np.array([-4.0, 0.1]),  # channel 0 clamped at hi
        np.array([4.0, -0.1]),  # channel 0 clamped at lo
        np.array([0.05, -5.0]),  # channel 1 clamped at hi
        np.array([-0.05, 5.0]),  # channel 1 clamped at lo
        np.array([6.0, 6.0]),  # vertex (lo[0], lo[1])
        np.array([6.0, -6.0]),  # vertex (lo[0], hi[1])
        np.array([-6.0, 6.0]),  # vertex (hi[0], lo[1])
        np.array([-6.0, -6.0]),  # vertex (hi[0], hi[1])
    )
    for g_vec in test_gradients:
        res = _solve_box_qp_2d(h_mat, g_vec, qux, lo, hi)
        assert res is not None
        k_ff, k_fb = res
        assert np.all(k_ff >= lo - 1e-12) and np.all(k_ff <= hi + 1e-12)
        grad = h_mat @ k_ff + g_vec
        for i in range(NU):
            if lo[i] + 1e-7 < k_ff[i] < hi[i] - 1e-7:
                assert abs(float(grad[i])) < 1e-8
            elif abs(float(k_ff[i] - lo[i])) <= 1e-7:
                assert float(grad[i]) >= -1e-8
                assert np.allclose(k_fb[i], 0.0)
            else:
                assert float(grad[i]) <= 1e-8
                assert np.allclose(k_fb[i], 0.0)

    # Negative control: non-SPD Hessian returns None
    bad_h = np.array([[1.0, 2.0], [2.0, 1.0]], dtype=float)
    assert _solve_box_qp_2d(bad_h, np.zeros(2), qux, lo, hi) is None


def test_tracking_costs_world_velocity_gradients_breakdown_and_drift_freedom() -> None:
    """World-velocity cost matches finite differences, decomposes cleanly, and leaves yaw free."""
    ref_st = np.zeros((3, NX), dtype=float)
    ref_st[:, IX] = [0.0, 0.2, 0.4]
    ref_st[:, IY] = [0.0, 0.1, 0.3]
    ref_st[:, IYAW] = [0.2, 0.4, 0.6]
    ref_st[:, IV] = [1.2, 1.3, 0.0]
    ref_u = np.array([[0.2, 0.5], [0.1, 0.0]], dtype=float)

    for q_yaw in (0.0, 1.5):
        cfg = IlqrConfig(track_q_yaw=q_yaw, track_q_term_yaw=q_yaw)
        stage, terminal = _tracking_costs(ref_st, ref_u, cfg)

        x_test = _state(0.15, -0.05, 0.55, 1.1)
        x_test[IPITCH] = 0.07
        u_test = np.array([0.3, 0.4], dtype=float)
        cost0, lx, lu, lxx, luu, _ = stage(0, x_test, u_test)
        assert np.all(np.linalg.eigvalsh(lxx) >= -1e-12)
        assert np.all(np.linalg.eigvalsh(luu) > 0.0)

        parts = _stage_cost_breakdown(x_test, ref_st[0], u_test - ref_u[0], cfg)
        assert math.isclose(sum(parts), cost0, rel_tol=1e-12, abs_tol=1e-12)

        eps = 1e-6
        for i in range(NX):
            xp, xm = x_test.copy(), x_test.copy()
            xp[i] += eps
            xm[i] -= eps
            fd = (stage(0, xp, u_test)[0] - stage(0, xm, u_test)[0]) / (2.0 * eps)
            assert math.isclose(float(lx[i]), fd, abs_tol=1e-5)
            fd_t = (terminal(xp)[0] - terminal(xm)[0]) / (2.0 * eps)
            assert math.isclose(float(terminal(x_test)[1][i]), fd_t, abs_tol=1e-5)
        for j in range(NU):
            up, um = u_test.copy(), u_test.copy()
            up[j] += eps
            um[j] -= eps
            fd_u = (stage(0, x_test, up)[0] - stage(0, x_test, um)[0]) / (2.0 * eps)
            assert math.isclose(float(lu[j]), fd_u, abs_tol=1e-5)

    # With default track_q_yaw=0, terminal cost at standstill is invariant to chassis heading
    _, term_drift_free = _tracking_costs(ref_st, ref_u, IlqrConfig())
    assert math.isclose(
        term_drift_free(_state(0.4, 0.3, -1.2, 0.0))[0],
        term_drift_free(_state(0.4, 0.3, 2.1, 0.0))[0],
        abs_tol=1e-12,
    )


def test_box_ddp_saturates_cleanly_and_zeros_saturated_feedback_gains() -> None:
    """Tight lateral offset saturates steering stick and zeroes steer feedback rows on clamped steps."""
    params = RoverParams(max_steer_rad=0.18)
    rover = Rover(params)
    n = 15
    dt = 0.1
    ref_u = np.tile([0.0, 0.6], (n, 1))
    ref_st, _ = _rollout(rover, _state(0.0, 1.8, 0.0, 1.2), ref_u, dt)
    stage, terminal = _tracking_costs(ref_st, ref_u, IlqrConfig(track_r_steer=0.02))

    planner = RoverPlanner(params, dt=dt, max_iterations=20)
    init_cost = _total_cost(
        *_rollout(rover, _state(0.0, 0.0, 0.0, 1.2), ref_u, dt), stage, terminal
    )
    plan = planner.solve(_state(0.0, 0.0, 0.0, 1.2), ref_u, stage, terminal)

    assert plan.cost < init_cost
    assert np.all(np.abs(plan.controls) <= 1.0 + 1e-12)
    clamped_steps = np.flatnonzero(np.abs(plan.controls[:, 0]) >= 1.0 - 1e-9)
    assert len(clamped_steps) >= 1
    for k in clamped_steps:
        assert np.allclose(plan.gains[k, 0, :], 0.0)


def test_final_iterate_gains_match_returned_trajectory_and_failed_linesearch() -> None:
    """Exported TVLQR gains always linearize around the returned ``(states, controls)``."""
    params = RoverParams()
    rover = Rover(params)
    n = 10
    ref_u = np.tile([0.2, 0.5], (n, 1))
    ref_st, _ = _rollout(rover, _state(0.0, 0.4, 0.1, 0.5), ref_u, 0.1)
    stage, terminal = _tracking_costs(ref_st, ref_u)

    # Exiting via max_iterations=1 still linearizes gains around the post-update trajectory
    plan = RoverPlanner(params, dt=0.1, max_iterations=1).solve(
        _state(), np.zeros((n, NU)), stage, terminal
    )
    expected = _backward_pass(rover, plan.states, plan.controls, 0.1, 1e-6, stage, terminal)
    assert expected is not None
    assert np.allclose(plan.gains, expected[1], atol=1e-6)


def test_cmd_vel_schedule_and_forward_only_box_constraints() -> None:
    """``cmd_vel_schedule`` matches bicycle yaw rate and ``reverse=False`` clamps throttle >= 0."""
    params = RoverParams(reverse=False)
    planner = RoverPlanner(params, dt=0.1, max_iterations=25)
    luu, lux = np.diag([0.1, 0.05]), np.zeros((NU, NX))

    def stage(
        _k: int, _x: np.ndarray, u: np.ndarray
    ) -> tuple[float, np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        return (
            0.5 * float(np.array([0.1, 0.05]) @ (u * u)),
            np.zeros(NX),
            np.array([0.1, 0.05]) * u,
            np.zeros((NX, NX)),
            luu,
            lux,
        )

    def terminal(x: np.ndarray) -> tuple[float, np.ndarray, np.ndarray]:
        # Target behind rover: forward-only Box-DDP must clamp throttle >= 0 (brake to stop)
        dx, dy = float(x[IX] - (-2.0)), float(x[IY] - 0.0)
        lx, lxx = np.zeros(NX), np.zeros((NX, NX))
        lx[IX], lx[IY] = 40.0 * dx, 40.0 * dy
        lxx[IX, IX] = lxx[IY, IY] = 40.0
        return 20.0 * (dx * dx + dy * dy), lx, lxx

    plan = planner.solve(_state(v=1.0), np.tile([0.0, 0.4], (20, 1)), stage, terminal)
    assert np.all(plan.controls[:, 1] >= -1e-12)

    sched = plan.cmd_vel_schedule()
    expected_yr = plan.states[:, IV] * np.tan(plan.states[:, ISTEER]) / params.wheelbase_m
    assert np.allclose(sched[:, 0], plan.states[:, IV])
    assert np.allclose(sched[:, 1], expected_yr)


def test_solver_rejects_invalid_inputs() -> None:
    """Negative controls: invalid x0 dimension, non-positive dt, or empty controls raise."""
    planner = RoverPlanner()
    ref_st = np.zeros((2, NX))
    ref_u = np.zeros((1, NU))
    stage, terminal = _tracking_costs(ref_st, ref_u)

    with pytest.raises(ValueError, match="invalid"):
        planner.solve(np.zeros(4), ref_u, stage, terminal)
    with pytest.raises(ValueError, match="invalid"):
        planner.solve(np.zeros(NX), ref_u, stage, terminal, dt=0.0)
    with pytest.raises(ValueError, match="invalid"):
        planner.solve(np.zeros(NX), np.zeros((0, NU)), stage, terminal)
