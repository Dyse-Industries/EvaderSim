"""Unit tests for the Rover iLQR trajectory planner."""

from __future__ import annotations

import math
import time

import numpy as np
import pytest

from evader_py.goals import GoalBuilder, enu_drive
from evader_py.guidance.ilqr import (
    EvaderGlobalPlanner,
    IlqrConfig,
    PlanTracker,
    RoverPlanner,
    _batch_linearize,
    _rk4_step,
)
from evader_py.vehicles.rover import ISTEER, IV, IX, IY, IYAW, NU, NX, Rover, RoverParams


def _state(x: float = 0.0, y: float = 0.0, yaw: float = 0.0, v: float = 0.0) -> np.ndarray:
    s = np.zeros(NX, dtype=float)
    s[IX], s[IY], s[IYAW], s[IV] = x, y, yaw, v
    return s


def test_rk4_matches_rover_step() -> None:
    """Sub-stepped RK4 matches ``Rover.step`` at planner dt, including delay and actuator limits."""
    for params in (
        RoverParams(),
        RoverParams(
            speed_delay_s=0.30,
            max_accel_mps2=2.0,
            steer_rate_max_rad_s=1.5,
            steer_deadzone=0.1,
        ),
    ):
        rover = Rover(params)
        x = _state(1.0, -2.0, 0.4, 1.2)
        x[ISTEER] = 0.08
        u = np.array([0.6, 0.7], dtype=float)
        assert np.allclose(_rk4_step(rover, x, u, 0.1), rover.step(x, u, 0.1), atol=1e-6)


def test_plan_is_dynamically_feasible_and_reaches_goal() -> None:
    """Planned transitions obey ``Rover.step`` and controls stay in ``[-1, 1]``."""
    params = RoverParams()
    rover = Rover(params)
    plan = RoverPlanner(params, dt=0.1, max_iterations=25).plan_waypoints(
        _state(), [4.0, 4.0], [0.0, 4.0], [1.5, 1.5]
    )
    assert np.all(np.abs(plan.controls) <= 1.0 + 1e-12)
    for k in range(len(plan.controls)):
        assert np.allclose(
            plan.states[k + 1], rover.step(plan.states[k], plan.controls[k], plan.dt), atol=1e-5
        )
    assert math.hypot(plan.states[-1, IX] - 4.0, plan.states[-1, IY] - 4.0) < 0.75


@pytest.mark.parametrize("shape", ["rectangle", "triangle", "asterisk"])
def test_shape_scenarios(shape: str) -> None:
    """Sweep shapes produce finite, bounded plans passing near each waypoint."""
    pose = {"n": 3.0, "e": 0.0, "yaw_deg": 0.0}
    content = GoalBuilder.guidance(shape, "small", "nominal", pose=pose, seed=0)[1]["content"]
    xs, ys, vs, course = enu_drive(pose, content["trajectory"], content["speed_mps"])

    plan = RoverPlanner(RoverParams(), dt=0.1, max_iterations=25).plan_waypoints(
        _state(xs[0], ys[0], course), xs[1:], ys[1:], vs[1:]
    )
    assert np.all(np.isfinite(plan.states)) and np.all(np.abs(plan.controls) <= 1.0 + 1e-12)
    for wx, wy in zip(xs[1:], ys[1:], strict=True):
        assert float(np.min(np.hypot(plan.states[:, IX] - wx, plan.states[:, IY] - wy))) < 1.25


def test_cmd_vel_and_custom_cost_reuse() -> None:
    """``cmd_vel_schedule`` matches bicycle kinematics and ``solve`` accepts custom costs."""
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
        dx, dy = float(x[IX] - 4.0), float(x[IY] - 1.0)
        lx, lxx = np.zeros(NX), np.zeros((NX, NX))
        lx[IX], lx[IY] = 40.0 * dx, 40.0 * dy
        lxx[IX, IX] = lxx[IY, IY] = 40.0
        return 20.0 * (dx * dx + dy * dy), lx, lxx

    plan = planner.solve(_state(v=0.5), np.tile([0.0, 0.5], (35, 1)), stage, terminal)
    assert np.all(plan.controls[:, 1] >= -1e-12)
    assert math.hypot(plan.states[-1, IX] - 4.0, plan.states[-1, IY] - 1.0) < 0.75

    sched = plan.cmd_vel_schedule()
    expected_yr = plan.states[:, IV] * np.tan(plan.states[:, ISTEER]) / params.wheelbase_m
    assert np.allclose(sched[:, 0], plan.states[:, IV])
    assert np.allclose(sched[:, 1], expected_yr)


def test_plan_tracker_reaches_goal_closed_loop() -> None:
    """``PlanTracker`` drives ``Rover`` along a plan and finishes within arrival radius."""
    params = RoverParams()
    rover = Rover(params)
    plan = RoverPlanner(params, dt=0.1, max_iterations=25).plan_waypoints(
        _state(), [4.0, 4.0], [0.0, 4.0], [1.5, 1.5]
    )
    tracker = PlanTracker(plan, arrival_radius_m=0.75)
    x = _state(0.0, 0.2, 0.05, 0.0)  # perturbed start
    done = False
    for _ in range(len(plan.controls) + 30):
        cmd = tracker.step(float(x[IX]), float(x[IY]), float(x[IYAW]), float(x[IV]))
        if cmd is None:
            done = True
            break
        x = rover.step(x, np.array([cmd.steer, cmd.throttle], dtype=float), plan.dt)
    assert done
    assert math.hypot(float(x[IX]) - 4.0, float(x[IY]) - 4.0) <= 0.75


def test_plan_tracker_coasts_open_loop_to_completion() -> None:
    """When sight is lost mid-run, ``step_open_loop`` finishes the planned trajectory."""
    params = RoverParams()
    rover = Rover(params)
    plan = RoverPlanner(params, dt=0.1, max_iterations=25).plan_waypoints(
        _state(), [4.0, 4.0], [0.0, 4.0], [1.5, 1.5]
    )
    tracker = PlanTracker(plan)
    x = _state()
    done = False
    for step in range(len(plan.controls) + 10):
        if step < 10:
            cmd = tracker.step(float(x[IX]), float(x[IY]), float(x[IYAW]), float(x[IV]))
        else:
            cmd = tracker.step_open_loop(plan.dt)
        if cmd is None:
            done = True
            break
        x = rover.step(x, np.array([cmd.steer, cmd.throttle], dtype=float), plan.dt)
    assert done
    assert math.hypot(float(x[IX]) - 4.0, float(x[IY]) - 4.0) < 0.75


def test_plan_tracker_tracks_asterisk_with_reversals_and_perturbation() -> None:
    """Cusp-aware Pure Pursuit tracks the full ``asterisk`` shape from a perturbed start."""
    pose = {"n": 3.0, "e": 0.0, "yaw_deg": 0.0}
    content = GoalBuilder.guidance("asterisk", "small", "nominal", pose=pose, seed=0)[1]["content"]
    xs, ys, vs, course = enu_drive(pose, content["trajectory"], content["speed_mps"])

    params = RoverParams()
    rover = Rover(params)
    plan = RoverPlanner(params, dt=0.1, max_iterations=25).plan_waypoints(
        _state(xs[0], ys[0], course), xs[1:], ys[1:], vs[1:]
    )
    tracker = PlanTracker(plan, arrival_radius_m=0.75)
    # Perturbed 0.8 m off-path and 35 deg off-heading
    x = _state(xs[0] + 0.8, ys[0] - 0.3, course + 0.6, 0.0)
    traj = []
    done = False
    for _ in range(len(plan.controls) * 3):
        cmd = tracker.step(float(x[IX]), float(x[IY]), float(x[IYAW]), float(x[IV]))
        if cmd is None:
            done = True
            break
        traj.append((float(x[IX]), float(x[IY])))
        x = rover.step(x, np.array([cmd.steer, cmd.throttle], dtype=float), plan.dt)
    assert done
    pts = np.asarray(traj)
    for wx, wy in zip(xs[1:], ys[1:], strict=True):
        assert float(np.min(np.hypot(pts[:, 0] - wx, pts[:, 1] - wy))) < 1.25


def test_plan_tracker_global_replans_on_large_deviation() -> None:
    """Large off-path / heading deviation triggers a global replan and still reaches the goal."""
    params = RoverParams()
    rover = Rover(params)
    plan = RoverPlanner(params, dt=0.1, max_iterations=25).plan_waypoints(
        _state(), [4.0, 4.0], [0.0, 4.0], [1.5, 1.5]
    )
    tracker = PlanTracker(plan, arrival_radius_m=0.75)
    # Start 2.5 m off-path and facing 150 deg away from the plan.
    x = _state(0.0, -2.5, 2.6, 0.0)
    done = False
    for _ in range(200):
        cmd = tracker.step(float(x[IX]), float(x[IY]), float(x[IYAW]), float(x[IV]))
        if cmd is None:
            done = True
            break
        x = rover.step(x, np.array([cmd.steer, cmd.throttle], dtype=float), plan.dt)
    assert done
    assert tracker.global_replans >= 1
    assert math.hypot(float(x[IX]) - 4.0, float(x[IY]) - 4.0) <= 0.75


def test_to_command_yaw_rate_matches_actual_velocity_sign() -> None:
    """Braking while moving forward with left steer must keep positive (CCW) yaw rate."""
    params = RoverParams()
    plan = RoverPlanner(params, dt=0.1, max_iterations=10).plan_waypoints(
        _state(), [4.0], [0.0], [1.5]
    )
    tracker = PlanTracker(plan)
    # Moving forward at +1.5 m/s, commanding full left steer (+1.0) and braking (-0.8)
    s = _state(0.0, 0.0, 0.0, 1.5)
    cmd = tracker._to_command(0, np.array([1.0, -0.8], dtype=float), s)
    assert cmd.vx_mps < 0.0
    assert cmd.yaw_rate_rad_s > 0.0


def test_plan_tracker_20hz_matches_10hz_plan_and_keeps_waypoints_after_coast() -> None:
    """20 Hz ``step(dt_s=0.05)`` tracks cleanly and open-loop coasting does not drop waypoints."""
    params = RoverParams()
    rover = Rover(params)
    plan = RoverPlanner(params, dt=0.1, max_iterations=25).plan_waypoints(
        _state(), [4.0, 4.0], [0.0, 4.0], [1.5, 1.5]
    )
    tracker = PlanTracker(plan, arrival_radius_m=0.75)
    x = _state()
    # Coast open-loop for 3 s (simulating temporary EKF coasting) while rover stays at origin
    for _ in range(60):
        tracker.step_open_loop(0.05)
    # Lock returns at origin: global replan must keep BOTH waypoints (4, 0) and (4, 4)
    traj = []
    done = False
    for _ in range(400):
        cmd = tracker.step(float(x[IX]), float(x[IY]), float(x[IYAW]), float(x[IV]), dt_s=0.05)
        if cmd is None:
            done = True
            break
        traj.append((float(x[IX]), float(x[IY])))
        x = rover.step(x, np.array([cmd.steer, cmd.throttle], dtype=float), 0.05)
    assert done
    assert tracker.global_replans >= 1
    pts = np.asarray(traj)
    assert float(np.min(np.hypot(pts[:, 0] - 4.0, pts[:, 1] - 0.0))) < 1.0
    assert math.hypot(float(x[IX]) - 4.0, float(x[IY]) - 4.0) <= 0.75


def test_ilqr_plans_and_tracks_with_delay_accel_and_steer_limits() -> None:
    """``RoverPlanner`` and ``PlanTracker`` converge with speed delay and actuator limits active."""
    params = RoverParams(
        speed_delay_s=0.3,
        max_accel_mps2=2.5,
        steer_rate_max_rad_s=2.0,
        steer_deadzone=0.08,
    )
    rover = Rover(params)
    plan = RoverPlanner(params, dt=0.1, max_iterations=30).plan_waypoints(
        _state(), [4.0, 4.0], [0.0, 4.0], [1.5, 1.5]
    )
    assert np.all(np.isfinite(plan.states))
    assert math.hypot(plan.states[-1, IX] - 4.0, plan.states[-1, IY] - 4.0) < 0.75
    tracker = PlanTracker(plan, arrival_radius_m=0.75)
    x = _state()
    done = False
    for _ in range(len(plan.controls) * 2 + 40):
        cmd = tracker.step(float(x[IX]), float(x[IY]), float(x[IYAW]), float(x[IV]), dt_s=0.05)
        if cmd is None:
            done = True
            break
        x = rover.step(x, np.array([cmd.steer, cmd.throttle], dtype=float), 0.05)
    assert done
    assert math.hypot(float(x[IX]) - 4.0, float(x[IY]) - 4.0) <= 0.75


def test_ilqr_config_validation_and_custom_weights() -> None:
    """``IlqrConfig`` rejects invalid parameters and wires custom weights into planner/tracker."""
    with pytest.raises(ValueError, match="r_throttle"):
        IlqrConfig(r_throttle=0.0)
    with pytest.raises(ValueError, match="q_pos"):
        IlqrConfig(q_pos=-1.0)
    with pytest.raises(ValueError, match="max_iterations"):
        IlqrConfig(max_iterations=0)

    cfg = IlqrConfig(dt=0.1, max_iterations=20, r_throttle=0.2, track_r_throttle=0.2)
    params = RoverParams()
    rover = Rover(params)
    plan = RoverPlanner(params, config=cfg).plan_waypoints(_state(), [4.0], [0.0], [1.5])
    tracker = PlanTracker(plan, config=cfg)
    x = _state()
    done = False
    for _ in range(len(plan.controls) + 30):
        cmd = tracker.step(float(x[IX]), float(x[IY]), float(x[IYAW]), float(x[IV]))
        if cmd is None:
            done = True
            break
        x = rover.step(x, np.array([cmd.steer, cmd.throttle], dtype=float), plan.dt)
    assert done
    assert math.hypot(float(x[IX]) - 4.0, float(x[IY]) - 0.0) <= cfg.arrival_radius_m


def test_plan_tracker_last_debug_internals() -> None:
    """``PlanTracker.last_debug`` records local/global modes, reasons, gains, and stage cost."""
    cfg = IlqrConfig(dt=0.1, max_iterations=20, replan_stride=3)
    params = RoverParams()
    tracker = PlanTracker.from_waypoints(_state(), [5.0], [0.0], [1.5], params, config=cfg)
    assert tracker.last_debug is None
    assert tracker.local_plan is not None

    # Nominal tracking uses the active local iLQR plan without re-solving on step 0.
    cmd = tracker.step(0.0, 0.05, 0.02, 0.0, dt_s=0.1)
    assert cmd is not None
    dbg = tracker.last_debug
    assert dbg is not None
    assert dbg.mode == "local_ilqr"
    assert dbg.local_replanned is False
    assert dbg.gain.shape == (NU, NX)
    assert dbg.du_by_state.shape == (NU, NX)
    assert np.allclose(dbg.du_by_state.sum(axis=1), dbg.du_fb)
    assert np.allclose(dbg.u_raw, dbg.ref_u + dbg.du_fb)
    assert np.allclose(dbg.u_cmd, [cmd.steer, cmd.throttle])
    assert math.isclose(
        dbg.stage_cost,
        dbg.stage_cost_pos + dbg.stage_cost_yaw + dbg.stage_cost_v + dbg.stage_cost_u,
    )

    # Orthogonal condition 1 (progress): advancing replan_stride steps triggers a stride solve.
    assert tracker.step(0.1, 0.02, 0.0, 0.5, dt_s=0.1) is not None
    assert tracker.step(0.2, 0.02, 0.0, 0.8, dt_s=0.1) is not None
    assert tracker.step(0.35, 0.02, 0.0, 1.0, dt_s=0.1) is not None
    assert tracker.last_debug is not None
    assert tracker.last_debug.local_replanned is True
    assert tracker.last_debug.local_replan_reason == "stride"

    # Orthogonal condition 2 (drift): medium off-path error triggers an immediate pos_err solve.
    cmd_loc = tracker.step(0.4, 0.6, 0.1, 1.0, dt_s=0.05)
    assert cmd_loc is not None
    dbg_loc = tracker.last_debug
    assert dbg_loc is not None
    assert dbg_loc.mode == "local_ilqr"
    assert dbg_loc.local_replanned is True
    assert dbg_loc.local_replan_reason == "pos_err"
    assert math.isfinite(dbg_loc.local_plan_cost)
    assert dbg_loc.local_plan_iterations >= 1

    # Open-loop fallback
    cmd_ol = tracker.step_open_loop(0.05)
    assert cmd_ol is not None
    assert tracker.last_debug is not None
    assert tracker.last_debug.mode == "open_loop"


def test_closed_loop_path_does_not_finish_at_start() -> None:
    """A path ending at its start point must not terminate on the first step."""
    params = RoverParams()
    plan = RoverPlanner(params, dt=0.1, max_iterations=20).plan_waypoints(
        _state(0.0, 0.0, 0.0, 0.0), [4.0, 4.0, 0.0], [0.0, 4.0, 0.0], [1.5, 1.5, 1.5]
    )
    tracker = PlanTracker(plan, arrival_radius_m=0.75)
    cmd = tracker.step(0.0, 0.0, 0.0, 0.0, dt_s=0.05)
    assert cmd is not None


def test_open_loop_coast_advances_global_replan_cooldown() -> None:
    """Coasting in ``step_open_loop`` advances the global replan cooldown timer."""
    cfg = IlqrConfig(dt=0.1, max_iterations=15, global_replan_cooldown_steps=10)
    plan = RoverPlanner(RoverParams(), config=cfg).plan_waypoints(_state(), [8.0], [0.0], [1.5])
    tracker = PlanTracker(plan, config=cfg)
    # Trigger a global replan to reset _steps_since_global to 0
    cmd0 = tracker.step(0.0, 3.0, 0.0, 0.0, dt_s=0.1)
    assert cmd0 is not None and tracker.last_debug is not None
    assert tracker.last_debug.global_replanned is True
    # Coast open-loop for the full cooldown duration (10 * 0.1s = 1.0s)
    for _ in range(20):
        assert tracker.step_open_loop(0.05) is not None
    # On lock return with large error, global replan should fire immediately
    cmd1 = tracker.step(0.0, 6.0, 0.0, 0.0, dt_s=0.05)
    assert cmd1 is not None and tracker.last_debug is not None
    assert tracker.last_debug.global_replanned is True


def test_coarse_dt_batch_linearize_matches_finite_difference() -> None:
    """Sub-chained ``_batch_linearize`` stays accurate at coarse ``global_dt`` and fast servo tau."""
    params = RoverParams(
        steer_time_constant_s=0.0315,
        speed_time_constant_s=0.648,
        top_speed_mps=4.11,
        steer_gain_fwd_left=2.7,
        steer_gain_fwd_right=2.8,
        steer_gain_rev_left=1.4,
        steer_gain_rev_right=1.6,
    )
    rover = Rover(params)
    dt = 0.4
    x0 = _state(1.0, -0.5, 0.3, 1.4)
    x0[ISTEER] = 0.12
    u0 = np.array([0.45, 0.6], dtype=float)
    x1 = _rk4_step(rover, x0, u0, dt)
    f_jac, g_jac = _batch_linearize(rover, np.vstack((x0, x1)), u0[None, :], dt)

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


def test_evader_global_planner_sliding_window_and_progress_replans() -> None:
    """Bounded coarse global window slides forward on progress and completes a multi-leg route."""
    pose = {"n": 3.0, "e": 0.0, "yaw_deg": 0.0}
    content = GoalBuilder.guidance("rectangle", "large", "slow", pose=pose, seed=0)[1]["content"]
    xs, ys, vs, course = enu_drive(pose, content["trajectory"], content["speed_mps"])

    cfg = IlqrConfig(
        dt=0.1,
        global_dt=0.4,
        global_horizon_steps=20,
        global_replan_stride=6,
        horizon_steps=15,
        replan_stride=5,
    )
    params = RoverParams()
    rover = Rover(params)
    x = _state(xs[0], ys[0], course, 0.0)

    gm = EvaderGlobalPlanner(xs[1:], ys[1:], vs[1:], params, config=cfg)
    w0 = gm.solve_window(x, next_wp=0)
    assert len(w0.controls) == cfg.global_horizon_steps
    assert w0.reaches_goal is False
    # Mid-route truncated window keeps cruising rather than braking to v=0 at window boundary.
    assert float(w0.states[-1, IV]) > 0.4

    tracker = PlanTracker.from_waypoints(x, xs[1:], ys[1:], vs[1:], params, config=cfg)
    stride_global_replans = 0
    stride_local_replans = 0
    traj = []
    done = False
    for _ in range(2400):
        cmd = tracker.step(float(x[IX]), float(x[IY]), float(x[IYAW]), float(x[IV]), dt_s=0.05)
        if cmd is None:
            done = True
            break
        dbg = tracker.last_debug
        assert dbg is not None
        if dbg.global_replanned and dbg.global_replan_reason == "stride":
            stride_global_replans += 1
        if dbg.local_replanned and dbg.local_replan_reason == "stride":
            stride_local_replans += 1
        traj.append((float(x[IX]), float(x[IY])))
        x = rover.step(x, np.array([cmd.steer, cmd.throttle], dtype=float), 0.05)

    assert done
    assert stride_global_replans >= 4
    assert stride_local_replans >= 20
    pts = np.asarray(traj)
    for wx, wy in zip(xs[1:], ys[1:], strict=True):
        assert float(np.min(np.hypot(pts[:, 0] - wx, pts[:, 1] - wy))) < 1.25


def test_async_plan_tracker_non_blocking_step_and_drift_recovery() -> None:
    """``async_solve=True`` offloads replans to the background thread without stalling 20 Hz steps."""
    cfg = IlqrConfig(dt=0.1, global_dt=0.4, global_horizon_steps=20, global_replan_stride=6)
    params = RoverParams()
    rover = Rover(params)
    x = _state(0.0, 0.0, 0.0, 0.0)
    tracker = PlanTracker.from_waypoints(
        x,
        [8.0, 8.0, 0.0],
        [0.0, 8.0, 8.0],
        [1.5, 1.5, 1.5],
        params,
        config=cfg,
        async_solve=True,
    )
    try:
        now_s = 0.0
        max_step_wall_s = 0.0
        done = False
        for tick in range(900):
            # Inject a large lateral jump mid-leg to trigger an async global + local drift solve.
            if tick == 40:
                x[IY] -= 2.2
            t0 = time.perf_counter()
            cmd = tracker.step(
                float(x[IX]),
                float(x[IY]),
                float(x[IYAW]),
                float(x[IV]),
                dt_s=0.05,
                now_s=now_s,
            )
            max_step_wall_s = max(max_step_wall_s, time.perf_counter() - t0)
            if cmd is None:
                done = True
                break
            # Pace background worker realistically (~2 ms per 50 ms sim tick) so async swaps land.
            if tracker.last_debug is not None and tracker.last_debug.solve_inflight:
                time.sleep(0.002)
            x = rover.step(x, np.array([cmd.steer, cmd.throttle], dtype=float), 0.05)
            now_s += 0.05

        assert done
        assert tracker.global_replans >= 1
        assert max_step_wall_s < 0.025
        assert math.hypot(float(x[IX]) - 0.0, float(x[IY]) - 8.0) <= cfg.arrival_radius_m
    finally:
        tracker.close()
