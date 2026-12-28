"""Dedicated unit tests for the 20 Hz controller and async replanner (`plan_tracker.py`, `solve_worker.py`)."""

from __future__ import annotations

import dataclasses
import math
import time

import numpy as np
import pytest

import evader_py.guidance.solve_worker as solve_worker
from evader_py.goals import SWEEP_SPEEDS, GoalBuilder, enu_drive, shape_enu_waypoints
from evader_py.guidance.plan import (
    IlqrConfig,
    _plan_segments,
    _project_cursor,
    _sample_plan_gain,
    _sample_plan_state,
    resolve_cruise_speed,
    validate_waypoints,
)
from evader_py.guidance.plan_tracker import PlanTracker
from evader_py.guidance.solve_worker import _resample_local_reference
from evader_py.vehicles.rover import IV, IX, IY, IYAW, NU, NX, Rover, RoverParams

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


def test_cursor_projection_segment_clamping_and_local_resampling() -> None:
    """Segment helpers clamp controls/gains strictly inside ``[seg_start, seg_end)`` across cusps."""
    rover = Rover(HEAVY_ROVER)
    tracker = PlanTracker.from_waypoints(
        _state(), [4.0, 0.0], [0.0, 0.0], HEAVY_ROVER, speed_mps=1.5
    )
    plan = tracker.plan
    segs = _plan_segments(plan)
    assert len(segs) == 2
    s0_start, s0_end, _ = segs[0]
    s1_start, s1_end, _ = segs[1]

    # Segment 1 sampling at boundary s1_start == s0_end must read Segment 1's reverse control, not Segment 0
    u_s0, _ = _sample_plan_gain(plan, float(s0_end), seg_start=s0_start, seg_end=s0_end)
    u_s1, _ = _sample_plan_gain(plan, float(s1_start), seg_start=s1_start, seg_end=s1_end)
    assert u_s1[1] <= 0.0
    assert not np.allclose(u_s0, u_s1)

    # Local reference resampled near seg_end holds stationary terminal state (v=0, u=0) past cusp
    ref_st, ref_u = _resample_local_reference(
        rover, plan, float(s0_end) - 2.0, s0_start, s0_end, 0.1, 10
    )
    assert ref_st.shape == (11, NX) and ref_u.shape == (10, NU)
    assert np.allclose(ref_st[3:, IV], 0.0)
    assert np.allclose(ref_u[3:], 0.0)
    assert np.allclose(_sample_plan_state(rover, plan, float(s0_end), seg_end=s0_end)[IV], 0.0)

    # Monotonic cursor projection never moves backward below min_cursor
    c0 = _project_cursor(plan.states, 1.5, 0.2, 0, s0_end, 0.0)
    c1 = _project_cursor(plan.states, 0.5, 0.2, 0, s0_end, c0)
    assert c1 == c0


@pytest.mark.parametrize("shape", ["rectangle", "triangle", "figure8"])
@pytest.mark.parametrize("params", [HEAVY_ROVER, LIGHT_ROVER])
def test_closed_loop_completes_sweep_shapes_in_order(params: RoverParams, shape: str) -> None:
    """Both heavy and light rovers track all sweep shapes closed-loop within 1.0 m of waypoints."""
    xs, ys, _ = shape_enu_waypoints(shape, "small", "nominal")
    rover = Rover(params)
    x = _state(xs[0], ys[0], math.pi / 2.0)
    cfg = IlqrConfig(track_r_steer=0.2)
    tracker = PlanTracker.from_waypoints(
        x, xs[1:], ys[1:], params, speed_mps=SWEEP_SPEEDS["nominal"], config=cfg
    )
    path = [x[[IX, IY]].copy()]
    done = False
    for _ in range(1200):
        cmd = tracker.step(float(x[IX]), float(x[IY]), float(x[IYAW]), float(x[IV]))
        if cmd is None:
            done = True
            break
        x = rover.step(x, np.array([cmd.steer, cmd.throttle]), cfg.dt)
        path.append(x[[IX, IY]].copy())
    assert done
    pts = np.asarray(path)
    for wx, wy in zip(xs[1:], ys[1:], strict=True):
        assert float(np.min(np.hypot(pts[:, 0] - wx, pts[:, 1] - wy))) <= 1.0


def test_asterisk_cusp_tracking_without_shuttling_and_with_perturbation() -> None:
    """Tracker completes ``asterisk`` spokes without extra reversals, even from perturbed start."""
    xs, ys, _ = shape_enu_waypoints("asterisk", "medium", "nominal")
    rover = Rover(HEAVY_ROVER)
    x = _state(xs[0], ys[0], math.pi / 2.0)
    cfg = IlqrConfig(track_r_steer=0.2)
    tracker = PlanTracker.from_waypoints(
        x, xs[1:], ys[1:], HEAVY_ROVER, speed_mps=SWEEP_SPEEDS["nominal"], config=cfg
    )
    planned_reversals = len(_plan_segments(tracker.plan)) - 1
    # Perturb initial pose off-path and off-heading
    x = _state(xs[0] + 0.5, ys[0] - 0.25, math.pi / 2.0 + 0.35, 0.0)
    signs = []
    path = [x[[IX, IY]].copy()]
    done = False
    for _ in range(1200):
        cmd = tracker.step(float(x[IX]), float(x[IY]), float(x[IYAW]), float(x[IV]))
        if cmd is None:
            done = True
            break
        x = rover.step(x, np.array([cmd.steer, cmd.throttle]), cfg.dt)
        path.append(x[[IX, IY]].copy())
        if abs(float(x[IV])) > 0.12:
            signs.append(math.copysign(1.0, float(x[IV])))
    assert done
    assert int(np.count_nonzero(np.diff(signs))) <= planned_reversals
    pts = np.asarray(path)
    for wx, wy in zip(xs[1:], ys[1:], strict=True):
        assert float(np.min(np.hypot(pts[:, 0] - wx, pts[:, 1] - wy))) <= 1.0


def test_executes_short_k_turn_inside_minimum_turning_circle() -> None:
    """Short K-turn segments (< arrival_radius_m) are executed rather than prematurely skipped."""
    x0 = _state()
    tracker = PlanTracker.from_waypoints(
        x0, [0.0], [1.0], HEAVY_ROVER, speed_mps=1.0, config=IlqrConfig(track_r_steer=0.2)
    )
    rover = Rover(HEAVY_ROVER)
    x = x0.copy()
    done = False
    for _ in range(400):
        cmd = tracker.step(float(x[IX]), float(x[IY]), float(x[IYAW]), float(x[IV]), dt_s=0.05)
        if cmd is None:
            done = True
            break
        x = rover.step(x, np.array([cmd.steer, cmd.throttle]), 0.05)
    assert done
    assert math.hypot(float(x[IX]) - 0.0, float(x[IY]) - 1.0) <= IlqrConfig().arrival_radius_m


def test_global_fb_fallback_maintains_closed_loop_steering_when_replan_blocked() -> None:
    """When ``allow_replan=False`` outlasts the local horizon, ``global_fb`` still steers to goal."""
    params = RoverParams()
    rover = Rover(params)
    tracker = PlanTracker.from_waypoints(_state(), [5.0, 5.0], [0.0, 5.0], params, speed_mps=1.5)
    x = _state(0.0, 0.25, -0.08, 0.0)
    saw_global_fb = False
    done = False
    for _ in range(400):
        cmd = tracker.step(
            float(x[IX]),
            float(x[IY]),
            float(x[IYAW]),
            float(x[IV]),
            dt_s=0.05,
            allow_replan=False,
        )
        if cmd is None:
            done = True
            break
        if tracker.last_debug is not None and tracker.last_debug.mode == "global_fb":
            saw_global_fb = True
        x = rover.step(x, np.array([cmd.steer, cmd.throttle]), 0.05)
    assert saw_global_fb
    assert done
    assert math.hypot(float(x[IX]) - 5.0, float(x[IY]) - 5.0) <= 0.75


def test_global_replan_and_20hz_open_loop_coast_recovery() -> None:
    """Open-loop coasting freezes replans; returning to closed-loop replans and visits all points."""
    params = RoverParams()
    rover = Rover(params)
    tracker = PlanTracker.from_waypoints(_state(), [4.0, 4.0], [0.0, 4.0], params, speed_mps=1.5)
    x = _state()
    for _ in range(40):
        cmd_ol = tracker.step_open_loop(0.05)
        assert cmd_ol is not None
        assert tracker.last_debug is not None
        assert tracker.last_debug.mode == "open_loop"
        assert tracker.last_debug.allow_replan is False

    traj = []
    done = False
    for _ in range(450):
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


def test_ros_clock_continuity_across_open_loop_transitions() -> None:
    """Regression test: ``now_s`` -> ``step_open_loop`` -> ``now_s`` maintains one monotonic clock."""
    params = RoverParams()
    tracker = PlanTracker.from_waypoints(
        _state(), [8.0, 8.0], [0.0, 8.0], params, speed_mps=1.5, async_solve=True
    )
    try:
        assert tracker.step(0.0, 0.0, 0.0, 0.5, dt_s=0.05, now_s=150.0) is not None
        for k in range(1, 6):
            assert tracker.step_open_loop(0.05) is not None
            assert math.isclose(tracker._clock_s, 150.0 + 0.05 * k, abs_tol=1e-9)
        assert tracker.step(0.5, 0.45, 0.1, 0.8, dt_s=0.05, now_s=150.30) is not None
        time.sleep(0.03)
        assert tracker.step(0.55, 0.42, 0.1, 0.8, dt_s=0.05, now_s=150.35) is not None
        assert tracker.last_debug is not None
        assert tracker.last_debug.local_cursor < 5.0
        assert tracker.index < 10
    finally:
        tracker.close()


def test_command_history_latency_compensation_replays_past_commands() -> None:
    """``lead_s`` replays applied multi-step commands over ``[t_now - lead_s, t_now]``."""
    params = RoverParams()
    rover = Rover(params)
    tracker = PlanTracker.from_waypoints(_state(), [8.0], [2.0], params, speed_mps=1.5)
    x_true = _state()
    history = [(0.0, x_true.copy())]
    for step_i in range(8):
        t_now = step_i * 0.05
        delayed_idx = max(0, len(history) - 1 - 3)
        t_obs, x_obs = history[delayed_idx]
        cmd = tracker.step(
            float(x_obs[IX]),
            float(x_obs[IY]),
            float(x_obs[IYAW]),
            float(x_obs[IV]),
            dt_s=0.05,
            lead_s=t_now - t_obs,
            now_s=t_now,
        )
        assert cmd is not None and tracker.last_debug is not None
        assert np.allclose(
            tracker.last_debug.x_curr[[IX, IY, IYAW, IV]],
            x_true[[IX, IY, IYAW, IV]],
            atol=1e-4,
        )
        x_true = rover.step(x_true, np.array([cmd.steer, cmd.throttle]), 0.05)
        history.append((t_now + 0.05, x_true.copy()))


def test_tracker_with_delay_accel_steer_limits_and_closed_loop_return_to_start() -> None:
    """Closed-loop paths ending at start do not exit early and handle actuator delay/limits."""
    params = RoverParams(
        speed_delay_s=0.3,
        max_accel_mps2=2.5,
        steer_rate_max_rad_s=2.0,
        steer_deadzone=0.08,
    )
    rover = Rover(params)
    tracker = PlanTracker.from_waypoints(
        _state(), [4.0, 4.0, 0.0], [0.0, 4.0, 0.0], params, speed_mps=1.5
    )
    x = _state()
    # First step at start pose (0, 0) must not terminate early even though final goal is (0, 0)
    cmd0 = tracker.step(0.0, 0.0, 0.0, 0.0, dt_s=0.05)
    assert cmd0 is not None
    x = rover.step(x, np.array([cmd0.steer, cmd0.throttle]), 0.05)
    done = False
    for _ in range(550):
        cmd = tracker.step(float(x[IX]), float(x[IY]), float(x[IYAW]), float(x[IV]), dt_s=0.05)
        if cmd is None:
            done = True
            break
        x = rover.step(x, np.array([cmd.steer, cmd.throttle]), 0.05)
    assert done
    assert math.hypot(float(x[IX]), float(x[IY])) <= 0.75


def test_replan_triggers_debug_telemetry_and_config_hot_swap() -> None:
    """``PlanStepDebug`` logs stride/drift triggers, gain attributions, and live ``update_config``."""
    cfg = IlqrConfig(dt=0.1, replan_stride=3)
    tracker = PlanTracker.from_waypoints(
        _state(), [6.0], [0.0], RoverParams(), speed_mps=1.5, config=cfg
    )
    assert tracker.last_debug is None and tracker.local_plan is not None

    cmd = tracker.step(0.0, 0.05, 0.02, 0.0, dt_s=0.1)
    assert cmd is not None and tracker.last_debug is not None
    dbg = tracker.last_debug
    assert dbg.mode == "local_ilqr" and dbg.local_replanned is False
    assert np.allclose(dbg.du_by_state.sum(axis=1), dbg.du_fb)
    assert np.allclose(dbg.u_raw, dbg.ref_u + dbg.du_fb)
    assert math.isclose(
        dbg.stage_cost,
        dbg.stage_cost_pos + dbg.stage_cost_yaw + dbg.stage_cost_v + dbg.stage_cost_u,
    )

    # Stride replan trigger
    for px in (0.1, 0.2, 0.35):
        assert tracker.step(px, 0.02, 0.0, 0.8, dt_s=0.1) is not None
    assert tracker.last_debug.local_replanned is True
    assert tracker.last_debug.local_replan_reason == "stride"

    # Position drift replan trigger
    assert tracker.step(0.4, 0.65, 0.05, 1.0, dt_s=0.05) is not None
    assert tracker.last_debug.local_replanned is True
    assert tracker.last_debug.local_replan_reason == "pos_err"

    # Heading drift replan trigger
    assert tracker.step(0.45, 0.65, 0.55, 1.0, dt_s=0.05) is not None
    assert tracker.last_debug.local_replanned is True
    assert tracker.last_debug.local_replan_reason == "yaw_err"

    # Hot-swap config invalidates local plan and re-solves cleanly on next step
    tracker.update_config(IlqrConfig(dt=0.1, track_r_steer=0.25))
    assert tracker.local_plan is None
    assert tracker.step(0.5, 0.6, 0.4, 1.0, dt_s=0.05) is not None
    assert tracker.local_plan is not None
    assert tracker.last_debug.local_replan_reason == "none"


@pytest.mark.parametrize(("speed_mps", "expected"), [(0.0, True), (0.5, False)])
def test_stall_watchdog_and_to_command_kinematics(speed_mps: float, expected: bool) -> None:
    """Parked rover trips ``stalled`` after timeout; moving rover does not; braking keeps yaw sign."""
    cfg = IlqrConfig(progress_timeout_s=2.0)
    tracker = PlanTracker.from_waypoints(
        _state(), [6.0], [0.0], RoverParams(), speed_mps=1.0, config=cfg
    )
    tripped = [tracker.stalled(speed_mps * 0.05 * k, 0.0, 0.05) for k in range(100)]
    assert any(tripped) is expected
    assert not any(tripped[:40])

    # Braking while moving forward with left steer keeps positive CCW yaw rate
    cmd = tracker._to_command(0, np.array([1.0, -0.8], dtype=float), _state(v=1.5))
    assert cmd.vx_mps < 0.0 and cmd.yaw_rate_rad_s > 0.0


def test_async_worker_non_blocking_recovery_and_late_segment_clamping(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Async worker keeps 20 Hz ticks non-blocking, survives exceptions, and clamps late swaps."""
    pose = {"n": 3.0, "e": 0.0, "yaw_deg": 0.0}
    content = GoalBuilder.guidance("rectangle", "small", "nominal", pose=pose, seed=0)[1]["content"]
    xs, ys, _, course = enu_drive(pose, content["trajectory"], content["speed_mps"])
    params = RoverParams()
    rover = Rover(params)
    x = _state(xs[0], ys[0], course)
    tracker = PlanTracker.from_waypoints(x, xs[1:], ys[1:], params, speed_mps=1.5, async_solve=True)

    real_solve = solve_worker._execute_solve
    calls = 0

    def fail_first_global(req: solve_worker._SolveRequest) -> solve_worker._SolveResult:
        nonlocal calls
        if req.need_global:
            calls += 1
            if calls == 1:
                raise np.linalg.LinAlgError("simulated singular solve")
        return real_solve(req)

    monkeypatch.setattr(solve_worker, "_execute_solve", fail_first_global)
    try:
        now_s = 0.0
        max_wall_s = 0.0
        done = False
        for tick in range(900):
            if tick == 25:
                x[IY] -= 2.2
            t0 = time.perf_counter()
            cmd = tracker.step(
                float(x[IX]), float(x[IY]), float(x[IYAW]), float(x[IV]), dt_s=0.05, now_s=now_s
            )
            max_wall_s = max(max_wall_s, time.perf_counter() - t0)
            if cmd is None:
                done = True
                break
            if tracker.last_debug is not None and tracker.last_debug.solve_inflight:
                time.sleep(0.003)
            x = rover.step(x, np.array([cmd.steer, cmd.throttle]), 0.05)
            now_s += 0.05

        assert done
        assert calls >= 2
        assert tracker.global_replans >= 1
        assert max_wall_s < 0.025
    finally:
        tracker.close()

    # Late global plan swap with short initial segment clamps inside segment 0
    sync_tracker = PlanTracker.from_waypoints(_state(), [8.0], [0.0], params, speed_mps=1.5)
    states = sync_tracker.plan.states.copy()
    states[0, IV] = 0.1
    states[1:3, IV] = -0.5
    states[3:, IV] = 0.5
    late = dataclasses.replace(sync_tracker.plan, states=states, segments=())
    assert sync_tracker.local_plan is not None
    sync_tracker._apply_solve_result(
        solve_worker._SolveResult(
            gen=sync_tracker._gen,
            req_time_s=0.0,
            global_replanned=True,
            global_reason="pos_err",
            local_reason="global",
            next_wp=0,
            global_plan=late,
            local_plan=sync_tracker.local_plan,
        ),
        3.0 * sync_tracker.plan.dt,
    )
    assert sync_tracker.index == 0


def test_config_and_waypoint_validation_negative_controls() -> None:
    """Negative controls: bad IlqrConfig, mismatched waypoints, or negative cruise speed raise."""
    with pytest.raises(ValueError, match="track_r_throttle"):
        IlqrConfig(track_r_throttle=0.0)
    with pytest.raises(ValueError, match="track_q_pos"):
        IlqrConfig(track_q_pos=-1.0)
    with pytest.raises(ValueError, match="local_max_iterations"):
        IlqrConfig(local_max_iterations=0)
    with pytest.raises(ValueError, match="global_replan_cooldown_steps"):
        IlqrConfig(global_replan_cooldown_steps=-1)
    with pytest.raises(ValueError, match="non-empty and equal length"):
        validate_waypoints([1.0, 2.0], [1.0])
    with pytest.raises(ValueError, match="finite"):
        validate_waypoints([math.inf], [0.0])
    with pytest.raises(ValueError, match="non-negative"):
        resolve_cruise_speed(-0.1, RoverParams())
