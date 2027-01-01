"""Tests for ``PathTracker`` driving the 35-state ``TerrainRover``."""

from __future__ import annotations

import math
import time

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from evader_py.goals import GoalBuilder, enu_drive
from evader_py.guidance.global_planner import GlobalPlanner
from evader_py.guidance.local_solver import IlqrSolver, RoverControlModel
from evader_py.guidance.path_tracker import PathTracker
from evader_py.guidance.plan import IlqrConfig
from evader_py.guidance.planning_model import RoverPlanningModel
from evader_py.vehicles import terrain_rover as tr

ROBOTS = ("rover", "rover_heavy")
CFG = IlqrConfig()
TICK_S = 0.05
DELAY_TICKS = 3
POSE = {"n": 3.0, "e": 0.0, "yaw_deg": 0.0}


class MirroredSteer(RoverControlModel):
    """Negative control: believes the steering turns the other way."""

    def dynamics(self, x: np.ndarray, u: np.ndarray) -> np.ndarray:
        """Dynamics with the steering stick flipped."""
        return super().dynamics(x, u * np.array([-1.0, 1.0]))

    def jacobian(self, x: np.ndarray, u: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Jacobians with the steering stick flipped."""
        a_mat, b_mat = super().jacobian(x, u * np.array([-1.0, 1.0]))
        return a_mat, b_mat * np.array([-1.0, 1.0])


def _tracker(
    robot: str,
    waypoints: list[tuple[float, float]],
    x0: np.ndarray | None = None,
    speed: float = 2.0,
    model: type[RoverControlModel] = RoverControlModel,
    *,
    background: bool = False,
) -> PathTracker:
    planner = GlobalPlanner(RoverPlanningModel.load(robot, "flat", 1.0), CFG)
    solver = IlqrSolver(model.load(robot, "flat", 1.0), CFG)
    x0 = np.zeros(5) if x0 is None else x0
    return PathTracker(planner, solver, x0, waypoints, speed, background=background)


def _drive(
    robot: str, shape: str, model: type[RoverControlModel], lost: tuple[float, float] = (0.0, 0.0)
) -> tuple[bool, np.ndarray]:
    """Drive a shape from 0.5 m to the side with late odometry. Returns (finished, misses)."""
    goal = GoalBuilder.guidance(shape, "small", "nominal", pose=POSE, seed=0)[1]["content"]
    xs, ys, _, course = enu_drive(POSE, goal["trajectory"], goal["speed_mps"])
    waypoints = list(zip(xs[1:], ys[1:], strict=True))
    rover = tr.TerrainRover(robot, "flat", dt=0.01, n_sub=5)
    rover.state = rover.at_rest(
        xs[0] + 0.5 * math.sin(course), ys[0] - 0.5 * math.cos(course), course
    )
    odom: list[tuple[float, float, float, float]] = []
    tracker, misses, limit = None, np.full(len(waypoints), np.inf), 1
    for tick in range(10_000):
        s = rover.state
        yaw = Rotation.from_quat(s[tr.IQ], scalar_first=True).as_euler("ZYX")[0]
        odom.append((s[0], s[1], yaw, s[tr.IV][0]))
        if tracker is None:
            x0 = np.array([*odom[0], 0.0])
            tracker = _tracker(robot, waypoints, x0, goal["speed_mps"], model)
            limit = int(1.5 * len(tracker.plan.controls) * CFG.dt / TICK_S)
        misses = np.minimum(misses, np.hypot(*(np.array(waypoints) - odom[-1][:2]).T))
        now, seen = tick * TICK_S, max(0, tick - DELAY_TICKS)
        if lost[0] <= now < lost[1]:
            out = tracker.step_open_loop(now)
        else:
            out = tracker.step(*odom[seen], now, lead_s=(tick - seen) * TICK_S)
        if out is None or tick >= limit:
            return out is None, misses
        for _ in range(round(TICK_S / rover.dt)):
            rover.step(out.steer, out.throttle)
    raise AssertionError("unreachable")


@pytest.mark.parametrize("robot", ROBOTS)
@pytest.mark.parametrize("shape", ["rectangle", "asterisk"])
def test_finishes_shape_near_every_waypoint(robot: str, shape: str) -> None:
    """Curves and reversing cusps both finish, passing each waypoint within the arrival radius."""
    finished, misses = _drive(robot, shape, RoverControlModel)
    assert finished
    assert misses[:-1].max() < CFG.arrival_radius_m


def test_finishes_after_losing_odometry() -> None:
    """One second without odometry mid-drive is bridged by the predicted state."""
    finished, _ = _drive("rover", "rectangle", RoverControlModel, lost=(2.0, 3.0))
    assert finished


def test_mirrored_steering_does_not_finish() -> None:
    """Negative control: a wrong steering sign fails the same drive."""
    finished, _ = _drive("rover", "rectangle", MirroredSteer)
    assert not finished


def test_replans_globally_when_far_from_the_plan() -> None:
    """A large jump replans from the new pose through the waypoints left, and only if allowed."""
    for allowed in (False, True):
        tracker = _tracker("rover", [(10.0, 0.0)])
        out = tracker.step(0.0, 4.0, 0.0, 0.0, 0.0, allow_replan=allowed)
        assert out is not None
        assert out.new_global is allowed
        assert tracker.plan.states[0, 1] == pytest.approx(4.0 if allowed else 0.0)
        assert tracker.plan.waypoints[-1][1:] == (10.0, 0.0)


def test_prediction_replays_the_sent_sticks() -> None:
    """A pose from before the last stick is moved ahead by it, and a fresh pose is not."""
    tracker = _tracker("rover", [(10.0, 0.0)])
    first = tracker.step(0.0, 0.0, 0.0, 1.0, 0.0)
    assert first is not None
    late = tracker.step(0.0, 0.0, 0.0, 1.0, 0.1, lead_s=0.1)
    assert late is not None
    assert late.x[0] == pytest.approx(0.1, abs=0.03)
    fresh = tracker.step(0.1, 0.0, 0.0, 1.0, 0.15)
    assert fresh is not None
    assert fresh.x[0] == pytest.approx(0.1)


def test_stalled_only_without_progress() -> None:
    """A parked rover stalls after the timeout. One that keeps nearing the waypoint does not."""
    for speed, expected in ((0.0, True), (0.2, False)):
        tracker = _tracker("rover", [(10.0, 0.0)])
        stalled = False
        for now in np.arange(0.0, CFG.progress_timeout_s + 2.0, 1.0):
            tracker.step(speed * now, 0.0, 0.0, speed, float(now), allow_replan=False)
            stalled = tracker.stalled(float(now))
        assert stalled is expected


def test_background_solve_does_not_block_and_survives_an_error(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Ticks return before a slow solve is done, and a failing solve leaves the global gains."""
    tracker = _tracker("rover", [(10.0, 0.0)], background=True)
    solve = tracker._solver.solve

    def slow(*args: np.ndarray) -> object:
        time.sleep(0.2)
        return solve(*args)

    def broken(*_: np.ndarray) -> object:
        raise np.linalg.LinAlgError("singular")

    try:
        monkeypatch.setattr(tracker._solver, "solve", broken)
        tracker.step(0.0, 0.0, 0.0, 0.0, 0.0)
        assert tracker._job is not None and tracker._job.exception() is not None
        monkeypatch.setattr(tracker._solver, "solve", slow)
        out = tracker.step(0.0, 0.0, 0.0, 0.0, 0.05)
        assert out is not None and not out.local
        assert tracker._job is not None and not tracker._job.done()
        tracker._job.result()
        out = tracker.step(0.0, 0.0, 0.0, 0.0, 0.3)
        assert out is not None and out.local and out.new_local
    finally:
        tracker.close()
