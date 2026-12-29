"""Timing tests for UgvEstimator: the timer steps the filter, late frames rewind to their stamp."""

from __future__ import annotations

import sys
from collections import deque
from types import ModuleType, SimpleNamespace
from unittest.mock import MagicMock

import numpy as np
import pytest

pytest.importorskip("rclpy")
pytest.importorskip("builtin_interfaces")
pytest.importorskip("geometry_msgs")

from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import TransformStamped
from rclpy.time import Time

try:
    from evader_interfaces.msg import EkfDebug as _ED  # noqa: F401
except ImportError:
    _msg_mod = ModuleType("evader_interfaces.msg")
    for _name in ("BeaconObservation", "EkfDebug", "RoverReprojection", "TrackStatus"):
        setattr(_msg_mod, _name, MagicMock())
    sys.modules.setdefault("evader_interfaces", ModuleType("evader_interfaces"))
    sys.modules["evader_interfaces.msg"] = _msg_mod

from scipy.spatial.transform import Rotation

from evader_estimation.ugv_estimator import TrackStatus, UgvEstimator
from evader_py.estimation.rover_ekf import CorrectionFade, EkfNoiseParams, RoverEkf
from evader_py.vehicles.rover import IROLL, IV, IX, IYAW, IZ, NX, Rover, RoverParams

START_NS = 1_000_000_000
DT_NS = 33_333_333  # bore IR frame period (~30 Hz)
# Unit steer gains keep full stick inside the filter's 1.5 * max_steer_rad limit.
ROVER = Rover(
    RoverParams(
        steer_gain_fwd_left=1.0,
        steer_gain_fwd_right=1.0,
        steer_gain_rev_left=1.0,
        steer_gain_rev_right=1.0,
    )
)


class _FakeClock:
    def __init__(self, now_ns: int) -> None:
        self.now_ns = now_ns

    def now(self) -> Time:
        return Time(nanoseconds=self.now_ns)


def _make_estimator() -> tuple[UgvEstimator, _FakeClock, list[float], list[tuple[int, float]]]:
    node = UgvEstimator.__new__(UgvEstimator)
    clock = _FakeClock(START_NS)
    node.get_clock = lambda: clock  # type: ignore[method-assign]
    node.get_logger = lambda: MagicMock()  # type: ignore[method-assign]
    node.rover_command = np.zeros(2)
    node.cam_model = object()
    node.height = 0.0
    node.lost_after_ns = int(30e9)
    node.locked_hold_ns = int(1.5e9)
    node.rejects = 0
    node.fade = CorrectionFade(0.0)
    node.nis_count = 0
    node.nis_accepted_count = 0
    node.last_nis = float("nan")
    node.ekf = RoverEkf(ROVER, EkfNoiseParams(nis_gate=None), use_rk4=True)
    x0 = np.zeros(NX)
    x0[IV] = 1.0
    node.ekf.reset(x0)
    node.history_ns = int(1e9)
    node.history = deque([(START_NS, node.ekf.x, node.ekf.P, np.zeros(2))])
    node.last_fix_ns = START_NS

    predict_dts: list[float] = []
    inner = node.ekf.predict

    def spy(u: np.ndarray, dt: float, max_substep_s: float = 0.05) -> None:
        predict_dts.append(dt)
        inner(u, dt, max_substep_s)

    node.ekf.predict = spy  # type: ignore[method-assign]
    published: list[tuple[int, float]] = []

    def publish_odom(stamp: TimeMsg, x: np.ndarray, P: np.ndarray) -> None:
        published.append((Time.from_msg(stamp).nanoseconds, float(x[IX])))

    node.publish_odom = publish_odom  # type: ignore[method-assign]
    node.publish_ekf_debug = MagicMock()  # type: ignore[method-assign]
    node.publish_reprojection = MagicMock()  # type: ignore[method-assign]
    return node, clock, predict_dts, published


def _make_obs(stamp_ns: int, x_m: float, state: np.ndarray | None = None) -> SimpleNamespace:
    """A beacon frame at ``x_m`` on the x axis, or at the pose of ``state`` when given."""
    sec, nsec = divmod(stamp_ns, 1_000_000_000)
    pos, quat = (x_m, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0)
    if state is not None:
        pos = tuple(float(v) for v in state[IX : IZ + 1])
        quat = tuple(Rotation.from_euler("xyz", state[IROLL : IYAW + 1]).as_quat())
    pose = SimpleNamespace(
        position=SimpleNamespace(x=pos[0], y=pos[1], z=pos[2]),
        orientation=SimpleNamespace(x=quat[0], y=quat[1], z=quat[2], w=quat[3]),
    )
    return SimpleNamespace(
        header=SimpleNamespace(stamp=TimeMsg(sec=sec, nanosec=nsec), frame_id="cam"),
        pose_valid=True,
        pose=SimpleNamespace(pose=pose),
    )


def _identity_tf() -> TransformStamped:
    tf = TransformStamped()
    tf.transform.rotation.w = 1.0
    return tf


def test_timer_steps_filter_and_late_frame_rewinds() -> None:
    """The timer moves the filter; a frame one period late is updated at its own stamp."""
    node, clock, predict_dts, published = _make_estimator()
    cam_tf = _identity_tf()

    for k in range(1, 6):
        clock.now_ns = START_NS + (k + 1) * DT_NS
        before = node.ekf.x.copy()
        node.on_predict_timer()
        assert node.history[-1][0] == clock.now_ns
        assert node.ekf.x[IX] > before[IX]
        stamp, x_pub = published[-1]
        assert stamp == clock.now_ns
        assert x_pub == node.ekf.x[IX]

        frame_ns = clock.now_ns - DT_NS
        node.on_frame(_make_obs(frame_ns, x_pub), Time(nanoseconds=frame_ns), cam_tf)
        assert node.last_fix_ns == frame_ns
        assert node.history[-1][0] == clock.now_ns
        assert [t for t, *_ in node.history] == sorted(t for t, *_ in node.history)

    assert node.nis_accepted_count == 5
    assert all(dt > 0.0 for dt in predict_dts)


def test_rewind_replays_recorded_commands() -> None:
    """A zero-innovation late frame leaves the head where the commands alone put it."""
    node, clock, _, _ = _make_estimator()
    commands = [(0.0, 1.0), (1.0, 1.0), (1.0, -1.0), (-1.0, 0.5), (0.0, 1.0)]
    ref = RoverEkf(ROVER, EkfNoiseParams(nis_gate=None), use_rk4=True)
    ref.reset(node.ekf.x)
    states = {START_NS: ref.x.copy()}
    for k, u in enumerate(commands, start=1):
        node.rover_command = np.array(u)
        clock.now_ns = START_NS + k * DT_NS
        node.on_predict_timer()
        ref.predict(np.array(u), DT_NS * 1e-9)
        states[clock.now_ns] = ref.x.copy()
    np.testing.assert_allclose(node.ekf.x, ref.x, atol=1e-12)

    # Halfway into the third step, on that step's command; the reference splits the step there.
    frame_ns = START_NS + 2 * DT_NS + DT_NS // 2
    mid = RoverEkf(ROVER, EkfNoiseParams(nis_gate=None), use_rk4=True)
    mid.reset(states[START_NS + 2 * DT_NS])
    mid.predict(np.array(commands[2]), (DT_NS // 2) * 1e-9)
    ref.reset(mid.x)
    ref.predict(np.array(commands[2]), (DT_NS - DT_NS // 2) * 1e-9)
    for u in commands[3:]:
        ref.predict(np.array(u), DT_NS * 1e-9)
    head = ref.x.copy()
    node.rover_command = np.zeros(2)
    node.on_frame(_make_obs(frame_ns, 0.0, mid.x), Time(nanoseconds=frame_ns), _identity_tf())
    assert node.last_fix_ns == frame_ns
    assert node.history[-1][0] == clock.now_ns
    np.testing.assert_allclose(node.ekf.x, head, atol=1e-9)


def test_frame_older_than_history_is_dropped() -> None:
    """A frame before the oldest kept step leaves the filter and the history unchanged."""
    node, clock, _, _ = _make_estimator()
    for k in range(1, 40):
        clock.now_ns = START_NS + k * DT_NS
        node.on_predict_timer()
    oldest = node.history[0][0]
    assert oldest > START_NS
    x, n = node.ekf.x.copy(), len(node.history)
    frame_ns = oldest - DT_NS
    node.on_frame(_make_obs(frame_ns, 0.0), Time(nanoseconds=frame_ns), _identity_tf())
    np.testing.assert_array_equal(node.ekf.x, x)
    assert len(node.history) == n
    assert node.nis_count == 0


def test_second_rejected_fix_resets_and_keeps_speed() -> None:
    """One rejected fix ends LOCKED and leaves the estimate; the second resets to the fix."""
    node, clock, _, _ = _make_estimator()
    node.ekf.noise = EkfNoiseParams()  # default chi2 gate
    far_m = 20.0
    assert node._track_state(START_NS) == TrackStatus.LOCKED
    for k in (1, 2):
        clock.now_ns = START_NS + (k + 1) * DT_NS
        node.on_predict_timer()
        speed = node.ekf.x[IV]
        frame_ns = clock.now_ns - DT_NS
        node.on_frame(_make_obs(frame_ns, far_m), Time(nanoseconds=frame_ns), _identity_tf())
        if k == 1:
            assert node.ekf.x[IX] < 1.0
            assert node.last_fix_ns == START_NS
            assert node._track_state(clock.now_ns) == TrackStatus.COASTING
    assert node.ekf.x[IX] == pytest.approx(far_m, abs=0.2)
    assert node.ekf.x[IV] == pytest.approx(speed)
    assert node.history[-1][0] == clock.now_ns
    assert node.last_fix_ns == frame_ns
    assert node.rejects == 0
    assert node.nis_accepted_count == 0
    assert node._track_state(clock.now_ns) == TrackStatus.LOCKED


def test_correction_fades_into_odometry() -> None:
    """With a fade time, a reset moves the filter at once and the odometry gradually."""
    node, clock, _, published = _make_estimator()
    node.ekf.noise = EkfNoiseParams()
    node.fade = CorrectionFade(1.0)
    for k in range(1, 4):
        clock.now_ns = START_NS + (k + 1) * DT_NS
        node.on_predict_timer()
        if k < 3:
            frame_ns = clock.now_ns - DT_NS
            node.on_frame(_make_obs(frame_ns, 20.0), Time(nanoseconds=frame_ns), _identity_tf())
    assert node.ekf.x[IX] == pytest.approx(20.0, abs=0.2)
    assert published[-1][1] < 2.0


def test_accepted_fix_clears_rejection_streak() -> None:
    """An accepted fix inside the streak clears the count of rejected fixes."""
    node, clock, _, _ = _make_estimator()
    node.ekf.noise = EkfNoiseParams()
    clock.now_ns = START_NS + 2 * DT_NS
    node.on_predict_timer()
    node.on_frame(
        _make_obs(START_NS + DT_NS, 20.0),
        Time(nanoseconds=START_NS + DT_NS),
        _identity_tf(),
    )
    assert node.rejects == 1
    good_ns = START_NS + 2 * DT_NS
    node.on_frame(
        _make_obs(good_ns, node.ekf.x[IX]),
        Time(nanoseconds=good_ns),
        _identity_tf(),
    )
    assert node.last_fix_ns == good_ns
    assert node.rejects == 0
