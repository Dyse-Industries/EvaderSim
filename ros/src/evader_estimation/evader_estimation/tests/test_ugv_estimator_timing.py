"""Timing and coast-vs-frame tests for UgvEstimator."""

from __future__ import annotations

import sys
from dataclasses import dataclass
from types import ModuleType, SimpleNamespace
from unittest.mock import MagicMock, patch

import numpy as np
from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import Point, TransformStamped
from rclpy.time import Time

try:
    from evader_interfaces.msg import RoverReprojection as _RR  # noqa: F401
except ImportError:
    _msg_mod = ModuleType("evader_interfaces.msg")
    _msg_mod.BeaconObservation = MagicMock()  # type: ignore[attr-defined]
    _msg_mod.RoverReprojection = MagicMock()  # type: ignore[attr-defined]
    _msg_mod.TrackStatus = MagicMock()  # type: ignore[attr-defined]
    sys.modules.setdefault("evader_interfaces", ModuleType("evader_interfaces"))
    sys.modules["evader_interfaces.msg"] = _msg_mod

if "evader_msg_io" not in sys.modules:
    _io_mod = ModuleType("evader_msg_io")
    _io_mod.Ros2OdomPub = MagicMock()  # type: ignore[attr-defined]
    _io_mod.Ros2TrackStatusPub = MagicMock()  # type: ignore[attr-defined]
    _io_mod.YawOdom = MagicMock()  # type: ignore[attr-defined]
    sys.modules["evader_msg_io"] = _io_mod

from evader_estimation.ugv_estimator import UgvEstimator


@dataclass
class _FakeEstimate:
    mean: np.ndarray
    covariance: np.ndarray
    names: tuple[str, ...] = ("X", "Y", "phi", "v", "cam_sigma_px")

    def index(self, name: str) -> int:
        return self.names.index(name)


class _FakeClock:
    def __init__(self, now_ns: int) -> None:
        self.now_ns = now_ns

    def now(self) -> Time:
        return Time(nanoseconds=self.now_ns)


def _make_estimator(start_ns: int = 1_000_000_000) -> tuple[UgvEstimator, _FakeClock]:
    node = UgvEstimator.__new__(UgvEstimator)
    clock = _FakeClock(start_ns)
    node.get_clock = lambda: clock  # type: ignore[method-assign]
    node.get_logger = lambda: MagicMock()  # type: ignore[method-assign]
    node.dt_ns = 33_333_333  # ~30 Hz
    node.lost_after_ns = 5_000_000_000
    node.locked_hold_ns = 1_500_000_000
    node.t_ns = start_ns
    node.last_fix = Time(nanoseconds=start_ns)
    node.command = np.zeros(2)
    node.process = SimpleNamespace(n=5)
    node.geometry = object()
    node.layout = object()
    node.beacon_height = 0.2
    node.gate_px = 50.0
    node.cam_pose_sigma = ((0.0, 0.0), (0.0, 0.0))
    node.height = 3.0
    node.estimate = _FakeEstimate(
        mean=np.array([1.0, 2.0, 0.0, 0.5, 2.0]),
        covariance=np.eye(5) * 0.01,
    )
    node.published: list[tuple[int, float]] = []
    node.publish = lambda stamp, est=None: node.published.append(  # type: ignore[method-assign]
        (
            Time.from_msg(stamp).nanoseconds,
            float((node.estimate if est is None else est).mean[0]),
        )
    )
    node.publish_reprojection = MagicMock()  # type: ignore[method-assign]
    return node, clock


def _make_obs(stamp_ns: int) -> SimpleNamespace:
    sec, nsec = divmod(stamp_ns, 1_000_000_000)
    return SimpleNamespace(
        header=SimpleNamespace(stamp=TimeMsg(sec=sec, nanosec=nsec), frame_id="cam"),
        pose_valid=False,
        centroids_px=[Point(x=100.0, y=100.0, z=0.0)],
        led_ids=[0],
    )


def _identity_tf() -> TransformStamped:
    tf = TransformStamped()
    tf.transform.rotation.w = 1.0
    return tf


def test_coast_timer_does_not_advance_filter_time_past_delayed_frames() -> None:
    """Delayed camera frames (1 period behind clock) must still be applied."""
    node, clock = _make_estimator(start_ns=1_000_000_000)
    dt = node.dt_ns
    cam_tf = _identity_tf()
    uav_tf = _identity_tf()

    def fake_predict(est: _FakeEstimate, _cmd: np.ndarray, _proc: object) -> _FakeEstimate:
        mean = est.mean.copy()
        mean[0] += 0.01  # deterministic motion per step
        return _FakeEstimate(mean=mean, covariance=est.covariance.copy())

    def fake_apply(est: _FakeEstimate, _innov: object) -> _FakeEstimate:
        return _FakeEstimate(mean=est.mean.copy(), covariance=est.covariance.copy())

    applied_stamps: list[int] = []
    with (
        patch("evader_estimation.ugv_estimator.ekf.predict", side_effect=fake_predict),
        patch("evader_estimation.ugv_estimator.ekf.pixel_draft", return_value=object()),
        patch("evader_estimation.ugv_estimator.ekf.pixel_innovation", return_value=object()),
        patch("evader_estimation.ugv_estimator.ekf.apply", side_effect=fake_apply) as apply_mock,
        patch("evader_estimation.ugv_estimator.frame_reprojection", return_value=object()),
    ):
        for k in range(1, 6):
            # Coast timer ticks 1 period ahead of the upcoming frame
            clock.now_ns = 1_000_000_000 + (k + 1) * dt
            node.on_predict_timer()
            # Filter's committed t_ns must not have moved to wall clock
            assert node.t_ns == 1_000_000_000 + (k - 1) * dt

            # Camera frame arrives with capture stamp 1 period behind wall clock
            frame_stamp_ns = clock.now_ns - dt
            node.on_frame(
                _make_obs(frame_stamp_ns), Time(nanoseconds=frame_stamp_ns), cam_tf, uav_tf
            )
            assert node.t_ns == frame_stamp_ns
            applied_stamps.append(node.last_fix.nanoseconds)

    assert apply_mock.call_count == 5
    assert applied_stamps[-1] > 1_000_000_000
    assert len(node.published) >= 10
    # Coast poses must advance rather than staying frozen
    assert node.published[-1][1] > node.published[0][1]
