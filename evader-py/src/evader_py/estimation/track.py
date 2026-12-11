"""Rover track: the filter's lifecycle around ``evader_py.estimation.ekf``.

One state machine, used by the ROS node (``evader_estimation.ugv_estimator``) and by the
bag replay (``evader_py.host.analyze.bag_filter_replay``), so both run the same loop.

States, at time ``t``:

- ACQUIRING: no estimate, and none since this track was made.
- LOCKED: an estimate, and an associated frame (or the start) within ``locked_hold_s``.
- COASTING: an estimate, and no associated frame within ``locked_hold_s``.
- LOST: the estimate was dropped after ``lost_after_s`` without an associated frame.

From ACQUIRING or LOST, the next frame with a detector pose fix starts the filter; that
frame is not also pixel-updated (the same centroids made the fix). With an estimate, each
frame predicts on the held command up to its stamp, then a pixel update on its centroids.
A frame older than the filter is skipped.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass
from enum import Enum, auto

import numpy as np

from evader_py.estimation import ekf
from evader_py.estimation.beacon_detector import quat_to_matrix
from evader_py.estimation.car_dynamics import Model
from evader_py.estimation.ekf_measurement import NoMeasurement, PixelUpdate
from evader_py.geom.pinhole_frames import CameraGeometry

# The names the start covariance (``initial_std``) and the published pose cover, in order.
POSE_NAMES = ("X", "Y", "phi", "v")


class TrackState(Enum):
    """Where the track is; see the module docstring."""

    ACQUIRING = auto()
    LOCKED = auto()
    COASTING = auto()
    LOST = auto()


@dataclass(frozen=True)
class PoseFix:
    """Detector beacon pose in the map. ``yaw`` is ENU, from east toward north."""

    x: float
    y: float
    z: float
    yaw: float


def pose_fix(
    position_optical_m: Sequence[float],
    quat_xyzw: Sequence[float],
    rotation_map_from_optical: np.ndarray,
    camera_position_m: np.ndarray,
) -> PoseFix:
    """The detector's beacon pose (in the optical frame) placed in the map."""
    rotation = np.asarray(rotation_map_from_optical, dtype=float).reshape(3, 3)
    point = rotation @ np.asarray(position_optical_m, dtype=float).reshape(3)
    point = point + np.asarray(camera_position_m, dtype=float).reshape(3)
    axis = rotation @ quat_to_matrix(*quat_xyzw)[:, 0]
    return PoseFix(float(point[0]), float(point[1]), float(point[2]), math.atan2(axis[1], axis[0]))


@dataclass(frozen=True)
class TrackConfig:
    """Measurement and lifecycle settings of one track."""

    layout_body: np.ndarray
    beacon_height_m: float
    gate_px: float
    cam_sigma_px: float
    initial_std: tuple[float, ...]  # X, Y, phi, v; the other states start exact
    lost_after_s: float
    locked_hold_s: float
    camera_pose_sigma_px: tuple[float, float] = (0.0, 0.0)
    camera_pose_sigma_per_rad_px: tuple[float, float] = (0.0, 0.0)
    process_noise_std: dict | None = None  # None: ekf.PROCESS_NOISE_STD


@dataclass(frozen=True)
class FrameResult:
    """What one frame did. ``innovation`` is None on a start frame and when nothing associated."""

    started: bool
    lost: bool
    draft: PixelUpdate | NoMeasurement | None = None
    innovation: ekf.Innovation | None = None


class RoverTrack:
    """The track state machine. ``estimate`` is None in ACQUIRING and LOST."""

    def __init__(self, process: Model, config: TrackConfig) -> None:
        """Hold the process model and the settings; no estimate until a pose fix."""
        if len(config.initial_std) != len(POSE_NAMES):
            raise ValueError(f"initial_std needs one std per name in {POSE_NAMES}")
        if not math.isfinite(config.cam_sigma_px) or config.cam_sigma_px <= 0.0:
            raise ValueError("cam_sigma_px must be a positive finite centroid std, in pixels")
        self.process = process
        self.config = config
        self.dt_ns = round(process.dt * 1e9)
        self.lost_after_ns = round(config.lost_after_s * 1e9)
        self.locked_hold_ns = round(config.locked_hold_s * 1e9)
        self.estimate: ekf.Estimate | None = None
        self.t_ns = 0  # filter time
        self.last_fix_ns: int | None = None  # start or last associated frame
        self.losses = 0

    def state(self, t_ns: int) -> TrackState:
        """The state at ``t_ns``. Does not drop a stale estimate; ``check_lost`` does."""
        if self.estimate is None:
            return TrackState.ACQUIRING if self.last_fix_ns is None else TrackState.LOST
        if t_ns - self.last_fix_ns <= self.locked_hold_ns:
            return TrackState.LOCKED
        return TrackState.COASTING

    def check_lost(self, t_ns: int) -> bool:
        """Drop the estimate after ``lost_after_s`` without an association. True when dropped."""
        if self.estimate is None or self.last_fix_ns is None:
            return False
        if t_ns - self.last_fix_ns <= self.lost_after_ns:
            return False
        self.estimate = None
        self.losses += 1
        return True

    def predicted(self, t_ns: int, command: Sequence[float]) -> ekf.Estimate | None:
        """The estimate predicted to ``t_ns`` on ``command``, without changing the track.

        None with no estimate, or when ``t_ns`` is older than the filter.
        """
        if self.estimate is None:
            return None
        steps = round((t_ns - self.t_ns) / self.dt_ns)
        if steps < 0:
            return None
        estimate = self.estimate
        for _ in range(steps):
            estimate = ekf.predict(
                estimate, command, self.process, process_noise_std=self.config.process_noise_std
            )
        return estimate

    def frame(
        self,
        t_ns: int,
        command: Sequence[float],
        fix: PoseFix | None,
        centroids_px: np.ndarray,
        led_ids: Sequence[int] | None,
        camera_position_m: np.ndarray,
        rotation_map_from_optical: np.ndarray,
        geometry: CameraGeometry,
    ) -> FrameResult | None:
        """Run one beacon frame. None when the frame is older than the filter (skipped)."""
        lost = self.check_lost(t_ns)
        if self.estimate is None:
            if fix is None:
                return FrameResult(started=False, lost=lost)
            self._start(fix, t_ns, command)
            draft = self._draft(camera_position_m, rotation_map_from_optical, geometry)
            return FrameResult(started=True, lost=lost, draft=draft)
        advanced = self.predicted(t_ns, command)
        if advanced is None:
            return None
        self.estimate, self.t_ns = advanced, t_ns
        draft = self._draft(camera_position_m, rotation_map_from_optical, geometry)
        centroids = np.asarray(centroids_px, dtype=float).reshape(-1, 2)
        innovation = None
        if len(centroids):
            ids = [int(i) for i in led_ids] if led_ids is not None and len(led_ids) else None
            innovation = ekf.pixel_innovation(
                self.estimate, centroids, draft, self.config.gate_px, led_ids=ids
            )
            if innovation is not None:
                self.estimate = ekf.apply(self.estimate, innovation)
                self.last_fix_ns = t_ns
        return FrameResult(started=False, lost=lost, draft=draft, innovation=innovation)

    def _draft(
        self,
        camera_position_m: np.ndarray,
        rotation_map_from_optical: np.ndarray,
        geometry: CameraGeometry,
    ) -> PixelUpdate | NoMeasurement:
        config = self.config
        return ekf.pixel_draft(
            self.estimate,
            config.layout_body,
            camera_position_m,
            rotation_map_from_optical,
            geometry,
            config.beacon_height_m,
            config.camera_pose_sigma_px,
            config.camera_pose_sigma_per_rad_px,
        )

    def _start(self, fix: PoseFix, t_ns: int, command: Sequence[float]) -> None:
        state = self.process.initial(preload=command, X=fix.x, Y=fix.y, phi=fix.yaw)
        std = np.zeros(self.process.n)
        for name, s in zip(POSE_NAMES, self.config.initial_std, strict=True):
            std[self.process.names.index(name)] = s
        estimate = ekf.with_calibration(ekf.Estimate(state.names, state.values, np.diag(std**2)))
        mean = estimate.mean.copy()
        mean[estimate.index("cam_sigma_px")] = self.config.cam_sigma_px
        self.estimate = ekf.Estimate(estimate.names, mean, estimate.covariance)
        self.t_ns = t_ns
        self.last_fix_ns = t_ns
