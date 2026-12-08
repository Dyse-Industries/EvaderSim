#!/usr/bin/env python
"""Within-run estimand accumulator for the companion ``run_stats`` node.

Companion-importable (ROS-free). Lives under ``estimation``, not ``host``, so
flight code never imports verification or analysis modules.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from evader_py.geom.pinhole_frames import body_rotation

# Legacy A*/C* IDs recorded in older bags mapped to descriptive stat names.
LEGACY_ID_MAP: dict[str, str] = {
    "A2": "centroid_jump_p95_px",
    "A3": "fraction_over_gate",
    "A8": "pose_valid_fraction",
    "A10": "lock_loss_count",
    "C1": "tilt_p95_deg",
    "C2": "pitch_p95_deg",
    "C5": "tilt_max_deg",
    "C8": "height_mean_m",
}

ENABLED_IDS: tuple[str, ...] = (
    "centroid_jump_p95_px",
    "fraction_over_gate",
    "pose_valid_fraction",
    "lock_loss_count",
    "tilt_p95_deg",
    "pitch_p95_deg",
    "tilt_max_deg",
    "height_mean_m",
)

_NAN = float("nan")
_DEFAULT_GATE_PX = 5.0
TRACK_LOST = 3


@dataclass
class RunStatsAccumulator:
    """Cumulative within-run scalars published on ``/companion/run_stats``."""

    gate_px: float = _DEFAULT_GATE_PX
    gate_source: str = f"tree default {_DEFAULT_GATE_PX:g}"
    _prev_mean: tuple[float, float] | None = None
    _jumps: list[float] = field(default_factory=list)
    _pose_valid: list[bool] = field(default_factory=list)
    _blob_counts: list[int] = field(default_factory=list)
    _obs_t_s: list[float] = field(default_factory=list)
    _track_states: list[int] = field(default_factory=list)
    _tilts_deg: list[float] = field(default_factory=list)
    _abs_roll_deg: list[float] = field(default_factory=list)
    _abs_pitch_deg: list[float] = field(default_factory=list)
    _heights_m: list[float] = field(default_factory=list)

    def set_gate_px(self, gate_px: float, *, source: str) -> None:
        """Record the association gate and where it came from."""
        self.gate_px = float(gate_px)
        self.gate_source = source

    def on_observation(
        self,
        t_s: float,
        centroids: list[list[float]] | list[tuple[float, float]],
        pose_valid: bool,
    ) -> None:
        """Accumulate one beacon observation and its centroid jump."""
        self._obs_t_s.append(float(t_s))
        self._pose_valid.append(bool(pose_valid))
        self._blob_counts.append(len(centroids))
        if not centroids:
            return
        xs = [float(c[0]) for c in centroids]
        ys = [float(c[1]) for c in centroids]
        mean = (sum(xs) / len(xs), sum(ys) / len(ys))
        if self._prev_mean is not None:
            self._jumps.append(
                math.hypot(mean[0] - self._prev_mean[0], mean[1] - self._prev_mean[1])
            )
        self._prev_mean = mean

    def on_track_status(self, state: int) -> None:
        """Record one track-status sample."""
        self._track_states.append(int(state))

    def on_attitude(self, roll_rad: float, pitch_rad: float, yaw_rad: float = 0.0) -> None:
        """Record body attitude as tilt and absolute roll/pitch degrees."""
        rotation = body_rotation(float(roll_rad), float(pitch_rad), float(yaw_rad))
        tilt = math.acos(max(-1.0, min(1.0, float(rotation[2, 2]))))
        self._tilts_deg.append(math.degrees(tilt))
        self._abs_roll_deg.append(abs(math.degrees(roll_rad)))
        self._abs_pitch_deg.append(abs(math.degrees(pitch_rad)))

    def on_height_m(self, height_m: float) -> None:
        """Record one finite height sample in metres."""
        if math.isfinite(height_m):
            self._heights_m.append(float(height_m))

    def snapshot(self) -> tuple[dict[str, float], dict[str, str]]:
        """Return enabled estimands and per-id notes from the accumulated samples."""
        estimands = dict.fromkeys(ENABLED_IDS, _NAN)
        notes: dict[str, str] = {}

        if self._jumps:
            arr = np.asarray(self._jumps, float)
            estimands["centroid_jump_p95_px"] = float(np.percentile(arr, 95))
            frac = float(np.mean(arr > self.gate_px))
            estimands["fraction_over_gate"] = frac
            notes["centroid_jump_p95_px"] = (
                f"n={len(arr)}; p50={float(np.percentile(arr, 50)):.3f} px; "
                f"p95={estimands['centroid_jump_p95_px']:.3f} px; max={float(np.max(arr)):.3f} px"
            )
            notes["fraction_over_gate"] = (
                f"gate_px={self.gate_px:g} ({self.gate_source}); fraction jumps > gate = {frac:.4f}"
            )
        else:
            notes["centroid_jump_p95_px"] = "unavailable: need ≥2 observations with centroids"
            notes["fraction_over_gate"] = "unavailable: no centroid jumps"

        if self._pose_valid:
            valid = np.asarray(self._pose_valid, bool)
            blobs = np.asarray(self._blob_counts, float)
            estimands["pose_valid_fraction"] = float(valid.mean())
            notes["pose_valid_fraction"] = (
                f"pose_valid={estimands['pose_valid_fraction']:.4f}; "
                f"blob mean={float(blobs.mean()):.2f}"
            )
        else:
            notes["pose_valid_fraction"] = "unavailable: no observations"

        rate = _NAN
        if len(self._obs_t_s) >= 2:
            span = max(self._obs_t_s) - min(self._obs_t_s)
            if span > 0.0:
                rate = len(self._obs_t_s) / span
        if self._track_states:
            losses = sum(
                1
                for prev, cur in zip(self._track_states, self._track_states[1:], strict=False)
                if prev != TRACK_LOST and cur == TRACK_LOST
            )
            lost_n = sum(1 for s in self._track_states if s == TRACK_LOST)
            estimands["lock_loss_count"] = float(losses)
            rate_txt = f"{rate:.3f} Hz" if math.isfinite(rate) else "n/a"
            notes["lock_loss_count"] = (
                f"lock_losses={losses}; lost_frac={lost_n / len(self._track_states):.4f}; "
                f"obs_rate={rate_txt}"
            )
        else:
            notes["lock_loss_count"] = "unavailable: no /ugv/track_status"

        if self._tilts_deg:
            t = np.asarray(self._tilts_deg, float)
            estimands["tilt_p95_deg"] = float(np.percentile(t, 95))
            estimands["tilt_max_deg"] = float(np.max(t))
            notes["tilt_p95_deg"] = (
                f"n={len(t)}; p50={float(np.percentile(t, 50)):.3f}°; "
                f"p95={estimands['tilt_p95_deg']:.3f}°; max={estimands['tilt_max_deg']:.3f}°"
            )
            notes["tilt_max_deg"] = f"max θ = {estimands['tilt_max_deg']:.3f}°"
            pitch = np.asarray(self._abs_pitch_deg, float)
            roll = np.asarray(self._abs_roll_deg, float)
            estimands["pitch_p95_deg"] = float(np.percentile(pitch, 95))
            notes["pitch_p95_deg"] = (
                f"|roll| p95={float(np.percentile(roll, 95)):.3f}°; "
                f"|pitch| p95={estimands['pitch_p95_deg']:.3f}°"
            )
        else:
            for eid in ("tilt_p95_deg", "pitch_p95_deg", "tilt_max_deg"):
                notes[eid] = "unavailable: no UAV attitude samples"

        if self._heights_m:
            h = np.asarray(self._heights_m, float)
            estimands["height_mean_m"] = float(np.mean(h))
            notes["height_mean_m"] = f"height mean={estimands['height_mean_m']:.3f} m"
        else:
            notes["height_mean_m"] = "unavailable: no height samples"

        return estimands, notes


def quat_to_rpy(x: float, y: float, z: float, w: float) -> tuple[float, float, float]:
    """ENU roll, pitch, yaw from map-from-body quaternion (x, y, z, w)."""
    sinr = 2.0 * (w * x + y * z)
    cosr = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr, cosr)
    sinp = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
    pitch = math.asin(sinp)
    siny = 2.0 * (w * z + x * y)
    cosy = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny, cosy)
    return roll, pitch, yaw
