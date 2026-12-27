"""Pure unit tests for UGV downstream odometry fusion policy (no ROS imports)."""

from __future__ import annotations

import math

from evader_estimation.ugv_odom_fusion import (
    SOURCE_COMPANION,
    SOURCE_ROVER_EKF3,
    OdomFusionCore,
    PoseSample,
)


def test_defaults_to_companion_before_rover_arrives() -> None:
    """Without ArduRover EKF3 odom, the fusion node selects the companion EKF."""
    core = OdomFusionCore(rover_stale_s=0.5, max_pos_diff_m=2.0, max_yaw_diff_rad=0.5)
    core.update_companion(PoseSample(stamp_s=10.0, x=1.0, y=2.0, yaw_rad=0.1))
    assert core.select_source(10.0) == SOURCE_COMPANION


def test_selects_rover_ekf3_when_fresh_and_in_agreement() -> None:
    """Fresh ArduRover EKF3 within position and yaw gates wins over companion EKF."""
    core = OdomFusionCore(rover_stale_s=0.5, max_pos_diff_m=2.0, max_yaw_diff_rad=0.5)
    core.update_companion(PoseSample(stamp_s=10.0, x=5.0, y=-3.0, yaw_rad=math.pi - 0.1))
    core.update_rover(PoseSample(stamp_s=10.1, x=5.2, y=-2.9, yaw_rad=-math.pi + 0.05))
    assert core.select_source(10.2) == SOURCE_ROVER_EKF3


def test_falls_back_when_rover_is_stale() -> None:
    """Stale ArduRover EKF3 falls back to the companion EKF."""
    core = OdomFusionCore(rover_stale_s=0.5, max_pos_diff_m=2.0, max_yaw_diff_rad=0.5)
    core.update_companion(PoseSample(stamp_s=10.0, x=1.0, y=2.0, yaw_rad=0.0))
    core.update_rover(PoseSample(stamp_s=10.0, x=1.0, y=2.0, yaw_rad=0.0))
    assert core.select_source(10.6) == SOURCE_COMPANION


def test_falls_back_when_rover_diverges_in_position_or_yaw() -> None:
    """A locked companion vetoes an uninitialized or diverged Rover EKF3."""
    core = OdomFusionCore(rover_stale_s=0.5, max_pos_diff_m=2.0, max_yaw_diff_rad=0.5)
    core.update_companion_locked(True)
    core.update_companion(PoseSample(stamp_s=10.0, x=10.0, y=0.0, yaw_rad=0.0))
    core.update_rover(PoseSample(stamp_s=10.0, x=0.0, y=0.0, yaw_rad=0.0))
    assert core.select_source(10.0) == SOURCE_COMPANION

    core.update_rover(PoseSample(stamp_s=10.1, x=10.1, y=0.0, yaw_rad=1.0))
    assert core.select_source(10.1) == SOURCE_COMPANION


def test_coasting_companion_cannot_veto_fresh_rover_ekf3() -> None:
    """An unlocked (coasting/lost/acquiring) companion never overrides a fresh Rover EKF3."""
    core = OdomFusionCore(rover_stale_s=0.5, max_pos_diff_m=2.0, max_yaw_diff_rad=0.5)
    core.update_companion(PoseSample(stamp_s=10.0, x=10.0, y=0.0, yaw_rad=0.0))
    core.update_rover(PoseSample(stamp_s=10.0, x=0.0, y=0.0, yaw_rad=1.5))
    assert core.select_source(10.0) == SOURCE_ROVER_EKF3

    # If companion was locked while diverged and then drops to COASTING, recover to Rover EKF3.
    core.update_companion_locked(True)
    assert core.select_source(10.1) == SOURCE_COMPANION
    core.update_companion_locked(False)
    assert core.select_source(10.2) == SOURCE_ROVER_EKF3


def test_ignores_non_finite_samples() -> None:
    """NaN rover samples do not overwrite a valid state or force an invalid selection."""
    core = OdomFusionCore(rover_stale_s=0.5, max_pos_diff_m=2.0, max_yaw_diff_rad=0.5)
    core.update_companion(PoseSample(stamp_s=10.0, x=1.0, y=2.0, yaw_rad=0.0))
    core.update_rover(PoseSample(stamp_s=10.0, x=math.nan, y=2.0, yaw_rad=0.0))
    assert core.select_source(10.0) == SOURCE_COMPANION
