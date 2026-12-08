"""IR replay helpers: the comparison summary and the estimate carried to a camera stamp."""

from __future__ import annotations

import math

import pytest

from evader_py.host.analyze.ir_replay import _odom_pose_at, summarize


def _row(t_ns: int, depth_m: float, area_px: float, offset: float) -> dict:
    return {
        "t_ns": t_ns,
        "led_id": 0,
        "depth_m": depth_m,
        "predicted_area_px": area_px,
        "measured_area_px": area_px,
        "area_ratio": 1.0,
        "offset_px": [offset, 0.0],
    }


def test_summary_reports_the_model_slope_for_inverse_square_areas() -> None:
    """Areas that fall as 1/depth^2 give a slope of -2; offsets and ratios are summarized."""
    rows = [_row(i, d, 5000.0 / d**2, 0.5) for i, d in enumerate((10.0, 14.0, 20.0, 30.0))]
    summary = summarize(rows)
    assert summary["leds_seen"] == 4
    assert summary["area_depth_slope"]["measured"] == pytest.approx(-2.0, abs=1e-9)
    assert summary["offset_px"]["median"] == pytest.approx(0.5)
    assert summary["area_ratio"]["median"] == pytest.approx(1.0)


def test_unseen_leds_count_as_predicted_but_not_seen() -> None:
    """An LED with no light in its window has no offset and is left out of the statistics."""
    unseen = _row(0, 10.0, 50.0, 0.0) | {"measured_area_px": 0.0, "offset_px": [None, None]}
    summary = summarize([unseen])
    assert summary == {"frames": 1, "leds_predicted": 1, "leds_seen": 0}


def test_estimate_is_carried_to_the_camera_stamp_at_its_speed() -> None:
    """0.1 s after a 5 m/s estimate heading north, the pose is 0.5 m further north."""
    odom = [{"t_ns": 1_000_000_000, "xyz": [1.0, 2.0, 0.0], "yaw": math.pi / 2, "speed": 5.0}]
    x, y, yaw = _odom_pose_at(odom, [r["t_ns"] for r in odom], 1_100_000_000)
    assert (x, y, yaw) == pytest.approx((1.0, 2.5, math.pi / 2))
    assert _odom_pose_at(odom, [1_000_000_000], 900_000_000) is None  # before the first estimate
    assert _odom_pose_at(odom, [1_000_000_000], 1_300_000_000) is None  # estimator not publishing
