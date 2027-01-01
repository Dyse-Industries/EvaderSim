"""Tests for UGV MAVROS and joint-state signal extraction."""

from __future__ import annotations

import math
from types import SimpleNamespace

from evadersim_py.extract import signal_row


def _header(sec: int, nanosec: int = 0) -> SimpleNamespace:
    return SimpleNamespace(stamp=SimpleNamespace(sec=sec, nanosec=nanosec))


def test_ugv_cmd_vel_row() -> None:
    """Extract timestamp, velocity, and yaw rate from UGV local setpoints."""
    msg = SimpleNamespace(
        header=_header(10, 500_000_000),
        velocity=SimpleNamespace(x=1.25, y=0.0, z=0.0),
        yaw_rate=-0.4,
    )
    parsed = signal_row("/ugv/mavros/setpoint_raw/local", msg, 0)
    assert parsed == ("ugv_cmd_vel", [10.5, 1.25, 0.0, 0.0, -0.4])


def test_ugv_rc_in_and_out_rows() -> None:
    """Extract padded RC input and output channel rows."""
    msg_in = SimpleNamespace(header=_header(2), channels=[1600, 1500, 1750])
    assert signal_row("/ugv/mavros/rc/in", msg_in, 0) == (
        "ugv_rc_in",
        [2.0, 1600.0, 1500.0, 1750.0, 0.0],
    )
    msg_out = SimpleNamespace(header=_header(3), channels=[1400, 1500, 1650, 1500, 1500])
    assert signal_row("/ugv/mavros/rc/out", msg_out, 0) == (
        "ugv_rc_out",
        [3.0, 1400.0, 1500.0, 1650.0, 1500.0],
    )


def test_ugv_drive_row() -> None:
    """Extract timestamp and normalized sticks from the rover relay's drive topic."""
    msg = SimpleNamespace(header=_header(4), steer=-0.25, throttle=0.5)
    assert signal_row("/ugv/drive", msg, 0) == ("ugv_drive", [4.0, -0.25, 0.5])


def test_ugv_joint_states_row() -> None:
    """Extract steering angles and wheel speeds with NaN for missing joints."""
    msg = SimpleNamespace(
        header=_header(5),
        name=[
            "rear_right_wheel_joint",
            "front_left_steering_joint",
            "front_left_wheel_joint",
            "front_right_steering_joint",
            "rear_left_wheel_joint",
        ],
        position=[0.0, 0.12, 0.0, 0.11, 0.0],
        velocity=[8.0, 0.0, 7.5, 0.0, 8.1],
    )
    parsed = signal_row("/ugv/joint_states", msg, 0)
    assert parsed is not None
    name, vals = parsed
    assert name == "ugv_joint_states"
    assert vals[:4] == [5.0, 0.12, 0.11, 7.5]
    assert math.isnan(vals[4])  # front_right_wheel_joint omitted
    assert vals[5:] == [8.1, 8.0]
