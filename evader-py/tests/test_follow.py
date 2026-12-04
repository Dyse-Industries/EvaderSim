"""Quad follow law on round numbers (evader_py.follow). Not a flight trial and not a tuning."""

import math

import pytest

from evader_py.follow import (
    FOLLOW,
    HOLD,
    RELEASE,
    STOP,
    CarEstimate,
    FollowGains,
    QuadState,
    decide,
    follow_command,
    trail_distance,
    viewing_setpoint,
    yaw_rate,
)


@pytest.fixture
def gains() -> FollowGains:
    """Round-number follow gains and a two-point trail table."""
    return FollowGains(
        kp=0.5,
        kff=0.0,
        kz=0.5,
        height_m=20.0,
        v_max=5.0,
        vz_max=1.0,
        k_yaw=0.5,
        yaw_rate_max=1.0,
        trail=((0.0, 0.0), (10.0, 20.0)),
    )


def hover(z: float = 20.0, heading: float = 0.0, vx: float = 0.0, vy: float = 0.0) -> QuadState:
    """A quad state at the origin with the given height, heading, and velocity."""
    return QuadState(0.0, 0.0, z, heading, vx, vy)


def test_trail_table(gains: FollowGains) -> None:
    """Trail distance follows the table, including reverse and the endpoints."""
    assert trail_distance(5.0, gains.trail) == 10.0
    assert trail_distance(-5.0, gains.trail) == 10.0
    assert trail_distance(20.0, gains.trail) == 20.0
    assert trail_distance(0.0, gains.trail) == 0.0


def test_viewing_setpoint(gains: FollowGains) -> None:
    """The setpoint sits behind the car's motion, or on the car when speed is unknown."""
    assert viewing_setpoint(CarEstimate(10.0, 0.0, 0.0, 5.0), gains) == (0.0, 0.0), (
        "setpoint is not behind the car"
    )
    back = viewing_setpoint(CarEstimate(10.0, 0.0, 0.0, -5.0), gains)
    assert abs(back[0] - 20.0) <= 1e-12, "reversing car: setpoint should be behind its motion"
    assert viewing_setpoint(CarEstimate(1.0, 2.0, 0.3), gains) == (1.0, 2.0), (
        "unknown speed should put the setpoint over the car"
    )


def test_follow_command(gains: FollowGains) -> None:
    """The command is proportional, speed-capped, and climb-capped."""
    assert follow_command(CarEstimate(10.0, 0.0, 0.0, 5.0), hover(), gains) == STOP
    c = follow_command(CarEstimate(4.0, 0.0, 0.0), hover(), gains)
    assert abs(c.vx - 2.0) <= 1e-12 and c.vy == 0.0, "proportional term"
    c = follow_command(CarEstimate(100.0, 0.0, 0.0), hover(), gains)
    assert abs(math.hypot(c.vx, c.vy) - gains.v_max) <= 1e-12, "speed cap"
    c = follow_command(CarEstimate(0.0, 0.0, 0.0), hover(z=10.0), gains)
    assert c.vz == gains.vz_max, "climb is capped"


def test_feed_forward(gains: FollowGains) -> None:
    """Feed-forward follows the car's heading."""
    ff = FollowGains(**{**gains.__dict__, "kff": 1.0})
    c = follow_command(
        CarEstimate(10.0, 0.0, math.pi / 2, 5.0), QuadState(10.0, -10.0, 20.0, 0.0, 0.0, 0.0), ff
    )
    assert abs(c.vx) <= 1e-12 and abs(c.vy - 5.0) <= 1e-12, "feed-forward along the car's heading"


def test_yaw_rate(gains: FollowGains) -> None:
    """Yaw rate tracks the ground course, hits the cap, and takes the short way past 180 degrees."""
    assert yaw_rate(hover(), gains) == 0.0, "no yaw at hover"
    assert abs(yaw_rate(hover(vy=0.2), gains) - 0.5 * 0.2 * math.pi / 2) <= 1e-12
    assert yaw_rate(hover(vy=8.0), gains) == gains.yaw_rate_max, "yaw rate cap"
    assert yaw_rate(hover(heading=math.radians(170), vx=-1.0, vy=-0.1), gains) > 0.0, (
        "yaw should take the short way across +-180"
    )


def test_decide() -> None:
    """Release, hold, or follow from GUIDED, arming, tracking, and age."""
    assert decide(False, True, True, 0.0, 0.5) == RELEASE, "not GUIDED must release"
    assert decide(True, False, True, 0.0, 0.5) == RELEASE, "not armed must release"
    assert decide(True, True, False, 0.0, 0.5) == HOLD, "lost must hold"
    assert decide(True, True, True, 0.6, 0.5) == HOLD, "stale must hold"
    assert decide(True, True, True, math.nan, 0.5) == HOLD
    assert decide(True, True, True, 0.1, 0.5) == FOLLOW
