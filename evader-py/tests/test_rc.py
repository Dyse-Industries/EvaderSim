"""Car manual command from RC channels, against ArduRover's conversion (evader_py.rc)."""

import pytest

from evader_py.rc import ROVER_DEFAULT_CHANNEL as CH
from evader_py.rc import RcChannel, channel_angle, manual_command


@pytest.mark.parametrize(
    "pwm, expected",
    [
        (1500, 0.0),
        (1530, 0.0),
        (1470, 0.0),
        (1900, 1.0),
        (2000, 1.0),
        (1100, -1.0),
        (1000, -1.0),
        (1715, 0.5),
        (1285, -0.5),
    ],
)
def test_channel_angle(pwm: int, expected: float) -> None:
    """PWM converts to the ArduRover stick angle, dead zone included."""
    assert abs(channel_angle(pwm, CH) - expected) <= 1e-12


def test_reversed_channel() -> None:
    """A reversed channel negates the stick angle."""
    assert channel_angle(1715, RcChannel(1100, 1500, 1900, 30, reversed=True)) == -0.5


def test_steering_flips_while_reversing() -> None:
    """Steering reverses with reverse throttle unless that option is off."""
    assert manual_command(1715, 1285, CH, CH) == (-0.5, -0.5)
    assert manual_command(1715, 1285, CH, CH, steering_reversed_when_reversing=False) == (0.5, -0.5)
    assert manual_command(1715, 1715, CH, CH) == (0.5, 0.5), "forward command changed"
