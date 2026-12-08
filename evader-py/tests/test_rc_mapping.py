"""Steering sign of the manual command (verified on sim truth, 2026-12-07 sweep)."""

from evader_py.estimation.rc_mapping import RcChannel, manual_command

CHANNEL = RcChannel(minimum=1000, trim=1500, maximum=2000, dead_zone=30)


def test_steer_above_trim_is_a_right_turn() -> None:
    """Rover turns right above trim; the car model's positive steer turns left."""
    steer, throttle = manual_command(2000, 1700, CHANNEL, CHANNEL)
    assert steer == -1.0
    assert throttle > 0.0


def test_steer_below_trim_is_a_left_turn() -> None:
    """Below trim Rover turns left, the model's positive steer."""
    steer, _ = manual_command(1000, 1700, CHANNEL, CHANNEL)
    assert steer == 1.0


def test_reversing_flips_the_steering() -> None:
    """PILOT_STEER_TYPE 0: with negative throttle Rover flips the steering sign."""
    forward, _ = manual_command(2000, 1700, CHANNEL, CHANNEL)
    reverse, throttle = manual_command(2000, 1300, CHANNEL, CHANNEL)
    assert throttle < 0.0
    assert reverse == -forward
