#!/usr/bin/env python
"""The car's manual command, from the RC channels its flight controller reports.

In Manual, ArduRover drives the steering and throttle outputs from the pilot's
RC input. This module repeats that conversion so the filter reads the command
the car acted on. Source: ArduPilot Rover-4.5.7, ``RC_Channel::pwm_to_angle_dz_trim``
(libraries/RC_Channel/RC_Channel.cpp) and ``Mode::get_pilot_input``
(Rover/mode.cpp). Both channels are angle type in Rover (``Rover/radio.cpp``).

The pulse widths come from the RC_CHANNELS message, which reports the receiver
input, or an RC override when one is active, before the mode acts on it.
Rover's own float maths is integer centidegrees and percent; the difference
here is under one count.

Rover's defaults (RCn_MIN 1100, RCn_TRIM 1500, RCn_MAX 1900, dead zone 30 on
steering and throttle) are what the sim car uses: ugv.parm sets none of them.
The field car's RC calibration is unmeasured.
"""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class RcChannel:
    """One RC input channel's calibration, the car's RCn_MIN, RCn_TRIM, RCn_MAX, RCn_DZ, RCn_REVERSED."""

    minimum: int
    trim: int
    maximum: int
    dead_zone: int
    reversed: bool = False

    def __post_init__(self) -> None:
        """Require minimum below trim below maximum, and a non-negative dead zone."""
        if not (self.minimum < self.trim < self.maximum):
            raise ValueError("RC calibration needs minimum < trim < maximum")
        if self.dead_zone < 0:
            raise ValueError("RC dead zone must be non-negative")


def channel_angle(pwm: float, channel: RcChannel) -> float:
    """Stick position in -1..1, as Rover's angle-type channel reads it."""
    sign = -1.0 if channel.reversed else 1.0
    pwm = min(max(float(pwm), channel.minimum), channel.maximum)
    high = channel.trim + channel.dead_zone
    low = channel.trim - channel.dead_zone
    if pwm > high and channel.maximum != high:
        return sign * (pwm - high) / (channel.maximum - high)
    if pwm < low and low != channel.minimum:
        return sign * (pwm - low) / (low - channel.minimum)
    return 0.0


def manual_command(
    steer_pwm: float,
    throttle_pwm: float,
    steer: RcChannel,
    throttle: RcChannel,
    steering_reversed_when_reversing: bool = True,
) -> tuple[float, float]:
    """(steer, throttle) in -1..1, the two-vector ``predict`` takes.

    ``steering_reversed_when_reversing`` is Rover's default pilot steer type
    (PILOT_STEER_TYPE 0): with negative throttle the steering sign flips.
    """
    throttle_value = channel_angle(throttle_pwm, throttle)
    steer_value = channel_angle(steer_pwm, steer)
    if steering_reversed_when_reversing and throttle_value < 0.0:
        steer_value = -steer_value
    return steer_value, throttle_value


ROVER_DEFAULT_CHANNEL = RcChannel(minimum=1100, trim=1500, maximum=1900, dead_zone=30)
