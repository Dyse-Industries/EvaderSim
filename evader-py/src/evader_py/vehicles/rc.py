#!/usr/bin/env python
"""Shared ArduPilot RC input channel calibration and PWM-to-stick conversion.

Source: ArduPilot ``RC_Channel::pwm_to_angle_dz_trim``
(``libraries/RC_Channel/RC_Channel.cpp``).
"""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class RcChannel:
    """One RC input channel's calibration: RCn_MIN, RCn_TRIM, RCn_MAX, RCn_DZ, RCn_REVERSED."""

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
    """Stick position in ``-1..1`` for an angle-type RC channel.

    Clamps ``pwm`` (microseconds) to ``[channel.minimum, channel.maximum]``, returns
    ``0.0`` inside ``[trim - dead_zone, trim + dead_zone]`` (or if a span collapses to
    zero), and applies ``channel.reversed`` sign flip.
    """
    sign = -1.0 if channel.reversed else 1.0
    pwm = min(max(float(pwm), channel.minimum), channel.maximum)
    high = channel.trim + channel.dead_zone
    low = channel.trim - channel.dead_zone
    if pwm > high and channel.maximum != high:
        return sign * (pwm - high) / (channel.maximum - high)
    if pwm < low and low != channel.minimum:
        return sign * (pwm - low) / (low - channel.minimum)
    return 0.0
