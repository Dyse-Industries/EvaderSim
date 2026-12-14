#!/usr/bin/env python
"""The rover's manual command, from the RC channels its flight controller reports.

In Manual, ArduRover drives the steering and throttle outputs from the pilot's
RC input. This module repeats that conversion so the filter reads the command
the rover acted on. Source: ArduPilot Rover-4.5.7, ``RC_Channel::pwm_to_angle_dz_trim``
(libraries/RC_Channel/RC_Channel.cpp) and ``Mode::get_pilot_input``
(Rover/mode.cpp). Both channels are angle type in Rover (``Rover/radio.cpp``).

The pulse widths come from the RC_CHANNELS message, which reports the receiver
input, or an RC override when one is active, before the mode acts on it.
Rover's own float maths is integer centidegrees and percent; the difference
here is under one count.

Rover's defaults (RCn_MIN 1100, RCn_TRIM 1500, RCn_MAX 1900, dead zone 30 on
steering and throttle) are what the sim rover uses: ugv.parm sets none of them.
The field rover's RC calibration is unmeasured.
"""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class RcChannel:
    """One RC input channel's calibration, the rover's RCn_MIN, RCn_TRIM, RCn_MAX, RCn_DZ, RCn_REVERSED."""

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


# Rover rudder arm (Rover-4.5 ``rudder_arm_disarm_check``): steering ``get_control_in``
# above 4000 centidegrees, throttle inside the trim dead zone, held for 3 s. An angle
# channel's full scale is 4500 centidegrees. The left corner is not an arm request.
RUDDER_ARM_CENTIDEGREES = 4000
RUDDER_ARM_FULL_SCALE = 4500
RUDDER_ARM_HOLD_S = 3.0


def rudder_arm_corner(
    steer_pwm: float, throttle_pwm: float, steer: RcChannel, throttle: RcChannel
) -> bool:
    """True when the sticks are in Rover's right-rudder arm corner.

    Throttle is inside the trim dead zone and steering is past 4000 centidegrees
    to the right. A missing pulse (0) is not a stick. The left corner is not an
    arm request: stick disarm stays off so a full-left drive command does not disarm.
    """
    if steer_pwm <= 0.0 or throttle_pwm <= 0.0:
        return False
    if channel_angle(throttle_pwm, throttle) != 0.0:
        return False
    return channel_angle(steer_pwm, steer) * RUDDER_ARM_FULL_SCALE > RUDDER_ARM_CENTIDEGREES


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

    The returned steer is in the rover model's sign: positive turns left
    (counter-clockwise seen from above, the map's positive yaw). Rover's
    steering input is the opposite: above trim turns right. Verified on the
    2026-12-07 sweep truth: RC 2000 turned the sim rover clockwise.
    """
    throttle_value = channel_angle(throttle_pwm, throttle)
    steer_value = channel_angle(steer_pwm, steer)
    if steering_reversed_when_reversing and throttle_value < 0.0:
        steer_value = -steer_value
    return -steer_value, throttle_value


ROVER_DEFAULT_CHANNEL = RcChannel(minimum=1100, trim=1500, maximum=1900, dead_zone=30)

RC_MAPPING_DEFAULT_BASE = "ardurover_manual_rc_v1"


def rc_mapping_descriptor(
    *,
    steer_channel: int,
    throttle_channel: int,
    steer_rc: tuple[int, int, int, int] | list[int],
    throttle_rc: tuple[int, int, int, int] | list[int],
    steering_reversed_when_reversing: bool,
    base: str = RC_MAPPING_DEFAULT_BASE,
) -> dict:
    """Build the ``rc_mapping`` controller descriptor (omits ``noise``)."""
    return {
        "name": "rc_mapping",
        "base": base,
        "params": {
            "steer_channel": int(steer_channel),
            "throttle_channel": int(throttle_channel),
            "steer_rc": {
                "min_pwm": int(steer_rc[0]),
                "trim_pwm": int(steer_rc[1]),
                "max_pwm": int(steer_rc[2]),
                "deadzone_pwm": int(steer_rc[3]),
            },
            "throttle_rc": {
                "min_pwm": int(throttle_rc[0]),
                "trim_pwm": int(throttle_rc[1]),
                "max_pwm": int(throttle_rc[2]),
                "deadzone_pwm": int(throttle_rc[3]),
            },
            "steering_reversed_when_reversing": bool(steering_reversed_when_reversing),
        },
    }


def rc_mapping_from_descriptor(desc: dict) -> tuple[RcChannel, RcChannel, bool]:
    """Validate and convert an ``rc_mapping`` descriptor to ``(steer_ch, throttle_ch, reversed)``."""
    p = desc["params"]
    s = p["steer_rc"]
    t = p["throttle_rc"]
    steer = RcChannel(
        int(s["min_pwm"]), int(s["trim_pwm"]), int(s["max_pwm"]), int(s["deadzone_pwm"])
    )
    throttle = RcChannel(
        int(t["min_pwm"]), int(t["trim_pwm"]), int(t["max_pwm"]), int(t["deadzone_pwm"])
    )
    return steer, throttle, bool(p["steering_reversed_when_reversing"])


def save_rc_mapping(path: object, **kwargs: object) -> dict:
    """Write ``models/rc_mapping.json`` to ``path``."""
    from pathlib import Path

    from evader_py.host.descriptors import write_descriptor

    desc = rc_mapping_descriptor(**kwargs)  # type: ignore[arg-type]
    write_descriptor(desc, Path(path))
    return desc


def load_rc_mapping(path: object) -> tuple[RcChannel, RcChannel, bool, dict]:
    """Read and validate ``(steer_ch, throttle_ch, reversed, descriptor)`` from ``models/rc_mapping.json``."""
    from pathlib import Path

    from evader_py.host.descriptors import read_descriptor

    desc = read_descriptor(Path(path))
    steer, throttle, rev = rc_mapping_from_descriptor(desc)
    return steer, throttle, rev, desc
