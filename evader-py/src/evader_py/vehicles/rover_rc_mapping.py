#!/usr/bin/env python
"""The rover's manual command, from the RC channels its flight controller reports.

In Manual, ArduRover drives the steering and throttle outputs from the pilot's
RC input. This module repeats that conversion so the filter reads the command
the rover acted on. Source: ArduPilot Rover-4.5.7, ``RC_Channel::pwm_to_angle_dz_trim``
(libraries/RC_Channel/RC_Channel.cpp) and ``Mode::get_pilot_input``
(Rover/mode.cpp). Both channels are angle type in Rover (``Rover/radio.cpp``).
"""

from __future__ import annotations

from evader_py.vehicles.rc import RcChannel, channel_angle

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
    to the right. A missing pulse (``<= 0.0``) is not a stick and returns ``False``.
    The left corner is not an arm request: stick disarm stays off so a full-left
    drive command does not disarm.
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
    """``(steer, throttle)`` in ``-1..1``.

    ``steering_reversed_when_reversing`` is Rover's default pilot steer type
    (PILOT_STEER_TYPE 0): with negative throttle the steering sign flips.

    The returned steer is in the rover model's sign: positive turns left
    (counter-clockwise seen from above, the map's positive yaw). Rover's
    steering input is the opposite: above trim turns right.
    """
    throttle_value = channel_angle(throttle_pwm, throttle)
    steer_value = channel_angle(steer_pwm, steer)
    if steering_reversed_when_reversing and throttle_value < 0.0:
        steer_value = -steer_value
    return -steer_value, throttle_value


__all__ = [
    "RUDDER_ARM_CENTIDEGREES",
    "RUDDER_ARM_FULL_SCALE",
    "RUDDER_ARM_HOLD_S",
    "RcChannel",
    "channel_angle",
    "manual_command",
    "rudder_arm_corner",
]
