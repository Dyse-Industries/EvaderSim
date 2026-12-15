"""Rover radio: the pulse-width frame, and the backend that sends it.

The quad carries the radio that the rover's receiver hears. In sim, launch remaps
that radio to UDP ``127.0.0.1:5511`` (ArduRover SITL instance 1). Operator sticks
win while the rover session is held. Otherwise an active ``/ugv/drive_ff`` maps
steer and throttle, and every other case centers those two channels.
"""

from __future__ import annotations

import socket
from typing import Protocol

from evader_py.rc_channels import CHANNEL_COUNT, PWM_CENTER, PWM_UNSET, axis_to_pwm, rc_packet

from . import operator_logger as log


class RoverRcRadio(Protocol):
    """Send sixteen RC channel pulse widths to the rover."""

    def send(self, pwm: list[int]) -> None:
        """Transmit one 16-channel frame."""


class UdpRoverRcRadio:
    """Sim backend: SITL RC receiver UDP packets."""

    def __init__(self, host: str = "127.0.0.1", port: int = 5511) -> None:
        """Open a datagram socket toward the SITL RC port."""
        self.host = host
        self.port = port
        self._udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        log.info("rover RC radio udp %s:%d", host, port)

    def send(self, pwm: list[int]) -> None:
        """Send one SITL RC packet."""
        if len(pwm) != CHANNEL_COUNT:
            raise ValueError(f"expected {CHANNEL_COUNT} channels, got {len(pwm)}")
        self._udp.sendto(rc_packet(pwm), (self.host, self.port))

    def close(self) -> None:
        """Close the datagram socket."""
        self._udp.close()


class RadioRoverRcRadio:
    """Field backend stub: opens a serial/CRSF device path when configured."""

    def __init__(self, device: str) -> None:
        """Record the device path. Hardware I/O is not implemented yet."""
        self.device = device
        log.warning(
            "rover RC radio backend selected (%s); transmit not implemented yet",
            device or "no device",
        )

    def send(self, pwm: list[int]) -> None:
        """Accept frames without transmitting until the radio driver lands."""
        if len(pwm) != CHANNEL_COUNT:
            raise ValueError(f"expected {CHANNEL_COUNT} channels, got {len(pwm)}")


def make_rover_radio(backend: str, *, host: str, port: int, device: str) -> RoverRcRadio:
    """Build the rover radio backend named by launch/params."""
    if backend == "udp":
        return UdpRoverRcRadio(host, port)
    if backend == "radio":
        return RadioRoverRcRadio(device)
    raise ValueError(f"unknown rover_rc.backend {backend!r}")


_STEER = 0  # RC channel 1
_THROTTLE = 2  # RC channel 3


def select_rover_pwm(
    *,
    operator_pwm: list[int] | None,
    drive_active: bool,
    steer: float,
    throttle: float,
) -> list[int]:
    """Pick the 16-channel frame this radio transmits.

    Operator sticks win while the rover session is held. Otherwise an active
    ``RoverDriveCommand`` maps steer (-1..1) and forward throttle (0..1) onto
    channels 1 and 3. Every other case centers those two channels. Untouched
    channels are 0, which SITL treats as "no change", so the mode switch is left
    where the operator or the flight controller put it.
    """
    if operator_pwm is not None:
        if len(operator_pwm) != CHANNEL_COUNT:
            raise ValueError(f"expected {CHANNEL_COUNT} channels, got {len(operator_pwm)}")
        return list(operator_pwm)
    out = [PWM_UNSET] * CHANNEL_COUNT
    if drive_active:
        # RoverDriveCommand.steer is ENU (+left); ArduRover RC1 is +right (d).
        out[_STEER] = axis_to_pwm(-steer)
        out[_THROTTLE] = axis_to_pwm(min(1.0, max(-1.0, throttle)))
    else:
        out[_STEER] = PWM_CENTER
        out[_THROTTLE] = PWM_CENTER
    return out
