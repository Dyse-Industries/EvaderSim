"""Car RC radio backends: field RF module, or sim UDP to the SITL RC port.

The quad carries the radio that the car's receiver hears. In sim, launch remaps
that radio to UDP ``127.0.0.1:5511`` (ArduRover SITL instance 1).
"""

from __future__ import annotations

import socket
from typing import Protocol

from evader_py.rc_channels import CHANNEL_COUNT, rc_packet

from . import operator_logger as log


class CarRcRadio(Protocol):
    """Send sixteen RC channel pulse widths to the car."""

    def send(self, pwm: list[int]) -> None:
        """Transmit one 16-channel frame."""


class UdpCarRcRadio:
    """Sim backend: SITL RC receiver UDP packets."""

    def __init__(self, host: str = "127.0.0.1", port: int = 5511) -> None:
        """Open a datagram socket toward the SITL RC port."""
        self.host = host
        self.port = port
        self._udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        log.info("car RC radio udp %s:%d", host, port)

    def send(self, pwm: list[int]) -> None:
        """Send one SITL RC packet."""
        if len(pwm) != CHANNEL_COUNT:
            raise ValueError(f"expected {CHANNEL_COUNT} channels, got {len(pwm)}")
        self._udp.sendto(rc_packet(pwm), (self.host, self.port))

    def close(self) -> None:
        """Close the datagram socket."""
        self._udp.close()


class RadioCarRcRadio:
    """Field backend stub: opens a serial/CRSF device path when configured."""

    def __init__(self, device: str) -> None:
        """Record the device path. Hardware I/O is not implemented yet."""
        self.device = device
        log.warning(
            "car RC radio backend selected (%s); transmit not implemented yet",
            device or "no device",
        )

    def send(self, pwm: list[int]) -> None:
        """Accept frames without transmitting until the radio driver lands."""
        if len(pwm) != CHANNEL_COUNT:
            raise ValueError(f"expected {CHANNEL_COUNT} channels, got {len(pwm)}")


def make_car_radio(backend: str, *, host: str, port: int, device: str) -> CarRcRadio:
    """Build the car radio backend named by launch/params."""
    if backend == "udp":
        return UdpCarRcRadio(host, port)
    if backend == "radio":
        return RadioCarRcRadio(device)
    raise ValueError(f"unknown car_rc.backend {backend!r}")
