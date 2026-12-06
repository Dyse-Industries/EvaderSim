"""Turn one operator's controller state into RC channel pulse widths.

A map file (TOML, see maps/) describes one vehicle: which controller axis
drives which RC channel, which buttons select which mode-switch position,
and which keys stand in for the axes and buttons when the operator uses a
keyboard. The bridge owns one ChannelMap per vehicle.
"""

from __future__ import annotations

import struct
import tomllib
from collections.abc import Iterable
from dataclasses import dataclass, field
from pathlib import Path

CHANNEL_COUNT = 16
PWM_MIN, PWM_CENTER, PWM_MAX = 1000, 1500, 2000
# 0 tells SITL "no change" for that channel.
PWM_UNSET = 0

AXES = ("left_x", "left_y", "right_x", "right_y", "left_trigger", "right_trigger")
BUTTONS = ("a", "b", "x", "y", "left_bumper", "right_bumper", "back", "start")


def clamp(value: float, low: float, high: float) -> float:
    """Limit value to the closed interval from low to high."""
    return max(low, min(high, value))


def axis_to_pwm(value: float) -> int:
    """Map -1..1 to 1000..2000 microseconds."""
    return round(PWM_CENTER + 500 * clamp(value, -1.0, 1.0))


@dataclass
class ChannelSource:
    """Where one RC channel's value comes from."""

    axis: str | None = None  # a single axis
    forward: str | None = None  # trigger pair: forward minus reverse
    reverse: str | None = None
    invert: bool = False

    def value(self, axes: dict[str, float]) -> float:
        """Read this channel's axis or trigger pair, inverted when the map says so."""
        if self.forward is not None:
            v = axes.get(self.forward, 0.0) - axes.get(self.reverse or "", 0.0)
        else:
            v = axes.get(self.axis or "", 0.0)
        return -v if self.invert else v


@dataclass
class KeyAxis:
    """Two keys that drive one axis, with a ramp so a tap is not full deflection."""

    negative: str
    positive: str
    holds: bool = False  # True: the axis stays where it was left (quad throttle)


@dataclass
class ChannelMap:
    """One vehicle's axes, mode switch, keyboard stand-ins, and status-link ports."""

    vehicle: str
    sitl_rc_port: int
    channels: dict[int, ChannelSource]
    mode_channel: int
    mode_buttons: dict[str, int]
    mode_start: int
    key_axes: dict[str, KeyAxis] = field(default_factory=dict)
    key_buttons: dict[str, str] = field(default_factory=dict)
    key_ramp_seconds: float = 0.3
    held_axes: dict[str, float] = field(default_factory=dict)  # starting values for holding axes
    mavlink_port: int = 0  # a SITL MAVLink serial port; 0 means do not read status
    mode_set: str = ""  # "copter" or "rover": which mode-number table to use
    sysid: int = 0  # the vehicle's SYSID_THISMAV; 0 means accept any autopilot
    mode_slots: list[str] | None = None  # FLTMODE/MODE1..6 labels; None = unused

    @classmethod
    def load(cls, path: str | Path) -> ChannelMap:
        """Build a map from a TOML file."""
        with Path(path).open("rb") as f:
            raw = tomllib.load(f)
        channels: dict[int, ChannelSource] = {}
        for number, spec in raw["channels"].items():
            ch = int(number)
            if not 1 <= ch <= CHANNEL_COUNT:
                raise ValueError(f"{path}: channel {ch} is outside 1..{CHANNEL_COUNT}")
            source = ChannelSource(**spec)
            for name in (source.axis, source.forward, source.reverse):
                if name is not None and name not in AXES:
                    raise ValueError(f"{path}: channel {ch} names unknown axis {name!r}")
            channels[ch] = source
        mode = raw["mode"]
        mode_buttons = dict(mode["buttons"])
        for button in mode_buttons:
            if button not in BUTTONS:
                raise ValueError(f"{path}: mode button {button!r} is not a known button")
        keyboard = raw.get("keyboard", {})
        key_axes = {name: KeyAxis(**spec) for name, spec in keyboard.get("axes", {}).items()}
        held = {
            name: float(raw.get("keyboard", {}).get("hold_start", {}).get(name, -1.0))
            for name, ka in key_axes.items()
            if ka.holds
        }
        mode_set = str(raw.get("mode_set", ""))
        if mode_set not in ("", "copter", "rover"):
            raise ValueError(f"{path}: mode_set {mode_set!r} is not copter or rover")
        raw_slots = raw.get("mode_slots")
        mode_slots: list[str] | None = None
        if raw_slots is not None:
            if not isinstance(raw_slots, list) or len(raw_slots) != 6:
                raise ValueError(f"{path}: mode_slots must be a list of 6 mode names")
            mode_slots = [str(s) for s in raw_slots]
        return cls(
            vehicle=raw["vehicle"],
            sitl_rc_port=int(raw["sitl_rc_port"]),
            channels=channels,
            mode_channel=int(mode["channel"]),
            mode_buttons=mode_buttons,
            mode_start=int(mode["start"]),
            key_axes=key_axes,
            key_buttons=dict(keyboard.get("buttons", {})),
            key_ramp_seconds=float(keyboard.get("ramp_seconds", 0.3)),
            held_axes=held,
            mavlink_port=int(raw.get("mavlink_port", 0)),
            mode_set=mode_set,
            sysid=int(raw.get("sysid", 0)),
            mode_slots=mode_slots,
        )


class VehicleInput:
    """Live input state for one vehicle; produces the RC packet for SITL."""

    def __init__(self, channel_map: ChannelMap) -> None:
        """Start from the map's rest axes and its mode-switch start position."""
        self.map = channel_map
        self.axes: dict[str, float] = dict.fromkeys(AXES, 0.0)
        self.axes.update(channel_map.held_axes)
        self.mode_pwm = channel_map.mode_start
        self.keys_down: set[str] = set()

    # --- gamepad ---------------------------------------------------------
    def set_gamepad(self, axes: dict[str, float], buttons: dict[str, bool]) -> None:
        """Store stick and trigger positions and latch any pressed mode button."""
        for name in AXES:
            if name in axes:
                self.axes[name] = clamp(float(axes[name]), -1.0, 1.0)
        self._press(b for b, down in buttons.items() if down)

    # --- keyboard --------------------------------------------------------
    def set_keys(self, keys_down: set[str]) -> None:
        """Store the keys held down and latch a mode whose key is among them."""
        self.keys_down = set(keys_down)
        pressed = (button for button, key in self.map.key_buttons.items() if key in self.keys_down)
        self._press(pressed)

    def step_keys(self, dt: float) -> None:
        """Ramp keyboard-driven axes by dt seconds of key holding."""
        rate = dt / self.map.key_ramp_seconds if self.map.key_ramp_seconds > 0 else 2.0
        for name, ka in self.map.key_axes.items():
            direction = (ka.positive in self.keys_down) - (ka.negative in self.keys_down)
            v = self.axes[name]
            if direction:
                v += direction * rate
            elif not ka.holds:
                # spring back toward centre
                v = max(0.0, v - rate) if v > 0 else min(0.0, v + rate)
            self.axes[name] = clamp(v, -1.0, 1.0)

    def center(self) -> None:
        """Rest sticks and triggers. Throttle sits at mid. The mode switch stays."""
        for name in self.axes:
            self.axes[name] = 0.0

    def _press(self, buttons: Iterable[str]) -> None:
        for button in buttons:
            if button in self.map.mode_buttons:
                self.mode_pwm = self.map.mode_buttons[button]

    # --- output ----------------------------------------------------------
    def pwm(self) -> list[int]:
        """Sixteen pulse widths, with the mode switch written on its channel."""
        out = [PWM_UNSET] * CHANNEL_COUNT
        for ch, source in self.map.channels.items():
            out[ch - 1] = axis_to_pwm(source.value(self.axes))
        out[self.map.mode_channel - 1] = self.mode_pwm
        return out


def rc_packet(pwm: list[int]) -> bytes:
    """The SITL RC input packet: 16 little-endian uint16 pulse widths."""
    if len(pwm) != CHANNEL_COUNT:
        raise ValueError(f"expected {CHANNEL_COUNT} channels, got {len(pwm)}")
    return struct.pack("<16H", *pwm)
