"""Vehicle status and commands through MAVROS.

Arm/disarm and mode use mavros services; armed/mode/battery come from ``State``
and ``BatteryState``. Mode-switch slot names come from FLTMODE/MODE parameters.
"""

from __future__ import annotations

import threading
from typing import Any

from . import ros_log as log

COPTER_MODES = {
    0: "Stabilize",
    1: "Acro",
    2: "AltHold",
    3: "Auto",
    4: "Guided",
    5: "Loiter",
    6: "RTL",
    7: "Circle",
    9: "Land",
    11: "Drift",
    13: "Sport",
    14: "Flip",
    15: "Autotune",
    16: "PosHold",
    17: "Brake",
    18: "Throw",
    19: "AvoidADSB",
    20: "GuidedNoGPS",
    21: "SmartRTL",
    22: "FlowHold",
    23: "Follow",
    24: "ZigZag",
    25: "SystemID",
    26: "Autorotate",
    27: "AutoRTL",
    28: "Turtle",
}
ROVER_MODES = {
    0: "Manual",
    1: "Acro",
    3: "Steering",
    4: "Hold",
    5: "Loiter",
    6: "Follow",
    7: "Simple",
    9: "Circle",
    10: "Auto",
    11: "RTL",
    12: "SmartRTL",
    15: "Guided",
    16: "Initialising",
}
MODE_NAMES = {"copter": COPTER_MODES, "rover": ROVER_MODES}
PARAM_PREFIX = {"copter": "FLTMODE", "rover": "MODE"}


class MavrosLink:
    """Arm flag, current mode, battery, RC override, and mode-switch names."""

    def __init__(self, node: Any, mavros_ns: str, mode_set: str) -> None:
        """Subscribe and create clients under ``mavros_ns`` (e.g. ``/uav/mavros``)."""
        if mode_set not in MODE_NAMES:
            raise ValueError(mode_set)
        from mavros_msgs.msg import OverrideRCIn, State
        from mavros_msgs.srv import CommandBool, ParamGet, SetMode
        from sensor_msgs.msg import BatteryState

        self.mode_set = mode_set
        self.names = MODE_NAMES[mode_set]
        self.wanted = [f"{PARAM_PREFIX[mode_set]}{i}" for i in range(1, 7)]
        self.slots: list[str | None] | None = None
        self.armed: bool | None = None
        self.mode: str | None = None
        self.battery_pct: float | None = None
        self.voltage_v: float | None = None
        self._lock = threading.Lock()
        self._ns = mavros_ns.rstrip("/")
        self._got: dict[str, int] = {}
        self._param_i = 0

        self._OverrideRCIn = OverrideRCIn
        self._CommandBool = CommandBool
        self._SetMode = SetMode
        self._ParamGet = ParamGet

        node.create_subscription(State, f"{self._ns}/state", self._on_state, 10)
        node.create_subscription(BatteryState, f"{self._ns}/battery", self._on_battery, 10)
        self._arm_cli = node.create_client(CommandBool, f"{self._ns}/cmd/arming")
        self._mode_cli = node.create_client(SetMode, f"{self._ns}/set_mode")
        self._param_cli = node.create_client(ParamGet, f"{self._ns}/param/get")
        self._rc_pub = node.create_publisher(OverrideRCIn, f"{self._ns}/rc/override", 10)
        node.create_timer(1.0, self._request_next_param)

    def clear_live(self) -> None:
        """Drop live arm/mode/battery. Switch names stay once loaded."""
        with self._lock:
            self.armed = None
            self.mode = None
            self.battery_pct = None
            self.voltage_v = None

    def _on_state(self, msg: Any) -> None:
        with self._lock:
            self.armed = bool(msg.armed)
            self.mode = msg.mode or None

    def _on_battery(self, msg: Any) -> None:
        with self._lock:
            self.voltage_v = None if msg.voltage < 0 else float(msg.voltage)
            if msg.percentage < 0:
                self.battery_pct = None
            else:
                self.battery_pct = float(msg.percentage) * 100.0

    def _request_next_param(self) -> None:
        """Ask for one mode-switch parameter per tick until all six are known."""
        if self.slots is not None or not self._param_cli.service_is_ready():
            return
        if self._param_i >= len(self.wanted):
            self.slots = [self.names.get(self._got[n]) for n in self.wanted]
            log.info("%s mode slots: %s", self._ns, self.slots)
            return
        name = self.wanted[self._param_i]
        if name in self._got:
            self._param_i += 1
            return
        req = self._ParamGet.Request()
        req.param_id = name
        future = self._param_cli.call_async(req)

        def done(fut: Any) -> None:
            res = fut.result()
            if res is not None and res.success:
                self._got[name] = round(res.value.integer or res.value.real)
                self._param_i += 1

        future.add_done_callback(done)

    def send_rc(self, pwm: list[int]) -> None:
        """Publish one RC override frame (0 = ignore that channel)."""
        msg = self._OverrideRCIn()
        channels = list(pwm) + [0] * max(0, 18 - len(pwm))
        msg.channels = channels[:18]
        self._rc_pub.publish(msg)

    async def arm(self, armed: bool) -> bool:
        """Arm or disarm through mavros."""
        if not self._arm_cli.service_is_ready():
            return False
        req = self._CommandBool.Request()
        req.value = armed
        future = self._arm_cli.call_async(req)
        return await self._wait_bool(future, attr="success")

    async def set_mode(self, mode: str) -> bool:
        """Request a flight mode by name."""
        if not self._mode_cli.service_is_ready():
            return False
        req = self._SetMode.Request()
        req.custom_mode = mode
        future = self._mode_cli.call_async(req)
        return await self._wait_bool(future, attr="mode_sent")

    @staticmethod
    async def _wait_bool(future: Any, *, attr: str, timeout: float = 2.0) -> bool:
        import asyncio

        end = asyncio.get_running_loop().time() + timeout
        while not future.done():
            if asyncio.get_running_loop().time() >= end:
                return False
            await asyncio.sleep(0.02)
        res = future.result()
        return bool(res and getattr(res, attr, False))
